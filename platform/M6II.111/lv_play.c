/* M6 Mark II: play a CRX MLV clip through LiveView's developer.
 *
 * The hardware path was worked out in a test on the m6ii-dev branch (rea-work
 * notes/playback-develop.md), as a player mlv_play calls for CRX clips while
 * movie LiveView runs:
 *
 *   reader (cpu 0, 0x1a)   the next VIDF sample into one of three slots
 *   padder (cpu 1, 0x1d)   CRX subband alignment of frame n+1 (cached view)
 *   caller's task (cpu 0)  Canon's CRX decoder, SAP's DEGEEN28_2 to one of
 *                          three 16-bit developer buffers, swapped in at the
 *                          developer's start, at most at the clip's rate
 *
 * About 24 fps for 3x3 1080p-class clips (pbplay-sap-20).  Needs: movie
 * LiveView in a mode whose developer window fits in the clip, 12-bit
 * lossless CRX (not 1:1), and ~35 MB of fio memory (raw video idle).  No
 * sound yet: Canon's sound output start stops LiveView (fps-and-sound.md).
 * Plays the main file only (no .M00 chunks). */

#include "dryos.h"
#include "bmp.h"
#include "raw.h"
#include "fio-ml.h"
#include "crx_enc.h"
#include "lv_play.h"
#include "../../modules/raw_video/mlv_rec/mlv.h"
#include "gui-common.h"
#include "propvalues.h"

/* exit markers in Canon's debug log (dmlog: class 0x82 survives Quiet) */
#define PDX(fmt, ...) DryosDebugMsg(0x82, 15, "PDX " fmt, ## __VA_ARGS__)

/* PLAY mode: Canon's movie developer run by play_dev.c */
extern int play_dev_available(void);
extern int play_dev_geometry_for(int cw, int ch, int *w, int *rows, int *bpp);
extern int play_dev_frame(void *raw, int w, int h, int black, int crop_x, int crop_y);
extern int play_dev_frame_at(void *raw, int w, int h, int black, int crop_x, int crop_y, uint64_t due, int restart);
extern uint32_t play_dev_busy_us;
extern int play_dev_fps_x10, play_dev_late10, play_dev_late17;
extern void play_dev_stats_reset(void);
extern const char *play_dev_message(void);

extern volatile uint32_t m6ii_dev_src_live;
extern volatile uint32_t m6ii_dev_frames;
extern int m6ii_dev_hook_state;
extern void dcache_invalidate_range(uint32_t addr, uint32_t size);
extern void dcache_clean_invalidate_range(uint32_t addr, uint32_t size);

extern int sap16_begin(void);
extern void sap16_levels(uint32_t *lv, int black, int mx0, int my0);
extern int sap16_convert(void *src, int row_bytes, void *dst, int px, int rows, const uint32_t *lv);
extern void sap16_show(uint32_t dst);
extern void sap16_end(void);

#define DEV_STATE   0x2B2A4         /* MvDevelopDs state */
#define LVP_SLOTS   3               /* samples: n shown, n+1 padding, n+2 reading */
#define LVP_DEVBUFS 3               /* developer buffers (2 waited ~19 ms a frame) */
#define LVP_END     (-1000)         /* reader: past the last frame */

struct lvp_slot
{
    uint8_t *sample;                /* uncached, header end 128-byte aligned */
    int size;                       /* bytes read; < 0: error / LVP_END */
    int ord;                        /* frame number in the file, from 0 */
};
static struct lvp_slot lvp_slots[LVP_SLOTS];

/* DryOS semaphores don't count: slots are tracked by counters, the
 * semaphores only wake the other side */
static struct semaphore *lvp_r_empty, *lvp_r_filled, *lvp_p_go, *lvp_p_done;
static volatile int lvp_r_quit, lvp_r_alive, lvp_p_quit, lvp_p_alive, lvp_p_result;
static volatile uint32_t lvp_r_produced, lvp_r_consumed, lvp_p_idx;
static FILE *lvp_file;
static uint32_t lvp_r_pos;
static int lvp_r_max;
static int lvp_running;
static struct lv_play_ctl *lvp_ctl;

/* Seeking: VIDF offsets by frame number, noted as the reader (or a seek)
 * passes them; frames past the last one noted are found by walking the
 * block headers.  The reader does both, the file being its alone. */
static uint32_t *lvp_idx, lvp_first_vidf;
static int lvp_idx_n, lvp_idx_cap, lvp_r_ord;
/* clips over 30 fps play every lvp_decim-th frame (by frame number), in
 * real time: 50 / 59.94 at 25 / 29.97, 100 / 120 at 25 / 30.  The player keeps up
 * with ~30 fps only; the reader skips the others (header read only). */
static int lvp_decim = 1;
static volatile int lvp_r_seek, lvp_r_seek_to;

static void lvp_note(int ord, uint32_t pos)
{
    if (ord == lvp_idx_n && ord < lvp_idx_cap) lvp_idx[lvp_idx_n++] = pos;
}

/* the first VIDF at or after *pos; 0 past the end.  Headers are read
 * into the slot the reader fills next (uncached; free while the reader
 * runs or seeks): into a cacheable buffer ML's FIO_ReadFile would
 * fio_malloc + free + printf for every header */
static int lvp_next_vidf(uint32_t *pos, mlv_vidf_hdr_t *vh)
{
    void *u = lvp_slots[lvp_r_produced % LVP_SLOTS].sample;
    for (int guard = 0; guard < 1000; guard++)
    {
        FIO_SeekSkipFile(lvp_file, *pos, SEEK_SET);
        if (FIO_ReadFile(lvp_file, u, sizeof(*vh)) != sizeof(*vh)) return 0;
        memcpy(vh, u, sizeof(*vh));
        if (vh->blockSize < sizeof(mlv_hdr_t)) return 0;
        if (!memcmp(vh->blockType, "VIDF", 4)) return 1;
        *pos += vh->blockSize;
    }
    return 0;
}

/* reader: to frame lvp_r_seek_to (the last one, if the file ends first);
 * the padder is idle, so the slots start over at lvp_p_idx */
static void lvp_reader_seek(void)
{
    int t = lvp_r_seek_to, o;
    uint32_t p;
    mlv_vidf_hdr_t vh;
    if (t < lvp_idx_n) { o = t; p = lvp_idx[t]; }
    else
    {
        o = lvp_idx_n ? lvp_idx_n - 1 : 0;
        p = lvp_idx_n ? lvp_idx[o] : lvp_first_vidf;
        lvp_note(o, p);
        /* p is a VIDF: its header, then from block to block */
        if (lvp_next_vidf(&p, &vh))
            while (o < t && !lvp_r_quit)
            {
                uint32_t q = p + vh.blockSize;
                if (!lvp_next_vidf(&q, &vh)) break;
                p = q; o++;
                lvp_note(o, p);
            }
    }
    lvp_r_pos = p;
    lvp_r_ord = o;
    lvp_r_produced = lvp_r_consumed = lvp_p_idx;
    lvp_r_seek = 0;
}

/* cache maintenance in 64 kB pieces (a 2 MB range op held up the card read) */
static void lvp_chunked(void (*op)(uint32_t, uint32_t), uint32_t a, uint32_t size)
{
    for (uint32_t o = 0; o < size; o += 0x10000)
        op(a + o, MIN(0x10000, size - o));
}

/* padding ends with clean + invalidate, so only a buffer's first use needs
 * the invalidate against stale lines */
static uint8_t *lvp_pad_seen[LVP_SLOTS];

static int lvp_pad(uint8_t *sample, int size)
{
    uint8_t *sc = CACHEABLE(sample);
    int seen = 0;
    for (int i = 0; i < LVP_SLOTS; i++) if (lvp_pad_seen[i] == sample) seen = 1;
    if (!seen)
    {
        lvp_chunked(dcache_invalidate_range, (uint32_t) sc, size + 0x10000);   /* frames vary by a few kB */
        for (int i = 0; i < LVP_SLOTS; i++) if (!lvp_pad_seen[i]) { lvp_pad_seen[i] = sample; break; }
    }
    int padded = crx_dec_prepad(sc, size);
    lvp_chunked(dcache_clean_invalidate_range, (uint32_t) sc, size + 0x1000);
    return padded;
}

static void lvp_reader(void *unused)
{
    lvp_r_alive = 1;
    int at_end = 0;
    while (!lvp_r_quit)
    {
        if (lvp_r_seek)
        {
            lvp_reader_seek();
            at_end = 0;
            continue;
        }
        if (at_end || lvp_r_produced - lvp_r_consumed >= LVP_SLOTS)
        {
            take_semaphore(lvp_r_empty, 20);
            continue;
        }
        struct lvp_slot *sl = &lvp_slots[lvp_r_produced % LVP_SLOTS];

        /* the next VIDF (AUDF and other blocks skipped) */
        mlv_vidf_hdr_t vh;
        int data_size = LVP_END;
        int found;
        while ((found = lvp_next_vidf(&lvp_r_pos, &vh)) && (lvp_r_ord % lvp_decim) && !lvp_r_seek)
        {
            lvp_note(lvp_r_ord++, lvp_r_pos);       /* skipped (over 30 fps) */
            lvp_r_pos += vh.blockSize;
        }
        if (found)
        {
            data_size = vh.blockSize - sizeof(vh) - vh.frameSpace;
            lvp_note(lvp_r_ord, lvp_r_pos);
            sl->ord = lvp_r_ord++;
        }
        if (data_size == LVP_END)
        {
            at_end = 1;
        }
        else
        {
            if (lvp_ctl->test & 8);
            else if (data_size > 0 && data_size <= lvp_r_max)
            {
                FIO_SeekSkipFile(lvp_file, lvp_r_pos + sizeof(vh) + vh.frameSpace, SEEK_SET);
                if (FIO_ReadFile(lvp_file, sl->sample, data_size) != data_size) data_size = -2;
            }
            else data_size = -3;
            lvp_r_pos += vh.blockSize;
        }
        sl->size = data_size;
        lvp_r_produced++;
        give_semaphore(lvp_r_filled);
    }
    lvp_r_alive = 0;
}

/* pads frame lvp_p_idx (waiting for the reader) while the caller decodes
 * and converts the frame before it */
static void lvp_padder(void *unused)
{
    lvp_p_alive = 1;
    while (!lvp_p_quit)
    {
        if (take_semaphore(lvp_p_go, 500)) continue;
        if (lvp_p_quit) break;
        uint32_t idx = lvp_p_idx;
        for (int i = 0; i < 150 && lvp_r_produced <= idx && !lvp_p_quit; i++) take_semaphore(lvp_r_filled, 20);
        if (lvp_r_produced <= idx) lvp_p_result = -99;
        else
        {
            struct lvp_slot *sl = &lvp_slots[idx % LVP_SLOTS];
            lvp_p_result = sl->size < 0 || (lvp_ctl->test & 4) ? sl->size : lvp_pad(sl->sample, sl->size);
        }
        give_semaphore(lvp_p_done);
    }
    lvp_p_alive = 0;
}

/* PLAY mode: develops and draws frame n (SAP, developer, screen copy,
 * ~35 ms) on cpu 0 while the caller decodes frame n+1 into the other
 * decode buffer (Canon's decoder hardware; in series: ~14 fps) */
static struct semaphore *lvp_w_go, *lvp_w_done;
static volatile int lvp_w_quit, lvp_w_alive, lvp_w_busy, lvp_w_result;
static volatile uint32_t lvp_w_us;          /* develop + draw time, summed */
static struct { void *raw; int w, h, black, cx, cy, restart; uint64_t due; } lvp_w_job;


static void lvp_dev_worker(void *unused)
{
    lvp_w_alive = 1;
    while (!lvp_w_quit)
    {
        if (take_semaphore(lvp_w_go, 200)) continue;
        if (lvp_w_quit) break;
        uint64_t t0 = get_us_clock();
        int r = play_dev_frame_at(lvp_w_job.raw, lvp_w_job.w, lvp_w_job.h, lvp_w_job.black, lvp_w_job.cx, lvp_w_job.cy,
                                  lvp_w_job.due, lvp_w_job.restart);
        lvp_w_us += play_dev_busy_us ? play_dev_busy_us : (uint32_t)(get_us_clock() - t0);
        if (lvp_ctl)
        {
            /* from play_dev's show task: when frames went on screen */
            lvp_ctl->fps_x10 = play_dev_fps_x10;
            lvp_ctl->late = play_dev_late10;
            lvp_ctl->late17 = play_dev_late17;
        }
        if (r < 0) lvp_w_result = r;
        lvp_w_busy = 0;
        give_semaphore(lvp_w_done);
    }
    lvp_w_alive = 0;
}

/* 0 once the worker is idle; < 0 if it failed or hangs */
static int lvp_w_wait(void)
{
    /* the first frame brings the developer up (lock, set-up): seconds */
    for (int i = 0; i < 500 && lvp_w_busy; i++) take_semaphore(lvp_w_done, 20);
    return lvp_w_busy ? -100 : lvp_w_result;
}

static void lvp_status(struct lv_play_ctl *ctl, const char *fmt, ...)
{
    if (!ctl || !ctl->quiet)
    {
        char buf[100];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof(buf), fmt, ap);
        va_end(ap);
        printf("lv_play: %s\n", buf);
        if (ctl) snprintf(ctl->msg, sizeof(ctl->msg), "%s", buf);
    }
}

/* LiveView's developer period in us, from 12 starts; 0 if it stalls */
static int lvp_dev_period(void)
{
    uint32_t n = m6ii_dev_frames;
    for (int i = 0; i < 200 && m6ii_dev_frames == n; i++) msleep(1);
    uint64_t t0 = get_us_clock();
    n = m6ii_dev_frames;
    for (int i = 0; i < 1500 && m6ii_dev_frames - n < 12; i++) msleep(1);
    uint32_t k = m6ii_dev_frames - n;
    return k >= 12 ? (int)((get_us_clock() - t0) / k) : 0;
}

int lv_play_file(const char *filename, struct lv_play_ctl *ctl)
{
    static struct lv_play_ctl no_ctl;
    if (!ctl) { memset(&no_ctl, 0, sizeof(no_ctl)); ctl = &no_ctl; }
    ctl->frames = 0; ctl->total = 0; ctl->fps_x10 = 0; ctl->dev_fps_x10 = 0; ctl->msg[0] = 0;
    if (lvp_running) { lvp_status(ctl, "already playing"); return LV_PLAY_BUSY; }
    ctl->late = ctl->late17 = 0;
    ctl->pos = 0; ctl->fps_x1000 = 0;
    lvp_ctl = ctl;
    play_dev_stats_reset();
    lvp_running = 1;

    int ret = LV_PLAY_UNSUPPORTED;
    FILE *f = 0;
    uint8_t *sbuf[LVP_SLOTS] = { 0 }, *dbuf = 0, *dbuf2 = 0, *vbuf[LVP_DEVBUFS] = { 0 };
    int begun = 0, dec_used = 0;
    uint32_t hw_lv[24];
    memset(lvp_pad_seen, 0, sizeof(lvp_pad_seen));

    /* PLAY mode: play_dev develops each decoded frame and draws it;
     * movie LiveView: the frame is swapped into LiveView's developer */
    int play = !lv && PLAY_MODE && play_dev_available();
    if (!play)
    {
        uint32_t n0 = m6ii_dev_frames;
        msleep(150);
        if (m6ii_dev_hook_state != 1 || m6ii_dev_frames == n0 || !m6ii_dev_src_live)
        {
            lvp_status(ctl, "LiveView developer not running (movie LiveView?)");
            ret = LV_PLAY_NO_LV;
            goto out;
        }
    }

    f = FIO_OpenFile(filename, O_RDONLY);
    if (!f) { lvp_status(ctl, "can't open %s", filename); goto out; }

    /* MLVI, RAWI, the first VIDF */
    static mlv_file_hdr_t mlvi;
    static mlv_rawi_hdr_t rawi;
    static mlv_vidf_hdr_t vidf;
    if (FIO_ReadFile(f, &mlvi, sizeof(mlvi)) != sizeof(mlvi) || memcmp(mlvi.fileMagic, "MLVI", 4))
    {
        lvp_status(ctl, "not an MLV file");
        goto out;
    }
    if (!(mlvi.videoClass & MLV_VIDEO_CLASS_FLAG_CRX) || (mlvi.videoClass & MLV_VIDEO_CLASS_FLAG_CRX_FULL))
    {
        lvp_status(ctl, "not a CRX clip (or 1:1)");
        goto out;
    }
    uint32_t pos = mlvi.blockSize, first_vidf = 0;
    int have_rawi = 0;
    for (int guard = 0; guard < 10000 && !first_vidf; guard++)
    {
        mlv_hdr_t h;
        FIO_SeekSkipFile(f, pos, SEEK_SET);
        if (FIO_ReadFile(f, &h, sizeof(h)) != sizeof(h) || h.blockSize < sizeof(h)) break;
        if (!memcmp(h.blockType, "RAWI", 4))
        {
            FIO_SeekSkipFile(f, pos, SEEK_SET);
            FIO_ReadFile(f, &rawi, sizeof(rawi));
            have_rawi = 1;
        }
        else if (!memcmp(h.blockType, "VIDF", 4))
        {
            FIO_SeekSkipFile(f, pos, SEEK_SET);
            FIO_ReadFile(f, &vidf, sizeof(vidf));
            first_vidf = pos;
            break;
        }
        pos += h.blockSize;
    }
    if (!have_rawi || !first_vidf) { lvp_status(ctl, "no RAWI / VIDF"); goto out; }
    ctl->total = mlvi.videoFrameCount;
    lvp_first_vidf = first_vidf;
    lvp_idx_n = 0; lvp_r_ord = 0; lvp_r_seek = 0;
    lvp_idx_cap = mlvi.videoFrameCount;
    lvp_idx = lvp_idx_cap ? malloc(lvp_idx_cap * sizeof(uint32_t)) : 0;
    if (!lvp_idx) lvp_idx_cap = 0;          /* seeks walk from the start */

    struct raw_info *ci = &rawi.raw_info;
    int w = rawi.xRes, ht = rawi.yRes, bits = ci->bits_per_pixel;
    int dev_w = MEM(DEV_STATE - 0x28), dev_bpp = MEM(DEV_STATE + 0x10), dev_rows = MEM(DEV_STATE - 0x10) + 8;
    if (play && !play_dev_geometry_for(w, ht, &dev_w, &dev_rows, &dev_bpp))
    {
        lvp_status(ctl, "no LiveView since boot: start movie LiveView once");
        ret = LV_PLAY_NO_LV;
        goto out;
    }
    if (bits != 12 || dev_bpp != 12 || dev_w > w || dev_rows > ht || dev_w % 8 || (vidf.cropPosX & 1))
    {
        lvp_status(ctl, "clip %dx%d %d-bit, LiveView %dx%d: needs the clip's video mode",
                   w, ht, bits, dev_w, dev_rows);
        goto out;
    }

    /* the developer's window in the clip: from column 0 (16-byte aligned
     * reads), first row an odd Mem1 row (G B) */
    int oy = (ht - dev_rows) / 2;
    if (((vidf.cropPosY + oy) & 1) == 0) oy++;
    if (oy + dev_rows > ht) oy -= 2;
    if (oy < 0) { lvp_status(ctl, "clip too short for the LiveView mode"); goto out; }

    int frame_bytes = w * ht * bits / 8;
    int row_bytes = w * 12 / 8;
    int dev_size = dev_w * 2 * dev_rows;
    int sbuf_size = frame_bytes + 0x4000;
    int mem_ok = 1;
    for (int i = 0; i < LVP_SLOTS; i++) if (!(sbuf[i] = fio_malloc(sbuf_size))) mem_ok = 0;
    if (!(dbuf = fio_malloc(frame_bytes + 0x1000))) mem_ok = 0;
    if (play && !(dbuf2 = fio_malloc(frame_bytes + 0x1000))) mem_ok = 0;
    if (!play)
        for (int i = 0; i < LVP_DEVBUFS; i++) if (!(vbuf[i] = fio_malloc(dev_size + 0x1000))) mem_ok = 0;
    if (!mem_ok)
    {
        lvp_status(ctl, "not enough memory");
        ret = LV_PLAY_NO_MEMORY;
        goto out;
    }
    uint8_t *dec = (uint8_t *) UNCACHEABLE(((uintptr_t) dbuf + 0xFFF) & ~0xFFF);
    uint8_t *decs[2] = { dec, dbuf2 ? (uint8_t *) UNCACHEABLE(((uintptr_t) dbuf2 + 0xFFF) & ~0xFFF) : dec };
    int dsel = 0;
    uint8_t *dev[LVP_DEVBUFS];
    for (int i = 0; i < LVP_DEVBUFS; i++) dev[i] = vbuf[i] ? (uint8_t *) UNCACHEABLE(((uintptr_t) vbuf[i] + 0xFFF) & ~0xFFF) : 0;
    /* the sample's header ends on a 128-byte boundary: its length from the
     * first frame (lossless 0x70, C-RAW 0x220; a 4K C-RAW clip gave decode
     * error -5 with 0x70 assumed) */
    int hdr = 0x70;
    {
        uint8_t *hb = fio_malloc(0x400);
        if (hb)
        {
            FIO_SeekSkipFile(f, first_vidf + sizeof(vidf) + vidf.frameSpace, SEEK_SET);
            if (FIO_ReadFile(f, hb, 0x400) == 0x400)
            {
                int h = crx_dec_header_len(hb, 0x400);
                if (h > 0) hdr = h;
            }
            free(hb);
        }
    }
    for (int i = 0; i < LVP_SLOTS; i++)
        lvp_slots[i].sample = (uint8_t *) UNCACHEABLE((((uintptr_t) sbuf[i] + 0x100) & ~127) + ((-hdr) & 127));

    int r;
    if (!play)
    {
        r = sap16_begin();
        if (r) { lvp_status(ctl, "SAP path busy (%d)", r); ret = LV_PLAY_BUSY; goto out; }
        begun = 1;
        sap16_levels(hw_lv, ci->black_level, vidf.cropPosX, vidf.cropPosY + oy);
    }

    int fps_x1000 = mlvi.sourceFpsDenom ? (int)((uint64_t) mlvi.sourceFpsNom * 1000 / mlvi.sourceFpsDenom) : 25000;
    int period_us = fps_x1000 ? 1000000000 / fps_x1000 : 40000;
    ctl->fps_x1000 = fps_x1000;
    /* the smallest step that keeps the shown rate at 30.5 fps or under */
    lvp_decim = fps_x1000 > 30500 ? (fps_x1000 + 30499) / 30500 : 1;
    period_us *= lvp_decim;

    /* the reader on cpu 0, the padder on cpu 1.  Card access from cpu 1
     * froze the camera within a minute or two of seeking (and now and then
     * in plain playback): Canon's file system is used from cpu 0 only.
     * (Earlier, from cpu 0, the reads ran at half speed; the reader is
     * above the padder, which held up its chunk starts.) */
    if (!lvp_r_empty)
    {
        lvp_r_empty = create_named_semaphore("lvp_r_empty", 0);
        lvp_r_filled = create_named_semaphore("lvp_r_filled", 0);
        lvp_p_go = create_named_semaphore("lvp_p_go", 0);
        lvp_p_done = create_named_semaphore("lvp_p_done", 0);
    }
    while (take_semaphore(lvp_r_empty, 1) == 0);      /* left-over gives */
    while (take_semaphore(lvp_r_filled, 1) == 0);
    while (take_semaphore(lvp_p_go, 1) == 0);
    while (take_semaphore(lvp_p_done, 1) == 0);
    lvp_file = f; lvp_r_pos = first_vidf; lvp_r_max = sbuf_size - 0x2000;
    lvp_r_quit = 0; lvp_r_produced = 0; lvp_r_consumed = 0;
    lvp_p_quit = 0; lvp_p_idx = 0;
    if (play)
    {
        if (!lvp_w_go)
        {
            lvp_w_go = create_named_semaphore("lvp_w_go", 0);
            lvp_w_done = create_named_semaphore("lvp_w_done", 0);
        }
        while (take_semaphore(lvp_w_go, 1) == 0);
        while (take_semaphore(lvp_w_done, 1) == 0);
        lvp_w_quit = 0; lvp_w_busy = 0; lvp_w_result = 0;
        task_create_ex("lv_play_dev", 0x1b, 0x2000, lvp_dev_worker, 0, 0);
    }
    task_create_ex("lv_play_read", 0x1a, 0x2000, lvp_reader, 0, 0);
    task_create_ex("lv_play_pad", 0x1d, 0x2000, lvp_padder, 0, 1);
    for (int i = 0; i < 50 && (!lvp_r_alive || !lvp_p_alive); i++) msleep(10);
    if (!lvp_r_alive || !lvp_p_alive) { lvp_status(ctl, "tasks didn't start"); ret = LV_PLAY_ERROR; goto out; }
    give_semaphore(lvp_p_go);

    /* The picture changes only at a developer start, so pace by those, not
     * by the clock: a clip frame every `step` starts (x1000, 1000 = one per
     * start), the same rate as LiveView locked to 1:1.  Timed from the clock
     * the swap fell either side of a start by chance - frames doubled and
     * skipped although the average was 24 fps. */
    int dev_period_us = play ? period_us : lvp_dev_period();
    ctl->dev_fps_x10 = dev_period_us ? 10000000 / dev_period_us : 0;
    int step = dev_period_us ? period_us * 1000 / dev_period_us : 1000;
    if (step > 995 && step < 1005) step = 1000;
    if (step < 1000) step = 1000;       /* clip faster than LiveView: show every start */
    uint32_t next = 0;                  /* developer start for the next frame */
    int frac = 0, asap = 1;             /* next's fraction (/1000); asap: first frame / after pause */
    int show_one = 0;                   /* a seek while paused: show that frame */

    ret = 0;
    int cur = 0, n_period = 0;
    uint32_t swap_frames[LVP_DEVBUFS] = { 0 };
    int shown[LVP_DEVBUFS] = { 0 };
    uint64_t t_report = get_us_clock(), now, t_due = 0, ts;
    uint32_t us_read = 0, us_dec = 0, us_wait = 0;
    lvp_w_us = 0;
    while (!ctl->stop)
    {
        /* one padder job is always out here: wait for it (thrown away),
         * move the reader, pad from the new frame */
        if (ctl->seek)
        {
            int want = ctl->seek_frame;
            int late = take_semaphore(lvp_p_done, 4000);
            if (!late)
            {
                lvp_r_seek_to = MAX(want, 0);
                lvp_r_seek = 1;
                give_semaphore(lvp_r_empty);
                for (int i = 0; i < 2000 && lvp_r_seek; i++) msleep(5);
            }
            if (late || lvp_r_seek) { lvp_status(ctl, "seek timed out"); ret = LV_PLAY_ERROR; break; }
            ctl->pos = lvp_r_ord;
            /* a new target meanwhile (the dial turned on): seek again */
            if (ctl->seek_frame == want) ctl->seek = 0;
            give_semaphore(lvp_p_go);
            asap = 1;
            show_one = 1;
            continue;
        }

        if (ctl->pause && !show_one)
        {
            msleep(50);
            asap = 1;
            continue;
        }

        /* frame lvp_p_idx, padded meanwhile; let the padder start the next */
        ts = get_us_clock();
        if (take_semaphore(lvp_p_done, 3000)) { lvp_status(ctl, "card read timed out"); ret = LV_PLAY_ERROR; break; }
        int padded = lvp_p_result;
        uint8_t *sample = lvp_slots[lvp_p_idx % LVP_SLOTS].sample;
        int ord = lvp_slots[lvp_p_idx % LVP_SLOTS].ord;
        if (padded == LVP_END) break;
        if (padded < 0) { lvp_status(ctl, "frame %d: read error %d", ctl->frames, padded); ret = LV_PLAY_ERROR; break; }
        lvp_p_idx++;
        give_semaphore(lvp_p_go);

        int redo = (ctl->test & 2) && (dec_used || (ctl->test & 4));
        if (play && !redo) dec = decs[dsel];    /* the worker may still be using the other one */
        now = get_us_clock(); us_read += (uint32_t)(now - ts); ts = now;
        r = redo ? 0 : crx_dec_frame(sample, padded, dec, w, ht, bits, w);
        now = get_us_clock(); us_dec += (uint32_t)(now - ts);
        dec_used = 1;
        ctl->pos = ord;
        show_one = 0;
        lvp_r_consumed = lvp_p_idx;         /* sample decoded: read the next into it */
        give_semaphore(lvp_r_empty);
        if (r) { lvp_status(ctl, "frame %d: decode error %d", ctl->frames, r); ret = LV_PLAY_ERROR; break; }

        if (play)
        {
            /* due at the clip's rate (from the first frame / a pause);
             * the worker develops at once and draws at the due time
             * (hardware timer); late frames shown at once, no catching up */
            now = get_us_clock();
            int restart = asap || (int64_t)(now - t_due) > period_us;
            /* the first frame after a (re)start develops in ~30 ms (+7
             * drawing): due 2 ms ahead made the next ~11 frames of a 30p
             * clip late while catching up (PDTIME.BIN); 40 ms ahead now */
            if (restart) t_due = now + 40000;
            asap = 0;
            uint64_t due = t_due;
            t_due += period_us;
            /* the worker finished frame n-1 (and so with n-2's buffer,
             * which this frame was just decoded into) */
            ts = get_us_clock();
            int wr = lvp_w_wait();
            us_wait += (uint32_t)(get_us_clock() - ts);
            if (wr < 0)
            {
                lvp_status(ctl, "developer: %s", wr == -100 ? "no frame done in 10 s" : play_dev_message());
                ret = LV_PLAY_ERROR;
                break;
            }
            lvp_w_job.raw = dec; lvp_w_job.w = w; lvp_w_job.h = ht; lvp_w_job.black = ci->black_level;
            lvp_w_job.cx = vidf.cropPosX; lvp_w_job.cy = vidf.cropPosY; lvp_w_job.due = due; lvp_w_job.restart = restart;
            if (!(ctl->test & 1))
            {
                lvp_w_busy = 1;
                give_semaphore(lvp_w_go);
            }
            if (!redo) dsel ^= 1;
            ctl->frames++;
            n_period++;
            now = get_us_clock();
            if (now - t_report >= 1000000)
            {
                /* fps: the worker, from when frames went on screen */
                if (n_period)
                {
                    ctl->t_read = us_read / n_period / 1000; ctl->t_dec = us_dec / n_period / 1000;
                    ctl->t_wait = us_wait / n_period / 1000; ctl->t_dev = lvp_w_us / n_period / 1000;
                }
                us_read = us_dec = us_wait = 0; lvp_w_us = 0;
                n_period = 0;
                t_report = now;
            }
            continue;
        }

        /* the buffer we write is free once the developer started twice
         * since the one after it went up (normally long past) */
        int after = (cur + 1) % LVP_DEVBUFS;
        if (shown[cur] && shown[after])
            for (int i = 0; i < 50 && m6ii_dev_frames - swap_frames[after] < 2; i++) msleep(5);

        if (sap16_convert(dec + oy * row_bytes, row_bytes, dev[cur], dev_w, dev_rows, hw_lv) < 0)
        {
            lvp_status(ctl, "conversion timed out");
            ret = LV_PLAY_ERROR;
            break;
        }

        /* the developer reads the new buffer from its next start: swap
         * after start next-1; late (decode slower than the clip) = from now
         * on, without catching up */
        if (!asap)
            for (int i = 0; i < 200 && (int32_t)(m6ii_dev_frames + 1 - next) < 0; i++) msleep(1);
        if (asap || (int32_t)(m6ii_dev_frames + 1 - next) > 0)
            next = m6ii_dev_frames + 1;
        asap = 0;
        frac += step;
        next += frac / 1000;
        frac %= 1000;

        sap16_show((uint32_t) dev[cur]);
        swap_frames[cur] = m6ii_dev_frames;
        shown[cur] = 1;
        cur = (cur + 1) % LVP_DEVBUFS;
        ctl->frames++;
        n_period++;

        now = get_us_clock();
        if (now - t_report >= 1000000)
        {
            ctl->fps_x10 = (int)((uint64_t) n_period * 10000000 / (now - t_report));
            n_period = 0;
            t_report = now;
        }
    }

    if (!play)
    {
        sap16_show(0);
        msleep(300);    /* the developer may still be reading our buffer */
    }

    PDX("lvp end %d %d %d %d", ret, ctl->stop, gui_state, lv);
    if (play && lvp_w_alive) lvp_w_wait();

out:
    if (lvp_w_alive)
    {
        /* the last frame done before the decode buffers go */
        lvp_w_quit = 1;
        give_semaphore(lvp_w_go);
        for (int i = 0; i < 200 && lvp_w_alive; i++) msleep(10);
    }
    if (begun) sap16_end();
    if (lvp_p_alive)
    {
        lvp_p_quit = 1;
        give_semaphore(lvp_p_go);
        for (int i = 0; i < 400 && lvp_p_alive; i++) msleep(10);
    }
    if (lvp_r_alive)
    {
        lvp_r_quit = 1;
        give_semaphore(lvp_r_empty);
        for (int i = 0; i < 300 && lvp_r_alive; i++) msleep(10);
    }
    if (dec_used) crx_dec_done();
    /* a task that didn't stop may still use the file and samples */
    int busy = lvp_r_alive || lvp_p_alive;
    if (f && !busy) FIO_CloseFile(f);
    for (int i = 0; i < LVP_SLOTS; i++) if (sbuf[i] && !busy) fio_free(sbuf[i]);
    /* a worker that didn't stop may still develop from a decode buffer */
    if (dbuf && !lvp_w_alive) fio_free(dbuf);
    if (dbuf2 && !lvp_w_alive) fio_free(dbuf2);
    for (int i = 0; i < LVP_DEVBUFS; i++) if (vbuf[i]) fio_free(vbuf[i]);
    if (lvp_idx && !busy) free(lvp_idx);
    if (!busy) { lvp_idx = 0; lvp_idx_cap = lvp_idx_n = 0; }
    lvp_running = 0;
    return ret;
}
