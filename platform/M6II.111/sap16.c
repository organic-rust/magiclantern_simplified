/* M6 Mark II: SAP's DEGEEN28_2 from memory to memory, beside LiveView.
 * LV playback (lv_play.c) uses it to scale CRX-decoded 12-bit frames to
 * the 16 bits LiveView's developer reads (sap16_*), and play_dev.c for
 * the channel levels (sap16_levels).
 *
 * Movie LiveView leaves SAP's DEGEEN28_2 (instance 1, output 0x0A), its
 * crossbar slot, the memory input selector 0x21, output port +0x140, read
 * channel 44 and write channel 2 unused.  Canon's Engine::MultipleAddRaw.c
 * runs DEGEEN28_2 from memory; this follows its set-up (0xE009BC7A, mode 0)
 * and frame start (0xE009C05E), without AddSub and without resource locks:
 *
 *   read ch 44 (12-bit unpack) -> selector 0x21 -> DEGEEN28_2 -> port +0x140
 *   (conn 0x017F011C) -> write ch 2 (no pack unit: 16 bits per pixel)
 *
 * Steps go to ML/LOGS/SAPCONV.TXT as they happen (an ERR70 leaves the
 * steps so far). */

#include "dryos.h"
#include "menu.h"
#include "fio-ml.h"
#include "edmac.h"
#include "raw.h"
#include "crx_enc.h"
#include "../../modules/raw_video/mlv_rec/mlv.h"

extern volatile uint32_t m6ii_dev_frames;
extern int m6ii_dev_hook_state;

/* Engine::Edmac.c (stubs.S) */
extern void edmac_set_addr(unsigned int ch, void *addr);
extern void edmac_set_size(unsigned int ch, struct edmac_info *info);
extern void _StartEDmac(unsigned int ch);
extern void _ConnectWriteEDmac(unsigned int ch, unsigned int conn);
extern void UnregisterEDmacCompleteCBR(int ch);
extern void edmac_channel_init(unsigned int ch);
extern void edmac_read_kick(unsigned int ch);

#define F(addr) ((void *)((addr) | 1))
/* Engine::Edmac.c */
static void (*const edm_disconnect_write)(int ch)            = F(0xE0580596);
static void (*const edm_kick_clear)(int ch)                  = F(0xE058048A);
static void (*const edm_mode)(int ch, int mode)              = F(0xE0580DD0);
static void (*const edm_read_pack)(int ch, const int *f)     = F(0xE0581942);
static void (*const edm_write_pack)(int ch, const int *f)    = F(0xE0581898);
static void (*const edm_pack_on)(int ch, int on)             = F(0xE05819A0);
static void (*const edm_enable)(int ch)                      = F(0xE058061A);
static void (*const edm_disable)(int ch)                     = F(0xE05805DA);
/* Engine::SapDegeen.c (instance as first arg) */
static void (*const dg_reset_enable)(int i)                  = F(0xE065C132);
static void (*const dg_frame_start)(int i)                   = F(0xE065C0E0);
static void (*const dg_slot_off)(int i)                      = F(0xE065C17C);
static void (*const dg_input)(int i, int id)                 = F(0xE065C20A);
static void (*const dg_run)(int i)                           = F(0xE065C2A8);
static void (*const dg_run_off)(int i)                       = F(0xE065C2EE);
static uint64_t (*const dg_size)(uint32_t *out, int i, const int *cfg) = F(0xE065C684);
static void (*const dg_window)(int i, const int *w)          = F(0xE065C848);
static void (*const dg_levels)(int i, const uint32_t *p)     = F(0xE065C8AE);
/* Engine::SapInOut.c, BoomerSelector / VdKick */
static void (*const port140_slot_clear)(void)                = F(0xE065D03A);
static void (*const port140_src)(int id)                     = F(0xE065D066);
static void (*const sel21_kick_clear)(void)                  = F(0xE065CE68);
static void (*const boomer_select)(uint32_t sel_val)         = F(0xE065CE80);
#undef F

#define DG          1               /* DEGEEN28_2 */
#define DG_OUT_ID   0x0A
#define RD_CH       44              /* 1_RD_SS0, pack unit, Canon's rd B */
#define WR_CH       2               /* 1_WR_M0, no pack unit; ch 3's twin */
#define CONN_140    0x017F011C
#define SEL21_VAL   (0x210000 | (0x20 + RD_CH - 40))

/* steps to the card, closed after each line */
static int sc_quiet;
static void sc_log(const char *fmt, ...)
{
    if (sc_quiet) return;
    char buf[200];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf) - 3, fmt, ap);
    va_end(ap);
    n = MIN(n, (int) sizeof(buf) - 4);
    printf("sapconv: %s\n", buf);
    buf[n++] = '\r'; buf[n++] = '\n';
    FILE *f = FIO_OpenFile("ML/LOGS/SAPCONV.TXT", O_RDWR | O_SYNC);
    if (!f) f = FIO_CreateFile("ML/LOGS/SAPCONV.TXT");
    if (!f) return;
    FIO_SeekSkipFile(f, 0, SEEK_END);
    FIO_WriteFile(f, buf, n);
    FIO_CloseFile(f);
}

static struct semaphore *sc_sem;
static volatile int sc_done_mask;
static void sc_cbr(void *ctx)
{
    sc_done_mask |= (int) ctx;
    if ((sc_done_mask & 3) == 3) give_semaphore(sc_sem);
}

/* 12-bit LE pixel get / put */
static inline int px12(const uint8_t *row, int x)
{
    const uint8_t *b = row + x / 2 * 3;
    return (x & 1) ? (b[1] >> 4 | b[2] << 4) : (b[0] | (b[1] & 0x0F) << 8);
}

/* one frame through DEGEEN28_2; in: 12-bit packed, out: 16 bit per pixel */


/* ---- one clip frame: decode, DEGEEN28_2 to the developer's format, show ---- */

extern volatile uint32_t m6ii_dev_src_override;
extern volatile uint32_t m6ii_dev_src_live;
extern void (*volatile m6ii_dev_pre_cb)(uint32_t *p);
extern void dcache_clean(uint32_t addr, uint32_t size);
extern void dcache_invalidate_range(uint32_t addr, uint32_t size);
#define DEV_STATE 0x2B2A4       /* MvDevelopDs state */

static int sc_ch_used(int ch)
{
    uint32_t cbr = MEM(0x7D844 + ch * 8);
    return (cbr && cbr != 0xE0580147) || MEM(edmac_get_base(ch) + 0x3C);
}

struct sc_geo
{
    int rd_ch, wr_ch;
    void *in; int in_xb, in_skip;       /* read: bytes per row, bytes skipped after each */
    void *out; int out_xb, out_pack12;  /* write: bytes per row; 12-bit pack unit or 16 bit */
    int px, rows;                       /* stage size */
    const uint32_t *lv;
};

static int sc_run_geo(const char *name, const struct sc_geo *g)
{
    edmac_channel_init(g->wr_ch);
    dg_reset_enable(DG);
    edmac_channel_init(g->rd_ch);
    edm_kick_clear(g->wr_ch);
    port140_slot_clear();
    dg_slot_off(DG);
    sel21_kick_clear();
    _ConnectWriteEDmac(g->wr_ch, CONN_140);

    struct edmac_info rd = { .xb = g->in_xb, .yb = g->rows - 1, .off1b = g->in_skip };
    struct edmac_info wr = { .xb = g->out_xb, .yb = g->rows - 1 };
    static const int rd_pack12[4] = { 0, 1, 1, 0 };
    static const int wr_pack12[5] = { 0, 0, 1, 1, 0 };
    edmac_set_size(g->rd_ch, &rd);
    edmac_set_addr(g->rd_ch, g->in);
    edm_mode(g->rd_ch, 1);
    edm_read_pack(g->rd_ch, rd_pack12);
    edm_pack_on(g->rd_ch, 1);
    if (g->out_pack12) edm_write_pack(g->wr_ch, wr_pack12);
    edmac_set_size(g->wr_ch, &wr);
    edmac_set_addr(g->wr_ch, g->out);
    edm_mode(g->wr_ch, 1);
    /* no pack_on for write channels: 0xE05819A0 asserts (Edmac.c 1790)
     * unless flag bit 1 (read ch 44 only); write_pack sets the format */

    uint32_t size_out[2];
    int cfg[5] = { 0, 0, (g->px & 0xFFFF) | (g->rows << 16), 0, 0 };
    dg_size(size_out, DG, cfg);
    static const int no_window[4] = { 0 };
    dg_window(DG, no_window);
    dg_levels(DG, g->lv);

    port140_src(DG_OUT_ID);
    dg_input(DG, 1);
    boomer_select(0x210000 | (0x20 + g->rd_ch - 40));

    sc_done_mask = 0;
    RegisterEDmacCompleteCBR(g->rd_ch, sc_cbr, (void *) 1);
    RegisterEDmacCompleteCBR(g->wr_ch, sc_cbr, (void *) 2);
    edm_enable(g->wr_ch);
    dg_run(DG);
    edm_enable(g->rd_ch);

    uint64_t t0 = get_us_clock();
    _StartEDmac(g->wr_ch);
    dg_frame_start(DG);
    _StartEDmac(g->rd_ch);
    edmac_read_kick(g->rd_ch);
    int timed_out = take_semaphore(sc_sem, 1000);
    int us = get_us_clock() - t0;
    sc_log("%s after %d us (mask %d; rd at %x, wr at %x)", timed_out ? "TIMEOUT" : "done", us, sc_done_mask,
           edmac_get_pointer(g->rd_ch), edmac_get_pointer(g->wr_ch));

    edm_disable(g->wr_ch);
    dg_run_off(DG);
    edm_disable(g->rd_ch);
    UnregisterEDmacCompleteCBR(g->rd_ch);
    UnregisterEDmacCompleteCBR(g->wr_ch);
    boomer_select(0x210000);
    dg_input(DG, 0);
    port140_src(0);
    edm_disconnect_write(g->wr_ch);
    return timed_out ? -1 : us;
}


/* ch 48 (developer's raw reader, 2_RD_M0) at 16 bit: Canon's DevelopStandard
 * depth 3 = 16 bit just skips the read unpack set-up (0xE0959546), whose
 * format bits in the pack unit's +0x24 are 0x00130131 (0xE0581812, mask
 * 0xFFECFECE; 12-bit = 0x11, 14 = 0x21, 10 = 0x01).  The byte counts scale
 * with bpp (bit-depth.md, raw.c raw_lv_reader_bpp: 0x88 = low half of 0x6C). */
#define C48_BASE   0xD0440300
#define C48_PACK   0xD0440824
/* Canon's own 16-bit set-up (SAP develop test 16, notes/logs/sapdev16-1.txt)
 * = ours plus +0x98 bits 0x000C0000 cleared and +0xF8's low half scaled */
static const uint16_t c48_off[] = { 0x48, 0x50, 0x58, 0x68, 0x6C, 0x74, 0x84, 0x88, 0x98 };
/* +0xF8 isn't set: a live mirror (seen 0x10A0338 at other times).  The pack
 * unit's +0x30 is 1 in Canon's 16-bit set-up; read_pack (0xE0581812) clears
 * it for 10-14 bit. */
#define C48_PACK30 0xD0440830
static uint32_t c48_canon_p30;
static uint32_t c48_canon[COUNT(c48_off)], c48_ours[COUNT(c48_off)];
static uint32_t c48_canon_pack;
static volatile uint32_t c48_src;
static volatile int c48_want, c48_applied, c48_lost;

static int c48_snapshot(void)
{
    for (int i = 0; i < COUNT(c48_off); i++) c48_canon[i] = MEM(C48_BASE + c48_off[i]);
    c48_canon_pack = MEM(C48_PACK);
    c48_canon_p30 = MEM(C48_PACK30);
    if ((c48_canon_pack & 0x00130131) != 0x11 || (c48_canon[7] & 0xFFFF) != (c48_canon[4] & 0xFFFF))
        return 0;
    for (int i = 0; i < COUNT(c48_off); i++)
    {
        uint32_t v = c48_canon[i];
        int off = c48_off[i];
        if (off == 0x88) continue;      /* below */
        if (off == 0x98) { c48_ours[i] = v & ~0x000C0000; continue; }
        int lo16 = (off == 0x50);
        int32_t n = lo16 ? (int32_t)(v & 0xFFFF) : (int32_t) v;
        if ((n * 4) % 3) { sc_log("ch 48 +%x = %x: not divisible", off, v); return 0; }
        n = n * 4 / 3;
        c48_ours[i] = lo16 ? ((v & 0xFFFF0000) | (n & 0xFFFF)) : (uint32_t) n;
    }
    /* 0x88 = low half of the scaled 0x6C */
    c48_ours[7] = (c48_canon[7] & 0xFFFF0000) | (c48_ours[4] & 0xFFFF);
    return 1;
}

static void c48_write(const uint32_t *v, uint32_t pack, uint32_t p30)
{
    for (int i = 0; i < COUNT(c48_off); i++) MEM(C48_BASE + c48_off[i]) = v[i];
    MEM(C48_PACK) = pack;
    MEM(C48_PACK30) = p30;
}

static void c48_restore(void)
{
    c48_write(c48_canon, c48_canon_pack, c48_canon_p30);
    c48_applied = 0;
}

/* in dev_start_hook, before Canon programs and starts ch 48 for this frame */
static void c48_cb(uint32_t *p)
{
    if (c48_applied && MEM(C48_BASE + 0x50) != c48_ours[1])
    {
        c48_lost++;             /* Canon set the channel up again */
        c48_applied = 0;
    }
    if (c48_want)
    {
        if (!c48_applied)
        {
            c48_write(c48_ours, c48_canon_pack & 0xFFECFECE, 1);
            c48_applied = 1;
        }
        p[0] = c48_src;
    }
    else if (c48_applied)
    {
        c48_restore();
    }
}

/* ---- for LV playback (lv_play.c): hardware conversion ---- */

/* free check, ch 48 snapshot; 0 = ready */
int sap16_begin(void)
{
    if (!sc_sem) sc_sem = create_named_semaphore("sapconv", 0);
    sc_quiet = 0;
    sc_log("--- SAP for playback");
    if (MEM(0xD0414050) || MEM(0xD0414140) || MEM(0xD04232D0) || sc_ch_used(RD_CH) || sc_ch_used(WR_CH))
    {
        sc_log("SAP path or channels in use");
        return -1;
    }
    return c48_snapshot() ? 0 : -2;
}

/* ch 1 levels for a Mem1 window starting at (mx0, my0) */
void sap16_levels(uint32_t *lv, int black, int mx0, int my0)
{
    static const int k_x512[3] = { 0x41A, 0x276, 0x533 };      /* R, G, B */
    for (int i = 0; i < 24; i++) lv[i] = 0;
    for (int i = 0; i < 4; i++)
    {
        int mx = mx0 + (i & 1), my = my0 + (i >> 1);
        int c = (my & 1) ? ((mx & 1) ? 2 : 1) : ((mx & 1) ? 1 : 0);
        lv[i] = (uint32_t)(-(black * 4)) & 0x7FFF;
        lv[8 + i] = k_x512[c];
        lv[16 + i] = 512;
        lv[20 + i] = 4050 * 4;
    }
}

/* window of the 12-bit frame (row_bytes per row) -> 16-bit dst; us or < 0 */
int sap16_convert(void *src, int row_bytes, void *dst, int px, int rows, const uint32_t *lv)
{
    struct sc_geo g = {
        .rd_ch = RD_CH, .wr_ch = WR_CH,
        .in = src, .in_xb = px * 3 / 2, .in_skip = row_bytes - px * 3 / 2,
        .out = dst, .out_xb = px * 2, .out_pack12 = 0,
        .px = px, .rows = rows, .lv = lv,
    };
    sc_quiet = 1;
    int r = sc_run_geo("frame", &g);
    sc_quiet = 0;
    return r;
}

/* PLAY mode (play_dev.c): straight into ch 1's format, 12-bit packed by
 * write channel wr_ch's pack unit (wr 1 / 3-6: LiveView's, free in PLAY);
 * same levels as sap16 (black x4, gains, offset 512, clip 16200), the pack
 * drops the 2 LSBs.  0 = free and ready, < 0 = SAP or a channel in use. */
int sap12_begin(int wr_ch)
{
    if (!sc_sem) sc_sem = create_named_semaphore("sapconv", 0);
    sc_quiet = 1;
    if (MEM(0xD0414050) || MEM(0xD0414140) || MEM(0xD04232D0)) return -1;
    if (sc_ch_used(RD_CH) || sc_ch_used(wr_ch)) return -2;
    return 0;
}

/* us or < 0 */
int sap12_convert(void *src, int row_bytes, void *dst, int px, int rows, const uint32_t *lv, int wr_ch)
{
    struct sc_geo g = {
        .rd_ch = RD_CH, .wr_ch = wr_ch,
        .in = src, .in_xb = px * 3 / 2, .in_skip = row_bytes - px * 3 / 2,
        .out = dst, .out_xb = px * 3 / 2, .out_pack12 = 1,
        .px = px, .rows = rows, .lv = lv,
    };
    sc_quiet = 1;
    return sc_run_geo("frame12", &g);
}

void sap12_end(void)
{
    MEM(0xD0413408) = 0x80000000;
}

/* the developer reads dst (16 bit) from its next start; 0 = Canon's again */
void sap16_show(uint32_t dst)
{
    if (dst)
    {
        c48_src = dst;
        c48_want = 1;
        m6ii_dev_pre_cb = c48_cb;
    }
    else
    {
        c48_want = 0;
    }
}

void sap16_end(void)
{
    c48_want = 0;
    for (int i = 0; i < 50 && c48_applied; i++) msleep(20);
    if (c48_applied) c48_restore();
    m6ii_dev_pre_cb = 0;
    MEM(0xD0413408) = 0x80000000;
    sc_log("playback: ch 48 lost to Canon %d times", c48_lost);
}

/* The SAP develop test (one clip frame through DEGEEN28_2 to the
 * developer, 5 s) was removed for footprint once LV playback used this
 * API; it is in git history (before the sound output test came back). */
