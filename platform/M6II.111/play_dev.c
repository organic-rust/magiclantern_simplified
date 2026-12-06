/* M6 Mark II: develop decoded CRX frames with Canon's movie developer
 * (MvDevelopDs) in PLAY mode, without LiveView, and draw them on the
 * playback screen.  mlv_play calls it from its render step (weak links).
 *
 * Worked out in mvdev_test.c on the m6ii-dev branch (tests 1-10, rea-work
 * notes/mvdev-play-mode.md):
 *   - In LiveView, hooks on MvDevelopDs's RAM thunks record its set-up,
 *     start and ch 16 arguments, the developer geometry, and the arguments
 *     of the 7 per-frame parameter calls (colour, WB, filters, resize).
 *   - In PLAY: sub-chip domains 0,1,2,3,5, clock bits 24 / 28, gear hold,
 *     LockEngineResources(LiveView's entry), set-up without chase (L[6] = 0:
 *     with chase ch 48 waits for a raw writer that doesn't run) and with
 *     plain output addresses, start, ch 48 connected to 9.
 *   - Per frame: SAP's DEGEEN28_2 converts the decoded 12-bit frame into
 *     ch 1's format (rd 44 -> wr 1, 12-bit pack; ~5 ms), the recorded
 *     per-frame parameters are replayed, Haidi source 9 kicks the
 *     developer (~10.5 ms), ch 16 (640x360 linear UYVY, signed chroma) is
 *     scaled onto the 16:9 area of the screen (unsigned chroma).
 * The developer runs with the colour parameters of the last LiveView
 * frame: needs movie LiveView in the clip's mode since boot. */

#include "dryos.h"
#include "fio-ml.h"
#include "edmac.h"
#include "vram.h"
#include "propvalues.h"
#include "gui-common.h"
#include "bmp.h"
#include "timer.h"

/* exit markers in Canon's debug log (dmlog: class 0x82 survives Quiet) */
#define PDX(fmt, ...) DryosDebugMsg(0x82, 15, "PDX " fmt, ## __VA_ARGS__)

extern void dcache_clean_invalidate_range(uint32_t addr, uint32_t size);
extern void dcache_invalidate_range(uint32_t addr, uint32_t size);
extern int sap12_begin(int wr_ch);
extern int sap12_convert(void *src, int row_bytes, void *dst, int px, int rows, const uint32_t *lv, int wr_ch);
extern void sap12_end(void);
extern void sap16_levels(uint32_t *lv, int black, int mx0, int my0);

#define DEV_STATE   0x2B2A4         /* MvDevelopDs state: -0x28 pitch px, +0x10 bpp, -0x10 rows - 8 */
#define LIT_SETUP   0x022AC0DC
#define LIT_START   0x022AC110
#define LIT_CH16ON  0x022AC898
#define ORIG_SETUP  0xE094B4FB
#define ORIG_START  0xE094B6AF
#define ORIG_CH16ON 0xE094B5D9

/* ---- recorded in LiveView ---- */
static uint32_t rec_L[8], rec_a3, rec_start[4], rec_ch16on = 1;
static volatile int rec_setup_n, rec_start_n;
static int rec_dev_w, rec_dev_bpp, rec_dev_rows;

/* ---- the developer's input for a clip ----
 * Clips the size of LiveView's window develop with Canon's entry as
 * LiveView recorded it.  Others get a RAM copy of a Canon geometry
 * (entry word 0 -> 39 words, rea-work scripts/mvdev_geo.py) with the
 * core size and the horizontal strips rewritten: words 22 / 24 / 25 =
 * first strip width / last strip width / strips - 1 (4K 2088 + 1392,
 * 1080p 1160 + 1160; Canon's widest strip 2088), 28 = core rows, 37 / 38
 * = core w x h; the input is the core + 8 (margins 6-9 = 3 3 4 4).
 * Template: 1080p (0xE14EB634, halves) up to 2320 wide, 4K (0xE14EB4FC,
 * 2088 first) above; at most two strips (4176 + 8 wide). */
#define PD_GEO_1080 0xE14EB634
#define PD_GEO_4K   0xE14EB4FC
#define PD_MAX_W    (2 * 2088 + 8)
static int pd_dev_w, pd_dev_rows;   /* the developer's input now (w x rows) */
/* Canon's geometries (core w x h; not the 1:1 pan one): a clip that holds
 * one + 8 uses it as is - 3:2 clips 2336 x 1556 got "developer didn't
 * finish" with our rewritten copy */
static const uint32_t pd_rom_geo[5][3] = {
    { 0xE14EB4FC, 3480, 1952 }, { 0xE14EB76C, 2320, 1546 }, { 0xE14EB634, 2320, 1300 },
    { 0xE14EB6D0, 1952, 1096 }, { 0xE14EB808, 1920, 926 },
};
static uint32_t pd_geo_rom;         /* the Canon geometry used, or 0 */
static uint32_t pd_geo[39];
static int pd_geo_custom;

static void pd_clip_dims(int cw, int ch, int *w, int *rows)
{
    /* up to a little over LiveView's window: LiveView's (crop), Canon's entry */
    if (cw >= rec_dev_w && cw <= rec_dev_w + 64 && ch >= rec_dev_rows && ch <= rec_dev_rows + 32)
    {
        *w = rec_dev_w; *rows = rec_dev_rows;
        return;
    }
    /* the largest Canon geometry the clip holds (+ 8, + a spare row),
     * unless it would cut more than 1/8 of the width or height */
    for (int i = 0; i < 5; i++)
    {
        int gw = pd_rom_geo[i][1] + 8, gh = pd_rom_geo[i][2] + 8;
        if (gw <= cw && gh < ch && gw * 8 >= cw * 7 && gh * 8 >= ch * 7)
        {
            *w = gw; *rows = gh;
            return;
        }
    }
    *w = cw & ~7;
    if (*w > PD_MAX_W) *w = PD_MAX_W;
    *rows = (ch - 1) & ~1;                                  /* a spare row for the G B start */
}

static void hook_setup(uint32_t *L, int a2, int a3)
{
    for (int i = 0; i < 8; i++) rec_L[i] = L[i];
    rec_a3 = a3;
    rec_setup_n++;
    ((void (*)(uint32_t *, int, int)) ORIG_SETUP)(L, a2, a3);
}

static void hook_start(uint32_t *p)
{
    for (int i = 0; i < 4; i++) rec_start[i] = p[i];
    ((void (*)(uint32_t *)) ORIG_START)(p);
    rec_dev_w = MEM(DEV_STATE - 0x28);
    rec_dev_bpp = MEM(DEV_STATE + 0x10);
    rec_dev_rows = MEM(DEV_STATE - 0x10) + 8;
    rec_start_n++;
}

static void hook_ch16on(uint32_t *p)
{
    rec_ch16on = p[0];
    ((void (*)(uint32_t *)) ORIG_CH16ON)(p);
}

/* the per-frame parameter calls (RAM thunk literal -> ROM): r0-r3 and 4
 * stack words of the latest call; naked, some take stack arguments */
#define PF_N 7
static const uint32_t pf_lit[PF_N]  = { 0x022AC8A8, 0x022AC8B0, 0x022AC8B8, 0x022AC8C0, 0x022AC8C8, 0x022AC8D0, 0x022AC8D8 };
static const uint32_t pf_orig[PF_N] = { 0xE094BA13, 0xE094BA17, 0xE094BA23, 0xE094BA27, 0xE094BA2B, 0xE094BA47, 0xE094BA79 };
uint32_t pd_rec[PF_N][8];
volatile uint32_t pd_cnt[PF_N];

#define PD_HOOK(k, orig) \
__attribute__((naked)) static void pd_hook_##k(void) \
{ \
    asm volatile( \
        "push {r4, r5}\n" \
        "ldr r4, =pd_rec + " #k " * 32\n" \
        "stmia r4!, {r0-r3}\n" \
        "ldr r5, [sp, #8]\n"  "str r5, [r4], #4\n" \
        "ldr r5, [sp, #12]\n" "str r5, [r4], #4\n" \
        "ldr r5, [sp, #16]\n" "str r5, [r4], #4\n" \
        "ldr r5, [sp, #20]\n" "str r5, [r4], #4\n" \
        "ldr r4, =pd_cnt + " #k " * 4\n" \
        "ldr r5, [r4]\n" \
        "add r5, r5, #1\n" \
        "str r5, [r4]\n" \
        "pop {r4, r5}\n" \
        "ldr pc, =" #orig "\n" \
        ".ltorg\n" \
    ); \
}
PD_HOOK(0, 0xE094BA13)
PD_HOOK(1, 0xE094BA17)
PD_HOOK(2, 0xE094BA23)
PD_HOOK(3, 0xE094BA27)
PD_HOOK(4, 0xE094BA2B)
PD_HOOK(5, 0xE094BA47)
PD_HOOK(6, 0xE094BA79)
static void (*const pd_hooks[PF_N])(void) = { pd_hook_0, pd_hook_1, pd_hook_2, pd_hook_3, pd_hook_4, pd_hook_5, pd_hook_6 };
static int pd_hooked;

/* ---- the developer in PLAY ---- */

#define PD_COPY 0x1000              /* bytes copied behind each pointer argument */
static uint32_t pd_args[PF_N][8];   /* replayed: pointers replaced by copies */
static void *pd_copy[PF_N][4];

/* power / clock levels, tried in order until a frame develops: Canon's
 * own LvDevMvDevPath powers only domain 1 (list 0x22CEC) besides
 * Startup2's clock; LiveView as a whole has 1, 2, 3, 5; tests 4-10 also
 * used domain 0, clock bit 28 and the gear hold (added while chase was
 * the real problem).  Going back to LiveView hung after a build that
 * always used the last level. */
static const int pd_dom_lists[3][7] = { { 1, 7 }, { 1, 2, 3, 5, 7 }, { 0, 1, 2, 3, 5, 7 } };  /* 7 ends a list */
int play_dev_level = -1;            /* level in use (or last used); readable over USB */
/* lowest level that developed a frame: only the full set ever has
 * (8b2033b3c), and each lower one costs ~1.5 s on the first frame */
static int pd_level_ok = 2;
static int pd_extra;
/* PwrMng's clock gates are plain bits in this word, no use count
 * (e0630fca / e0630ff6 -> e03b5dc0: bit 24; e0631022 / e063104e: bit 28) */
#define PD_CLK_WORD 0x1B828
static uint32_t pd_clk_before;      /* the word before we switched them on */
static struct semaphore *pd_sem;
static volatile int pd_done_n, pd_lock_done;
static int pd_up, pd_failed, pd_frames, pd_wr;
static int pd_powered, pd_clocked, pd_locked, pd_set_up;
static uint8_t *pd_m[3], *pd_src, *pd_o14, *pd_o16;
static char pd_msg[80];

#define SRC_SIZE  (6 * 1024 * 1024)
#define CH14_SIZE (8 * 1024 * 1024)
#define CH16_SIZE (704 * 1024)     /* up to 736 x 480 x 2 = 690 kB; three of them */
#define PD_ENTRY_PTR 0x29278        /* MvDevelopDs entry; see pd_size_ch16 */
static uint32_t pd_entry[20], pd_entry_orig;
static int pd_ow, pd_oh;            /* ch 16's picture size */
/* ch 16's row pitch, px: pd_ow rounded up to 32 (the panel's flip wants a
 * pitch of 32 px multiples, 0xE0560578 bit 0x10; the shown width only
 * even).  When it's more than pd_ow, ch 16's EDMAC gets a skip at each
 * row's end (pd_ch16_pad); pd_no_pad if its layout wasn't plain rows. */
static int pd_pitch, pd_no_pad;
static uint32_t pd_ch16_info[15];   /* ch 16's EDMAC descriptor as the developer set it (PDGEO.BIN) */

static void pd_cbr(void *ctx)  { pd_done_n++; give_semaphore(pd_sem); }
static void pd_abort_cbr(void *ctx) { give_semaphore(pd_sem); }
static void pd_lock_task(void *entry)
{
    LockEngineResources((struct LockEntry *) entry);
    pd_lock_done = 1;
}

static int pd_is_ram(uint32_t v) { return v >= 0x1000 && v < 0x80000000 && (v & 3) == 0; }

/* ---- Canon's GUI layer off while playing ----
 * The compositor (XCM / XOC) mixes source layers over the YUV picture:
 * 0 Canon's GUI (PLAY mode's icons and info), 1 a second Canon layer,
 * then ML's overlay.  Layer 0 is switched off while frames are shown
 * and back on (if it was on) when playback ends.  XOC's enable mask is
 * the word at +4 of the handle *(0x78CE8 + 0xC) (XOC_SetLayerEnable
 * 0xE027679A); edits and the XimrExe after them hold winsys_sem, as
 * Canon's refreshVrmsSurface does.  (A YUV layer of our own instead of
 * the copy showed nothing: f54516452..6108c78c9.) */
extern uint32_t XOC_SetLayerEnable(int p1, int p2, uint32_t layer, int enable);
extern int XimrExe(void *);
extern struct semaphore *winsys_sem;
#define PD_XOC_MASK (MEM(MEM(0x78CE8 + 0xC) + 4))
static int pd_gui_off, pd_gui_was_on;

/* layer 0 alone left Canon's PLAY icons on screen: 0 and 1 now */
#define PD_GUI_LAYERS 3
/* Leaving PLAY (half-shutter) this runs while Canon switches the display
 * over to LiveView: no waiting there for ever on winsys_sem, and no
 * XimrExe (the mask is applied with Canon's own next one); an occasional
 * hang leaving PLAY remained with the GUI restore */
static void pd_gui_layer(int on)
{
    int staying = PLAY_MODE && !lv;
    if (take_semaphore(winsys_sem, staying ? 1000 : 200)) return;
    for (int i = 0; i < 2; i++)
        if (PD_GUI_LAYERS & (1 << i))
            XOC_SetLayerEnable(0, 0, i, on ? (pd_gui_was_on >> i) & 1 : 0);
    if (staying) XimrExe((void *)(MEM(0x78CE8) + 0x10));
    give_semaphore(winsys_sem);
}

/* after each frame: off, again if Canon switched it back on */
static void pd_gui_hide(void)
{
    uint32_t mask = PD_XOC_MASK;
    if (!pd_gui_off) pd_gui_was_on = mask & PD_GUI_LAYERS;
    if (mask & PD_GUI_LAYERS) pd_gui_layer(0);
    if (!pd_gui_off)
    {
        /* With layers 0 / 1 off (mask fffffffd -> fffffffc, PDGUI.TXT)
         * Canon's PLAY icons (SET + movie, the big play button) stayed.
         * Also: stop Canon's GUI refresh (WINSYS dirty bit, as ML does on
         * older models) and clear its layer's bitmap to transparent. */
        canon_gui_disable_front_buffer();
        struct MARV *g = (struct MARV *) MEM(MEM(0x78CE8) + 0x974);
        if (g && g->signature == 0x5652414D && g->bitmap_data && g->width <= 1024 && g->height <= 600)
        {
            memset(g->bitmap_data, 0, g->width * g->height * 4);
            sync_caches();
        }
        take_semaphore(winsys_sem, 0);
        XimrExe((void *)(MEM(0x78CE8) + 0x10));
        give_semaphore(winsys_sem);
    }
    pd_gui_off = 1;
}

static void pd_gui_restore(void)
{
    /* staying in PLAY: Canon redraws its GUI; leaving: no redraw (the
     * new mode draws its own) */
    if (pd_gui_off) canon_gui_enable_front_buffer(PLAY_MODE && !lv);
    if (pd_gui_off && pd_gui_was_on) pd_gui_layer(1);
    pd_gui_off = 0;
}

static int pd_tn;
static int32_t *pd_tlog;
static int pd_row_flip = -1;        /* per playback: 1 = window one row lower than the parity says */
static void pd_show_flush(void);
static void pd_show_task(void *unused);
static void pd_flip_back(void);
static void pd_flip_init(void);
static int pd_flip_ok, pd_flipped;  /* frames shown by flipping the panel; the panel on ours */
static uint8_t *pd_o16b[3];         /* ch 16: developing, waiting to be shown, on screen */
static int pd_sel;
static struct semaphore *pd_sh_go, *pd_sh_idle;
static void pd_down(void)
{
    struct LockEntry *entry = (struct LockEntry *) MEM(0x22CDC);
    PDX("pd_down: show flush");
    pd_show_flush();                                        /* no copy from the buffers about to go */
    PDX("pd_down: flip back %d", pd_flipped);
    pd_flip_back();                                         /* the panel off our buffers */
    PDX("down %d %d %d %d %d", pd_up, pd_set_up, pd_locked, gui_state, lv);
    if (pd_set_up)
    {
        ((void (*)(void)) 0xE094B643)();                    /* disarm */
        while (take_semaphore(pd_sem, 1) == 0);
        ((void (*)(void *, void *)) 0xE094B69D)(pd_abort_cbr, 0);
        int ar = take_semaphore(pd_sem, 1000);
        PDX("abort done %d; B5CD", ar);
        ((void (*)(void)) 0xE094B5CD)();
        ((void (*)(void)) 0xE094B5A5)();
        PDX("connect 48 off, ring flags");
        ConnectReadEDmac(48, 0);                            /* as PLAY mode had it */
        MEM(0x2B274) = 1;                                   /* as LiveView's set-up leaves them */
        MEM(0x2B278) = 1;
        if (pd_entry_orig) { MEM(PD_ENTRY_PTR) = pd_entry_orig; pd_entry_orig = 0; }
        pd_set_up = 0;
    }
    /* Leaving PLAY for LiveView (half-shutter) starts LiveView while we
     * may still be here: it switches the developer's clocks on (plain
     * bits, no count) and waits for our lock.  Switching them off after
     * that left LiveView's developer without a clock: black screen, hang
     * (every player build).  So the clocks / gear go back only while
     * PLAY mode stays, and only what was off before us. */
    int staying = PLAY_MODE && !lv;
    if (pd_extra)
    {
        if (staying) ((void (*)(void)) 0xE03B5D9B)();       /* gear release */
        if (staying && !(pd_clk_before & (1 << 28))) ((void (*)(void)) 0xE063104F)();   /* clock bit 28 off */
        pd_extra = 0;
    }
    PDX("clk %d %08x %08x", staying, pd_clk_before, MEM(PD_CLK_WORD));
    if (pd_locked) UnLockEngineResources(entry);
    if (pd_powered) ((void (*)(const int *)) 0x02247DC1)(pd_dom_lists[play_dev_level]);   /* counted */
    if (pd_clocked && staying && !(pd_clk_before & (1 << 24)))
        ((void (*)(void)) 0xE0630FF7)();                    /* clock bit 24 off */
    pd_clocked = pd_locked = pd_powered = 0;
    for (int k = 0; k < PF_N; k++)
        for (int i = 0; i < 4; i++)
            if (pd_copy[k][i]) { free(pd_copy[k][i]); pd_copy[k][i] = 0; }
    for (int i = 0; i < 3; i++) if (pd_m[i]) { fio_free(pd_m[i]); pd_m[i] = 0; }
    pd_up = 0;
    pd_tn = 0;                                              /* timing log: per playback */
    pd_row_flip = -1;
    if (pd_tlog) { free(pd_tlog); pd_tlog = 0; }
    /* Canon's GUI last, with the developer released: on a half-shutter
     * exit LiveView's start waits for our lock while a GUI redraw here
     * waited for the GUI (the LiveView-return freeze came back) */
    PDX("pd_down: gui restore %d", pd_gui_off);
    pd_gui_restore();
    PDX("pd_down done, clk %08x", MEM(PD_CLK_WORD));
}

static void pd_tlog_write(void);
static int pd_fail(const char *msg)
{
    if (PLAY_MODE && !lv) pd_tlog_write();                  /* the frames up to the failure (no file i/o while leaving PLAY) */
    snprintf(pd_msg, sizeof(pd_msg), "%s", msg);
    printf("play_dev: %s\n", msg);
    pd_down();
    pd_failed = 1;
    return -1;
}

/* (first-frame step log / ch 16 dump: in git history, 2c3c23e1b..) */

/* ch 16 at the screen's size: the developer's Curry resizer takes free
 * 10-bit ratios from the MvDevelopDs entry (*0x29278, ROM 0xE14EB0EC +
 * n * 0x50; display-chain-play.md 6.5): words 13 / 14 horizontal num /
 * den, 15 / 16 vertical, 17 / 19 divisors; size = num * W / den / div.
 * Read at the start (e094b6ae).  A RAM copy with our ratios replaces it
 * for our set-up; LiveView's set-up points it back at ROM. */

static int pd_gcd(int a, int b) { while (b) { int t = a % b; a = b; b = t; } return a; }

/* num / den for out = num * in / den / div, den <= 1023, out exact if it can be */
static void pd_ratio(int in, int out, int div, uint32_t *num, uint32_t *den)
{
    int n = out * div, d = in, g = pd_gcd(n, d);
    n /= g; d /= g;
    if (d > 1023) { n = (n * 1023 + d - 1) / d; d = 1023; }
    *num = n; *den = d;
}

/* an exact ratio out / in (x div), num and den 10-bit; 0 if none */
static int pd_exact(int in, int out, int div, uint32_t *num, uint32_t *den)
{
    int n = out * div, d = in, g = pd_gcd(n, d);
    n /= g; d /= g;
    if (n < 1 || d > 1023 || n > 1023) return 0;
    *num = n; *den = d;
    return 1;
}

/* After the set-up, before the start: *(0x29278) -> a RAM copy of the
 * entry, with (other clip sizes) our geometry, and ch 16's ratios for the
 * largest picture that fits the 720 x 480 screen with the clip's aspect:
 * width a multiple of 32 (it is the panel's pitch when flipped), exact
 * ratios only (a fractional output size shears the picture); horizontal
 * num <= den, both 10-bit.  pd_ow = 0 if none. */
static void pd_size_ch16(void)
{
    uint32_t *e = (uint32_t *) MEM(PD_ENTRY_PTR);
    pd_ow = pd_oh = 0;
    if (!e || ((uint32_t) e & 3)) return;
    for (int i = 0; i < 20; i++) pd_entry[i] = e[i];
    pd_geo_custom = pd_dev_w != rec_dev_w || pd_dev_rows != rec_dev_rows ;
    int W = pd_dev_w - 8 - 2 * (int) e[11], H = pd_dev_rows - 8 - 2 * (int) e[12];
    pd_geo_rom = 0;
    for (int i = 0; i < 5 && pd_geo_custom; i++)
        if (pd_dev_w == (int) pd_rom_geo[i][1] + 8 && pd_dev_rows == (int) pd_rom_geo[i][2] + 8)
            pd_geo_rom = pd_rom_geo[i][0];
    if (pd_geo_rom)
    {
        W = pd_dev_w - 8; H = pd_dev_rows - 8;
        /* a RAM copy with the Bayer phase (word 30: bit 1 = one column
         * over, bit 0 one row; the set-up adjusts it for odd margins) of
         * LiveView's 16:9 geometry, 0: Canon's 3:2 and 1920 x 926 ones
         * have 2 (their readout starts a column over), ML's clips keep
         * the 16:9 phase - a 3:2 clip came out blue as green, green as red */
        for (int i = 0; i < 39; i++) pd_geo[i] = ((const uint32_t *) pd_geo_rom)[i];
        pd_geo[30] = 0;
        pd_entry[0] = (uint32_t) pd_geo;
        pd_entry[11] = pd_entry[12] = 0;
    }
    else if (pd_geo_custom)
    {
        W = pd_dev_w - 8; H = pd_dev_rows - 8;
        const uint32_t *t = (const uint32_t *)(W > 2320 ? PD_GEO_4K : PD_GEO_1080);
        for (int i = 0; i < 39; i++) pd_geo[i] = t[i];
        int s1 = W > 2320 ? 2088 : ((W / 2 + 7) & ~7);
        pd_geo[22] = s1; pd_geo[24] = W - s1; pd_geo[25] = 1;
        pd_geo[28] = H; pd_geo[37] = W; pd_geo[38] = H;
        pd_entry[0] = (uint32_t) pd_geo;
        pd_entry[11] = pd_entry[12] = 0;
    }
    if (W <= 0 || H <= 0 || e[17] < 1 || e[19] < 1) return;
    int tw = W * 480 / H;
    if (tw > 720) tw = 720;
    /* widest first; for each width Canon's divisors, then 2, then 1 (a
     * divisor d allows at most 1/d of the input: 4K LiveView's 4 left
     * 1080p clips 580 wide) */
    const int dl[3] = { (int) e[17], 2, 1 }, dlv[3] = { (int) e[19], 2, 1 };
    const uint32_t *g = (const uint32_t *) pd_entry[0];
    for (int ow = pd_no_pad ? tw & ~31 : tw & ~1; ow >= 128 && !pd_ow; ow -= pd_no_pad ? 32 : 2)
        for (int di = 0; di < 3 && !pd_ow; di++)
        {
            int div_h = dl[di], div_v = dlv[di];
            if (!pd_exact(W, ow, div_h, &pd_entry[13], &pd_entry[14]) || pd_entry[13] > pd_entry[14]) continue;
            /* each horizontal strip scaled to whole pixels too: 4K's
             * 2088 + 1392 at 704 / 3480 gave 422.4 + 281.6 - a sheared,
             * split picture, then a developer timeout */
            uint32_t sd = pd_entry[14] * div_h, sw[3] = { g[22], g[23], g[24] };
            int whole = 1;
            for (int i = 0; i < 3; i++) if (sw[i] * pd_entry[13] % sd) whole = 0;
            if (!whole) continue;
            int oh0 = (ow * H / W) & ~1;
            for (int k = 0; k <= 24; k++)
            {
                int oh = oh0 + ((k & 1) ? -(k + 1) : k);      /* 0, -2, +2, -4, ... */
                if (oh < 64 || oh > 480) continue;
                if (!pd_exact(H, oh, div_v, &pd_entry[15], &pd_entry[16])) continue;
                pd_ow = ow; pd_oh = oh; pd_pitch = (ow + 31) & ~31;
                pd_entry[17] = div_h; pd_entry[19] = div_v;
                break;
            }
        }
    if (!pd_ow) return;
    pd_entry_orig = (uint32_t) e;
    MEM(PD_ENTRY_PTR) = (uint32_t) pd_entry;

}

static int pd_bring_up(int level)
{
    struct LockEntry *entry = (struct LockEntry *) MEM(0x22CDC);
    if (!pd_hooked || !rec_setup_n || !rec_start_n || !entry)
        return pd_fail("no LiveView since boot: start movie LiveView once");
    if (rec_dev_bpp != 12 || rec_dev_w < 64 || rec_dev_w > 8192 || rec_dev_rows < 64 || rec_dev_rows > 6000)
        return pd_fail("LiveView developer isn't 12-bit");
    for (int k = 0; k < PF_N; k++)
        if (!pd_cnt[k]) return pd_fail("no LiveView frame parameters recorded");
    if (MEM(0x22CD0) || lv) return pd_fail("LiveView's developer in use");
    if (!pd_sem) pd_sem = create_named_semaphore("play_dev", 0);

    /* raw in (12-bit packed), full-size developed (ch 14, up to 20 bits a
     * pixel), three ch 16 buffers */
    int sizes[3] = { pd_dev_w * pd_dev_rows * 3 / 2 + 0x10000, pd_dev_w * pd_dev_rows * 5 / 2 + 0x10000, 3 * CH16_SIZE };
    for (int i = 0; i < 3; i++)
        if (!(pd_m[i] = fio_malloc(sizes[i] + 0x1000))) return pd_fail("not enough memory");
    pd_src = UNCACHEABLE(((uintptr_t) pd_m[0] + 0xFFF) & ~0xFFF);
    pd_o14 = UNCACHEABLE(((uintptr_t) pd_m[1] + 0xFFF) & ~0xFFF);
    pd_o16 = UNCACHEABLE(((uintptr_t) pd_m[2] + 0xFFF) & ~0xFFF);
    pd_o16b[0] = pd_o16; pd_o16b[1] = pd_o16 + CH16_SIZE; pd_o16b[2] = pd_o16 + 2 * CH16_SIZE;
    pd_sel = 0;
    if (!pd_sh_go)
    {
        pd_sh_go = create_named_semaphore("play_dev_show", 0);
        pd_sh_idle = create_named_semaphore("play_dev_shown", 1);
        task_create_ex("play_dev_show", 0x1a, 0x1000, pd_show_task, 0, 0);
    }

    /* the parameters: pointer arguments (r0-r3) replaced by copies */
    for (int k = 0; k < PF_N; k++)
        for (int i = 0; i < 8; i++)
        {
            uint32_t v = pd_rec[k][i];
            pd_args[k][i] = v;
            if (i < 4 && pd_is_ram(v) && (pd_copy[k][i] = malloc(PD_COPY)))
            {
                memcpy(pd_copy[k][i], (void *) v, PD_COPY);
                pd_args[k][i] = (uint32_t) pd_copy[k][i];
            }
        }

    play_dev_level = level;
    ((void (*)(const int *)) 0x02247D41)(pd_dom_lists[level]);  /* sub-chip domains on */
    pd_powered = 1;
    pd_clk_before = MEM(PD_CLK_WORD);
    ((void (*)(void)) 0xE0630FCB)();                        /* Startup2 clock (bit 24) */
    pd_clocked = 1;
    if (level >= 2)
    {
        ((void (*)(void)) 0xE0631023)();                    /* clock bit 28 */
        ((void (*)(void)) 0xE03B5D97)();                    /* gear hold */
        pd_extra = 1;
    }

    static const int wr_try[] = { 1, 3, 4, 5, 6 };
    pd_wr = -1;
    for (int i = 0; i < COUNT(wr_try) && pd_wr < 0; i++)
    {
        int r = sap12_begin(wr_try[i]);
        if (r == 0) pd_wr = wr_try[i];
        else if (r == -1) break;
    }
    if (pd_wr < 0) return pd_fail("SAP path busy");

    pd_lock_done = 0;
    task_create("play_dev_lock", 0x1a, 0x1000, pd_lock_task, entry);
    for (int i = 0; i < 200 && !pd_lock_done; i++) msleep(10);
    if (!pd_lock_done) return pd_fail("engine resources held (restart the camera)");
    pd_locked = 1;

    uint32_t L[8];
    for (int i = 0; i < 8; i++) L[i] = rec_L[i];
    L[5] = 0;                                               /* ch 16: plain address */
    /* a 4K clip after another LiveView mode: set up as 4K LiveView does.
     * L[0] is a mode code (PprchCommonDs tables): recorded 4K LiveView
     * {0, 0x30, 0xE, 0x10, 1, 1, 1, 1} a3 9, 1080p the same with L[0] 3.
     * With 1080p's set-up and the 4K geometry the developer timed out
     * before its first frame (Canon's 4K entries have word 1 = 0, all
     * others 1, read by the set-up).  1080p / 3:2 clips after 4K
     * LiveView play with its set-up. */
    if (pd_dev_w == 3488 && pd_dev_rows == 1960) L[0] = 0;
    L[6] = 0;                                               /* no chase */
    ((void (*)(uint32_t *, int, int)) 0xE094B4FB)(L, 1, rec_a3);
    pd_set_up = 1;
    MEM(0x2B274) = 0;                                       /* ch 14: plain address */
    MEM(0x2B278) = 0;
    MEM(0x2B224) = 0;                                       /* pending completions */
    pd_size_ch16();
    if (!pd_ow) return pd_fail("no exact ch 16 size for this clip");
    pd_flip_init();                                         /* needs ch 16's size */
    ((void (*)(void *, void *)) 0xE094B5C3)(pd_cbr, 0);
    uint32_t st[4] = { rec_start[0], rec_start[1], rec_start[2], rec_start[3] };
    ((void (*)(uint32_t *)) 0xE094B6AF)(st);
    pd_frames = 0;
    pd_up = 1;
    return 0;
}

/* ch 16 (640x360 UYVY, signed chroma) -> the 16:9 area of the screen
 * (unsigned chroma), bilinear: nearest-neighbour repeated every ~7th row
 * and pixel pair, visible as steps in bands (first player build) */
/* the copy (when the flip fails): ch 16 into Canon's displayed buffer,
 * chroma signed -> unsigned (bytes 0 and 2 of each UYVY word) */
static void pd_draw(const uint8_t *buf)
{
    struct vram_info *v = get_yuv422_vram();
    if (!v || !v->vram || pd_ow > v->width || pd_oh > v->height || v->pitch < v->width * 2) return;
    int left = ((v->width - pd_ow) / 2) & ~1, top = (v->height - pd_oh) / 2;
    const uint32_t *src = (const uint32_t *) CACHEABLE(buf);
    dcache_invalidate_range((uint32_t) src, pd_pitch * 2 * pd_oh);
    uint8_t *vram = CACHEABLE(v->vram);
    for (int y = 0; y < pd_oh; y++)
    {
        uint32_t *d = (uint32_t *)(vram + (top + y) * v->pitch + left * 2);
        const uint32_t *a = src + y * pd_pitch / 2;
        for (int x = 0; x < pd_ow / 2; x++) d[x] = a[x] ^ 0x00800080;
    }
    dcache_clean_invalidate_range((uint32_t)(vram + top * v->pitch), pd_oh * v->pitch);
}

/* a decoded frame (12-bit LSB-first packed, w x h, crop = its Mem1
 * position) -> developed, on screen.  0 = shown; < 0 = not (the caller
 * draws it another way); after a failure, -1 until play_dev_end. */
/* one frame through SAP and the developer: 0, -1 SAP timed out, -2 no
 * completion */
/* Green phase of a 12-bit LSB-first packed frame at (x0, y0): 1 if the
 * greens are where x + y is odd (from there), 0 if even.  In raw data the
 * two greens of a 2x2 block match diagonally far better than red with
 * blue.  A 3:2 clip came out with blue as green and green as red: its
 * rows started one off from LiveView's (the crop position didn't say). */
static int pd_px(const uint8_t *row, int x)
{
    const uint8_t *b = row + (x >> 1) * 3;
    return (x & 1) ? (b[1] >> 4) | (b[2] << 4) : b[0] | ((b[1] & 15) << 8);
}

static int pd_green_odd(const uint8_t *raw, int row_bytes, int w, int h, int x0, int y0, int black)
{
    /* greens: the brighter diagonal above black (raw green ~2x red /
     * blue).  Diagonal differences failed: a 1080p (binned) clip barely
     * told them apart; 4K (M05-2245) clearly, which flipped it wrongly */
    int64_t se = 0, so = 0;
    int cy = y0 + ((h - y0) / 2 & ~1), cx = (w / 2) & ~1;
    for (int y = cy - 64; y < cy + 64; y++)
    {
        const uint8_t *r = raw + y * row_bytes;
        for (int x = cx - 256; x < cx + 256; x++)
        {
            int v = pd_px(r, x) - black;
            if (((x - x0) + (y - y0)) & 1) so += v; else se += v;
        }
    }
    /* +1 clearly odd, -1 clearly even, 0 unclear */
    return so * 4 > se * 5 && so > 0 ? 1 : se * 4 > so * 5 && se > 0 ? -1 : 0;
}

/* After a developer failure (in PLAY): ML/LOGS/PDGEO.BIN, 32-bit words
 * (rea-work scripts/pd_geo.py): clip w, h, input w, rows, rom geometry,
 * own, frames, ch16 w, h; DEV_STATE - 0x60 .. + 0x40 (40 words); the
 * entry (20);
 * the geometry (39).  A 4K clip through our own geometry showed a
 * sheared, split picture before failing. */
static void pd_geo_dump(int clip_w, int clip_h)
{
    uint32_t *d = malloc(200 * 4);
    if (!d) return;
    int n = 0;
    uint32_t hdr[9] = { clip_w, clip_h, pd_dev_w, pd_dev_rows, pd_geo_rom, pd_geo_custom, pd_frames, pd_ow, pd_oh };
    for (int i = 0; i < 9; i++) d[n++] = hdr[i];
    for (int o = -0x60; o < 0x40; o += 4) d[n++] = MEM(DEV_STATE + o);
    for (int i = 0; i < 20; i++) d[n++] = pd_entry[i];
    for (int i = 0; i < 15; i++) d[n++] = pd_ch16_info[i];
    const uint32_t *g = (const uint32_t *) pd_entry[0];
    for (int i = 0; i < 39; i++) d[n++] = g ? g[i] : 0;
    FILE *f = FIO_CreateFile("ML/LOGS/PDGEO.BIN");
    if (f) { FIO_WriteFile(f, d, n * 4); FIO_CloseFile(f); }
    free(d);
}

/* ch 16 rows pd_pitch apart: the developer programs its EDMAC (channel
 * at DEV_STATE - 0x38) for packed rows, width * 2 bytes each; a plain
 * row layout (xa = row bytes, rows in ya / yb, no offsets) gets off1a =
 * the gap.  Anything else: -1, and the next start keeps widths of 32. */
extern void edmac_set_size(uint32_t ch, struct edmac_info *info);   /* stubs.S, 0xE058096E */

static int pd_ch16_pad(void)
{
    uint32_t ch = MEM(DEV_STATE - 0x38);
    struct edmac_info in = edmac_get_info(ch);
    memcpy(pd_ch16_info, &in, sizeof(pd_ch16_info));
    if (pd_pitch == pd_ow) return 0;
    int row = pd_ow * 2, gap = (pd_pitch - pd_ow) * 2;
    /* two strips side by side (4K: PDGEO2.BIN): xs bytes then off1s to
     * the next row, rows 0..yb; off2b back to the top for the second
     * strip, xb bytes then off1b.  Both gaps grow; the jump back by yb
     * rows of the gap. */
    if (ch <= 0x40 && in.xn == 1 && !in.xa && !in.ya && !in.ys && !in.off1a && !in.off2a && !in.off2s && !in.off3
        && in.xs + in.off1s == (uint32_t) row && in.xb + in.off1b == (uint32_t) row
        && (int) in.off2b == -(int) in.yb * row && in.yb + 1 == (uint32_t) pd_oh)
    {
        in.off1s += gap; in.off1b += gap;
        in.off2b = -(int) in.yb * (row + gap);
    }
    /* one block of plain rows */
    else if (ch <= 0x40 && in.xa == (uint32_t) row && !in.xn && !in.xb && !in.off1a && !in.off1b && !in.off2a && !in.off2b && !in.off3
             && in.ya + 1 + (in.yb ? in.yb + 1 : 0) == (uint32_t) pd_oh)
    {
        in.off1a = gap;
        if (in.yb) in.off2a = gap;
    }
    else
    {
        pd_no_pad = 1;
        return -1;
    }
    edmac_set_size(ch, &in);
    return 0;
}

static int pd_develop(void *raw, int w, int h, int black, int crop_x, int crop_y)
{
    int dev_w = pd_dev_w, dev_rows = pd_dev_rows;
    /* the developer's window: column 0, first row an odd Mem1 row (G B) */
    int oy = ((h - dev_rows) / 2) | 1;
    if (crop_y & 1) oy &= ~1;
    /* the developer's window wants greens where x + y is even (decoded
     * first frames: 1080p M05-1900 and 4K M05-2245 both have them there
     * at row 3, column 0 and play right that way); a row lower if they
     * are clearly on the other diagonal */
    if (pd_row_flip < 0 && w >= 1024 && h >= oy + 160)
        pd_row_flip = pd_green_odd((const uint8_t *) raw, w * 12 / 8, w, h, 0, oy, black) > 0;
    if (pd_row_flip > 0) oy = (oy & 1) ? oy - 1 : oy + 1;
    if (oy < 0 || oy + dev_rows > h) oy = ((h - dev_rows) / 2) & ~1;
    uint32_t lvl[24];
    sap16_levels(lvl, black, crop_x, crop_y + oy);
    int row_bytes = w * 12 / 8;
    int r = sap12_convert((uint8_t *) raw + oy * row_bytes, row_bytes, pd_src, dev_w, dev_rows, lvl, pd_wr);
    sap12_end();
    if (r < 0) return -1;

    uint32_t pan[2] = { 0, 0 };
    uint32_t ad[5] = { (uint32_t) pd_src, (uint32_t) pd_o14, (uint32_t) pd_o16, 0, 0 };
    uint32_t on[1] = { rec_ch16on };
    ((void (*)(uint32_t *)) 0xE094B99D)(pan);
    ((void (*)(uint32_t *)) 0xE094B9E7)(ad);
    ((void (*)(uint32_t *)) 0xE094B5D9)(on);
    ((void (*)(void)) 0xE0958365)();                        /* queue the completion */
    for (int k = 0; k < PF_N; k++)
    {
        uint32_t *a = pd_args[k];
        ((void (*)(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t)) pf_orig[k])
            (a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]);
    }
    if (pd_frames == 0)
    {
        ConnectReadEDmac(48, 9);
        ((void (*)(void)) 0xE094B629)();                    /* arm */
        if (pd_ch16_pad()) return -3;
    }
    while (take_semaphore(pd_sem, 1) == 0);
    int n0 = pd_done_n;
    ((void (*)(int)) 0xE05A244D)(9);                        /* Haidi kick */
    if (take_semaphore(pd_sem, 500) || pd_done_n == n0) return -2;
    pd_frames++;
    return 0;
}

/* a decoded frame (12-bit LSB-first packed, w x h, crop = its Mem1
 * position) -> developed, on screen.  0 = shown; < 0 = not (the caller
 * draws it another way); after a failure, -1 until play_dev_end. */
static int pd_frame_locked(void *raw, int w, int h, int black, int crop_x, int crop_y);
static struct semaphore *pd_mutex;

/* frames (lv_play's worker task) and the end (mlv_play's task) never
 * overlap: a frame after the end brought the developer up again and
 * going back to LiveView froze */
/* Shown at a given time (get_us_clock): developed first, then drawn on
 * the dot by a hardware timer.  Pacing by msleep (11 ms minimum here)
 * before developing handed frames over up to 11 ms late, plus the
 * developer's varying time: uneven frames, fps readings of 23.x. */
static uint64_t pd_due;
static int pd_restart;
/* per-frame timing: due (low 32 bits) and, in us from it: start,
 * developed, woken (timer), drawn, display refresh (0x7FFFFFFF: none
 * within 40 ms).  The first 512 frames of a playback (or those up to a
 * failure) go to ML/LOGS/PDTIME.BIN (rea-work scripts/pd_time.py) */
#define PD_TN 512
#define PD_TW 6
static void pd_tlog_write(void)
{
    if (!pd_tlog || !pd_tn || pd_tn > PD_TN) return;      /* > : already written */
    FILE *f = FIO_CreateFile("ML/LOGS/PDTIME.BIN");
    if (f) { FIO_WriteFile(f, pd_tlog, pd_tn * PD_TW * 4); FIO_CloseFile(f); }
}
uint32_t play_dev_busy_us;          /* last frame: develop (the copy runs in pd_show_task) */

/* ---- due time: a hardware timer per ch 16 buffer, armed when the frame
 * is handed over.  PDTIME.BIN: armed late (after developing) its wait
 * ended a constant ~9.5 ms after expiry; armed ~25 ms ahead, on time
 * (learnt delay ~0). ---- */
static struct semaphore *pd_tick[3];
static uint64_t pd_expiry[3];
static int pd_armed[3];
static int32_t pd_wake_late = 500;
static void pd_tick_cbr(int last_expiry, void *priv) { give_semaphore(pd_tick[(int) priv]); }

static void pd_arm(int k)
{
    pd_armed[k] = 0;
    while (take_semaphore(pd_tick[k], 1) == 0);
    uint64_t now = get_us_clock();
    int64_t d = (int64_t)(pd_due - now) - pd_wake_late;
    if (d < 300) return;
    int t = SetHPTimerAfterNow((int) d, pd_tick_cbr, pd_tick_cbr, (void *) k);
    if (t & 1) return;
    pd_expiry[k] = now + d;
    pd_armed[k] = 1;
}

/* (A wait for the LCD's refresh through Canon's one-shot display callback
 * on interrupt 0x2F - slot 0x14134 + 0x60, armed with 0xE00E2FAC(0, 0x2F,
 * 0xE00E4155, 0) - never fired in PLAY: that interrupt marks an applied
 * display update (localSetUpdateOSDVram), not every refresh.  Tear-free
 * needs a buffer flip: DISP_SetImgRepVramParameter 0xE055F960 +
 * DISP_UpdateImgRepVram 0xE055F9A0, as LiveView's delivDispVram does;
 * rea-work notes/display-chain-play.md.) */

/* ---- the panel's picture buffer flipped to ours, as LiveView does each
 * frame and PLAY once per image (GRAPHICS_RefreshImage 0xE053D53E ->
 * 0xE0416236): DISP_SetImgRepVramParameter(info) then
 * DISP_UpdateImgRepVram(out, cbr, arg); the dispVramCtrl task latches it
 * at the panel's next refresh and calls cbr: no tearing.  info as PLAY's
 * (dmlog logs/playpanel: "1 736 480 0 0 0 0 / 720 480 601 0_255 0"):
 * [0] 1, [1] out 0 (panel), [2] address, [3] pitch 736, [4] rows,
 * [5] x, [6] y, [7] / [8] screen x / y, [9] w, [10] h, [11] colour (0 709,
 * 1 601: PLAY's), [12] range (0 = 0..255), [13]-[15] 0.  ch 16's 736 x 414
 * goes in at screen y 33. ---- */
uint32_t play_dev_csc = 1;          /* [11] of our frames: 1 = BT.601 as PLAY (0 = 709) */
int play_dev_flip = 1;              /* 0: copy into Canon's buffer instead (tears) */
static struct semaphore *pd_flipped_sem;
static uint32_t pd_play_vram;       /* Canon's PLAY picture buffer, given back at the end */
static void pd_flip_cbr(void *arg) { give_semaphore(pd_flipped_sem); }

static int pd_flip_to(uint32_t addr, int pitch, int rows, int win_x, int win_w, int screen_x, int screen_y, uint32_t csc, int wait_ms)
{
    uint32_t info[16] = { 1, 0, addr, pitch, rows, win_x, 0, screen_x, screen_y, win_w, rows, csc, 0, 0, 0, 0 };
    if (((int (*)(uint32_t *)) 0xE055F961)(info)) return -1;                  /* DISP_SetImgRepVramParameter */
    while (take_semaphore(pd_flipped_sem, 1) == 0);
    if (((int (*)(int, void (*)(void *), void *)) 0xE055F9A1)(0, pd_flip_cbr, 0)) return -2;   /* DISP_UpdateImgRepVram */
    if (wait_ms && take_semaphore(pd_flipped_sem, wait_ms)) return -3;
    return 0;
}

static void pd_flip_init(void)
{
    uint32_t v = MEM(0xB090) ? MEM(MEM(0xB090) + 0xAC) : 0;   /* DV_VRAM_PANEL */
    pd_play_vram = v;
    pd_flipped = 0;
    pd_flip_ok = play_dev_flip && pd_pitch <= 736 && pd_oh <= 480 && v >= 0x80000000 && !(v & 0xFF);
}

/* Canon's PLAY buffer back (before ours go); staying in PLAY: waited for */
static void pd_flip_back(void)
{
    if (!pd_flipped) return;
    pd_flip_to(pd_play_vram, 736, 480, 0, 720, 0, 0, 1, (PLAY_MODE && !lv) ? 200 : 0);
    pd_flipped = 0;
}

/* ---- showing: a task of its own, so a frame's copy to the screen (7 ms)
 * overlaps the next frame's develop.  Each frame waits for its due time,
 * then for the LCD's refresh, then is copied top to bottom (7 ms, well
 * ahead of the panel's ~16 ms scan if the refresh marks its start: no
 * tear). ---- */
static volatile int pd_sh_k, pd_sh_restart, pd_sh_stop;
static volatile uint64_t pd_sh_due, pd_sh_t0, pd_sh_devd, pd_sh_t1;
static uint64_t pd_frame_t0;        /* this frame's hand-over (pd_sh_t0 once it is shown) */
int play_dev_fps_x10, play_dev_late10, play_dev_late17;
static uint64_t pd_shown[25];
static int pd_shown_n;
static void pd_draw(const uint8_t *buf);
static void pd_gui_hide(void);

void play_dev_stats_reset(void)
{
    play_dev_fps_x10 = play_dev_late10 = play_dev_late17 = 0;
    pd_shown_n = 0;
}

static void pd_show_task(void *unused)
{
    for (;;)
    {
        if (take_semaphore(pd_sh_go, 1000)) continue;
        int k = pd_sh_k;
        uint64_t due = pd_sh_due;
        if (pd_flip_ok && !pd_sh_stop)
        {
            /* chroma signed -> unsigned, in place, before the due time */
            uint32_t *p = (uint32_t *) CACHEABLE(pd_o16b[k]);
            int n = pd_pitch / 2 * pd_oh;
            dcache_invalidate_range((uint32_t) p, n * 4);
            for (int i = 0; i < n; i++) p[i] ^= 0x00800080;
            dcache_clean_invalidate_range((uint32_t) p, n * 4);
        }
        uint64_t t0 = get_us_clock();
        if (due && pd_armed[k])
        {
            int waiting = (int64_t)(pd_expiry[k] - t0) > 0;
            take_semaphore(pd_tick[k], (int)((int64_t)(due - t0) / 1000) + 50);
            if (waiting)
            {
                int32_t m = (int32_t)(get_us_clock() - pd_expiry[k]);
                if (m >= 0 && m < 20000) pd_wake_late += (m - pd_wake_late) / 4;
            }
        }
        pd_armed[k] = 0;
        uint64_t t_woke = get_us_clock();
        int shown = 0;
        if (!pd_sh_stop && PLAY_MODE && !lv)
        {
            if (pd_flip_ok)
            {
                /* the frame before stays on screen until this one is
                 * latched: its buffer is free once we return */
                /* ch 16: pd_ow wide in rows pd_pitch apart; centred on the
                 * 720 x 480 screen */
                int ww = pd_ow > 720 ? 720 : pd_ow;
                int r = pd_flip_to((uint32_t) CACHEABLE(pd_o16b[k]), pd_pitch, pd_oh, ((pd_ow - ww) / 2) & ~1, ww,
                                   ((720 - ww) / 2) & ~1, ((480 - pd_oh) / 2) & ~1, play_dev_csc, 100);
                if (r == 0) pd_flipped = 1;
                else { pd_flip_ok = 0; printf("play_dev: flip failed %d, copying\n", r); }
            }
            else pd_draw(pd_o16b[k]);
            pd_gui_hide();
            shown = 1;
        }
        uint64_t t1 = get_us_clock();
        if (shown)
        {
            /* over the last 24 frames; a pause or seek (a gap) starts
             * again.  Not at each restart: a clip faster than the player
             * restarts every few frames, which kept the rate at 0 */
            if (pd_shown_n && t1 - pd_shown[(pd_shown_n - 1) % 25] > 300000) pd_shown_n = 0;
            pd_shown[pd_shown_n % 25] = t1;
            int k = MIN(pd_shown_n, 24);
            if (k >= 4)
            {
                uint64_t dt = t1 - pd_shown[(pd_shown_n - k) % 25];
                if (dt) play_dev_fps_x10 = (int)(k * 10000000ULL / dt);
            }
            pd_shown_n++;
            if (!pd_sh_restart && due)
            {
                if ((int64_t)(t1 - due) > 10000) play_dev_late10++;
                if ((int64_t)(t1 - due) > 17000) play_dev_late17++;
            }
        }
        if (due && shown && pd_tn < PD_TN)
        {
            if (!pd_tlog) pd_tlog = malloc(PD_TN * PD_TW * 4);
            if (pd_tlog)
            {
                int32_t *e = pd_tlog + pd_tn * PD_TW;
                e[0] = (int32_t) due; e[1] = (int32_t)(pd_sh_t0 - due); e[2] = (int32_t)(pd_sh_devd - due);
                e[3] = (int32_t)(t_woke - due); e[4] = (int32_t)(t1 - due);
                e[5] = (int32_t)(pd_sh_t1 - due);       /* developer free again (next frame may start) */
                if (++pd_tn == PD_TN) { pd_tlog_write(); pd_tn = PD_TN + 1; }
            }
        }
        give_semaphore(pd_sh_idle);
    }
}

/* the show task done with its frame (before buffers go / LiveView) */
static void pd_show_flush(void)
{
    if (!pd_sh_idle) return;
    pd_sh_stop = 1;
    if (take_semaphore(pd_sh_idle, 300) == 0) give_semaphore(pd_sh_idle);
}

int play_dev_frame_at(void *raw, int w, int h, int black, int crop_x, int crop_y, uint64_t due, int restart)
{
    take_semaphore(pd_mutex, 0);
    pd_due = due;
    pd_restart = restart;
    uint64_t t0 = get_us_clock();
    pd_frame_t0 = t0;
    if (due) pd_arm(pd_sel);
    int r = pd_frame_locked(raw, w, h, black, crop_x, crop_y);
    pd_due = 0;
    play_dev_busy_us = (uint32_t)(get_us_clock() - t0);
    give_semaphore(pd_mutex);
    return r;
}

int play_dev_frame(void *raw, int w, int h, int black, int crop_x, int crop_y)
{
    return play_dev_frame_at(raw, w, h, black, crop_x, crop_y, 0, 0);
}

static int pd_frame_locked(void *raw, int w, int h, int black, int crop_x, int crop_y)
{
    if (pd_failed) return -1;
    if (!PLAY_MODE || lv)
    {
        /* leaving PLAY: off now, before LiveView needs the developer */
        PDX("frame after leaving PLAY");
        if (pd_up) pd_down();
        snprintf(pd_msg, sizeof(pd_msg), "left PLAY mode");
        return -1;
    }
    int dw, dr;
    pd_clip_dims(w, h, &dw, &dr);
    if (dw < 256 || dr < 128)
    {
        snprintf(pd_msg, sizeof(pd_msg), "clip %dx%d too small", w, h);
        return -2;
    }
    if (pd_up && (dw != pd_dev_w || dr != pd_dev_rows)) pd_down();   /* another clip size */
    if (!pd_up) { pd_dev_w = dw; pd_dev_rows = dr; }
    /* the lowest power level that develops (see pd_dom_lists) */
    for (int level = pd_level_ok >= 0 ? pd_level_ok : 0; ; level++)
    {
        if (!pd_up && pd_bring_up(level)) return -1;
        int r = pd_develop(raw, w, h, black, crop_x, crop_y);
        if (r == 0) break;
        if (pd_frames > 0 || level >= 2)
        {
            char m[80];
            /* short: the status line is cut at ~45 characters */
            snprintf(m, sizeof(m), "%s %dx%d %s f%d", r == -1 ? "SAP timeout" : r == -3 ? "ch16 layout" : "dev timeout",
                     pd_dev_w, pd_dev_rows, pd_geo_rom ? "rom" : pd_geo_custom ? "own" : "lv", pd_frames);
            if (PLAY_MODE && !lv) pd_geo_dump(w, h);
            return pd_fail(m);
        }
        /* ch 16 not plain rows: the dump says how; again with widths of 32 */
        if (r == -3 && PLAY_MODE && !lv) pd_geo_dump(w, h);
        pd_down();                                          /* first frame failed: more power */
    }
    if (pd_level_ok < 0 || play_dev_level < pd_level_ok) pd_level_ok = play_dev_level;
    /* to the show task (done with the frame before: its buffer is the
     * other one); the next frame develops into the other buffer */
    uint64_t devd = get_us_clock();
    if (take_semaphore(pd_sh_idle, 500)) return pd_fail("display task stuck");
    pd_sh_devd = devd;              /* the show task is done with the last frame's values now */
    pd_sh_t1 = get_us_clock();
    pd_sh_k = pd_sel; pd_sh_due = pd_due; pd_sh_restart = pd_restart; pd_sh_t0 = pd_frame_t0;
    pd_sh_stop = 0;
    give_semaphore(pd_sh_go);
    pd_sel = (pd_sel + 1) % 3;
    pd_o16 = pd_o16b[pd_sel];
    return 0;
}

/* playback finished: the developer off, LiveView's state as it was */
void play_dev_end(void)
{
    PDX("play_dev_end");
    take_semaphore(pd_mutex, 0);
    PDX("play_dev_end: mutex");
    if (pd_up) pd_down();
    pd_failed = 0;
    give_semaphore(pd_mutex);
}

/* the developer's input for a clip of cw x ch; 0 if no LiveView recorded */
int play_dev_geometry_for(int cw, int ch, int *w, int *rows, int *bpp)
{
    pd_clip_dims(cw, ch, w, rows);
    *bpp = rec_dev_bpp;
    return rec_start_n != 0;
}

const char *play_dev_message(void)
{
    return pd_msg;
}

int play_dev_available(void)
{
    return pd_hooked;
}

static void play_dev_init(void *unused)
{
    pd_mutex = create_named_semaphore("play_dev_mx", 1);
    pd_tick[0] = create_named_semaphore("play_dev_tick0", 0);
    pd_tick[1] = create_named_semaphore("play_dev_tick1", 0);
    pd_tick[2] = create_named_semaphore("play_dev_tick2", 0);
    pd_flipped_sem = create_named_semaphore("play_dev_flip", 0);
    int ok = MEM(LIT_SETUP) == ORIG_SETUP && MEM(LIT_START) == ORIG_START && MEM(LIT_CH16ON) == ORIG_CH16ON;
    for (int k = 0; k < PF_N; k++) ok &= MEM(pf_lit[k]) == pf_orig[k];
    if (!ok) return;
    MEM(LIT_SETUP) = (uint32_t) hook_setup | 1;
    MEM(LIT_START) = (uint32_t) hook_start | 1;
    MEM(LIT_CH16ON) = (uint32_t) hook_ch16on | 1;
    for (int k = 0; k < PF_N; k++) MEM(pf_lit[k]) = (uint32_t) pd_hooks[k] | 1;
    sync_caches();
    pd_hooked = 1;
}

INIT_FUNC("play_dev", play_dev_init);
