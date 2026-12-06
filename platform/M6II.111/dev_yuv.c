/* M6 Mark II: where Canon's full-size developed LiveView picture is.
 *
 * MvDevelopDs writes it through EDMAC ch 14 (a ring of 4 buffers, slots
 * 0xE0..0xE3; 2320 x 1300 in 1080p, 3480 x 1952 in 4K), next to the
 * 640 x 360 display copy (ch 16) the screen is made from.  The ring slot
 * goes to the channel, the address doesn't - but Canon's per-frame struct
 * for the stage carries both: the RAM LiveView job (FUN_022c6f64, RAM code)
 * fills {read, ch14 address, ch16 address, ch14 slot, ch16 slot} from its
 * resources (param_2 +4 +8 +0xC +0x14 +0x18) and passes it through the RAM
 * thunk at 0x022AC844 (literal 0x022AC848 = 0xE094B9E7, the stage's
 * per-frame start FUN_e094b9e6) to FUN_e0959ec2, which programs ch 14 /
 * ch 16.
 *
 * We point that literal at a wrapper that records the struct, then calls
 * Canon's function.  Magic Zoom (zebra.c) reads the previous frame's
 * buffer.  The literal is checked before it's changed; it's RAM code
 * Canon copied at boot (ROM 0xE1539B58 -> 0x0223B000), no MMU page. */

#include "dryos.h"
#include "propvalues.h"

#define DEV_START_LIT   0x022AC848
#define DEV_START_ORIG  0xE094B9E7

static void (*const dev_start_orig)(uint32_t *) = (void *) DEV_START_ORIG;

/* the latest frames' ch 14 address / slot (index: frame count & 1) */
volatile uint32_t m6ii_dev_addr[2];
volatile uint32_t m6ii_dev_slot[2];
volatile uint32_t m6ii_dev_frames;
volatile uint32_t m6ii_dev_last[5];      /* the whole struct, for probing */
int m6ii_dev_hook_state;                 /* 1 installed, -1 literal unexpected */

/* playback test (pb_dev_test.c): when set, the developer reads its raw
 * input from here instead of Mem1 (p[0], ch 48's base address) */
volatile uint32_t m6ii_dev_src_override = 0;
volatile uint32_t m6ii_dev_src_live = 0;     /* the last p[0] from Canon */

/* SAP develop test (sap_conv_test.c): called on a copy of p before each
 * developer start, so it can change p[0] and ch 48's set-up in the same
 * frame */
void (*volatile m6ii_dev_pre_cb)(uint32_t *p) = 0;

static void dev_start_hook(uint32_t *p)
{
    uint32_t q[5];
    if (p)
    {
        m6ii_dev_src_live = p[0];
        void (*cb)(uint32_t *) = m6ii_dev_pre_cb;
        if (m6ii_dev_src_override || cb)
        {
            for (int i = 0; i < 5; i++) q[i] = p[i];
            if (m6ii_dev_src_override) q[0] = m6ii_dev_src_override;
            if (cb) cb(q);
            p = q;
        }
    }
    if (p)
    {
        uint32_t n = m6ii_dev_frames + 1;
        m6ii_dev_addr[n & 1] = p[1];
        m6ii_dev_slot[n & 1] = p[3];
        for (int i = 0; i < 5; i++)
        {
            m6ii_dev_last[i] = p[i];
        }
        m6ii_dev_frames = n;
    }
    dev_start_orig(p);
}

/* the buffer the stage finished one frame ago (not the one being written),
 * or 0 if unknown */
uint32_t m6ii_dev_prev_buffer(void)
{
    uint32_t n = m6ii_dev_frames;
    if (n < 2 || m6ii_dev_hook_state != 1)
    {
        return 0;
    }
    return m6ii_dev_addr[(n - 1) & 1];
}

static void dev_yuv_init(void *unused)
{
    if (MEM(DEV_START_LIT) != DEV_START_ORIG)
    {
        m6ii_dev_hook_state = -1;
        return;
    }
    MEM(DEV_START_LIT) = (uint32_t) dev_start_hook | 1;
    sync_caches();
    m6ii_dev_hook_state = 1;
}

INIT_FUNC("dev_yuv", dev_yuv_init);

/* The previous frame of MvDevelopDs's full-size output, for Magic Zoom.
 * Layout (dump of 1080p LiveView, 2026-11-25, scripts/dev_yuv_probe.py):
 * UYVY with signed chroma in tiles of 128 x 32 pixels (8 kB, 256-byte
 * rows); a tile row holds ceil(w / 128) tiles rounded up to 4 (2320 -> 20),
 * and odd tile rows swap the tile pairs: tile (tx, ty) is number
 * ty * n + (tx ^ ((ty & 1) << 1)).  Size = the window RawPro develops
 * (m6ii_lv_dev_window), movie LiveView only.  1 and the frame, or 0. */
int m6ii_dev_frame(uint32_t *addr, int *w, int *h, int *tiles_x)
{
    extern int m6ii_lv_dev_window(int *x, int *y, int *w, int *h);
    if (!lv || !is_movie_mode())
    {
        return 0;
    }
    uint32_t a = m6ii_dev_prev_buffer();
    int x, y;
    if (!a || !m6ii_lv_dev_window(&x, &y, w, h))
    {
        return 0;
    }
    *addr = (uint32_t) UNCACHEABLE(a);
    *tiles_x = (((*w + 127) / 128) + 3) & ~3;
    return 1;
}
