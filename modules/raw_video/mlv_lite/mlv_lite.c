/**
 * RAW recording. Similar to lv_rec, with some different internals:
 * 
 * - buffering strategy:
 *      - group the frames in contiguous chunks, up to 32MB, to maximize writing speed
 *        (speed profile depends on buffer size: http://www.magiclantern.fm/forum/index.php?topic=5471 )
 *      - always write if there's something to write, even if that means using a small buffer
 *        (this minimizes idle time for the writing task, keeps memory free in the startup phase,
 *        and has no impact on the sustained write speeds
 *      - always choose the largest unused chunk => this maximizes the sustained writing speed 
 *        (small chunks will only be used in extreme situations, to squeeze the last few frames)
 *      - use any memory chunks that can contain at least one video frame
 *        (they will only be used when recording is about to stop, so no negative impact in sustained write speed)
 * 
 * - edmac_copy_rectangle: we can crop the image and trim the black borders!
 * - edmac operation done outside the LV task (in background, synchronized)
 * - on buffer overflow, it stops or skips frames (user-selected)
 * - using generic raw routines, no hardcoded stuff (should be easier to port)
 * - only for RAW in a single file (do one thing and do it well)
 * - goal #1: 1920x1080 on 1000x cards (achieved and exceeded, reports say 1920x1280 continuous!)
 * - goal #2: maximize number of frames for any given resolution + buffer + card speed configuration
 *   (see buffering strategy; I believe it's close to optimal, though I have no idea how to write a mathematical proof for it)
 */

/*
 * Copyright (C) 2013 Magic Lantern Team
 * 
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 * 
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 * 
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the
 * Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor,
 * Boston, MA  02110-1301, USA.
 */

#define __MLV_LITE_C__

#include <module.h>
#include <dryos.h>
#include <property.h>
#include <bmp.h>
#include <menu.h>
#include <config.h>
#include <math.h>
#include <cropmarks.h>
#include <screenshot.h>
#include "../../lv_rec/lv_rec.h"
#include "edmac.h"
#include "edmac-memcpy.h"
#include "../../file_man/file_man.h"
#include "patch.h"
#include "lvinfo.h"
#include "beep.h"
#include "raw.h"
#include "crx_enc.h"
#include "raw_layout.h"
#include "zebra.h"
#include "focus.h"
#include "lens.h"
#include "focus.h"
#include "fps.h"
#include "../mlv_rec/mlv.h"
#include "../mlv_rec/mlv_rec_interface.h"
#include "../rate_fit.h"
#include "../../trace/trace.h"
#include "powersave.h"
#include "shoot.h"
#include "fileprefix.h"
#include "timer.h"
#include "ml-cbr.h"
#include "../../silent/lossless.h"
#include "ml-cbr.h"

THREAD_ROLE(RawRecTask);            /* our raw recording task */
THREAD_ROLE(ShootTask);             /* polling CBR */

static GUARDED_BY(GuiMainTask) int show_graph = 0;
static GUARDED_BY(GuiMainTask) int show_edmac = 0;

/* from mlv_play module */
extern WEAK_FUNC(ret_0) void mlv_play_file(char *filename);

/* from raw.c, DIGIC 8 only */
extern WEAK_FUNC(ret_0) int raw_lv_get_bpp_reverts();

/* camera-specific tricks */
static int cam_eos_m = 0;
static int cam_5d2 = 0;
static int cam_50d = 0;
static int cam_500d = 0;
static int cam_550d = 0;
static int cam_6d = 0;
static int cam_600d = 0;
static int cam_650d = 0;
static int cam_7d = 0;
static int cam_7d2 = 0;
static int cam_70d = 0;
static int cam_700d = 0;
static int cam_60d = 0;
static int cam_100d = 0;
static int cam_1100d = 0;

static int cam_5d3 = 0;
static int cam_5d3_113 = 0;
static int cam_5d3_123 = 0;

/**
 * resolution (in pixels) should be multiple of 16 horizontally (see http://www.magiclantern.fm/forum/index.php?topic=5839.0)
 * furthermore, resolution (in bytes) should be multiple of 8 in order to use the fastest EDMAC flags ( http://magiclantern.wikia.com/wiki/Register_Map#EDMAC ),
 * which copy 16 bytes at a time, but only check for overflows every 8 bytes (can be verified experimentally)
 * => if my math is not broken, this traslates to resolution being multiple of 32 pixels horizontally
 * use roughly 10% increments
 **/

static const int resolution_presets_x[] = {  640,  960,  1280,  1600,  1920,  2240,  2560,  2880,  3072,  3520,  4096,  5796 };
#define  RESOLUTION_CHOICES_X CHOICES("640","960","1280","1600","1920","2240","2560","2880","3072","3520","4096","5796")

static const int aspect_ratio_presets_num[]      = {   5,    4,    3,       8,      25,     239,     235,      22,    2,     185,     16,    5,    3,    4,    12,    1175,    1,    1 };
static const int aspect_ratio_presets_den[]      = {   1,    1,    1,       3,      10,     100,     100,      10,    1,     100,      9,    3,    2,    3,    10,    1000,    1,    2 };
static const char * aspect_ratio_choices[] =       {"5:1","4:1","3:1","2.67:1","2.50:1","2.39:1","2.35:1","2.20:1","2:1","1.85:1", "16:9","5:3","3:2","4:3","1.2:1","1.175:1","1:1","1:2"};

/* config variables */

CONFIG_INT("raw.video.enabled", raw_video_enabled, 0);

#define CARD_COUNT 2
static int is_card_spanning_possible = 0;
static CONFIG_INT("raw.card_spanning", card_spanning, 0);

static CONFIG_INT("raw.res_x", resolution_index_x, 4);
static CONFIG_INT("raw.res_x_fine", res_x_fine, 0);
static CONFIG_INT("raw.aspect.ratio", aspect_ratio_index, 10);

static CONFIG_INT("raw.write.speed", measured_write_speed, 0);
static int measured_write_speeds[CARD_COUNT] = {0};

/* largest single card write: 32M-512K (CFDMA writes up to FFFF sectors) */
#define MAX_WRITE_SIZE (0xFFFE * 512)
static int measured_compression_ratio = 0;

static CONFIG_INT("raw.pre-record", pre_record, 0);
static int pre_record_triggered = 0;    /* becomes 1 once you press REC twice */
static int pre_record_num_frames = 0;   /* how many frames we should pre-record */
static int pre_record_first_frame = 0;  /* first frame index from pre-recording buffer */

static CONFIG_INT("raw.rec-trigger", rec_trigger, 0);
#define REC_TRIGGER_HALFSHUTTER_START_STOP 1
#define REC_TRIGGER_HALFSHUTTER_HOLD 2
#define REC_TRIGGER_HALFSHUTTER_PRE_ONLY 3

static CONFIG_INT("raw.dolly", dolly_mode, 0);
#define FRAMING_CENTER (dolly_mode == 0)
#define FRAMING_PANNING (dolly_mode == 1)

static CONFIG_INT("raw.preview", preview_mode, 0);
#define PREVIEW_AUTO   (preview_mode == 0)
#define PREVIEW_CANON  (preview_mode == 1)
#define PREVIEW_ML     (preview_mode == 2)
#define PREVIEW_HACKED (preview_mode == 3)

static CONFIG_INT("raw.warm.up", warm_up, 0);
/* -1: the camera's default, set at init (on where the card goes into speed
 * class recording mode, whose slow start the warm-up is for) */
static CONFIG_INT("raw.start.warmup", start_warmup, -1);
static CONFIG_INT("raw.take.log", take_log, 0);
static CONFIG_INT("raw.use.srm.memory", use_srm_memory, 1);
static CONFIG_INT("raw.small.hacks", small_hacks, 1);

static CONFIG_INT("raw.h264.proxy", h264_proxy_menu, 0);
static CONFIG_INT("raw.sync_beep", sync_beep, 1);
static CONFIG_INT("raw.write.idx", write_idx, 0);

static CONFIG_INT("raw.output_format", output_format, 3);
#define OUTPUT_14BIT_NATIVE 0
#define OUTPUT_12BIT_UNCOMPRESSED 1
#define OUTPUT_10BIT_UNCOMPRESSED 2
#define OUTPUT_14BIT_LOSSLESS 3
#define OUTPUT_12BIT_LOSSLESS 4
#define OUTPUT_AUTO_BIT_LOSSLESS 5
extern WEAK_FUNC(ret_0) int crx_enc_available(void);
extern WEAK_FUNC(ret_0) int crx_enc_ready(void);
extern WEAK_FUNC(ret_1) int raw_lv_can_redirect(void);
extern WEAK_FUNC(ret_0) int crx_enc_setup(int width, int height, int bits, int pitch_px, int lossy);
extern WEAK_FUNC(ret_0) int crx_enc_frame(void *src, int x_off, void *out, int out_max, int *enc_us, int *copy_us);

static int ps_take = 0;             /* this take records the 1:1 source (see below) */

/* DIGIC 8: Canon's CR3 encoder (src/crx_enc.c), lossless or C-RAW, on the
 * LV raw stream (LSB-first for it); a separate setting, as output_format
 * picks the depth */
static CONFIG_INT("raw.crx", crx_compress, 0);
/* (1:1 takes are always CR3-coded, by Canon's own 2-tile jobs) */
#define OUTPUT_CRX ((crx_compress || ps_take) && crx_enc_available())
static int crx_last_enc_us = 0;     /* last frame: time in the encoder */
static int crx_last_copy_us = 0;    /* last frame: copying its output */
static int crx_sum_enc_us = 0, crx_sum_copy_us = 0, crx_max_us = 0, crx_frames = 0;
#define OUTPUT_COMPRESSION (output_format>2 || OUTPUT_CRX)

extern WEAK_FUNC(ret_0) int crx_copy_parts(uint8_t *dst, uint32_t n, const uint32_t *addrs, const uint32_t *sizes);
extern WEAK_FUNC(ret_0) void crx_enc_done(void);
/* M6II: LiveView in movie / photo mode with the dial on photo (platform
 * lv_mode.c); 1 when done */
extern WEAK_FUNC(ret_0) int lv_set_movie_mode(int movie);
#define LV_MODE_SWITCH ((thunk) lv_set_movie_mode != (thunk) ret_0)
/* raw takes from photo mode (raw_photo_rec_task): off for now.  The switch
 * to movie LiveView works and takes record, but LiveView froze during the
 * take and the switch back didn't restart it (camera unresponsive). */
#define PHOTO_MODE_TAKES 0
static volatile int photo_take = 0;         /* this take switched LiveView from photo mode */
static volatile int photo_switching = 0;    /* REC in photo mode: switching to movie LiveView */
#include "preshoot.h"
extern WEAK_FUNC(ret_0) int preshoot_take_get(struct preshoot_take *take);
extern WEAK_FUNC(ret_0) void preshoot_take_set_crop(int width, int height);
extern WEAK_FUNC(ret_1) int preshoot_mode_start(void);
extern WEAK_FUNC(ret_0) void preshoot_mode_stop(void);
extern WEAK_FUNC(ret_1) int preshoot_movie_enable(int x0, int width, int y0, int height, int bits, int (*frame_cbr)(uint32_t handle));
extern WEAK_FUNC(ret_0) void preshoot_movie_disable(void);
extern WEAK_FUNC(ret_0) int preshoot_movie_frame(void);
extern WEAK_FUNC(ret_0) void preshoot_movie_release(uint32_t handle);
extern WEAK_FUNC(ret_0) void preshoot_movie_stats(int *started, int *skipped, int *failed, int *wrong_depth, int *resets);
extern WEAK_FUNC(ret_0) int preshoot_movie_race(int *v);
extern WEAK_FUNC(ret_0) void preshoot_movie_set_lossless(int on);
extern WEAK_FUNC(ret_0) int preshoot_set_23976(int on);
static int ps_canon_started = 0;
/* 1:1 crop takes (core preshoot.c, src/preshoot.h): a sensor-mode
 * module (d8_modes) chooses the source, the band (its Readout) and the
 * rate (preshoot_take_config); the crop comes from RAW video's own
 * Resolution and Aspect ratio within the band, its depth from Data format
 * and its coding from Compression (always CR3: C-RAW unless lossless).
 * Canon's 1:1 frame is 5376 x 3560 with optical black in columns 0..143
 * and rows 0..71.  REC switches movie LiveView to Canon's 1:1 mode (PoCom
 * MechalessStart, once the card is warm), REC stops it. */
static struct preshoot_take ps_cfg;     /* the next take's band */
static int ps_next_x0, ps_next_y0, ps_next_w, ps_next_h;    /* the next take's crop */
static void raw_menu_refresh(void);
static void ps_next_crop(void)
{
    /* centred, x0 and width in 16 px (as Canon's encoder jobs), height in 8 */
    int w = MIN(resolution_presets_x[resolution_index_x] + res_x_fine, ps_cfg.width) & ~15;
    w = MAX(w, 64);
    int num = aspect_ratio_presets_num[aspect_ratio_index];
    int den = aspect_ratio_presets_den[aspect_ratio_index];
    int h = MIN(w * den / num, ps_cfg.height) & ~7;
    h = MAX(h, 64);
    ps_next_w = w;
    ps_next_h = h;
    ps_next_x0 = ps_cfg.x0 + (((ps_cfg.width - w) / 2) & ~15);
    ps_next_y0 = ps_cfg.y0 + (((ps_cfg.height - h) / 2) & ~1);
    preshoot_take_set_crop(w, h);
}
static int ps_cfg_on(void)
{
    int on = preshoot_take_get(&ps_cfg);
    if (on)
    {
        ps_next_crop();
    }
    return on;
}
#define one_to_one  ps_cfg_on()
#define MOVIE_1TO1_SOURCE (is_movie_mode() && one_to_one)
static int ps_movie = 0;            /* this take: the movie mode 1:1 source */
static int ps_bits = 14;            /* this take's */
static int ps_w = 5232, ps_h = 2192, ps_x0 = 144, ps_y0 = 720;     /* this take's */
#define PS_W_MAX    5232
#define PS_W        (ps_take ? ps_w : (ps_cfg_on(), ps_next_w))
#define PS_H        (ps_take ? ps_h : (ps_cfg_on(), ps_next_h))
#define PS_X0       (ps_take ? ps_x0 : (ps_cfg_on(), ps_next_x0))
#define PS_Y0       (ps_take ? ps_y0 : (ps_cfg_on(), ps_next_y0))
/* 14, 12 or 10 from Data format (the lossless-JPEG formats: their container) */
#define PS_BITS     (ps_take ? ps_bits : bpp_container[output_format])
/* source of lossy (C-RAW) takes: Canon's pipeline after its defect
 * correction and digital gain ("DEFOE": 1:1 takes' EDMAC ch 1) or its head
 * (HEAD: before gain and correction, Mem1).  So far 1:1 takes record DEFOE
 * (no full-size HEAD in the 1:1 mode) and ordinary takes HEAD.  Hot pixels
 * Canon's defect map doesn't list are left to post. */
static CONFIG_INT("raw.lossy.source", lossy_src, 0);
#define LOSSY_SRC_HEAD  (lossy_src == 1)
static int ps_fps = 23976;          /* this take's, x1000 */
/* compressed 14-bit 2.39:1 frames were 7-10 MB: 11 MB, scaled to the
 * crop height and depth */
/* C-RAW (0) or lossless (1, Canon's full RAW job: CRX tiles, no DWT) */
static int ps_lossless = 0;         /* this take's */
#define PS_LOSSLESS (ps_take ? ps_lossless : crx_compress == 1)
/* lossless: bounded by the uncompressed size (headers, worst case) */
#define PS_MAX_FRAME (PS_LOSSLESS ? PS_W * PS_H * PS_BITS / 8 + (1 << 16) \
                                  : (11 << 20) / 2192 * PS_H / 12 * (PS_BITS - 2) / (PS_W_MAX / 16) * (PS_W / 16))
#define PS_LV_GAP_MS 2000           /* LiveView off this long ends a take */
#define PS_PENDING  8               /* frames between the callback and the copy */
#define PS_PARTS    200
static struct ps_frame
{
    int slot;
    uint32_t n, hdr_size;
    uint32_t addr[PS_PARTS], size[PS_PARTS];
    uint32_t handle;                /* movie mode: ours to give back */
} ps_pending[PS_PENDING];
static volatile uint32_t ps_pend_head = 0, ps_pend_tail = 0;
static int ps_started_cbr = 0;      /* MLV_REC_EVENT_STARTED sent */
/* Sound starts with the first frame, but Canon's sound input takes ~220 ms
 * to open, and players line sound and picture up at their starts: frames
 * captured before the sound runs are not recorded.  A frame's encode ends
 * ~50 ms after it was captured (a clap test: the sound 49 ms before the
 * frame's timestamp); its VIDF timestamp is moved back by that. */
#define PS_ENC_LATENCY_US 50000
static volatile uint64_t ps_sound_t0 = 0;  /* when STARTED returned, 0 = not yet */

/* the first seconds of each recording, printed to the console when it
 * stops early (M6II CRX takes could stop within ~1 s of starting): when
 * each frame was captured, compressed and written */
#define TL_EVENTS 384
#define TL_MS 8000      /* warm-up (up to 5 s) plus the first frames */
static struct { int ms; char type; int a, b, c; } tl[TL_EVENTS];
static volatile int tl_n = 0;
static int tl_t0 = 0;
/* M6II: image sensor temperature (PROP_IMAGE_TEMP, deg C + 128; core
 * PROP_EFIC_TEMP) at REC, for the take log */
extern int efic_temp;
static int tl_temp0 = 0;
#define SENSOR_CELSIUS(t) (is_camera("M6II", "1.1.1") && (t) ? (t) - 128 : -999)
static int tl_early_stop = 0;

/* take start, step by step into Canon's debug log (dmlog), to see where a
 * take start stops (task context only) */
#define TAKE_STEP(name) DryosDebugMsg(0, 15, "mlv_lite step %s %d", name, get_ms_clock() - tl_t0)

static void tl_add(char type, int a, int b, int c)
{
    int ms = get_ms_clock() - tl_t0;
    if (ms > TL_MS)
    {
        return;
    }
    if (type == 'R' || type == 'W' || type == 'w' || type == 'P')
    {
        /* task context only: also into Canon's debug log, between the
         * card driver's messages (dmlog) */
        char t[2] = { type, 0 };
        DryosDebugMsg(0, 15, "mlv_lite tl %d %s %d %d", ms, t, a, b);
    }
    uint32_t old = cli();
    if (tl_n < TL_EVENTS)
    {
        tl[tl_n].ms = ms;
        tl[tl_n].type = type;
        tl[tl_n].a = a;
        tl[tl_n].b = b;
        tl[tl_n].c = c;
        tl_n++;
    }
    sei(old);
}

static void tl_print(int early_stop, int named);

/* container BPP (variable for uncompressed, always 14 for lossless JPEG) */
static const int bpp_container[] = { 14, 12, 10, 14, 14, 14, 14, 14, 14 };

/* "fake" lower bit depths using digital gain (for lossless JPEG) */
//static const int bpp_digi_gain[] = { 14, 14, 14, 14, 12, 11, 10,  9,  8 };

/* DIGIC 8 native layout (LSB-first): the LV raw stream as Canon's CR3
 * encoder reads it.  The camera packs at the depth output_format asks for
 * (EDMAC pack unit) while recording; Canon's LV depth is the most it can
 * send.  Only CRX takes record it (the encoder's input). */
#define NATIVE_LAYOUT   (raw_get_layout() == RAW_LAYOUT_LSB)
/* DIGIC 8 Mem1 can also pack in ML's own layout (Canon's setting there;
 * checked at 14, 12 and 10 bit): uncompressed takes must use it (a take
 * fails if the camera stays LSB-first), CRX takes stay LSB-first.  A
 * no-op where the layout is fixed. */
extern WEAK_FUNC(ret_0) void raw_lv_request_layout(int layout);

/* a function, since some callers have a raw_info parameter hiding the global */
static int native_bpp();

#define BPP     (NATIVE_LAYOUT ? native_bpp() : bpp_container[output_format])
#define BPP_D   (raw_digital_gain_ok() ? bpp_digital_gain() : 14)

static int bpp_digital_gain()
{
    if (output_format <= OUTPUT_14BIT_LOSSLESS)
    {
        return 14;
    }

    if (output_format == OUTPUT_12BIT_LOSSLESS)
    {
        return 12;
    }

    /* auto, depending on ISO */
    /* 5D3 noise levels (raw_diag, dark frame, 1/50, ISO 100-25600, ~50C):
     * octave code to get recommendations (copy/paste):
     * see https://theory.uchicago.edu/~ejm/pix/20d/tests/noise/noise-p3.html (third figure)
           isos   = [100 200 400 800 1600 3200 6400 12800 25600];
           noises = [6.7 6.9 7.1 7.8  9.0 11.7 16.8  33.6  66.7];   % 3x3 (1080p; 720p is very close)
           noisez = [6.1 6.4 7.1 8.6 11.8 18.4 31.4  62.5 123.5];   % 1:1 (5x zoom, crop modes)
           divide = [1 4 8 16 32 64];
           for i = 1:6,
               fullhd = [log2(2**14/divide(i)), isos(noises/divide(i) < 2.5 & noises/divide(i) > 0.49 )]
               crop11 = [log2(2**14/divide(i)), isos(noisez/divide(i) < 2.5 & noisez/divide(i) > 0.49 )]
           end
     */

    int sampling_x   = raw_capture_info.binning_x + raw_capture_info.skipping_x;
    int sampling_y   = raw_capture_info.binning_y + raw_capture_info.skipping_y;
    int is_crop = (sampling_x == 1 && sampling_y == 1);

    if (lens_info.raw_iso == 0)
    {
        /* no auto ISO, please */
        return 11;
    }

    if (lens_info.iso_analog_raw <= (is_crop ? ISO_400 : ISO_800))
    {
        return 11;
    }

    if (lens_info.iso_analog_raw <= (is_crop ? ISO_1600 : ISO_3200))
    {
        return 10;
    }

    if (lens_info.iso_analog_raw <= (is_crop ? ISO_3200 : ISO_6400))
    {
        return 9;
    }

    return 8;
}

static int raw_digital_gain_ok()
{
    if (output_format > OUTPUT_14BIT_LOSSLESS)
    {
        /* fixme: not working in modes with higher resolution */
        /* the numbers here are an upper bound that should cover all models */
        /* our hi-res crop_rec modes will go higher than these limits, so this heuristic should be OK */
        int default_width  = (lv_dispsize > 1) ? 3744 : 2080;
        int default_height = (lv_dispsize > 1) ? 1380 : video_mode_fps <= 30 ? 2080 : 728;

        if (raw_info.width > default_width || raw_info.height > default_height)
        {
            return 0;
        }
    }

    /* no known contraindications */
    /* note: temporary overrides such as half-shutter
     * are handled in setup_bit_depth_digital_gain */
    return 1;
}

/* Recording Status Indicator Options */
#define INDICATOR_OFF        0
#define INDICATOR_IN_LVINFO  1
#define INDICATOR_ON_SCREEN  2
#define INDICATOR_RAW_BUFFER 3

/* auto-choose the indicator style based on global draw settings */
/* GD off: only "on screen" works, obviously */
/* GD on: place it on the info bars to be minimally invasive */
#define indicator_display (show_graph ? INDICATOR_RAW_BUFFER : get_global_draw() ? INDICATOR_IN_LVINFO : INDICATOR_ON_SCREEN)

/* state variables */
static struct semaphore *settings_sem = NULL;

/* fixme: resolution parameters are updated from multiple tasks */
/* (though they do not run all at the same time) */
static GUARDED_BY(settings_sem) int res_x = 0;
static GUARDED_BY(settings_sem) int res_y = 0;
static GUARDED_BY(settings_sem) int max_res_x = 0;
static GUARDED_BY(settings_sem) int max_res_y = 0;
static GUARDED_BY(settings_sem) float squeeze_factor = 0;
static GUARDED_BY(settings_sem) int max_frame_size = 0;
static GUARDED_BY(settings_sem) int frame_size_uncompressed = 0;
static GUARDED_BY(settings_sem) int configured_max_frame_size = 0;
static GUARDED_BY(settings_sem) int configured_fullres_buf_size = 0;
static GUARDED_BY(settings_sem) int configured_pre_recording_settings = 0;

static GUARDED_BY(LiveViewTask) int skip_x = 0;
static GUARDED_BY(LiveViewTask) int skip_y = 0;

/* first row of the recorded area: skip_y rounded down to a whole Bayer
 * row pair, counted from the active area (which starts on a red row; on
 * M6II that is row 1 of the LV frame) */
#define CROP_Y0 (skip_y - ((skip_y - raw_info.active_area.y1) & 1))
static GUARDED_BY(LiveViewTask) int frame_offset_x = 0;
static GUARDED_BY(LiveViewTask) int frame_offset_y = 0;
static GUARDED_BY(GuiMainTask)  int frame_offset_delta_x = 0;
static GUARDED_BY(GuiMainTask)  int frame_offset_delta_y = 0;

#define RAW_IDLE      0
#define RAW_PREPARING 1
#define RAW_RECORDING 2
#define RAW_FINISHING 3
#define RAW_PRE_RECORDING 4

static volatile int raw_recording_state = RAW_IDLE;

#define RAW_IS_IDLE      (raw_recording_state == RAW_IDLE)
#define RAW_IS_PREPARING (raw_recording_state == RAW_PREPARING)
#define RAW_IS_RECORDING (raw_recording_state == RAW_RECORDING || \
                          raw_recording_state == RAW_PRE_RECORDING)
#define RAW_IS_FINISHING (raw_recording_state == RAW_FINISHING)

/* while recording: what the camera sends (raw_info follows the hardware);
 * when idle, the camera is at Canon's depth: show what we will ask for */
static int native_bpp()
{
    if (RAW_IS_IDLE)
    {
        return MIN(bpp_container[output_format], raw_info.bits_per_pixel);
    }
    return raw_info.bits_per_pixel;
}

#define VIDF_HDR_SIZE 64

/* one video frame */
struct frame_slot
{
    void* ptr;          /* image data */
    int size;           /* total size, including overheads (VIDF, padding);
                           max_frame_size for uncompressed data, lower for compressed */
    int payload_size;   /* size effectively used by image data */
    int frame_number;   /* from 0 to n */
    int is_meta;        /* when used by some other module and does not contain VIDF, disables consistency checks used for video frame slots */
    enum {
        SLOT_FREE,          /* available for image capture */
        SLOT_RESERVED,      /* it may become available when resizing the previous slots */
        SLOT_CAPTURING,     /* in progress */
        SLOT_LOCKED,        /* locked by some other module */
        SLOT_FULL,          /* contains fully captured image data */
        SLOT_WRITING        /* it's being saved to card */
    } status;
};

static GUARDED_BY(settings_sem) struct memSuite * shoot_mem_suite = 0;  /* memory suite for our buffers */
static GUARDED_BY(settings_sem) struct memSuite * srm_mem_suite = 0;

static GUARDED_BY(settings_sem) void * fullsize_buffers[2];         /* original image, before cropping, double-buffered */
static GUARDED_BY(LiveViewTask) int fullsize_buffer_pos = 0;        /* which of the full size buffers (double buffering) is currently in use */

// Protect frame slots and the write queue, for card spanning
static struct semaphore *write_queue_sem = NULL;

static volatile                 struct frame_slot slots[1023];      /* frame slots */
static GUARDED_BY(settings_sem) int total_slot_count = 0;           /* how many frame slots we have (including the reserved ones) */
static GUARDED_BY(settings_sem) int valid_slot_count = 0;           /* total minus reserved */
static GUARDED_BY(LiveViewTask) int capture_slot = -1;              /* in what slot are we capturing now (index) */
static volatile                 int force_new_buffer = 0;           /* if some other task decides it's better to search for a new buffer */

/* 1:1 takes (ps_take): Canon's encoder hands each frame over with its size
 * known, so frames don't need worst-case slots.  Each gets a slot of its
 * exact size, appended to a ring over the memory chunks; the writer frees
 * them oldest first, and the space is reused from there.  With worst-case
 * slots (max_frame_size) and 4-6 MB frames in 13 MB slots, the space left
 * by shrinking rarely added up to a whole slot again: 16:9 takes buffered
 * only 6-9 frames.
 * A few small ordinary slots come first, for mlv_snd's audio blocks
 * (mlv_rec_get_free_slot).  Unused ring slots: SLOT_RESERVED, ptr 0. */
#define PS_RING_REGIONS     16
#define PS_AUDIO_SLOTS      4
#define PS_AUDIO_SLOT_SIZE  (2 << 20)
static int ps_ring = 0;                 /* this take's slots are a ring */
static int ps_ring_first = 0;           /* index of the first ring slot */
static int ps_ring_nreg = 0;
static struct { void *base; uint32_t size; uint32_t start; } ps_ring_reg[PS_RING_REGIONS];
static uint32_t ps_ring_total = 0;      /* bytes in all regions */
static uint64_t ps_ring_head = 0;       /* next allocation: bytes since the take started */
static uint32_t ps_ring_head_at = 0;    /* the same, within the ring (0 .. total - 1) */
static uint64_t ps_ring_pos[COUNT(slots)];  /* where each live ring slot starts */
static uint32_t ps_ring_at[COUNT(slots)];   /* the same, within the ring */
static int ps_ring_last_size = 0;       /* last frame's slot size, for free estimates */

/* 1:1 takes start Canon's 1:1 mode before the card warm-up: frames are
 * encoded but not recorded, to measure the rate the take will need; the
 * warm-up then waits until the card writes that fast (PS_READY_MS) */
#define PS_MEAS_FRAMES      16
static volatile int ps_measuring = 0;
static volatile int ps_meas_n = 0;      /* frames measured */
static volatile int ps_meas_size[PS_MEAS_FRAMES];
/* ordinary CRX takes use the ring too (slots reserved worst-case at vsync,
 * shrunk to the frame once encoded); their warm-up measures frames the
 * compress task encodes into the ring's start (CRX_MEASURE_MSG) */
#define CRX_MEASURE_MSG     0x40000000
static volatile int crx_measure_pending = 0;


static GUARDED_BY(LiveViewTask) int writing_queue[COUNT(slots)+1];  /* queue of completed frames (slot indices) waiting to be saved */
static GUARDED_BY(LiveViewTask) int writing_queue_tail = 0;         /* place captured frames here */
static GUARDED_BY(RawRecTask)   int writing_queue_head = 0;         /* extract frames to be written from here */ 

static GUARDED_BY(LiveViewTask) int frame_count = 0;                /* how many frames we have processed */
static GUARDED_BY(LiveViewTask) int skipped_frames = 0;             /* how many frames we had to drop (only done during pre-recording) */
static GUARDED_BY(RawRecTask)   int chunk_frame_count[CARD_COUNT] = {0};          /* how many frames in the current file chunk */
static volatile                 int buffer_full = 0;                /* true when the memory becomes full */
       GUARDED_BY(RawRecTask)   char *raw_movie_filename = NULL;      /* file name for current (or last) movie */
static GUARDED_BY(RawRecTask)   int raw_movie_file_created = 0;       /* this take created raw_movie_filename */
static GUARDED_BY(RawRecTask)   char chunk_filename[CARD_COUNT][FIO_MAX_PATH_LENGTH] = {0};          /* file name for current movie chunk */
static GUARDED_BY(RawRecTask)   int64_t written_total[CARD_COUNT] = {0};          /* how many bytes we have written in this movie */
static GUARDED_BY(RawRecTask)   int64_t written_chunk[CARD_COUNT] = {0};          /* same for current chunk */
static GUARDED_BY(RawRecTask)   int writing_time[CARD_COUNT] = {0};               /* time spent by raw_video_rec_task in FIO_WriteFile calls */
static GUARDED_BY(RawRecTask)   int idle_time[CARD_COUNT] = {0};                  /* time spent by raw_video_rec_task doing something else */
static volatile                 uint32_t edmac_active = 0;
static volatile                 uint32_t skip_frames = 0;

/* for compress_task */
static struct msg_queue * compress_mq = 0;
static volatile int compress_stopped = 0;   /* compress_task has seen the stop message */

static GUARDED_BY(RawRecTask)   mlv_file_hdr_t file_hdr[CARD_COUNT];
static GUARDED_BY(RawRecTask)   mlv_rawi_hdr_t rawi_hdr;
static GUARDED_BY(RawRecTask)   mlv_rawc_hdr_t rawc_hdr;
static GUARDED_BY(RawRecTask)   mlv_idnt_hdr_t idnt_hdr;
static GUARDED_BY(RawRecTask)   mlv_expo_hdr_t expo_hdr;
static GUARDED_BY(RawRecTask)   mlv_lens_hdr_t lens_hdr;
static GUARDED_BY(RawRecTask)   mlv_rtci_hdr_t rtci_hdr;
static GUARDED_BY(RawRecTask)   mlv_wbal_hdr_t wbal_hdr;
static GUARDED_BY(LiveViewTask) mlv_vidf_hdr_t vidf_hdr;
static GUARDED_BY(RawRecTask)   uint64_t mlv_start_timestamp = 0;
       GUARDED_BY(RawRecTask)   uint32_t raw_rec_trace_ctx = TRACE_ERROR;

static int raw_rec_should_preview(void);

/* old mlv_rec interface stuff here */
struct msg_queue *mlv_block_queue = NULL;
/* registry of all other modules CBRs */
static cbr_entry_t registered_cbrs[32];


/* allow modules to set how many frames should be skipped */
void mlv_rec_skip_frames(uint32_t count)
{
    skip_frames = count;
}

/* register a callback function that is called when one of the events specified happens.
   event can be a OR'ed list of the events specified in mlv_rec_interface.h
 */
uint32_t mlv_rec_register_cbr(uint32_t event, event_cbr_t cbr, void *ctx)
{
    if(RAW_IS_RECORDING)
    {
        return 0;
    }
    
    uint32_t ret = 0;
    uint32_t old_int = cli();
    for(int pos = 0; pos < COUNT(registered_cbrs); pos++)
    {
        if(registered_cbrs[pos].cbr == NULL)
        {
            registered_cbrs[pos].event = event;
            registered_cbrs[pos].cbr = cbr;
            registered_cbrs[pos].ctx = ctx;
            ret = 1;
            break;
        }
    }
    sei(old_int);
    
    return ret;
}

/* unregister the specified CBR from all registered events */
uint32_t mlv_rec_unregister_cbr(event_cbr_t cbr)
{
    if(RAW_IS_RECORDING)
    {
        return 0;
    }
    
    uint32_t ret = 0;
    uint32_t old_int = cli();
    for(int pos = 0; (registered_cbrs[pos].cbr != NULL) && (pos < COUNT(registered_cbrs)); pos++)
    {
        /* is this the callback routine to be unregistered? */
        if(registered_cbrs[pos].cbr == cbr)
        {
            /* if so, just shift all entries below one entry up. this keeps a void-less list with all CBRs to improve performance */
            int32_t remaining = COUNT(registered_cbrs) - pos - 1;
            
            registered_cbrs[pos].cbr = NULL;
            
            if(remaining > 0)
            {
                memcpy(&registered_cbrs[pos], &registered_cbrs[pos + 1], remaining * sizeof(cbr_entry_t));
                registered_cbrs[COUNT(registered_cbrs)-1].ctx = NULL;
                ret = 1;
                break;
            }
        }
    }
    sei(old_int);
    
    return ret;
}

/* call registered callbacks for the events specified */
static void mlv_rec_call_cbr(uint32_t event, mlv_hdr_t *hdr)
{
    for(int pos = 0; (registered_cbrs[pos].cbr != NULL) && (pos < COUNT(registered_cbrs)); pos++)
    {
        /* there is still a possible race condition - if a module unregisters it's CBR during this function being called.
           while this is unlikely to ever happen (all current modules register their CBRs upon init and not within a CBR,
           this is still something that should be hardened. locks might be a bit too expensive.
           copying every entry to stack also a bit costly, but will cause other side effects.
        */
        if(registered_cbrs[pos].event & event)
        {
            registered_cbrs[pos].cbr(event, registered_cbrs[pos].ctx, hdr);
        }
    }
}

/* helper to write a MLV block into a FILE* and return if successful */
static int32_t mlv_write_hdr(FILE* f, mlv_hdr_t *hdr)
{
    mlv_rec_call_cbr(MLV_REC_EVENT_BLOCK, hdr);

    uint32_t written = FIO_WriteFile(f, hdr, hdr->blockSize);

    return written == hdr->blockSize;
}

/* return details about allocated slot */
void mlv_rec_get_slot_info(int32_t slot, uint32_t *size, void **address)
{
    if(slot < 0 || slot >= total_slot_count)
    {
        *address = NULL;
        *size = 0;
        return;
    }
    
    *address = slots[slot].ptr;
    *size = slots[slot].size;
}

/* this can be called from anywhere to get a free memory slot. must be submitted using mlv_rec_release_slot() */
int32_t mlv_rec_get_free_slot()
{
    int32_t ret = -1;
    
    for (int i = 0; (i < total_slot_count) && (ret == -1); i++)
    {
        uint32_t old_int = cli();
        if (slots[i].status == SLOT_FREE)
        {
            slots[i].status = SLOT_LOCKED;
            ret = i;
        }
        sei(old_int);
    }
    
    return ret;
}

/* mark a previously with mlv_rec_get_free_slot() allocated slot for being reused or written into the file */
void mlv_rec_release_slot(int32_t slot, uint32_t write)
{
    if(slot < 0 || slot >= total_slot_count)
    {
        return;
    }

    if(write)
    {
        /* at the end of a take, drop trailing NULL blocks (mlv_snd: the
         * unused audio blocks of its slots, ~19 MB per clip); a slot with
         * nothing else isn't written.  Not while recording: a shortened
         * slot would come back as a reserved remnant, not a whole slot */
        uint32_t used = slots[slot].size;
        int trim = RAW_IS_FINISHING;
        if (trim)
        {
            used = 0;
        }
        for (uint32_t off = 0; trim && off + sizeof(mlv_hdr_t) <= (uint32_t) slots[slot].size; )
        {
            mlv_hdr_t *hdr = (mlv_hdr_t *)(slots[slot].ptr + off);
            if (hdr->blockSize < sizeof(mlv_hdr_t) || off + hdr->blockSize > (uint32_t) slots[slot].size)
            {
                /* not a block chain: keep the slot as it is */
                used = slots[slot].size;
                break;
            }
            off += hdr->blockSize;
            if (memcmp(hdr->blockType, "NULL", 4) != 0)
            {
                used = off;
            }
        }
        if (used == 0)
        {
            slots[slot].status = SLOT_FREE;
            return;
        }
        slots[slot].size = used;

        uint32_t old_int = cli();
        slots[slot].status = SLOT_FULL;
        slots[slot].is_meta = 1;
        writing_queue[writing_queue_tail] = slot;
        INC_MOD(writing_queue_tail, COUNT(writing_queue));
        sei(old_int);
    }
    else
    {
        slots[slot].status = SLOT_FREE;
    }
}

/* Frame rate metadata, measured (no rounding to standard rates): all of a
 * take's VIDF timestamps are fitted against the frame index (from the time
 * gaps, so frames that weren't recorded don't bias it); mlv_snd reports the
 * audio clock measured against the same clock (get_us_clock).  At the end
 * the header gets fps = video rate x 48000 / audio rate - what keeps a
 * player that runs the audio at its nominal sample rate in sync - or the
 * video rate alone without sound.  Nom / denom with denom 1000000. */
#define FPS_META_DENOM 1000000
static struct rate_fit vfit;
static uint64_t vfit_last_us = 0;
static uint32_t vfit_index = 0;
static double vfit_period_us = 0;
static int vfit_audio_mhz = 0;      /* from mlv_snd at STOPPING: measured, mHz (0 = no sound) */
static int vfit_audio_nominal = 0;  /* and the nominal sample rate (WAVI), Hz */
static int vfit_audio_err_ppm = 0;  /* and its standard error */

static void vfit_reset(int fps_x1000)
{
    rate_fit_reset(&vfit);
    vfit_last_us = 0;
    vfit_index = 0;
    vfit_period_us = fps_x1000 > 0 ? (double) 1000000000 / fps_x1000 : (double) 41708;
    vfit_audio_mhz = 0;
    vfit_audio_nominal = 0;
    vfit_audio_err_ppm = 0;
}

/* a frame recorded at t_us (VIDF timestamp) */
static void vfit_add(uint64_t t_us)
{
    if (vfit.n)
    {
        /* frame periods since the last recorded frame */
        double dt = (double) (t_us - vfit_last_us);
        int steps = (int) (dt / vfit_period_us + (double) 0.5);
        vfit_index += MAX(steps, 1);
    }
    rate_fit_add(&vfit, vfit_index, t_us);
    vfit_last_us = t_us;
    if (vfit.n >= 16 && (vfit.n & 15) == 0)
    {
        /* follow the measured period (configurable frame timers) */
        double p = rate_fit_period_us(&vfit);
        if (p > 0)
        {
            vfit_period_us = p;
        }
    }
}

void mlv_rec_set_audio_rate(int nominal_hz, int measured_mhz, int err_ppm)
{
    vfit_audio_nominal = nominal_hz;
    vfit_audio_mhz = measured_mhz;
    vfit_audio_err_ppm = err_ppm;
}

/* fps x FPS_META_DENOM for the header; 0 if not measured */
static uint32_t vfit_meta_fps(double *video_fps, double *audio_hz)
{
    double v = rate_fit_rate(&vfit);
    double a = vfit_audio_mhz / (double) 1000;
    *video_fps = v;
    *audio_hz = a;
    if (v <= 0)
    {
        return 0;
    }
    /* relative to the audio clock only when that is measured well: a few
     * 0.5 s chunks of a short take gave offsets of up to 2000 ppm, varying
     * from take to take (a real clock offset doesn't) */
    double dev_ppm = (a > 0 && vfit_audio_nominal > 0) ? (a / vfit_audio_nominal - 1) * (double) 1000000 : 0;
    int audio_ok = a > 0 && vfit_audio_nominal > 0 && vfit_audio_err_ppm > 0 && vfit_audio_err_ppm <= 50 &&
                   dev_ppm > -500 && dev_ppm < 500;
    double meta = audio_ok ? v * vfit_audio_nominal / a : v;
    return (uint32_t) (meta * FPS_META_DENOM + (double) 0.5);
}

/* set the timestamp relative to recording start */
void mlv_rec_set_rel_timestamp(mlv_hdr_t *hdr, uint64_t timestamp)
{
    hdr->timestamp = timestamp - mlv_start_timestamp;
}

/* queuing of blocks from other modules */
uint32_t mlv_rec_queue_block(mlv_hdr_t *hdr)
{
    mlv_set_timestamp(hdr, mlv_start_timestamp);
    msg_queue_post(mlv_block_queue, (uint32_t) hdr);
    
    return 1;
}

static inline int pre_recording_buffer_full()
{
    /* fixme: not very accurate with variable frame sizes */
    return 
        raw_recording_state == RAW_PRE_RECORDING &&
        frame_count - pre_record_first_frame >= pre_record_num_frames;
}

static inline int pre_recorded_frames()
{
    return (raw_recording_state == RAW_PRE_RECORDING)
        ? frame_count - pre_record_first_frame
        : 0;
}

static void refresh_cropmarks()
{
    if (lv_dispsize > 1 || raw_rec_should_preview() || !raw_video_enabled)
    {
        reset_movie_cropmarks();
    }
    else if (one_to_one)
    {
        /* 1:1 takes: the sensor-mode module draws the crop */
        return;
    }
    else
    {
        int x = RAW2BM_X(skip_x);
        int y = RAW2BM_Y(skip_y);
        int w = RAW2BM_DX(res_x);
        int h = RAW2BM_DY(res_y);
        
        set_movie_cropmarks(x, y, w, h);
    }
}

static int calc_res_y(int res_x, int max_res_y, int num, int den, float squeeze)
{
    int res_y;
    
    if (squeeze != 1.0f)
    {
        /* image should be enlarged vertically in post by a factor equal to "squeeze" */
        res_y = (int)(roundf(res_x * den / num / squeeze) + 1);
    }
    else
    {
        /* assume square pixels */
        res_y = (res_x * den / num + 1);
    }
    
    res_y = MIN(res_y, max_res_y);

    if (OUTPUT_COMPRESSION)
    {
        /* no W*H alignment restrictions in this case */
        /* just make sure res_y is even */
        return res_y & ~1;
    }

    /* res_x * res_y must be modulo 16 bytes */
    switch (MOD(res_x * BPP / 8, 8))
    {
        case 0:     /* res_x is modulo 8 bytes, so res_y must be even */
            return res_y & ~1;

        case 4:     /* res_x is modulo 4 bytes, so res_y must be modulo 4 as well */
            return res_y & ~3;
        
        case 2:
        case 6:     /* res_x is modulo 2 bytes, so res_y must be modulo 8 */
            return res_y & ~7;

        default:    /* should be unreachable */
            return res_y & ~15;
    }
}

/* fixme: called from many tasks */
static REQUIRES(LiveViewTask)
void update_cropping_offsets()
{
    int left_margin = (raw_info.active_area.x1 + 7) & ~7;
    int top_margin  = (raw_info.active_area.y1 + 1) & ~1;

    int sx = left_margin + (max_res_x - res_x) / 2;
    int sy = top_margin  + (max_res_y - res_y) / 2;

    if (FRAMING_PANNING)
    {
        sx += frame_offset_x;
        sy += frame_offset_y;
    }
    else if (FRAMING_CENTER && lv_dispsize > 1)
    {
        /* try to center the recording window on the YUV frame */
        int delta_x, delta_y;
        int ok = focus_box_get_raw_crop_offset(&delta_x, &delta_y);
        if (ok)
        {
            sx = COERCE(sx - delta_x, raw_info.active_area.x1, raw_info.active_area.x2 - res_x);
            sy = COERCE(sy - delta_y, raw_info.active_area.y1, raw_info.active_area.y2 - res_y);
        }
    }

    skip_x = sx;
    skip_y = sy;
    
    refresh_cropmarks();
    
    /* mv640crop needs this to center the recorded image */
    if (is_movie_mode() && video_mode_resolution == 2 && video_mode_crop)
    {
        skip_x = skip_x + 51;
        skip_y = skip_y - 6;
    }
}

static REQUIRES(settings_sem)
void update_resolution_params()
{
    /* max res X */
    /* make sure we don't get dead pixels from rounding */
    int left_margin  = (raw_info.active_area.x1 + 7) & ~7;   /* ceil rounding to multiple of 8 pixels */
    int right_margin = (raw_info.active_area.x2 + 0) & ~7;   /* floor rounding */
    int max = (right_margin - left_margin);
    
    /* max image width is modulo 2 bytes and 8 pixels */
    /* (EDMAC requires W x H to be modulo 16 bytes) */
    /* (processing tools require W modulo 8 pixels for struct raw_pixblock) */
    
    max_res_x = max;
    
    /* max res Y */
    max_res_y = raw_info.jpeg.height & ~1;

    /* squeeze factor */
    int sampling_x   = raw_capture_info.binning_x + raw_capture_info.skipping_x;
    int sampling_y   = raw_capture_info.binning_y + raw_capture_info.skipping_y;

    squeeze_factor = sampling_y * 1.0 / sampling_x;

    /* res X */
    res_x = MIN(resolution_presets_x[resolution_index_x] + res_x_fine, max_res_x);
    if (is_camera("7D2", "1.1.2"))
    {
        // We don't know how to do EDMAC rect copies yet on this cam.
        // We use a fast memcpy variant, but are limited to full width copies.
        res_x = max_res_x;
    }
    if (is_camera("M6II", "1.1.1") && !OUTPUT_COMPRESSION)
    {
        /* M6II mem-to-mem copies need rows in whole 4-byte units (8 px at
         * 12-bit, 16 px at 10/14-bit): 4K 3496 px is fine at 12-bit (5244
         * bytes), 3488 at 14-bit (3496 would be 6118).  In either layout:
         * LSB-first while idle, ML's while recording uncompressed, so the
         * width can't change at REC */
        int unit = 32 / (BPP & -BPP);   /* pixels per 4 bytes: 32 / gcd(BPP, 32) */
        res_x -= res_x % unit;
    }

    /* res Y */
    int num = aspect_ratio_presets_num[aspect_ratio_index];
    int den = aspect_ratio_presets_den[aspect_ratio_index];
    res_y = calc_res_y(res_x, max_res_y, num, den, squeeze_factor);

    if (!OUTPUT_COMPRESSION)
    {
        /* check EDMAC restrictions (W * H multiple of 16 bytes) */
        ASSERT((res_x * BPP / 8 * res_y) % 16 == 0);
    }

    /* frame size */
    /* should be multiple of 512, so there's no write speed penalty (see http://chdk.setepontos.com/index.php?topic=9970 ; confirmed by benchmarks) */
    /* let's try 64 for EDMAC alignment */
    /* 64 at the front for the VIDF header */
    /* 4 bytes after for checking EDMAC operation */
    int frame_size_padded = (VIDF_HDR_SIZE + (res_x * res_y * BPP/8) + 4 + 511) & ~511;
    
    /* frame size without padding */
    /* must be multiple of 4 */
    frame_size_uncompressed = res_x * res_y * BPP/8;
    ASSERT(frame_size_uncompressed % 4 == 0);
    
    max_frame_size = frame_size_padded;

    if (OUTPUT_COMPRESSION)
    {
        /* assume the compressed output will not exceed uncompressed frame size */
        /* max frame size for the lossless routine also has unusual alignment requirements */
        if (max_frame_size > 10*1024*1024)
        {
            /* at very high resolutions, restricting compressed frame size to 85%
             * (relative to uncompressed size) will help allocating more buffers */
            max_frame_size = (max_frame_size / 100 * 85) & ~4095;
        }
        else
        {
            max_frame_size &= ~4095;
        }
    }

    update_cropping_offsets();
}

static char* guess_aspect_ratio(int res_x, int res_y)
{
    static char msg[20];
    int best_num = 0;
    int best_den = 0;
    float ratio = (float)res_x / res_y;
    float minerr = 100;
    /* common ratios that are expressed as integer numbers, e.g. 3:2, 16:9, but not 2.35:1 */
    static int common_ratios_x[] = {1, 2, 3, 4, 5, 3, 4, 16, 5, 5};
    static int common_ratios_y[] = {1, 1, 1, 1, 1, 2, 3, 9,  4, 3};
    for (int i = 0; i < COUNT(common_ratios_x); i++)
    {
        int num = common_ratios_x[i];
        int den = common_ratios_y[i];
        float err = ABS((float)num / den - ratio);
        if (err < minerr)
        {
            minerr = err;
            best_num = num;
            best_den = den;
        }
    }
    
    if (minerr < 0.05)
    {
        int h = calc_res_y(res_x, max_res_y, best_num, best_den, squeeze_factor);
        /* if the difference is 1 pixel, consider it exact */
        char* qualifier = ABS(h - res_y) > 1 ? "almost " : "";
        snprintf(msg, sizeof(msg), "%s%d:%d", qualifier, best_num, best_den);
    }
    else if (ratio > 1)
    {
        int r = (int)roundf(ratio * 100);
        /* is it 2.35:1 or 2.353:1? */
        int h = calc_res_y(res_x, max_res_y, r, 100, squeeze_factor);
        char* qualifier = ABS(h - res_y) > 1 ? "almost " : "";
        if (r%100) snprintf(msg, sizeof(msg), "%s%d.%02d:1", qualifier, r/100, r%100);
    }
    else
    {
        int r = (int)roundf((1/ratio) * 100);
        int h = calc_res_y(res_x, max_res_y, 100, r, squeeze_factor);
        char* qualifier = ABS(h - res_y) > 1 ? "almost " : "";
        if (r%100) snprintf(msg, sizeof(msg), "%s1:%d.%02d", qualifier, r/100, r%100);
    }
    return msg;
}

/* ring position of the oldest frame not yet written (the head if none) */
static uint64_t ps_ring_tail()
{
    uint64_t tail = ps_ring_head;
    for (int i = ps_ring_first; i < total_slot_count; i++)
    {
        if (slots[i].ptr && (slots[i].status == SLOT_CAPTURING || slots[i].status == SLOT_FULL ||
                             slots[i].status == SLOT_WRITING) && ps_ring_pos[i] < tail)
        {
            tail = ps_ring_pos[i];
        }
    }
    return tail;
}

/* a slot of exactly size bytes at the ring's head (skipping the rest of a
 * region it doesn't fit in), unless that reaches frames not written yet;
 * -1 if full */
static int ps_ring_alloc(int size)
{
    uint32_t old = cli();
    int d = -1;
    for (int i = ps_ring_first; i < total_slot_count && d < 0; i++)
    {
        if (!slots[i].ptr && slots[i].status == SLOT_RESERVED)
        {
            d = i;
        }
    }
    uint64_t tail = ps_ring_tail();
    uint64_t p = ps_ring_head;
    uint32_t at = ps_ring_head_at;
    int r = -1;
    for (int tries = 0; d >= 0 && tries <= ps_ring_nreg; tries++)
    {
        int k = 0;
        while (k < ps_ring_nreg - 1 && at >= ps_ring_reg[k + 1].start)
        {
            k++;
        }
        uint32_t off = at - ps_ring_reg[k].start;
        if (off + size <= ps_ring_reg[k].size)
        {
            r = k;
            break;
        }
        /* to the next region's start */
        uint32_t skip = ps_ring_reg[k].size - off;
        p += skip;
        at += skip;
        if (at >= ps_ring_total)
        {
            at -= ps_ring_total;
        }
    }
    if (r < 0 || p + size - tail > ps_ring_total)
    {
        sei(old);
        return -1;
    }
    slots[d].ptr = ps_ring_reg[r].base + (at - ps_ring_reg[r].start);
    slots[d].size = size;
    slots[d].is_meta = 0;
    ps_ring_pos[d] = p;
    ps_ring_at[d] = at;
    ps_ring_head = p + size;
    ps_ring_head_at = at + size;
    if (ps_ring_head_at >= ps_ring_total)
    {
        ps_ring_head_at -= ps_ring_total;
    }
    if (size < max_frame_size)
    {
        /* an exact 1:1 frame; CRX reservations are the worst case, their
         * real size comes with ps_ring_shrink */
        ps_ring_last_size = size;
    }
    sei(old);
    return d;
}

/* an ordinary CRX frame is encoded: its slot (reserved worst-case at
 * vsync) shrinks to it; the rest goes back to the ring if nothing was
 * reserved after it yet (the usual case: encoding takes ~half a frame) */
static void ps_ring_shrink(int i, int payload)
{
    if (payload < 0)
    {
        payload = 0;
    }
    int new_size = (VIDF_HDR_SIZE + ((payload + 3) & ~3) + 8 + 511) & ~511;
    uint32_t old = cli();
    int old_size = slots[i].size;
    if (new_size < old_size)
    {
        if (ps_ring_pos[i] + old_size == ps_ring_head)
        {
            ps_ring_head -= old_size - new_size;
            ps_ring_head_at = ps_ring_at[i] + new_size;
            if (ps_ring_head_at >= ps_ring_total)
            {
                ps_ring_head_at -= ps_ring_total;
            }
        }
        slots[i].size = new_size;
        ps_ring_last_size = new_size;
    }
    slots[i].payload_size = payload;
    ((mlv_vidf_hdr_t*)slots[i].ptr)->blockSize = slots[i].size;
    sei(old);
}

static void ps_ring_add_suite(struct memSuite * mem_suite, int fullres_buf_size)
{
    if (!mem_suite)
    {
        return;
    }
    for (struct memChunk * chunk = GetFirstChunkFromSuite(mem_suite); chunk; chunk = GetNextMemoryChunk(mem_suite, chunk))
    {
        intptr_t ptr = (intptr_t) GetMemoryAddressOfMemoryChunk(chunk);
        int size = GetSizeOfMemoryChunk(chunk);
        if ((void *) ptr == fullsize_buffers[0])
        {
            /* the LiveView frame's double-buffer copy (ordinary takes) */
            ptr += fullres_buf_size;
            size -= fullres_buf_size;
        }
        intptr_t aligned = (ptr + 63) & ~63;
        size -= aligned - ptr;
        ptr = aligned;
        /* the audio slots first */
        while (total_slot_count < PS_AUDIO_SLOTS && size >= PS_AUDIO_SLOT_SIZE)
        {
            slots[total_slot_count].ptr = (void *) ptr;
            slots[total_slot_count].size = PS_AUDIO_SLOT_SIZE;
            slots[total_slot_count].payload_size = PS_AUDIO_SLOT_SIZE;
            slots[total_slot_count].status = SLOT_FREE;
            slots[total_slot_count].is_meta = 0;
            total_slot_count++;
            valid_slot_count++;
            ptr += PS_AUDIO_SLOT_SIZE;
            size -= PS_AUDIO_SLOT_SIZE;
        }
        size &= ~511;
        if (size >= max_frame_size && ps_ring_nreg < PS_RING_REGIONS)
        {
            ps_ring_reg[ps_ring_nreg].base = (void *) ptr;
            ps_ring_reg[ps_ring_nreg].size = size;
            ps_ring_reg[ps_ring_nreg].start = ps_ring_total;
            ps_ring_total += size;
            ps_ring_nreg++;
        }
    }
}

/* returns 1 if there's room for at least two worst-case frames */
static int ps_ring_setup(int fullres_buf_size)
{
    total_slot_count = valid_slot_count = 0;
    ps_ring_nreg = 0;
    ps_ring_total = 0;
    ps_ring_head = 0;
    ps_ring_head_at = 0;
    ps_ring_last_size = max_frame_size / 2;
    ps_ring_add_suite(shoot_mem_suite, fullres_buf_size);
    ps_ring_add_suite(srm_mem_suite, fullres_buf_size);
    ps_ring_first = total_slot_count;
    for (int i = ps_ring_first; i < COUNT(slots); i++)
    {
        slots[i].ptr = 0;
        slots[i].size = 0;
        slots[i].status = SLOT_RESERVED;
        slots[i].is_meta = 0;
    }
    total_slot_count = COUNT(slots);
    /* worst-case frames that surely fit (the menu's estimates use it) */
    valid_slot_count += ps_ring_total / max_frame_size;
    ps_ring = 1;
    printf("1:1 ring: %d audio slots, %d regions, %s\n", ps_ring_first, ps_ring_nreg, format_memory_size(ps_ring_total));
    return ps_ring_total >= (uint32_t) max_frame_size * 2;
}

static int count_free_slots()
{
    if (ps_ring)
    {
        /* frames of the last one's size that would still fit */
        uint32_t used = ps_ring_head - ps_ring_tail();
        return (ps_ring_total - MIN(used, ps_ring_total)) / MAX(ps_ring_last_size, 512);
    }
    int free_slots = 0;
    for (int i = 0; i < total_slot_count; i++)
        if (slots[i].status == SLOT_FREE)
            free_slots++;
    return free_slots;
}

static int get_estimated_compression_ratio()
{
    if (OUTPUT_COMPRESSION == 0)
    {
        /* no compression (100%) */
        return 100;
    }

    if (measured_compression_ratio)
    {
        /* we have a measurement from a recent frame */
        return measured_compression_ratio;
    }

    if (OUTPUT_CRX)
    {
        /* 1080p in movie mode measured 1.51-1.53:1;
         * C-RAW stills were ~70% of the lossless size (guess until measured) */
        return crx_compress == 2 ? 46 : 66;
    }

    /* reasonable defaults */
    switch (output_format)
    {
        case OUTPUT_14BIT_LOSSLESS:
            return 60;
        case OUTPUT_12BIT_LOSSLESS:
            return 52;
        default:
            /* handle possible overflows from old config */
            output_format = OUTPUT_AUTO_BIT_LOSSLESS;
            return 50;
    }
    
    /* should be unreachable */
    ASSERT(0);
    return 0;
}

static int predict_frames(int write_speed, int available_slots)
{
    int fps = fps_get_current_x1000();
    if (fps == 0)
        return INT_MAX;

    int avg_frame_size = (OUTPUT_COMPRESSION)
         ? frame_size_uncompressed / 100 * get_estimated_compression_ratio()
         : max_frame_size;
    int capture_speed = avg_frame_size / 1000 * fps;
    int buffer_fill_speed = capture_speed - write_speed;

    if (buffer_fill_speed <= 0)
        return INT_MAX;
    
    float buffer_fill_time = available_slots * avg_frame_size / (float) buffer_fill_speed;
    int frames = buffer_fill_time * fps / 1000;
    return frames;
}

/* how many frames can we record with current settings, without dropping? */
static char* guess_how_many_frames()
{
    if (!measured_write_speed) return "";

    /* assume some variation around the measured value */
    int write_speed    = measured_write_speed * 1024 / 100 * 1024;
    int write_speed_lo = measured_write_speed * 1024 / 100 * 1024 / 100 * 95;
    int write_speed_hi = measured_write_speed * 1024 / 100 * 1024 / 100 * 105;

    int f_lo = predict_frames(write_speed_lo / 100 * 97, valid_slot_count);
    int f_hi = predict_frames(write_speed_hi / 100 * 97, valid_slot_count);
    
    static char msg[50];
    if (f_lo < 5000)
    {
        f_hi = MIN(f_hi, 10000);
        write_speed = (write_speed * 10 + 512 * 1024) / (1024 * 1024);
        if (f_lo != f_hi)
            snprintf(msg, sizeof(msg), "Expect %d-%d frames at %d.%dMB/s.", f_lo, f_hi, write_speed / 10, write_speed % 10);
        else
            snprintf(msg, sizeof(msg), "Expect around %d frames at %d.%dMB/s.", f_lo, write_speed / 10, write_speed % 10);
    }
    else
    {
        snprintf(msg, sizeof(msg), "Continuous recording OK.");
    }
    
    return msg;
}

static MENU_UPDATE_FUNC(write_speed_update)
{
    int fps = fps_get_current_x1000();

    int speed = (res_x * res_y * BPP/8 / 1024) * fps / 1024
        * get_estimated_compression_ratio() / 100 / 10;
    int ok = speed < measured_write_speed;
    speed /= 10;

    if (max_frame_size % 512)
    {
        MENU_SET_WARNING(MENU_WARN_ADVICE, "Frame size not multiple of 512 bytes!");
    }
    else
    {
        char compress[8];
        snprintf(compress, sizeof(compress),
            OUTPUT_COMPRESSION ? " (%d%%)" : "",
            get_estimated_compression_ratio(), 0
        );
        if (fps != 0)
        {
            MENU_SET_WARNING(ok ? MENU_WARN_INFO : MENU_WARN_ADVICE,
                "%d.%d MB/s, %dx%s, %d.%03dp%s. %s",
                speed/10, speed%10,
                valid_slot_count, format_memory_size(max_frame_size),
                fps/1000, fps%1000,
                compress, guess_how_many_frames()
            );
        }
    }
}

/* for lossless compression: on recording start/stop, in standby
 * we configure this in standby to estimate compression ratio
 * when BPP_D is 14, it will restore default settings */
static REQUIRES(settings_sem)
void setup_bit_depth_digital_gain(int force_off)
{
    static int prev_bpp_d = 0;
    int bpp_d = BPP_D;

    if (RAW_IS_IDLE && (lv_dispsize == 10 || get_halfshutter_pressed()))
    {
        /* undo bit depth setup while focusing */
        bpp_d = 14;
    }

    if (force_off)
    {
        bpp_d = 14;
    }

    if (bpp_d != prev_bpp_d)
    {
        int div = 1 << (14 - bpp_d);
        raw_lv_request_digital_gain(bpp_d == 14 ? 0 : 4096 / div);
        wait_lv_frames(2);
        prev_bpp_d = bpp_d;
    }
}

/* called when starting to record */
static REQUIRES(settings_sem)
void setup_bit_depth()
{
    raw_lv_request_bpp(NATIVE_LAYOUT ? bpp_container[output_format] : BPP);
    setup_bit_depth_digital_gain(0);
}

/* called when recording ends, or when raw video is turned off */
static REQUIRES(settings_sem)
void restore_bit_depth()
{
    raw_lv_request_layout(RAW_LAYOUT_LSB);
    raw_lv_request_bpp(14);
    setup_bit_depth_digital_gain(1);
}

static void measure_compression_ratio()
{
    ASSERT(RAW_IS_IDLE);

    /* compress the current frame to estimate the ratio */
    /* assume we have at least one valid slot */
    /* note: we have the shooting memory pre-allocated while idle */
    if (valid_slot_count == 0)
    {
        /* no valid buffers yet? */
        return;
    }
    
    ASSERT(slots[0].ptr);
    ASSERT(fullsize_buffers[0]);

    slots[0].status = SLOT_CAPTURING;

    msg_queue_post(compress_mq, INT_MAX);
    msg_queue_post(compress_mq, 1 << 16);
    msg_queue_post(compress_mq, INT_MIN);

    /* compression ratio will be updated in compress_task */
    while (slots[0].status == SLOT_CAPTURING)
    {
        msleep(10);
    }

    /* fixme: may not succeed from the first try (allow some retries) */
    //ASSERT(measured_compression_ratio);
}

static int setup_buffers();

static EXCLUDES(settings_sem)
void refresh_raw_settings(int force)
{
    if (!lv) return;
    
    if (!RAW_IS_IDLE) return;

    take_semaphore(settings_sem, 0);

    /* if we got the semaphore before raw_rec_task started, all fine */
    /* if we got it afterwards, RAW_IS_IDLE is no longer true => stop */
    /* raw_rec_task is unable to change the state while we have the semaphore */
    if (!RAW_IS_IDLE) goto end;

    /* autodetect the resolution (update 4 times per second) */
    static int aux = INT_MIN;
    static int aux2 = INT_MIN;
    if (force || should_run_polling_action(250, &aux))
    {
        if (raw_update_params())
        {
            update_resolution_params();
            setup_buffers();
            setup_bit_depth_digital_gain(0);

            /* update compression ratio once every 2 seconds
             * (not for CRX: each encode makes Canon's AlgsMgr take and give
             * back its SRM memory; CRX measures while recording) */
            if (OUTPUT_COMPRESSION && !OUTPUT_CRX && compress_mq && should_run_polling_action(2000, &aux2))
            {
                measure_compression_ratio();
            }
        }
    }

end:
    give_semaphore(settings_sem);
}

static int calc_crop_factor()
{
    if (one_to_one)
    {
        /* 1:1: no binning, of the sensor's 6960-px active width */
        return raw_capture_info.sensor_crop * 6960 / PS_W;
    }
    int sensor_res_x = raw_capture_info.sensor_res_x;
    int camera_crop  = raw_capture_info.sensor_crop;
    int sampling_x   = raw_capture_info.binning_x + raw_capture_info.skipping_x;

    if (res_x == 0) return 0;
    return camera_crop * (sensor_res_x / sampling_x) / res_x;
}

static MENU_UPDATE_FUNC(raw_main_update)
{
    // reset_movie_cropmarks if raw_rec is disabled
    refresh_cropmarks();
    
    if (!raw_video_enabled) return;

    if (!is_movie_mode())
    {
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Movie mode only.");
        return;
    }

    if (MOVIE_1TO1_SOURCE && RAW_IS_IDLE)
    {
        /* as the other modes: the take's size, its crop factor */
        MENU_SET_VALUE("ON, %dx%d", PS_W, PS_H);
        int crop_factor = calc_crop_factor();
        if (crop_factor) MENU_SET_RINFO("%s%d.%02dx", FMT_FIXEDPOINT2( crop_factor ));
        return;
    }

    refresh_raw_settings(0);

    if (!RAW_IS_IDLE)
    {
        MENU_SET_VALUE(RAW_IS_RECORDING ? "Recording..." : RAW_IS_PREPARING ? "Starting..." : RAW_IS_FINISHING ? "Stopping..." : "err");
        MENU_SET_ICON(MNI_RECORD, 0);
    }
    else
    {
        MENU_SET_VALUE("ON, %dx%d", res_x, res_y);
        int crop_factor = calc_crop_factor();
        if (crop_factor) MENU_SET_RINFO("%s%d.%02dx", FMT_FIXEDPOINT2( crop_factor ));
    }

    write_speed_update(entry, info);
}

static MENU_UPDATE_FUNC(aspect_ratio_update_info)
{
    if (squeeze_factor == 1.0f)
    {
        char* ratio = guess_aspect_ratio(res_x, res_y);
        MENU_SET_HELP("%dx%d (%s).", res_x, res_y, ratio);

        if (!streq(ratio, info->value))
        {
            /* aspect ratio different from requested value? */
            MENU_SET_RINFO("%s", ratio);
        }
    }
    else
    {
        int num = aspect_ratio_presets_num[aspect_ratio_index];
        int den = aspect_ratio_presets_den[aspect_ratio_index];
        int sq100 = (int)roundf(squeeze_factor*100);
        int res_y_corrected = calc_res_y(res_x, max_res_y*squeeze_factor, num, den, 1.0f);
        MENU_SET_HELP("%dx%d. Stretch by %s%d.%02dx to get %dx%d (%s) in post.", res_x, res_y, FMT_FIXEDPOINT2(sq100), res_x, res_y_corrected, aspect_ratio_choices[aspect_ratio_index]);
    }
}

static MENU_UPDATE_FUNC(resolution_update)
{
    if (!raw_video_enabled || !lv)
    {
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Enable RAW video first.");
        MENU_SET_VALUE("N/A");
        return;
    }
    
    refresh_raw_settings(1);

    if (one_to_one)
    {
        /* the 1:1 crop; LiveView's raw geometry (res_x / res_y) stays 1080p's */
        MENU_SET_VALUE("%dx%d", PS_W, PS_H);
        MENU_SET_RINFO("%s%d.%02dx", FMT_FIXEDPOINT2(calc_crop_factor()));
        int want = resolution_presets_x[resolution_index_x] + res_x_fine;
        if (want > ps_cfg.width)
        {
            MENU_SET_HELP("1:1: %d is wider than the band (max %d).", want, ps_cfg.width);
        }
        else
        {
            MENU_SET_HELP("1:1 crop, centred in the Readout band (%dx%d).", ps_cfg.width, ps_cfg.height);
        }
        if (PS_W < PS_W_MAX)
        {
            MENU_SET_WARNING(MENU_WARN_INFO, "1:1: widths other than 5232 not tested with Canon's encoder yet.");
        }
        return;
    }

    MENU_SET_VALUE("%dx%d", res_x, res_y);
    int crop_factor = calc_crop_factor();
    if (crop_factor) MENU_SET_RINFO("%s%d.%02dx", FMT_FIXEDPOINT2( crop_factor ));

    int selected_x = resolution_presets_x[resolution_index_x] + res_x_fine;
    if (is_camera("7D2", "1.1.2"))
    {
        // We don't know how to do EDMAC rect copies yet on this cam.
        // We use a fast memcpy variant, but are limited to full width copies.
        selected_x = raw_info.pitch * 8 / BPP;
    }
    
    if (selected_x > max_res_x)
    {
        MENU_SET_HELP("%d is not possible in current video mode (max %d).", selected_x, max_res_x);
    }
    else
    {
        aspect_ratio_update_info(entry, info);
    }

    write_speed_update(entry, info);
    
    if (!get_menu_edit_mode())
    {
        int len = strlen(info->help);
        if (len < 20)
        {
            snprintf(info->help + len, MENU_MAX_HELP_LEN - len,
                " Fine-tune with LEFT/RIGHT or top scrollwheel."
            );
        }
    }
}

static MENU_SELECT_FUNC(resolution_change_fine_value)
{
    if (!raw_video_enabled || !lv)
    {
        return;
    }
    
    if (get_menu_edit_mode()) {
        /* pickbox: select a preset */
        resolution_index_x = COERCE(resolution_index_x + delta, 0, COUNT(resolution_presets_x) - 1);
        res_x_fine = 0;
        return;
    }
    
    /* fine-tune resolution in small increments */
    int cur_res = ((resolution_presets_x[resolution_index_x] + res_x_fine) + 15) & ~15;
    cur_res = COERCE(cur_res + delta * 16, resolution_presets_x[0], one_to_one ? ps_cfg.width : max_res_x);

    /* select the closest preset */
    int max_delta = INT_MAX;
    for (int i = 0; i < COUNT(resolution_presets_x); i++)
    {
        int preset_res = resolution_presets_x[i];
        int delta = MAX(cur_res * 1024 / preset_res, preset_res * 1024 / cur_res);
        if (delta < max_delta)
        {
            resolution_index_x = i;
            max_delta = delta;
        }
    }
    res_x_fine = cur_res - resolution_presets_x[resolution_index_x];
}

static MENU_UPDATE_FUNC(aspect_ratio_update)
{
    if (!raw_video_enabled || !lv)
    {
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Enable RAW video first.");
        MENU_SET_VALUE("N/A");
        return;
    }

    refresh_raw_settings(0);

    int num = aspect_ratio_presets_num[aspect_ratio_index];
    int den = aspect_ratio_presets_den[aspect_ratio_index];

    if (one_to_one)
    {
        if (PS_W * den / num > ps_cfg.height)
        {
            MENU_SET_VALUE(guess_aspect_ratio(PS_W, PS_H));
            MENU_SET_HELP("1:1: %s is taller than the Readout band: cut to its %d rows.", aspect_ratio_choices[aspect_ratio_index], ps_cfg.height);
        }
        else
        {
            MENU_SET_HELP("1:1 crop: %dx%d, centred in the Readout band.", PS_W, PS_H);
        }
        return;
    }

    int selected_y = calc_res_y(res_x, max_res_y, num, den, squeeze_factor);
    
    if (selected_y > max_res_y + 2)
    {
        char* ratio = guess_aspect_ratio(res_x, res_y * squeeze_factor);
        MENU_SET_VALUE(ratio);
        MENU_SET_HELP("Could not get %s. Max vertical resolution: %d.", aspect_ratio_choices[aspect_ratio_index], res_y);
    }
    else
    {
        aspect_ratio_update_info(entry, info);
    }
    write_speed_update(entry, info);
}

static MENU_UPDATE_FUNC(crx_compress_update)
{
    if (one_to_one)
    {
        /* Canon's own 2-tile jobs; the LiveView encoder setup doesn't apply */
        if (!crx_compress)
        {
            MENU_SET_VALUE("OFF (1:1: C-RAW)");
            MENU_SET_WARNING(MENU_WARN_INFO, "1:1 takes are always CR3-coded: OFF records C-RAW.");
        }
        else if (crx_compress == 1)
        {
            /* guess: lossless CRX ~ (bits - 6.5) bits/px on this sensor's noise */
            int bpp10 = MAX(30, PS_BITS * 10 - 65);
            int fps = ps_cfg.fps_24p ? 24 : 30;
            int mbs = (int)((int64_t) PS_W * PS_H * bpp10 / 80 * fps / 1000000);
            MENU_SET_RINFO("~%d MB/s?", mbs);
            if (PS_BITS == 14)
            {
                MENU_SET_WARNING(MENU_WARN_ADVICE, "1:1: 14-bit lossless needs more than this card writes; 10- or 12-bit.");
            }
        }
        return;
    }
    if (!crx_compress)
    {
        return;
    }
    MENU_SET_RINFO("~%d%%", get_estimated_compression_ratio());
    if (!crx_enc_ready())
    {
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Canon's CR3 encoder isn't set up yet; recording won't start.");
    }
    else if (crx_last_enc_us || crx_last_copy_us)
    {
        MENU_SET_WARNING(MENU_WARN_INFO, "Last frame: encode %d.%d ms, copy %d.%d ms.",
            crx_last_enc_us / 1000, (crx_last_enc_us / 100) % 10,
            crx_last_copy_us / 1000, (crx_last_copy_us / 100) % 10);
    }
    else
    {
        MENU_SET_WARNING(MENU_WARN_ADVICE, crx_compress == 2
            ? "EXPERIMENTAL: Canon's C-RAW (lossy). No in-camera playback yet."
            : "EXPERIMENTAL: Canon's CR3 encoder, lossless. Needs a CRX-aware MLV reader.");
    }
}

static MENU_UPDATE_FUNC(output_format_update)
{
    refresh_raw_settings(0);

    if (NATIVE_LAYOUT)
    {
        if (BPP < raw_info.bits_per_pixel || !RAW_IS_IDLE)
        {
            MENU_SET_VALUE("%d-bit native", BPP);
            MENU_SET_WARNING(MENU_WARN_ADVICE, "DIGIC 8: EXPERIMENTAL, switches the camera's raw depth while recording.");
        }
        else
        {
            MENU_SET_VALUE("%d-bit native", raw_info.bits_per_pixel);
            MENU_SET_WARNING(MENU_WARN_INFO, "DIGIC 8: the camera sends %d-bit in this mode; MLV needs a reader that knows the native layout.", raw_info.bits_per_pixel);
        }
        return;
    }

    switch (output_format)
    {
        case OUTPUT_14BIT_NATIVE:
            break;
        case OUTPUT_12BIT_UNCOMPRESSED:
            MENU_SET_RINFO("85%%");
            break;
        case OUTPUT_10BIT_UNCOMPRESSED:
            MENU_SET_RINFO("70%%");
            break;
        default:
            MENU_SET_RINFO("~%d%%", get_estimated_compression_ratio());
            break;
    }

    if (output_format > OUTPUT_14BIT_LOSSLESS)
    {
        MENU_SET_VALUE("%d-bit lossless", BPP_D);

        if (!raw_digital_gain_ok())
        {
            MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Lossless 8...12-bit not working in video modes with increased resolution.");
        }
    }
}

static int pre_record_calc_max_frames(int slot_count)
{
    /* reserve at least 10 frames for buffering 
     * but no more than half of available RAM */
    int max_frames = MAX(slot_count / 2, slot_count - 10);

    /* if resolution is very high, reserve more, to avoid running out of steam */
    /* heuristic: reserve enough to get 500 frames with 90% of the measured write speed */
    /* but not more than half of available memory */
    int assumed_write_speed = measured_write_speed  * 1024 / 100 * 1024 * 9 / 10;
    while (max_frames > slot_count / 2 &&
        predict_frames(assumed_write_speed, slot_count - max_frames) < 500)
    {
        max_frames--;
    }

    /* if we only have to save the pre-recorded frames,
     * we can simply use the entire buffer for pre-recording
     * (one frame is required for capturing)
     */
    if (rec_trigger == REC_TRIGGER_HALFSHUTTER_PRE_ONLY)
    {
        max_frames = slot_count - 1;
    }

    ASSERT(max_frames > 0);
    return max_frames;
}

static int pre_record_calc_num_frames(int slot_count, int max_frames)
{
    int requested_seconds = pre_record;
    int requested_frames = (requested_seconds * fps_get_current_x1000() + 500) / 1000;
    return COERCE(requested_frames, 1, max_frames);
}

static MENU_UPDATE_FUNC(pre_recording_update)
{
    MENU_SET_VALUE(
        pre_record ? "%d second%s" : "OFF",
        pre_record, pre_record == 1 ? "" : "s"
    );

    if (rec_trigger == REC_TRIGGER_HALFSHUTTER_PRE_ONLY && !pre_record)
    {
        MENU_SET_VALUE("1 frame");
        MENU_SET_ENABLED(1);
        MENU_SET_WARNING(MENU_WARN_INFO, "Half-shutter trigger uses pre-recording internally.");
    }

    int slot_count = valid_slot_count;
    if (slot_count)
    {
        int max_frames = pre_record_calc_max_frames(slot_count);
        int pre_frames = pre_record_calc_num_frames(slot_count, max_frames);
        if (pre_frames == max_frames)
        {
            int fps = fps_get_current_x1000();
            if (fps != 0)
            {
                int total_sec = (slot_count * 1000 * 10 + fps/2) / fps;
                int pre_sec   = (pre_frames * 1000 * 10 + fps/2) / fps;
                MENU_SET_RINFO("max %d.%d", pre_sec/10, pre_sec%10);
                MENU_SET_WARNING(
                    MENU_WARN_INFO,
                    "Using %d.%ds (%d frames) out of %d.%ds (%d frames) for pre-recording.",
                    pre_sec/10, pre_sec%10, pre_frames,
                    total_sec/10, total_sec%10, slot_count
                );
            }
        }
    }
}

/* H.264 proxy: off where ML's SRM suite is Canon's movie recorder work
 * memory (M6II, platform/M6II.111/movrec_mem.c: raw takes use the H.264
 * encoder's and the movie writer's pools, so Canon's recorder can't run
 * at the same time; the REC key is also kept from starting it outside
 * LiveView, see raw_rec_keypress_cbr) */
extern WEAK_FUNC(ret_0) struct memSuite *movrec_malloc_suite(void);
#define H264_ENCODER_MEM_TAKEN ((void *) movrec_malloc_suite != (void *) ret_0)

static MENU_UPDATE_FUNC(h264_proxy_update)
{
    if (H264_ENCODER_MEM_TAKEN)
    {
        MENU_SET_VALUE("OFF");
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Not available: raw recording uses Canon's H.264 encoder memory.");
        return;
    }

    if (h264_proxy_menu)
    {
        if (lv_dispsize == 5)
        {
            MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Not compatible with x5 zoom.");
        }

        /* fixme: duplicate code */
        int default_width  = 2080;
        int default_height = video_mode_fps <= 30 ? 2080 : 692;

        if (raw_info.width > default_width)
        {
            MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Not working in video modes with broken preview.");
        }

        if (raw_info.height > default_height)
        {
            MENU_SET_WARNING(MENU_WARN_ADVICE, "Framing in H.264 is not accurate in modes with higher vertical resolution.");
        }

        if (get_shooting_card()->drive_letter[0] == 'A')
        {
            MENU_SET_WARNING(MENU_WARN_ADVICE, "For best performance, record H.264 on SD. RAW is always saved on CF.");
        }
    }
}

static inline int use_h264_proxy()
{
    if (!h264_proxy_menu || H264_ENCODER_MEM_TAKEN)
    {
        return 0;
    }

    if (lv_dispsize == 5)
    {
        return 0;
    }

    int default_width  = 2080;
    if (raw_info.width > default_width)
    {
        return 0;
    }

    /* no known contraindications */
    return 1;
}

static void * alloc_fullsize_buffer(struct memSuite * mem_suite, int fullres_buf_size)
{
    void * best_buffer = 0;
    int min_wasted_space = INT_MAX;

    if(mem_suite)
    {
        /* use all chunks larger than max_frame_size for recording */
        struct memChunk * chunk = GetFirstChunkFromSuite(mem_suite);
        while(chunk)
        {
            int size = GetSizeOfMemoryChunk(chunk);
            intptr_t ptr = (intptr_t) GetMemoryAddressOfMemoryChunk(chunk);

            /* pick the buffer with the least amount of wasted space */
            if (size >= fullres_buf_size)
            {
                int wasted = (size - fullres_buf_size - 64) % max_frame_size;
                if (wasted < min_wasted_space)
                {
                    /* found a better one */ 
                    best_buffer = (void *) ptr;
                    min_wasted_space = wasted;
                }
            }

            /* next chunk */
            chunk = GetNextMemoryChunk(mem_suite, chunk);
        }
    }

    if (best_buffer)
    {
        printf("Using double-buffering (frame size %s", format_memory_size(max_frame_size));
        printf(", wasted %s).\n", format_memory_size(min_wasted_space));
    }

    return best_buffer;
}

static REQUIRES(settings_sem)
void add_reserved_slots(void * ptr, int n)
{
    /* each group has some additional (empty) slots,
     * to be used when frames are compressed
     * (we don't know the compressed size in advance,
     * so we'll resize them on the fly) */
    for (int i = 0; i < n && total_slot_count < COUNT(slots); i++)
    {
        slots[total_slot_count].ptr = ptr;
        slots[total_slot_count].size = 0;
        slots[total_slot_count].status = SLOT_RESERVED;
        total_slot_count++;
    }
}

static REQUIRES(settings_sem)
int add_mem_suite(struct memSuite * mem_suite, int chunk_index, int max_frame_size, int fullres_buf_size)
{
    if(mem_suite)
    {
        /* use all chunks larger than max_frame_size for recording */
        struct memChunk * chunk = GetFirstChunkFromSuite(mem_suite);
        while(chunk)
        {
            int size = GetSizeOfMemoryChunk(chunk);
            intptr_t ptr = (intptr_t) GetMemoryAddressOfMemoryChunk(chunk);

            /* already used for a full-size buffer? */
            if ((void*)ptr == fullsize_buffers[0])
            {
                ptr += fullres_buf_size;
                size -= fullres_buf_size;
                printf("%x: %s after full-res buffer.\n", ptr, format_memory_size(size));
            }

            /* align pointer at 64 bytes */
            intptr_t ptr_raw = ptr;
            ptr   = (ptr + 63) & ~63;
            size -= (ptr - ptr_raw);

            /* fit as many frames as we can */
            int group_size = 0;
            while (size >= max_frame_size && total_slot_count < COUNT(slots))
            {
                slots[total_slot_count].ptr = (void*) ptr;
                slots[total_slot_count].status = SLOT_FREE;
                slots[total_slot_count].size = max_frame_size;

                /* fixme: duplicate code (shrink_slot, frame_size_uncompressed etc) */
                slots[total_slot_count].payload_size = 
                    (OUTPUT_COMPRESSION) ? max_frame_size - VIDF_HDR_SIZE - 4
                                         : frame_size_uncompressed ;
                int checked_size = (slots[total_slot_count].payload_size + VIDF_HDR_SIZE + 4 + 511) & ~511;
                ASSERT(checked_size == slots[total_slot_count].size);

                ptr += max_frame_size;
                size -= max_frame_size;
                group_size += max_frame_size;
                total_slot_count++;
                valid_slot_count++;
                //printf("slot #%d: %x\n", total_slot_count, ptr);

                /* split the group at 32M-512K */
                /* (after this number, write speed decreases) */
                /* (CFDMA can write up to FFFF sectors at once) */
                /* (FFFE just in case) */
                /* compressed frames: no split here, so the space they
                 * leave adds up over the whole chunk into more slots
                 * (in 32 MB groups of ~3 large slots it never reached a
                 * whole slot); the writer keeps each write under the
                 * limit instead (MAX_WRITE_SIZE) */
                if (!OUTPUT_COMPRESSION && group_size + max_frame_size > MAX_WRITE_SIZE)
                {
                    /* insert a small gap to split the group here */
                    add_reserved_slots((void*)ptr, group_size / max_frame_size);
                    ptr += 64;
                    size -= 64;
                    group_size = 0;
                }
            }
            
            add_reserved_slots((void*)ptr, group_size / max_frame_size);

            /* next chunk */
            chunk = GetNextMemoryChunk(mem_suite, chunk);
        }
    }
    
    return chunk_index;
}

static REQUIRES(settings_sem)
void free_buffers()
{
    /* invalidate current buffers */
    configured_max_frame_size = 0;
    configured_fullres_buf_size = 0;
    configured_pre_recording_settings = 0;
    total_slot_count = 0;
    valid_slot_count = 0;
    ps_ring = 0;

    /* this buffer is allocated from one of the suites -> nothing to do */
    fullsize_buffers[0] = 0;

    if (fullsize_buffers[1] && raw_info.buffer && !ps_take)
    {
        ASSERT(fullsize_buffers[1] == UNCACHEABLE(raw_info.buffer));
    }
    fullsize_buffers[1] = 0;

    if (shoot_mem_suite)
    {
        shoot_free_suite(shoot_mem_suite);
        shoot_mem_suite = 0;
    }
    if (srm_mem_suite)
    {
        srm_free_suite(srm_mem_suite);
        srm_mem_suite = 0;
    }
}

static REQUIRES(settings_sem)
void take_srm_buffers();

static REQUIRES(settings_sem)
void realloc_buffers()
{
    /* reallocate all memory from Canon */
    info_led_on();
    free_buffers();

    /* allocate the entire memory, but only use large chunks */
    /* yes, this may be a bit wasteful, but at least it works */
    /* note: full memory allocation is very slow (1-2 seconds) */
    shoot_mem_suite = shoot_malloc_suite(0);
    info_led_off();

    printf("Shoot memory: %s\n", shoot_mem_suite ? format_memory_size(shoot_mem_suite->size) : "N/A");

    if (!srm_is_movrec_memory())
    {
        take_srm_buffers();
    }
}

/* SRM memory: taken with the shoot memory, except where it is Canon's movie
 * recorder work memory (M6II), which Canon's H.264 encoder would need: there
 * only from REC (srm_malloc_suite in mem.c); free_buffers at the end of the
 * recording returns it */
static REQUIRES(settings_sem)
void take_srm_buffers()
{
    if (!use_srm_memory || srm_mem_suite)
    {
        return;
    }
    srm_mem_suite = srm_malloc_suite(0);
    printf("SRM memory: %s\n", srm_mem_suite ? format_memory_size(srm_mem_suite->size) : "N/A");
    if (srm_mem_suite)
    {
        /* lay the slots out again, over both suites */
        configured_max_frame_size = 0;
    }
}

/* internal memory management - allocate frame slots and fullsize raw buffers
 * from memory suites already allocated from Canon with realloc_buffers
 * this routine is fast and will get called every time we refresh the raw parameters */
// Returns 0 on failure.
// Returns 2 if no changes required (a form of success).
// Returns 1 for "normal" success.
//
// SJE no current code checks the return status.
// We do check valid_slot_count and total_slot_count, globals updated by this function.
static REQUIRES(settings_sem)
int setup_buffers()
{
    /* allocate memory for double buffering */
    /* (we need a single large contiguous chunk) */

    /* the EDMAC on old models might copy a little more,
     * depending on how the EDMAC size was interpreted back then
     * todo: double-check (for now, allocate a bit more, just in case)
     */
    int fullres_buf_size = raw_info.width * (raw_info.height + 2) * BPP/8;

    int pre_recording_settings = pre_record | (rec_trigger << 8);

    if (configured_max_frame_size == max_frame_size &&
        configured_fullres_buf_size == fullres_buf_size &&
        configured_pre_recording_settings == pre_recording_settings)
    {
        /* current configuration still valid, nothing to do */
        return 2;
    }

    // We expect these to get incremented when we add memory suites.
    // See code in add_mem_suite() and add_reserved_slots()
    total_slot_count = 0;
    valid_slot_count = 0;

    static int said_no_suites = 0;
    if (!shoot_mem_suite && !srm_mem_suite)
    {
        /* called repeatedly while raw video is inactive; say it once */
        if (!said_no_suites)
        {
            printf("No memory suites.\n");
            said_no_suites = 1;
        }
        return 0;
    }
    said_no_suites = 0;

    printf("Setting up buffers (frame size %s, ", format_memory_size(max_frame_size));
    printf("fullres size %s)\n", format_memory_size(fullres_buf_size));

    /* discard old full-size buffers */
    fullsize_buffers[0] = fullsize_buffers[1] = 0;

    if (ps_take)
    {
        /* 1:1 takes: frames come from Canon's encoder, not a LiveView
         * buffer (non-zero, never read) */
        fullsize_buffers[0] = fullsize_buffers[1] = (void *) ps_pending;
    }
    else if (fullres_buf_size > 20 * 1024 * 1024 - 1024 && !OUTPUT_COMPRESSION)
    {
        /* large buffers? assume single-buffering is safe for uncompressed output */
        printf("Using single buffering (check with Show EDMAC).\n");
        fullsize_buffers[0] = UNCACHEABLE(raw_info.buffer);
    }
    else if (!raw_lv_can_redirect())
    {
        /* the raw channel always writes Canon's buffer; a second one
         * would never be filled */
        printf("Using single buffering (raw channel can't be redirected).\n");
        fullsize_buffers[0] = UNCACHEABLE(raw_info.buffer);
    }

    /* allocate a full-size buffer, if we haven't one already */
    if (!fullsize_buffers[0])
    {
        printf("Trying double buffering (shoot, full size %s)...\n", format_memory_size(fullres_buf_size));
        fullsize_buffers[0] = alloc_fullsize_buffer(shoot_mem_suite, fullres_buf_size);
    }
    if (!fullsize_buffers[0])
    {
        printf("Trying double buffering (SRM)...\n");
        fullsize_buffers[0] = alloc_fullsize_buffer(srm_mem_suite, fullres_buf_size);
    }
    if (!fullsize_buffers[0])
    {
        /* still unsuccessful? */
        printf("Falling back to single buffering (check with Show EDMAC).\n");
        fullsize_buffers[0] = UNCACHEABLE(raw_info.buffer);
    }

    /* reuse Canon's buffer */
    if (!ps_take)
    {
        fullsize_buffers[1] = UNCACHEABLE(raw_info.buffer);
    }

    /* anything wrong? */
    if(fullsize_buffers[0] == 0 || fullsize_buffers[1] == 0)
    {
        /* buffers will be freed by caller in the cleanup section */
        printf("Could not allocate full-size buffers.\n");
        return 0;
    }

    /* 1:1 takes, and CRX takes without pre-recording (which drops frames
     * from fixed slots): exact-size frames in a ring */
    if (ps_take || (OUTPUT_CRX && !pre_record && !rec_trigger))
    {
        if (!ps_ring_setup(fullres_buf_size))
        {
            return 0;
        }
        configured_max_frame_size = max_frame_size;
        configured_fullres_buf_size = fullres_buf_size;
        configured_pre_recording_settings = pre_recording_settings;
        return 1;
    }

    /* allocate frame slots from the two memory suites */
    int chunk_index = 0;
    chunk_index = add_mem_suite(shoot_mem_suite, chunk_index, max_frame_size, fullres_buf_size);
    printf("%d slots from shoot_malloc.\n", valid_slot_count);
    chunk_index = add_mem_suite(srm_mem_suite, chunk_index, max_frame_size, fullres_buf_size);

    if (0)
    {
        /* keeping SRM allocated will block the half-shutter
         * and may show BUSY on the screen. */
        /* assuming no other task will allocate during recording, 
         * this intentional use-after-free should be fine */
        srm_free_suite(srm_mem_suite);
        srm_mem_suite = 0;
    }

    printf("Allocated %d slots.\n", valid_slot_count);

    /* we need at least 2 slots */
    if (valid_slot_count < 2)
    {
        return 0;
    }

    /* note: rec_trigger is implemented via pre_recording
     * even if pre_record is turned off, we still reuse its state machine
     * for the rec_trigger feature - with an empty pre-recording buffer
     */
    if (pre_record || rec_trigger)
    {
        /* how much should we pre-record? */
        int max_frames = pre_record_calc_max_frames(valid_slot_count);
        pre_record_num_frames = pre_record_calc_num_frames(valid_slot_count, max_frames);
        printf("Pre-rec: %d frames (max %d)\n", pre_record_num_frames, max_frames);
    }

    configured_max_frame_size = max_frame_size;
    configured_fullres_buf_size = fullres_buf_size;
    configured_pre_recording_settings = pre_recording_settings;
    return 1;
}

#define BUFFER_DISPLAY_X 30
#define BUFFER_DISPLAY_Y 50

static void show_buffer_status()
{
    if (!liveview_display_idle()) return;
    
    if (show_graph == 1)
    {
        int y = BUFFER_DISPLAY_Y + 50;
        uint32_t chunk_start = (uint32_t) slots[0].ptr;

        for (int i = 0; i < total_slot_count; i++)
        {
            if (i > 0 && slots[i].ptr != slots[i-1].ptr + slots[i-1].size)
            {
                /* new chunk */
                chunk_start = (uint32_t) slots[i].ptr;
                y += 10;
                if (y > 400) return;
            }

            int color = slots[i].status == SLOT_FREE      ? COLOR_GRAY(10) :
                        slots[i].is_meta                  ? COLOR_BLUE :
                        slots[i].status == SLOT_WRITING   ? COLOR_GREEN1 :
                        slots[i].status == SLOT_FULL      ? COLOR_LIGHT_BLUE :
                        slots[i].status == SLOT_RESERVED  ? COLOR_GRAY(50) :
                        slots[i].status == SLOT_LOCKED    ? COLOR_YELLOW :
                                                            COLOR_RED ;

            uint32_t x1 = (uint32_t) slots[i].ptr - chunk_start;
            uint32_t x2 = x1 + slots[i].size;
            x1 = 650 * (x1/1024) / (32*1024) + BUFFER_DISPLAY_X;
            x2 = 650 * (x2/1024) / (32*1024) + BUFFER_DISPLAY_X;
            x1 = COERCE(x1, 0, 720);
            x2 = COERCE(x2, 0, 720);

            for (uint32_t x = x1; x < x2; x++)
            {
                draw_line(x, y, x, y+7, color);
            }
            draw_line(x1, y, x1, y+7, COLOR_BLACK);
            draw_line(x2, y, x2, y+7, COLOR_BLACK);
        }
    }
    else
    {
        int free = count_free_slots();
        int x = frame_count % 720;
        int ymin = 120;
        int ymax = 400;
        int y = ymin + free * (ymax - ymin) / valid_slot_count;
        fill_circle(x, y, 3, COLOR_BLACK);
        static int prev_x = 0;
        static int prev_y = 0;
        if (prev_x && prev_y && prev_x < x)
        {
            draw_line(prev_x, prev_y, x, y, COLOR_BLACK);
        }
        prev_x = x;
        prev_y = y;
        bmp_draw_rect(COLOR_BLACK, 0, ymin, 720, ymax-ymin);

        /* absolute estimation of number of frames, with current write speed */
        int xp = predict_frames(
            measured_write_speed * 1024 / 100 * 1024,
            valid_slot_count
        ) % 720;
        draw_line(xp, ymax, xp, ymin, COLOR_RED);

        /* relative estimation, from now on*/
        int xr = predict_frames(
            measured_write_speed * 1024 / 100 * 1024,
            free
        ) % 720;

        draw_line(x, y, x+xr, ymin, COLOR_YELLOW);
    }
}

static REQUIRES(LiveViewTask)
void panning_update()
{
    if (!FRAMING_PANNING) return;

    int sx = raw_info.active_area.x1 + (max_res_x - res_x) / 2;
    int sy = raw_info.active_area.y1 + (max_res_y - res_y) / 2;

    frame_offset_x = COERCE(
        frame_offset_x + frame_offset_delta_x, 
        raw_info.active_area.x1 - sx,
        raw_info.active_area.x1 + max_res_x - res_x - sx
    );
    
    frame_offset_y = COERCE(
        frame_offset_y + frame_offset_delta_y, 
        raw_info.active_area.y1 - sy,
        raw_info.active_area.y1 + max_res_y - res_y - sy
    );

    update_cropping_offsets();
}

static REQUIRES(ShootTask) EXCLUDES(settings_sem)
void raw_video_enable()
{
    take_semaphore(settings_sem, 0);

    /* toggle the lv_save_raw flag from raw.c */
    raw_lv_request();
    
    msleep(50);

    give_semaphore(settings_sem);
}

static REQUIRES(ShootTask) EXCLUDES(settings_sem)
void raw_video_disable()
{
    take_semaphore(settings_sem, 0);
    restore_bit_depth();
    raw_lv_release();
    give_semaphore(settings_sem);
}

static REQUIRES(ShootTask)
void raw_lv_request_update()
{
    static int raw_lv_requested = 0;

    if (raw_video_enabled && lv && is_movie_mode())
    {
        if (!raw_lv_requested)
        {
            raw_video_enable();
            raw_lv_requested = 1;
        }
    }
    else if (RAW_IS_IDLE)
    {
        if (raw_lv_requested)
        {
            raw_video_disable();
            raw_lv_requested = 0;
        }
    }
}

/* returns color */
static int update_status(char * buffer, int buffer_size)
{
    /* Calculate the stats */
    int fps = fps_get_current_x1000();  /* FPS x1000 */
    int p = pre_recorded_frames();      /* pre-recorded frames */

    if (fps == 0)
    {
        return COLOR_DARK_RED;
    }

    int r = (frame_count - 1 - p);      /* recorded frames */
    int t = (r * 1000) / fps;           /* recorded time - truncated */

    /* estimate how many number of frames we can record from now on */
    int predicted_frames_left = predict_frames(
        measured_write_speed * 1024 / 105 * 1024,
        count_free_slots()
    );

    /* estimate time left */
    int time_left = predicted_frames_left * 1000 / fps;

    /* string length */
    int len = 0;

    if (!buffer_full) 
    {
        /* time display while recording */
        len = snprintf(buffer, buffer_size, "%02d:%02d", t/60, t%60);

        /* special display for pre-recording */
        if (raw_recording_state == RAW_PRE_RECORDING)
        {
            /* display as recorded + pre-recorded (optionally with frames) */
            /* sequence at 7.4 fps: 0.0, 0.1 ... 0.7, 1.0, 1.1 ... 1.6, 2.0, 2.1 ... 2.7, 3.0 ... */
            /* (full seconds considered at 0, 8, 15, 23, 30, 37, 45, 52, 60, 67, 74...) */
            int P = (p * 1000) / fps;
            int R = (r * 1000) / fps;
            int rm = R / 60;
            int rs = R % 60;
            int rf = r - ((rs + rm * 60) * fps + 999) / 1000;
            int ps = P % 60;
            int pf = p - (ps * fps + 999) / 1000;

            /* show decimals? */
            /* recorded time: only for very short times (otherwise it's visual clutter) */
            /* pre-recorded: only when buffer is limited by available memory */
            int rd = rf && R < 5;
            int pd = pf && pre_recording_buffer_full();

            /* build the string */
            len = 0;
            if (1)  len += snprintf(buffer + len, buffer_size - len, "%02d:%02d", rm, rs);
            if (rd) len += snprintf(buffer + len, buffer_size - len, ".%df", rf);
            if (1)  len += snprintf(buffer + len, buffer_size - len, " + %02d", ps);
            if (pd) len += snprintf(buffer + len, buffer_size - len, ".%df", pf);

            /* display in blue */
            return COLOR_BLUE;
        }
        else if (!RAW_IS_RECORDING)
        {
            /* preparing (including the card warm-up), finishing: not
             * green from the last take's write speed before capture */
            return COLOR_YELLOW;
        }
        else if (predicted_frames_left > 10000)
        {
            /* assume continuous recording */
            return COLOR_GREEN1;
        }
        else
        {
            if (time_left < 100)
            {
                len += snprintf(buffer + len, buffer_size - len, " ~ %02d", time_left);
            }

            /* warning - recording not continuous */
            return (time_left < 10) ? COLOR_DARK_RED : COLOR_ORANGE;
        }
    } 
    else 
    {
        /* recording stopped - show number of frames */ 
        len = snprintf(buffer, buffer_size, "%d frames", frame_count - 1);
        return COLOR_DARK_RED;
    }
}

/* Display recording status in top info bar */
static LVINFO_UPDATE_FUNC(recording_status)
{
    static int aux = 0;
    static int prev_color = 0;
    static int prev_state = -1;
    /* redraw right away when the state changes (yellow to green when
     * capture starts after the card warm-up) */
    int state_changed = (raw_recording_state != prev_state);
    prev_state = raw_recording_state;
    if (!should_run_polling_action(800, &aux) && !state_changed)
    {
        /* don't update much more often than 1 second */
        item->color_bg = prev_color;
        return;
    }

    LVINFO_BUFFER(24);
    
    if ((indicator_display != INDICATOR_IN_LVINFO) || RAW_IS_IDLE) return;
    if (!measured_write_speed) return;

    prev_color = item->color_bg = update_status(buffer, sizeof(buffer));
}

/* Display the 'Recording...' icon and status */
static REQUIRES(ShootTask)
void show_recording_status()
{
    static int auxrec = INT_MIN;
    int redraw_interval = (show_graph == 2) ? 50 : 1000;
    if (!should_run_polling_action(redraw_interval, &auxrec))
    {
        /* don't update very often */
        return;
    }

    /* update average write speed */
    int speed[CARD_COUNT] = {0};
    int idle_percent[CARD_COUNT] = {0};
    int num_tasks = (card_spanning) ? CARD_COUNT : 1;
    if (RAW_IS_RECORDING && !buffer_full)
    {
        measured_write_speed = 0;
        for (int i = 0; i < num_tasks; ++i)
        {
            if (writing_time[i])
            {
                speed[i] += written_total[i] * 100 / 1024 / writing_time[i]; // KiB and msec -> MiB/s x100
                idle_percent[i] = idle_time[i] * 100 / (writing_time[i] + idle_time[i]);
                measured_write_speeds[i] = speed[i];
                measured_write_speed += measured_write_speeds[i];
                speed[i] /= 10;
            }
        }
    }

    /* Determine if we should redraw */
    if (!RAW_IS_IDLE && liveview_display_idle())
    {
        switch (indicator_display)
        {
            case INDICATOR_IN_LVINFO:
                /* If displaying in the info bar, force a refresh */
                lens_display_set_dirty();
                break;

            case INDICATOR_RAW_BUFFER:
                show_buffer_status();
                /* fall-through */
                break;

            case INDICATOR_ON_SCREEN:
            {
                /* Position the Recording Icon */
                int rl_x = 500;
                int rl_y = 40;
                int rl_icon_width=0;

                /* Use the same status as the LVInfo indicator */
                char status[16];
                int rl_color = update_status(status, sizeof(status));
                int len = strlen(status);
                snprintf(status + len, sizeof(status) - len, "               ");

                /* Draw the movie camera icon */
                rl_icon_width = bfnt_draw_char(
                    ICON_ML_MOVIE,
                    rl_x, rl_y,
                    rl_color, NO_BG_ERASE
                );

                /* Display the Status */
                bmp_printf(
                    FONT(FONT_MED, COLOR_WHITE, COLOR_BG_DARK),
                    rl_x+rl_icon_width+5, rl_y+5,
                    status
                );

                /* Additional info over the LVInfo indicator */
                /* (recording speed etc) */
                for (int i = 0; i < num_tasks; ++i)
                {
                    if (writing_time[i])
                    {
                        char msg[64];
                        snprintf(msg, sizeof(msg), "%d.%01dMB/s", speed[i]/10, speed[i]%10);
                        if (idle_time[i])
                        {
                            if (idle_percent[i])
                            {
                                STR_APPEND(msg, ", %d%% idle", idle_percent[i]);
                            }
                            else
                            {
                                STR_APPEND(msg,", %dms idle", idle_time[i]);
                            }
                        }
                        bmp_printf(FONT(FONT_SMALL, COLOR_WHITE, COLOR_BG_DARK),
                                   rl_x + rl_icon_width + 5,
                                   rl_y + 5 + font_med.height + font_small.height * i,
                                   "%s  ", msg);
                    }
                }
            }
        }
    }
}

static REQUIRES(ShootTask) EXCLUDES(settings_sem)
unsigned int raw_rec_polling_cbr(unsigned int unused)
{
    if (!compress_mq) return 0;

    raw_menu_refresh();

    raw_lv_request_update();

    /* auto-disable raw video in photo mode or outside LiveView */
    int raw_video_active = raw_video_enabled && lv && is_movie_mode();

    /* when Canon state changes, their memory layout may change too
     * reallocate the memory when this happens */
    static int prev_state = -1;
    static int realloc = 0;
    int current_state =
        (raw_video_active   ? 1 : 0) |      /* force realloc when re-enabling */
        (RECORDING_H264     ? 2 : 0) ;      /* this one can be tricky */
      //(lv_dispsize == 1   ? 4 : 0) ;      /* needed? */

    /* changing video mode or picture quality
     * may also require reallocation
     * squeeze everything here (a bit hackish) */
    current_state ^= (pic_quality << 4);
    current_state ^= (video_mode_resolution << 8);
    current_state ^= (video_mode_fps << 16);
    current_state ^= (video_mode_crop << 24);

    if (current_state != prev_state)
    {
        realloc = 1;
    }
    prev_state = current_state;

    /* caveat: we may get out of LiveView before recording fully stops
     * don't free the resources if the raw video task is still active */
    if (!raw_video_active && RAW_IS_IDLE)
    {
        /* raw video turned off? free any resources we might have got */
        if (shoot_mem_suite || srm_mem_suite)
        {
            gui_uilock(UILOCK_EVERYTHING);
            take_semaphore(settings_sem, 0);
            free_buffers();
            give_semaphore(settings_sem);
            gui_uilock(UILOCK_NONE);
        }
        return 0;
    }

    /* reallocate buffers if needed (only if not recording) */
    if (realloc && (RAW_IS_IDLE || RAW_IS_PREPARING) && gui_state == GUISTATE_IDLE)
    {
        gui_uilock(UILOCK_EVERYTHING);
        take_semaphore(settings_sem, 0);
        realloc_buffers();
        realloc = 0;
        give_semaphore(settings_sem);
        gui_uilock(UILOCK_NONE);
    }

    /* update settings when changing video modes (outside menu) */
    if (RAW_IS_IDLE && !gui_menu_shown())
    {
        refresh_raw_settings(0);
    }
    
    /* update status messages */
    show_recording_status();

    return 0;
}

static void unhack_liveview_vsync(int unused);

static REQUIRES(LiveViewTask)
void FAST hack_liveview_vsync()
{
    if (cam_5d2 || cam_50d)
    {
        /* try to fix pink preview in zoom mode (5D2/50D) */
        if (lv_dispsize > 1 && !get_halfshutter_pressed())
        {
            if (RAW_IS_IDLE)
            {
                /**
                 * This register seems to be raw type on digic 4; digic 5 has it at c0f37014
                 * - default is 5 on 5D2 with lv_save_raw, 0xB without, 4 is lv_af_raw
                 * - don't record this: you will have lots of bad pixels (no big deal if you can remove them)
                 * - don't record lv_af_raw: you will have random colored dots that contain focus info; their position is not fixed, so you can't remove them
                 * - use half-shutter heuristic for clean silent pics
                 * 
                 * Reason for overriding here:
                 * - if you use lv_af_raw, you can no longer restore it when you start recording.
                 * - if you override here, image quality is restored as soon as you stop overriding
                 * - but pink preview is also restored, you can't have both
                 */
                
                *(volatile uint32_t*)0xc0f08114 = 0;
            }
            else
            {
                /**
                 * While recording, we will have pink image
                 * Make it grayscale and bring the shadows down a bit
                 * (these registers will only touch the preview, not the recorded image)
                 */
                *(volatile uint32_t*)0xc0f0f070 = 0x01000100;
                //~ *(volatile uint32_t*)0xc0f0e094 = 0;
                *(volatile uint32_t*)0xc0f0f1c4 = 0xFFFFFFFF;
            }
        }
    }
    
    if (!PREVIEW_HACKED) return;
    
    if (RAW_IS_RECORDING && frame_count == 0)
    {
        for (int channel = 0; channel < 32; channel++)
        {
            /* silence out the EDMACs used for HD and LV buffers */
            int pitch = edmac_get_length(channel) & 0xFFFF;
            if (pitch == vram_lv.pitch || pitch == vram_hd.pitch)
            {
                uint32_t reg = edmac_get_base(channel);
                //printf("Hack %d %x %dx%d\n", channel, reg, shamem_read(reg + 0x10) & 0xFFFF, shamem_read(reg + 0x10) >> 16);
                *(volatile uint32_t *)(reg + 0x10) = shamem_read(reg + 0x10) & 0xFFFF;
            }
        }
    }

    /* note: we are pausing and resuming LiveView at the end anyway
     * so undoing this hack is no longer needed */
}

static REQUIRES(RawRecTask)
void hack_liveview(int unhack)
{
    if (small_hacks)
    {
        /* disable canon graphics (gains a little speed) */
        static int canon_gui_was_enabled;
        if (!unhack)
        {
            canon_gui_was_enabled = !canon_gui_front_buffer_disabled();
            canon_gui_disable_front_buffer();
        }
        else if (canon_gui_was_enabled)
        {
            canon_gui_enable_front_buffer(0);
            canon_gui_was_enabled = 0;
        }

        /* disable auto exposure and auto white balance */
        call("aewb_enableaewb", unhack ? 1 : 0);  /* for new cameras */
        call("lv_ae",           unhack ? 1 : 0);  /* for old cameras */
        call("lv_wb",           unhack ? 1 : 0);
        
        /* change dialog refresh timer from 50ms to 8192ms */
        uint32_t dialog_refresh_timer_addr = /* in StartDialogRefreshTimer */
            cam_50d ? 0xffa84e00 :
            cam_5d2 ? 0xffaac640 :
            cam_5d3_113 ? 0xff4acda4 :
            cam_5d3_123 ? 0xFF4B7648 :
            cam_550d ? 0xFF2FE5E4 :
            cam_600d ? 0xFF37AA18 :
            cam_650d ? 0xFF527E38 :
            cam_6d   ? 0xFF52C684 :
            cam_eos_m ? 0xFF539C1C :
            cam_700d ? 0xFF52BB60 :
            cam_70d ? 0xff558ff0 :
            cam_7d  ? 0xFF345788 :
            cam_60d ? 0xff36fa3c :
            cam_100d ? 0xFF542580 :
            cam_500d ? 0xFF2ABEF8 :
            cam_1100d ? 0xFF373384 :
            /* ... */
            0;
        uint32_t dialog_refresh_timer_orig_instr = 0xe3a00032; /* mov r0, #50 */
        uint32_t dialog_refresh_timer_new_instr  = 0xe3a00a02; /* change to mov r0, #8192 */

        if (dialog_refresh_timer_addr)
        {
            if (!unhack) /* hack */
            {
                struct patch patch =
                {
                    .addr = (uint8_t *)dialog_refresh_timer_addr,
                    .old_value = dialog_refresh_timer_orig_instr,
                    .new_value = dialog_refresh_timer_new_instr,
                    .size = 4,
                    .description = "raw_rec: slow down Canon dialog refresh timer",
                    .is_instruction = 1
                };
                int err = apply_patches(&patch, 1);
                
                if (err)
                {
                    NotifyBox(1000, "Hack error at %x:\nexpected %x, got %x", dialog_refresh_timer_addr, dialog_refresh_timer_orig_instr, *(volatile uint32_t*)dialog_refresh_timer_addr);
                    beep_custom(1000, 2000, 1);
                }
            }
            else /* unhack */
            {
                unpatch_memory(dialog_refresh_timer_addr);
            }
        }
    }
}

static REQUIRES(LiveViewTask) FAST
int choose_next_capture_slot()
{
    /* keep on rolling? */
    /* O(1) */
    if (
        capture_slot >= 0 && 
        capture_slot + 1 < total_slot_count && 
        slots[capture_slot + 1].ptr == slots[capture_slot].ptr + slots[capture_slot].size && 
        slots[capture_slot + 1].status == SLOT_FREE &&
        !force_new_buffer
       )
        return capture_slot + 1;

    /* choose a new buffer? */
    /* choose the largest contiguous free section */
    /* O(n), n = total_slot_count */
    int len = 0;
    void* prev_ptr = PTR_INVALID;
    int prev_size = 0;
    int best_len = 0;
    int best_index = -1;
    for (int i = 0; i < total_slot_count; i++)
    {
        if (slots[i].status == SLOT_FREE)
        {
            if (slots[i].ptr == prev_ptr + prev_size)
            {
                len++;
                prev_ptr = slots[i].ptr;
                prev_size = slots[i].size;
                if (len > best_len)
                {
                    best_len = len;
                    best_index = i - len + 1;
                }
            }
            else
            {
                len = 1;
                prev_ptr = slots[i].ptr;
                prev_size = slots[i].size;
                if (len > best_len)
                {
                    best_len = len;
                    best_index = i;
                }
            }
        }
        else
        {
            len = 0;
            prev_ptr = PTR_INVALID;
        }
    }

    /* fixme: */
    /* avoid 32MB writes, they are slower (they require two DMA calls) */
    /* go back a few K and the speed is restored */
    //~ best_len = MIN(best_len, (32*1024*1024 - 8192) / max_frame_size);
    
    force_new_buffer = 0;

    return best_index;
}

static NO_THREAD_SAFETY_ANALYSIS    /* fixme */
void shrink_slot(int slot_index, int new_frame_size)
{
    uint32_t old_int = cli();

    int i = slot_index;
    if (i < 0)
        return;

    /* round to 512 multiples for file write speed - see frame_size_padded */
    int new_size = (VIDF_HDR_SIZE + new_frame_size + 4 + 511) & ~511;
    int old_size = slots[i].size;
    int dif_size = old_size - new_size;
    ASSERT(dif_size >= 0);

    //printf("Shrink slot %d from %d to %d.\n", i, old_size, new_size);
    
    if (dif_size ==  0)
    {
        /* nothing to do */
        sei(old_int);
        return;
    }

    slots[i].size = new_size;
    slots[i].payload_size = new_frame_size;
    ((mlv_vidf_hdr_t*)slots[i].ptr)->blockSize
        = slots[i].size;

    int linked =
        (i+1 < total_slot_count) &&
        (slots[i+1].status == SLOT_FREE || slots[i+1].status == SLOT_RESERVED) &&
        (slots[i+1].ptr == slots[i].ptr + old_size);

    if (linked)
    {
        /* adjust the next slot from the same chunk (increase its size) */
        slots[i+1].ptr  -= dif_size;
        slots[i+1].size += dif_size;
        
        /* if it's big enough, mark it as available */
        if (slots[i+1].size >= max_frame_size)
        {
            if (slots[i+1].status == SLOT_RESERVED)
            {
                //printf("Slot %d becomes available (%d >= %d).\n", i, slots[i+1].size, max_frame_size);
                slots[i+1].status = SLOT_FREE;
                valid_slot_count++;
            }
            else
            {
                /* existing free slots will get shifted, without changing their size */
                ASSERT(slots[i+1].size - dif_size == max_frame_size);
                ASSERT(slots[i+1].status == SLOT_FREE);
            }
            shrink_slot(i+1, max_frame_size - VIDF_HDR_SIZE - 4);
            ASSERT(slots[i+1].size == max_frame_size);
        }
    }

    sei(old_int);
}

static NO_THREAD_SAFETY_ANALYSIS    /* fixme */
void free_slot(int slot_index)
{
    /* this is called from both vsync and raw_rec_task */
    uint32_t old_int = cli();

    int i = slot_index;

    if (ps_ring)
    {
        if (i >= ps_ring_first)
        {
            /* a ring frame: its space is reused once older ones are written */
            slots[i].status = SLOT_RESERVED;
            slots[i].ptr = 0;
            slots[i].size = 0;
        }
        else
        {
            /* an audio slot (mlv_rec_release_slot may have trimmed it) */
            slots[i].status = SLOT_FREE;
            slots[i].size = PS_AUDIO_SLOT_SIZE;
            slots[i].is_meta = 0;
        }
        sei(old_int);
        return;
    }

    slots[i].status = SLOT_RESERVED;
    valid_slot_count--;

    if (slots[i].size == max_frame_size)
    {
        slots[i].status = SLOT_FREE;
        valid_slot_count++;
        sei(old_int);
        return;
    }

    ASSERT(slots[i].size < max_frame_size);

    /* re-allocate all reserved slots from this chunk to full frames */
    /* the remaining reserved slots will be moved at the end */

    /* find first slot from this chunk */
    while ((i-1 >= 0) &&
           (slots[i-1].status == SLOT_FREE || slots[i-1].status == SLOT_RESERVED) &&
           (slots[i].ptr == slots[i-1].ptr + slots[i-1].size))
    {
        i--;
    }
    int start = i;

    /* find last slot from this chunk */
    i = slot_index;
    while ((i+1 < total_slot_count) &&
           (slots[i+1].status == SLOT_FREE || slots[i+1].status == SLOT_RESERVED) &&
           (slots[i+1].ptr == slots[i].ptr + slots[i].size))
    {
        i++;
    }
    int end = i;

    //printf("Reallocating slots %d...%d.\n", start, end);
    void * start_ptr = slots[start].ptr;
    void * end_ptr = slots[end].ptr + slots[end].size;
    void * ptr = start_ptr;
    for (i = start; i <= end; i++)
    {
        slots[i].ptr = ptr;
        
        if (slots[i].status == SLOT_FREE)
        {
            valid_slot_count--;
        }

        if (ptr + max_frame_size <= end_ptr)
        {
            slots[i].status = SLOT_FREE;
            slots[i].size = max_frame_size;
            valid_slot_count++;
        }
        else
        {
            /* first reserved slot will have non-zero size */
            /* all others 0 */
            slots[i].status = SLOT_RESERVED;
            slots[i].size = end_ptr - ptr;
            ASSERT(slots[i].size < max_frame_size);
        }
        ptr += slots[i].size;
    }

    sei(old_int);
}

static REQUIRES(LiveViewTask)
void FAST pre_record_discard_frame()
{
    /* discard old frames */
    /* also adjust frame_count so all frames start from 1,
     * just like the rest of the code assumes */

    for (int i = 0; i < total_slot_count; i++)
    {
        /* at the moment of this call, there should be no slots in progress */
        ASSERT(slots[i].status != SLOT_CAPTURING);

        /* first frame is "pre_record_first_frame" */
        if (slots[i].status == SLOT_FULL)
        {
            if (slots[i].frame_number == pre_record_first_frame)
            {
                free_slot(i);
                frame_count--;
            }
            else if (slots[i].frame_number > pre_record_first_frame)
            {
                slots[i].frame_number--;
                ((mlv_vidf_hdr_t*)slots[i].ptr)->frameNumber
                    = slots[i].frame_number - 1;
            }
        }
    }
}

static REQUIRES(LiveViewTask)
void FAST pre_record_queue_frames()
{
    /* queue all captured frames for writing */
    /* (they are numbered from 1 to frame_count-1; frame 0 is skipped) */
    /* they are not ordered, which complicates things a bit */
    printf("Pre-rec: queueing frames %d to %d.\n", pre_record_first_frame, frame_count-1);

    int i = 0;
    for (int current_frame = pre_record_first_frame; current_frame < frame_count; current_frame++)
    {
        /* consecutive frames tend to be grouped, 
         * so this loop will not run every time */
        while (slots[i].status != SLOT_FULL || slots[i].frame_number != current_frame)
        {
            INC_MOD(i, total_slot_count);
        }
        
        writing_queue[writing_queue_tail] = i;
        INC_MOD(writing_queue_tail, COUNT(writing_queue));
        INC_MOD(i, total_slot_count);
    }
}

static REQUIRES(LiveViewTask)
void pre_record_discard_frame_if_no_free_slots()
{
    for (int i = 0; i < total_slot_count; i++)
    {
        if (slots[i].status == SLOT_FREE)
        {
            return;
        }
    }

    pre_record_discard_frame();
}

static REQUIRES(LiveViewTask)
void FAST pre_record_vsync_step()
{
    if (raw_recording_state == RAW_RECORDING)
    {
        if (!pre_record_triggered)
        {
            /* return to pre-recording state */
            pre_record_first_frame = frame_count;
            raw_recording_state = RAW_PRE_RECORDING;
            printf("Pre-rec: back to pre-recording (frame %d).\n", pre_record_first_frame);
            /* fall through the next block */
        }
    }

    if (raw_recording_state == RAW_PRE_RECORDING)
    {
        ASSERT(pre_record_num_frames);

        if (!pre_record_first_frame)
        {
            /* start pre-recording (first attempt) */
            pre_record_first_frame = frame_count;
            printf("Pre-rec: starting from frame %d.\n", pre_record_first_frame);
        }

        if (pre_record_triggered)
        {
            /* make sure we have a free slot, no matter what */
            pre_record_discard_frame_if_no_free_slots();

            pre_record_queue_frames();
    
            if (rec_trigger != REC_TRIGGER_HALFSHUTTER_PRE_ONLY)
            {
                /* done, from now on we can just record normally */
                raw_recording_state = RAW_RECORDING;
            }
            else
            {
                /* do not resume recording; just start a new pre-recording "session" */
                /* trick to allow reusing all frames for pre-recording */
                pre_record_triggered = 0;
                pre_record_first_frame = frame_count;
            }
        }
        else if (pre_recording_buffer_full())
        {
            pre_record_discard_frame();
        }
    }
}

#define FRAME_SENTINEL 0xA5A5A5A5 /* for double-checking EDMAC operations */

static REQUIRES(LiveViewTask)
void frame_add_checks(int slot_index)
{
    ASSERT(slots[slot_index].ptr);
    void* ptr = slots[slot_index].ptr + VIDF_HDR_SIZE;
    uint32_t edmac_size = (slots[slot_index].payload_size + 3) & ~3;
    uint32_t* frame_end = ptr + edmac_size - 4;
    uint32_t* after_frame = ptr + edmac_size;
    uint32_t* last_valid = slots[slot_index].ptr + slots[slot_index].size - 4;
    ASSERT(after_frame <= last_valid);
    *(volatile uint32_t*) frame_end = FRAME_SENTINEL; /* this will be overwritten by EDMAC */
    *(volatile uint32_t*) after_frame = FRAME_SENTINEL; /* this shalt not be overwritten */
}

static void frame_fake_edmac_check(int slot_index)
{
    ASSERT(slots[slot_index].ptr);
    void* ptr = slots[slot_index].ptr + VIDF_HDR_SIZE;
    uint32_t edmac_size = (slots[slot_index].payload_size + 3) & ~3;
    uint32_t* after_frame = ptr + edmac_size;
    *(volatile uint32_t*) after_frame = FRAME_SENTINEL;
}

// Returns:
// 1 for success.
// 0 for incomplete.
// -1 for data corruption detected.
static REQUIRES(RawRecTask)
int get_frame_save_status(int slot_index)
{
    ASSERT(slots[slot_index].ptr);
    void* ptr = slots[slot_index].ptr + VIDF_HDR_SIZE;
    uint32_t edmac_size = (slots[slot_index].payload_size + 3) & ~3;
    uint32_t* frame_end = ptr + edmac_size - 4;
    uint32_t* after_frame = ptr + edmac_size;
    if (*(volatile uint32_t*) after_frame != FRAME_SENTINEL)
    {
        /* EDMAC overflow */
        return -1;
    }
    
    if (*(volatile uint32_t*) frame_end == FRAME_SENTINEL)
    {
        /* frame not yet complete */
        return 0;
    }
    
    /* looks alright */
    return 1;
}

/* log EDMAC state every X microseconds */
static const int LOG_INTERVAL = 500;

static uint32_t edmac_start_clock = 0;

/* from edmac-memcpy.c */
extern uint32_t edmac_read_chan;
extern uint32_t raw_write_chan;

static uint32_t edmac_read_base;
static uint32_t edmac_wraw_base;
static uint32_t edmac_frame_duration;

static volatile uint32_t edmac_spy_active = 0;

static void FAST edmac_spy_poll(int last_expiry, void* unused)
{
    if (!edmac_spy_active)
    {
        /* finished */
        return;
    }

    /* schedule next call */
    SetHPTimerNextTick(last_expiry, LOG_INTERVAL, edmac_spy_poll, edmac_spy_poll, 0);

    /* this routine requires LCLK enabled */
    // SJE FIXME this MMIO seems the same on 200D and old cams,
    // but it should still be turned into a named constant or something.
    // See usage near string "hSemSio[channel]" by both 200D and 5D3.
    if (!(MEM(0xC0400008) & 0x2))
    {
        return;
    }

    /* both pointers are operating on raw buffer */
    /* make sure read is always in advance of write */
    uint32_t rd = MEM(edmac_read_base + 8);
    uint32_t wr = MEM(edmac_wraw_base + 8);

    /* only check when the channels are operating on raw buffer */
    uint32_t buf = (uint32_t) CACHEABLE(raw_info.buffer);
    uint32_t end = (uint32_t) CACHEABLE(raw_info.buffer) + raw_info.frame_size;
    if (rd < buf || rd > end) return;
    if (wr < buf || wr > end) return;

    /* plot the read and write pointers */
    uint32_t clock = GET_DIGIC_TIMER();
    uint32_t r_active = MEM(edmac_read_base);
    uint32_t w_active = MEM(edmac_wraw_base);
    int x  = 50 + (clock - edmac_start_clock) * 512 / edmac_frame_duration;
    if (x < 0 || x > 700) return;
    int yr = 360 - ((rd - buf) / 128) * 200 / (raw_info.frame_size / 128);
    int yw = 360 - ((wr - buf) / 128) * 200 / (raw_info.frame_size / 128);
    bmp_putpixel(x, yr, r_active ? COLOR_GREEN1 : COLOR_GRAY(50));
    bmp_putpixel(x, yw, w_active ? COLOR_RED : COLOR_BLACK);
}

static void edmac_start_spy()
{
    /* double-check whether we can use single-buffering */
    /* read from raw buffer is done on edmac_read_chan (edmac-memcpy) or 8 (5D3 lossless) */
    /* write to raw buffer is always done on raw_write_chan (EDMAC_RAW_SLURP) */
    edmac_read_base = edmac_get_base(OUTPUT_COMPRESSION ? 8 : edmac_read_chan);
    edmac_wraw_base = edmac_get_base(raw_write_chan);
    int fps = fps_get_current_x1000();
    if (fps == 0)
        return;

    edmac_frame_duration = 1e9 / fps;
    if (show_edmac && !edmac_spy_active && !RAW_IS_IDLE
        && edmac_read_base != 0xffffffff && edmac_wraw_base != 0xffffffff)
    {
        edmac_spy_active = 1;
        SetHPTimerAfterNow(LOG_INTERVAL, edmac_spy_poll, edmac_spy_poll, 0);
    }
}

static void edmac_stop_spy()
{
    edmac_spy_active = 0;
}


static void edmac_cbr_r(void *ctx)
{
}

static void edmac_cbr_w(void *ctx)
{
    edmac_active = 0;
    edmac_copy_rectangle_adv_cleanup();
}

/* compressed frame (CRX): fit the slot to it, as the LJ92 path does */
static void crx_check_compressed_size(int slot_index, int compressed_size)
{
    if (compressed_size <= 0)
    {
        /* no frame: write an empty VIDF (readers skip it) rather than a
         * full-size slot of stale data, which the writer asserts on */
        if (!RAW_IS_IDLE)
        {
            shrink_slot(slot_index, 0);
            frame_fake_edmac_check(slot_index);
        }
        return;
    }
    if (compressed_size > max_frame_size - VIDF_HDR_SIZE - 4)
    {
        printf("Compressed size too high - too much detail or noise?\n");
        buffer_full = 1;
        return;
    }
    if (!RAW_IS_IDLE)
    {
        shrink_slot(slot_index, compressed_size);
    }
    frame_fake_edmac_check(slot_index);
    measured_compression_ratio = (compressed_size/128) * 100 / (frame_size_uncompressed/128);
}

/* 1:1 takes: MLV_REC_EVENT_STARTED at the first frame, as process_frame
 * sends it, but from a task of its own: mlv_snd opens Canon's sound input
 * there (~230 ms), and on the compress task that held up the copies until
 * the slots ran out */
static void ps_started_task()
{
    mlv_rec_call_cbr(MLV_REC_EVENT_STARTED, NULL);
    ps_sound_t0 = get_us_clock();
}

/* Canon's CR3 encoder reads the crop straight from the LV buffer, any
 * pitch: from a 4-byte aligned address (8 px at 12-bit, 16 px at 10/14-bit)
 * plus a pixel offset, so the crop starts where the other formats' does.
 * No EDMAC copy.  Returns the compressed size (< 0: error); x / y0: where
 * the crop starts. */
static int crx_encode_crop(void *fullSizeBuffer, void *out, int out_max, int *x_out, int *y0_out, int *enc_us, int *copy_us)
{
    static int crx_w, crx_h, crx_bpp, crx_pitch, crx_lossy = -1;
    int pitch_px = raw_info.pitch * 8 / BPP;
    int lossy = (crx_compress == 2);
    if (crx_w != res_x || crx_h != res_y || crx_bpp != BPP || crx_pitch != pitch_px || crx_lossy != lossy)
    {
        crx_enc_setup(res_x, res_y, BPP, pitch_px, lossy);
        crx_w = res_x; crx_h = res_y; crx_bpp = BPP; crx_pitch = pitch_px; crx_lossy = lossy;
    }
    int unit = 32 / (BPP & -BPP);
    int x = (skip_x + 7) & ~7;
    int x0 = x - x % unit;
    int y0 = CROP_Y0;
    *x_out = x;
    *y0_out = y0;
    void * src = fullSizeBuffer + y0 * raw_info.pitch + x0 * BPP / 8;
    return crx_enc_frame(src, x - x0, out, out_max, enc_us, copy_us);
}

static void compress_task()
{
    ASSERT(compress_mq == 0);
    compress_mq = msg_queue_create("compress_mq", 10);
    ASSERT(compress_mq);

    /* fixme: setting size 0x41a100, 0x41a200 or nearby value results in lockup, why?! */
    /* fixme: will overflow if the input data is not a valid image */

    /* run forever */
    while (1)
    {
        uint32_t msg;
        msg_queue_receive(compress_mq, (struct event**)&msg, 0);

        if (msg == (uint32_t) INT_MAX)
        {
            /* start recording */

            if (OUTPUT_COMPRESSION == 0)
            {
                /* get exclusive access to our edmac channels */
                edmac_memcpy_res_lock();
                printf("EDMAC copy resources locked.\n");
            }
            crx_sum_enc_us = crx_sum_copy_us = crx_max_us = crx_frames = 0;

            edmac_start_spy();

            continue;
        }

        if (msg == (uint32_t) INT_MIN)
        {
            /* stop_recording */

            if (OUTPUT_COMPRESSION == 0)
            {
                /* exclusive edmac access no longer needed */
                edmac_memcpy_res_unlock();
                printf("EDMAC copy resources unlocked.\n");
            }
            if (crx_frames)
            {
                printf("CRX: %d frames, encode %d us, copy %d us avg, max %d us\n",
                    crx_frames, crx_sum_enc_us / crx_frames, crx_sum_copy_us / crx_frames, crx_max_us);
            }

            edmac_stop_spy();
            compress_stopped = 1;

            continue;
        }

        if (msg == CRX_MEASURE_MSG)
        {
            /* warm-up of a CRX take: encode the current LiveView frame
             * into the ring's start (unused until recording starts) for
             * its size only */
            int x, y0, enc_us, copy_us;
            int size = crx_encode_crop(UNCACHEABLE(raw_info.buffer), ps_ring_reg[0].base + VIDF_HDR_SIZE,
                                       max_frame_size - VIDF_HDR_SIZE - 4 - 512 - 16, &x, &y0, &enc_us, &copy_us);
            if (size > 0)
            {
                ps_meas_size[ps_meas_n % PS_MEAS_FRAMES] = (VIDF_HDR_SIZE + ((size + 3) & ~3) + 8 + 511) & ~511;
                ps_meas_n++;
            }
            crx_measure_pending = 0;
            continue;
        }

        int slot_index = msg & 0xFFFF;
        if (slot_index < 0)
            continue;

        int fullsize_index = msg >> 16;

        /* we must receive a slot marked as "capturing in progress" */
        ASSERT(slots[slot_index].status == SLOT_CAPTURING);
        ASSERT(slots[slot_index].ptr);

        void* out_ptr = slots[slot_index].ptr + VIDF_HDR_SIZE;
        void* fullSizeBuffer = fullsize_buffers[fullsize_index];

        edmac_start_clock = GET_DIGIC_TIMER();

        if (ps_take)
        {
            /* 1:1 source: Canon's encoder made the frame; ps_frame_take
             * put its header in the slot, the parts follow it (the
             * frames come in order, so the oldest pending one is ours) */
            struct ps_frame *f = &ps_pending[ps_pend_head % PS_PENDING];
            ASSERT(f->slot == slot_index);

            uint64_t t = get_us_clock();
            int data = crx_copy_parts((uint8_t *) out_ptr + f->hdr_size, f->n, f->addr, f->size);
            int copy_us = get_us_clock() - t;
            if (ps_movie)
            {
                preshoot_movie_release(f->handle);
            }
            int compressed_size = f->hdr_size + data;
            ps_pend_head++;
            crx_last_copy_us = copy_us;
            if (!RAW_IS_IDLE)
            {
                crx_sum_copy_us += copy_us;
                crx_max_us = MAX(crx_max_us, copy_us);
                crx_frames++;
                tl_add('E', slots[slot_index].frame_number, compressed_size, copy_us);
            }
            if (ps_ring)
            {
                /* the slot was sized for this frame */
                if (compressed_size != slots[slot_index].payload_size)
                {
                    printf("1:1: frame %d is %d bytes, slot for %d\n", slots[slot_index].frame_number,
                           compressed_size, slots[slot_index].payload_size);
                }
                frame_fake_edmac_check(slot_index);
                measured_compression_ratio = (compressed_size / 128) * 100 / (frame_size_uncompressed / 128);
            }
            else
            {
                crx_check_compressed_size(slot_index, compressed_size);
            }
        }
        else if (OUTPUT_CRX)
        {
            int x = 0, y0 = 0, enc_us = 0, copy_us = 0;
            /* ring slots need room for the frame check after the data */
            int out_max = max_frame_size - VIDF_HDR_SIZE - 4 - (ps_ring ? 512 + 16 : 0);
            int compressed_size = crx_encode_crop(fullSizeBuffer, out_ptr, out_max, &x, &y0, &enc_us, &copy_us);
            ((mlv_vidf_hdr_t *) slots[slot_index].ptr)->cropPosX = x;
            ((mlv_vidf_hdr_t *) slots[slot_index].ptr)->cropPosY = y0;
            crx_last_enc_us = enc_us;
            crx_last_copy_us = copy_us;
            if (!RAW_IS_IDLE)
            {
                crx_sum_enc_us += enc_us;
                crx_sum_copy_us += copy_us;
                crx_max_us = MAX(crx_max_us, enc_us + copy_us);
                crx_frames++;
            }
            /* one failed frame becomes an empty VIDF (readers skip it);
             * stop only if the encoder keeps failing */
            static int crx_errors_in_row = 0;
            if (compressed_size < 0 && !RAW_IS_IDLE)
            {
                crx_errors_in_row++;
                printf("CRX error %d at frame %d (%d in a row)\n", compressed_size, frame_count-1, crx_errors_in_row);
                if (crx_errors_in_row >= 5)
                {
                    buffer_full = 1;
                }
            }
            else if (compressed_size > 0)
            {
                crx_errors_in_row = 0;
            }
            if (!RAW_IS_IDLE)
            {
                tl_add('E', slots[slot_index].frame_number, compressed_size, enc_us + copy_us);
            }
            if (ps_ring)
            {
                /* an empty VIDF if it failed (readers skip it) */
                ps_ring_shrink(slot_index, compressed_size);
                frame_fake_edmac_check(slot_index);
                if (compressed_size > 0)
                {
                    measured_compression_ratio = (compressed_size / 128) * 100 / (frame_size_uncompressed / 128);
                }
            }
            else
            {
                crx_check_compressed_size(slot_index, compressed_size);
            }
        }
        else if (OUTPUT_COMPRESSION)
        {
            /* PackMem appears to require stricter memory alignment */
            ASSERT(((uint32_t)out_ptr & 0x3F) == 0);
            ASSERT((max_frame_size & 0xFFF) == 0);
            struct memSuite * outSuite = CreateMemorySuite(out_ptr, max_frame_size, 0);
            ASSERT(outSuite);

            int compressed_size = lossless_compress_raw_rectangle(
                outSuite, fullSizeBuffer,
                raw_info.width, (skip_x + 7) & ~7, CROP_Y0,
                res_x, res_y
            );

            /* only report compression errors while recording
             * some of them appear during video mode switches
             * unlikely to cause actual trouble - silence them for now */
            if (compressed_size < 0 && !RAW_IS_IDLE)
            {
                printf("Compression error %d at frame %d\n", compressed_size, frame_count-1);
                ASSERT(0);
            }

            DeleteMemorySuite(outSuite);

            if (1)
            {
                if (compressed_size >= frame_size_uncompressed)
                {
                    printf("\nCompressed size higher than uncompressed - corrupted frame?\n");
                    printf("Please reboot, then decrease vertical resolution in crop_rec menu.\n\n");
                    buffer_full = 1;
                    ASSERT(0);
                }
                else if (compressed_size > max_frame_size - VIDF_HDR_SIZE - 4)
                {
                    printf("Compressed size too high - too much detail or noise?\n");
                    printf("Consider using uncompressed 10/12-bit.");
                    buffer_full = 1;
                    ASSERT(0);
                }

                /* resize frame slots on the fly, to compressed size */
                if (!RAW_IS_IDLE)
                {
                    shrink_slot(slot_index, MIN(compressed_size, max_frame_size - VIDF_HDR_SIZE - 4));
                }
                
                /* our old EDMAC check assumes frame sizes known in advance - not the case here */
                frame_fake_edmac_check(slot_index);
            }

            if (compressed_size > 0)
            {
                measured_compression_ratio = (compressed_size/128) * 100 / (frame_size_uncompressed/128);
            }
        }
        else
        {
            edmac_active = 1;
            void * copied = edmac_copy_rectangle_cbr_start(
                (void*)out_ptr, fullSizeBuffer,
                raw_info.pitch, (skip_x + 7)/8*BPP, CROP_Y0,
                res_x * BPP/8, 0, 0,
                res_x * BPP/8, res_y,
                &edmac_cbr_r, &edmac_cbr_w, NULL
            );
            if (!copied)
            {
                /* the copy didn't start (or timed out), so its CBR won't
                 * clear edmac_active; stop cleanly instead of reporting
                 * "EDMAC timeout" on every frame */
                printf("EDMAC copy failed (%d x %d, %d bytes/row)\n", res_x, res_y, res_x * BPP/8);
                edmac_active = 0;
                buffer_full = 1;
            }
        }
        
        /* mark it as completed */
        slots[slot_index].status = SLOT_FULL;
    }
}

static REQUIRES(LiveViewTask) FAST
void process_frame(int next_fullsize_buffer_pos)
{
    /* skip the first frame(s) */
    if (frame_count <= 0)
    {
        frame_count++;
        return;
    }

    /* some modules may do some specific stuff right when we started recording */
    if (frame_count == 1)
    {
        mlv_rec_call_cbr(MLV_REC_EVENT_STARTED, NULL);
    }

    /* other modules can ask for some frames to skip, e.g. for syncing audio */
    if (skip_frames > 0)
    {
        skip_frames--;
        return;
    }
    
    if (edmac_active)
    {
        /* EDMAC too slow */
        NotifyBox(2000, "EDMAC timeout.");
        buffer_full = 1;
        return;
    }
    
    pre_record_vsync_step();
    
    /* where to save the next frame? (CRX ring: worst case now, shrunk to
     * the frame once encoded) */
    if (ps_ring)
    {
        capture_slot = ps_ring_alloc(max_frame_size);
        if (capture_slot >= 0)
        {
            slots[capture_slot].payload_size = max_frame_size - VIDF_HDR_SIZE - 4;
        }
    }
    else
    {
        capture_slot = choose_next_capture_slot(capture_slot);
    }

    if (capture_slot < 0 && raw_recording_state == RAW_PRE_RECORDING)
    {
        /* pre-recording? we can just discard frames as needed */
        do
        {
            pre_record_discard_frame();
            capture_slot = choose_next_capture_slot();
            skipped_frames++;
        }
        while (capture_slot < 0);
        bmp_printf(FONT_MED, 50, 50, "Skipped %d frames", skipped_frames);
    }

    if (capture_slot >= 0)
    {
        /* okay */
        slots[capture_slot].frame_number = frame_count;
        slots[capture_slot].status = SLOT_CAPTURING;
        frame_add_checks(capture_slot);
        tl_add('C', frame_count, capture_slot, count_free_slots());

        if (raw_recording_state == RAW_PRE_RECORDING)
        {
            /* pre-recording before trigger? don't queue frames for writing */
            /* (do nothing here) */
        }
        else
        {
            /* send it for saving, even if it isn't done yet */
            /* (the recording thread will wait until it's done) */
            writing_queue[writing_queue_tail] = capture_slot;
            INC_MOD(writing_queue_tail, COUNT(writing_queue));
        }
    }
    else
    {
        /* card too slow */
        tl_add('F', frame_count, 0, 0);
        buffer_full = 1;
        return;
    }

    /* set VIDF metadata for this frame */
    vidf_hdr.frameNumber = slots[capture_slot].frame_number - 1;
    mlv_set_timestamp((mlv_hdr_t*)&vidf_hdr, mlv_start_timestamp);
    vfit_add(vidf_hdr.timestamp);
    vidf_hdr.cropPosX = (skip_x + 7) & ~7;
    vidf_hdr.cropPosY = CROP_Y0;
    vidf_hdr.panPosX = skip_x;
    vidf_hdr.panPosY = skip_y;
    *(mlv_vidf_hdr_t*)(slots[capture_slot].ptr) = vidf_hdr;

    //~ printf("saving frame %d: slot %d ptr %x\n", frame_count, capture_slot, ptr);

    /* copy current frame to our buffer and crop it to its final size */
    /* for some reason, compression cannot be started from vsync */
    /* let's delegate it to another task */
    ASSERT(compress_mq);
    msg_queue_post(compress_mq, capture_slot | (next_fullsize_buffer_pos << 16));

    /* advance to next frame */
    frame_count++;

    return;
}

/* 1:1 source: a frame Canon finished encoding (AlgsMgr's task, before
 * Canon's own callback; handle as for crx_copy_parts).  Does what
 * process_frame does for a LiveView frame; the parts are copied by the
 * compress task, but Canon's sample header lives in a heap buffer Canon
 * reuses soon: that one is copied here. */
static NO_THREAD_SAFETY_ANALYSIS
int ps_frame_take(uint32_t handle)
{
    if (ps_measuring)
    {
        /* before recording: only the size (as a slot), then discarded */
        uint32_t n = MEM(handle + 0x18), sizes = MEM(handle + 0x20), total = 0;
        if (n >= 2 && n <= PS_PARTS && sizes)
        {
            for (uint32_t i = 0; i < n; i++)
            {
                total += MEM(sizes + 4 * i);
            }
            ps_meas_size[ps_meas_n % PS_MEAS_FRAMES] = (VIDF_HDR_SIZE + ((total + 3) & ~3) + 8 + 511) & ~511;
            ps_meas_n++;
        }
        return 0;
    }
    if (!ps_take || raw_recording_state != RAW_RECORDING || buffer_full)
    {
        return 0;
    }
    /* the first frame starts the sound (STARTED, off this task); frames
     * captured before it runs are dropped (see PS_ENC_LATENCY_US) */
    if (!ps_started_cbr)
    {
        ps_started_cbr = 1;
        task_create("ps_started", 0x1a, 0x1000, ps_started_task, 0);
    }
    uint64_t captured = get_us_clock() - PS_ENC_LATENCY_US;
    if (!ps_sound_t0 || captured < ps_sound_t0)
    {
        return 0;
    }
    uint32_t n = MEM(handle + 0x18), addrs = MEM(handle + 0x1C), sizes = MEM(handle + 0x20);
    if (n < 2 || n > PS_PARTS || !addrs || !sizes)
    {
        printf("1:1: unreadable result (handle %x, %d parts)\n", handle, n);
        return 0;
    }
    uint32_t hsz = MEM(sizes), total = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        total += MEM(sizes + 4 * i);
    }
    if ((int) total > max_frame_size - VIDF_HDR_SIZE - 4 || hsz > 4096)
    {
        printf("1:1: frame of %d bytes doesn't fit (%d)\n", total, max_frame_size);
        buffer_full = 1;
        return 0;
    }
    if (ps_pend_tail - ps_pend_head >= PS_PENDING)
    {
        /* the copies fell behind */
        tl_add('F', frame_count, 1, 0);
        buffer_full = 1;
        return 0;
    }

    /* no LiveView frame to skip: the first one is a real frame */
    if (frame_count <= 0)
    {
        frame_count = 1;
    }

    /* exact size, with room for the frame checks' word after the data */
    int slot_size = (VIDF_HDR_SIZE + ((total + 3) & ~3) + 8 + 511) & ~511;
    if (slot_size >= max_frame_size)
    {
        printf("1:1: frame of %d bytes doesn't fit (%d)\n", total, max_frame_size);
        buffer_full = 1;
        return 0;
    }
    capture_slot = ps_ring_alloc(slot_size);
    if (capture_slot < 0)
    {
        /* card too slow */
        tl_add('F', frame_count, 0, 0);
        buffer_full = 1;
        return 0;
    }
    slots[capture_slot].payload_size = total;
    slots[capture_slot].frame_number = frame_count;
    slots[capture_slot].status = SLOT_CAPTURING;
    frame_add_checks(capture_slot);
    tl_add('C', frame_count, capture_slot, count_free_slots());
    if (frame_count % 24 == 1)
    {
        /* why ML's overlays (cropmarks too) don't redraw during the take */
        tl_add('D', liveview_display_idle_why(), RECORDING, lv);
    }
    writing_queue[writing_queue_tail] = capture_slot;
    INC_MOD(writing_queue_tail, COUNT(writing_queue));

    vidf_hdr.frameNumber = slots[capture_slot].frame_number - 1;
    mlv_set_timestamp((mlv_hdr_t*)&vidf_hdr, mlv_start_timestamp);
    if (vidf_hdr.timestamp > PS_ENC_LATENCY_US)
    {
        vidf_hdr.timestamp -= PS_ENC_LATENCY_US;
    }
    vfit_add(vidf_hdr.timestamp);
    vidf_hdr.cropPosX = PS_X0;
    vidf_hdr.cropPosY = PS_Y0;
    vidf_hdr.panPosX = PS_X0;
    vidf_hdr.panPosY = PS_Y0;
    *(mlv_vidf_hdr_t*)(slots[capture_slot].ptr) = vidf_hdr;
    ((mlv_vidf_hdr_t*)(slots[capture_slot].ptr))->blockSize = slots[capture_slot].size;

    struct ps_frame *f = &ps_pending[ps_pend_tail % PS_PENDING];
    f->slot = capture_slot;
    f->n = n;
    f->hdr_size = hsz;
    for (uint32_t i = 0; i < n; i++)
    {
        f->addr[i] = MEM(addrs + 4 * i);
        f->size[i] = MEM(sizes + 4 * i);
    }
    memcpy(slots[capture_slot].ptr + VIDF_HDR_SIZE, (void *) f->addr[0], hsz);
    ps_pend_tail++;

    f->handle = handle;
    msg_queue_post(compress_mq, capture_slot);
    frame_count++;
    return 1;
}

static REQUIRES(LiveViewTask)
unsigned int FAST raw_rec_vsync_cbr(unsigned int unused)
{
    if (!raw_video_enabled) return 0;
    if (!compress_mq) return 0;
    if (!is_movie_mode()) return 0;

    /* 1:1 movie take: our own encode of the frame in EDMAC ch 1 (core
     * preshoot.c); no LiveView raw, no double buffering */
    if (ps_take)
    {
        /* also before recording, while the card warms up: those frames
         * are measured for the rate the take needs (ps_measuring) */
        if ((RAW_IS_RECORDING || ps_measuring) && !buffer_full)
        {
            preshoot_movie_frame();
        }
        return 0;
    }

    hack_liveview_vsync();
 
    /* panning window is updated when recording, but also when not recording */
    panning_update();

    /* CRX ring take warming up: one frame at a time to the encoder, for
     * the rate the take needs */
    if (ps_measuring && ps_ring && !crx_measure_pending)
    {
        crx_measure_pending = 1;
        msg_queue_post(compress_mq, CRX_MEASURE_MSG);
    }

    if (!RAW_IS_RECORDING) return 0;
    if (!raw_lv_settings_still_valid()) { raw_recording_state = RAW_FINISHING; return 0; }
    if (buffer_full) return 0;
    
    /* double-buffering */
    raw_lv_redirect_edmac(fullsize_buffers[fullsize_buffer_pos % 2]);

    /* advance to next buffer for the upcoming capture */
    int next_fullsize_buffer_pos = (fullsize_buffer_pos + 1) % 2;

    process_frame(next_fullsize_buffer_pos);

    fullsize_buffer_pos = next_fullsize_buffer_pos;

    return 0;
}

static REQUIRES(LiveViewTask)
unsigned int FAST raw_rec_vsync_setparam_cbr(unsigned int unused)
{
    if (use_h264_proxy() && (RAW_IS_PREPARING || RAW_IS_FINISHING))
    {
        /* blacken the H.264 frames that won't end up in the RAW clip */
        /* H.264 might contain a few more frames; important? */
        /* note: the new setting applies to next LiveView frame
         * so the first RAW frame would also end up black;
         * to skip it, we initialize frame_count with -1 */
        set_frame_shutter_timer(0);
        return CBR_RET_STOP;
    }

    return CBR_RET_CONTINUE;
}


static const char* get_cf_dcim_dir()
{
    static char dcim_dir[FIO_MAX_PATH_LENGTH];
    struct card_info * card = get_shooting_card();
    if (is_dir("A:/")) card = get_card(CARD_A);
    snprintf(dcim_dir, sizeof(dcim_dir), "%s:/DCIM/%03d%s", card->drive_letter, card->folder_number, get_dcim_dir_suffix());
    return dcim_dir;
}

static char* get_next_raw_movie_file_name()
{
    static char filename[100];

    struct tm now;
    LoadCalendarFromRTC(&now);

    for (int number = 0 ; number < 100; number++)
    {
        if (use_h264_proxy())
        {
            /**
             * Try to match Canon movie file names
             * Use the file number from the H.264 card; increment if there are duplicates
             */
            snprintf(filename, sizeof(filename), "%s/%s%04d.MLV", get_cf_dcim_dir(), get_file_prefix(), MOD(get_shooting_card()->file_number + number, 10000));
        }
        else
        {
            /**
             * Get unique file names from the current date/time
             * last field gets incremented if there's another video with the same name
             */
            snprintf(filename, sizeof(filename), "%s/M%02d-%02d%02d.MLV", get_cf_dcim_dir(), now.tm_mday, now.tm_hour, COERCE(now.tm_min + number, 0, 99));
        }
        
        /* already existing file? */
        uint32_t size;
        if( FIO_GetFileSize( filename, &size ) != 0 ) break;
        if (size == 0) break;
    }
    
    return filename;
}

static void get_next_chunk_file_name(char *base_name, int chunk, char *filename_out, int card_index)
{
    /* change file extension, according to chunk number: RAW, R00, R01 and so on */
    if (base_name == NULL)
    {
        return;
    }
    if (filename_out == NULL)
    {
        return;
    }

    snprintf(filename_out, FIO_MAX_PATH_LENGTH, "%s", base_name);
    int len = strlen(filename_out);
    snprintf(filename_out + len - 2, 3, "%02d", chunk - 1);

    if (card_spanning)
    {
        if (card_index)
            filename_out[0] = 'B';
        else
            filename_out[0] = 'A';
    }
}

/* this tells the audio backend that we are going to record sound */
static ml_cbr_action h264_proxy_snd_rec_cbr (const char *event, void *data)
{
    uint32_t *status = (uint32_t*)data;
    
    if (use_h264_proxy() && sound_recording_enabled_canon())
    {
        *status = 1;
        return ML_CBR_STOP;
    }
    
    return ML_CBR_CONTINUE;
}

static REQUIRES(RawRecTask)
void init_mlv_chunk_headers(struct raw_info *raw_info)
{
    mlv_start_timestamp = mlv_set_timestamp(NULL, 0);
    vfit_reset(ps_take ? ps_fps : fps_get_current_x1000());
    if (raw_info == NULL)
        return;
    
    uint64_t file_guid = mlv_generate_guid();
    for (int i = 0; i < CARD_COUNT; ++i)
    {
        memset(&file_hdr[i], 0, sizeof(mlv_file_hdr_t));
        mlv_init_fileheader(&file_hdr[i]);
        file_hdr[i].fileGuid = file_guid;
        file_hdr[i].fileNum = 0;
        file_hdr[i].fileCount = 0; //autodetect
        file_hdr[i].fileFlags = 4;
        file_hdr[i].videoClass = MLV_VIDEO_CLASS_RAW |
            (OUTPUT_CRX ? MLV_VIDEO_CLASS_FLAG_CRX :
             OUTPUT_COMPRESSION ? MLV_VIDEO_CLASS_FLAG_LJ92 : 0);
        file_hdr[i].audioClass = 0;
        file_hdr[i].videoFrameCount = 0; //autodetect
        file_hdr[i].audioFrameCount = 0;
        int fps = fps_get_current_x1000();
        if (fps == 0)
            file_hdr[i].sourceFpsNom = 1;
        else
            file_hdr[i].sourceFpsNom = fps;
        file_hdr[i].sourceFpsDenom = 1000;
    }

    memset(&rawi_hdr, 0, sizeof(mlv_rawi_hdr_t));
    mlv_set_type((mlv_hdr_t *)&rawi_hdr, "RAWI");
    mlv_set_timestamp((mlv_hdr_t *)&rawi_hdr, mlv_start_timestamp);
    rawi_hdr.blockSize = sizeof(mlv_rawi_hdr_t);
    rawi_hdr.xRes = res_x;
    rawi_hdr.yRes = res_y;
    rawi_hdr.raw_info = *raw_info;

    memset(&rawc_hdr, 0, sizeof(mlv_rawc_hdr_t));
    mlv_set_type((mlv_hdr_t *)&rawc_hdr, "RAWC");
    mlv_set_timestamp((mlv_hdr_t *)&rawc_hdr, mlv_start_timestamp);
    rawc_hdr.blockSize = sizeof(mlv_rawc_hdr_t);

    /* copy all fields from raw_capture_info */
    rawc_hdr.sensor_res_x = raw_capture_info.sensor_res_x;
    rawc_hdr.sensor_res_y = raw_capture_info.sensor_res_y;
    rawc_hdr.sensor_crop  = raw_capture_info.sensor_crop;
    rawc_hdr.reserved     = raw_capture_info.reserved;
    rawc_hdr.binning_x    = raw_capture_info.binning_x;
    rawc_hdr.skipping_x   = raw_capture_info.skipping_x;
    rawc_hdr.binning_y    = raw_capture_info.binning_y;
    rawc_hdr.skipping_y   = raw_capture_info.skipping_y;
    rawc_hdr.offset_x     = raw_capture_info.offset_x;
    rawc_hdr.offset_y     = raw_capture_info.offset_y;

    /* overwrite bpp relevant information */
    rawi_hdr.raw_info.bits_per_pixel = BPP;
    rawi_hdr.raw_info.pitch = rawi_hdr.raw_info.width * BPP / 8;

    /* scale black and white levels, minimizing the roundoff error
     * (D8 native: raw_info levels are already at the stream's bit depth) */
    if (!NATIVE_LAYOUT)
    {
        int black14 = rawi_hdr.raw_info.black_level;
        int white14 = rawi_hdr.raw_info.white_level;
        int bpp_scaling = (1 << (14 - BPP));
        rawi_hdr.raw_info.black_level = (black14 + bpp_scaling/2) / bpp_scaling;
        rawi_hdr.raw_info.white_level = MIN((white14 + bpp_scaling/2) / bpp_scaling, (1 << BPP) - 1);
    }

    mlv_fill_idnt(&idnt_hdr, mlv_start_timestamp);
    mlv_fill_expo(&expo_hdr, mlv_start_timestamp);
    if (is_camera("M6II", "1.1.1") && !ps_take && expo_hdr.isoAnalog)
    {
        /* M6II movie takes record Mem1's HEAD tap, before Canon's digital
         * ISO gain (third stops, auto ISO's 1/8 steps): the data's ISO is
         * the analog whole stop.  Canon's split stays in isoAnalog /
         * digitalGain */
        expo_hdr.isoValue = raw2iso(expo_hdr.isoAnalog);
    }
    mlv_fill_lens(&lens_hdr, mlv_start_timestamp);
    mlv_fill_rtci(&rtci_hdr, mlv_start_timestamp);
    mlv_fill_wbal(&wbal_hdr, mlv_start_timestamp);
    
    /* init MLV header for each frame (VIDF) */
    memset(&vidf_hdr, 0, sizeof(mlv_vidf_hdr_t));
    mlv_set_type((mlv_hdr_t*)&vidf_hdr, "VIDF");
    vidf_hdr.blockSize  = max_frame_size;
    vidf_hdr.frameSpace = VIDF_HDR_SIZE - sizeof(mlv_vidf_hdr_t);
}

/* The take's index, <clip>.IDX, written as it records (Write index):
 * mlv_play's format, an MLVI header (fileNum = chunks + 1) and one XREF
 * block listing every block but NULLs in file order (chunk, offset,
 * VIDF / AUDF / other); VERS blocks aren't listed.  Players find any
 * frame without walking the clip's block headers first.  Entries collect
 * in RAM, go to the file IDX_BUF_N at a time; the header gets its count
 * at the end.  Anything unexpected (a write group that isn't whole
 * blocks, a write error) and the file is removed: no index rather than a
 * wrong one.  Main card only (not with card spanning). */
static GUARDED_BY(RawRecTask) int mlv_chunk = 0;               /* MLV chunk index from header */

#define IDX_BUF_N 1024
static mlv_xref_t *idx_buf;
static FILE *idx_file;
static int idx_n, idx_bad;
static uint32_t idx_total;
static char idx_name[FIO_MAX_PATH_LENGTH];

static void idx_flush(void)
{
    int bytes = idx_n * sizeof(mlv_xref_t);
    if (idx_n && FIO_WriteFile(idx_file, idx_buf, bytes) != bytes) idx_bad = 1;
    idx_n = 0;
}

static void idx_add(int chunk, uint64_t offset, mlv_hdr_t *hdr)
{
    if (!idx_file || idx_bad || !memcmp(hdr->blockType, "NULL", 4)) return;
    mlv_xref_t *x = &idx_buf[idx_n++];
    memset(x, 0, sizeof(*x));
    x->fileNumber = chunk;
    x->frameOffset = offset;
    x->frameType = !memcmp(hdr->blockType, "VIDF", 4) ? MLV_FRAME_VIDF
                 : !memcmp(hdr->blockType, "AUDF", 4) ? MLV_FRAME_AUDF : MLV_FRAME_UNSPECIFIED;
    idx_total++;
    if (idx_n == IDX_BUF_N) idx_flush();
}

/* a group of blocks just written to chunk at offset */
static void idx_add_group(int chunk, uint64_t offset, void *ptr, int size)
{
    if (!idx_file || idx_bad) return;
    int pos = 0;
    while (pos + (int) sizeof(mlv_hdr_t) <= size)
    {
        mlv_hdr_t *h = (mlv_hdr_t *)((uint8_t *) ptr + pos);
        if (h->blockSize < sizeof(mlv_hdr_t) || pos + (int) h->blockSize > size) break;
        idx_add(chunk, offset + pos, h);
        pos += h->blockSize;
    }
    if (pos != size) idx_bad = 1;
}

static void idx_write_header(void)
{
    mlv_file_hdr_t h = file_hdr[0];
    h.blockSize = sizeof(mlv_file_hdr_t);
    h.videoFrameCount = 0;
    h.audioFrameCount = 0;
    h.fileNum = mlv_chunk + 1;
    mlv_xref_hdr_t x;
    memset(&x, 0, sizeof(x));
    mlv_set_type((mlv_hdr_t *) &x, "XREF");
    x.blockSize = sizeof(x) + idx_total * sizeof(mlv_xref_t);
    x.frameType = 3;
    x.entryCount = idx_total;
    if (FIO_WriteFile(idx_file, &h, sizeof(h)) != sizeof(h)) idx_bad = 1;
    if (FIO_WriteFile(idx_file, &x, sizeof(x)) != sizeof(x)) idx_bad = 1;
}

/* after the MLVI header is filled in, before the first chunk's headers */
static void idx_start(void)
{
    idx_file = 0; idx_n = 0; idx_bad = 0; idx_total = 0;
    if (!write_idx || card_spanning) return;
    int n = strlen(raw_movie_filename);
    if (n < 4 || n >= (int) sizeof(idx_name)) return;
    strcpy(idx_name, raw_movie_filename);
    strcpy(idx_name + n - 3, "IDX");
    if (!idx_buf) idx_buf = malloc(IDX_BUF_N * sizeof(mlv_xref_t));
    if (!idx_buf) return;
    FIO_RemoveFile(idx_name);       /* an older take's, same name */
    idx_file = FIO_CreateFile(idx_name);
    if (idx_file) idx_write_header();      /* count 0 for now */
}

/* take over: the count into the header, or no index at all */
static void idx_finish(int keep)
{
    if (!idx_file) return;
    idx_flush();
    if (keep && !idx_bad && idx_total)
    {
        FIO_SeekSkipFile(idx_file, 0, SEEK_SET);
        idx_write_header();
    }
    FIO_CloseFile(idx_file);
    idx_file = 0;
    if (!keep || idx_bad || !idx_total) FIO_RemoveFile(idx_name);
    printf("Index: %d entries%s\n", idx_total, idx_bad ? ", not kept" : "");
}

/* a header block at the chunk's current position */
static int mlv_write_hdr_idx(FILE *f, mlv_hdr_t *hdr, int chunk)
{
    int64_t pos = FIO_SeekSkipFile(f, 0, SEEK_CUR);
    char step[12] = "block ....";
    memcpy(step + 6, hdr->blockType, 4);
    TAKE_STEP(step);
    int ok = mlv_write_hdr(f, hdr);
    if (ok) idx_add(chunk, pos, hdr);
    return ok;
}

static REQUIRES(RawRecTask)
int write_mlv_chunk_headers(FILE *f, int chunk, int card_index)
{
    /* looks a bit cleaner not to have several return points */
    int fail = 0;
    
    /* all chunks contain the MLVI header */
    fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&file_hdr[card_index], chunk);
    
    /* only the first chunk contains this information if nothing changes */
    if(chunk == 0)
    {
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&rawi_hdr, chunk);
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&rawc_hdr, chunk);
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&idnt_hdr, chunk);
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&expo_hdr, chunk);
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&lens_hdr, chunk);
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&rtci_hdr, chunk);
        fail |= !mlv_write_hdr_idx(f, (mlv_hdr_t *)&wbal_hdr, chunk);
        TAKE_STEP("version blocks");
        fail |= mlv_write_vers_blocks(f, mlv_start_timestamp);
    }
    
    TAKE_STEP("queued blocks");
    /* write all queued blocks, if any */
    uint32_t msg_count = 0;
    msg_queue_count(mlv_block_queue, &msg_count);
    
    for(uint32_t msg = 0; msg < msg_count; msg++)
    {
        mlv_hdr_t *block = NULL;

        /* there is a block in the queue, try to get that block */
        if(!msg_queue_receive(mlv_block_queue, &block, 0))
        {
            fail |= !mlv_write_hdr_idx(f, block, chunk);
            free(block);
        }
    }
    
    /* any of the above writes failed, exit */
    if(fail)
    {
        return 0;
    }
    
    TAKE_STEP("header pad");
    int hdr_size = FIO_SeekSkipFile(f, 0, SEEK_CUR);
    
    /* insert a null block so the header size is multiple of 512 bytes */
    mlv_hdr_t nul_hdr;
    mlv_set_type(&nul_hdr, "NULL");
    int padded_size = (hdr_size + sizeof(nul_hdr) + 511) & ~511;
    nul_hdr.blockSize = padded_size - hdr_size;
    if (FIO_WriteFile(f, &nul_hdr, nul_hdr.blockSize) != (int)nul_hdr.blockSize) return 0;
    
    return padded_size;
}

/* Debug: write a one-frame MLV with the usual headers, the frame copied by
 * the CPU straight from Canon's LV raw buffer (may tear; it's still being
 * written).  Needs neither frame buffers nor EDMAC copies, so the metadata
 * (MLVI/RAWI/RAWC/IDNT/EXPO/LENS/RTCI/WBAL/VERS) can be checked end to end
 * in mlv_dump / MLV App on models where recording doesn't work yet. */
static void mlv_test_clip_task()
{
    if (!lv || !is_movie_mode() || !RAW_IS_IDLE)
    {
        NotifyBox(3000, "Test MLV: movie mode, not recording");
        return;
    }

    raw_lv_request();
    wait_lv_frames(3);
    raw_set_dirty();
    if (!raw_update_params())
    {
        NotifyBox(3000, "Test MLV: raw detect error");
        raw_lv_release();
        return;
    }

    take_semaphore(settings_sem, 0);
    update_resolution_params();
    update_cropping_offsets();
    give_semaphore(settings_sem);

    init_mlv_chunk_headers(&raw_info);
    file_hdr[0].videoFrameCount = 1;

    char *filename = get_next_raw_movie_file_name();
    FILE *f = filename ? FIO_CreateFile(filename) : NULL;
    if (!f)
    {
        NotifyBox(3000, "Test MLV: file create error");
        raw_lv_release();
        return;
    }

    int ok = write_mlv_chunk_headers(f, 0, 0) > 0;

    /* rows of res_x pixels from (skip_x, skip_y); skip_x in whole 8-pixel
     * groups, which start on a byte boundary in either bit layout */
    int row_bytes = res_x * BPP / 8;
    int x0_bytes = (skip_x / 8) * BPP;
    int y0 = CROP_Y0;

    mlv_vidf_hdr_t vidf;
    memset(&vidf, 0, sizeof(vidf));
    mlv_set_type((mlv_hdr_t *)&vidf, "VIDF");
    mlv_set_timestamp((mlv_hdr_t *)&vidf, mlv_start_timestamp);
    vidf.blockSize = sizeof(vidf) + row_bytes * res_y;
    vidf.cropPosX = (skip_x / 8) * 8;
    vidf.cropPosY = y0;
    vidf.panPosX = skip_x;
    vidf.panPosY = skip_y;
    ok &= FIO_WriteFile(f, &vidf, sizeof(vidf)) == sizeof(vidf);

    /* copy in chunks of rows through a small buffer */
    int rows_per_chunk = MAX(1, 65536 / row_bytes);
    uint8_t *chunk = malloc(rows_per_chunk * row_bytes);
    /* as raw.c gives it; no CACHEABLE() here, modules are built without
     * the platform's memory layout */
    uint8_t *src = (uint8_t *)raw_info.buffer;
    if (!chunk || !src)
    {
        ok = 0;
    }
    for (int y = 0; ok && y < res_y; y += rows_per_chunk)
    {
        int n = MIN(rows_per_chunk, res_y - y);
        for (int r = 0; r < n; r++)
        {
            memcpy(chunk + r * row_bytes,
                   src + (y0 + y + r) * raw_info.pitch + x0_bytes, row_bytes);
        }
        ok &= FIO_WriteFile(f, chunk, n * row_bytes) == n * row_bytes;
    }
    if (chunk)
        free(chunk);
    FIO_CloseFile(f);
    raw_lv_release();

    printf("Test MLV %s: %dx%d %d-bit, %s\n", filename, res_x, res_y, BPP, ok ? "OK" : "write error");
    NotifyBox(5000, "Test MLV: %s\n%dx%d %d-bit %s", filename, res_x, res_y, BPP, ok ? "" : "(write error)");
}

static GUARDED_BY(RawRecTask) int file_size_limit = 0;         /* have we run into the 4GB limit? */

/* the take's results, for the take log */
static double vfit_video_fps = 0, vfit_audio_hz = 0;
static uint32_t vfit_meta = 0;

/* end of a take, before the last chunk is closed: the measured frame rate
 * into every chunk's header (earlier chunks are already closed: patched) */
static REQUIRES(RawRecTask)
void vfit_finish(void)
{
    /* only where the core's frame rate is itself measured; elsewhere
     * the header keeps the camera's nominal rate */
    vfit_meta = fps_is_measured() ? vfit_meta_fps(&vfit_video_fps, &vfit_audio_hz) : 0;
    if (!vfit_meta)
    {
        return;
    }
    for (int i = 0; i < CARD_COUNT; i++)
    {
        file_hdr[i].sourceFpsNom = vfit_meta;
        file_hdr[i].sourceFpsDenom = FPS_META_DENOM;
    }
    for (int chunk = 0; chunk < mlv_chunk; chunk++)
    {
        char name[FIO_MAX_PATH_LENGTH];
        if (chunk == 0)
        {
            snprintf(name, sizeof(name), "%s", raw_movie_filename);
        }
        else
        {
            get_next_chunk_file_name(raw_movie_filename, chunk, name, 0);
        }
        FILE *g = FIO_OpenFile(name, O_RDWR);
        if (!g)
        {
            printf("fps: can't reopen %s\n", name);
            continue;
        }
        mlv_file_hdr_t h;
        if (FIO_ReadFile(g, &h, sizeof(h)) == sizeof(h) && !memcmp(h.fileMagic, "MLVI", 4))
        {
            h.sourceFpsNom = vfit_meta;
            h.sourceFpsDenom = FPS_META_DENOM;
            FIO_SeekSkipFile(g, 0, SEEK_SET);
            FIO_WriteFile(g, &h, sizeof(h));
        }
        FIO_CloseFile(g);
    }
}

/* update the frame count and close the chunk */
static REQUIRES(RawRecTask)
void finish_chunk(FILE *f, int card_index)
{
    file_hdr[card_index].videoFrameCount = chunk_frame_count[card_index];
    
    /* call the CBRs which may update fields */
    mlv_rec_call_cbr(MLV_REC_EVENT_BLOCK, (mlv_hdr_t *)&file_hdr[card_index]);
    
    FIO_SeekSkipFile(f, 0, SEEK_SET);
    FIO_WriteFile(f, &file_hdr[card_index], file_hdr[card_index].blockSize);
    /* chunk_filename is still this chunk's name */
    FIO_CloseFileSC(f, chunk_filename[card_index]);
    chunk_frame_count[card_index] = 0;
}

/* This saves a group of frames, also taking care of file splitting if required.
   Parameter num_frames is meant for counting the VIDF blocks for updating MLVI header.
 */
static REQUIRES(RawRecTask)
int write_frames(FILE **pf, void *ptr, int group_size, int num_frames, int card_index)
{
    FILE *f = *pf;
    
    /* if we know there's a 4GB file size limit and we're about to exceed it, go ahead and make a new chunk */
    if (file_size_limit && written_chunk[card_index] + group_size > 0xFFFFFFFF)
    {
        finish_chunk(f, card_index);
        get_next_chunk_file_name(raw_movie_filename, ++mlv_chunk, chunk_filename[card_index], card_index);

        printf("About to reach 4GB limit.\n");
        printf("Creating new chunk: %s\n", chunk_filename[card_index]);
        FILE* g = FIO_CreateFileSC(chunk_filename[card_index]);

        if (!g)
            return 0;

        file_hdr[card_index].fileNum = mlv_chunk;
        written_chunk[card_index] = write_mlv_chunk_headers(g, mlv_chunk, card_index);
        written_total[card_index] += written_chunk[card_index];

        if (written_chunk[card_index])
        {
            printf("Success!\n");
            *pf = f = g;
        }
        else
        {
            printf("New chunk didn't work. Card full?\n");
            FIO_CloseFileSC(g, chunk_filename[card_index]);
            FIO_RemoveFile(chunk_filename[card_index]);
            mlv_chunk--;
            return 0;
        }
    }
    
    int r = FIO_WriteFile(f, ptr, group_size);

    if (r != group_size) /* 4GB limit or card full? */
    {
        printf("Write error.\n");
        
        /* failed, but not at 4GB limit, card must be full */
        if (written_chunk[card_index] + group_size < 0xFFFFFFFF)
        {
            printf("Failed before 4GB limit. Card full?\n");
            idx_bad = 1;
            /* don't try and write the remaining frames, the card is full */
            if (card_spanning)
                take_semaphore(write_queue_sem, 0);

            writing_queue_head = writing_queue_tail;
            if (card_spanning)
                give_semaphore(write_queue_sem);

            return 0;
        }

        file_size_limit = 1;
        
        /* 5D2 does not write anything if the call failed, but 5D3 writes exactly 4294967295 */
        /* We need to write a null block to cover to the end of the file if anything was written */
        /* otherwise the file could end in the middle of a block */
        int64_t pos = FIO_SeekSkipFile(f, 0, SEEK_CUR);
        if (pos > written_chunk[card_index] + 1)
        {
            printf("Covering incomplete block.\n");
            FIO_SeekSkipFile(f, written_chunk[card_index], SEEK_SET);
            mlv_hdr_t nul_hdr;
            mlv_set_type(&nul_hdr, "NULL");
            nul_hdr.blockSize = MAX(sizeof(nul_hdr), pos - written_chunk[card_index]);
            FIO_WriteFile(f, &nul_hdr, sizeof(nul_hdr));
        }
        
        finish_chunk(f, card_index);
        /* try to create a new chunk */
        get_next_chunk_file_name(raw_movie_filename, ++mlv_chunk, chunk_filename[card_index], card_index);
        printf("Creating new chunk: %s\n", chunk_filename[card_index]);
        FILE *g = FIO_CreateFileSC(chunk_filename[card_index]);
        if (!g) return 0;
        
        file_hdr[card_index].fileNum = mlv_chunk;
        written_chunk[card_index] = write_mlv_chunk_headers(g, mlv_chunk, card_index);
        written_total[card_index] += written_chunk[card_index];
        
        int r2 = written_chunk[card_index] ? FIO_WriteFile(g, ptr, group_size) : 0;
        if (r2 == group_size) /* new chunk worked, continue with it */
        {
            printf("Success!\n");
            *pf = f = g;
            written_total[card_index] += group_size;
            written_chunk[card_index] += group_size;
            chunk_frame_count[card_index] += num_frames;
            if (card_index == 0) idx_add_group(mlv_chunk, written_chunk[card_index] - group_size, ptr, group_size);
        }
        else /* new chunk didn't work, card full */
        {
            printf("New chunk didn't work. Card full?\n");
            FIO_CloseFileSC(g, chunk_filename[card_index]);
            FIO_RemoveFile(chunk_filename[card_index]);
            mlv_chunk--;
            return 0;
        }
    }
    else
    {
        /* all fine */
        written_total[card_index] += group_size;
        written_chunk[card_index] += group_size;
        chunk_frame_count[card_index] += num_frames;
        if (card_index == 0) idx_add_group(mlv_chunk, written_chunk[card_index] - group_size, ptr, group_size);
    }
    
    return 1;
}

/* drop whatever is left in the writing queue.  A take that aborts after
 * STARTING skips the final flush, while mlv_snd's stop still queues its
 * audio slots; those entries outlived the take, and the next take's
 * writer waited on the first of them (a freed slot, never SLOT_FULL)
 * while its own frames filled the buffer: a take with nothing written. */
static NO_THREAD_SAFETY_ANALYSIS
void writing_queue_reset()
{
    uint32_t old_int = cli();
    writing_queue_head = writing_queue_tail;
    sei(old_int);
}

extern thunk ErrCardForLVApp_handler;

/* note: called from raw_video_rec_task */
/* vsync does not run at this time, so we can take its role momentarily */
static REQUIRES(LiveViewTask)
void init_vsync_vars()
{
    frame_count = use_h264_proxy() ? -1 : 0;    /* see setparam_cbr */
    capture_slot = -1;
    fullsize_buffer_pos = 0;
    edmac_active = 0;
    skipped_frames = 0;
}

/* with "Take log" on, written for every take to ML/LOGS/<clip name>.LOG, to compare takes
 * that stop early with ones that don't (the console keeps only its
 * tail); %s, not %c: ML's printf repeats a %c character across the line */
static void tl_print(int early_stop, int named)
{
    int size = 64 * (TL_EVENTS + 4);
    char *buf = fio_malloc(size);
    if (!buf)
    {
        printf("Start timeline: no memory\n");
        return;
    }
    int len = snprintf(buf, size,
        "Start timeline (ms from REC; P warm-up bytes ms [1:1: need kB/s], R state, C frame slot free, E frame bytes us, W frames bytes, w ms, F frame, D overlay blockers (zebra.c bits) RECORDING lv)\n"
        "%s%s; slots %d valid %d, frame %d, shoot %d, SRM %d; sensor %d C at REC, %d C now\n",
        (named && raw_movie_filename) ? raw_movie_filename : "no file (failed start)", early_stop ? ", early stop" : "",
        total_slot_count, valid_slot_count, max_frame_size,
        shoot_mem_suite ? shoot_mem_suite->size : 0,
        srm_mem_suite ? srm_mem_suite->size : 0,
        SENSOR_CELSIUS(tl_temp0), SENSOR_CELSIUS(efic_temp));
    if (ps_movie)
    {
        /* a skipped frame leaves a gap in time, not in frame numbers */
        int started = 0, skipped = 0, failed = 0, wrong_depth = 0, resets = 0;
        preshoot_movie_stats(&started, &skipped, &failed, &wrong_depth, &resets);
        len += snprintf(buf + len, size - len, "1:1 movie, %d-bit: %d encodes started, %d frames skipped (encoder busy), "
                        "%d failed, %d dropped (written at another depth), %d depth resets by Canon\n",
                        ps_bits, started, skipped, failed, wrong_depth, resets);
        int v[14];
        int n = preshoot_movie_race(v);
        if (n)
        {
            /* the crop is rows PS_Y0 .. PS_Y0 + PS_H of the full frame */
            len += snprintf(buf + len, size - len, "ch 1 writer row (min/mean/max, crop rows %d..%d) over %d frames: "
                            "vsync %d/%d/%d, after encode start %d/%d/%d, encode end %d/%d/%d; "
                            "encode %d us max, %d us mean\n", PS_Y0, PS_Y0 + PS_H, n,
                            v[0], v[1], v[2], v[6], v[7], v[8], v[9], v[10], v[11], v[12], v[13]);
        }
    }
    if (vfit_meta)
    {
        len += snprintf(buf + len, size - len, "fps metadata %d/%d: video %d.%06d fps +-%d ppm over %d frames, audio %d.%03d Hz +-%d ppm (nominal %d)%s\n",
                        (int) vfit_meta, FPS_META_DENOM,
                        (int) vfit_video_fps, (int) ((vfit_video_fps - (int) vfit_video_fps) * (double) 1000000),
                        rate_fit_err_ppm(&vfit), (int) vfit.n,
                        (int) vfit_audio_hz, (int) ((vfit_audio_hz - (int) vfit_audio_hz) * (double) 1000),
                        vfit_audio_err_ppm, vfit_audio_nominal,
                        vfit_audio_hz <= 0 && vfit_audio_nominal ? ", audio rate not measured (take under ~4 s): video rate" :
                        vfit_audio_hz <= 0 ? ", no sound" :
                        vfit_meta != (uint32_t) (vfit_video_fps * FPS_META_DENOM + (double) 0.5)
                            ? ", fps relative to the audio clock" : ", audio clock too uncertain: video rate");
    }
    for (int i = 0; i < tl_n && len < size - 64; i++)
    {
        char type[2] = { tl[i].type, 0 };
        len += snprintf(buf + len, size - len, "%d %s %d %d %d\n",
                        tl[i].ms, type, tl[i].a, tl[i].b, tl[i].c);
    }
    /* B:/DCIM/100CANON/Mdd-hhmm.MLV -> ML/LOGS/Mdd-hhmm.LOG */
    char name[32] = "ML/LOGS/MLV_TL.LOG";
    int n = (named && raw_movie_filename) ? strlen(raw_movie_filename) : 0;
    if (n > 13 && raw_movie_filename[n - 13] == '/')
    {
        /* no %.8s: ML's snprintf doesn't take a precision */
        memcpy(name + 8, raw_movie_filename + n - 12, 8);
        strcpy(name + 16, ".LOG");
    }
    FILE *f = FIO_CreateFile(name);
    if (f)
    {
        FIO_WriteFile(f, buf, len);
        FIO_CloseFile(f);
    }
    printf("Start timeline: %d events in %s\n", tl_n, name);
    fio_free(buf);
}

/* Some cards write slowly for the first second or so of a file (M6II,
 * V90 UHS-II card in speed class mode: 23-30 MB/s for the first 7-40 MB,
 * then ~200 MB/s, at random), which fills the
 * buffer before the card gets going.  Before the first frame, write MLV
 * NULL blocks (readers skip them) until one goes at the rate the take
 * needs, for at most START_WARMUP_MS.  Returns the bytes written, -1 on
 * a write error. */
#define START_WARMUP_MS 5000
/* 1:1 takes (ps_warmup): the slow start once lasted a whole 5 s warm-up
 * (~20 MB/s); recording starts only when the card keeps up, so a longer
 * limit costs nothing but waiting */
#define PS_WARMUP_MS    15000
static REQUIRES(RawRecTask)
int write_start_warmup(FILE *f, int fps)
{
    if (!start_warmup)
    {
        return 0;
    }

    /* any free slot: nothing is captured yet */
    void *buf = NULL;
    for (int i = 0; i < total_slot_count; i++)
    {
        if (slots[i].status == SLOT_FREE && slots[i].size >= 1024 * 1024)
        {
            buf = slots[i].ptr;
            break;
        }
    }
    if (!buf)
    {
        return 0;
    }
    /* small blocks: a card that starts fast pays one or two */
    int block = MIN(max_frame_size, 4 * 1024 * 1024) & ~511;

    /* out of the slow start: half the take's data rate (compressed
     * frames ~3/4 of a slot).  Not the full rate: a card slower than the
     * take would pad for the whole START_WARMUP_MS (seen: 8 MB blocks at
     * ~130 MB/s for 175 MB/s takes), while the slow start is ~25 MB/s */
    int frame = OUTPUT_COMPRESSION ? max_frame_size / 4 * 3 : max_frame_size;
    int need_kbs = (frame / 1024) * (fps / 100) / 10 / 2;

    int total = 0;
    int t0 = get_ms_clock();
    int max_ms = ps_take ? PS_WARMUP_MS : START_WARMUP_MS;
    int fast = 0;
    while (get_ms_clock() - t0 < max_ms)
    {
        mlv_hdr_t hdr;
        memset(&hdr, 0, sizeof(hdr));
        mlv_set_type(&hdr, "NULL");
        hdr.blockSize = block;
        memcpy(buf, &hdr, sizeof(hdr));

        int t = get_ms_clock();
        TAKE_STEP("warm-up write");
        if (FIO_WriteFile(f, buf, block) != block)
        {
            return -1;
        }
        int ms = MAX(get_ms_clock() - t, 1);
        total += block;
        tl_add('P', block, ms, 0);
        if ((block / 1024) * 1000 / ms >= need_kbs)
        {
            fast = 1;
            break;
        }
    }
    printf("Warm-up: %d MB in %d ms, %s\n", total >> 20, get_ms_clock() - t0,
           fast ? "card up to speed" : "card still slow");
    return total;
}

/* 1:1 takes: the data rate measured from frames encoded so far (kB/s at
 * fps x1000), 0 until there are enough */
static int ps_need_kbs(int fps)
{
    int n = MIN(ps_meas_n, PS_MEAS_FRAMES);
    if (n < 6)
    {
        return 0;
    }
    uint32_t sum = 0;
    for (int i = 0; i < n; i++)
    {
        sum += ps_meas_size[i];
    }
    return (sum / n / 1024) * (fps / 10) / 100;
}

/* Warm the card up until it writes at the take's rate plus 10%, averaged
 * over the last PS_READY_WINDOW blocks (one fast block isn't enough: the
 * card falls back into slow spells); give up after max_ms.  The rate:
 * fixed_kbs if known (uncompressed: frame size x fps), else measured from
 * the 1:1 frames encoded meanwhile; if that is still unknown at the limit
 * (the 1:1 mode slow to start), the take starts anyway.  buf: block bytes
 * nobody uses yet.  Returns the bytes written, -1 on a write error, -2 if
 * the card didn't keep up (need / card in kB/s). */
#define PS_READY_MS         5000
#define PS_READY_WINDOW     4
static REQUIRES(RawRecTask)
int warmup_to_rate(FILE *f, void *buf, int block, int fixed_kbs, int fps, int max_ms, int *need, int *card)
{
    int win_ms[PS_READY_WINDOW] = { 0 };
    int total = 0, n = 0;
    int t0 = get_ms_clock();
    *need = *card = 0;
    while (get_ms_clock() - t0 < max_ms)
    {
        mlv_hdr_t hdr;
        memset(&hdr, 0, sizeof(hdr));
        mlv_set_type(&hdr, "NULL");
        hdr.blockSize = block;
        memcpy(buf, &hdr, sizeof(hdr));

        int t = get_ms_clock();
        if (FIO_WriteFile(f, buf, block) != block)
        {
            return -1;
        }
        int ms = MAX(get_ms_clock() - t, 1);
        total += block;
        win_ms[n++ % PS_READY_WINDOW] = ms;

        int sum_ms = 0;
        for (int i = 0; i < MIN(n, PS_READY_WINDOW); i++)
        {
            sum_ms += win_ms[i];
        }
        *card = (block / 1024) * MIN(n, PS_READY_WINDOW) * 1000 / sum_ms;
        *need = fixed_kbs ? fixed_kbs : ps_need_kbs(fps);
        tl_add('P', block, ms, *need);
        /* Start warm-up: 1 = the exact rate, 2 = 10% above it */
        int margin = (start_warmup == 2) ? 10 : 0;
        if (*need && n >= PS_READY_WINDOW && *card >= *need / 100 * (100 + margin))
        {
            printf("Warm-up: %d MB in %d ms, card %d MB/s for %d MB/s\n", total >> 20,
                   get_ms_clock() - t0, *card / 1024, *need / 1024);
            return total;
        }
    }
    if (!*need)
    {
        printf("Warm-up: %d MB, card %d MB/s, take's rate not measured yet: started\n", total >> 20, *card / 1024);
        return total;
    }
    printf("Warm-up: card %d MB/s, take needs %d MB/s: not started\n", *card / 1024, *need / 1024);
    return -2;
}

/* 1:1 takes: the ring's start is free until recording starts */
static REQUIRES(RawRecTask)
int ps_warmup(FILE *f, int fps, int *need, int *card)
{
    if (!start_warmup)
    {
        return 0;
    }
    int block = MIN(4 * 1024 * 1024, (int) ps_ring_reg[0].size) & ~511;
    return warmup_to_rate(f, ps_ring_reg[0].base, block, 0, fps, PS_WARMUP_MS, need, card);
}

/* 1:1 source: fixed geometry (Canon's 1:1 frame cut by the core) */
static struct raw_info ps_raw_info;

static NO_THREAD_SAFETY_ANALYSIS
void ps_set_resolution()
{
    res_x = PS_W;
    res_y = PS_H;
    frame_size_uncompressed = PS_W * PS_H * ps_bits / 8;
    max_frame_size = PS_MAX_FRAME;

    /* colour matrix etc from the camera's raw_info; LiveView's geometry
     * doesn't apply */
    ps_raw_info = raw_info;
    ps_raw_info.buffer = 0;
    ps_raw_info.width = PS_W;
    ps_raw_info.height = PS_H;
    /* the EDMAC pack unit drops low bits: 14-bit levels >> (14 - bits).
     * The 1:1 data includes Canon's digital ISO gain (manual ISO, static
     * scene, signal over black relative to ISO 200: 250 = 200 + 3/8 stop
     * 1.29x, 320 = 400 - 3/8 1.64x, 400 2.06x).  So a manual ISO pulled
     * from the stop above (160, 320, 640...) scales the analog data down
     * and shouldn't get past black + range x 2^(gain/8): used as its white
     * level (expected, not measured).  Not for auto ISO (the gain changes
     * within the take) */
    int white14 = 16380;
    if (lens_info.raw_iso && lens_info.iso_digital_ev < 0)
    {
        float f = 1.0f;
        for (int i = 0; i < -lens_info.iso_digital_ev; i++)
        {
            f *= 0.91700404f;       /* 2^(-1/8) */
        }
        white14 = 2048 + (int) ((16380 - 2048) * f);
    }
    ps_raw_info.pitch = PS_W * ps_bits / 8;
    ps_raw_info.frame_size = frame_size_uncompressed;
    ps_raw_info.bits_per_pixel = ps_bits;
    ps_raw_info.black_level = 2048 >> (14 - ps_bits);
    ps_raw_info.white_level = white14 >> (14 - ps_bits);
    ps_raw_info.jpeg.x = 0;
    ps_raw_info.jpeg.y = 0;
    ps_raw_info.jpeg.width = PS_W;
    ps_raw_info.jpeg.height = PS_H;
    ps_raw_info.active_area.y1 = 0;
    ps_raw_info.active_area.x1 = 0;
    ps_raw_info.active_area.y2 = PS_H;
    ps_raw_info.active_area.x2 = PS_W;
    ps_raw_info.cfa_pattern = 0x02010100;
}

/* after init_mlv_chunk_headers: what LiveView's state put there differently */
static NO_THREAD_SAFETY_ANALYSIS
void ps_fix_headers()
{
    rawi_hdr.raw_info.bits_per_pixel = ps_bits;
    rawi_hdr.raw_info.pitch = PS_W * ps_bits / 8;
    /* init_mlv_chunk_headers sets these from LiveView's raw stream; the
     * 1:1 frame's are ps_raw_info's */
    rawi_hdr.raw_info.black_level = ps_raw_info.black_level;
    rawi_hdr.raw_info.white_level = ps_raw_info.white_level;
    rawc_hdr.binning_x = rawc_hdr.binning_y = 1;
    rawc_hdr.skipping_x = rawc_hdr.skipping_y = 0;
    rawc_hdr.offset_x = PS_X0;
    rawc_hdr.offset_y = PS_Y0;
    for (int i = 0; i < CARD_COUNT; i++)
    {
        file_hdr[i].videoClass |= MLV_VIDEO_CLASS_FLAG_CRX_FULL | (ps_lossless ? MLV_VIDEO_CLASS_FLAG_CRX_ENC0 : 0);
        file_hdr[i].sourceFpsNom = ps_fps;
        file_hdr[i].sourceFpsDenom = 1000;
    }
}

static REQUIRES(RawRecTask) EXCLUDES(settings_sem)
/* a take that doesn't get going: say why on screen, in the console and
 * the take log (a failed start leaves no clip to look at) */
#define REC_FAIL(...) do { NotifyBox(5000, __VA_ARGS__); printf("Take failed: "); printf(__VA_ARGS__); printf("\n"); tl_add('X', 0, 0, 0); } while (0)

void raw_video_rec_task(uint32_t card_index)
{
    //~ console_show();
    /* locals */
    FILE *f = 0;
    int last_block_size = 0; /* for detecting early stops */
    int liveview_hacked = 0;
    int last_write_timestamp = 0; /* last FIO_WriteFile call */
    int last_processed_frame = 0;
    int fps = 1;

    written_total[card_index] = 0; /* in bytes */
    /* raw_movie_filename is still the last take's until this one names its
     * file: a take that fails before that must not delete it */
    raw_movie_file_created = 0;
    writing_time[card_index] = 0;
    idle_time[card_index] = 0;
    measured_write_speeds[card_index] = 0;

    if (card_index == 0)
    {
        // We are main task, do init

        // Make sure preview or raw updates are not running.
        // (they won't start in RAW_PREPARING, but we might catch them running)
        take_semaphore(settings_sem, 0);
        raw_recording_state = RAW_PREPARING;
        writing_queue_reset();
        give_semaphore(settings_sem);

        TAKE_STEP("preparing");
        mlv_rec_call_cbr(MLV_REC_EVENT_PREPARING, NULL);

        ps_movie = MOVIE_1TO1_SOURCE;
        printf("Take preparing (%s)\n", ps_movie ? "1:1" : one_to_one ? "1:1 set, not in movie mode" : "LiveView raw");
        if (RECORDING_H264)
        {
            /* Canon records a movie: its recorder memory and encoder are
             * in use (ps_take is still 0: nothing to undo) */
            REC_FAIL("Canon is recording a movie");
            goto cleanup;
        }
        if (!is_movie_mode())
        {
            /* raw video is for movie mode only (ps_take is 0 here) */
            REC_FAIL("Raw video: movie mode only");
            goto cleanup;
        }
        ps_take = ps_movie;
        if (ps_take)
        {
            ps_cfg_on();
            ps_bits = bpp_container[output_format];
            ps_lossless = crx_compress == 1;
            ps_w = ps_next_w;
            ps_h = ps_next_h;
            ps_x0 = ps_next_x0;
            ps_y0 = ps_next_y0;
        }
        if (ps_take)
        {
            /* before Canon's 1:1 mode starts: it takes the timing then */
            ps_fps = preshoot_set_23976(ps_cfg.fps_24p);
        }
        ps_pend_head = ps_pend_tail = 0;
        ps_started_cbr = 0;
        ps_sound_t0 = 0;
        ps_canon_started = 0;
        if (ps_take)
        {
            printf("1:1 source: %dx%d from (%d, %d)\n", PS_W, PS_H, PS_X0, PS_Y0);
        }

        /* globals - updated by vsync hook */
        NO_THREAD_SAFETY_CALL(init_vsync_vars)();

        /* globals - updated by RawRecTask or shared */
        for (int t = 0; t < CARD_COUNT; ++t) {
            chunk_frame_count[t] = 0;
        }
        mlv_chunk = 0;
        buffer_full = 0;

        if (lv_dispsize == 10 && !ps_take)
        {
            /* assume x10 is for focusing */
            /* todo: detect x5 preset in crop_rec? */
            set_lv_zoom(1);
        }

        /* note: rec_trigger is implemented via pre_recording */
        pre_record_triggered = !pre_record && !rec_trigger;
        pre_record_first_frame = 0;

        if (use_h264_proxy())
        {
            /* Canon's memory layout WILL change - free our buffers now */
            free_buffers();
            /* start H.264 recording */
            printf("Starting H.264...\n");
            ASSERT(!RECORDING_H264);
            movie_start();

            /* wait until our buffers are reallocated */
            while (shoot_mem_suite == 0 && srm_mem_suite == 0)
            {
                msleep(100);
            }
        }

        /* disable Canon's powersaving (30 min in LiveView) */
        powersave_prohibit();
        TAKE_STEP("layout");

        /* DIGIC 8: switch the camera's layout and depth first, so the raw
         * parameters detected below (and BPP) describe what it will send */
        int hw_depth = NATIVE_LAYOUT;
        if (hw_depth && !ps_take && !OUTPUT_CRX)
        {
            raw_lv_request_layout(RAW_LAYOUT_ML);
            raw_set_dirty();
            wait_lv_frames(2);
            raw_update_params();
        }
        if (hw_depth && !ps_take)
        {
            take_semaphore(settings_sem, 0);
            setup_bit_depth();
            give_semaphore(settings_sem);
        }

        /* wait for two frames to be sure everything is refreshed */
        TAKE_STEP("wait frames");
        wait_lv_frames(2);
        TAKE_STEP("raw params");

        /* detect raw parameters (geometry, black level etc); the 1:1
         * source doesn't use LiveView's raw stream */
        raw_set_dirty();
        if (!ps_take && !raw_update_params())
        {
            REC_FAIL( "Raw detect error");
            goto cleanup;
        }

        if (NATIVE_LAYOUT && !OUTPUT_CRX)
        {
            /* uncompressed / LJ92 frames are recorded in ML's layout only
             * (no reader handles the LSB-first one) */
            REC_FAIL( "Camera didn't switch to ML's raw layout\nTry again");
            goto cleanup;
        }

        if (OUTPUT_CRX && !ps_take && !crx_enc_ready())
        {
            /* don't fall back to uncompressed without saying so */
            REC_FAIL( "CRX encoder not ready\nTry again, or turn Compression off");
            goto cleanup;
        }

        if (NATIVE_LAYOUT && !ps_take && raw_info.bits_per_pixel != MIN(bpp_container[output_format], raw_info.bits_per_pixel))
        {
            /* asked for less than the camera kept; record what it sends */
            printf("Camera kept %d-bit\n", raw_info.bits_per_pixel);
        }

        TAKE_STEP("buffers");
        take_semaphore(settings_sem, 0);
        update_resolution_params();
        if (ps_take)
        {
            ps_set_resolution();
        }
        if (!shoot_mem_suite)
        {
            /* given back at the end of the last take; the retry below
             * would not run, as the SRM suite alone gives some slots */
            realloc_buffers();
        }
        take_srm_buffers();
        setup_buffers();
        if (valid_slot_count == 0)
        {
            /* the memory we took earlier may be stale or small: it is only
             * taken again on a state change, and Canon may have been holding
             * memory at that time (seen after USB / PC-connect on M6II) */
            printf("No frame buffers (shoot memory %s, SRM %s), retrying\n",
                shoot_mem_suite ? format_memory_size(shoot_mem_suite->size) : "N/A",
                srm_mem_suite ? format_memory_size(srm_mem_suite->size) : "N/A");
            realloc_buffers();
            take_srm_buffers();
            setup_buffers();
        }
        /* (1:1 takes: Canon's encoder gets the sensor data from ch 1, not
         * LiveView's raw stream; the core sets ch 1's depth per frame) */
        if (!hw_depth && !ps_take)
        {
            setup_bit_depth();
        }
        int no_buffers = (valid_slot_count == 0);
        give_semaphore(settings_sem);

        if (no_buffers)
        {
            /* nothing to capture into; previously this ran on and
             * reported "EDMAC timeout" on the first frame */
            REC_FAIL( "Raw video: no memory for frame buffers");
            printf("No frame buffers (shoot memory %s, SRM %s)\n",
                shoot_mem_suite ? format_memory_size(shoot_mem_suite->size) : "N/A",
                srm_mem_suite ? format_memory_size(srm_mem_suite->size) : "N/A");
            goto cleanup;
        }

        /* create output file */
        TAKE_STEP("file");
        raw_movie_filename = get_next_raw_movie_file_name();
        if (raw_movie_filename == NULL)
        {
            goto cleanup;
        }
        strcpy(chunk_filename[card_index], raw_movie_filename);
        /* speed class recording, as Canon's movie writer: without it
         * the card could take a second or more to reach its speed */
        f = FIO_CreateFileSC(raw_movie_filename);
        if (!f)
        {
            REC_FAIL( "File create error");
            goto cleanup;
        }
        raw_movie_file_created = 1;

        /* Need to start the recording of audio before the init of the mlv chunk */
        TAKE_STEP("starting cbr");
        mlv_rec_call_cbr(MLV_REC_EVENT_STARTING, NULL);
        TAKE_STEP("headers");

        init_mlv_chunk_headers(ps_take ? &ps_raw_info : &raw_info);
        TAKE_STEP("headers init done");
        if (ps_take)
        {
            ps_fix_headers();
        }
        idx_start();
        TAKE_STEP("index file done");
        written_total[card_index] = written_chunk[card_index] = write_mlv_chunk_headers(f, mlv_chunk, card_index);
        if (!written_chunk[card_index])
        {
            REC_FAIL( "Card Full");
            goto cleanup;
        }
        TAKE_STEP("hack liveview");
        if (!ps_take)
        {
            hack_liveview(0);
            liveview_hacked = 1;
        }
        TAKE_STEP("warm-up");

        /* try a sync beep (not very precise, but better than nothing) */
        if(sync_beep)
        {
            beep();
        }

        fps = ps_take ? ps_fps : fps_get_current_x1000();
        if (fps == 0)
            goto cleanup;

        if (ps_take)
        {
            /* Canon's 1:1 mode now: its frames are encoded (and measured,
             * not recorded) while the card warms up */
            ps_meas_n = 0;
            ps_measuring = 1;
            preshoot_movie_set_lossless(ps_lossless);
            if (preshoot_movie_enable(PS_X0, PS_W, PS_Y0, PS_H, ps_bits, ps_frame_take) != 0)
            {
                REC_FAIL( "1:1 source unavailable");
                goto cleanup;
            }
            if (preshoot_mode_start() != 0)
            {
                REC_FAIL( "Couldn't start the 1:1 mode");
                goto cleanup;
            }
            ps_canon_started = 1;
            printf("1:1 mode started\n");
        }

        int need_kbs = 0, card_kbs = 0;
        int warmup_bytes;
        if (ps_take)
        {
            warmup_bytes = ps_warmup(f, fps, &need_kbs, &card_kbs);
        }
        else if (ps_ring && start_warmup)
        {
            /* CRX ring take: frames encoded meanwhile give the rate (the
             * ring's start is their scratch space, the warm-up block
             * follows it) */
            ps_meas_n = 0;
            crx_measure_pending = 0;
            ps_measuring = 1;
            int block = 4 * 1024 * 1024;
            void *buf = ((int) ps_ring_reg[0].size >= max_frame_size + block) ? ps_ring_reg[0].base + max_frame_size
                      : (ps_ring_nreg > 1 && (int) ps_ring_reg[1].size >= block) ? ps_ring_reg[1].base : NULL;
            warmup_bytes = buf ? warmup_to_rate(f, buf, block, 0, fps, PS_READY_MS, &need_kbs, &card_kbs) : write_start_warmup(f, fps);
        }
        else if (!OUTPUT_COMPRESSION && start_warmup && valid_slot_count > 0)
        {
            /* uncompressed: every frame is a whole slot, the rate is known */
            void *buf = NULL;
            for (int i = 0; i < total_slot_count && !buf; i++)
            {
                if (slots[i].status == SLOT_FREE)
                {
                    buf = slots[i].ptr;
                }
            }
            int block = MIN(max_frame_size, 4 * 1024 * 1024) & ~511;
            int rate = (max_frame_size / 1024) * (fps / 10) / 100;
            warmup_bytes = buf ? warmup_to_rate(f, buf, block, rate, fps, PS_READY_MS, &need_kbs, &card_kbs) : 0;
        }
        else
        {
            warmup_bytes = write_start_warmup(f, fps);
        }
        if (warmup_bytes == -2)
        {
            NotifyBox(8000, "Card too slow for this take:\nneeds %d MB/s, wrote %d MB/s", need_kbs / 1024, card_kbs / 1024);
            printf("Take failed: card too slow, needs %d MB/s, wrote %d MB/s\n", need_kbs / 1024, card_kbs / 1024);
            /* nothing but headers and padding: the file goes */
            written_total[card_index] = 0;
            goto cleanup;
        }
        if (warmup_bytes < 0)
        {
            NotifyBox(5000, "Card Full");
            goto cleanup;
        }
        written_total[card_index] += warmup_bytes;
        written_chunk[card_index] += warmup_bytes;
        TAKE_STEP("warm-up done");

        /* signal start of recording to the compression task */
        // FIXME SJE let's not use INT_MAX as a signal with meaning,
        // it's lazy and deceptive.  We should probably use an enum instead.
        msg_queue_post(compress_mq, INT_MAX);

        /* fake recording status, to integrate with other ml stuff (e.g. hdr video */
        set_recording_custom(CUSTOM_RECORDING_RAW);

        /* measured warm-ups end here (1:1 frames until now were only
         * measured); a CRX measurement still running uses the ring's
         * start, where recording begins */
        ps_measuring = 0;
        for (int t = 0; t < 2000 && crx_measure_pending; t += 10)
        {
            msleep(10);
        }
        TAKE_STEP("measure done");

        /* this will enable the vsync CBR and the other task(s) */
        tl_add('R', 0, 0, 0);
        raw_recording_state = (pre_record && !ps_take) ? RAW_PRE_RECORDING : RAW_RECORDING;

    }
    else if (card_index == 1)
    {
        // Here we are the SD card task, wait for the main one to prepare everything
        while (raw_recording_state == RAW_PREPARING)
        {
            msleep(10);
        }
        get_next_chunk_file_name(raw_movie_filename, ++mlv_chunk, chunk_filename[card_index], card_index);
        f = FIO_CreateFileSC(chunk_filename[card_index]);
        if (!f)
        {
            NotifyBox(5000, "File create error");
            goto cleanup;
        }
        written_total[card_index] = written_chunk[card_index] = write_mlv_chunk_headers(f, mlv_chunk, card_index);
    }


    /* main recording loop; a 1:1 take rides out short LiveView gaps (a
     * half-press restarts LiveView in the 1:1 mode; takes used to stop
     * there, with no frame) */
    int ps_lv_lost = 0;
    while (RAW_IS_RECORDING && (lv || (ps_take && get_ms_clock() - ps_lv_lost < PS_LV_GAP_MS)))
    {
        if (ps_take && lv)
        {
            ps_lv_lost = get_ms_clock();
        }

        if (buffer_full)
        {
            goto abort_and_check_early_stop;
        }
        
        if (use_h264_proxy())
        {
            if (raw_movie_filename != NULL
                && get_shooting_card()->drive_letter[0] == raw_movie_filename[0])
            {
                /* both H.264 and RAW on the same card? */
                /* throttle the raw recording task to make sure H.264 is not starving */
                /* fixme: this is open loop */
                msleep(20);
            }

            /* fixme: not very portable */
            if (get_current_dialog_handler() == &ErrCardForLVApp_handler)
            {
                /* emergency stop - free all resources ASAP to prevent crash */
                /* the video will be incomplete */
                NotifyBox(5000, "Emergency Stop");
                raw_recording_state = RAW_FINISHING;
                wait_lv_frames(2);

                if (card_spanning)
                    take_semaphore(write_queue_sem, 0);

                writing_queue_head = writing_queue_tail;

                if (card_spanning)
                    give_semaphore(write_queue_sem);
                break;
            }
        }

        if (card_spanning)
            take_semaphore(write_queue_sem, 0);

        int w_tail = writing_queue_tail; /* this one can be modified outside the loop, so grab it here, just in case */
        int w_head = writing_queue_head; /* this one is modified only here, but use it just for the shorter name */

        /* writing queue empty? nothing to do */ 
        if (w_head == w_tail)
        {
            if (card_spanning)
                give_semaphore(write_queue_sem);
            msleep(10);
            continue;
        }

        int first_slot = writing_queue[w_head];

        /* check whether the first frame was filled by EDMAC (it may be sent in advance) */
        /* we need at least one valid frame */
        
        if (slots[first_slot].status != SLOT_FULL)
        {
            if (card_spanning)
                give_semaphore(write_queue_sem);
            msleep(20);
            continue;
        }

        /* group items from the queue in a contiguous block - as many as we can */
        int last_grouped = w_head;
        
        int group_size = 0;
        int meta_slots = 0;
        for (int i = w_head; i != w_tail; INC_MOD(i, COUNT(writing_queue)))
        {
            int slot_index = writing_queue[i];
            if (slot_index < 0)
            {
                if (card_spanning)
                    give_semaphore(write_queue_sem);
                continue;
            }

            if (slots[slot_index].status != SLOT_FULL)
            {
                /* frame not yet ready - stop here */
                ASSERT(i != w_head);
                break;
            }

            /* consistency checks for VIDF slots */
            if (!slots[slot_index].is_meta)
            {
                ASSERT(((mlv_vidf_hdr_t*)slots[slot_index].ptr)->blockSize == (uint32_t) slots[slot_index].size);
                ASSERT(((mlv_vidf_hdr_t*)slots[slot_index].ptr)->frameNumber == (uint32_t) slots[slot_index].frame_number - 1);
                
                if (OUTPUT_COMPRESSION)
                {
                    ASSERT(slots[slot_index].size < max_frame_size);
                }
            }
            else
            {
                /* count the number of slots being non-VIDF */
                meta_slots++;
            }

            /* TBH, I don't care if these are part of the same group or not,
             * as long as pointers are ordered correctly */
            if (slots[slot_index].ptr == slots[first_slot].ptr + group_size &&
                (i == w_head || group_size + slots[slot_index].size <= MAX_WRITE_SIZE))
            {
                last_grouped = i;
            }
            else
            {
                break;
            }
            
            group_size += slots[slot_index].size;
        }

        /* grouped frames from w_head to last_grouped (including both ends) */
        int num_frames = MOD(last_grouped - w_head + 1, COUNT(writing_queue));
        
        int free_slots = count_free_slots();
        
        /* if we are about to overflow, save a smaller number of frames, so they can be freed quicker */
        if (measured_write_speeds[card_index])
        {
            /* measured_write_speed unit: 0.01 MB/s */
            /* FPS unit: 0.001 Hz */
            /* overflow time unit: 0.1 seconds */
            int overflow_time = free_slots * 1000 * 10 / fps;
            /* better underestimate write speed a little */
            int avg_frame_size = group_size / num_frames;
            int frame_limit = overflow_time * 1024 / 10
                              * (measured_write_speeds[card_index] * 85 / 1000) * 1024
                              / avg_frame_size / 10;

            if (frame_limit >= 0 && frame_limit < num_frames)
            {
                //printf("will overflow in %d.%d seconds; writing %d/%d frames\n", overflow_time/10, overflow_time%10, frame_limit, num_frames);
                num_frames = MAX(1, frame_limit);
            }
        }
        
        int after_last_grouped = MOD(w_head + num_frames, COUNT(writing_queue));

        // remove these frames from the queue
        writing_queue_head = after_last_grouped;

        if (card_spanning)
            give_semaphore(write_queue_sem);

        /* write queue empty? better search for a new larger buffer */
        if (after_last_grouped == writing_queue_tail)
        {
            force_new_buffer = 1;
        }

        void* ptr = slots[first_slot].ptr;

        /* mark these frames as "writing" */
        /* also recompute group_size, as the group might be smaller than initially selected */
        group_size = 0;
    
        for (int i = w_head; i != after_last_grouped; INC_MOD(i, COUNT(writing_queue)))
        {
            int slot_index = writing_queue[i];
            if (slot_index < 0)
                continue;

            if (OUTPUT_COMPRESSION && !slots[slot_index].is_meta)
            {
                ASSERT(slots[slot_index].size < max_frame_size);
            }

            if (slots[slot_index].status != SLOT_FULL)
            {
                bmp_printf(FONT_LARGE, 30, 70, "Slot check error");
                beep();
            }

            slots[slot_index].status = SLOT_WRITING;
            group_size += slots[slot_index].size;
        }

        int t0 = get_ms_clock();
        if (!last_write_timestamp) last_write_timestamp = t0;
        idle_time[card_index] += t0 - last_write_timestamp;

        /* save a group of frames and measure execution time */
        tl_add('W', num_frames - meta_slots, group_size, 0);
        if (!write_frames(&f, ptr, group_size, num_frames - meta_slots, card_index))
        {
            goto abort;
        }
        
        last_write_timestamp = get_ms_clock();
        tl_add('w', last_write_timestamp - t0, 0, 0);
        writing_time[card_index] += last_write_timestamp - t0;

        /* for detecting early stops */
        last_block_size = MOD(after_last_grouped - w_head, COUNT(writing_queue));

        /* mark these frames as "free" so they can be reused */
        for (int i = w_head; i != after_last_grouped; INC_MOD(i, COUNT(writing_queue)))
        {
            if (i == writing_queue_tail)
            {
                bmp_printf( FONT_MED, 30, 110,
                    "Queue overflow"
                );
                beep();
            }

            int slot_index = writing_queue[i];
            if (slot_index < 0)
                continue;

            if (!slots[slot_index].is_meta)
            {
                int frame_status = get_frame_save_status(slot_index);
                if (frame_status == -1)
                { // next frame shows signs of overflow writing this frame
                    bmp_printf( FONT_MED, 30, 110,
                        "Data corruption at slot %d, frame %d, err %d ",
                        slot_index, slots[slot_index].frame_number, frame_status
                    );
                    beep();
                }
                else if (frame_status == 0)
                { // frame not yet saved
                    bmp_printf( FONT_MED, 30, 110,
                        "Frame incomplete at slot %d, frame %d ", slot_index, slots[slot_index].frame_number
                    );
                }
                
                if (slots[slot_index].frame_number != last_processed_frame + 1)
                {
                    /* FIXME: Frame order error is always presented when using Card Spanning, does frame order matter in this case? */
                    if (!card_spanning)
                    {
                        bmp_printf(FONT_MED, 30, 110,
                                   "Frame order error: slot %d, frame %d, expected %d ",
                                   slot_index,
                                   slots[slot_index].frame_number,
                                   last_processed_frame + 1);
                        beep();
                    }
                }
                last_processed_frame++;
            }
            else
            {
                slots[slot_index].is_meta = 0;
            }

            free_slot(slot_index);
        }
        
        /* remove these frames from the queue */
        writing_queue_head = after_last_grouped;

        /* error handling */
        if (0)
        {
abort:
            last_block_size = 0; /* ignore early stop check */

abort_and_check_early_stop:
            tl_early_stop = 1;

            if (!RECORDING_H264 && card_index == 0 && !ps_take)
            {
                /* faster writing speed that way */
                PauseLiveView();
            }

            if (last_block_size > 3)
            {
                bmp_printf( FONT_MED, 30, 90, 
                    "Early stop (%d). Should have recorded a few more frames.", last_block_size
                );
                beep_times(last_block_size);
            }
            else
            {
                bmp_printf( FONT_MED, 30, 90, 
                    "Movie recording stopped automagically         "
                );
                /* this is error beep, not audio sync beep */
                beep_times(2);
            }
            break;
        }
    }

    /* make sure the user doesn't rush to turn off the camera or something */
    gui_uilock(UILOCK_EVERYTHING);
    
    /* done, this will stop the vsync CBR and the copying task */
    raw_recording_state = RAW_FINISHING;
    mlv_rec_call_cbr(MLV_REC_EVENT_STOPPING, NULL);
    if (ps_take)
    {
        /* after STOPPING (mlv_snd finishes its last chunk there): no new
         * encodes; the one running ends before the mode does */
        preshoot_movie_disable();
        if (ps_canon_started)
        {
            preshoot_mode_stop();
            ps_canon_started = 0;
        }
    }

    /* wait until the other tasks calm down */
    wait_lv_frames(2);

    /* signal end of recording to the compression task, and let it finish
     * the frames queued before the stop (slow encodes can leave a backlog:
     * flushing those slots early tripped asserts on both sides) */
    compress_stopped = 0;
    msg_queue_post(compress_mq, INT_MIN);
    for (int i = 0; i < 500 && !compress_stopped; i++)
    {
        msleep(20);
    }
    if (!compress_stopped)
    {
        printf("Compression still busy after 10 s\n");
    }
    else if (ps_movie)
    {
        /* 1:1 movie take: frames whose parts were never copied still hold
         * the encoder's buffers */
        while (ps_pend_head != ps_pend_tail)
        {
            preshoot_movie_release(ps_pending[ps_pend_head % PS_PENDING].handle);
            ps_pend_head++;
        }
    }

    set_recording_custom(CUSTOM_RECORDING_NOT_RECORDING);

    if (!RECORDING_H264 && card_index == 0 && !ps_take)
    {
        /* faster writing speed that way */
        PauseLiveView();

        /* PauseLiveView breaks UI locks - why? */
        gui_uilock(UILOCK_EVERYTHING);
    }

    /* write all queued blocks, if any */
    uint32_t msg_count = 0;
    msg_queue_count(mlv_block_queue, &msg_count);
    
    for(uint32_t msg = 0; msg < msg_count; msg++)
    {
        mlv_hdr_t *block = NULL;
        /* there is a block in the queue, try to get that block */
        if(!msg_queue_receive(mlv_block_queue, &block, 0))
        {
            /* when this block will get written, call the CBR */
            mlv_rec_call_cbr(MLV_REC_EVENT_BLOCK, block);
            
            /* use the write func to write the block */
            write_frames(&f, block, block->blockSize, 0, card_index);
            
            /* free the block */
            free(block);
        }
    }

    if (card_index == 0)
    {
        /* write remaining frames */
        /* H.264: we will be recording black frames during this time,
         * so there shouldn't be any starving issues - at least in theory */
        for (; writing_queue_head != writing_queue_tail; INC_MOD(writing_queue_head, COUNT(writing_queue)))
        {
            bmp_printf( FONT_MED, 30, 110, 
                "Flushing buffers... %d frames left  ", MOD(writing_queue_tail - writing_queue_head, COUNT(writing_queue))
            );

            int slot_index = writing_queue[writing_queue_head];
            if (slot_index < 0)
                continue;

            if (slots[slot_index].status != SLOT_FULL)
            {
                bmp_printf( FONT_MED, 30, 110, 
                    "Slot %d: frame %d not saved ", slot_index, slots[slot_index].frame_number
                );
                beep();
            }

            /* video frame consistency checks only for VIDF */
            if(!slots[slot_index].is_meta)
            {
                int frame_status = get_frame_save_status(slot_index);
                if (frame_status == -1)
                { // next frame shows signs of overflow writing this frame
                    bmp_printf( FONT_MED, 30, 110, 
                        "Data corruption at slot %d, frame %d, err %d ",
                        slot_index, slots[slot_index].frame_number, frame_status
                    );
                    beep();
                }
                else if (frame_status == 0)
                { // frame not yet saved
                    bmp_printf( FONT_MED, 30, 110,
                        "Frame incomplete at slot %d, frame %d ", slot_index, slots[slot_index].frame_number
                    );
                }

                if (slots[slot_index].frame_number != last_processed_frame + 1
                    && !card_spanning)
                {
                    bmp_printf( FONT_MED, 30, 110, 
                        "Frame order error: slot %d, frame %d, expected %d ", slot_index, slots[slot_index].frame_number, last_processed_frame + 1
                    );
                    beep();
                }
                last_processed_frame++;

                /* if it's a VIDF, then it should be smaller than the max frame size when compression is enabled */
                if (OUTPUT_COMPRESSION)
                {
                    ASSERT(slots[slot_index].size < max_frame_size);
                }
            }

            slots[slot_index].status = SLOT_WRITING;

            if (indicator_display == INDICATOR_RAW_BUFFER) show_buffer_status();
            if (!write_frames(&f, slots[slot_index].ptr, slots[slot_index].size,
                              slots[slot_index].is_meta ? 0 : 1, card_index))
            {
                NotifyBox(5000, (card_index == 0) ? "Card Full" : "SD Card Full");
                beep();
                break;
            }
            free_slot(slot_index);
        }

        /* Canon doesn't redraw over our messages on every camera (M6II) */
        bmp_fill(COLOR_EMPTY, 0, 110, 720, fontspec_height(FONT_MED));
    }

    if (!written_total[card_index] || !f)
    {
        bmp_printf( FONT_MED, 30, 110, 
            "Nothing saved, card full maybe."
        );
        beep_times(3);
        msleep(2000);
        bmp_fill(COLOR_EMPTY, 0, 110, 720, fontspec_height(FONT_MED));
    }

cleanup:
    if (f)
    {
        vfit_finish();
        finish_chunk(f, card_index);
    }
    if (card_index == 0)
        idx_finish(written_total[0] && raw_movie_file_created);
    if (take_log && card_index == 0)
    {
        /* a take without a file (failed start) goes to MLV_TL.LOG, not
         * over the previous clip's log */
        tl_print(tl_early_stop, raw_movie_file_created);
    }
    if (!written_total[card_index]
        && raw_movie_file_created
        && raw_movie_filename != NULL)
    {
        FIO_RemoveFile(raw_movie_filename);
        raw_movie_filename[0] = '\0';
    }

    if (card_index == 0) // avoid cleaning up twice on dual slot cams
    {
        ps_measuring = 0;
        /* DIGIC 8: frames where Canon reprogrammed the raw channel were
         * written at its depth; read before restore_bit_depth resets it */
        int bpp_reverts = NATIVE_LAYOUT ? raw_lv_get_bpp_reverts() : 0;

        /* a 1:1 take sends STARTED from a task of its own (mlv_snd opens
         * Canon's sound input there, ~230 ms): let it finish, or sound
         * could start after the stop below */
        for (int i = 0; i < 100 && ps_started_cbr && !ps_sound_t0; i++)
        {
            msleep(20);
        }

        if (ps_take)
        {
            preshoot_movie_disable();
            if (ps_canon_started)
            {
                preshoot_mode_stop();
                ps_canon_started = 0;
            }
        }
        else
        {
            /* CRX takes (and their warm-up measurement): Canon's encoders
             * back to Canon's own set-up, for its next CR3 still */
            crx_enc_done();
        }

        /* before the frame slots go back to Canon: a take that aborted
         * after STARTING never sent STOPPING, and mlv_snd then stops its
         * input and flushes its audio slots (in those frame slots) on
         * STOPPED.  After a normal stop it does nothing here. */
        mlv_rec_call_cbr(MLV_REC_EVENT_STOPPED, NULL);

        take_semaphore(settings_sem, 0);
        free_buffers();
        if (!ps_take)
        {
            restore_bit_depth();
        }
        give_semaphore(settings_sem);
        /* the slots are gone: so are any entries an aborted take left */
        writing_queue_reset();

        if (bpp_reverts)
        {
            NotifyBox(5000, "Camera reset bit depth %d times,\nsome frames may be corrupt", bpp_reverts);
        }

        /* everything saved, we can unlock the buttons */
        gui_uilock(UILOCK_NONE);

        if (liveview_hacked)
        {
            hack_liveview(1);
        }

        /* re-enable powersaving  */
        powersave_permit();

        if (use_h264_proxy() && RECORDING_H264 &&
            get_current_dialog_handler() != &ErrCardForLVApp_handler)
        {
            /* stop H.264 recording */
            printf("Stopping H.264...\n");
            movie_end();
            while (RECORDING_H264) msleep(100);
            printf("H.264 stopped.\n");
        }

        if (!ps_take)
        {
            ResumeLiveView();
        }
        redraw();
        ps_take = 0;
        ps_movie = 0;
        ps_lossless = 0;
        raw_recording_state = RAW_IDLE;

        if (photo_take)
        {
            /* the take started with REC in photo mode: photo LiveView again,
             * once the take's GUI lock has gone and LiveView has settled */
            photo_take = 0;
            msleep(1000);
            if (!lv_set_movie_mode(0))
            {
                NotifyBox(5000, "Couldn't switch back to photo mode:\nturn the mode dial");
            }
        }
    }
}

static REQUIRES(GuiMainTask)
void raw_start_stop()
{
    if (!RAW_IS_IDLE)
    {
        printf("Stopping raw recording...\n");
        raw_recording_state = RAW_FINISHING;
        beep();
    }
    else
    {
        printf("Starting raw recording...\n");
        tl_t0 = get_ms_clock();
        tl_n = 0;
        tl_temp0 = efic_temp;
        tl_early_stop = 0;
        /* raw_rec_task will change state to RAW_PREPARING */
        gui_stop_menu();
        task_create("raw_rec_task1", 0x19, 0x1200, raw_video_rec_task, (void*)0);

        if (card_spanning)
        { // Create second task for SD card
            task_create("raw_rec_task2", 0x1a, 0x1200, raw_video_rec_task, (void*)1);
        }
    }
}

static MENU_SELECT_FUNC(raw_playback_start)
{
    if (RAW_IS_IDLE)
    {
        if (raw_movie_filename == NULL
            || raw_movie_filename[0] == '\0')
        {
            bmp_printf(FONT_MED, 20, 50, "Please record a movie first.");
            return;
        }
        mlv_play_file(raw_movie_filename);
    }
}

static MENU_UPDATE_FUNC(raw_playback_update)
{
    if ((thunk)mlv_play_file == (thunk)ret_0)
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "You need to load the mlv_play module.");
    
    if (raw_movie_filename != NULL
        && raw_movie_filename[0])
        MENU_SET_VALUE(raw_movie_filename + 17);
    else
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "Record a video clip first.");
}

/* Lossy source (M6II): what DEFOE / HEAD mean for this take */
static MENU_UPDATE_FUNC(lossy_src_update)
{
    if (!is_camera("M6II", "1.1.1"))
    {
        MENU_SET_WARNING(MENU_WARN_NOT_WORKING, "M6II only.");
        return;
    }
    if (one_to_one && LOSSY_SRC_HEAD)
    {
        MENU_SET_WARNING(MENU_WARN_ADVICE, "1:1 takes: HEAD isn't available in the 1:1 mode, DEFOE is used.");
    }
    else if (!one_to_one && !LOSSY_SRC_HEAD)
    {
        MENU_SET_WARNING(MENU_WARN_ADVICE, "Ordinary takes record HEAD (DEFOE not done yet).");
    }
}

/* menu items found by their variable (raw_video_menu's indices move) */
static struct menu_entry *raw_menu_children = NULL;     /* set at init */

static struct menu_entry *raw_menu_item(void *priv)
{
    for (struct menu_entry *e = raw_menu_children; e && !MENU_IS_EOL(e); e++)
    {
        if (e->priv == priv)
        {
            return e;
        }
    }
    return NULL;
}

static void raw_menu_hide(void *priv, int hide)
{
    struct menu_entry *e = raw_menu_item(priv);
    if (e)
    {
        e->shidden = hide;
    }
}

/* 1:1 takes (preshoot.h) use Resolution, Aspect ratio, Data format and
 * Compression too; their source is always DEFOE (no full-size HEAD in the
 * 1:1 mode) */
static void raw_menu_refresh(void)
{
    raw_menu_hide(&lossy_src, one_to_one || !is_camera("M6II", "1.1.1"));
    if (!crx_enc_available())
    {
        raw_menu_hide(&crx_compress, 1);
    }
}

static struct menu_entry raw_video_menu[] =
{
    {
        .name = "RAW video",
        .priv = &raw_video_enabled,
        .max = 1,
        .update = raw_main_update,
        .submenu_width = 710,
        .depends_on = DEP_LIVEVIEW | DEP_MOVIE_MODE,
        .help = "Record RAW video (MLV format, no sound, basic metadata).",
        .help2 = "Press LiveView to start recording.",
        .children =  (struct menu_entry[]) {
            {
                .name = "Resolution",
                .priv = &resolution_index_x,
                .max = COUNT(resolution_presets_x) - 1,
                .select = resolution_change_fine_value,
                .update = resolution_update,
                .choices = RESOLUTION_CHOICES_X,
            },
            {
                .name = "Aspect ratio",
                .priv = &aspect_ratio_index,
                .max = COUNT(aspect_ratio_presets_num) - 1,
                .update = aspect_ratio_update,
                .choices = aspect_ratio_choices,
            },
            {
                .name       = "Data format",
                .priv       = &output_format,
                .max        = 5,
                .update     = output_format_update,
                .choices    = CHOICES(
                                "14-bit",
                                "12-bit",
                                "10-bit",
                                "14-bit lossless",
                                "12-bit lossless",
                                "11...8-bit lossless",
                              ),
                .help       = "Choose the output format (bit depth, compression) for the raw stream:",
                .help2      = "14-bit: native uncompressed format used in Canon firmware.\n"
                              "12-bit: uncompressed, 2 LSB trimmed (nearly lossless on current sensor).\n"
                              "10-bit: uncompressed, 4 LSB trimmed (small loss of detail in shadows).\n"
                              "14-bit compressed with Canon's Lossless JPEG. Recommended ISO < 100.\n"
                              "Signal divided by 4 before compression. Recommended ISO 100-1600.\n"
                              "Signal divided by 8/16/32/64 before compression, depending on ISO.\n"
            },
            {
                .name       = "Compression",
                .priv       = &crx_compress,
                .max        = 2,
                .update     = crx_compress_update,
                .choices    = CHOICES("OFF", "CRX lossless", "CRX lossy (C-RAW)"),
                .help       = "DIGIC 8: Canon's CR3 encoder. Lossless: bit-exact, ~1.5:1. Lossy: C-RAW.",
                .help2      = "EXPERIMENTAL. MLV readers need CRX support (flag 0x400).",
            },
            {
                .name       = "Lossy source",
                .priv       = &lossy_src,
                .max        = 1,
                .update     = lossy_src_update,
                .choices    = CHOICES("DEFOE", "HEAD"),
                .help       = "M6II, C-RAW takes: DEFOE = after Canon's gain and defect map; HEAD = before.",
                .help2      = "1:1 takes: DEFOE only (the 1:1 mode has no full-size HEAD). Hot pixels: fix in post.",
            },
            {
                .name = "Preview",
                .priv = &preview_mode,
                .max = 3,
                .choices = CHOICES("Auto", "Real-time", "Framing", "Frozen LV"),
                .help  = "Raw video preview (long half-shutter press to override):",
                .help2 = "Auto: ML chooses what's best for each video mode\n"
                         "Plain old LiveView (color and real-time). Framing is not always correct.\n"
                         "Slow (not real-time) and low-resolution, but has correct framing.\n"
                         "Freeze LiveView for more speed; uses 'Framing' preview if Global Draw ON.\n",
                .depends_on = DEP_GLOBAL_DRAW,
            },
            {
                .name    = "Pre-record",
                .priv    = &pre_record,
                .max     = 10,
                .update  = pre_recording_update,
                .help    = "Pre-records a few seconds of video into memory, discarding old frames.",
                .help2   = "Press REC twice: 1 - to start pre-recording, 2 - for normal recording.",
            },
            {
                .name    = "Rec trigger",
                .priv    = &rec_trigger,
                .max     = 3,
                .choices = CHOICES("OFF", "Half-shutter: start/pause", "Half-shutter: hold", "Half-shutter: pre only"),
                .help    = "Use external trigger to start/pause recording within a video clip.",
                .help2   = "Disabled (press REC as usual).\n"
                           "Press half-shutter to start/pause recording within the current clip.\n"
                           "Press and hold the shutter halfway to record (e.g. for short events).\n"
                           "Half-shutter to save only the pre-recorded frames (at least 1 frame).\n",
            },
            {
                .name = "Card Spanning",
                .priv = &card_spanning,
                .max = 1,
                .help  = "Span video file over SD + CF cards.",
                .help2 = "Can increase write speed.",
            },
            {
                .name = "Digital dolly",
                .priv = &dolly_mode,
                .max = 1,
                .help = "Smooth panning of the recording window (software dolly).",
                .help2 = "Use arrow keys (joystick) to move the window.",
                .advanced = 1,
            },
            {
                .name   = "H.264 proxy",
                .priv   = &h264_proxy_menu,
                .max    = 1,
                .update = h264_proxy_update,
                .help   = "Record a H.264 video at the same time.",
                .help2  = "For best performance, record H.264 on SD and RAW on CF.",
                .advanced = 1,
            },
            {
                .name = "Card warm-up",
                .priv = &warm_up,
                .max = 7,
                .choices = CHOICES("OFF", "16 MB", "32 MB", "64 MB", "128 MB", "256 MB", "512 MB", "1 GB"),
                .help  = "Write a large file on the card at camera startup.",
                .help2 = "Some cards seem to get a bit faster after this.",
                .advanced = 1,
            },
            {
                .name = "Start warm-up",
                .priv = &start_warmup,
                .max = 2,
                .choices = CHOICES("OFF", "exact", "+10%"),
                .help  = "Before the first frame, write padding until the card keeps up with the take's",
                .help2 = "rate (or 10% above it); not within 5 s: no take. CRX / 1:1: rate measured first.",
                .advanced = 1,
            },
            {
                .name = "Take log",
                .priv = &take_log,
                .max = 1,
                .help  = "Write ML/LOGS/<clip>.LOG for every take: timing of its first seconds,",
                .help2 = "memory, frame rate fit (for takes that stop early).",
                .advanced = 1,
            },
            {
                .name = "Use SRM memory",
                .priv = &use_srm_memory,
                .max = 1,
                .help = "Allocate memory from SRM job buffers (normally used for still capture).",
                .help2 = "Side effect: will show BUSY on the screen and might affect other functions.",
                .advanced = 1,
            },
            {
                .name = "Small hacks",
                .priv = &small_hacks,
                .max = 1,
                .help  = "Slow down Canon GUI, disable auto exposure, white balance...",
                .advanced = 1,
            },
            {
                .name = "Show graph",
                .priv = &show_graph,
                .choices = CHOICES("OFF", "Buffers", "Buffer usage"),
                .max = 2,
                .help = "Displays a graph of the current buffer usage and expected frames.",
                .advanced = 1,
            },
            {
                .name = "Write index",
                .priv = &write_idx,
                .max = 1,
                .help  = "Write <clip>.IDX with the take: where every frame is, so players",
                .help2 = "(mlv_play) needn't read through the clip first. Not with card spanning.",
                .advanced = 1,
            },
            {
                .name = "Sync beep",
                .priv = &sync_beep,
                .max    = 1,
                .help = "Beeps on recording start for better sync.",
                .advanced = 1,
            },
            {
                .name   = "Show EDMAC",
                .priv   = &show_edmac,
                .max    = 1,
                .help   = "Plots the EDMAC read/write pointers within the source raw buffer.",
                .help2  = "If green (RD) is always above red (WR), it's safe to use single-buffering.",
                .advanced = 1,
            },
            {
                .name   = "Write 1-frame test MLV",
                .select = run_in_separate_task,
                .priv   = mlv_test_clip_task,
                .icon_type = IT_ACTION,
                .help   = "Writes one LV raw frame with all MLV headers (no recording).",
                .help2  = "For checking metadata in mlv_dump / MLV App. Frame may tear.",
                .advanced = 1,
            },
            {
                .name = "Playback",
                .select = raw_playback_start,
                .update = raw_playback_update,
                .icon_type = IT_ACTION,
                .help = "Play back the last raw video clip.",
            },
            MENU_ADVANCED_TOGGLE,
            MENU_EOL,
        },
    }
};


/* REC in photo mode with raw video on: Canon's REC is blocked, LiveView
 * switches to movie mode (as Canon's REC does, without its recording), the
 * take starts there, and its end switches back (cleanup) */
static void raw_photo_rec_task()
{
    printf("REC in photo mode: switching to movie LiveView\n");
    if (!lv_set_movie_mode(1))
    {
        NotifyBox(5000, "Couldn't switch to movie mode");
        lv_set_movie_mode(0);
        photo_switching = 0;
        return;
    }
    if (RAW_IS_IDLE && !RECORDING_H264)
    {
        printf("REC in photo mode: starting the take\n");
        photo_take = 1;
        NO_THREAD_SAFETY_CALL(raw_start_stop)();
    }
    else
    {
        lv_set_movie_mode(0);
    }
    photo_switching = 0;
}

static REQUIRES(GuiMainTask)
unsigned int raw_rec_keypress_cbr(unsigned int key)
{
    /* a REC press that went to Canon, to start or stop its own movie (it
     * records from photo mode too, in movie mode while it runs): the
     * second REC code that follows, or a press soon after, must not start
     * a raw take next to Canon's recording */
    static int canon_rec_ms = -100000;  /* long ago (not INT_MIN: now - INT_MIN overflows) */

    if (!raw_video_enabled)
        return 1;

    /* raw video is for movie mode only.  The one exception: stopping a 1:1
     * take, during which Canon's 1:1 mode (a stills feature) may not
     * report movie mode */
    if (!is_movie_mode() && !(ps_take && !RAW_IS_IDLE))
    {
        if (key == MODULE_KEY_REC && LV_MODE_SWITCH)
        {
            /* REC in photo mode: a raw take in movie LiveView instead of
             * Canon's movie (raw_photo_rec_task); repeats while switching
             * are swallowed.  Until that works: neither, and a note */
            if (!PHOTO_MODE_TAKES)
            {
                NotifyBox(3000, "Raw video currently only works in movie mode");
                return 0;
            }
            if (!photo_switching && RAW_IS_IDLE && !RECORDING_H264 && !gui_menu_shown())
            {
                photo_switching = 1;
                task_create("raw_photo_rec", 0x1a, 0x1000, raw_photo_rec_task, 0);
            }
            return 0;
        }
        if (key == MODULE_KEY_REC)
            canon_rec_ms = get_ms_clock();
        return 1;
    }

    /* if you somehow managed to start recording H.264, let it stop */
    if (RECORDING_H264 && !use_h264_proxy())
    {
        if (key == MODULE_KEY_REC)
            canon_rec_ms = get_ms_clock();
        return 1;
    }

    if (key == MODULE_KEY_REC && RAW_IS_IDLE && get_ms_clock() - canon_rec_ms < 3000)
        return 1;

    /* switching from photo mode: raw_photo_rec_task starts the take */
    if (key == MODULE_KEY_REC && photo_switching)
        return 0;

    /* keys are only hooked in LiveView; where raw recording uses Canon's
     * H.264 encoder memory (H264_ENCODER_MEM_TAKEN), the REC key is also
     * blocked outside LiveView (Canon or ML menus, Q screen), where it
     * would start Canon's recorder */
    if (!liveview_display_idle() && !RECORDING_RAW)
        return (key == MODULE_KEY_REC && H264_ENCODER_MEM_TAKEN) ? 0 : 1;
    
    /* block the zoom key while recording */
    if (!RAW_IS_IDLE && key == MODULE_KEY_PRESS_ZOOMIN)
        return 0;

    /* start/stop recording with the LiveView key */
    int rec_key_pressed = (key == MODULE_KEY_LV || key == MODULE_KEY_REC);
    
    /* ... or SET on 5D2/50D */
    if (cam_50d || cam_5d2) rec_key_pressed = (key == MODULE_KEY_PRESS_SET);
    
    if (rec_key_pressed)
    {
        printf("REC key pressed.\n");

        if (!compress_mq)
        {
            /* not initialized; block the event */
            return 0;
        }

        switch(raw_recording_state)
        {
            case RAW_IDLE:
            case RAW_RECORDING:
                raw_start_stop();
                break;
            
            case RAW_PRE_RECORDING:
            {
                if (rec_trigger) {
                    /* use the external trigger for pre-recording */
                    raw_start_stop();
                } else {
                    /* use REC key to trigger pre-recording */
                    pre_record_triggered = 1;
                }
                break;
            }
        }
        return 0;
    }

    /* half-shutter trigger keys */
    if (RAW_IS_RECORDING)
    {
        if (key == MODULE_KEY_PRESS_HALFSHUTTER)
        {
            switch (rec_trigger)
            {
                case REC_TRIGGER_HALFSHUTTER_START_STOP:
                {
                    pre_record_triggered = !pre_record_triggered;
                    break;
                }

                case REC_TRIGGER_HALFSHUTTER_HOLD:
                case REC_TRIGGER_HALFSHUTTER_PRE_ONLY:
                {
                    pre_record_triggered = 1;
                    break;
                }
            }
        }
        
        if (key == MODULE_KEY_UNPRESS_HALFSHUTTER)
        {
            switch (rec_trigger)
            {
                case REC_TRIGGER_HALFSHUTTER_HOLD:
                    pre_record_triggered = 0;
                    break;
            }
        }
    }
    
    /* panning (with arrow keys) */
    if (FRAMING_PANNING)
    {
        switch (key)
        {
            case MODULE_KEY_PRESS_LEFT:
                frame_offset_delta_x -= 8;
                return 0;
            case MODULE_KEY_PRESS_RIGHT:
                frame_offset_delta_x += 8;
                return 0;
            case MODULE_KEY_PRESS_UP:
                frame_offset_delta_y -= 2;
                return 0;
            case MODULE_KEY_PRESS_DOWN:
                frame_offset_delta_y += 2;
                return 0;
            case MODULE_KEY_PRESS_DOWN_LEFT:
                frame_offset_delta_y += 2;
                frame_offset_delta_x -= 8;
                return 0;
            case MODULE_KEY_PRESS_DOWN_RIGHT:
                frame_offset_delta_y += 2;
                frame_offset_delta_x += 8;
                return 0;
            case MODULE_KEY_PRESS_UP_LEFT:
                frame_offset_delta_y -= 2;
                frame_offset_delta_x -= 8;
                return 0;
            case MODULE_KEY_PRESS_UP_RIGHT:
                frame_offset_delta_y -= 2;
                frame_offset_delta_x += 8;
                return 0;
            case MODULE_KEY_JOY_CENTER:
                /* first click stop the motion, second click center the window */
                if (frame_offset_delta_x || frame_offset_delta_y)
                {
                    frame_offset_delta_y = 0;
                    frame_offset_delta_x = 0;
                }
                else
                {
                    frame_offset_y = 0;
                    frame_offset_x = 0;
                }
        }
    }
    
    return 1;
}

static REQUIRES(GuiMainTask)
unsigned int raw_rec_keypress_cbr_raw(unsigned int raw_event)
{
    struct event * event = (struct event *) raw_event;

    if (use_h264_proxy())
    {
        if (RAW_IS_PREPARING || RAW_IS_FINISHING)
        {
            /* some of these events are for starting/stopping H.264 */
            /* fixme: which ones exactly? */
            printf("Pass event %d %s\n", event->param, IS_FAKE(event) ? "(fake)" : "");
            return 1;
        }
    }

    int key = module_translate_key(event->param, MODULE_KEY_PORTABLE);
    return raw_rec_keypress_cbr(key);
}

static int preview_dirty = 0;

static int raw_rec_should_preview(void)
{
    if (!raw_video_enabled) return 0;
    if (!is_movie_mode()) return 0;
    /* 1:1 movie takes: LiveView raw isn't what we record */
    if (ps_take || MOVIE_1TO1_SOURCE) return 0;

    /* keep x10 mode unaltered, for focusing */
    if (lv_dispsize == 10) return 0;

    /* framing is incorrect in modes with high resolutions
     * (e.g. x5 zoom, crop_rec) */
    int raw_active_width = raw_info.active_area.x2 - raw_info.active_area.x1;
    int raw_active_height = raw_info.active_area.y2 - raw_info.active_area.y1;
    int framing_incorrect =
        raw_active_width > 2000 ||
        raw_active_height > (video_mode_fps <= 30 ? 1300 : 720);

    /* some modes have Canon preview totally broken */
    int preview_broken = (lv_dispsize == 1 && raw_active_width > 2000);

    int prefer_framing_preview = 
        (res_x < max_res_x * 80/100) ? 1 :  /* prefer correct framing instead of large black bars */
        (res_x*9 < res_y*16)         ? 1 :  /* tall aspect ratio -> prevent image hiding under info bars*/
        (framing_incorrect)          ? 1 :  /* use correct framing in modes where Canon preview is incorrect */
                                       0 ;  /* otherwise, use plain LiveView */

    /* only override on long half-shutter press, when not autofocusing */
    /* todo: move these in core, with a proper API */
    static int long_halfshutter_press = 0;
    static int last_hs_unpress = 0;
    static int autofocusing = 0;

    if (!get_halfshutter_pressed())
    {
        autofocusing = 0;
        long_halfshutter_press = 0;
        last_hs_unpress = get_ms_clock();
    }
    else
    {
        if (lv_focus_status == 3)
        {
            autofocusing = 1;
        }
        if (get_ms_clock() - last_hs_unpress > 500)
        {
            long_halfshutter_press = 1;
        }
    }

    if (autofocusing)
    {
        /* disable our preview during autofocus */
        return 0;
    }

    if (PREVIEW_AUTO)
    {
        /* half-shutter overrides default choice */
        if (preview_broken) return 1;
        return prefer_framing_preview ^ long_halfshutter_press;
    }
    else if (PREVIEW_CANON)
    {
        return long_halfshutter_press;
    }
    else if (PREVIEW_ML)
    {
        return !long_halfshutter_press;
    }
    else if (PREVIEW_HACKED)
    {
        if (preview_broken) return 1;
        return (RAW_IS_RECORDING || prefer_framing_preview)
            ^ long_halfshutter_press;
    }
    
    return 0;
}

static REQUIRES(LiveVHiPrioTask) EXCLUDES(settings_sem)
unsigned int raw_rec_update_preview(unsigned int ctx)
{
    if (!compress_mq) return 0;

    /* just say whether we can preview or not */
    if (ctx == 0)
    {
        int enabled = raw_rec_should_preview();
        if (!enabled && preview_dirty)
        {
            /* cleanup the mess, if any */
            raw_set_dirty();
            preview_dirty = 0;
        }
        return enabled;
    }

    /* only consider speed when the recorder is actually busy */
    int queued_frames = MOD(writing_queue_tail - writing_queue_head, COUNT(writing_queue));
    int need_for_speed = (RAW_IS_RECORDING) && (
        (PREVIEW_HACKED && queued_frames > valid_slot_count / 8) ||
        (queued_frames > valid_slot_count / 4)
    );

    struct display_filter_buffers * buffers = (struct display_filter_buffers *) ctx;

    /* fixme: any call to raw_update_params() from another task
     * will reset the preview window (possibly during our preview)
     * resulting in some sort of flicker.
     * We'll take care of our own updates with settings_sem.
     * Raw overlays (histogram etc) seem to be well-behaved. */
    take_semaphore(settings_sem, 0);

    raw_set_preview_rect(skip_x, skip_y, res_x, res_y, 1);
    raw_force_aspect_ratio(0, 0);

    /* when recording, preview both full-size buffers,
     * to make sure it's not recording every other frame */
    static int fi = 0; fi = !fi;
    raw_preview_fast_ex(
        RAW_IS_RECORDING ? fullsize_buffers[fi] : (void*)-1,
        PREVIEW_HACKED && RAW_IS_RECORDING ? (void*)-1 : buffers->dst_buf,
        -1,
        -1,
        (need_for_speed && !get_halfshutter_pressed())
            ? RAW_PREVIEW_GRAY_ULTRA_FAST
            : RAW_PREVIEW_COLOR_HALFRES
    );

    give_semaphore(settings_sem);

    /* be gentle with the CPU, save it for recording (especially if the buffer is almost full) */
    msleep(
        (need_for_speed)
            ? ((queued_frames > valid_slot_count / 2) ? 1000 : 500)
            : 50
    );

    preview_dirty = 1;
    return 1;
}

static struct lvinfo_item info_items[] = {
    /* Top bar */
    {
        .name = "Rec. Status",
        .which_bar = LV_TOP_BAR_ONLY,
        .update = recording_status,
        .preferred_position = 50,
        .priority = 10,
    }
};

static unsigned int raw_rec_init()
{
    if (start_warmup < 0)
    {
        start_warmup = FIO_HasSpeedClass() ? 1 : 0;
    }

    cam_eos_m = is_camera("EOSM", "2.0.2");
    cam_5d2   = is_camera("5D2",  "2.1.2");
    cam_50d   = is_camera("50D",  "1.0.9");
    cam_550d  = is_camera("550D", "1.0.9");
    cam_6d    = is_camera("6D",   "1.1.6");
    cam_600d  = is_camera("600D", "1.0.2");
    cam_650d  = is_camera("650D", "1.0.4");
    cam_7d    = is_camera("7D",   "2.0.3");
    cam_7d2   = is_camera("7D2",  "1.1.2");
    cam_70d   = is_camera("70D",  "1.1.2");
    cam_700d  = is_camera("700D", "1.1.5");
    cam_60d   = is_camera("60D",  "1.1.1");
    cam_100d  = is_camera("100D", "1.0.1");
    cam_500d  = is_camera("500D", "1.1.1");
    cam_1100d = is_camera("1100D", "1.0.5");

    cam_5d3_113 = is_camera("5D3",  "1.1.3");
    cam_5d3_123 = is_camera("5D3",  "1.2.3");
    cam_5d3 = (cam_5d3_113 || cam_5d3_123);

    // Only enable card spanning if dual slot cam,
    // and both SD and CF cards are present.
    //
    // FIXME this is fairly horrible logic and should be changed when we
    // expose cam properties directly to modules.
    if ((cam_5d3 || cam_7d2)
        && (is_dir("A:/") && is_dir("B:/"))
       )
    {
        is_card_spanning_possible = 1;
    }

    if (cam_5d2 || cam_50d)
    {
       raw_video_menu[0].help = "Record RAW video. Press SET to start.";
    }

    // Hide card spanning on unsupported cams
    for (struct menu_entry *e = raw_video_menu[0].children; !MENU_IS_EOL(e); e++)
    {
        if (!is_card_spanning_possible && streq(e->name, "Card Spanning"))
        {
            e->shidden = 1;
            card_spanning = 0; /* Just to make sure */
        }
    }

    int version = get_digic_version();
    if (version > 5)
    { // hide features unsupported on modern cams
        raw_menu_children = raw_video_menu->children;
        raw_menu_hide(&small_hacks, 1);
        small_hacks = 0;
    }
    raw_menu_children = raw_video_menu->children;
    if (!crx_enc_available())
    {
        crx_compress = 0;
    }
    if (version != 5)
    { // so far, only Digic 5 has working lossless compression, hide on other cams
        struct menu_entry *fmt = raw_menu_item(&output_format);
        if (fmt && fmt->max > 2)
        {
            fmt->max = 2; // hide lossless options, which are 3, 4, 5
        }
        if (output_format > 2)
        {
            /* no Canon lossless on D4, D678 (yet): plain 14-bit. Keep a
             * saved 12/10-bit choice (it was reset at every start) */
            output_format = 0;
        }
    }

    raw_menu_refresh();

    menu_add("Movie", raw_video_menu, COUNT(raw_video_menu));

    /* hack: force proper alignment in menu */
    raw_video_menu->children->parent_menu->split_pos = 15;

    lvinfo_add_items(info_items, COUNT(info_items));

    /* some cards may like this */
    if (warm_up)
    {
        NotifyBox(100000, "Card warming up...");
        char warmup_filename[100];
        snprintf(warmup_filename, sizeof(warmup_filename), "%s/warmup.raw", get_dcim_dir());
        FILE* f = FIO_CreateFile(warmup_filename);
        if (f)
        {
            FIO_WriteFile(f, (void*)0x40000000, 8*1024*1024 * (1 << warm_up));
            FIO_CloseFile(f);
            FIO_RemoveFile(warmup_filename);
        }
        NotifyBoxHide();
    }
    
    /* allocate queue that other modules will fill with blocks to write to the current file */
    mlv_block_queue = msg_queue_create("mlv_block_queue", 100);

    lossless_init();

    settings_sem = create_named_semaphore(NULL, SEM_CREATE_UNLOCKED);
    if (is_card_spanning_possible)
        write_queue_sem = create_named_semaphore("queue_sem", SEM_CREATE_UNLOCKED);

    ASSERT(((uint32_t)task_create("compress_task", 0x0F, 0x1000, compress_task, (void*)0) & 1) == 0);

    return 0;
}

static unsigned int raw_rec_deinit()
{
    return 0;
}

MODULE_INFO_START()
    MODULE_INIT(raw_rec_init)
    MODULE_DEINIT(raw_rec_deinit)
MODULE_INFO_END()

MODULE_CBRS_START()
    MODULE_CBR(CBR_VSYNC, raw_rec_vsync_cbr, 0)
    MODULE_CBR(CBR_VSYNC_SETPARAM, raw_rec_vsync_setparam_cbr, 0)
    MODULE_CBR(CBR_KEYPRESS_RAW, raw_rec_keypress_cbr_raw, 0)
    MODULE_CBR(CBR_SHOOT_TASK, raw_rec_polling_cbr, 0)
    MODULE_CBR(CBR_DISPLAY_FILTER, raw_rec_update_preview, 0)
    MODULE_NAMED_CBR("snd_rec_enabled", h264_proxy_snd_rec_cbr)
MODULE_CBRS_END()


MODULE_CONFIGS_START()
    MODULE_CONFIG(raw_video_enabled)
    MODULE_CONFIG(resolution_index_x)
    MODULE_CONFIG(res_x_fine)
    MODULE_CONFIG(aspect_ratio_index)
    MODULE_CONFIG(measured_write_speed)
    MODULE_CONFIG(pre_record)
    MODULE_CONFIG(rec_trigger)
    MODULE_CONFIG(card_spanning)
    MODULE_CONFIG(dolly_mode)
    MODULE_CONFIG(preview_mode)
    MODULE_CONFIG(use_srm_memory)
    MODULE_CONFIG(small_hacks)
    MODULE_CONFIG(warm_up)
    MODULE_CONFIG(start_warmup)
    MODULE_CONFIG(take_log)
    MODULE_CONFIG(sync_beep)
    MODULE_CONFIG(write_idx)
    MODULE_CONFIG(output_format)
    MODULE_CONFIG(crx_compress)
    MODULE_CONFIG(h264_proxy_menu)
    MODULE_CONFIG(lossy_src)
MODULE_CONFIGS_END()
