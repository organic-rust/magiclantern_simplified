/* CRX MLV playback through LiveView's developer: M6 Mark II only,
 * platform/M6II.111/lv_play.c (modules link it weakly) */
#ifndef _lv_play_h_
#define _lv_play_h_

struct lv_play_ctl
{
    /* set by the caller, any time */
    volatile int stop;          /* end playback */
    volatile int pause;         /* hold the current frame */
    int quiet;                  /* no messages in msg / console */
    /* filled in by the player */
    volatile int frames;        /* frames shown */
    int total;                  /* frames in the clip (MLVI) */
    volatile int fps_x10;       /* over the last second */
    int dev_fps_x10;            /* LiveView developer rate */
    /* PLAY mode, ms per frame over the last second: waiting for the card /
     * padder, decoding, waiting for the develop worker, its frame time */
    volatile int t_read, t_dec, t_wait, t_dev;
    /* PLAY mode: fps from the last 24 frames drawn; frames drawn > 10 ms
     * after the usual due + 7 ms (the copy) since the start */
    volatile int late, late17;     /* drawn > 10 / > 17 ms after due */
    char msg[100];              /* why it stopped early, if it did */
    /* seeking (any time): seek_frame, then seek = 1; the player clears
     * seek when it is there.  While paused, the frame sought is shown. */
    volatile int seek, seek_frame;
    volatile int pos;           /* clip frame last decoded, from 0 */
    int fps_x1000;              /* the clip's frame rate */
    /* tests (caller): 1 decode only (nothing developed), 2 develop the
     * first frame decoded again and again (no decode after it), 4 no
     * padding (with 2: nothing decoded), 8 no frame data read (headers
     * only) */
    int test;
};

/* return values; below LV_PLAY_ERROR nothing was shown, so a caller can
 * fall back to another player */
#define LV_PLAY_DONE          0     /* played to the end, or stopped */
#define LV_PLAY_ERROR        -1     /* failed partway (msg) */
#define LV_PLAY_UNSUPPORTED  -2     /* not a clip this LiveView mode can show */
#define LV_PLAY_NO_LV        -3     /* movie LiveView not running */
#define LV_PLAY_NO_MEMORY    -4
#define LV_PLAY_BUSY         -5

/* plays the clip once, in the caller's task (best on cpu 1); returns when
 * it ends, ctl->stop is set or something fails */
int lv_play_file(const char *filename, struct lv_play_ctl *ctl);

#endif
