/* M6 Mark II: physical keys, press and release, for every key.
 *
 * Canon's GUI events don't give this on M6II: in shooting mode DOWN and
 * LEFT only send GUICMD_PRESS_BUTTON_SOMETHING (0xA4) on press and nothing
 * on release.  One level down they're all there.  The PhysicalSwitch
 * driver (PhySwDrv.c) turns a GPIO change into a UiID, logs it
 * ("GetUiEventID GpioPortNo=[46] PhyIdx=[18] UiID=[0x80000007]",
 * bit 31 = pressed), and hands it to the UI through FUN_e01b87ee
 * ("PhySw to UI", FUN_e01b8834), which splits it into (id, pressed) and
 * jumps to the function pointer at PhySw struct 0x5BC0 + 0x2C.  On 1.1.1
 * that pointer is 0xE016AC6B (UI side; it leads to the Sw*_Button
 * handlers, e.g. "SwCrossUp_Button[1]", and SwPressButtonSomethingCBR).
 *
 * UiIDs seen in a Canon debug log (2026-12-04): 6 up, 7 down, 8 left,
 * 9 right, 0xA SET, 0xF M-Fn; 0 came from another path (GpioPortNo "--").
 * Ids with bit 29 set are passed with pressed = 0 by Canon's code.
 *
 * We point the pointer at physw_cbr, which records the state, offers the
 * event to an optional hook (for a custom-controls module) and passes it on
 * to Canon's function unless swallowed.  The pointer is checked before it
 * is changed.
 *
 * Hold DOWN (500 ms) on the idle shooting screen to open the ML menu: the
 * press is held back from Canon; a long hold sends BGMT_TRASH (an ML-only
 * code, never reaches Canon), a shorter one is replayed to Canon as press +
 * release at release time.  While it is held, ML's long-press circle of
 * dots is drawn above ExpSim (green, then yellow). */

#include "dryos.h"
#include "propvalues.h"
#include "menu.h"
#include "gui.h"
#include "timer.h"
#include "bmp.h"

#define PHYSW_UI_CBR        0x5BEC          /* PhySw struct 0x5BC0 + 0x2C */
#define PHYSW_UI_CBR_ORIG   0xE016AC6B

#define PHYSW_ID_DOWN       7
#define DOWN_LONGPRESS_MS   500

typedef void (*physw_cbr_t)(uint32_t id, uint32_t pressed);

static physw_cbr_t physw_orig = 0;

/* 1 = hook installed, -1 = pointer not as expected (not installed) */
int m6ii_physw_state = 0;

/* last event seen, id | pressed << 31; for checking over PTP */
volatile uint32_t m6ii_physw_last = 0;

/* pressed keys, by UiID (0..63) */
static volatile uint32_t physw_down_mask[2];

/* Optional hook for modules: called for every key event before Canon sees
 * it, from the PhySw task.  Return 0 to keep the event from Canon.  Keep it
 * short: no waiting, no drawing. */
int (*m6ii_physw_hook)(uint32_t id, int pressed) = 0;

int m6ii_physw_pressed(uint32_t id)
{
    if (id >= 64) return 0;
    return (physw_down_mask[id / 32] >> (id % 32)) & 1;
}

/* module_key_held (module.c): the keys a playback module holds down.
 * Canon sends no release for LEFT / DOWN in shooting mode; the switch
 * state here is right in every mode. */
int platform_key_held(int bgmt)
{
    /* BGMT_PRESS_RIGHT, LEFT, UP, DOWN are 0x3B..0x41, odd */
    static const uint8_t ui_id[4] = { 9, 8, 6, 7 };
    if (bgmt == BGMT_PRESS_SET) return m6ii_physw_pressed(0xA);
    if (bgmt >= BGMT_PRESS_RIGHT && bgmt <= BGMT_PRESS_DOWN && (bgmt & 1))
        return m6ii_physw_pressed(ui_id[(bgmt - BGMT_PRESS_RIGHT) / 2]);
    return -1;
}

static volatile int down_held = 0;      /* press held back from Canon */
static volatile int down_long = 0;      /* long press fired */
static volatile int down_seq = 0;
static int down_ticks = 0;

#define DOWN_TICK_MS        20
#define DOWN_LONG_TICKS     (DOWN_LONGPRESS_MS / DOWN_TICK_MS)

/* The progress circle of ML's long-press code (menu.c,
 * draw_longpress_indicator), at the spot it uses for Erase in LiveView. */
static void down_draw_indicator(int ticks, int erase)
{
    static const int8_t sin_table[12] = { -15, -13, -8, 0, 7, 13, 15, 13, 8, 0, -8, -13 };
    int n = erase ? 12 : MIN(ticks / 2, 12);
    for (int i = 0; i < n; i++)
    {
        int x = 670 + sin_table[(i + 3) % 12];
        int y = 343 + sin_table[i];
        fill_circle(x, y, 2, erase ? COLOR_EMPTY : i <= 6 ? COLOR_GREEN1 : COLOR_YELLOW);
    }
}

static void down_long_check(int timer, void *arg)
{
    /* timer interrupt, every DOWN_TICK_MS while DOWN is held back;
     * arg is the press number it was set for */
    if ((int) arg != down_seq || down_long)
        return;

    if (!down_held)
    {
        /* released early: erase the circle (redraw() leaves it on M6II) */
        down_draw_indicator(0, 1);
        return;
    }

    down_ticks++;
    if (down_ticks >= DOWN_LONG_TICKS)
    {
        down_long = 1;
        down_draw_indicator(0, 1);
        fake_simple_button(BGMT_TRASH);
        return;
    }

    down_draw_indicator(down_ticks, 0);
    delayed_call(DOWN_TICK_MS, down_long_check, arg);
}

static int down_longpress(int pressed)
{
    if (pressed)
    {
        if (down_held) return 0;
        if (gui_state != GUISTATE_IDLE || gui_menu_shown() || ml_shutdown_requested)
            return 1;
        down_long = 0;
        down_ticks = 0;
        down_held = 1;
        delayed_call(DOWN_TICK_MS, down_long_check, (void *) ++down_seq);
        return 0;
    }

    if (!down_held) return 1;
    down_held = 0;
    if (!down_long)
    {
        /* short press: Canon gets it now */
        physw_orig(PHYSW_ID_DOWN, 1);
        physw_orig(PHYSW_ID_DOWN, 0);
    }
    return 0;
}

static void physw_cbr(uint32_t id, uint32_t pressed)
{
    m6ii_physw_last = id | (pressed ? 0x80000000 : 0);

    if (id < 64)
    {
        uint32_t bit = 1u << (id % 32);
        if (pressed) physw_down_mask[id / 32] |= bit;
        else         physw_down_mask[id / 32] &= ~bit;
    }

    int (*hook)(uint32_t, int) = m6ii_physw_hook;
    if (hook && !hook(id, pressed))
        return;

    if (id == PHYSW_ID_DOWN && !down_longpress(pressed))
        return;

    physw_orig(id, pressed);
}

/* Custom Controls: a button set to "movie recording" starts Canon's H.264
 * by itself (CUSTOM_InvokeFunc 0x17), not through the record-button event
 * that raw recording takes over.  module.c asks here, and hands such a
 * press to modules as MODULE_KEY_REC. */
extern int GUI_GetButtonSwapData(int button);
#define CANON_BUTTON_MFN        5       /* FUN_e07eae1a: 0x10000021 -> 5 */
#define CANON_FUNC_MOVIE_REC    0x17

int m6ii_button_is_movie_rec(int bgmt)
{
    if (bgmt == BGMT_PRESS_MFN)
        return GUI_GetButtonSwapData(CANON_BUTTON_MFN) == CANON_FUNC_MOVIE_REC;
    return 0;
}

static void physw_init(void *unused)
{
    if (MEM(PHYSW_UI_CBR) != PHYSW_UI_CBR_ORIG)
    {
        m6ii_physw_state = -1;
        return;
    }
    physw_orig = (physw_cbr_t) PHYSW_UI_CBR_ORIG;
    MEM(PHYSW_UI_CBR) = (uint32_t) physw_cbr;
    m6ii_physw_state = 1;
}

INIT_FUNC("physw", physw_init);
