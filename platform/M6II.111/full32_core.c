/* Full 3:2 table patch for modules/d8_modes, in ML core so it can run
 * before Canon's first LiveView start after a boot.
 *
 * Canon sends the sensor its register list (CMOS tables) and programs the
 * timing generator (ROD) only when LiveView starts.  The module loads just
 * after that start (first frame ~0.9-2 s after boot, the module 10-60 ms
 * later), so the first LiveView after a boot had 1080p's 1348-row frames
 * and needed a Canon menu round trip.  Setting only ROD early was not
 * enough: the CMOS list has to be in place too.  The tables are filled
 * by ~211 ms (boot probe), so a task started right after Canon's
 * init_task applies the whole set then - the same consistent set the
 * module applied (a partial set of sensor registers has hung the camera).
 *
 * ML's settings aren't loaded that early, but the card is readable: the
 * module is loaded if ML/SETTINGS/d8_modes.en exists, and full 3:2 is on
 * if d8_modes keeps ML/SETTINGS/d8_32.on (Sensor mode 3x3, Readout 3:2).
 * Patching regardless made the first LiveView with full 3:2 off start in
 * the full 3:2 geometry and visibly shift when the module restored
 * Canon's tables.  If the card can't be
 * read before LiveView (AUTOEXEC.BIN not found), it's patched anyway.
 * d8_modes claims the patch, or restores it; unclaimed, it's restored 5 s
 * after ML has started.  See modules/d8_modes/d8_modes.c for the tables.
 *
 * Centred LiveView (d8_modes 'LiveView picture' = Centred, kept as
 * ML/SETTINGS/d8_32c.on): Canon's 1080p LiveView takes the top 1348 rows
 * of the 1592-row frame; the set-up below (m6ii_c33_*, shared with
 * d8_modes) makes it take the middle.  Canon sets the first LiveView up
 * (SapSetPath) before the card is readable on some boots (card at ~1.23
 * s; going in then froze some starts and missed others), so it goes in
 * with the tables, before the card says - and only before Canon's set-up
 * (Mem1Path's height still 0).  If the card then says no, it's undone if
 * LiveView isn't set up yet, else left consistent for d8_modes to undo
 * while LiveView runs (as full 3:2 itself).  Its ROM geometry words go in
 * through ML's MMU remap, which reaches core 1 (where Canon sets LiveView
 * up) only once core 1 is ready. */

#include <dryos.h>
extern int _FIO_GetFileSize(const char *filename, uint32_t *size);
#include "timer.h"
#include "ptp.h"
#include "patch.h"
#include "propvalues.h"
#include "property.h"

#define SEQ_STATE           0x1AB1C     /* +8 CMOS table, +0xC EngIO table */
#define SEQ_MODE            (0x10D88 + 8)
#define SDRV_STATE          0x9CD8      /* +0x78 TG table, +0x7C fps index */
#define MEM1_STATE          0x10970

#define SLOT_1080P          15
#define SLOT_FULL           16
#define CMOS_MAIN           0xBC4
#define CMOS_MAIN_STRIDE    0x36C
#define CMOS_MAIN_WORDS     (107 * 2)

#define TG_MODE_1080P       5
#define TG_FPS_23976        4
#define TG_STRIDE           0x1C
#define TG_VD               0x000
#define TG_ROD              0x460

#define HEAD_SIZE_REG       0xD0411214
#define HEAD_SIZE_1080P     0x0543094C  /* 1348 rows, 2380 */
#define HEAD_SIZE_FULL      0x0637094C  /* 1592 rows */
#define ROWS_1080P          1348
#define ROWS_FULL           1592
#define ROD_1080P           680
#define MEM1_CH3            0xD0420200  /* EDMAC channel 3: +0x50 yb/xb */
#define MEM1_CH3_PACK       0xD0422224
#define ROD_FULL            800
#define VD_1080P_23976      2085


static struct { uint32_t addr, old, val; } saved[64];
static int n_saved = 0;
static int patched = 0;
static int engio_later = 0;     /* boot patch: EngIO lists later (patch_engio) */
static int engio_done = 0;
static char status[48] = "";


static const struct { uint32_t off, stride; } cmos_side[] = {
    { 0x684C, 0x24 }, { 0x53A0, 0xFC }, { 0x70B0, 0x1C },
};
static const struct { uint32_t off, stride; } eng_lists[] = {
    { 0xF40, 0x78 }, { 0x3340, 0x68 }, { 0x1A38, 0xB0 },
};

/* dry run: count what patch_tables would change, write nothing */
static int dry_run = 0;
static int dry_count = 0;

static int save_and_write(uint32_t addr, uint32_t value)
{
    if (dry_run)
    {
        dry_count++;
        return 1;
    }
    if (n_saved >= COUNT(saved))
    {
        return 0;
    }
    saved[n_saved].addr = addr;
    saved[n_saved].old = MEM(addr);
    saved[n_saved].val = value;
    n_saved++;
    MEM(addr) = value;
    return 1;
}

/* Canon's values back - except where Canon has written since (one word
 * gets rewritten at ~1.1 s on boot): its newer value stands */
static void restore_all(void)
{
    engio_done = 0;
    while (n_saved > 0)
    {
        n_saved--;
        if (MEM(saved[n_saved].addr) == saved[n_saved].val)
        {
            MEM(saved[n_saved].addr) = saved[n_saved].old;
        }
    }
    patched = 0;
}

/* first value of `reg` in an (addr, value) list ending at addr -1, or 0 */
static uint32_t eng_value(uint32_t list, uint32_t reg)
{
    for (int i = 0; i < 64 && MEM(list + 8 * i) != 0xFFFFFFFF; i++)
    {
        if (MEM(list + 8 * i) == reg)
        {
            return MEM(list + 8 * i + 4);
        }
    }
    return 0;
}

static uint32_t tg_u16(uint32_t tg, uint32_t field)
{
    uint32_t a = tg + field + TG_MODE_1080P * TG_STRIDE + TG_FPS_23976 * 2;
    return *(volatile uint16_t *) a;
}

/* 1 if the tables hold exactly what we measured on M6II 1.1.1 */
static int tables_as_expected(uint32_t cmos, uint32_t eng, uint32_t tg)
{
    if (!cmos || !eng || !tg)
    {
        snprintf(status, sizeof(status), "Canon tables not loaded yet");
        return 0;
    }
    if (eng_value(eng + 0xF40 + SLOT_1080P * 0x78, HEAD_SIZE_REG) != HEAD_SIZE_1080P ||
        eng_value(eng + 0xF40 + SLOT_FULL * 0x78, HEAD_SIZE_REG) != HEAD_SIZE_FULL)
    {
        snprintf(status, sizeof(status), "unexpected frame sizes, not patched");
        return 0;
    }
    if (tg_u16(tg, TG_VD) != VD_1080P_23976 || tg_u16(tg, TG_ROD) != ROD_1080P)
    {
        snprintf(status, sizeof(status), "unexpected timing table, not patched");
        return 0;
    }
    return 1;
}

/* Image processor (EngIO) lists: same registers, slot 16's values - all
 * heights.  Movie Servo AF and AF-ON break when LiveView starts with all
 * of them patched (after a boot, or a Canon menu round trip); with
 * Canon's values at LiveView start AF works, even with the full-height
 * sensor and the values patched later.  Canon sizes the Dual Pixel AF
 * data at LiveView start ("DAFRAW" frame buffer warnings).  Suspects:
 * the three half-height registers (0x29B -> 0x313 rows), so they keep
 * Canon's values; the rest (HEAD 0x543 -> 0x637 etc.) go in at boot. */
static int engio_reg_skipped(uint32_t reg)
{
    return reg == 0xD041184C || reg == 0xD0411898 || reg == 0xD041189C;
}


static int patch_engio(uint32_t eng)
{
    int ok = 1;
    for (int k = 0; k < COUNT(eng_lists); k++)
    {
        uint32_t dst = eng + eng_lists[k].off + SLOT_1080P * eng_lists[k].stride;
        uint32_t src = eng + eng_lists[k].off + SLOT_FULL * eng_lists[k].stride;
        for (int i = 0; i < 64 && MEM(dst + 8 * i) != 0xFFFFFFFF; i++)
        {
            if (MEM(dst + 8 * i) == MEM(src + 8 * i) && MEM(dst + 8 * i + 4) != MEM(src + 8 * i + 4))
            {
                /* skipped ones still count in the dry run (24-value gate) */
                if (engio_reg_skipped(MEM(dst + 8 * i)) && !dry_run)
                {
                    continue;
                }
                ok &= save_and_write(dst + 8 * i + 4, MEM(src + 8 * i + 4));
            }
        }
    }
    if (!dry_run)
    {
        engio_done = ok;
    }
    return ok;
}

static void patch_tables(void)
{
    uint32_t cmos = MEM(SEQ_STATE + 8);
    uint32_t eng  = MEM(SEQ_STATE + 0xC);
    uint32_t tg   = MEM(SDRV_STATE + 0x78);

    if (!tables_as_expected(cmos, eng, tg))
    {
        return;
    }

    int ok = 1;

    /* CMOS main list: every word that differs */
    uint32_t dst = cmos + CMOS_MAIN + SLOT_1080P * CMOS_MAIN_STRIDE;
    uint32_t src = cmos + CMOS_MAIN + SLOT_FULL * CMOS_MAIN_STRIDE;
    for (int i = 0; i < CMOS_MAIN_WORDS; i++)
    {
        if (MEM(dst + 4 * i) != MEM(src + 4 * i))
        {
            ok &= save_and_write(dst + 4 * i, MEM(src + 4 * i));
        }
    }

    /* CMOS side lists: frames up to the -1, -1 end mark (the slot ids
     * after it stay) */
    for (int k = 0; k < COUNT(cmos_side); k++)
    {
        dst = cmos + cmos_side[k].off + SLOT_1080P * cmos_side[k].stride;
        src = cmos + cmos_side[k].off + SLOT_FULL * cmos_side[k].stride;
        for (uint32_t i = 0; i + 1 < cmos_side[k].stride / 4; i += 2)
        {
            if (MEM(dst + 4 * i) == 0xFFFFFFFF && MEM(dst + 4 * i + 4) == 0xFFFFFFFF)
            {
                break;
            }
            for (int j = 0; j < 2; j++)
            {
                if (MEM(dst + 4 * (i + j)) != MEM(src + 4 * (i + j)))
                {
                    ok &= save_and_write(dst + 4 * (i + j), MEM(src + 4 * (i + j)));
                }
            }
        }
    }

    /* image processor heights: at boot only counted, applied later */
    if (dry_run || !engio_later)
    {
        ok &= patch_engio(eng);
    }

    /* read-out duration, a u16 in a word */
    uint32_t a = tg + TG_ROD + TG_MODE_1080P * TG_STRIDE + TG_FPS_23976 * 2;
    uint32_t shift = (a & 2) * 8;
    a &= ~3;
    ok &= save_and_write(a, (MEM(a) & ~(0xFFFF << shift)) | (ROD_FULL << shift));

    if (dry_run)
    {
        return;
    }
    if (!ok)
    {
        restore_all();
        snprintf(status, sizeof(status), "too many values, not patched");
        return;
    }
    patched = 1;
    snprintf(status, sizeof(status), "%d values patched", n_saved);
}

int m6ii_full32_patched(void)
{
    return patched;
}

/* patch if not yet; 1 if patched; status for the menu */
int m6ii_full32_patch(char *out, int len)
{
    if (!patched)
    {
        engio_later = 0;
        patch_tables();
    }
    else if (!engio_done)
    {
        /* patched at boot: the image processor lists now */
        int before = n_saved;
        if (patch_engio(MEM(SEQ_STATE + 0xC)))
        {
            snprintf(status, sizeof(status), "%d values patched (%d at boot)", n_saved, before);
        }
        else
        {
            restore_all();
            snprintf(status, sizeof(status), "too many values, not patched");
        }
    }
    snprintf(out, len, "%s", status);
    return patched;
}

void m6ii_full32_restore(void)
{
    restore_all();
    snprintf(status, sizeof(status), "Canon tables restored");
}

/* 3x3 3:2 LiveView centred: input stage (SapPath entry 3) and its six
 * development records at 1592 rows, 1080p's LiveView geometry frame 1592
 * with the active area at y 163 (41 + 122, the middle; ROM page, MMU
 * remap), drive mode 0's defect map (map struct +0x20, ends at 2384 x
 * 1592) in 1080p's slot (+0x10).  Slot 16 is Canon's drive mode 0 (the
 * full-height 3x3 read-out), so its calibration fits: HIVSHD runs Sap
 * mode 7's parameters (switch byte for mode 3 in FUN_022eeccc) with drive
 * mode 0's per-row (VOffset, *0x109F0 + 0x30C) and vertical-grid (Vir,
 * *0x10D30 + 0x32C) tables in 1080p's slots (+0x2C4 / +0x2C8) - or HIVSHD
 * bypassed (test).  Read on the camera 2026-11-24; d8_modes tested both. */
#define C33_SAP3_H          0x0233E598  /* SapPath entry 3 (2384 x 1348): height */
static const uint32_t c33_devrec[] = { 0x0234752C, 0x02347778, 0x02347A70, 0x02347CBC, 0x02347EB4, 0x02348100 };
static const struct { uint32_t addr, canon, full; } c33_words[] = {
    { 0xE14DE29C, 1348, 1592 },         /* 1080p LiveView geometry: frame height */
    { 0xE14DE2A8,   41,  163 },         /* active area y (centred) */
};
#define C33_HIV_TBB         0x022EECFC  /* FUN_022eeccc switch bytes, Sap modes 2-5 */
#define C33_HIV_TBB_CANON   0x40392A22
#define C33_HIV_TBB_MODE7   0x40395522  /* mode 3 -> mode 7's case */
#define C33_VOFF_DIR        0x000109F0
#define C33_VIR_DIR         0x00010D30
#define C33_DEFM_STRUCT     0x0001A660
#define C33_HIV_FLAG        0x00022774  /* HIVSHD's bypass flag */
#define C33_BYPASS          1
#define C33_FULL            2

/* LiveView white balance.  Canon's WB integration (AutoExposure::
 * AEWBInteg, the "W" frames, buffer 0x41689A30) takes its area from the
 * LiveView WB calibration (PROP_LV_WB fix data, *(0x8D728 + 0x120): id
 * 0x3002C, then 0x74-byte entries from +4, one per LiveView mode: +0x30
 * area rows - 1 << 16 | columns - 1, +0x3C..+0x58 four start / end
 * windows with the rows in the high halves; ColorLvCaptureFstpas,
 * 0xE075B14C -> 0xE06FA688, copies them into the WBPS register set at
 * 0x8D728 + 0x18, redone with the gain).  Fed a taller input stage than
 * the entry's area, it delivers nothing (buffer all zero) and auto WB runs
 * on its ~5200 K default or keeps the last value: the centred 3x3 picture
 * came up very warm after a boot under warm light, and centred LiveView
 * never followed the light.  Entries: 1 = 4K (2000 x 1784), 2 = 1080p
 * (1348 x 1192, rows 54-1334), 6 = Canon's 3:2 photo LiveView (1592,
 * rows 46-1582).  The entry gets the frame's rows, its windows move down
 * with the picture: auto WB measures the picture, as in Canon's mode.
 * Tested over USB 2026-11-24 (entry 2 at 1592 rows, windows +122: buffer
 * filled again, AWB follows the light).  Slot 0: centred 3x3 (here), 1:
 * d8_modes' 2x2. */
#define WBCAL_HANDLE        0x0008D728  /* WBPS register set */
#define WBCAL_ID            0x0003002C
static struct { uint32_t addr, old[9]; } wbcal[2];

static uint32_t wbcal_entry(int k)
{
    uint32_t data = MEM(WBCAL_HANDLE + 0x120);  /* Canon's (uncached) pointer */
    if (!data || MEM(data) != WBCAL_ID)
    {
        return 0;
    }
    return data + 4 + 0x74 * k;
}

int m6ii_wbcal_state(int slot)
{
    return slot >= 0 && slot < COUNT(wbcal) && wbcal[slot].addr;
}

/* entry k: Canon's area `area` -> `rows` rows, windows `shift` rows down;
 * checked first.  1 if applied (or already), 0 if not (not loaded yet /
 * not as expected) */
int m6ii_wbcal_apply(int slot, int k, uint32_t area, int rows, int shift)
{
    if (slot < 0 || slot >= COUNT(wbcal))
    {
        return 0;
    }
    if (wbcal[slot].addr)
    {
        return 1;
    }
    uint32_t e = wbcal_entry(k);
    if (!e || MEM(e + 0x30) != area || (int) (area >> 16) + 1 > rows)
    {
        return 0;
    }
    for (int j = 0; j < 4; j++)
    {
        uint32_t s = MEM(e + 0x3C + 8 * j), t = MEM(e + 0x40 + 8 * j);
        if ((s >> 16) > (t >> 16) || (int) (t >> 16) + shift >= rows)
        {
            return 0;
        }
    }
    wbcal[slot].old[0] = MEM(e + 0x30);
    for (int j = 0; j < 8; j++)
    {
        wbcal[slot].old[1 + j] = MEM(e + 0x3C + 4 * j);
    }
    /* the area first (Canon's windows fit it), then the windows */
    MEM(e + 0x30) = (uint32_t) (rows - 1) << 16 | (area & 0xFFFF);
    for (int j = 0; j < 8; j++)
    {
        MEM(e + 0x3C + 4 * j) = wbcal[slot].old[1 + j] + ((uint32_t) shift << 16);
    }
    wbcal[slot].addr = e;
    return 1;
}

void m6ii_wbcal_restore(int slot)
{
    if (!m6ii_wbcal_state(slot))
    {
        return;
    }
    uint32_t e = wbcal[slot].addr;
    /* the windows first (Canon's fit both areas), then the area */
    for (int j = 0; j < 8; j++)
    {
        MEM(e + 0x3C + 4 * j) = wbcal[slot].old[1 + j];
    }
    MEM(e + 0x30) = wbcal[slot].old[0];
    wbcal[slot].addr = 0;
}

#define C33_WB_ENTRY        2
#define C33_WB_AREA         0x054304A7  /* 1348 x 1192 */

extern int mmu_reserve_remap_pages(int n);
static int c33_applied = 0;
static uint32_t c33_map_st, c33_map_canon, c33_map_ours;
static uint32_t c33_voff_dir, c33_vir_dir;
static uint32_t c33_voff_canon[6], c33_vir_canon[6];
static char c33_status[64] = "";

int m6ii_c33_state(void)
{
    return c33_applied;
}

const char *m6ii_c33_status(void)
{
    return c33_status;
}

/* 1 if everything the set-up needs is loaded and as expected */
static int c33_ready(int mode)
{
    if (MEM(C33_SAP3_H) != 1348)
    {
        snprintf(c33_status, sizeof(c33_status), "SapPath entry not as expected");
        return 0;
    }
    for (int i = 0; i < COUNT(c33_devrec); i++)
    {
        if (MEM(c33_devrec[i]) != 1348)
        {
            snprintf(c33_status, sizeof(c33_status), "development records not as expected");
            return 0;
        }
    }
    if (MEM(C33_HIV_TBB) != C33_HIV_TBB_CANON)
    {
        snprintf(c33_status, sizeof(c33_status), "HIVSHD code not as expected");
        return 0;
    }
    uint32_t st = MEM(C33_DEFM_STRUCT);
    if (!st || !MEM(st + 0x10) || !MEM(st + 0x20))
    {
        snprintf(c33_status, sizeof(c33_status), "no defect maps yet");
        return 0;
    }
    if (mode == C33_FULL)
    {
        uint32_t vd = MEM(C33_VOFF_DIR), rd = MEM(C33_VIR_DIR);
        if (!vd || !rd)
        {
            snprintf(c33_status, sizeof(c33_status), "no calibration directories yet");
            return 0;
        }
        for (int i = 0; i < 6; i++)
        {
            if (!MEM(vd + 0x2C4 + 4 * i) || !MEM(vd + 0x30C + 4 * i) ||
                !MEM(rd + 0x2C8 + 4 * i) || !MEM(rd + 0x32C + 4 * i))
            {
                snprintf(c33_status, sizeof(c33_status), "calibration tables missing");
                return 0;
            }
        }
    }
    else if (MEM(C33_HIV_FLAG) != 0)
    {
        snprintf(c33_status, sizeof(c33_status), "HIVSHD bypass flag in use");
        return 0;
    }
    return 1;
}

/* the RAM words of an applied set-up Canon has written over since */
static int c33_overwritten(void)
{
    if (!c33_applied)
    {
        return 0;
    }
    int n = (MEM(C33_SAP3_H) != 1592) + (MEM(c33_map_st + 0x10) != c33_map_ours);
    for (int i = 0; i < COUNT(c33_devrec); i++)
    {
        n += MEM(c33_devrec[i]) != 1592;
    }
    if (c33_applied == C33_FULL)
    {
        for (int i = 0; i < 6; i++)
        {
            n += MEM(c33_voff_dir + 0x2C4 + 4 * i) != MEM(c33_voff_dir + 0x30C + 4 * i);
            n += MEM(c33_vir_dir + 0x2C8 + 4 * i) != MEM(c33_vir_dir + 0x32C + 4 * i);
        }
    }
    return n;
}

/* boot only, before LiveView starts: Canon redoes some tables while it
 * sets movie mode up (1.0-1.9 s); whatever it wrote over goes back to
 * ours, re-read from Canon's current values (its maps / tables may have
 * moved).  Returns how many words. */
static int c33_reassert(void)
{
    if (!c33_applied)
    {
        return 0;
    }
    int n = 0;
    if (MEM(C33_SAP3_H) != 1592)
    {
        MEM(C33_SAP3_H) = 1592;
        n++;
    }
    for (int i = 0; i < COUNT(c33_devrec); i++)
    {
        if (MEM(c33_devrec[i]) != 1592)
        {
            MEM(c33_devrec[i]) = 1592;
            n++;
        }
    }
    uint32_t st = MEM(C33_DEFM_STRUCT);
    if (st && (st != c33_map_st || MEM(st + 0x10) != c33_map_ours))
    {
        c33_map_st = st;
        if (MEM(st + 0x10) != MEM(st + 0x20))
        {
            c33_map_canon = MEM(st + 0x10);
        }
        c33_map_ours = MEM(st + 0x20);
        MEM(st + 0x10) = c33_map_ours;
        n++;
    }
    if (c33_applied == C33_FULL)
    {
        uint32_t vd = MEM(C33_VOFF_DIR), rd = MEM(C33_VIR_DIR);
        for (int i = 0; vd && rd && i < 6; i++)
        {
            if (MEM(vd + 0x2C4 + 4 * i) != MEM(vd + 0x30C + 4 * i))
            {
                c33_voff_canon[i] = MEM(vd + 0x2C4 + 4 * i);
                MEM(vd + 0x2C4 + 4 * i) = MEM(vd + 0x30C + 4 * i);
                n++;
            }
            if (MEM(rd + 0x2C8 + 4 * i) != MEM(rd + 0x32C + 4 * i))
            {
                c33_vir_canon[i] = MEM(rd + 0x2C8 + 4 * i);
                MEM(rd + 0x2C8 + 4 * i) = MEM(rd + 0x32C + 4 * i);
                n++;
            }
        }
        c33_voff_dir = vd;
        c33_vir_dir = rd;
    }
    return n;
}

/* the white balance area (see WBCAL): with the rest, or later once Canon
 * has loaded the calibration (boot); 1 if it went in now */
static int c33_wb_try(void)
{
    if (!c33_applied || m6ii_wbcal_state(0))
    {
        return 0;
    }
    int shift = (int) c33_words[1].full - (int) c33_words[1].canon;    /* the picture's: 122 */
    if (!m6ii_wbcal_apply(0, C33_WB_ENTRY, C33_WB_AREA, 1592, shift))
    {
        return 0;
    }
    snprintf(c33_status, sizeof(c33_status), c33_applied == C33_FULL ? "centred, drive mode 0 shading, WB area" : "centred, HIVSHD bypassed, WB area");
    return 1;
}

/* for d8_modes while LiveView runs centred: pieces still waiting */
int m6ii_c33_poll(void)
{
    return c33_wb_try();
}

void m6ii_c33_restore(void)
{
    if (!c33_applied)
    {
        return;
    }
    m6ii_wbcal_restore(0);
    if (c33_applied == C33_FULL)
    {
        for (int i = 0; i < 6; i++)
        {
            MEM(c33_voff_dir + 0x2C4 + 4 * i) = c33_voff_canon[i];
            MEM(c33_vir_dir + 0x2C8 + 4 * i) = c33_vir_canon[i];
        }
        unpatch_memory(C33_HIV_TBB);
    }
    else
    {
        MEM(C33_HIV_FLAG) = 0;
    }
    MEM(c33_map_st + 0x10) = c33_map_canon;
    for (int i = 0; i < COUNT(c33_devrec); i++)
    {
        MEM(c33_devrec[i]) = 1348;
    }
    MEM(C33_SAP3_H) = 1348;
    for (int i = 0; i < COUNT(c33_words); i++)
    {
        unpatch_memory(c33_words[i].addr);
    }
    c33_applied = 0;
    snprintf(c33_status, sizeof(c33_status), "Canon's back");
}

/* 1 if applied (or already); 0 with c33_status saying why not.  Order,
 * for a LiveView set-up starting part-way (boot): HIVSHD's switch first
 * (core 1 is held while code is patched; mode 7's parameters on a
 * 1348-row chain only read part of a table), then the input stage and
 * development heights, then the geometry (RawPro reads it later in the
 * start), then the defect map and calibration pointers (read at the start
 * / every frame). */
int m6ii_c33_apply(int mode)
{
    if (c33_applied)
    {
        return c33_applied == mode;
    }
    if (!c33_ready(mode))
    {
        return 0;
    }
    int err = 0;
    if (mode == C33_FULL)
    {
        struct patch t = {
            .addr = (uint8_t *) C33_HIV_TBB,
            .old_value = C33_HIV_TBB_CANON,
            .new_value = C33_HIV_TBB_MODE7,
            .size = 4,
            .description = "M6II: HIVSHD 1080p -> mode 7",
            .is_instruction = 1,
        };
        err = apply_patches(&t, 1);
        if (err)
        {
            snprintf(c33_status, sizeof(c33_status), "HIVSHD patch FAILED %x", err);
            return 0;
        }
    }
    MEM(C33_SAP3_H) = 1592;
    for (int i = 0; i < COUNT(c33_devrec); i++)
    {
        MEM(c33_devrec[i]) = 1592;
    }
    struct patch p[COUNT(c33_words)];
    for (int i = 0; i < COUNT(c33_words); i++)
    {
        p[i] = (struct patch) {
            .addr = (uint8_t *) c33_words[i].addr,
            .old_value = c33_words[i].canon,
            .new_value = c33_words[i].full,
            .size = 4,
            .description = "M6II: 1080p LiveView geometry, centred 3:2",
            .is_instruction = 0,
        };
    }
    mmu_reserve_remap_pages(1);
    err = apply_patches(p, COUNT(c33_words));
    if (err)
    {
        /* back as it was, heights first */
        for (int i = 0; i < COUNT(c33_devrec); i++)
        {
            MEM(c33_devrec[i]) = 1348;
        }
        MEM(C33_SAP3_H) = 1348;
        if (mode == C33_FULL)
        {
            unpatch_memory(C33_HIV_TBB);
        }
        snprintf(c33_status, sizeof(c33_status), "geometry patch FAILED %x", err);
        return 0;
    }
    c33_map_st = MEM(C33_DEFM_STRUCT);
    c33_map_canon = MEM(c33_map_st + 0x10);
    c33_map_ours = MEM(c33_map_st + 0x20);
    MEM(c33_map_st + 0x10) = c33_map_ours;
    if (mode == C33_FULL)
    {
        c33_voff_dir = MEM(C33_VOFF_DIR);
        c33_vir_dir = MEM(C33_VIR_DIR);
        for (int i = 0; i < 6; i++)
        {
            c33_voff_canon[i] = MEM(c33_voff_dir + 0x2C4 + 4 * i);
            c33_vir_canon[i] = MEM(c33_vir_dir + 0x2C8 + 4 * i);
            MEM(c33_voff_dir + 0x2C4 + 4 * i) = MEM(c33_voff_dir + 0x30C + 4 * i);
            MEM(c33_vir_dir + 0x2C8 + 4 * i) = MEM(c33_vir_dir + 0x32C + 4 * i);
        }
    }
    else
    {
        MEM(C33_HIV_FLAG) = 1;
    }
    c33_applied = mode;
    snprintf(c33_status, sizeof(c33_status), mode == C33_FULL ? "centred, drive mode 0 shading, WB area waiting" : "centred, HIVSHD bypassed, WB area waiting");
    c33_wb_try();
    return 1;
}

static volatile int claimed = 0;

/* the module is enabled and keeps the early patch */
void m6ii_full32_claim(void)
{
    claimed = 1;
}

static char boot_log[640];
static volatile uint32_t boot_log_len = 0;

static void boot_log_line(const char *what)
{
    int n = snprintf(boot_log + boot_log_len, sizeof(boot_log) - boot_log_len, "%6d ms: %s\n", get_ms_clock(), what);
    if (n > 0 && boot_log_len + n < sizeof(boot_log))
    {
        boot_log_len += n;
    }
}

static int file_exists(const char *path)
{
    uint32_t size = 0;
    return _FIO_GetFileSize(path, &size) == 0;
}

/* 1 = full 3:2 enabled, 0 = not, -1 = card not readable yet */
/* the card's ML settings files as the bootloader found them (reboot.c
 * m6ii_card_files, via entry.S): 0x4D36 in the top half when set, bit 0
 * AUTOEXEC.BIN (the look-up works), 1 d8_modes.en, 2 d8_32.on, 3
 * d8_32c.on.  Trusted only with AUTOEXEC.BIN and d8_modes.en found (a
 * look-up that missed ML's own names leaves it to DryOS' card read).
 * Known at once, where DryOS reads the card only after LiveView's first
 * set-up (UHS-I cards ~1 s).  entry.S keeps it (boot_r0): it is
 * assembled without camera defines. */
extern uint32_t boot_r0;
#define boot_card_files boot_r0
#define BL_FILES(bits) (((boot_card_files >> 16) == 0x4D36 && (boot_card_files & 3) == 3) ? (int)((boot_card_files & (bits)) == (bits)) : -1)

static int full32_enabled_on_card(void)
{
    int bl = BL_FILES(6);
    if (bl >= 0)
    {
        return bl;
    }
    if (!file_exists("B:/AUTOEXEC.BIN"))
    {
        return -1;
    }
    return file_exists("B:/ML/SETTINGS/d8_modes.en") && file_exists("B:/ML/SETTINGS/d8_32.on");
}

/* d8_modes keeps this while 'LiveView picture' = Centred in 3x3 3:2 */
static int centred_on_card(void)
{
    int bl = BL_FILES(8);
    if (bl >= 0)
    {
        return bl;
    }
    return file_exists("B:/ML/SETTINGS/d8_32c.on");
}

/* What patch_tables would change.  At ~211 ms that is 24 values (the
 * patch then worked); while Canon is still filling the tables (44 ms) or
 * redoing them for movie mode (1.0-1.9 s) it is 60, and Canon writes
 * over ours after.  So patch when it is exactly the 24 we know, whatever
 * the time; -1 if the tables aren't the ones we know. */
#define FULL32_PATCH_VALUES 24

static int would_patch(void)
{
    uint32_t cmos = MEM(SEQ_STATE + 8), eng = MEM(SEQ_STATE + 0xC), tg = MEM(SDRV_STATE + 0x78);
    if (!cmos || !eng || !tg || !tables_as_expected(cmos, eng, tg))
    {
        return -1;
    }
    dry_run = 1;
    dry_count = 0;
    patch_tables();
    dry_run = 0;
    return dry_count;
}

/* patched words Canon has written over since */
static int overwritten(void)
{
    int n = 0;
    for (int i = 0; i < n_saved; i++)
    {
        n += MEM(saved[i].addr) != saved[i].val;
    }
    return n;
}

static void full32_early_task(void)
{
    int want = -1, last_count = -2, last_over = 0, no24 = 0;
    int want_c33 = -1, last_c33 = 0, setup_logged = 0;
    char line[64];
    /* until LiveView starts (or 5 s): patch when the tables hold exactly
     * the base values, undo it if the card says full 3:2 is off */
    for (int i = 0; i < 1000; i++)
    {
        /* Canon's Mem1 state (RAM; the EDMAC block may be unpowered):
         * the height is written at the end of SapSetPath = LiveView set up */
        int setup = MEM(MEM1_STATE + 0x1C) != 0;
        if (setup && !setup_logged)
        {
            snprintf(line, sizeof(line), "LiveView set up: patched %d centred %d WB area %d", patched, c33_applied, m6ii_wbcal_state(0));
            boot_log_line(line);
            setup_logged = 1;
        }
        if (MEM(MEM1_STATE + 0x58) && setup)
        {
            snprintf(line, sizeof(line), "LiveView started: patched %d centred %d WB area %d", patched, c33_applied, m6ii_wbcal_state(0));
            boot_log_line(line);
            break;
        }
        if (want < 0)
        {
            want = full32_enabled_on_card();
            if (want >= 0)
            {
                snprintf(line, sizeof(line), "card %x: full 3:2 %s", boot_card_files, want ? "on" : "off");
                boot_log_line(line);
                want_c33 = want && centred_on_card();
                if (want_c33)
                {
                    boot_log_line("card: centred");
                }
            }
        }
        if (!want)
        {
            if (setup)
            {
                /* the first LiveView already has them, consistently */
                if (patched || c33_applied)
                {
                    boot_log_line("full 3:2 off, LiveView set up: left to d8_modes");
                }
            }
            else
            {
                if (patched)
                {
                    restore_all();
                    boot_log_line("restored (full 3:2 off)");
                }
                m6ii_c33_restore();
            }
            break;
        }
        if (!patched)
        {
            int n = would_patch();
            if (n != last_count)
            {
                snprintf(line, sizeof(line), "tables: %d values to patch", n);
                boot_log_line(line);
                last_count = n;
            }
            /* full 3:2 works at 23.976 only (d8_readout_code).  The card
             * may say no only after LiveView is set up (UI-1 cards: 1 s);
             * at 29.97 the patched LiveView then recorded 1556 rows of
             * Canon's shorter frames (the rest another frame's, 2026-12-06).
             * Canon's movie rate is known before. */
            extern int prop_get_value(unsigned property, void **addr, size_t *len);
            uint32_t *vm = 0;
            size_t vl = 0;
            int r24 = !prop_get_value(PROP_VIDEO_MODE, (void **) &vm, &vl) && vm && vl > 8 && vm[2] == 2398;
            if (n == FULL32_PATCH_VALUES && !r24 && !no24)
            {
                boot_log_line("not 23.976: no patch");
                no24 = 1;
            }
            if (n == FULL32_PATCH_VALUES && r24)
            {
                engio_later = 0;
                patch_tables();
                boot_log_line(status);
            }
        }
        else
        {
            /* centred, with the tables and before Canon's set-up (the card
             * decides later); core 1 must be ready for the MMU remap to
             * reach it; each piece is checked loaded first */
            extern uint32_t is_cpu1_ready;
            if (want_c33 == 0 && c33_applied && !setup)
            {
                m6ii_c33_restore();
                boot_log_line("centring undone (card)");
            }
            if (want_c33 != 0 && !c33_applied && !setup && is_cpu1_ready)
            {
                if (m6ii_c33_apply(C33_FULL))
                {
                    boot_log_line(m6ii_wbcal_state(0) ? "centred, WB area in" : "centred, WB area waiting");
                }
                else if (!last_c33)
                {
                    snprintf(line, sizeof(line), "centred: waiting (%s)", c33_status);
                    boot_log_line(line);
                    last_c33 = 1;
                }
            }
            /* the white balance area once Canon has loaded its calibration */
            if (c33_wb_try())
            {
                boot_log_line("centred: WB area in");
            }
            if (c33_overwritten())
            {
                int c = c33_reassert();
                snprintf(line, sizeof(line), "centred: Canon wrote over %d values, ours again", c);
                boot_log_line(line);
            }
            int over = overwritten();
            if (over != last_over)
            {
                snprintf(line, sizeof(line), "Canon wrote over %d of our values", over);
                boot_log_line(line);
                for (int k = 0; k < n_saved; k++)
                {
                    if (MEM(saved[k].addr) != saved[k].val)
                    {
                        snprintf(line, sizeof(line), " %x: ours %x, now %x (was %x)", saved[k].addr, saved[k].val, MEM(saved[k].addr), saved[k].old);
                        boot_log_line(line);
                    }
                }
                last_over = over;
            }
        }
        msleep(5);
    }
    ptp_mailbox_set(5, "boot", boot_log, &boot_log_len);

    extern int ml_started;
    while (patched && !ml_started)
    {
        msleep(100);
    }
    msleep(5000);
    if ((patched || c33_applied) && !claimed)
    {
        /* d8_modes isn't running (not enabled: a fresh install loads no
         * modules).  Restored while LiveView ran, Canon took the changed
         * sensor timing mid-stream and froze a few seconds after boot
         * (2026-11-24, SanDisk UHS-I card: readable too late, so the boot
         * patch went in before the card said no).  Until LiveView stops
         * the patched LiveView is consistent; at the stop (PROP_LV_ACTION
         * -> lv 0) Canon sets everything up again ~0.23 s later, so the
         * tables go back within 20 ms of it. */
        if (lv)
        {
            boot_log_line("not claimed by d8_modes: restored at the next LiveView stop");
        }
        while (lv)
        {
            msleep(20);
        }
        restore_all();
        m6ii_c33_restore();
        boot_log_line("not claimed by d8_modes: restored");
    }
}

void full32_early_start(void)
{
    task_create("full32_early", 0x18, 0x800, full32_early_task, 0);
}
