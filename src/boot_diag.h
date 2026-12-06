/* M6II boot diagnostics (build with make BOOT_DIAG=1 [BOOT_DIAG_PAD=n]):
 * at each boot stage the card LED goes off, blinks the stage number, then
 * stays on.  A boot that stops shows its last stage as the last blink
 * group before the LED stays on.  Normal builds: no code.
 *
 *   1 autoexec.bin running (LED on, no blink)      5 Canon's init_task returned
 *   2 ML copied, bss cleared                 6 ML's init task started
 *   3 Canon's cstart ran (create_init_task)  7 ML init functions done (modules)
 *   4 DryOS running (my_init_task)           8 ML started
 */
#ifndef BOOT_DIAG_H
#define BOOT_DIAG_H

#if defined(CONFIG_M6II_BOOT_DIAG) && defined(CARD_LED_ADDRESS)
#ifdef BOOT_DIAG_IMPL
/* timing from the CPU cycle counter (PMCCNTR, enabled here; ~1 GHz
 * assumed), with an iteration cap in case it doesn't count.  Not the
 * DIGIC timer 0xD400000C: with it the camera showed no signs of life at
 * all (probably that read hung, before the first blink). */
static void __attribute__((noinline, unused)) boot_diag_wait(uint32_t ms)
{
    uint32_t v;
    asm volatile("mrc p15, 0, %0, c9, c12, 0" : "=r"(v));
    asm volatile("mcr p15, 0, %0, c9, c12, 0" :: "r"(v | 1));           /* PMCR.E */
    asm volatile("mcr p15, 0, %0, c9, c12, 1" :: "r"(0x80000000));      /* cycle counter on */
    uint32_t t0, t;
    asm volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(t0));
    for (uint32_t i = 0; i < ms * 100000; i++)
    {
        asm volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(t));
        if (t - t0 >= ms * 1000000) break;
    }
}

/* stages 5+ (Canon's tasks running): sleep, not spin - spinning there
 * slowed the camera down, held up ML's start (no ML bars) and once ended
 * in Err 60 */
static void boot_diag_pause(int stage, uint32_t ms)
{
    if (stage >= 5) msleep(ms);
    else boot_diag_wait(ms);
}

void boot_diag(int stage)
{
    *(volatile uint32_t *) CARD_LED_ADDRESS = LEDOFF;
    boot_diag_pause(stage, 800);
    for (int i = 0; i < stage; i++)
    {
        *(volatile uint32_t *) CARD_LED_ADDRESS = LEDON;
        boot_diag_pause(stage, 150);
        *(volatile uint32_t *) CARD_LED_ADDRESS = LEDOFF;
        boot_diag_pause(stage, 300);
    }
    *(volatile uint32_t *) CARD_LED_ADDRESS = LEDON;
}
#else
void boot_diag(int stage);
#endif
#else
#define boot_diag(stage)
#endif

#endif
