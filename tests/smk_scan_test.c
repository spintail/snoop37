/* SPDX-License-Identifier: GPL-3.0-only */
/* SMK-37 analog scan order (firmware/hal/smk_input.h smk__scan_slot / smk__adc_irq): nine ticks a cycle -
 * eight mux addresses, each its A pad and then its B pad chained from the SARADC interrupt, and one mux C
 * input (faders, wheels, pedal, battery), cycled - so every pad is read every 0.9 ms. The battery (mux C
 * address 7) read twice: the first only batt1st, the second the battery. Built -O2 (the IRQ lock's asm is
 * left out). */
#define BOARD_SMK37 1
#include "smk_input.h"
#include <stdio.h>
#include <string.h>
static int fails;
static void check(int ok, const char *what) { printf("smk_scan: %-74s %s\n", what, ok ? "ok" : "FAIL"); fails += !ok; }

int main(void)
{
    uint32_t t, a, seen_a[8] = {0}, seen_c[8] = {0}, bad = 0, batt = 0;

    for (t = 0; t < 8u * SMK_SCAN_TICKS; t++) {           /* 8 cycles */
        uint32_t s = smk__scan_slot(t), addr = smk__slot_addr(s), ch = s % 3u;
        if (t % SMK_SCAN_TICKS < 8u) {
            if (ch != 0u || addr != t % SMK_SCAN_TICKS)   /* the A pad of that address */
                bad++;
            else if (smk__slot_addr(s + 1u) != addr || (s + 1u) % 3u != 1u)   /* its B pair */
                bad++;
            seen_a[addr]++;
        } else {
            if (ch != 2u)                                /* a mux C input */
                bad++;
            seen_c[addr]++;
            if (addr == 7u)
                batt++;
        }
    }
    check(SMK_SCAN_TICKS == 12u && bad == 0, "twelve ticks a cycle: 8 pad addresses (A, then B) and 4 mux C inputs");
    for (a = 0, bad = 0; a < 8u; a++)
        if (seen_a[a] != 8u || seen_c[a] != 4u)
            bad++;
    check(bad == 0, "8 cycles: every pad address 8 times, every mux C input 4 times (2.4 ms)");
    check(batt == 4u && smk__scan_slot(23u) == 7u * 3u + 2u,
          "the battery (mux C address 7) in its turn, slot 23, then read again (slot 24)");

    memset((void *)&fm1_in, 0, sizeof fm1_in);
    smk__analog(0, 900);                                 /* mux A of address 0: pad 1 */
    a = fm1_in.pad_st[SMK_PADMUX[0]];
    smk__analog(1, 900);                                 /* mux B of address 0: pad 9, the bottom row */
    check(a == 1u && fm1_in.pad_st[SMK_PADMUX[0] + 8u] == 1u, "slot 0/1: the A pad then its B pair");

    fm1_in.batt = fm1_in.batt1st = 0;
    smk__analog(23, 540);
    check(fm1_in.batt == 0 && fm1_in.batt1st == 540, "slot 23's reading is batt1st only (debug)");
    smk__analog(SMK_SLOT_BATT, 598);
    check(fm1_in.batt == 598 && fm1_in.batt1st == 540, "slot 24's is the battery (fm1_adc_read(FM1_ADC_BATT))");
    check(fm1_adc_read(FM1_ADC_BATT) == 598, "fm1_adc_read: the battery");
    smk__analog(20, 1000);
    check(fm1_in.pedal == 1000 && fm1_in.batt == 598, "slot 20: the pedal (mux C address 6)");
    printf("smk_scan: %s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
