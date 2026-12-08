/* SPDX-License-Identifier: GPL-3.0-only */
/* SMK-37 analog chain (firmware/hal/smk_input.h smk__slot_next / smk__slot_ch / smk__analog):
 * 24 slots a cycle - 8 mux addresses, each its A pad, B pad and mux C input - plus a second battery
 * reading every 8th cycle. The SARADC interrupt advances the slot and owns the 595's mux address;
 * this test checks the slot order, the channel per slot and where each reading lands. Built -O2
 * (the IRQ lock's asm is left out). */
#define BOARD_SMK37 1
#include "smk_input.h"
#include <stdio.h>
#include <string.h>
static int fails;
static void check(int ok, const char *what) { printf("smk_scan: %-74s %s\n", what, ok ? "ok" : "FAIL"); fails += !ok; }

int main(void)
{
    uint32_t s = 0, cyc = 0, n, seen[25] = {0}, seen_a[8] = {0}, seen_c[8] = {0}, bad = 0, batt = 0;

    for (n = 0; n < 1000u && cyc < 8u; n++) {               /* 8 cycles, including the battery slots */
        uint32_t a = smk__slot_addr(s), ch = smk__slot_ch(s);
        seen[s]++;
        if (s < SMK_SLOT_BATT) {
            if (a != s / 3u || ch != (s % 3u == 0u ? SMK_ADC_PADA : s % 3u == 1u ? SMK_ADC_PADB : SMK_ADC_MUXC))
                bad++;
            if (s % 3u == 0u)
                seen_a[a]++;
            else if (s % 3u == 2u)
                seen_c[a]++;
        } else {
            if (a != 7u || ch != SMK_ADC_MUXC)             /* the battery again, mux C address 7 */
                bad++;
            batt++;
        }
        { uint32_t ns = smk__slot_next(s, cyc); if (ns == 0u) cyc++; s = ns; }
    }
    check(cyc == 8u && bad == 0, "24 slots a cycle, the battery again every 8th, channels as the mux table");
    for (n = 0, bad = 0; n < 8u; n++)
        if (seen_a[n] != 8u || seen_c[n] != 8u)
            bad++;
    check(bad == 0, "8 cycles: every pad and every mux C input read 8 times (once a cycle)");
    check(batt == 1u && seen[SMK_SLOT_BATT] == 1u, "the battery read again on every 8th cycle");
    for (n = 0, bad = 0; n < SMK_SLOT_BATT; n++)
        if (seen[n] != 8u)
            bad++;
    check(bad == 0, "every slot 0..23 exactly once a cycle");

    memset((void *)&fm1_in, 0, sizeof fm1_in);
    smk__analog(0, 900);                                 /* mux A of address 0: pad 1 */
    n = fm1_in.pad_st[SMK_PADMUX[0]];
    smk__analog(1, 900);                                 /* mux B of address 0: pad 9, the bottom row */
    check(n == 1u && fm1_in.pad_st[SMK_PADMUX[0] + 8u] == 1u, "slot 0/1: the A pad then its B pair");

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
