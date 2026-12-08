/* SPDX-License-Identifier: GPL-3.0-only
 * Copyright (C) 2026 Leo Kuroshita (@kurogedelic), Hügelton Instruments
 * SMK-37 Pro port: Copyright (C) 2026 M. Geisler (genkigenki/makkuro) */
/* SMK-37 Pro input HAL: velocity keybed, buttons, encoders, button LEDs, pads, faders, wheels.
 * The FM-1 counterpart is fm1_input.h + fm1_adc.h; this header keeps their API (fm1_in, fm1_input_init,
 * fm1_input_tick, fm1_input_scan, fm1_enc_take, fm1_input_edges, fm1_input_note_edges, fm1_led_key) so
 * the UI code compiles unchanged, and adds the SMK's extras (velocity, pads, faders, wheels).
 * Hardware (stock v016; see the fm1-to-smk37 guide):
 *
 *  - 4 x 74HC595 (32 bits) shifted by SPI2 group C (PA3 CLK, PA4 DO; IOMAP_CON1 bit17), latched by
 *    PA1, PA0 low (/OE). Word bits 31..16: column select, active-low one-hot (col 0..7 = bits 31..24,
 *    col 8..15 = bits 23..16); bits 15..0: button LEDs (active low) and the analog mux address (bits 3..5).
 *  - 8 return lines with pull-ups, low = closed: PA2, PA5, PA6, PA7, PA9, PH6, PH8, PH9 = rows 0..7.
 *    Rows 0..4: keybed (2 contacts per key), rows 5..6: 18 buttons, row 7: 8 encoders.
 *  - Button LEDs: 19 positions in two groups, commons on the second USB PHY's pads used as GPIO
 *    (pin ids 150/151: SFR 0x16A0C bits 17/18, low = group on).
 *  - SARADC: ch1 = mux A (PA8, pads 0..7), ch8 = mux B (PC9, pads 8..15), ch2 = mux C (PA10: faders,
 *    wheels, pedal, battery), the 3 muxes share the address from the 595 word.
 *
 * Timing: fm1_input_tick() runs from the 10 kHz TIMER5 ISR. Each tick reads the rows of the column
 * latched one tick ago, latches the word shifted during the last tick and starts the next SPI2 DMA
 * (4 bytes, ~3 us). The order is the stock ISR's, so the matrix codes (col << 4 | row) of the spec
 * apply unchanged. A frame = 16 ticks = 1.6 ms: keys, buttons, encoders and LEDs are processed once
 * per frame. Analog: twelve ticks a cycle, one ADC conversion each, chained by the SARADC interrupt:
 * eight are a mux address with its A pad then its B pad (the ADC IRQ starts B), four are mux C
 * inputs (faders, wheels, pedal, battery, cycled: each every 2.4 ms, as before). Every pad is read
 * every 1.2 ms (was 2.4 ms), and the battery's first reading is followed by another, the one kept
 * (SMK_SLOT_BATT).
 *
 * Key velocity: the stock two-contact algorithm (T = 10 + frames between contact 1 and contact 2, in the
 * stock's 0.1 ms frames, from the 24 MHz time base here) and its 5-point curves (trimdata at flash 0xC1000,
 * defaults {5,640,800,920,980}). Our scan samples a key once per 1.6 ms, so fast strikes quantise coarsely. */
#pragma once
#include <stdint.h>
#include "fm1_time.h"
#include "fm1_gpio.h"
#include "fm1_cc.h"

#ifndef FM1_INPUT_IDLE
#define FM1_INPUT_IDLE() ((void)0)
#endif

#define SMK_SPI2_CON (*(volatile uint32_t *)0x11E00u)
#define SMK_SPI2_BAUD (*(volatile uint32_t *)0x11E04u)
#define SMK_SPI2_ADR (*(volatile uint32_t *)0x11E0Cu)
#define SMK_SPI2_CNT (*(volatile uint32_t *)0x11E10u)
#define SMK_IOMAP_CON1 (*(volatile uint32_t *)0x51020u)
#define SMK_USBIO_CON (*(volatile uint32_t *)0x16A0Cu)   /* second USB PHY pads as GPIO (LED commons) */
#define SMK_ADC_CON (*(volatile uint32_t *)0x13100u)
#define SMK_ADC_RES (*(volatile uint32_t *)0x13104u)
#define SMK_WLA_CON0 (*(volatile uint32_t *)0x11900u)

#define FM1_NCOL 16u
#define FM1_NBTN 18u
#define FM1_NKEY 37u              /* the keybed */
#define FM1_NENC 8u
#define SMK_NPAD 16u
#define SMK_NLED 19u
#define SMK_KEY_F3 5u             /* keybed key 5 = F3: keys 5..31 are the FM-1's 27 note keys (bits 0..26) */
#define SMK_DEB_RELEASE 4u        /* frames open in a row: a button release (~6 ms) */
#define SMK_DEB_PRESS 2u          /* frames closed in a row: a button press (~3 ms) */
#define SMK_KEY_REL 3u            /* frames with contact 1 open: a key release (~5 ms) */
#define SMK_ENC_DIV 4             /* decoder counts a step: a detent is a whole quadrature cycle (the stock's 2
                                   * gave two UI steps a click, as the FM-1 has one) */
enum { FM1_BTN_OCT_DOWN = 4, FM1_BTN_OCT_UP = 5 };
enum { SMK_BTN_KNOB_BANK = 0, SMK_BTN_FADER_BANK = 1, SMK_BTN_LEFT = 2, SMK_BTN_RIGHT = 3 };   /* (main.c: the power-on combo) */
#define FM1_OCT_BOTH (1u << FM1_BTN_OCT_DOWN | 1u << FM1_BTN_OCT_UP)

/* ---------------------------------------------------------------- tables --- */
/* 595 word per column: active-low one-hot select (stock table) */
#define SMK_COLW(c) (~((c) < 8u ? 0x01000000u << (c) : 0x00010000u << ((c) - 8u)))
/* keybed key k: (first contact, second contact) matrix codes, col << 4 | row (stock table) */
static const uint8_t SMK_KEYC[FM1_NKEY][2] = {
    {0x10, 0x52}, {0x20, 0x72}, {0x30, 0x92}, {0x40, 0xb2}, {0x50, 0xd2}, {0x60, 0xf2}, {0x70, 0xe2},
    {0x80, 0xc2}, {0x90, 0xa2}, {0xa0, 0x82}, {0xc0, 0x62}, {0xd0, 0x42}, {0xe0, 0x22}, {0xf0, 0x12},
    {0xb0, 0x32}, {0x11, 0x33}, {0x21, 0x43}, {0x31, 0x53}, {0x41, 0x63}, {0x51, 0x73}, {0x61, 0x83},
    {0x71, 0x93}, {0x81, 0xa3}, {0x91, 0xb3}, {0xa1, 0xc3}, {0xb1, 0xd3}, {0xc1, 0xe3}, {0xd1, 0x23},
    {0xe1, 0x13}, {0xf1, 0x14}, {0x64, 0x24}, {0x74, 0x34}, {0x84, 0x44}, {0x94, 0x54}, {0xa4, 0xd4},
    {0xb4, 0xf4}, {0xc4, 0xe4},
};
/* button id -> matrix code (stock table). Printed names (confirmed on a unit, 2026-10-09):
 * 0 KNOB BANK, 1 FADER BANK, 2 <, 3 >, 4 OCTAVE-, 5 OCTAVE+, 6 ARP, 7 NOTE REPEAT, 8 SCALE, 9 CHORD,
 * 10 GLOBE, 11 BT, 12 PATCH, 13 PARA, 14 FX, 15 SEQ, 16 SEQ PLAY, 17 SEQ REC */
static const uint8_t SMK_BTNC[FM1_NBTN] = {0x26, 0x76, 0x96, 0x56, 0x66, 0x36, 0x75, 0x65, 0x25,
                                            0x45, 0x15, 0x86, 0x95, 0x55, 0x85, 0x35, 0x16, 0x46};
/* encoder i: A and B matrix codes (stock table; K1..K8 order to confirm) */
static const uint8_t SMK_ENCC[FM1_NENC][2] = {{0x97, 0xa7}, {0x37, 0x47}, {0x17, 0x27}, {0xb7, 0xc7},
                                               {0x57, 0x67}, {0x77, 0x87}, {0xd7, 0xe7}, {0xf7, 0x07}};
/* LED i (= button i): group << 4 | bit in the 595 low half (stock table, its order differs at the end).
 * SEQ PLAY has a two-colour LED: 16 = its green, 18 = its red (unused); SEQ REC's own red LED is 0x1b
 * (confirmed on a unit, 2026-10-10: 0x1e lit PLAY red, 0x1b lit SEQ REC) */
static const uint8_t SMK_LEDC[SMK_NLED] = {0x0c, 0x12, 0x00, 0x10, 0x0d, 0x1d, 0x02, 0x01, 0x09, 0x08,
                                           0x0b, 0x0a, 0x11, 0x19, 0x18, 0x1a, 0x1c, 0x1b, 0x1e};
/* analog: mux address -> pad on mux A (ch1); mux B (ch8) = the same + 8 (stock table) */
static const uint8_t SMK_PADMUX[8] = {1, 2, 3, 0, 4, 7, 5, 6};
/* mux C (ch2): address 0..3 -> fader 1,2,3,0; 4, 5 wheels; 6 pedal; 7 battery */
static const uint8_t SMK_FADMUX[4] = {1, 2, 3, 0};
enum { SMK_ADC_PADA = 1, SMK_ADC_PADB = 8, SMK_ADC_MUXC = 2 };
/* the pads are the 16 white keys of the FM-1's 27 (F3 G3 A3 B3 C4 D4 E4 F4 G4 A4 B4 C5 D5 E5 F5 G5): the step
 * grid, the drum sounds and every layer's tiles land on them, low notes at the bottom: the bottom row
 * (hardware pads 8..15, mux B; padtest on a unit, 2026-10-10) white keys 0..7, the top row (pads 0..7, mux A) 8..15 */
static const uint8_t SMK_WHITE_NOTE[SMK_NPAD] = {0, 2, 4, 6, 7, 9, 11, 12, 14, 16, 18, 19, 21, 23, 24, 26};
#define SMK_PAD_OF_WHITE(w) ((w) < 8u ? (w) + 8u : (w) - 8u)   /* white key 0..15 -> hardware pad */
/* the piano layout (the UI sets smk_pad_piano, e.g. for SCALE): top row C4 D4 E4 F4 G4 A4 B4 C5, bottom row the
 * black keys between them (C#4 D#4 - F#4 G#4 A#4 - C#5); note-key index (0 = F3) by hardware pad, -1 = none */
static const int8_t SMK_PIANO_NOTE[SMK_NPAD] = {7, 9, 11, 12, 14, 16, 18, 19, 8, 10, -1, 13, 15, 17, -1, 20};
static volatile uint8_t smk_pad_piano;
static uint8_t smk_pad_note[SMK_NPAD];   /* the note key a pad pressed (+1; 0 = none): its release ends that one */
static volatile uint16_t smk_pad_pick;   /* pads that go to the UI (picker, TRACKS track pads): a hit sets its bit here, no note */
static volatile uint16_t smk_pick_hits;  /* bit per hardware pad */
static volatile uint8_t smk_pad_grid;    /* the pads are a 1..16 grid (steps, tiles): white key w = pad w */
/* the pads' two states on the PLAY layer (the UI sets them; KNOB BANK + FADER BANK toggles): DRUM KIT (the default) a
 * pad plays its drum sound whatever track is selected (white key w = lane w, as on the drum track), STEPS a pad is a
 * step of the selected track's page (reading order). Both go through the outer-key queue, not the note keys:
 * SMK_EXT_PAD + lane, SMK_EXT_STEP + step. Elsewhere (layers, the DRUMS grid page) the pads are as before */
static volatile uint8_t smk_pad_drums, smk_pad_steps;
#define SMK_EXT_PAD 0x40u
#define SMK_EXT_STEP 0x50u
/* DAW mode (the UI sets smk_pad_daw): every pad, whatever the layer, goes to the outer-key queue as SMK_EXT_DAW + the
 * hardware pad (seq.c daw_pad); its release too, whatever the mode is by then */
static volatile uint8_t smk_pad_daw;
#define SMK_EXT_DAW 0x60u
#define SMK_WHITE_OF_PAD(p) ((p) < 8u ? (p) + 8u : (p) - 8u)
#define SMK_PAD_OF_KEY(w) (smk_pad_grid ? (w) : SMK_PAD_OF_WHITE(w))   /* white key -> pad, as the pads are now */

#define SMK_TRIM_FLASH 0xC1000u   /* USRTRIM: the factory calibration record ("trimdat"), never written here */
/* 5-point velocity curves (trimdata, flash 0xC1000: +0x08 16 pads x 5 u16, +0xA8 37 keys x 5 u16) */
static uint16_t smk_trim_pad[SMK_NPAD][5], smk_trim_key[FM1_NKEY][5];

/* ------------------------------------------------------------------ state --- */
static volatile struct {
    uint32_t notes;              /* bit n = note key n (0 = F3 .. 26 = G5): keybed keys 5..31 | the pads */
    uint32_t knotes, pnotes;     /* (the two sources of notes: keybed keys 5..31, pads as white keys) */
    uint32_t buttons;            /* debounced: bit i = button i (0..17) */
    uint32_t pressed, released;  /* button edges since the last fm1_input_edges() */
    uint32_t notes_pressed;      /* note-key press edges since the last fm1_input_note_edges() */
    uint64_t keys;               /* all 37 keybed keys: bit k = key k (0 = lowest C) */
    uint8_t key_vel[FM1_NKEY];   /* MIDI velocity 1..127 of each key's last press (a pad: its white key's) */
    uint8_t raw[FM1_NCOL];       /* last frame, rows packed, 1 = closed */
    uint8_t cnt[FM1_NBTN];       /* button debounce */
    uint8_t ks_last[FM1_NKEY], ks_stab[FM1_NKEY], ks_rel[FM1_NKEY];
    uint32_t ks_t1[FM1_NKEY];    /* fm1_ticks() when contact 1 closed */
    uint8_t enc_last[FM1_NENC], enc_hist[FM1_NENC];
    int16_t enc_cnt[FM1_NENC];   /* transitions, + = B leads */
    int16_t enc_steps[FM1_NENC];
    uint16_t pad_raw[SMK_NPAD], pad_base[SMK_NPAD], pad_peak[SMK_NPAD];
    uint8_t pad_st[SMK_NPAD];    /* 0 idle, 1..SMK_PAD_PEAKN collecting the peak, 0x80 on, 0x81 released, the mask on */
    uint8_t pad_low[SMK_NPAD];
    uint8_t pad_press[SMK_NPAD]; /* pressure 0..127 while on */
    uint16_t pad_env[SMK_NPAD];  /* the mask: the hit's ring envelope above the baseline (0xFFFF: its first window) */
    uint16_t pad_wmax[SMK_NPAD]; /* the window's largest sample above the baseline */
    uint8_t pad_wcnt[SMK_NPAD];  /* samples in that window */
    uint16_t pad_last[SMK_NPAD]; /* the sample before, held: a tap is a sharp rise, a squeeze is not */
    uint8_t pad_jump[SMK_NPAD];  /* a sharp rise since the window began */
    uint16_t pad_h[SMK_NPAD][4]; /* the four samples before: a tap's rise over them, a squeeze's is small */
    uint8_t pad_hidx[SMK_NPAD];  /* the oldest of them */
    uint16_t pad_cand[SMK_NPAD]; /* a sharp rise not yet played: a hit once it falls back, a squeeze never */
    uint8_t pad_ccnt[SMK_NPAD];  /* samples since it last rose */
    uint16_t fad_acc[4];         /* faders: 0..1023 IIR */
    uint8_t fader[4];            /* 0..127 */
    uint16_t wheel[2], pedal, batt;   /* raw 0..1023 (mux C addresses 4, 5, 6, 7) */
    uint16_t batt1st;            /* (debug: the battery's first conversion, after a pad's on another channel) */
    uint16_t fad_raw[4];         /* (debug: the last raw fader readings) */
    uint16_t fad_hist[4][2];     /* the two readings before: a median of 3 drops a lone spike */
    uint32_t adc_ok, adc_miss;   /* (debug: conversions read / not finished within a tick) */
    uint32_t frames;
} fm1_in;
/* SLOOP 2.7: buttons held over MIDI (GLO > MIDI 3 > REMOTE: src/ui_input.c remote_poll), bit i = button i: read as
 * closed by the debounce (smk__buttons), as fm1_input.h does */
static volatile uint32_t fm1_remote_btn;

/* key events beyond the FM-1's 27 (keybed keys 0..4 and 32..36): key << 8 | velocity (0 = release) */
#define SMK_EXTQ 32u
static volatile uint16_t smk_extq[SMK_EXTQ];
static volatile uint8_t smk_extq_w, smk_extq_r;

static uint8_t fm1_led[SMK_NLED];     /* 1 = lit (button LED i = button i) */
static volatile uint32_t smk_ledw[2]; /* per LED group: 0xFFFF0000 | low half (LED lines active low) */
static volatile uint32_t smk_muxw = 0xFFFFFFC7u;  /* AND masks over the whole 32-bit word: only the low half */
static uint8_t smk_col, smk_grp;     /* the key column, the LED group */
static uint32_t smk_scan;            /* the analog scan's tick (nine a cycle) */
static uint8_t smk_adc_slot = 0xFF;  /* converting: 0..23, 24 the battery again; 0xFF free */
static uint8_t smk_adc_pair;         /* its second conversion follows (A -> B, the battery again) */
static uint8_t smk_adc_gen;          /* the tick it started in: no pair across a tick */

/* ------------------------------------------------------------------ pins --- */
static void smk__pin_in_pu(uint32_t port, uint32_t m)
{
    FM1_PR(port, FM1_DIE) |= m;
    FM1_PR(port, FM1_DIR) |= m;
    FM1_PR(port, FM1_PD) &= ~m;
    FM1_PR(port, FM1_PU) |= m;
}
static void smk__pin_out(uint32_t port, uint32_t m, int v)
{
    FM1_PR(port, FM1_DIE) |= m;
    FM1_PR(port, FM1_PU) &= ~m;
    FM1_PR(port, FM1_PD) &= ~m;
    if (v)
        FM1_PR(port, FM1_OUT) |= m;
    else
        FM1_PR(port, FM1_OUT) &= ~m;
    FM1_PR(port, FM1_DIR) &= ~m;
}
static void smk__pin_analog(uint32_t port, uint32_t m)
{
    FM1_PR(port, FM1_DIE) &= ~m;
    FM1_PR(port, FM1_DIR) |= m;
    FM1_PR(port, FM1_PD) &= ~m;
    FM1_PR(port, FM1_PU) &= ~m;
}
FM1_INLINE void smk__common(uint32_t grp_on)    /* 0 / 1: that group's common low, the other high; 2: both off */
{
    uint32_t v = SMK_USBIO_CON | 0x1000Fu;      /* (as stock: GPIO mode bits on every write) */
    v |= (1u << 17) | (1u << 18);
    if (grp_on < 2u)
        v &= ~(1u << (17u + grp_on));
    SMK_USBIO_CON = v;
}

FM1_INLINE uint32_t smk__rows(void)             /* 1 = closed */
{
    uint32_t a = FM1_PR(FM1_PA, FM1_IN), h = FM1_PR(FM1_PH, FM1_IN), r;
    r = ((a >> 2) & 1u) | ((a >> 4) & 0x0Eu) | ((a >> 5) & 0x10u) |   /* PA2; PA5..7; PA9 */
        ((h >> 1) & 0x20u) | ((h >> 2) & 0xC0u);                      /* PH6; PH8, PH9 */
    return ~r & 0xFFu;
}

FM1_INLINE void smk__shift(uint32_t col)        /* start the DMA of column col's word (needs a static buffer) */
{
    static uint32_t w;
    w = SMK_COLW(col) & smk_ledw[smk_grp] & smk_muxw;
    SMK_SPI2_CON |= 0x4000u;
    SMK_SPI2_ADR = (uint32_t)(uintptr_t)&w;
    SMK_SPI2_CNT = 4u;
}

FM1_INLINE void smk__latch(void)
{
    FM1_PR(FM1_PA, FM1_OUT) |= 1u << 1;
    FM1_PR(FM1_PA, FM1_OUT) &= ~(1u << 1);
}

/* analog slot s (0..23): mux address s / 3, channel {A, B, C}[s % 3]. Slot 24 (SMK_SLOT_BATT) is the battery
 * (mux C address 7) read again: slot 23 converts it straight after a pad on mux B (ch8): the ADC's sample
 * capacitor comes from that idle pad's low voltage and the battery divider (high impedance) may not charge it
 * in the short sample time, so the reading may come out low (reported: "always 1 bar"). The stock firmware reads
 * the battery only after another mux C conversion, and so does the pair here: slot 23's stays as batt1st
 * (debug: the two apart = this effect), slot 24's is the battery's (fm1_in.batt). */
#define SMK_SLOT_BATT 24u
FM1_INLINE uint32_t smk__slot_addr(uint32_t s) { return s >= SMK_SLOT_BATT ? 7u : s / 3u; }

/* -------------------------------------------------------------- velocity --- */
static uint32_t smk_curve(const uint16_t *t, uint32_t x)   /* stock curve: 5 points -> 1..1023 */
{
    uint32_t i = 0, v;
    while (i < 5u && x > t[i])
        i++;
    if (i == 0)
        return 1;
    if (i == 5u)
        return 1023;
    v = (i - 1u) * 256u + ((x - t[i - 1u]) << 8) / (uint32_t)(t[i] - t[i - 1u]);
    return v ? v : 1u;
}
FM1_INLINE uint8_t smk_vel7(uint32_t v10) { return (uint8_t)(v10 >> 3 ? v10 >> 3 : 1u); }

static void smk_trim_defaults(void)
{
    static const uint16_t P[5] = {50, 550, 720, 850, 950}, K[5] = {5, 640, 800, 920, 980};
    uint32_t i, j;
    for (i = 0; i < SMK_NPAD; i++)
        for (j = 0; j < 5u; j++)
            smk_trim_pad[i][j] = P[j];
    for (i = 0; i < FM1_NKEY; i++)
        for (j = 0; j < 5u; j++)
            smk_trim_key[i][j] = K[j];
}

/* the factory calibration record (0x22C bytes, "trimdat\0" at +0x224), e.g. read from flash 0xC1000;
 * ignored unless the marker and strictly rising curves check out. Returns 1 if taken. */
static int smk_trim_load(const uint8_t *rec)
{
    static const char M[8] = "trimdat";
    uint32_t i, j, ok = 1;
    const uint8_t *p;
    for (i = 0; i < 8u; i++)
        ok &= rec[0x224u + i] == (uint8_t)M[i];
    for (i = 0; ok && i < SMK_NPAD + FM1_NKEY; i++) {
        p = rec + 8u + i * 10u;
        for (j = 1; j < 5u; j++)
            ok &= (p[2u * j] | p[2u * j + 1u] << 8) > (p[2u * j - 2u] | p[2u * j - 1u] << 8);
    }
    if (!ok)
        return 0;
    for (i = 0; i < SMK_NPAD + FM1_NKEY; i++)
        for (j = 0; j < 5u; j++) {
            uint16_t v = (uint16_t)(rec[8u + i * 10u + 2u * j] | rec[9u + i * 10u + 2u * j] << 8);
            if (i < SMK_NPAD)
                smk_trim_pad[i][j] = v;
            else
                smk_trim_key[i - SMK_NPAD][j] = v;
        }
    return 1;
}

/* ------------------------------------------------------------------ init --- */
static void fm1_input_init(void)
{
    uint32_t i;
    smk_trim_defaults();
    smk__pin_out(FM1_PA, (1u << 0) | (1u << 1), 0);              /* PA0 /OE low, PA1 latch low */
    smk__pin_out(FM1_PA, (1u << 3) | (1u << 4), 0);              /* SPI2 CLK, DO */
    smk__pin_in_pu(FM1_PA, (1u << 2) | (1u << 5) | (1u << 6) | (1u << 7) | (1u << 9));
    smk__pin_in_pu(FM1_PH, (1u << 6) | (1u << 8) | (1u << 9));
    smk__pin_analog(FM1_PA, (1u << 8) | (1u << 10));             /* ADC ch1, ch2 */
    smk__pin_analog(FM1_PC, 1u << 9);                            /* ADC ch8 (PC9 never an SPI1 clock) */
    smk_ledw[0] = smk_ledw[1] = 0xFFFFFFFFu;
    smk_muxw = 0xFFFFFFC7u;                                      /* mux address 0 (bits 3..5) */
    smk__common(2);
    SMK_IOMAP_CON1 = (SMK_IOMAP_CON1 & ~0x30000u) | 0x20000u;    /* SPI2 group C: PA3 / PA4 */
    SMK_SPI2_CON = 0x4020u;                                      /* master, TX, no IRQ (stock: 0x6020) */
    SMK_SPI2_BAUD = 5u;
    SMK_SPI2_CON |= 1u;
    for (i = 0; i < FM1_NENC; i++)
        fm1_in.enc_last[i] = 0xFF;
    for (i = 0; i < SMK_NPAD; i++)
        fm1_in.pad_base[i] = 100u;                               /* (stock init) */
    smk_col = 0;
    smk_scan = 0;
    smk_adc_slot = 0xFFu;
    SMK_ADC_CON = 0x40u;                                        /* no stale done bit at the IRQ's attach */
    SMK_ADC_CON = 0;
    smk__shift(0);                                               /* the first word: latched on the first tick */
}

/* ------------------------------------------------------------------ frame --- */
FM1_INLINE uint32_t smk__closed(uint32_t code) { return (fm1_in.raw[code >> 4] >> (code & 15u)) & 1u; }

static void smk__extq(uint32_t k, uint32_t vel)
{
    uint8_t w = smk_extq_w;
    if ((uint8_t)(w + 1u) % SMK_EXTQ == smk_extq_r)
        return;
    smk_extq[w] = (uint16_t)(k << 8 | vel);
    smk_extq_w = (uint8_t)((w + 1u) % SMK_EXTQ);
}

static void smk__key_event(uint32_t k, uint32_t vel)     /* vel 0 = release */
{
    if (vel)
        fm1_in.key_vel[k] = (uint8_t)vel;
    if (k >= SMK_KEY_F3 && k < SMK_KEY_F3 + 27u) {
        uint32_t bit = 1u << (k - SMK_KEY_F3);
        if (vel) {
            fm1_in.knotes |= bit;
            fm1_in.notes_pressed |= bit;
        } else {
            fm1_in.knotes &= ~bit;
        }
        fm1_in.notes = fm1_in.knotes | fm1_in.pnotes;
    } else {
        smk__extq(k, vel);
    }
    if (vel)
        fm1_in.keys |= (uint64_t)1u << k;
    else
        fm1_in.keys &= ~((uint64_t)1u << k);
}

static void smk__keys(uint32_t now)
{
    uint32_t k;
    for (k = 0; k < FM1_NKEY; k++) {
        uint32_t s = smk__closed(SMK_KEYC[k][0]) | smk__closed(SMK_KEYC[k][1]) << 1, st = fm1_in.ks_stab[k];
        if (s == 2u)                                      /* contact 2 without 1: treat as 1 then 2 */
            s = 3u;
        if (s == st) {
            fm1_in.ks_rel[k] = 0;
            continue;
        }
        if (s == 0u) {                                    /* contact 1 open: a release after a few frames */
            if (++fm1_in.ks_rel[k] < SMK_KEY_REL)
                continue;
            fm1_in.ks_rel[k] = 0;
            fm1_in.ks_stab[k] = 0;
            if (st == 3u)
                smk__key_event(k, 0);
            continue;
        }
        fm1_in.ks_rel[k] = 0;
        if (st == 0u)
            fm1_in.ks_t1[k] = now;                        /* contact 1 made (or both in one frame) */
        if (s == 3u && st != 3u) {                        /* contact 2 made: the note, timed from contact 1 */
            uint32_t T = 10u + (now - fm1_in.ks_t1[k]) / (100u * FM1_TICKS_PER_US);   /* stock 0.1 ms frames */
            uint32_t x = T <= 0x3FEu ? 0x3FFu - T : 1u;
            smk__key_event(k, smk_vel7(smk_curve(smk_trim_key[k], x)));
        }
        if (s == 1u && st == 3u)                          /* 3 -> 1: still down */
            continue;
        fm1_in.ks_stab[k] = (uint8_t)s;
    }
}

static void smk__buttons(void)
{
    uint32_t i;
    for (i = 0; i < FM1_NBTN; i++) {
        uint32_t closed = smk__closed(SMK_BTNC[i]), bit = 1u << i, on = (fm1_in.buttons & bit) != 0u;
        volatile uint8_t *c = &fm1_in.cnt[i];
        if (fm1_remote_btn & bit)
            closed = 1;                                /* (2.7) held over MIDI */
        if (closed == on) {
            *c = 0;
            continue;
        }
        if (++*c < (on ? SMK_DEB_RELEASE : SMK_DEB_PRESS))
            continue;
        *c = 0;
        fm1_in.buttons ^= bit;
        if (!on)
            fm1_in.pressed |= bit;
        else
            fm1_in.released |= bit;
    }
}

static void smk__encoders(void)                    /* stock decoder: 3-state window, 4 counts a cycle */
{
    uint32_t e;
    for (e = 0; e < FM1_NENC; e++) {
        uint32_t cur = smk__closed(SMK_ENCC[e][0]) | smk__closed(SMK_ENCC[e][1]) << 1, h;
        if (fm1_in.enc_last[e] == 0xFF) {           /* first frame */
            fm1_in.enc_last[e] = (uint8_t)cur;
            fm1_in.enc_hist[e] = (uint8_t)(cur * 0x15u);
            continue;
        }
        if (cur != fm1_in.enc_last[e]) {            /* must hold for two frames */
            fm1_in.enc_last[e] = (uint8_t)cur;
            continue;
        }
        if (cur == (fm1_in.enc_hist[e] & 3u))
            continue;
        h = ((uint32_t)fm1_in.enc_hist[e] << 2 | cur) & 0x3Fu;
        fm1_in.enc_hist[e] = (uint8_t)h;
        if (h == 0x07u || h == 0x1Eu || h == 0x21u || h == 0x38u)
            fm1_in.enc_cnt[e]--;                     /* A leads */
        else if (h == 0x0Bu || h == 0x12u || h == 0x2Du || h == 0x34u)
            fm1_in.enc_cnt[e]++;                     /* B leads */
        if (fm1_in.enc_cnt[e] >= SMK_ENC_DIV || fm1_in.enc_cnt[e] <= -SMK_ENC_DIV) {   /* one step a detent */
            int32_t s = fm1_in.enc_cnt[e] / SMK_ENC_DIV;
            fm1_in.enc_steps[e] = (int16_t)(fm1_in.enc_steps[e] + s);
            fm1_in.enc_cnt[e] = (int16_t)(fm1_in.enc_cnt[e] - s * SMK_ENC_DIV);
        }
    }
}

static void smk__leds(void)                        /* the next frame shows the other group */
{
    uint32_t g, i, w[2] = {0xFFFFu, 0xFFFFu};
    for (i = 0; i < SMK_NLED; i++)
        if (fm1_led[i])
            w[SMK_LEDC[i] >> 4] &= ~(1u << (SMK_LEDC[i] & 15u));
    smk_ledw[0] = 0xFFFF0000u | w[0] | 0x38u;       /* (bits 3..5: the mux address, ANDed in) */
    smk_ledw[1] = 0xFFFF0000u | w[1] | 0x38u;
    g = smk_grp ^ 1u;
    smk_grp = (uint8_t)g;
}

static void fm1__frame(void)
{
    uint32_t now = fm1_ticks();
    smk__keys(now);
    smk__buttons();
    smk__encoders();
    smk__leds();
    fm1_in.frames++;
}

/* ---------------------------------------------------------------- analog --- */
#define SMK_PAD_ON 24u            /* above the baseline: a hit starts */
#define SMK_PAD_OFF 12u           /* below base + this: released */
#define SMK_PAD_PEAKN 3u          /* samples (1.2 ms apart) for the peak */
/* The mask after a hit. A piezo pad rings: a hard tap's lobes cross the release level again and again,
 * so a release on two low samples followed by the next lobe was a second note (the double trigger).
 * The level (the ring, or the fingers on the pad) is followed window by window (its largest sample),
 * and a pad is masked until a whole window is quiet. Held, only a sharp rise over the level is another
 * hit (a tap, not a squeeze); let go, a window that clears the ring by three eighths is. A steady level
 * never clears its own envelope. The first hit's latency is untouched. */
#define SMK_PAD_WIN 10u           /* samples a window lasts (~12 ms) */
#define SMK_PAD_RETRIG 8u          /* a re-attack clears the level by this, and a share of it */
#define SMK_PAD_EDECAY 7u          /* the envelope between windows: ~0.8 % a sample */
#define SMK_PAD_JUMP 48u           /* a held pad: a tap raises the signal this much in four samples; a
                                   * squeeze raises it a little at a time, however far it goes */
#define SMK_PAD_CFALL 6u           /* a candidate that stays up this long is a squeeze, dropped */

static void smk__padq(uint32_t pad, uint32_t vel)     /* a pad hit (vel) or release (0): its white key */
{
    int32_t n0 = smk_pad_piano ? SMK_PIANO_NOTE[pad] : (int32_t)SMK_WHITE_NOTE[smk_pad_grid ? pad : SMK_WHITE_OF_PAD(pad)];
    uint32_t n, bit;
    if (vel) {
        if (smk_pad_daw) {                            /* DAW mode: the pad itself */
            smk_pad_note[pad] = (uint8_t)(SMK_EXT_DAW + pad);
            smk__extq(SMK_EXT_DAW + pad, vel);
            return;
        }
        if ((smk_pad_pick >> pad) & 1u) {
            smk_pick_hits |= (uint16_t)(1u << pad);
            return;
        }
        if ((smk_pad_drums || smk_pad_steps) && !smk_pad_piano && !smk_pad_grid) {   /* DRUM KIT / STEPS: no note key */
            n = smk_pad_steps ? SMK_EXT_STEP + pad : SMK_EXT_PAD + SMK_WHITE_OF_PAD(pad);
            smk_pad_note[pad] = (uint8_t)n;
            smk__extq(n, vel);
            return;
        }
        if (n0 < 0)
            return;                                   /* (a gap of the piano layout) */
        smk_pad_note[pad] = (uint8_t)(n0 + 1);
    } else {
        if (!smk_pad_note[pad])
            return;
        if (smk_pad_note[pad] & SMK_EXT_PAD) {         /* (DRUM KIT / STEPS / DAW: its release goes there too, whatever now) */
            smk__extq(smk_pad_note[pad], 0);
            smk_pad_note[pad] = 0;
            return;
        }
        n0 = smk_pad_note[pad] - 1;                    /* the key it pressed, whatever the layout is now */
        smk_pad_note[pad] = 0;
    }
    n = (uint32_t)n0;
    bit = 1u << n;
    if (vel) {
        fm1_in.key_vel[SMK_KEY_F3 + n] = (uint8_t)vel;
        fm1_in.pnotes |= bit;
        fm1_in.notes_pressed |= bit;
    } else {
        fm1_in.pnotes &= ~bit;
    }
    fm1_in.notes = fm1_in.knotes | fm1_in.pnotes;
}

static void smk__padhit(uint32_t p, uint32_t pk)     /* a hit over the mask: end the held note, start this one */
{
    if (fm1_in.pad_st[p] == 0x80u)
        smk__padq(p, 0);
    fm1_in.pad_st[p] = 0x80;
    fm1_in.pad_cand[p] = 0;                             /* the rise is played now */
    fm1_in.pad_env[p] = 0xFFFFu;                        /* its own first window */
    fm1_in.pad_low[p] = 0;
    smk__padq(p, smk_vel7(smk_curve(smk_trim_pad[p], pk)));
}

static void smk__pad(uint32_t p, uint32_t raw)
{
    uint32_t base = fm1_in.pad_base[p], st = fm1_in.pad_st[p];
    fm1_in.pad_raw[p] = (uint16_t)raw;
    if (st == 0u) {
        if (raw > base + SMK_PAD_ON) {
            fm1_in.pad_st[p] = 1;
            fm1_in.pad_peak[p] = (uint16_t)raw;
        } else if (base > raw) {
            fm1_in.pad_base[p] = (uint16_t)(base - 1u);     /* the baseline follows (stock) */
        } else if (base < smk_trim_pad[p][0]) {
            fm1_in.pad_base[p] = (uint16_t)(base + 2u);
        }
        return;
    }
    if (st < 0x80u) {                                       /* the peak of the first samples */
        if (raw > fm1_in.pad_peak[p])
            fm1_in.pad_peak[p] = (uint16_t)raw;
        if (++st < SMK_PAD_PEAKN) {
            fm1_in.pad_st[p] = (uint8_t)st;
            return;
        }
        fm1_in.pad_st[p] = 0x80;
        fm1_in.pad_low[p] = 0;
        fm1_in.pad_env[p] = 0xFFFFu;                   /* its first window starts the envelope */
        fm1_in.pad_wmax[p] = 0;
        fm1_in.pad_wcnt[p] = 0;
        smk__padq(p, smk_vel7(smk_curve(smk_trim_pad[p], fm1_in.pad_peak[p])));
        return;
    }
    {   /* on (0x80) or let go with the mask still on (0x81) */
        uint32_t v = raw > base ? raw - base : 0u, m, e, j, o = fm1_in.pad_h[p][fm1_in.pad_hidx[p]];
        fm1_in.pad_h[p][fm1_in.pad_hidx[p]] = (uint16_t)v;
        fm1_in.pad_hidx[p] = (uint8_t)((fm1_in.pad_hidx[p] + 1u) & 3u);
        j = v > o ? v - o : 0u;                             /* the rise over four samples: noise and a
                                                            * squeeze stay small, a tap is a step */
        if (j >= SMK_PAD_JUMP)
            fm1_in.pad_jump[p] = 1;                         /* a tap, not a squeeze, in this window */
        if (st == 0x80u && fm1_in.pad_cand[p]) {            /* a sharp rise, seen before it is a hit */
            uint32_t c = fm1_in.pad_cand[p];
            if (v > c) {                                   /* still rising: a squeeze looks like this */
                fm1_in.pad_cand[p] = (uint16_t)v;
                fm1_in.pad_ccnt[p] = 0;
            } else if (v + v < c) {                         /* fallen to half: a tap, play it */
                fm1_in.pad_cand[p] = 0;
                if (st == 0x80u)
                    smk__padhit(p, c + base > 1023u ? 1023u : c + base);
            } else if (++fm1_in.pad_ccnt[p] >= SMK_PAD_CFALL) {
                fm1_in.pad_cand[p] = 0;                     /* stayed up: a squeeze */
            }
        }
        if (st == 0x80u && !fm1_in.pad_cand[p] && j >= SMK_PAD_JUMP &&
            v > (uint32_t)fm1_in.pad_env[p] + fm1_in.pad_env[p] / 4u + SMK_PAD_RETRIG) {
            fm1_in.pad_cand[p] = (uint16_t)v;               /* held: a sharp rise over the level */
            fm1_in.pad_ccnt[p] = 0;
        }
        if (v > fm1_in.pad_wmax[p])
            fm1_in.pad_wmax[p] = (uint16_t)v;
        if (++fm1_in.pad_wcnt[p] >= SMK_PAD_WIN) {
            m = fm1_in.pad_wmax[p];
            e = fm1_in.pad_env[p];
            fm1_in.pad_wcnt[p] = 0;
            fm1_in.pad_wmax[p] = 0;
            if (e == 0xFFFFu) {                             /* the hit's first window: the level's start */
                e = m;
            } else if (st == 0x81u && fm1_in.pad_jump[p] && m > e + e * 3u / 8u + SMK_PAD_RETRIG) {
                /* let go, and fresh energy over the ring, sharp: a new hit */
                fm1_in.pad_jump[p] = 0;
                smk__padhit(p, m + base > 1023u ? 1023u : m + base);
                return;
            } else {
                e = m;                                     /* the level now: the ring, or the fingers */
            }
            fm1_in.pad_jump[p] = 0;
            fm1_in.pad_env[p] = (uint16_t)(e - (e >> SMK_PAD_EDECAY));
            if (st == 0x81u && m < SMK_PAD_OFF)
                fm1_in.pad_st[p] = 0;                       /* a quiet window: the ring is gone, ready */
        }
        if (st == 0x80u)
            fm1_in.pad_press[p] = (uint8_t)(raw <= 0x200u ? raw >> 4 : (raw - 0x200u) / 4u + 32u > 127u ? 127u
                                                                             : (raw - 0x200u) / 4u + 32u);
        if (raw < base + SMK_PAD_OFF) {
            if (++fm1_in.pad_low[p] >= 2u) {
                fm1_in.pad_low[p] = 0;
                if (st == 0x80u) {
                    fm1_in.pad_st[p] = 0x81;
                    fm1_in.pad_press[p] = 0;
                    smk__padq(p, 0);                   /* the note ends now; the mask outlasts the ring */
                }
            }
        } else {
            fm1_in.pad_low[p] = 0;
        }
    }
}

static void smk__analog(uint32_t slot, uint32_t raw)
{
    uint32_t a = smk__slot_addr(slot), ch = slot % 3u;
    if (slot >= SMK_SLOT_BATT) {
        fm1_in.batt = (uint16_t)raw;
    } else if (ch == 0u) {
        smk__pad(SMK_PADMUX[a], raw);
    } else if (ch == 1u) {
        smk__pad(SMK_PADMUX[a] + 8u, raw);
    } else if (a < 4u) {
        uint32_t f = SMK_FADMUX[a], h0 = fm1_in.fad_hist[f][0], h1 = fm1_in.fad_hist[f][1], m, v;
        int32_t acc = fm1_in.fad_acc[f];
        fm1_in.fad_raw[f] = (uint16_t)raw;
        fm1_in.fad_hist[f][1] = (uint16_t)h0;
        fm1_in.fad_hist[f][0] = (uint16_t)raw;
        m = raw > h0 ? (h0 > h1 ? h0 : raw > h1 ? h1 : raw) : (raw > h1 ? raw : h0 > h1 ? h1 : h0);   /* median */
        acc += ((int32_t)m * 16 - acc) / 4;                  /* x16 IIR (signed: it falls as well as rises) */
        fm1_in.fad_acc[f] = (uint16_t)acc;
        v = (uint32_t)acc / 16u / 8u;
        if (v > 127u)
            v = 127u;
        if (v > fm1_in.fader[f] + 1u || v + 1u < fm1_in.fader[f] || (v != fm1_in.fader[f] && (v == 0u || v == 127u)))
            fm1_in.fader[f] = (uint8_t)v;                    /* +-1 dead band, the ends reachable */
    } else if (a < 6u) {
        fm1_in.wheel[a - 4u] = (uint16_t)(fm1_in.wheel[a - 4u] + ((int32_t)raw - fm1_in.wheel[a - 4u]) / 4);
    } else if (a == 6u) {
        fm1_in.pedal = (uint16_t)raw;
    } else {
        fm1_in.batt1st = (uint16_t)raw;
    }
}

FM1_INLINE void smk__adc_start(uint32_t ch)
{
    SMK_ADC_CON = 0;
    if (SMK_WLA_CON0 & (1u << 14))
        SMK_WLA_CON0 &= ~(1u << 14);
    /* the stock SMK timing (0x407D without IE): start delay 4 x 8 ADC clocks, divider 0b101; done in ~40 us,
     * well inside a tick. (The FM-1's 0xF04E, delay 15 x 8 at /96, takes ~200 us: it never finished in time.)
     * IE (bit 5): the SARADC interrupt chains the pair (smk__adc_irq). */
    SMK_ADC_CON = 0x402Du | ((ch & 0xFu) << 8);
    SMK_ADC_CON |= 0x10u;
    SMK_ADC_CON |= 0x40u;
}

/* ------------------------------------------ analog: the tick and the SARADC IRQ --- */
/* Twelve ticks a cycle: eight mux addresses (the A pad, then its B pad chained from the
 * interrupt) and four mux C inputs (faders, wheels, pedal, battery, cycled: each every
 * 2.4 ms, its old rate). Each pad every 1.2 ms. The battery's first reading is followed by
 * another on the same channel, the one kept (SMK_SLOT_BATT: the sample capacitor came from
 * a pad on another channel). */
#define SMK_SCAN_TICKS 12u

static uint32_t smk__scan_slot(uint32_t scan)   /* the slot this tick converts */
{
    uint32_t t = scan % SMK_SCAN_TICKS;
    return t < 8u ? t * 3u : (((scan / SMK_SCAN_TICKS) * 4u + t - 8u) & 7u) * 3u + 2u;
}

static void smk__adc_go(uint32_t slot)          /* start it; its pair follows in the IRQ */
{
    smk_adc_slot = (uint8_t)slot;
    smk_adc_gen = (uint8_t)smk_scan;            /* the tick: the pair must stay in it (the address) */
    smk_adc_pair = (uint8_t)(slot % 3u == 0u || slot == SMK_SLOT_BATT - 1u);
    smk__adc_start(slot % 3u == 0u ? SMK_ADC_PADA : slot % 3u == 1u ? SMK_ADC_PADB : SMK_ADC_MUXC);
}

/* the SARADC interrupt (main.c fm1_saradc_irq, hal/fm1_isr.S isr_saradc): the result, then the
 * pair (the B pad of the same address, the battery again) while the tick has not moved on */
static void smk__adc_irq(void)
{
    uint32_t s = smk_adc_slot;
    if (s == 0xFFu) {                                /* no conversion of ours: a stale request, drop it */
        SMK_ADC_CON = 0x40u;
        SMK_ADC_CON = 0;
        return;
    }
    if (!(SMK_ADC_CON & 0x80u)) {
        fm1_in.adc_miss++;
        return;
    }
    fm1_in.adc_ok++;
    smk__analog(s, SMK_ADC_RES & 0x3FFu);
    SMK_ADC_CON = 0x40u;
    SMK_ADC_CON = 0;
    if (smk_adc_pair && (uint8_t)smk_scan == smk_adc_gen) {
        smk_adc_pair = 0;
        s = s == SMK_SLOT_BATT - 1u ? SMK_SLOT_BATT : s + 1u;
        smk_adc_slot = (uint8_t)s;
        smk__adc_start(s == SMK_SLOT_BATT ? SMK_ADC_MUXC : SMK_ADC_PADB);
    } else {
        smk_adc_pair = 0;
        smk_adc_slot = 0xFFu;
    }
}

/* ------------------------------------------------------------------- tick --- */
/* one column per call, from the 10 kHz timer ISR (the stock ISR's order, see top) */
static void fm1_input_tick(void)
{
    uint32_t col = smk_col, next, slot = smk__scan_slot(smk_scan);
    fm1_in.raw[col] = (uint8_t)smk__rows();
    if (col == 0u)                                           /* a new frame: its LED group */
        smk__common(smk_grp);
    smk__latch();                                            /* the word shifted last tick */
    next = (col + 1u) & 15u;
    smk_col = (uint8_t)next;
    smk_scan++;
    if (smk_adc_slot == 0xFFu)                                /* the ADC is free: this tick's slot */
        smk__adc_go(slot);                                   /* (its address was latched now; the
                                                              * generation is the tick after this) */
    /* the mux address for the slot after this one goes out with the next word */
    smk_muxw = 0xFFFFFFC7u | smk__slot_addr(smk__scan_slot(smk_scan)) << 3;
    if (next == 0u)
        fm1__frame();                                        /* (before the shift: column 0 carries the new LED group) */
    smk__shift(next);
}

/* one full frame, polled (recovery screen, power-on); calls FM1_INPUT_IDLE() while it waits */
static void fm1_input_scan(void)
{
    uint32_t i;
    for (i = 0; i < FM1_NCOL; i++) {
        uint32_t t0 = fm1_ticks();
        fm1_input_tick();
        while ((uint32_t)(fm1_ticks() - t0) < 100u * FM1_TICKS_PER_US)
            FM1_INPUT_IDLE();
    }
}

/* ------------------------------------------------------- main-loop API --- */
static inline uint32_t fm1__lock(void)
{
    __asm__ volatile("cli" ::: "memory");
    return 0;
}
static inline void fm1__unlock(uint32_t v)
{
    (void)v;
    __asm__ volatile("csync\n\tsti" ::: "memory");
}

static int32_t fm1_enc_take(uint32_t e)
{
    uint32_t k = fm1__lock();
    int32_t s = fm1_in.enc_steps[e];
    fm1_in.enc_steps[e] = 0;
    fm1__unlock(k);
    return s;
}

static uint32_t fm1_input_edges(uint32_t *released)
{
    uint32_t k = fm1__lock();
    uint32_t p = fm1_in.pressed;
    if (released)
        *released = fm1_in.released;
    fm1_in.pressed = fm1_in.released = 0;
    fm1__unlock(k);
    return p;
}

static uint32_t fm1_input_note_edges(void)
{
    uint32_t k = fm1__lock();
    uint32_t p = fm1_in.notes_pressed;
    fm1_in.notes_pressed = 0;
    fm1__unlock(k);
    return p;
}

static uint32_t smk_pick_take(void)             /* the pads hit for the picker since the last call */
{
    uint32_t k = fm1__lock(), h = smk_pick_hits;
    smk_pick_hits = 0;
    fm1__unlock(k);
    return h;
}

/* the next outer-key event (keybed key << 8 | velocity, 0 = release), -1 if none */
static int32_t smk_extkey_take(void)
{
    int32_t v = -1;
    if (smk_extq_r != smk_extq_w) {
        v = smk_extq[smk_extq_r];
        smk_extq_r = (uint8_t)((smk_extq_r + 1u) % SMK_EXTQ);
    }
    return v;
}

/* LED of button id (0..17); note keys have no LED on the SMK (the pads show the step grid) */
static void fm1_led_key(uint32_t id, int on)
{
    if (id < SMK_NLED)
        fm1_led[id] = (uint8_t)(on != 0);
}

/* fm1_adc.h stand-ins for main.c: the battery comes from mux C; the FM-1's MASTER pot is a knob here, as a
 * virtual pot (0..1023, 24 a detent; starts at 724: SLOOP's master_q12 2048, as before) */
enum { FM1_ADC_BATT = 3, FM1_ADC_MASTER = 4 };
#define SMK_ENC_MASTER 0u          /* K1, where the FM-1 has its MASTER pot (top left) */
static int32_t smk_master = 724;
static uint8_t smk_master_enc = SMK_ENC_MASTER;   /* the knob that turns it (panel.c knob_layout_apply: K1, or K5) */
static int8_t smk_master_dir = 1;
static uint8_t smk_master_hold;    /* DAW mode: the knob sends MIDI, the volume stays (ui_daw.c reads every knob) */
static void fm1_adc_init(void) {}
static int32_t fm1_enc_take(uint32_t e);
static int32_t fm1_adc_read(uint32_t ch)
{
    if (ch == FM1_ADC_BATT)
        return fm1_in.batt ? (int32_t)fm1_in.batt : -1;
    if (ch == FM1_ADC_MASTER) {
        if (smk_master_hold)
            return smk_master;
        smk_master += fm1_enc_take(smk_master_enc % FM1_NENC) * smk_master_dir * 24;
        smk_master = smk_master < 0 ? 0 : smk_master > 1023 ? 1023 : smk_master;
        return smk_master;
    }
    return -1;
}
