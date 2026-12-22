/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Where the receiver's own DC (the spur that spoils the carriers next to the DC hole at +45 dB) lands for an LO offset of
 * DSP 4 antennas: the view's CONFIGURE argument, our L1C's NCO step (ant4/hook/l1c_ofdm.c), the AP's DC bin from that
 * step (s2_auto_nco_read_hz, s2_dc_q8 in ant4/hook/ap_ofdm.c), the AP's DC exclusion (s2_demod_dc_near) and the CP's
 * comb fill (s2_cp_dc_comb), and the distance to the nearest data carrier of the transmitter (OFDM_DATA_CELL).
 * cc -std=gnu11 -Wall -Wextra -Iview -o t test/lo_offset_test.c view/ofdm_tables.c -lm && ./t */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "../ant4/hook/s2/s2_l1c_amt_lite.h"
#include "../ant4/hook/s2/s2_cp_mrc.h"
#include "../view/ofdm_tables.h"
#include "../view/settings.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

#define ADC_CLOCK_HZ 247000000u
/* ant4/hook/l1c_ofdm.c nco_step, as it is there */
static uint32_t nco_step(int32_t offset_hz) {
    uint32_t remainder = (uint32_t)(offset_hz < 0 ? -offset_hz : offset_hz);
    uint32_t step = 0u;
    for (unsigned bit = 0u; bit < 32u; bit++) {
        remainder <<= 1;
        step <<= 1;
        if (remainder >= ADC_CLOCK_HZ) { remainder -= ADC_CLOCK_HZ; step |= 1u; }
    }
    step += remainder >= ADC_CLOCK_HZ / 2u;
    return offset_hz < 0 ? 0u - step : step;
}
/* ant4/hook/s2/s2_auto_fe.h s2_auto_nco_read_hz (AMT Lite) */
static int32_t nco_read_hz(uint32_t step, uint32_t f_adc) { return (int32_t)(((int64_t)(int32_t)step * (int64_t)f_adc) >> 32); }
/* ant4/hook/ap_ofdm.c s2_dc_q8 at 27 MS/s */
static int32_t dc_q8(int32_t nco_hz) {
    if (nco_hz >  2000000) nco_hz =  2000000;
    if (nco_hz < -2000000) nco_hz = -2000000;
    return (nco_hz * 1024) / (int32_t)(27000000u / 256u);
}

/* the transmitter's data carriers: K = j - 513 (view/ofdm_frontend.c CARRIER) */
static int is_data(int k) {
    const int j = k + 513;
    if (j < 0 || j >= OFDM_N) return 0;
    for (int ph = 0; ph < 4; ph++) if (OFDM_DATA_CELL[ph][j]) return 1;
    return 0;
}
/* the nearest data carrier above and below carrier k_dc */
static void nearest(double k_dc, double *up, double *down) {
    int k = (int)ceil(k_dc);
    while (!is_data(k)) k++;
    *up = k - k_dc;
    k = (int)floor(k_dc);
    while (!is_data(k)) k--;
    *down = k_dc - k;
}

/* the receiver's DC as carrier, for the LO offset, a frequency error cfo_hz the DSP NCO takes off, integer shift sh */
static double dc_carrier(int lo_khz, int32_t cfo_hz, int sh, int32_t *q8_out, float *cp_bin_out) {
    const uint32_t arg = s2_amt_lite_cfg_arg(0x0fu, lo_khz);
    const int32_t off = s2_amt_lite_cfg_lo_off(arg);
    const uint32_t center = 5806000u, lo = (uint32_t)((int32_t)center + off);
    const uint32_t step = nco_step(((int32_t)lo - (int32_t)center) * 1000);
    const int32_t nco_init = nco_read_hz(step, ADC_CLOCK_HZ);
    const int32_t fe_nco = nco_init - cfo_hz;                 /* s2_auto_fe.h: fe->nco_hz = fe->nco_init_hz - cfo_est */
    *q8_out = dc_q8(fe_nco);
    float f_dc = (float)fe_nco * (1024.0f / 27000000.0f);     /* cp_ofdm.c / ap_ofdm.c: k_dc = f_dc - 1 - sh */
    float k_dc = f_dc - 1.0f - (float)sh;
    *cp_bin_out = (fe_nco != 0) ? k_dc : 999.0f;
    return k_dc;
}

int main(void) {
    /* the argument: mask and offset come back as they went in, also below zero */
    const int offs[] = { 0, -105, 500, -500, 1, -1, 105 };
    for (size_t i = 0; i < sizeof offs / sizeof *offs; i++) {
        const uint32_t a = s2_amt_lite_cfg_arg(0x0fu, offs[i]);
        CHECK((a & 0xffffu) == 0x0fu && s2_amt_lite_cfg_lo_off(a) == offs[i]);
    }
    CHECK(s2_amt_lite_cfg_arg(0x0fu, 0) == 0x0fu);           /* offset 0: the argument as before */
    CHECK(s2_amt_lite_cfg_arg(0x03u, -105) == 0xff970003u);

    /* the NCO step brings the channel back to the middle: within 1 Hz */
    CHECK(abs(nco_read_hz(nco_step(-105000), ADC_CLOCK_HZ) + 105000) <= 1);
    CHECK(abs(nco_read_hz(nco_step(500000), ADC_CLOCK_HZ) - 500000) <= 1);
    CHECK(nco_step(0) == 0u);

    /* upstream's +500 kHz of before put the DC at carrier +18 (DEBUG_LOG of bb55fd9: "K = +19", in the data) */
    int32_t q8; float cpb;
    double k500 = dc_carrier(500, 0, 0, &q8, &cpb);
    CHECK(k500 > 17.5 && k500 < 18.5 && is_data(18));

    printf("LO offset -> receiver DC as carrier (sh 0), nearest data carrier above / below, over a frequency error of -13..+13 kHz\n");
    double worst0 = 1e9, worst105 = 1e9;
    for (int pass = 0; pass < 2; pass++) {
        const int lo = pass ? -105 : 0;
        double min_up = 1e9, min_down = 1e9, kmin = 1e9, kmax = -1e9;
        for (int32_t cfo = -13000; cfo <= 13000; cfo += 500) {
            const double k = dc_carrier(lo, cfo, 0, &q8, &cpb);
            double up, down;
            nearest(k, &up, &down);
            if (up < min_up) min_up = up;
            if (down < min_down) min_down = down;
            if (k < kmin) kmin = k;
            if (k > kmax) kmax = k;
            /* the AP takes the DC's own carriers out of the shift search and the noise: the carrier it is nearest */
            const int f = (int)lround(k + 1.0);               /* FFT bin: f = k + 1 + sh */
            int32_t dq = (int32_t)((((uint32_t)(f & 1023) << 8) - (uint32_t)q8) & 0x3ffffu);   /* s2_demod_dc_near */
            if (dq >= 0x20000) dq -= 0x40000;
            CHECK(dq > -384 && dq < 384);
            /* the CP fills no comb pilot of the data for it: none, or the one at -4 that is not sent anyway */
            const int n = s2_cp_dc_comb(cpb);
            CHECK(n == -1);
        }
        const double worst = min_up < min_down ? min_up : min_down;
        if (pass) worst105 = worst; else worst0 = worst;
        printf("  %+4d kHz: DC at carrier %+.2f..%+.2f, nearest data %.2f above, %.2f below, worst %.2f\n",
               lo, kmin, kmax, min_up, min_down, worst);
        CHECK(!is_data((int)floor(kmin)) && !is_data((int)ceil(kmax)));   /* in the hole */
    }
    /* about 4 carriers further from the data carrier above that it was nearest to, the worst side still further than before */
    CHECK(worst105 > worst0 + 1.0);
    double up0, down0, up1, down1;
    nearest(dc_carrier(0, 0, 0, &q8, &cpb), &up0, &down0);
    nearest(dc_carrier(-105, 0, 0, &q8, &cpb), &up1, &down1);
    CHECK(up1 - up0 > 3.9 && up1 - up0 < 4.1);

    /* with an integer shift of the transmitter's carriers the DC moves along: where it would land for sh -3..+3 */
    printf("integer shift sh: DC carrier at 0 kHz / %d kHz\n", -105);
    for (int sh = -3; sh <= 3; sh++) {
        const double a = dc_carrier(0, 0, sh, &q8, &cpb), b = dc_carrier(-105, 0, sh, &q8, &cpb);
        printf("  sh %+d: %+.2f%s / %+.2f%s\n", sh, a, is_data((int)lround(a)) ? " (data)" : "", b,
               is_data((int)lround(b)) ? " (data)" : "");
    }

    printf(fails ? "%d FAILED\n" : "lo_offset: ok\n", fails);
    return fails != 0;
}
