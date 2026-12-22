/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Correct after combining (ant4/hook/s2/s2_ofdm_refine.h): made-up combined symbols that are off by a known size and phase.
 * cc -std=gnu11 -O1 -fsanitize=address,undefined -o t test/refine_test.c -lm && ./t */
#include <assert.h>
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ant4/hook/s2/s2_usb_proto.h"
#include "../ant4/hook/s2/s2_ofdm_refine.h"

typedef float complex cf;
static unsigned long long rs = 88172645463325252ull;
static unsigned rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (unsigned)(rs >> 20); }
static float uni(void) { return (float)(rnd() & 0xffff) / 65536.0f; }
static float gau(void) { return sqrtf(-2.0f * logf(uni() + 1e-6f)) * cosf(6.2831853f * uni()); }

static struct s2_ofdm_demod d;
static struct s2_ofdm_refine r;
static uint32_t full[148], fast[4][64], post[68], z[4][96], fix[60];
static uint8_t post_half[40];
static int16_t fft[4][2048];            /* the combined symbols, all bins */
static float c[4], dg[4], noise, comb = 1.0f, swing;
static int good[4];
static uint8_t ph[4];

static cf off(int k, int wild)          /* what the weights left: size and phase over the carriers */
{
    if (!wild) return 1.0f;
    return (1.0f + 0.3f * cosf(0.011f * (float)k + swing)) * cexpf(I * (0.7f * sinf(0.008f * (float)k + 2.0f * swing)));
}

static int bank(int b, int wild)
{
    const int16_t *p[4];
    for (int f = 0; f < 4; f++) {
        c[f]  = 6.2831853f * uni() - 3.1415927f;
        dg[f] = 0.002f * (uni() - 0.5f);
        ph[f] = (uint8_t)((4 - ((4 * b + f) & 3)) & 3);
        good[f] = 1;
        const float s[2] = { (rnd() & 1) ? 1.0f : -1.0f, (rnd() & 1) ? 1.0f : -1.0f };
        memset(fft[f], 0, sizeof fft[f]);
        for (int k = -444; k <= 444; k++) {
            float re = ((rnd() & 1) ? 1.0f : -1.0f) * ((rnd() & 1) ? 0.3488f : 0.6977f), im = ((rnd() & 1) ? 1.0f : -1.0f) * ((rnd() & 1) ? 0.3488f : 0.6977f);
            if ((k + 444) % 8 == 0 && ((k + 444) / 8 & 3) == ph[f]) { re = (rnd() & 1) ? comb : -comb; im = 0.0f; }
            for (int i = 0; i < 24; i++) if (k_s2_ofdm_pilots[i] == k) { re = k_s2_ofdm_pilot_signs[i]; im = 0.0f; }
            if (k >= -8 && k <= 3) re = im = 0.0f;
            cf v = 1250.0f * (re + I * im) * off(k, wild) * s[k >= 0] * cexpf(I * (c[f] + dg[f] * (float)k));
            v += noise * 1250.0f * (gau() + I * gau()) * 0.7071f;
            const int at = (k + 1 + d.sh) & 1023;
            fft[f][2 * at]     = (int16_t)lrintf(crealf(v));
            fft[f][2 * at + 1] = (int16_t)lrintf(cimagf(v));
        }
        s2_ofdm_gather_emu(fft[f], (int16_t *)(void *)z[f], post, 68);
        s2_ofdm_gather_emu(fft[f], (int16_t *)(void *)(z[f] + 68), fast[ph[f]] + 36, 28);
        p[f] = (const int16_t *)(const void *)z[f];
    }
    return s2_ofdm_refine_bank(&r, 4, p, c, dg, good, ph, fix);
}

/* Error in dB of what is left over the cells, against the mean: before and after the factors */
static float left(int wild, int after)
{
    cf m = 0;
    float e = 0.0f;
    static cf q[889];
    for (int k = -444; k <= 444; k++) {
        const uint32_t w = fix[s2_refine_step((uint32_t)(k + 1 + d.sh) & 1023u)];
        const cf g = ((float)(int16_t)w + I * (float)((int32_t)w >> 16)) / 16384.0f;
        m += q[k + 444] = off(k, wild) * (after ? conjf(g) : 1.0f);
    }
    m /= 889.0f;
    for (int k = 0; k < 889; k++) e += crealf((q[k] - m) * conjf(q[k] - m));
    return 10.0f * log10f(e / 889.0f / crealf(m * conjf(m)) + 1e-9f);
}

static void begin(int sh)
{
    s2_ofdm_demod_init(&d, 4);
    d.sh = sh;
    d.track = S2_DEMOD_TRACK_FOLLOW;
    d.level = d.slip = 1u;
    d.bpwr_ref = 0.01f;
    s2_ofdm_demod_build_gather_tables(&d, full, fast, post, post_half);
    s2_ofdm_refine_init(&r, sh, post);
}

/* s2_ofdm_refine_prep against the two functions it stands for */
static double ax_sum, ax_n;
static void same(void)
{
    for (int f = 0; f < 4; f++) {
        struct s2_ofdm_demod e = d;
        struct s2_ofdm_sym_pkt a, b;
        struct s2_ofdm_rot_slice_params p, q;
        uint32_t to[68];
        memset(&a, 0, sizeof a); memset(&b, 0, sizeof b); memset(&p, 0, sizeof p); memset(&q, 0, sizeof q);
        const int16_t *v = (const int16_t *)(const void *)z[f];
        s2_ofdm_refine_post(&r, v, fix, to);
        s2_ofdm_demod_prep_slice_dg(&e, (const int16_t *)(const void *)to, post_half, c[f], dg[f], 1, ph[f], 0.5f, 77u, &a, &p);
        assert(s2_ofdm_refine_prep(&r, &d, (uint32_t)f, v, fix, ph[f], 0.5f, 77u, &b, &q));
        assert(abs(p.thr_i32 - q.thr_i32) <= 1 + p.thr_i32 / 100 && p.base_f == q.base_f);
        const uint32_t x[3] = { p.rot_hi_u32, p.rot_lo_u32, p.drot_32_u32 }, y[3] = { q.rot_hi_u32, q.rot_lo_u32, q.drot_32_u32 };
        for (int i = 0; i < 3; i++) assert(abs((int16_t)x[i] - (int16_t)y[i]) <= 1 && abs(((int32_t)x[i] >> 16) - ((int32_t)y[i] >> 16)) <= 1);
        assert(a.magic == b.magic && a.ph == b.ph && a.flags == b.flags && a.sym_idx == b.sym_idx);
        /* inner_q15: the share on the axes as -32767..32767 since 67d9f44, a point is 2 * 32767 / 40. Half of the 16-QAM points lie
         * 4 degrees from the test's line (18.4 of 22.5), so the small differences of the turn move some across: 8 points
         * apart at most, and 1.5 on average (main) */
        const int ax = abs((int)(int16_t)a.inner_q15 - (int)(int16_t)b.inner_q15);
        ax_sum += ax; ax_n++;
        assert(ax <= 8 * 2 * 32767 / 40 + 1 && (a.flags & S2_OFDM_SYM_FLAG_AXES) && (b.flags & S2_OFDM_SYM_FLAG_AXES) && abs((int)a.evm_q15 - (int)b.evm_q15) < 100 + a.evm_q15 / 8);
        assert(fabsf(a.band_pwr - b.band_pwr) < 0.03f * a.band_pwr);
        for (int i = 0; i < 6; i++) assert(abs(a.dl_iq[i] - b.dl_iq[i]) < 150);
        assert(fabsf(e.pow_avg - d.pow_avg) < 0.03f * e.pow_avg && e.level_n == d.level_n && e.need_lock_flag == d.need_lock_flag);
    }
}

int main(void)
{
    /* off by up to 30 % and 40 degrees, differently from bank to bank; scattered pilots as large as the others, or 4/3 */
    for (int big = 0; big < 2; big++) for (int sh = -6; sh <= 6; sh += 3) {
        begin(sh);
        comb = big ? 4.0f / 3.0f : 1.0f;
        noise = 0.05f;
        float before = 0.0f, after = 0.0f;
        for (int b = 0; b < 200; b++) {
            swing = 0.1f * (float)b;
            assert(bank(b, 1));
            same();
            if (b >= 20) { before += left(1, 0); after += left(1, 1); }
        }
        if (sh == 0) printf("scattered %.2f: off by %.1f dB, then %.1f dB, share used %.3f, size told %.3f\n", comb, before / 180, after / 180, r.used, r.comb);
        assert(before / 180 > -9.0f && after / 180 < -24.0f && r.used > 0.95f && fabsf(r.comb / comb - 1.0f) < 0.04f);
    }
    comb = 1.0f;
    /* nothing is off: the pilots' noise must not get into the cells. 10 dB, then 25 dB */
    for (int i = 0; i < 2; i++) {
        begin(-1);
        noise = i ? 0.056f : 0.316f;
        float after = 0.0f, used = 0.0f;
        for (int b = 0; b < 2000; b++) {
            assert(bank(b, 0));
            if (b % 50 == 0) same();
            if (b >= 100) { after += powf(10.0f, 0.1f * left(0, 1)); used += r.used; }
        }
        after = 10.0f * log10f(after / 1900.0f);
        printf("noise %.0f dB, nothing off: adds %.1f dB, share used %.2f\n", 20.0f * log10f(noise), after, used / 1900.0f);
        assert(after < 20.0f * log10f(noise) - 14.0f && used / 1900.0f < 0.25f);
    }
    /* symbols without a lock, symbols whose scattered pilots are not known, banks cut short */
    noise = 0.05f;
    for (int b = 0; b < 400; b++) {
        swing = 0.1f;
        bank(b, 1);
        const int16_t *p[4];
        for (int f = 0; f < 4; f++) {
            p[f] = (const int16_t *)(const void *)z[f];
            good[f] = rnd() % 4 != 0;
            if (rnd() % 4 == 0) ph[f] = 0xff;
        }
        const uint32_t n = 1 + rnd() % 4;
        int have = 0;
        for (uint32_t f = 0; f < n; f++) have += good[f];
        assert(s2_ofdm_refine_bank(&r, n, p, c, dg, good, ph, fix) == (have >= 2));
        if (have < 2) for (int i = 0; i < 60; i++) assert(fix[i] == S2_REFINE_NONE);
        else assert(left(1, 1) < -13.0f);
    }
    /* any shift the search can give, then anything at all in the samples: nothing undefined, no factor over 1 */
    for (int sh = -40; sh <= 40; sh++) { begin(sh); for (int b = 0; b < 4; b++) bank(b, 1); }
    begin(0);
    for (int i = 0; i < 3000; i++) {
        const int16_t *p[4];
        for (int f = 0; f < 4; f++) {
            p[f] = (const int16_t *)(const void *)z[f];
            good[f] = 1;
            ph[f] = (uint8_t)(rnd() % 4);
            for (int k = 0; k < 96; k++) z[f][k] = (i % 4 == 0) ? 0x80008000u : (i % 4 == 1) ? 0u : (i % 4 == 2) ? rnd() * 2654435761u : 0x80007fffu;
            c[f] = 20.0f * (uni() - 0.5f);
            dg[f] = 2.0f * (uni() - 0.5f);
        }
        s2_ofdm_refine_bank(&r, 4, p, c, dg, good, ph, fix);
        for (int k = 0; k < 60; k++) {
            const float re = (int16_t)fix[k], im = (int32_t)fix[k] >> 16;
            assert(re * re + im * im < 32767.0f * 32767.0f);
        }
        for (uint32_t f = 0; f < 4; f++) {
            struct s2_ofdm_sym_pkt a;
            struct s2_ofdm_rot_slice_params q;
            (void)s2_ofdm_refine_prep(&r, &d, f, p[f], fix, 0, 0.5f, 1u, &a, &q);
        }
    }
    assert(r.found == r.found && r.noise == r.noise);
    printf("axes apart: %.2f points on average\n", ax_sum / ax_n / (2.0 * 32767.0 / 40.0));
    assert(ax_sum / ax_n <= 1.5 * 2 * 32767 / 40);
    puts("refine_test: ok");
    return 0;
}
