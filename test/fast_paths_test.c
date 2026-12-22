// SPDX-License-Identifier: AGPL-3.0-or-later
/* The fast ways through the picture's blocks, the stretch to 1920x1080 and the unpacking of IQ66 against the plain ones,
 * on random data: the same bytes. An aarch64 host:
 *   cc -O2 -ffast-math -std=gnu11 -Iview -Igen -o t test/fast_paths_test.c view/ofdm_blocks.c view/ofdm_tables.c view/upscale.c view/ofdm_resample.c -lm */
#include "ofdm_blocks.h"
#include "ofdm_resample.h"
#include "upscale.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint64_t seed = 88172645463325252ull;
static uint32_t rnd(void) { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; return (uint32_t)(seed >> 16); }

/* softening without one doubted cell goes the old way, value by value */
static int blocks(int rounds) {
    static uint8_t cells[90 * 66 + 16], y[2][8 * 1472], uv[2][4 * 1472];
    ofdm_hide_t h;
    if (ofdm_hide_init(&h) < 0) return -1;
    h.soft = 1;
    int bad = 0;
    for (int k = 0; k < rounds; k++) {
        const ofdm_mode_t *const m = OFDM_MODES[k % OFDM_NUM_MODES];
        const size_t rc = ofdm_mode_row_cells(m);
        ofdm_hide_mode(&h, m);
        for (size_t i = 0; i < sizeof cells; i++) cells[i] = (uint8_t)(rnd() & 15);
        if (k % 3 == 1) for (int u = 0; u < m->units; u++) memset(cells + (size_t)u * (rc / (size_t)m->units), (int)(rnd() & 15), rnd() % 20u);
        const size_t n = k % 7 == 6 ? rnd() % rc : rc;                   /* now and then a row cut short */
        for (int w = 0; w < 2; w++) ofdm_decode_row_nv12_hide(m, cells, n, 0, 0, y[w], uv[w], 1472, w ? &h : NULL);
        for (int l = 0; l < 8; l++) bad += memcmp(y[0] + l * 1472, y[1] + l * 1472, (size_t)m->units * 16u) != 0;
        for (int l = 0; l < 4; l++) bad += memcmp(uv[0] + l * 1472, uv[1] + l * 1472, (size_t)m->units * 16u) != 0;
    }
    ofdm_hide_free(&h);
    return bad;
}

static int stretch(void) {
    static uint8_t sy[8 * 1024], suv[4 * 1024], dy[17 * 2048], duv[9 * 2048];
    int bad = 0;
    for (int dh = 8; dh <= 16; dh += 4) {
        for (size_t i = 0; i < sizeof sy; i++) sy[i] = (uint8_t)rnd();
        for (size_t i = 0; i < sizeof suv; i++) suv[i] = (uint8_t)rnd();
        memset(dy, 7, sizeof dy); memset(duv, 7, sizeof duv);
        nv12_upscale(sy, suv, 1024, 960, 8, dy, duv, 2048, 1920, dh);
        for (int l = 0; l <= 16; l++) for (int x = 0; x < 2048; x++) {
            /* 2:3 (8 to 12 rows): the middle one of three is the mean of its two source rows */
            const int s0 = l / 3 * 2, mid = dh * 2 == 8 * 3 && l % 3 == 1;
            const int want = !(l < dh && x < 1920) ? 7 : mid ? (sy[s0 * 1024 + x / 2] + sy[(s0 + 1) * 1024 + x / 2] + 1) >> 1
                           : dh * 2 == 8 * 3 ? sy[(s0 + (l % 3 == 2)) * 1024 + x / 2] : sy[l * 8 / dh * 1024 + x / 2];
            bad += dy[l * 2048 + x] != want;
        }
        for (int l = 0; l <= 8; l++) for (int x = 0; x < 2048; x++)
            bad += duv[l * 2048 + x] != (l < dh / 2 && x < 1920 ? suv[l * 8 / dh * 1024 + x / 4 * 2 + (x & 1)] : 7);
    }
    return bad;
}

#if defined(__aarch64__)
static int unpack(int rounds) {
    static ofdm_cf16_t out[8300];
    int bad = 0;
    for (int k = 0; k < rounds; k++) {
        const size_t pairs = 4096u + 2u * (rnd() % 2048u);
        const unsigned shift = 1u + rnd() % 9u;
        uint8_t *const src = malloc(pairs / 2u * 3u);                    /* exactly as long as it is: reads past it are found */
        if (!src) return -1;
        for (size_t i = 0; i < pairs / 2u * 3u; i++) src[i] = (uint8_t)rnd();
        ofdm_resampler_t rs;
        if (ofdm_resampler_init(&rs, 27000000, 0.0, OFDM_BAND_WIDE) < 0) { free(src); return -1; }
        rs.frame_mean = 1;
        if (ofdm_resampler_process_iq66_f16(&rs, src, pairs, shift, out) != pairs) bad++;
        int64_t sum[2] = { 0, 0 };
        for (int p = 0; p < 2; p++) for (size_t i = 0; i < pairs; i++) {
            const uint8_t *const b = src + i / 2u * 3u;
            const uint32_t w = ((uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16) >> (i & 1u ? 12 : 0);
            const int v[2] = { (int)((w & 63u) ^ 32u) - 32, (int)(((w >> 6) & 63u) ^ 32u) - 32 };
            if (!p) { sum[0] += v[0]; sum[1] += v[1]; continue; }
            const double half = ldexp(1.0, (int)shift - 1), one = OFDM_RING_F16_SCALE / 32768.0;
            for (int c = 0; c < 2; c++) {
                const double mean = (2.0 * (double)sum[c] / (double)pairs + 1.0) * half, want = ((2 * v[c] + 1) * half - mean) * one;
                const double got = (double)(c ? out[i].im : out[i].re);
                bad += fabs(got - want) > 2e-3 * (fabs(want) + 64.0 * half * one);
            }
        }
        ofdm_resampler_free(&rs);
        free(src);
    }
    return bad;
}
#endif

int main(void) {
    const int b = blocks(60000), s = stretch();
    int u = 0;
#if defined(__aarch64__)
    u = unpack(300);
#endif
    printf("blocks %d, stretch %d, unpack %d wrong\n", b, s, u);
    return b || s || u;
}
