// SPDX-License-Identifier: AGPL-3.0-or-later
/* The 4-antenna combiner's weights per frame (hook/ap_mrc4.h).
 * cc -O2 -o mrc4_test test/mrc4_test.c -lm && ./mrc4_test */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../hook/ap_mrc4.h"

#define RING 92160u             /* records, 3 ms */
#define ADV  24064u
static uint32_t ring[RING * 2u];
static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %d: %s\n", __LINE__, #c); fails++; } } while (0)

static double gauss(void)
{
    const double u = (rand() + 1.0) / (RAND_MAX + 1.0), v = rand() / (double)RAND_MAX;
    return sqrt(-2.0 * log(u)) * cos(6.283185307 * v);
}
/* one signal on four antennas, each with its gain and phase, and noise */
static void fill(uint32_t from, uint32_t n, const double g[4], const double deg[4], double noise)
{
    for (uint32_t k = 0; k < n; k++) {
        const double si = gauss(), sq = gauss();
        int8_t b[8];
        for (int a = 0; a < 4; a++) {
            const double c = g[a] * cos(deg[a] * M_PI / 180), s = g[a] * sin(deg[a] * M_PI / 180);
            b[2 * a]     = (int8_t)fmax(-128, fmin(127, rint(c * si - s * sq + noise * gauss())));
            b[2 * a + 1] = (int8_t)fmax(-128, fmin(127, rint(c * sq + s * si + noise * gauss())));
        }
        memcpy(&ring[(from + k) % RING * 2u], b, 8);
    }
}
/* what of the best possible combining the weights give, and their output's phase */
static double gain(const uint32_t w[6], const double g[4], const double deg[4], double *phase)
{
    double re = 0, im = 0, ww = 0, gg = 0;
    for (int a = 0; a < 4; a++) {
        const double wr = (int16_t)(w[a / 2] >> (a & 1) * 16), wi = (int16_t)(w[2 + a / 2] >> (a & 1) * 16);
        const double c = g[a] * cos(deg[a] * M_PI / 180), s = g[a] * sin(deg[a] * M_PI / 180);
        CHECK((int16_t)(w[4 + a / 2] >> (a & 1) * 16) == (int16_t)-wi);
        re += wr * c - wi * s;
        im += wr * s + wi * c;
        ww += wr * wr + wi * wi;
        gg += g[a] * g[a];
    }
    if (phase) *phase = atan2(im, re) * 180 / M_PI;
    return (re * re + im * im) / (ww * gg);
}

int main(void)
{
    CHECK(ap_mrc4_noise_var(64u, 64u) == 5u);
    CHECK(ap_mrc4_noise_var(64u, 60u) == 9u);
    CHECK(ap_mrc4_noise_var(64u, 0u) == 69u);
    CHECK(ap_mrc4_noise_var(64u, 65u) == 5u);

    const double g0[4] = { 10, 14, 8, 5 }, d0[4] = { 0, 73, -141, 162 };
    const double g1[4] = { 10, 1, 8, 5 },  d1[4] = { 0, 73, -141, 162 };     /* the strongest one in the shade */
    ap_mrc4_t m;
    uint32_t w_ap[6], old[6];
    double p0, p1;

    /* a channel that stays: nearly all of it, from the first frame on and in both halves */
    ap_mrc4_reset(&m);
    m.fast = 1u;
    fill(0, RING, g0, d0, 2);
    for (uint32_t f = 0; f < 6; f++) {
        ap_mrc4_frame(&m, ring, sizeof(ring), f * ADV * 8u % sizeof(ring), ADV, f != 0u, w_ap);
        CHECK(gain(w_ap, g0, d0, &p0) > 0.97);
        CHECK(gain(&m.wr01, g0, d0, &p1) > 0.97);
        CHECK(fabs(p0 - p1) < 5);
        if (f == 0u) CHECK(!memcmp(w_ap, &m.wr01, sizeof(w_ap)));
    }

    /* it changes in the middle of a frame: that frame's second half has the new weights already */
    memcpy(old, &m.wr01, sizeof(old));
    fill(0, ADV / 2u, g0, d0, 2);
    fill(ADV / 2u, RING - ADV / 2u, g1, d1, 2);
    ap_mrc4_frame(&m, ring, sizeof(ring), 0u, ADV, 1u, w_ap);
    CHECK(gain(old, g1, d1, 0) < 0.6);
    CHECK(gain(&m.wr01, g1, d1, &p1) > 0.95);
    CHECK(gain(w_ap, g0, d0, &p0) > 0.80);
    CHECK(fabs(p0 - p1) < 15);

    /* not joined to the frame before (a pause, lost samples): nothing of the old weights */
    memcpy(&m.wr01, old, sizeof(old));
    ap_mrc4_frame(&m, ring, sizeof(ring), ADV * 8u, ADV, 0u, w_ap);
    CHECK(!memcmp(w_ap, &m.wr01, sizeof(w_ap)));

    /* the peak holds for one frame more, not for two */
    ap_mrc4_reset(&m);
    m.fast = 1u;
    const double loud[4] = { 60, 60, 60, 60 }, low[4] = { 4, 4, 4, 4 };
    fill(0, ADV, loud, d0, 2);
    fill(ADV, RING - ADV, low, d0, 2);
    ap_mrc4_frame(&m, ring, sizeof(ring), 0u, ADV, 0u, w_ap);
    const uint32_t pk = m.rf_peak;
    CHECK(pk > 100u << 4);
    ap_mrc4_frame(&m, ring, sizeof(ring), ADV * 8u, ADV, 1u, w_ap);
    CHECK(m.rf_peak == pk);
    ap_mrc4_frame(&m, ring, sizeof(ring), 2u * ADV * 8u, ADV, 1u, w_ap);
    CHECK(m.rf_peak < 40u << 4);
    /* and not over a pause, with which the gain changes */
    ap_mrc4_frame(&m, ring, sizeof(ring), 0u, ADV, 0u, w_ap);
    CHECK(m.rf_peak == pk);
    ap_mrc4_frame(&m, ring, sizeof(ring), ADV * 8u, ADV, 0u, w_ap);
    CHECK(m.rf_peak < 40u << 4);

    /* the packed helpers, against plain arithmetic */
    for (int i = 0; i < 200000; i++) {
        const int16_t a = (int16_t)(rand() % 181 - 90), b = (int16_t)(rand() % 181 - 90), c = (int16_t)(rand() % 181 - 90),
                      d = (int16_t)(i & 1 ? 0 : rand() % 181 - 90);
        const uint32_t x = (uint16_t)a | (uint32_t)(uint16_t)b << 16, y = (uint16_t)c | (uint32_t)(uint16_t)d << 16;
        const uint32_t h = ap_mrc4_shadd16(x, y), n = ap_mrc4_neg16(i & 2 ? y : x & 0xffff0000u);
        if ((int16_t)h != (a + c) >> 1 || (int16_t)(h >> 16) != (b + d) >> 1) { CHECK(!"shadd16"); break; }
        if ((int16_t)n != (i & 2 ? -c : 0) || (int16_t)(n >> 16) != (i & 2 ? -d : -b)) { CHECK(!"neg16"); break; }
    }
    puts(fails ? "mrc4_test: FAIL" : "mrc4_test: ok");
    return fails != 0;
}
