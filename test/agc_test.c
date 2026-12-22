/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The gain: single loud frames, real overload, a low level, the limits, and a radio that takes a change late */
#include <assert.h>
#include <stdio.h>
#include "../view/agc.h"

static agc_t a;
static uint64_t t = 1000000;
static uint32_t ep;
static int feed(int g, uint32_t pk, int frames) {       /* a radio that takes a change at once */
    for (int i = 0; i < frames; i++) { t += 780; const int n = agc_step(&a, pk, ep, t, g, -40, 35); ep += n != g; g = n; }
    return g;
}

int main(void)
{
    agc_reset(&a, t);
    assert(feed(0, 700, 5000) == 0);                                /* a good level stays */
    for (int i = 0; i < 100; i++) { assert(feed(0, 2032, 3) == 0); assert(feed(0, 700, 100) == 0); }    /* bursts */
    agc_reset(&a, t); ep++;
    int g = feed(0, 2032, 110);                                     /* overload: 9 dB every 37 ms */
    assert(g == -18);
    agc_reset(&a, t); ep++;
    g = feed(0, 70, 800);                                           /* 20 dB low: one step */
    assert(g >= 15 && g <= 18);
    assert(agc_limit_gain_step(0, g) == 3);                          /* shared-path gain-up is capped while locked or unlocked */
    agc_reset(&a, t);
    assert(feed(30, 10, 5000) == 35 && feed(-38, 2032, 2000) == -40);
    agc_reset(&a, t); ep++;
    assert(feed(0, 1700, 400) == -6);                               /* too high without clipping */
    for (int late = 5; late <= 300; late += 5) {                    /* 5 dB too loud: 9 dB off once, however late it comes */
        agc_reset(&a, t);
        g = 0; ep++;
        for (int i = 0, left = 0; i < 1500; i++) {
            t += 780;
            if (left && --left == 0) ep++;
            const int real = left ? 0 : g, n = agc_step(&a, real == 0 ? 2032 : 1280, ep, t, g, -40, 35);
            if (n != g) { assert(g == 0 && n == -9); g = n; left = late; }
        }
        assert(g == -9);
    }
    puts("agc ok");
    return 0;
}
