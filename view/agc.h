/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The receive gain, from the level of every radio frame (0.78 ms each; full scale 2032, one step of the radio's 8-bit
 * samples is 16). Below a level of about 250 the steps, not the receiver's noise, limit the picture: the flights of
 * 2026-12-19 spent up to a minute there, because one loud frame took 9 dB off and the way back was 6 dB every 1.5 s.
 * So: one loud frame alone changes nothing, clipping for 20 ms takes gain off, and a low level is put right in one
 * step. Few, big steps: a change of gain can stall the radio (radio.c). */
#ifndef OFDM_AGC_H
#define OFDM_AGC_H

#include <stdint.h>

#define AGC_WIN      256u       /* frames looked at for the way up: 200 ms */
#define AGC_FAST     48u        /* and for clipping: 37 ms, half of them */
#define AGC_CLIP     1850u
#define AGC_HIGH     1550u
#define AGC_LOW      300u
#define AGC_TARGET   700u
#define AGC_LOST     250000u    /* us after a change by which its frames must have come: the radio takes it only between two
                                 * requests, 44 to 81 ms later (radio.c stream()), and the decoder may lag behind that */
#define AGC_UP_US    500000u    /* at least this long between a change and a step up */

typedef struct {
    uint16_t peak[AGC_WIN];
    uint32_t n;                 /* frames since the last change */
    uint64_t changed;
    uint32_t epoch;             /* the last frame's radio_frame_t.gain_epoch */
    int waits;                  /* for the first frame at the new gain */
} agc_t;

static inline void agc_reset(agc_t *a, uint64_t now) { a->n = 0; a->changed = now; a->waits = 0; }

/* How many of the last `of` frames reach `level` */
static inline unsigned agc_over(const agc_t *a, unsigned of, uint32_t level) {
    unsigned c = 0;
    for (unsigned i = 1; i <= of; i++) c += a->peak[(a->n - i) % AGC_WIN] >= level;
    return c;
}

/* One frame's peak and gain_epoch at gain g (dB); returns the gain to set, g itself for no change */
static inline int agc_step(agc_t *a, uint32_t peak, uint32_t epoch, uint64_t now, int g, int min, int max) {
    const int came = epoch != a->epoch;
    a->epoch = epoch;
    if (a->waits && !came && now - a->changed < AGC_LOST) return g;     /* still the old gain: judged, it took 9 dB twice */
    a->waits = 0;
    a->peak[a->n++ % AGC_WIN] = (uint16_t)(peak > 0xffffu ? 0xffffu : peak);
    if (a->n % 8u) return g;                                    /* judged every 6 ms */
    int ng = g;
    if (a->n >= AGC_FAST && agc_over(a, AGC_FAST, AGC_CLIP) >= AGC_FAST / 2u) ng = g - 9;
    else if (a->n >= AGC_WIN && agc_over(a, AGC_WIN, AGC_HIGH) >= AGC_WIN / 4u) ng = g - 6;
    else if (a->n >= AGC_WIN && now - a->changed >= AGC_UP_US && agc_over(a, AGC_WIN, AGC_LOW) < AGC_WIN / 10u) {
        /* the level nine frames in ten stay under, brought to the target in steps of 3 dB */
        uint32_t lvl = AGC_TARGET;
        int up = 0;
        while (up < 18 && (lvl = lvl * 181u / 256u) > 16u && agc_over(a, AGC_WIN, lvl) < AGC_WIN / 10u) up += 3;
        ng = g + up;
    }
    ng = ng < min ? min : ng > max ? max : ng;
    if (ng != g) { agc_reset(a, now); a->waits = 1; }
    return ng;
}

static inline int agc_limit_gain_step(int from, int proposed) {
    return proposed > from + 3 ? from + 3 : proposed;
}
#endif
