/* SPDX-License-Identifier: MIT */
/*
 * s2_track_guard.h — Overrun guard for aggressive tracking refresh profiles.
 * Ported from lukdmine's Sparrow2 DSP tracking work.
 */
#ifndef S2_TRACK_GUARD_H
#define S2_TRACK_GUARD_H

#include <stdint.h>
#include "s2_usb_proto.h"

#define S2_TRACK_GUARD_CHUNKS 256u    /* 320 ms per window */
#define S2_TRACK_GUARD_OVR    4u      /* overruns per window */
#define S2_TRACK_HEAVY        (S2_DEMOD_TRACK_REFRESH)

struct s2_track_guard {
    uint32_t k0;
    uint32_t ovr0;
    uint32_t prev_bad;
    uint32_t clean;     /* windows in a row without an overrun while a signal was decoded */
    uint32_t bk0, bovr0; /* s2_track_guard_back's own window */
};

#define S2_TRACK_GUARD_BACK   8u      /* clean windows (2.6 s) with a signal before the dropped bits come back */

/* After a start without a signal (no overruns then once something is decoded) the dropped bits may come back:
 * count the clean windows with a signal; 1 when they are enough. good: the pilot reference holds (not lost_ref). */
static inline int s2_track_guard_back(struct s2_track_guard *g, uint32_t k, uint32_t overruns, int good)
{
    if (!good || overruns != g->bovr0) {    /* an overrun or no signal: start counting anew */
        g->clean = 0u;
        g->bk0   = k;
        g->bovr0 = overruns;
    } else if (k - g->bk0 >= S2_TRACK_GUARD_CHUNKS) {
        g->clean++;
        g->bk0 = k;
    }
    return g->clean >= S2_TRACK_GUARD_BACK;
}

/* heavy: the bits that are given up when the loop cannot keep up */
static inline uint32_t s2_track_guard_of(struct s2_track_guard *g, uint32_t k, uint32_t overruns, uint32_t track,
                                         uint32_t heavy)
{
    if (k - g->k0 >= S2_TRACK_GUARD_CHUNKS) {
        const uint32_t n = (k - g->k0) / S2_TRACK_GUARD_CHUNKS;
        g->prev_bad = (n == 1u) && (overruns - g->ovr0 >= S2_TRACK_GUARD_OVR);
        g->k0      += n * S2_TRACK_GUARD_CHUNKS;
        g->ovr0     = overruns;
    }
    if ((track & heavy) && g->prev_bad && (overruns - g->ovr0 >= S2_TRACK_GUARD_OVR)) {
        return track & ~heavy;
    }
    return track;
}

static inline uint32_t s2_track_guard(struct s2_track_guard *g, uint32_t k, uint32_t overruns, uint32_t track)
{
    return s2_track_guard_of(g, k, overruns, track, S2_TRACK_HEAVY);
}

#endif /* S2_TRACK_GUARD_H */
