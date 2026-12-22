/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A chunk of 32 symbols sent in parts (S2_DEMOD_PART_SHIFT): how many banks of 4 symbols the next USB transfer takes.
 * Plain arithmetic, for the AP (ap_ofdm.c) and for test/parts_test.c. */
#ifndef S2_PARTS_H
#define S2_PARTS_H
#include <stdint.h>

/* Banks 0 .. done-1 are sliced and 0 .. out-1 sent; part: banks a transfer. Whole parts, never over the end of a chunk
 * (8 banks), as each chunk has a buffer of its own. 0: nothing to send yet */
static inline uint32_t s2_parts_next(uint32_t out, uint32_t done, uint32_t part)
{
    uint32_t n = done - out;
    const uint32_t left = 8u - (out & 7u);
    if (done <= out || n < part) return 0u;
    if (n > left) n = left;
    return n - n % part;
}

/* With a transfer still under way, may they wait for the next bank? Not for long: the buffers come round again after 3 chunks */
static inline int s2_parts_may_wait(uint32_t out, uint32_t done) { return done - out < 8u; }
#endif
