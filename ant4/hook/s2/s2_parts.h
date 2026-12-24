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

/* When is a bank sliced? With the next bank's batch at the latest. s2_parts_early: right after the DSP's work on the next bank.
 * s2_parts_soon (S2_DEMOD_PART_SOON): right after its own, once the AP has done its part, for which nothing runs beside it then.
 * All in samples: there: how much of the next bank has come; dsp, ap, slice: what the three took lately; batch: a bank; more: the
 * bank before has to be sliced as well. What is done one after the other has to fit into a bank with some to spare, so whatever
 * it is late by gets less with every bank; until then half a bank late is all right, the ring holds 15. */
#define S2_PARTS_SPARE 540u                 /* 20 us, for the start of the USB transfer and what comes between */
static inline int s2_parts_early(uint32_t there, uint32_t dsp, uint32_t slice, uint32_t batch)
{
    if (there >= batch + batch / 2u || dsp >= batch || slice >= batch) return 0;
    return dsp + slice + S2_PARTS_SPARE < batch && there + slice < batch + batch / 2u;
}
static inline int s2_parts_soon(uint32_t there, uint32_t dsp, uint32_t ap, uint32_t slice, uint32_t batch, int more)
{
    return ap < batch && s2_parts_early(there, dsp, ap + slice, batch) && s2_parts_early(there, dsp, slice, batch) &&
           there + ap + (more ? 2u : 1u) * slice < batch + batch / 2u;
}

/* The time something takes: up at once, down by a sixteenth of the way (27 samples a us, 416 cycles a us) */
static inline uint32_t s2_parts_took(uint32_t was, uint32_t cycles)
{
    const uint32_t now = cycles < 416000u ? cycles * 27u / 416u + 1u : 27000u;
    return now >= was ? now : was - (was - now + 15u) / 16u;
}

/* The slicing is only measured where it is a call of its own. Where it is not, for want of time, it counts for a little less with
 * every bank (half after 0.4 s), so that one slow call does not decide for good */
static inline uint32_t s2_parts_forget(uint32_t was) { return was - (was + 4095u) / 4096u; }
#endif
