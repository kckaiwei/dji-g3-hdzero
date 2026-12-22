// SPDX-License-Identifier: GPL-3.0-or-later
/* Copyright (C) 2026 nitinbngowda. See OpenN3Display sdr/LICENSE.
 * Ported from OpenN3Display v0.4.2 sdr/n3_scan_slot.h (GPL-3.0-or-later,
 * combined under AGPLv3 section 13).
 *
 * Deterministic 20 MHz scan-slot selection on Goggles N3 (e3t_zv300, fw 01.00.0900):
 * L1C alternates between slot 0 (code 4, 10 MHz) and slot 1 (code 5, 20 MHz) every 480 ms.
 * When both slots carry the same channel at 20 MHz, the search hold lands on slot 0 or slot 1
 * at random. Parking slot 0 on a neighbouring channel until CUR_NF hits nf ensures slot 1.
 */
#ifndef ANALOG_N3_SCAN_SLOT_H
#define ANALOG_N3_SCAN_SLOT_H

#include <stdint.h>

static inline uint32_t n3_slot_bw(uint32_t bw_word, uint32_t slot)
{
    return (bw_word >> (8u + 8u * slot)) & 0xffu;
}

static inline int n3_slots_differ(uint32_t bw_word)
{
    return n3_slot_bw(bw_word, 0u) != n3_slot_bw(bw_word, 1u);
}

/* Channel for slot 0 while tuning to nf: nf itself at equal bandwidths (10 MHz default),
 * else the nearest 5.8 GHz channel that is neither nf nor the currently tuned channel. */
static inline uint32_t n3_slot0_nf(uint32_t bw_word, uint32_t nf, uint32_t cur)
{
    if (!n3_slots_differ(bw_word)) return nf;
    const uint32_t lo = (nf <= 0x0887u) ? 0x0810u : 0x08ecu;
    const uint32_t hi = (nf <= 0x0887u) ? 0x0887u : 0x0adfu;
    for (uint32_t d = 1u; d <= 2u; d++) {
        if (nf >= lo + d && nf - d != cur) return nf - d;
        if (nf + d <= hi && nf + d != cur) return nf + d;
    }
    return nf;
}

/* The search is on slot (ms / 10 % 96) / 48. The count that sends it to the other slot at its next millisecond, with the
 * whole 480 ms to go there; without it a tune waits for the rest of the current slot's. */
static inline uint32_t n3_slot_ms(uint32_t slot_now)
{
    return slot_now ? 0u : 480u;
}

/* L1C switches slots every 480 ms; reaching slot 1 from slot 1 takes two switches. */
static inline uint32_t n3_tune_wait_ms(int one_slot)
{
    return one_slot ? 1600u : 800u;
}

#endif /* ANALOG_N3_SCAN_SLOT_H */
