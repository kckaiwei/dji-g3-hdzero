/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * n3_dsp_boot.h — Goggles N3 (fw 01.00.0900) DSP reset through the L1C core.
 *
 * On the N3 the DSP's boot vector, stall and reset-release registers (0x500d0004/08/0c, 0x50013090/94) are
 * pulsed from L1C, not from the main radio core. A 104-byte Thumb-2 trampoline in L1C2 RAM (0x73068080) is
 * hooked into a call of L1C2's search that runs about every millisecond (the bl at 0x73029ebc). When the main
 * core writes a boot address to the trigger word, the trampoline sets that vector, stalls, releases both resets,
 * runs and kicks the DSP (the same sequence as dsp_boot_clean on the Goggles 3), clears the trigger and counts
 * its calls and boots. It always tail-calls the stock target, so the search is unchanged.
 *
 * The trampoline words and addresses are from tinkerglass-mod-analog-n3-bz (sdr/s2_sdr_daemon.c,
 * sdr/s2_dsp_offload.h; Copyright (C) 2026 TamairNV, GPL-3.0-or-later), unchanged.
 */
#ifndef TG_OPEN_OFDM_N3_DSP_BOOT_H
#define TG_OPEN_OFDM_N3_DSP_BOOT_H

#include <stdint.h>

#define N3_DSP_TRAMP_ADDR   0x73068080u  /* L1C2 RAM, after the seize stub (0x73068000, 48 B) */
#define N3_DSP_HOOK_ADDR    0x73029ebcu  /* bl in L1C2's search, about every 1 ms */
#define N3_DSP_HOOK_ORIG    0xfcfdf028u  /* bl 0x730528ba */
#define N3_DSP_HOOK_PATCH   0xf8e0f03eu  /* bl 0x73068080 */
#define N3_DSP_TRIG_ADDR    0x7124fff4u  /* main core writes the boot address; L1C pulses the reset and clears it */
#define N3_DSP_TICK_ADDR    0x7124fff8u  /* trampoline calls */
#define N3_DSP_BOOTS_ADDR   0x7124fffcu  /* DSP boots done by the trampoline */
#define N3_DSP_TRAMP_WORDS  26u

static const uint32_t n3_dsp_tramp[N3_DSP_TRAMP_WORDS] = {
    0x4c16b51fu, 0x30016860u, 0x68206060u, 0x4a14b308u,
    0x60504b14u, 0x60912101u, 0x0100f242u, 0xd1fd3901u,
    0x60192103u, 0x0100f242u, 0xd1fd3901u, 0x60592103u,
    0x0100f242u, 0xd1fd3901u, 0x60912100u, 0x0100f242u,
    0xd1fd3901u, 0x60d12120u, 0x60212100u, 0x300168a0u,
    0xe8bd60a0u, 0xf7ea401fu, 0x0000bbf0u, 0x2004fff4u,
    0x500d0000u, 0x50013090u,
};

#endif /* TG_OPEN_OFDM_N3_DSP_BOOT_H */
