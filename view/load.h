// SPDX-License-Identifier: AGPL-3.0-or-later
/* load.c: our receive hook into the radio.
 *
 * The radio (Sparrow2) has no memory of its own: at every start the goggles send it its firmware over
 * USB. load.c does the same with the goggles' files (the O4 Air Unit Pro's images, whichever aircraft
 * DJI's service set up last), stops the radio's boot loader before the last step, adds the hook in RAM
 * the firmware leaves free, and lets it start. Nothing is written to the goggles' storage, and the next
 * stock start of the radio is without the hook. */
#ifndef ANALOG_LOAD_H
#define ANALOG_LOAD_H
#include <stdint.h>

uint64_t now_us(void);

/* Restarts the radio with the hook (several seconds). 0, or -1 (also when *stop becomes nonzero): then
 * the radio is to be restarted stock. */
int radio_load(const char *hook, const volatile int *stop);
/* The DSP engine's: LO offset from the channel in kHz (-500..500; 0: the receiver's DC falls into the empty middle
 * carriers, at carrier -1: 5 from the first data carrier above (+4), 11 from the first below (-12)). Only our 4-antenna L1C
 * (ant4/hook/l1c_ofdm.c) takes an offset below zero; the others take 0..500.
 * What "DSP 4 antennas" uses: OFDM_LO_OFFSET_4ANT (settings.h). */
#define S2_LO_KHZ_DEFAULT 0
int radio_set_s2_lo_khz(int khz);
int radio_s2_lo_khz(void);
/* Restarts the radio with standalone Sparrow2 Phase C firmware (ap_ofdm.bin + cp_ofdm.bin + stock l1c.img).
 * Exposes USB 3.0 SuperSpeed 1209:5332 with zero stock AP/CP/DSP code running. */
int radio_load_s2(const char *ap_path, const char *cp_path, const volatile int *stop);
/* Standalone L1C AMT Lite boot (ap_ofdm.bin + l1c_ofdm.bin + optional cp_ofdm.bin, zero stock l1c/cp). */
int radio_load_s2_lite_cp(const char *ap_path, const char *l1c_path, const char *cp_path, const volatile int *stop);
/* Goggles N3 only: the 4-antenna firmware, l1c_path an image built with -DS2_BOARD_N3 (the others are the Goggles 3's) */
int radio_load_s2_n3(const char *ap_path, const char *l1c_path, const char *cp_path, const volatile int *stop);
int radio_load_s2_lite(const char *ap_path, const char *l1c_path, const volatile int *stop);
/* Restarts the radio as the goggles do it themselves; wait: until it is back. */
int radio_stock(int wait);
#endif
