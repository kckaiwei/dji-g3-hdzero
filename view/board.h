/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* OFDM_N3: 1 in a build for the Goggles N3 (contract.json tune.layout 2), 0 for the Goggles 3 and in the host's tests.
 * For the receiver's tunings made for the N3's link (about -17 dB EVM, 4-bit I/Q after four antennas), which the Goggles 3 keeps as flown. The tree's gen header has the Goggles 3's values; a build for
 * the N3 puts its own first (tinkerglass build.ts contractHeaders). */
#ifndef OFDM_BOARD_H
#define OFDM_BOARD_H
#include "../gen/tg_open_ofdm_contract.h"
#if defined(TG_TUNE_LAYOUT) && TG_TUNE_LAYOUT == 2
#define OFDM_N3 1
#else
#define OFDM_N3 0
#endif
#endif
