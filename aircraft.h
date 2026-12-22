/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* aircraft.c: the OPENOFDM row in the stock Select Aircraft menu. */
#ifndef OFDM_AIRCRAFT_H
#define OFDM_AIRCRAFT_H
#include "tg.h"

/* The channel last watched, without the list; 1: asked the menu for it, 0: radio unavailable, -1: error */
__attribute__((visibility("hidden"))) int ofdm_open_last(void);
void ofdm_aircraft_start(const tg_host *host);   /* from tg_mod_init; changes nothing until the UI's menu library is there */
#endif
