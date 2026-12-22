/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* see_through — DJI's camera view (Real View) while OpenOFDM runs (see_through.c, view/camera_view.h). */
#ifndef OFDM_SEE_THROUGH_H
#define OFDM_SEE_THROUGH_H

#include "tg.h"

/* run: the mod's run directory, where the viewer looks */
void ofdm_see_through_start(const tg_host *host, const char *run);
/* Entry worker, every round. viewer: OpenOFDM's viewer runs */
void ofdm_see_through_step(int viewer);

#endif
