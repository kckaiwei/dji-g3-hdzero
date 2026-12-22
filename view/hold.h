/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* hold — the last picture stays on the panel when the signal is lost (setting "On signal loss").
 *
 * Before, 1.5 s without a new picture (0.7 s of a silent radio) put the status page over it: channel, frequency, the bar
 * RADIO -> SIGNAL -> LOCK -> PICTURE and "PICTURE LOST". A restart of the stream (dsp_watch.h's watchdog, a new antenna, a
 * radio that stopped) drew "TUNING" or "SEARCHING" at once. In flight that looks as if the goggles had given up, and a pilot
 * may press BACK. Now the last picture stays, the HUD says SIGNAL LOST and the seconds since it (hud_warn.h WARN_HELD), the
 * receiver looks for the signal behind it as before, and a new picture simply goes on. Only after hold_us without any
 * picture does the status page come. "At once" (0) is the behaviour of before. The status page does nothing for reception:
 * in 8 logged flights every outage recovered in the running stream.
 *
 * Counted from the last complete picture of this channel (rows of pictures that never complete do not count), over restarts of the stream: a change of channel begins anew.
 * Pure C, no I/O. */
#ifndef OFDM_HOLD_H
#define OFDM_HOLD_H
#include <stdint.h>

#define HOLD_NEVER    UINT64_MAX            /* the status page never comes by itself */
#define HOLD_DEFAULT_S 8             /* flights of 2026-12-22: every outage came back within 5.1 s; many last 3.1-3.3 s */
/* (the setting's options and their seconds: settings.c HOLD, mod.json "hold") */

static inline uint64_t hold_us_of(int seconds) { return seconds < 0 ? HOLD_NEVER : (uint64_t)seconds * 1000000u; }

/* 1: pic_us (the last picture's time, 0 none yet) is kept on the panel at now, and nothing else may be drawn over it.
 * on_panel: that picture is still what the panel shows (not taken away by DJI's camera view or a new size) */
static inline int hold_keeps(uint64_t pic_us, uint64_t now, uint64_t hold_us, int on_panel) {
    if (!pic_us || !hold_us || !on_panel) return 0;
    return now <= pic_us || hold_us == HOLD_NEVER || now - pic_us < hold_us;
}

/* What the HUD says while it holds: -1 nothing (the picture is live, or not held), else whole seconds since the last
 * picture. lost_us: from when a picture that does not change counts as lost (WARN_LOST_US) */
static inline int hold_seconds(uint64_t pic_us, uint64_t now, uint64_t hold_us, int on_panel, uint64_t lost_us) {
    if (!hold_keeps(pic_us, now, hold_us, on_panel) || now < pic_us + lost_us) return -1;
    const uint64_t s = (now - pic_us) / 1000000u;
    return s > 999u ? 999 : (int)s;
}
#endif /* OFDM_HOLD_H */
