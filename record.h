/* record — DJI's own recorder while OpenOFDM runs: the Record button, and the pilot's switch on the radio (record.c). */
#ifndef OFDM_RECORD_H
#define OFDM_RECORD_H

#include "tg.h"

#define HID __attribute__((visibility("hidden")))
HID void ofdm_record_start(const tg_host *host);
HID int  ofdm_record_runs(void);                            /* any thread */
HID int  ofdm_record_cells_secs(void);                      /* any thread: seconds of the lossless recording while only it
                                                             * runs (REC_CELLS), else -1 */
HID int  ofdm_record_press(int trigger, int long_press);    /* any thread; 0: not ours */
#define OFDM_RECORD_BY_QUICK_BAR 1
/* The run directory, through which the viewer and the recorder tell each other (view/panel_first.h) */
HID void ofdm_record_files(const char *run);
/* The worker, every 250 ms: `on`: the viewer runs; `sw`: the switch in the flight controller's OSD, 1 on, 0 off,
 * -1 not seen; `refresh`: the panel's, us, 0 not known */
HID void ofdm_record_step(int on, int sw, int refresh);
/* Before each step: 1 while the viewer shows a picture (its status says Live), for "Start recording: As soon as the
 * picture is there" */
HID void ofdm_record_live(int live);

/* What the switch asks for: 1 start, 0 stop, -1 nothing. `last`: where it stood when it was last obeyed (-1: not yet).
 * Only a change counts, as with an ELRS backpack: a recording begun by a button is not stopped by a switch that stays off,
 * and one that runs goes on while the link is down or the battery is changed. */
static inline int ofdm_record_wanted(int sw, int last, int runs)
{
    if (sw < 0 || sw == last) return -1;
    if (sw) return runs ? -1 : 1;
    return last == 1 && runs ? 0 : -1;
}
#undef HID
#endif
