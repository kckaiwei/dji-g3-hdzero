// SPDX-License-Identifier: AGPL-3.0-or-later
/* screen.c: our pictures on the display's VIDEO0 plane, below the stock UI. */
#ifndef ANALOG_SCREEN_H
#define ANALOG_SCREEN_H
#include <stdint.h>
#include "beam.h"

typedef struct screen_buf { uint8_t *y, *uv; int stride; } screen_buf_t;
typedef struct { uint32_t pushed, shown, dropped, errors, flips, flip_sum, flip_min, flip_max; } screen_stats_t;

/* Centred on the panel; also makes the UI see-through. While the screen is taken it waits as long as wait() is not 0 */
int  screen_open(int w, int h, int (*wait)(void));
int  screen_resize(int w, int h);
screen_buf_t *screen_get(void);         /* a buffer to draw into, NULL while the display has all */
void screen_put_back(screen_buf_t *b);  /* not shown after all */
int  screen_push(screen_buf_t *b);
int  screen_push_rows(screen_buf_t *b, int rows_ready);
void screen_beam(beam_t *b);             /* the panel's rhythm so far */
void screen_stats(screen_stats_t *s);   /* the flip times (us) start anew */
/* The picture that is on the panel: what is written to it shows at the panel's next pass over those rows, once
 * screen_rows() has brought it out of the cache. Never given back. */
screen_buf_t *screen_front(void);
void screen_rows(screen_buf_t *b, int row0, int row1);
int  screen_vsync(void);                /* waits for the panel's next vertical sync; -1: cannot tell */
/* The panel's refresh: pixels in a row and rows, both with blanking, at 237.6 MHz. Near 59.94 or 50 Hz after
 * screen_open(), which changes it if need be; screen_close() puts it back. -1: it is not known how. */
int  screen_timing(int *h, int *v);
/* A new one takes effect while the panel stands still: stop, then start. The first vertical sync that screen_vsync()
 * sees comes one refresh of the timing before and about SCREEN_START us after the call to start, or SCREEN_START_NEW if the
 * new one differs (measured with the picture running). With the radio running too, 28 of 62 came SCREEN_START_FAST us after
 * it instead, to 0.2 ms, and the others up to 2.5 ms later than that; which of the two comes next cannot be told. */
#define SCREEN_START      7870
#define SCREEN_START_NEW  8670
#define SCREEN_START_FAST 100
#define SCREEN_START_100  10120         /* from the panel's 100 Hz: 1.4, 1.4 and 1.5 ms later than the above, in flight */
int  screen_stop(int h, int v, int pal);         /* pal: DJI's 50 Hz mode, where the timing is not ours to set */
int  screen_start(void);
int  screen_refresh(void);              /* the panel's, us */
int  screen_is_ours(void);              /* the panel has, or may have, a timing of ours */
int  screen_tick(void);                 /* waits for a vertical sync and notes it, for when no pictures are handed over */
void screen_rhythm(double own);         /* the panel was set to this refresh (us): its rhythm is learnt anew; 0: its own 100 Hz.
                                         * If the panel goes on as before all the same, screen_beam() says so in `own` */
int  screen_own_rate(void);             /* back to the panel's 100 Hz, if it has a timing of ours */
#define SCREEN_H100 2135                /* what those are */
#define SCREEN_V100 1112
void screen_close(void);
/* DJI's camera view (camera_view.h). screen_away: the panel back at the rate it had when we came, VIDEO0 released; the GUI
 * lease is kept, so the UI's home background stays hidden (a lease not taken yet is taken by screen_back). Pictures are still drawn and handed over, but none reaches the panel; screen_front() has
 * none. Before screen_open() it only keeps that from taking plane and lease. -1: the panel would keep our timing, the
 * screen stays ours. screen_back: all of it taken again; -1: not yet (DJI's liveview still has VIDEO0, or another app the
 * screen), try again. */
int  screen_away(void);
int  screen_back(void);
int  screen_is_away(void);
/* Around a change of the panel's timing (screen_stop/start, screen_own_rate): -1 while away, nothing to change then */
int  screen_panel_begin(void);
void screen_panel_end(void);
/* Without a picture: the panel in DJI's mode again, after one that was killed in PAL (service.c; TG_PANEL_FIXED only) */
int  screen_dji_mode(void);
void *screen_ion(void);                 /* the HAL's memory device and a buffer's frame, for c2d.c */
void *screen_frame(screen_buf_t *b);
int  screen_c2d_test(void);             /* the 2D unit on buffers of its own: no panel, no radio; how fast, and which filter */
#endif
