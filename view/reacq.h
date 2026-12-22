/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* reacq — what the 4-antenna watchdog (dsp_watch.h) does when it fires (dev.conf soft_reacq=1; off: always the full restart).
 *
 * The full restart stops the stream (DSP_HALT, then up to 150 ms for the USB transfers to give up), tunes the radio again
 * (AMT Lite STOP, CONFIGURE, START: the synthesizer locks anew, the gain goes back to 12 dB), starts the stream (the AP's
 * warm start: up to 12 gain steps of 12 ms, then a CP acquisition) and builds a new receiver on the host. The radio does
 * not need any of that to search again: its AP already searches the samples in the ring every 80 ms while it has no lock
 * (s2_auto_cp_acquire: frame start, CFO and timing anew from 16 symbols), without a tune. S2_USB_OP_REACQ, sent while the
 * stream runs, makes it do that at once and as after a restart: the demodulator starts anew (no kept shift, no weights),
 * the gain goes back towards the last good one, the next symbol carries the lock reset that clears the host's picture.
 *
 * Soft first; when the watchdog fires again and no picture came since the soft one, the full restart. So a radio image
 * without OP_REACQ (it ignores the command) costs one watchdog round, and the full restart stays as the fallback.
 * Pure C, no I/O. */
#ifndef OFDM_REACQ_H
#define OFDM_REACQ_H
#include <stdint.h>

enum { RQ_FULL = 1, RQ_SOFT = 2 };

typedef struct {
    int      on;              /* soft_reacq */
    int      last;            /* RQ_SOFT, RQ_FULL, 0: nothing yet */
    uint64_t shown_at;        /* pictures shown when the last soft one was asked */
    unsigned soft, full;      /* how many, for the log */
} reacq_t;

/* The watchdog fired. shown: pictures shown in this stream so far. */
static inline int rq_pick(const reacq_t *r, uint64_t shown) {
    if (!r->on) return RQ_FULL;
    if (r->last == RQ_SOFT && shown == r->shown_at) return RQ_FULL;     /* the soft one brought nothing */
    return RQ_SOFT;
}

static inline void rq_did(reacq_t *r, int how, uint64_t shown) {
    r->last = how;
    r->shown_at = shown;
    if (how == RQ_SOFT) r->soft++;
    else r->full++;
}

/* The time from the watchdog to the next picture, in steps (ms in the log line). All times us, 0: not yet. */
typedef struct {
    int      how;             /* 0: nothing measured */
    uint64_t t0;              /* the watchdog fired */
    uint64_t stopped, tuned, started;   /* the full restart's steps */
    uint64_t reset;           /* the first symbol with the lock reset (soft), or the first symbol (full) */
    uint64_t shown0;          /* pictures shown at t0 (soft), 0 for a new stream (full) */
} rq_time_t;

static inline void rq_time_start(rq_time_t *t, int how, uint64_t now, uint64_t shown) {
    *t = (rq_time_t){ how, now, 0u, 0u, 0u, 0u, how == RQ_SOFT ? shown : 0u };
}

static inline unsigned rq_ms(uint64_t from, uint64_t to) {
    return (from && to >= from) ? (unsigned)((to - from + 500u) / 1000u) : 0u;
}

/* 1: the next picture came (shown > shown0) and t is done; the caller logs it with rq_ms */
static inline int rq_time_pic(rq_time_t *t, uint64_t shown) {
    return t->how && shown > t->shown0;
}
#endif /* OFDM_REACQ_H */
