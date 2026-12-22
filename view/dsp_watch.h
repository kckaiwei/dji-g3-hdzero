/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Watchdog of the 4-antenna DSP engine. In flight it sometimes stays for 8 to 97 s on a strong signal with symbols that carry
 * nothing (the band 3 to 10 dB above its usual level, error near -4 dB, resets every half second), while after a real loss it
 * finds the signal again within one log window. When that lasts DW_SLICES slices of DW_SLICE_US in a row, the viewer starts
 * the stream anew, the same way as after a change of antennas: a new acquisition with a new gain, without kept shift,
 * weights or corrections. Then it waits DW_QUIET_US. A slice counts as stuck only with DW_MIN_ERR symbols measured, a mean
 * band power above DW_PWR (-3 dB), fewer than 85 % symbols the radio calls bad (with no signal at all it calls 89 % bad) and
 * more than 90 % of the measured symbols worse than -6.5 dB (stuck ones lie near -4 dB). A weak but true signal stays below -3 dB, so it never counts.
 * The radio restarts its demodulator two to six times in 2 s while stuck, and each restart leaves a slice with too few
 * measured symbols or too many bad ones. Such a slice says neither yes nor no and is left out; a healthy slice counts no.
 * It starts the stream anew when DW_SLICES of the last DW_OF slices that said something were stuck.
 *
 * Storm (setting watch_storm, off by default): the stuck state of the flights of 2026-12-21 was slices the test above
 * leaves out: the radio restarting its demodulator 1 to 6 times in 2 s, the band well above noise, pictures still coming
 * but broken (error -6 to -8 dB), for 4 to 14 s; only a start of the stream anew healed it. In those flights not one 2 s
 * window with a clean picture had a lock reset. A slice is a storm slice with at least one lock reset, a mean band power
 * above DW_STORM_PWR and either no picture shown or a mean measured error above DW_STORM_ERR; DW_STORM of the last
 * DW_STORM_OF start the stream anew (1 s). A real loss (band at noise) never counts. */
#ifndef OFDM_DSP_WATCH_H
#define OFDM_DSP_WATCH_H
#include <stdint.h>

#define DW_SLICE_US 250000u
#define DW_SLICES   5           /* of DW_OF, at least 1.25 s */
#define DW_OF       7
#define DW_QUIET_US 2500000u    /* after a start, also the first one */
#define DW_PWR      0.5         /* -3 dB, the log's pwr */
#define DW_ERR      0.2239      /* -6.5 dB: err is by power (rxlog.h rl_db), so this is not BAD_SYM's -13 dB */
#define DW_MIN_ERR  50u
#define DW_STORM_PWR 0.2512     /* -6 dB */
#define DW_STORM_ERR 0.1259     /* -9 dB: clean pictures lie near -19 dB, the stuck ones at -6 to -8 dB */
#define DW_STORM_MIN 20u        /* measured symbols for the error to say something */
#define DW_STORM    4           /* of DW_STORM_OF */
#define DW_STORM_OF 6

typedef struct {
    uint64_t t0, quiet_until;
    uint32_t n, ng, ne, nbad;
    double   pw, esum;
    int      run;             /* stuck slices among the last DW_OF that said something */
    uint32_t hist;
    double   last_pwr_db, last_bad;   /* of the last slice, for the log line */
    int      storm_on;        /* watch_storm */
    uint32_t nreset;          /* lock resets in this slice */
    uint64_t shown, shown_t0; /* pictures shown: the caller sets shown before dw_tick */
    uint32_t shist;
} dsp_watch_t;

static inline void dw_start(dsp_watch_t *w, uint64_t now) {
    const int storm_on = w->storm_on;
    *w = (dsp_watch_t){ 0 };
    w->storm_on = storm_on;
    w->t0 = now;
    w->quiet_until = now + DW_QUIET_US;
}

/* one symbol: its band power, whether the radio called it good, the error the receiver measured (0: none) */
static inline void dw_sym(dsp_watch_t *w, float band_pwr, int good, double err) {
    w->n++;
    w->pw += band_pwr;
    w->ng += !good;
    if (err > 0.0) { w->ne++; w->nbad += err > DW_ERR; w->esum += err; }
}

/* a symbol the radio marked as the first after a lock reset */
static inline void dw_reset(dsp_watch_t *w) { w->nreset++; }

/* 1: start the stream anew (stuck), 2: the same, for a storm */
static inline int dw_tick(dsp_watch_t *w, uint64_t now) {
    if (now - w->t0 < DW_SLICE_US) return 0;
    const int poor = w->shown == w->shown_t0 || (w->ne >= DW_STORM_MIN && w->esum > DW_STORM_ERR * w->ne);
    const int storm = w->storm_on && w->nreset > 0u && poor && w->n && w->pw > DW_STORM_PWR * w->n;
    w->shist = ((w->shist << 1) | (uint32_t)storm) & ((1u << DW_STORM_OF) - 1u);
    w->shown_t0 = w->shown;
    w->nreset = 0u;
    const int stuck = w->ne >= DW_MIN_ERR && w->pw > DW_PWR * w->n && 100u * w->ng < 85u * w->n && 10u * w->nbad > 9u * w->ne;
    w->last_pwr_db = w->n && w->pw > 0.0 ? 10.0 * __builtin_log10(w->pw / w->n) : -99.0;
    w->last_bad = w->ne ? 100.0 * w->nbad / w->ne : 0.0;
    const int neutral = !stuck && (w->ne < DW_MIN_ERR || 100u * w->ng >= 85u * w->n);
    if (!neutral) w->hist = ((w->hist << 1) | (uint32_t)stuck) & ((1u << DW_OF) - 1u);
    w->run = __builtin_popcount(w->hist);
    w->t0 = now;
    w->n = w->ng = w->ne = w->nbad = 0;
    w->pw = w->esum = 0.0;
    const int stormy = __builtin_popcount(w->shist) >= DW_STORM;
    if ((w->run < DW_SLICES && !stormy) || now < w->quiet_until) return 0;
    const int kind = w->run >= DW_SLICES ? 1 : 2;
    w->run = 0;
    w->hist = 0u;
    w->shist = 0u;
    w->quiet_until = now + DW_QUIET_US;
    return kind;
}
#endif
