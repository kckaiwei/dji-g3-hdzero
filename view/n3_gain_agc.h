/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef OPEN_OFDM_N3_GAIN_AGC_H
#define OPEN_OFDM_N3_GAIN_AGC_H

#include <stdint.h>

#define N3_GAIN4_STEP_DB       2
#define N3_GAIN4_MAX_ATTEN_DB 18
#define N3_GAIN4_BACKOFF_US    250000u
#define N3_GAIN4_RECOVER_US    1000000u
#define N3_GAIN4_RECOVER_STEP_US 500000u

typedef struct {
    int atten_db[4];
    uint64_t changed_us[4];
    uint64_t clear_since_us[4];
} n3_gain4_agc_t;

static inline void n3_gain4_agc_reset(n3_gain4_agc_t *s)
{
    for (int a = 0; a < 4; a++) {
        s->atten_db[a] = 0;
        s->changed_us[a] = 0;
        s->clear_since_us[a] = 0;
    }
}

/* The MRC clip mask is already hysteretic: set at >= 1/2 clipped records, clear below 1/4. */
static inline int n3_gain4_agc_step(n3_gain4_agc_t *s, unsigned clip_mask, uint64_t now_us)
{
    int changed = 0;
    for (int a = 0; a < 4; a++) {
        if (clip_mask & (1u << a)) {
            s->clear_since_us[a] = 0;
            if ((!s->changed_us[a] || now_us - s->changed_us[a] >= N3_GAIN4_BACKOFF_US) &&
                s->atten_db[a] < N3_GAIN4_MAX_ATTEN_DB) {
                s->atten_db[a] += N3_GAIN4_STEP_DB;
                s->changed_us[a] = now_us;
                changed = 1;
            }
        } else if (s->atten_db[a]) {
            if (!s->clear_since_us[a]) s->clear_since_us[a] = now_us;
            if (now_us - s->clear_since_us[a] >= N3_GAIN4_RECOVER_US &&
                now_us - s->changed_us[a] >= N3_GAIN4_RECOVER_STEP_US) {
                s->atten_db[a] -= N3_GAIN4_STEP_DB;
                s->changed_us[a] = now_us;
                changed = 1;
            }
        } else {
            s->clear_since_us[a] = 0;
        }
    }
    return changed;
}

static inline void n3_gain4_agc_targets(const n3_gain4_agc_t *s, int base_db, int min_db, int out_db[4])
{
    for (int a = 0; a < 4; a++) {
        const int target = base_db - s->atten_db[a];
        out_db[a] = target < min_db ? min_db : target;
    }
}

/* When shared base gain drops by delta_db (< 0), shift per-antenna attenuation down by -delta_db
 * so antennas don't get double-attenuated by both the shared AGC and per-antenna backoff. */
static inline void n3_gain4_agc_rebase(n3_gain4_agc_t *s, int delta_db)
{
    if (delta_db >= 0) return;
    const int drop = -delta_db;
    for (int a = 0; a < 4; a++) {
        s->atten_db[a] -= drop;
        if (s->atten_db[a] <= 0) {
            s->atten_db[a] = 0;
            s->clear_since_us[a] = 0;
        }
    }
}

#endif
