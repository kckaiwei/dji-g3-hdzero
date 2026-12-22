/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*   cc -O2 -std=gnu11 -Iview -o t_n3_gain test/n3_gain_agc_test.c && ./t_n3_gain */
#include <assert.h>
#include "n3_gain_agc.h"

int main(void)
{
    n3_gain4_agc_t s;
    n3_gain4_agc_reset(&s);

    assert(n3_gain4_agc_step(&s, 1u << 2, 1000000u));
    assert(s.atten_db[2] == 2);
    assert(s.atten_db[0] == 0 && s.atten_db[1] == 0 && s.atten_db[3] == 0);

    assert(!n3_gain4_agc_step(&s, 1u << 2, 1100000u));
    assert(n3_gain4_agc_step(&s, 1u << 2, 1300000u));
    assert(s.atten_db[2] == 4);

    assert(!n3_gain4_agc_step(&s, 0u, 1500000u));
    assert(!n3_gain4_agc_step(&s, 0u, 2400000u));
    assert(n3_gain4_agc_step(&s, 0u, 2500000u));
    assert(s.atten_db[2] == 2);

    n3_gain4_agc_reset(&s);
    for (uint64_t now = 1000000u; s.atten_db[0] < N3_GAIN4_MAX_ATTEN_DB; now += N3_GAIN4_BACKOFF_US)
        n3_gain4_agc_step(&s, 1u, now);
    assert(s.atten_db[0] == N3_GAIN4_MAX_ATTEN_DB);

    int gains[4];
    n3_gain4_agc_targets(&s, -35, -40, gains);
    assert(gains[0] == -40);
    assert(gains[1] == -35 && gains[2] == -35 && gains[3] == -35);

    /* Rebasing after a shared AGC drop avoids double-attenuating backed-off antennas. */
    n3_gain4_agc_reset(&s);
    s.atten_db[0] = 12;
    s.atten_db[1] = 6;
    s.atten_db[2] = 0;
    s.clear_since_us[1] = 2000000u;
    n3_gain4_agc_rebase(&s, -9);
    assert(s.atten_db[0] == 3);
    assert(s.atten_db[1] == 0 && s.clear_since_us[1] == 0);
    assert(s.atten_db[2] == 0);
    return 0;
}
