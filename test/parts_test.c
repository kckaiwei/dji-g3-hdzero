/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* A chunk of 32 symbols sent in parts (ant4/hook/s2/s2_parts.h, dev.conf radio_part): every bank of 4 symbols goes out once
 * and in order, only when it is sliced and before its buffer comes round again, whatever is late.
 * And when a bank is sliced: as soon as the time allows, back to it after a hold-up, never slower than without.
 * cc -std=gnu11 -Iant4/hook/s2 -o /tmp/parts_test test/parts_test.c && /tmp/parts_test */
#include <stdio.h>
#include <stdlib.h>
#include "s2_parts.h"

#define BANKS 80000u
static int fails;
#define CHECK(c, ...) do { if (!(c) && fails++ < 20) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* busy_p: how often of 100 the transfer before is still under way; late_p: how often a bank is sliced one later */
static void run(uint32_t part, int busy_p, int late_p) {
    static uint32_t buf[3][8];                      /* which bank's symbols lie there */
    uint32_t out = 0, sliced = 0, most = 0, waits = 0;
    int behind = 0;
    for (uint32_t n = 0; n < BANKS; n++) {          /* the AP has just worked on bank n - 1, as in the loop of ap_ofdm.c */
        uint32_t done = n;
        behind = n > 0u && rand() % 100 < late_p;
        if (behind) done--;
        for (; sliced < done; sliced++) buf[(sliced >> 3) % 3u][sliced & 7u] = sliced;
        const uint32_t k = s2_parts_next(out, done, part);
        if (!k) continue;
        if (rand() % 100 < busy_p && s2_parts_may_wait(out, done)) { waits++; continue; }
        CHECK(k % part == 0u && (out >> 3) == ((out + k - 1u) >> 3), "part %u: %u banks from %u", part, k, out);
        for (uint32_t i = out; i < out + k; i++) CHECK(i < sliced && buf[(i >> 3) % 3u][i & 7u] == i, "bank %u is not there", i);
        /* what goes out now lies in its buffer until the next transfer starts: by then at most 8 banks and a chunk more */
        out += k;
        if (sliced - out > most) most = sliced - out;
    }
    while (out < sliced) { const uint32_t k = s2_parts_next(out, sliced, 1u); CHECK(k, "the rest stays"); if (!k) break; out += k; }
    CHECK(out == sliced, "sent %u of %u", out, sliced);
    CHECK(most < 16u, "%u banks behind", most);     /* 3 buffers are 24 */
    printf("part %u, busy %2d %%, late %2d %%: waited %u times, at most %u banks behind\n", part, busy_p, late_p, waits, most);
}

/* The loop of ap_ofdm.c with a clock: a bank is complete every 4224 samples; dsp, ap, slice: what the three take in us, a tenth more
 * at times, and jam times of 1000 five times as long. how: 0 sliced with a later batch only, 1 s2_parts_early, 2 s2_parts_soon too.
 * Returns the time from a bank's end on the air to its USB transfer; own: % of the banks sliced after their own work */
static double clocked(int how, double dsp, double ap, double slice, int jam, double *own, double *behind) {
    const double BANK = 4224.0;
    static uint32_t buf[3][8];
    double t = 0, sum = 0, worst = 0;
    uint32_t out = 0, sliced = 0, worked = 0, soon_n = 0;       /* banks 0 .. worked-1 went through the AP, 0 .. sliced-1 are sliced */
    uint32_t took_dsp = 0, took_ap = 0, took_slice = 0;
#define US(x) ((x) * 27.0 * (rand() % 1000 < jam ? 5.0 : 1.0 + rand() % 100 * 0.001))
#define CYC(s) ((uint32_t)((s) * 416.0 / 27.0))
#define SLICE(n) do { CHECK((n) == sliced && (n) < worked, "bank %u sliced after %u", (n), sliced); buf[((n) >> 3) % 3u][(n) & 7u] = (n); sliced = (n) + 1u; } while (0)
    for (uint32_t n = 0; n < BANKS; n++) {
        if (t < (n + 1) * BANK) t = (n + 1) * BANK;
        double d = US(dsp), a = 0;
        const int with = n > 1u && sliced < n - 1u;
        if (with) { SLICE(n - 2u); d += US(slice); }            /* before its place is used again */
        if (worked < n) { a = US(ap); worked = n; took_ap = s2_parts_took(took_ap, CYC(a)); }
        if (a > d) d = a;
        t += d;
        if (!with) took_dsp = s2_parts_took(took_dsp, CYC(d));
        else {
            const uint32_t both = s2_parts_took(0u, CYC(d)), only = both > took_slice ? both - took_slice : 0u;
            took_dsp = only >= took_dsp ? only : took_dsp - (took_dsp - only + 15u) / 16u;
        }
        uint32_t done = n;
        const uint32_t there = t < (n + 1) * BANK ? 0u : (uint32_t)(t - (n + 1) * BANK);      /* of bank n + 1 */
        const int soon = how > 1 && took_ap && s2_parts_soon(there, took_dsp, took_ap, took_slice, 4224u, sliced < n);
        if (soon || (how && s2_parts_early(there, took_dsp, took_slice, 4224u))) {
            if (sliced < n) { const double s = US(slice); t += s; SLICE(n - 1u); took_slice = s2_parts_took(took_slice, CYC(s)); }
        } else if (sliced < n) { done--; took_slice = s2_parts_forget(took_slice); }
        if (soon) {
            const double a1 = US(ap), s = US(slice);
            t += a1 + s; worked = n + 1u; SLICE(n);
            took_ap = s2_parts_took(took_ap, CYC(a1)); took_slice = s2_parts_took(took_slice, CYC(s));
            soon_n++; done++;
        }
        const uint32_t k = s2_parts_next(out, done, 1u);
        for (uint32_t i = out; i < out + k; i++) {
            CHECK(i < sliced && buf[(i >> 3) % 3u][i & 7u] == i, "clocked: bank %u is not there", i);
            sum += t - (i + 1) * BANK;
        }
        out += k;
        if (t - (n + 1) * BANK > worst) worst = t - (n + 1) * BANK;
        CHECK(sliced - out < 16u, "clocked: %u banks behind", sliced - out);
    }
    *behind = worst / 27.0;
    *own = soon_n * 100.0 / BANKS;
    return sum / out / 27.0;
}

int main(void) {
    CHECK(!s2_parts_early(0u, 0xffffffffu, 1u, 4224u) && !s2_parts_early(0u, 1u, 0xffffffffu, 4224u) && !s2_parts_early(0xffffffffu, 1u, 1u, 4224u) &&
          !s2_parts_soon(0u, 1u, 0xffffffffu, 1u, 4224u, 0), "nonsense");
    CHECK(s2_parts_soon(2200u, 2200u, 700u, 700u, 4224u, 1) && !s2_parts_soon(2900u, 2900u, 700u, 700u, 4224u, 0) &&
          s2_parts_early(2900u, 2900u, 700u, 4224u) && !s2_parts_early(3300u, 3300u, 700u, 4224u), "time");
    CHECK(s2_parts_took(100u, 416u * 10u) == 271u && s2_parts_took(271u, 0u) < 271u && s2_parts_took(1u, 0xffffffffu) == 27000u &&
          s2_parts_forget(0u) == 0u && s2_parts_forget(1u) == 0u, "times");
    /* us a bank: dsp, ap, slicing; how it is to be sliced when nothing is in the way */
    static const struct { double dsp, ap, slice; int as; } T[] = { { 70, 20, 14, 2 }, { 80, 25, 20, 2 }, { 90, 24, 14, 1 }, { 95, 28, 20, 1 },
        { 105, 24, 14, 1 }, { 105, 60, 34, 0 }, { 119, 40, 25, 0 }, { 60, 100, 14, 1 } };
    puts("from a bank's end on the air to its USB transfer, us (at most so far behind); % after their own work\n"
         " dsp  ap slice jams |  with a later batch |     radio_part |  and radio_soon");
    for (int jam = 0; jam <= 2; jam++) for (unsigned i = 0; i < sizeof T / sizeof T[0]; i++) {
        double at[3], own[3], far[3];
        for (int how = 0; how < 3; how++) at[how] = clocked(how, T[i].dsp, T[i].ap, T[i].slice, jam, &own[how], &far[how]);
        printf("%4.0f %3.0f %5.0f %4d | %12.0f (%4.0f) | %7.0f (%4.0f) | %7.0f (%4.0f) %3.0f %%\n", T[i].dsp, T[i].ap, T[i].slice, jam,
               at[0], far[0], at[1], far[1], at[2], far[2], own[2]);
        for (int how = 1; how < 3; how++) {
            CHECK(at[how] < at[how - 1] + 5, "slower than without it");
            CHECK(far[how] < 2000, "the ring of 2427 us is nearly over");
        }
        if (T[i].as) CHECK(at[1] < at[0] - (jam ? 50 : 120), "radio_part: there is time, and it is not used");
        if (T[i].as > 1) CHECK(own[2] > (jam ? 50 : 90) && at[2] < at[1] - 70, "radio_soon: there is time, and it is not used");
        else CHECK(own[2] < 10, "radio_soon: there is no time, and it is tried");
    }
    for (uint32_t part = 1; part <= 4u; part *= 2u) for (int busy = 0; busy < 100; busy += 33) for (int late = 0; late < 60; late += 25) run(part, busy, late);
    printf(fails ? "FAIL %d\n" : "ok\n", fails);
    return fails != 0;
}
