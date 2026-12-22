/* dsp_watch_test: the 4-antenna DSP watchdog on slice patterns taken from flight logs.
 * cc -std=gnu11 -Iview test/dsp_watch_test.c -o /tmp/dsp_watch_test && /tmp/dsp_watch_test */
#include <stdio.h>
#include <string.h>
#include "dsp_watch.h"

/* S stuck (strong band, symbols carry nothing), N a slice cut by a demod restart (few symbols measured),
 * H healthy, Q silence (no transmitter), F fade (weak band, bad symbols) */
static void slice(dsp_watch_t *w, char c) {
    const int n = c == 'N' ? 40 : 6000;
    for (int i = 0; i < n; i++) {
        switch (c) {
        case 'S': dw_sym(w, 4.0f, i % 10 < 4, 0.45); break;
        case 'N': dw_sym(w, 4.0f, 0, 0.45); break;
        case 'H': dw_sym(w, 2.0f, 1, 0.02); break;
        case 'Q': dw_sym(w, 0.1f, i % 100 >= 89, i % 3 ? 0.0 : 1.2); break;
        case 'F': dw_sym(w, 0.3f, i % 2, 0.5); break;
        }
    }
}

/* first slice at which it fires, -1 if never */
static int play(const char *p) {
    dsp_watch_t w;
    uint64_t t = 0;
    dw_start(&w, t);
    t += DW_QUIET_US;                       /* past the quiet time after a start */
    w.t0 = t;
    for (int i = 0; p[i]; i++) {
        slice(&w, p[i]);
        t += DW_SLICE_US;
        if (dw_tick(&w, t)) return i;
    }
    return -1;
}

/* watch_storm: per slice R storm (resets, no picture, band -4 dB), B resets with broken pictures (error -7 dB),
 * P a good picture shown, Z resets at noise (-12 dB), H healthy, F a fade (resets, good error, pictures); slices of 400 symbols at 250 ms. Returns the slice that fired and how, or -1 */
static int play_storm(const char *pat, int on, int *kind) {
    dsp_watch_t w = { .storm_on = on };
    uint64_t t = 0, shown = 0;
    dw_start(&w, t);
    for (int k = 0; k < 12; k++) { t += DW_SLICE_US; w.shown = ++shown; dw_tick(&w, t); }      /* past the quiet start */
    for (int i = 0; pat[i]; i++) {
        const char c = pat[i];
        for (int j = 0; j < 400; j++) {
            const float pw = c == 'Z' ? 0.063f : c == 'H' || c == 'P' || c == 'F' ? 1.0f : 0.4f;
            const double err = c == 'H' || c == 'P' || c == 'F' ? 0.02 : c == 'B' ? 0.2 : 0.0;
            dw_sym(&w, pw, c == 'H' || c == 'P' || c == 'F', err);
            if ((c == 'R' || c == 'Z' || c == 'B' || c == 'F') && j % 150 == 0) dw_reset(&w);
        }
        if (c == 'H' || c == 'P' || c == 'B' || c == 'F') shown += 15;
        w.shown = shown;
        t += DW_SLICE_US;
        const int r = dw_tick(&w, t);
        if (r) { *kind = r; return i; }
    }
    return -1;
}

int main(void) {
    int bad = 0;
    struct { const char *name, *pat; int on, fire; } sc[] = {
        { "storm, on", "HHRRRRRRRR", 1, 1 },
        { "storm, off", "HHRRRRRRRRRRRR", 0, 0 },
        { "storm with a picture every 0.5 s", "RPRPRPRPRPRPRPRP", 1, 0 },
        { "storm, a picture each second", "RRRPRRRPRRRP", 1, 1 },
        { "real loss at noise", "ZZZZZZZZZZZZZZZZ", 1, 0 },
        { "resets, broken pictures coming", "HHBBBBBBBB", 1, 1 },
        { "broken pictures, off", "HHBBBBBBBBBBBB", 0, 0 },
        { "resets but good pictures", "FFFFFFFFFFFFFFFF", 1, 0 },
        { "1 s of broken, then healthy", "BBBHHHHHHHHH", 1, 0 },
        { "healthy", "HHHHHHHHHHHHHHHH", 1, 0 },
    };
    for (unsigned i = 0; i < sizeof sc / sizeof sc[0]; i++) {
        int kind = 0;
        const int at = play_storm(sc[i].pat, sc[i].on, &kind), ok = (at >= 0) == sc[i].fire && (at < 0 || kind == 2);
        printf("%-34s %s (fires at slice %d, kind %d)\n", sc[i].name, ok ? "ok" : "WRONG", at, kind);
        bad += !ok;
    }
    struct { const char *name, *pat; int fire; } c[] = {
        /* 20795-807: restarts 2..6 per 2 s, gain stuck at +41..+45 dB */
        { "stuck, 2 restarts/2 s", "SSSNSSSNSSSNSSSNSSSNSSSN", 1 },
        { "stuck, 4 restarts/2 s", "SNSNSNSNSNSNSNSNSNSNSNSN", 1 },
        { "stuck, 6 restarts/2 s", "SNNSNNNSNNSNNNSNNSNNNSNNSNNNSNNS", 1 },
        /* 20481-84, 20494-95: stuck between restarts, about 3 of 8 slices cut */
        { "stuck, 3 restarts/2 s", "SSNSNSSNSSNSNSSNSSNSNSSN", 1 },
        { "stuck, no restart", "SSSSSSSS", 1 },
        { "healthy", "HHHHHHHHHHHHHHHHHHHHHHHH", 0 },
        { "healthy with restarts", "HNHHNHNHHHNHHNHNHHHNHHNH", 0 },
        { "silence", "QQQQQQQQQQQQQQQQQQQQQQQQ", 0 },
        { "fade", "FFFFFFFFFFFFFFFFFFFFFFFF", 0 },
        { "fade into silence and back", "HHFFFQQQQQQQQNNFFHHHHHHH", 0 },
        { "short stuck bursts", "SSSSHHHHSSSSHHHHSSSSHHHHSSSSHHHH", 0 },
        { "one in three stuck", "SHHSHHSHHSHHSHHSHHSHHSHH", 0 },
    };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        const int at = play(c[i].pat), ok = (at >= 0) == c[i].fire;
        printf("%-28s %s (fires at slice %d)\n", c[i].name, ok ? "ok" : "WRONG", at);
        bad += !ok;
    }
    printf("%s\n", bad ? "FAIL" : "all ok");
    return bad != 0;
}
