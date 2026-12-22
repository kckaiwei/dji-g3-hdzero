/* SPDX-License-Identifier: GPL-2.0-or-later */
/* "DSP 4 antennas (upstream)", earlynerd's firmware of 67d9f44, and ours of e607670 (ant4/): their packets carry the share on
 * the axes (flag 0x20), which the view reads. With ours (the flag without ofdm_dsp_set_upstream) the limits of his e607670
 * apply (BAD_SYM_PIL, BAD_SEQ_PIL); the pictures of a good signal are the same.
 * cc -Wall -Wextra -Iview -Igen -o t test/upstream_host_test.c view/ofdm_datalink.c view/ofdm_tables.c view/ofdm_blocks.c -lm && ./t */
#include "../view/ofdm_rx_dsp.c"
#include <stdio.h>

#define PICS  16
#define AT    9                 /* the picture something happens to */
static int fails;
#define CHECK(x) do { if (!(x)) { printf("%d: %s\n", __LINE__, #x); fails++; } } while (0)

static uint8_t sent[PICS][334800];
static int came[PICS], wrong[PICS], frames;
static uint64_t sum;            /* of everything that came, in order */
static uint32_t rnd = 1;
static uint32_t rn(void) { rnd ^= rnd << 13; rnd ^= rnd >> 17; rnd ^= rnd << 5; return rnd; }

static void on_frame(void *ctx, const uint8_t *c, size_t n, const ofdm_mode_t *m) {
    (void)ctx; (void)m;
    frames++;
    for (size_t i = 0; i < n; i++) sum = sum * 31u + c[i];
    int best = 0, least = 1 << 30;
    for (int p = 0; p < PICS; p++) {
        int e = 0;
        for (int i = 0; i < 2000; i++) e += (c[i] & 15) != sent[p][i];
        if (e < least) { least = e; best = p; }
    }
    if (least > 200) return;
    came[best] = 1;
    for (size_t i = 0; i < n && i < 334800; i++) wrong[best] += (c[i] & 15) != sent[best][i];
}

typedef struct {
    int axes;       /* the packets carry flag 0x20 and the share on the axes */
    int junk;       /* or flag 0x20 and anything in that field */
    int upstream;   /* ofdm_dsp_set_upstream */
    int weak;       /* picture AT: its header not received, its symbols at -11.5 dB */
} what_t;

static ofdm_dsp_count_t run(what_t w) {
    static uint8_t nib[448], code[896];
    const int16_t dl[6] = { 0 };
    memset(came, 0, sizeof came); memset(wrong, 0, sizeof wrong);
    frames = 0; sum = 0; rnd = 7;
    ofdm_frontend_t *fe = ofdm_dsp_create(OFDM_BAND_WIDE);
    ofdm_dsp_set_upstream(fe, w.upstream);
    uint32_t idx = 0;
    int ph = 0, at = 0, tail = -1;
    for (int p = 0; p < PICS; p++) {
        const int len = 426 + (p % 7 == 6);
        int before = at;
        at = 0;
        for (int k = 0; k < len; k++, idx++, ph = (ph + 3) & 3) {
            const int pic = k >= 17, last = k == 2 && tail >= 0, lost = w.weak && p == AT && k < 17 && k != 2;
            for (int i = 0; i < OFDM_EQ_NB; i++) code[i] = rn() & 15;
            if (pic || last) {
                const uint8_t *from = sent[last ? tail : p];
                int *n = last ? &before : &at;
                for (int i = 0; i < g_lay.n_cell[ph] && *n < 334800; i++, (*n)++)
                    code[g_lay.cell[ph][i] - B0] = from[*n] ^ g_lay.gx_cell[ph][i];
            } else if (k != 2 && !lost) {
                for (int i = 0; i < OFDM_EQ_NB; i++)
                    code[i] = (uint8_t)(4 | (code[i] & 2) | g_seq[k == 3 ? SEQ_SYNC : SEQ_FILL][i]);
            }
            for (int i = 0; i < 448; i++) nib[i] = (uint8_t)(code[2 * i] | code[2 * i + 1] << 4);
            const int head = !pic && !last;
            uint16_t field = 8192;
            uint8_t flags = lost ? 0x12 : 0x13;
            if (w.axes) { flags |= 0x20; field = (uint16_t)(int16_t)(head && !lost ? 31800 : (int)(rn() % 3000) - 1500); }
            if (w.junk) { flags |= 0x20; field = (uint16_t)rn(); }
            const uint16_t evm = lost ? 60000 : w.weak && p == AT ? 2300 : 300;    /* 2300: 0.070, -11.5 dB */
            ofdm_dsp_push(fe, idx, (uint8_t)ph, flags, field, evm, 1.0f, dl, nib, on_frame, NULL);
        }
        tail = p;
    }
    ofdm_dsp_count_t c;
    ofdm_dsp_count(fe, &c);
    ofdm_dsp_destroy(fe);
    return c;
}

static int all_came(void) {
    int n = 0;
    for (int p = 3; p < PICS - 1; p++) n += came[p] && !wrong[p];
    return n == PICS - 4;
}

int main(void) {
    for (int p = 0; p < PICS; p++) for (int i = 0; i < 334800; i++) sent[p][i] = rn() & 15;
    layout_init();
    setenv("OFDM_SEQ", "1", 1);

    run((what_t){ 0 });                                     /* our firmware: all pictures */
    const uint64_t ours = sum; const int ours_n = frames;
    CHECK(all_came());
    run((what_t){ .junk = 1 });                             /* the flag and the field: nothing changes without the setting */
    CHECK(sum == ours && frames == ours_n);
    run((what_t){ .axes = 1 });
    CHECK(sum == ours && frames == ours_n);
    run((what_t){ .upstream = 1 });                         /* the setting with packets as ours: the same */
    CHECK(sum == ours && frames == ours_n);
    run((what_t){ .axes = 1, .upstream = 1 });              /* upstream's packets, read as his view does: the same pictures */
    CHECK(all_came() && frames == ours_n);

    /* a picture whose header was lost, received at -11.5 dB: begun on schedule, it was given up as more than half its
     * symbols were worse than -13 dB; with upstream's -10.7 dB while the sequences are known it comes */
    run((what_t){ .weak = 1 });
    CHECK(!came[AT] && came[AT - 1] && came[AT + 1]);
    run((what_t){ .weak = 1, .axes = 1 });                  /* ours of e607670: -9.4 dB while the sequences are known */
    CHECK(came[AT] && !wrong[AT] && came[AT - 1] && came[AT + 1]);
    run((what_t){ .weak = 1, .axes = 1, .upstream = 1 });
    CHECK(came[AT] && !wrong[AT] && came[AT - 1] && came[AT + 1]);
    setenv("OFDM_SEQ", "0", 1);                             /* without the sequences: as before */
    run((what_t){ .weak = 1, .axes = 1, .upstream = 1 });
    CHECK(!came[AT]);
    run((what_t){ .weak = 1, .axes = 1 });                  /* ours: -11.9 dB on schedule, worse than that at -11.5 dB */
    CHECK(!came[AT]);
    printf(fails ? "%d FAILED\n" : "upstream_host: ok\n", fails);
    return fails != 0;
}
