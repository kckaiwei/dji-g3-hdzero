/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* How far from the best possible the 4-antenna DSP engine is with a weak signal. The radio chip's own C sources
 * (pilots, tracking, weights that follow, level, slicer) run on made-up 720p60 symbols through four fading antennas,
 * and their wrong cells are counted next to those of a receiver that knows the channel exactly ("genie"). The dB between
 * the two at the same share of wrong cells is what better software could still win at that point.
 *
 *   cc -O2 -std=gnu11 -Iview -Igen -c view/ofdm_rx_dsp.c view/ofdm_tables.c view/ofdm_datalink.c view/ofdm_blocks.c
 *   g++ -O2 -std=gnu++17 -fpermissive -w -DS2_CP_FOLLOW_FAST=1 -Iant4/hook/s2 -Iview -o t test/range_sim.cpp ofdm_*.o -lm
 * (add -DSIM_REFINE for "Faster + corrected"; for "Steadier (short) + corrected" also -DSIM_DELAY=2 -DSIM_EVERY=2
 * -DSIM_LEAD=2 -DS2_CP_FOLLOW_EVERY2=1 -DS2_FOLLOW2_LEAD=1u -DS2_FOLLOW2_SPAN=0u)
 *   ./t <dB from> <dB to> <step> <Doppler Hz> <banks> [LSB: noise rms of one antenna in the 8-bit samples, 0: no rounding]
 *
 * The packets also go through the viewer's half (ofdm_dsp_push): "pictures" is the share that came out, "blocks broken" the
 * luma blocks with a wrong bit in their length codes, before Glitch cleanup.
 * dB is the mean signal to noise of one antenna over the occupied carriers. */
#define _Static_assert static_assert
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <vector>
extern "C" {
#include "ofdm_tables.h"
#include "ofdm_rx_dsp.h"
}
#include "s2_ofdm_demod.h"
#include "s2_cp_mrc.h"
#include "s2_cp_follow2.h"
#ifdef SIM_REFINE               /* "corrected" */
#include "s2_ofdm_refine.h"
#endif
#ifndef SIM_DELAY               /* banks that the symbols wait for their weights ("Steadier": 3, "Steadier (short)": 2) */
#define SIM_DELAY 0
#endif
#ifndef SIM_LEAD
#define SIM_LEAD 3          /* banks from the pilots to the first use of the weights */
#endif
#ifndef SIM_EVERY
#define SIM_EVERY 3
#endif
typedef std::complex<float> cf;
static const float PI2 = 6.2831853f;

static void fft(cf *x, bool inv) {
    static cf w[512]; static int rev[1024]; static bool init = false;
    if (!init) {
        for (int i = 0; i < 512; i++) w[i] = std::polar(1.0f, -PI2 * i / 1024.0f);
        for (int i = 0; i < 1024; i++) { int r = 0; for (int b = 0; b < 10; b++) r |= ((i >> b) & 1) << (9 - b); rev[i] = r; }
        init = true;
    }
    for (int i = 0; i < 1024; i++) if (rev[i] > i) std::swap(x[i], x[rev[i]]);
    for (int len = 2; len <= 1024; len <<= 1)
        for (int i = 0; i < 1024; i += len)
            for (int j = 0; j < len / 2; j++) {
                cf t = w[j * (1024 / len)];
                if (inv) t = std::conj(t);
                const cf v = x[i + j + len / 2] * t;
                x[i + j + len / 2] = x[i + j] - v;
                x[i + j] += v;
            }
}

/* What the transmitter sends besides the cells: the two sequences that every real one has (SEQ_NEG in ofdm_rx_dsp.c) */
static const uint32_t SEQ[2][28] = {
    { 0x7faf0a14u, 0x9363d294u, 0x2b073e69u, 0x1162841du, 0x1b3372a0u, 0x11260c0du, 0xd3b373a3u,
      0xeddae0c0u, 0x69d7cbd7u, 0x1b77dab4u, 0x076ac187u, 0x64c8d0a0u, 0x84090303u, 0xdd1beec9u,
      0x956b870eu, 0x54ec9c69u, 0x844d8b03u, 0x975fefdau, 0x79976bc3u, 0xee98241du, 0x72e0b177u,
      0xf9f2e59au, 0x163861d7u, 0x7debe689u, 0x59e78f1eu, 0xe8906087u, 0x0d0a1377u, 0x0055ea84u },
    { 0x18102264u, 0xf9fbdd99u, 0x8d20e978u, 0x040a9d12u, 0x872effc7u, 0xa54ab7c7u, 0x78d3bfd7u,
      0x91bb562cu, 0x0cb9db1cu, 0xf37edf16u, 0x44a95838u, 0xeb7efd72u, 0xbd5285a1u, 0x1a7c140au,
      0xb95818b3u, 0xe160ebddu, 0x1c12af74u, 0x99b3441au, 0x9db9f958u, 0x951a9f16u, 0x7ec7264eu,
      0xd1a3c72eu, 0x95b9db3cu, 0x6ce1428fu, 0xf3e7cf36u, 0xd5a95a3cu, 0x128624ebu, 0x00abf548u }
};
/* The pictures: random cells. What the host's half makes of them is compared with what was sent. */
struct Shown { std::vector<uint8_t> sent[4]; long pictures = 0, blocks = 0, broken = 0; bool count = false; };
static void on_picture(void *v, const uint8_t *cells, size_t n, const ofdm_mode_t *m) {
    Shown *w = (Shown *)v;
    if (!w->count) return;
    w->pictures++;
    if (m != &OFDM_MODE_720P60 && strcmp(m->name, "720p60")) { w->blocks += 10800; w->broken += 10800; return; }
    long least = 10800;
    for (const auto &t : w->sent) if (t.size()) {
        long bad = 0;
        for (size_t u = 0; u + 62 <= t.size(); u += 62) for (int h = 0; h < 2; h++) {
            /* a luma block's length codes, its first 21 bits, are the signs of its first 11 cells (dec_luma): one wrong, and all of it is */
            int x = 0;
            for (int i = 0; i < 11; i++) x |= u + h * 22 + i < n ? (cells[u + h * 22 + i] ^ t[u + h * 22 + i]) & 3 : 1;
            bad += x != 0;
        }
        least = std::min(least, bad);
    }
    w->blocks += 10800; w->broken += least;
}

struct Tap { float delay, gain; cf a[8]; float f[8]; };   /* a sum of 8 waves each: Rayleigh with a Doppler spread */

/* err: cells wrong; sign: bits wrong among the signs, which hold the blocks' headers and coarse values */
struct Result { double err, genie, sign, gsign, evm, good, shown, broken; };

static Result run(double snr_db, double fd, int banks, double lsb, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.0f, 1.0f);
    std::uniform_real_distribution<float> ud(0.0f, 1.0f);
    Tap tap[4][3];
    for (auto &ant : tap) for (int p = 0; p < 3; p++) {
        ant[p].delay = p == 0 ? 0.0f : ud(rng) * 6.0f;
        ant[p].gain = p == 0 ? 0.8f : p == 1 ? 0.5f : 0.33f;                /* sum of squares 1 */
        for (int i = 0; i < 8; i++) {
            ant[p].a[i] = std::polar(1.0f / sqrtf(8.0f), PI2 * ud(rng));
            ant[p].f[i] = (float)fd * cosf(PI2 * ud(rng));
        }
        if (p == 0) for (int i = 0; i < 8; i++) if (i) { ant[p].a[i] *= 0.35f; } else ant[p].a[i] = std::polar(0.93f, PI2 * ud(rng));  /* line of sight, mostly */
    }
    const float amp = 0.02f;                                                 /* rms of a data carrier in the FFT's Q15 */
    const float nsd = amp * powf(10.0f, -(float)snr_db / 20.0f);              /* rms of a carrier's noise */
    static struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 4);
    dem.track = 15u; dem.slip = 0u; dem.locked = 1; dem.sh = -1; dem.level = 1u;
    static uint32_t tf[S2_OFDM_GATHER_PRE_FULL_N], tq[4][S2_OFDM_GATHER_PRE_FAST_N], tp[S2_OFDM_GATHER_POST_N];
    static uint8_t half[S2_OFDM_POST_DATA_N];
    s2_ofdm_demod_build_gather_tables(&dem, tf, tq, tp, half);
    static struct s2_cp_mrc_engine eng;
    s2_cp_mrc_engine_reset(&eng, 4u, dem.sh, dem.track, dem.slip, dem.level);
    static struct s2_cp_follow2 fol;
    memset(&fol, 0, sizeof fol);
    s2_cp_follow2_reset(&fol);
    static int16_t w[8][4 * 2048], wuse[4 * 2048];
    memset(wuse, 0, sizeof wuse);
    float wg[8], wrat[8]; int wat[8];
    for (int &x : wat) x = -1;
    enum { RING = 8 };
    static int16_t ys[RING][4][4][2048], z[4][2048];
    static cf Yks[RING][4][4][889], Hss[RING][4][4][889];
    static uint8_t txr[RING][4][889], isr[RING][4][889];
    struct Held { uint8_t pp[4], ph[4], gd[4]; float c[4], g[4], bp[4]; uint32_t idx[4]; };
    static Held held[RING];
#ifdef SIM_REFINE
    static struct s2_ofdm_refine ref;
    s2_ofdm_refine_init(&ref, dem.sh, tp);
#endif
    static uint8_t gpre[4 * 4 * S2_DEM_GPRE_ANT_OFF] __attribute__((aligned(8)));
    Result r{};
    double evm = 0; long evn = 0, goods = 0, syms = 0;
    Shown pic;
    ofdm_frontend_t *host = ofdm_dsp_create(OFDM_BAND_WIDE);
    int at_sym = 0, frame = 0, from_b = 0;
    size_t at_cell = 0;
    auto new_picture = [&] { auto &t = pic.sent[frame & 3]; t.resize(ofdm_mode_stream(&OFDM_MODE_720P60)); for (auto &x : t) x = rng() & 15; at_cell = 0; };
    new_picture();
    long e_rx = 0, e_ge = 0, s_rx = 0, s_ge = 0, cells = 0;
    float phase = 0.0f;
    std::vector<cf> X(889), H[4];
    std::vector<uint8_t> tx(889);
    for (auto &h : H) h.resize(889);

    for (int b = 0; b < banks; b++) {
        uint8_t uf[4];
        Held &now = held[b % RING];
        uint8_t *pp = now.pp, *ph = now.ph, *gd = now.gd;
        float *c = now.c, *g = now.g, *bp = now.bp; uint32_t *idx = now.idx;
        auto &y = ys[b % RING]; auto &Yk = Yks[b % RING]; auto &Hs = Hss[b % RING];
        auto &txs = txr[b % RING]; auto &isd = isr[b % RING];
        float gsum = 0; int gn = 0;
        for (int f = 0; f < 4; f++) {
            const int s = 4 * b + f, tph = (4 - (s & 3)) & 3;
            const float T = s * 1056.0f / 27e6f;
            phase += nd(rng) * 0.02f;                                          /* the two oscillators' */
            const int seq = at_sym == 3 ? 1 : at_sym < 2 || (at_sym > 3 && at_sym < OFDM_MODE_720P60.picture_from) ? 0 : -1;
            for (int j = 888; j >= 0; j--) {                                   /* cells are laid from the top down */
                const int k = j - 444;
                X[j] = 0; isd[f][j] = 0;
                if (k >= -8 && k <= 3) continue;
                int pil = -1;
                for (int i = 0; i < 24; i++) if (k_s2_ofdm_pilots[i] == k) pil = i;
                if (pil >= 0) X[j] = (float)k_s2_ofdm_pilot_signs[pil] / 0.76f;
                else if ((j & 7) == 0 && ((j >> 3) & 3) == tph) X[j] = s2_cp_comb_sign(j >> 3) / 0.76f;
                else if (k >= -11 && k <= -9) X[j] = cf(rng() & 1 ? .7071f : -.7071f, rng() & 1 ? .7071f : -.7071f);
                else {
                    const bool cell = OFDM_DATA_CELL[tph][k + 513];
                    if (cell && seq >= 0) { X[j] = (SEQ[seq][j >> 5] >> (j & 31)) & 1 ? -1.0f : 1.0f; continue; }
                    unsigned v = rng();
                    if (cell && at_sym >= OFDM_MODE_720P60.picture_from && at_cell < pic.sent[frame & 3].size()) {
                        const int x = OFDM_XOR_PATTERN[tph][k + 513], fi = x >> 2, fq = x & 3;
                        v = pic.sent[frame & 3][at_cell++] ^ ((fi >= 2) | (fq >= 2) << 1 | (fi == 0 || fi == 3) << 2 | (fq == 0 || fq == 3) << 3);
                    }
                    const float a = v & 4 ? 0.8944272f : 0.4472136f, q = v & 8 ? 0.8944272f : 0.4472136f;
                    X[j] = cf(v & 1 ? a : -a, v & 2 ? q : -q) ;
                    txs[f][j] = v & 15; isd[f][j] = OFDM_DATA_CELL[tph][k + 513] ? 1 : 0;
                }
            }
            if (++at_sym >= OFDM_MODE_720P60.frame + (frame % 7 == 6)) { at_sym = 0; frame++; new_picture(); if (b >= 60 && b < banks - 6) from_b++; }  /* (the last ones: still on their way) */
            for (int a = 0; a < 4; a++) {
                static cf t[1024];
                std::fill(t, t + 1024, cf(0));
                cf g3[3];
                for (int p = 0; p < 3; p++) {
                    g3[p] = 0;
                    for (int i = 0; i < 8; i++) g3[p] += tap[a][p].a[i] * std::polar(1.0f, PI2 * tap[a][p].f[i] * T);
                    g3[p] *= tap[a][p].gain;
                }
                for (int j = 0; j < 889; j++) {
                    const int k = j - 444;
                    cf h = 0;
                    for (int p = 0; p < 3; p++) h += g3[p] * std::polar(1.0f, -PI2 * tap[a][p].delay * k / 1024.0f);
                    h *= std::polar(1.0f, phase + 0.04908738521f * (k + 1));    /* the window sits 8 samples early */
                    Hs[a][f][j] = h * amp;
                    t[s2_demod_fft_bin(j, dem.sh)] = X[j] * h * amp;
                }
                fft(t, true);                                                    /* back to samples, noise, rounding */
                /* t = sum over carriers; the FFT is taken with 1/1024, so noise of a sample is nsd * sqrt(1024) */
                const float smp = nsd * 32.0f / sqrtf(2.0f);
                /* lsb: the noise's rms (both parts together) in steps of the 8-bit samples; cut towards minus, half a step added */
                const float step = lsb > 0 ? nsd * 32.0f / (float)lsb : 0.0f;
                for (int i = 0; i < 1024; i++) {
                    cf x = t[i] + cf(nd(rng), nd(rng)) * smp;
                    if (step > 0) x = cf(std::clamp(floorf(x.real() / step), -128.0f, 127.0f) + 0.5f,
                                         std::clamp(floorf(x.imag() / step), -128.0f, 127.0f) + 0.5f) * step;
                    t[i] = x;
                }
                fft(t, false);
                for (int i = 0; i < 1024; i++) {
                    y[f][a][2 * i]     = (int16_t)std::clamp(lrintf(t[i].real() * 32.0f), -32767L, 32767L);
                    y[f][a][2 * i + 1] = (int16_t)std::clamp(lrintf(t[i].imag() * 32.0f), -32767L, 32767L);
                }
                for (int j = 0; j < 889; j++) Yk[a][f][j] = t[s2_demod_fft_bin(j, dem.sh)] * (1.0f / 1024.0f);
            }
            /* the radio's AP */
            int full = 1, good = 0, need = 0, slip = 0;
            uint8_t pred = 0;
            s2_ofdm_demod_predict_gather(&dem, 0u, &full, &pred);
            const int16_t *gp[4];
            for (int a = 0; a < 4; a++) {
                int16_t *q = (int16_t *)(void *)(gpre + f * s2_dem_gpre_sym_stride(4u) + a * S2_DEM_GPRE_ANT_OFF);
                s2_ofdm_gather_emu(y[f][a], q, full ? tf : tq[pred], full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N);
                gp[a] = q;
            }
            s2_ofdm_demod_pre_mrc_gathered_n(&dem, gp, full, pred, 1, &c[f], &g[f], &good, &ph[f], &bp[f], &need, &slip, &idx[f]);
            uf[f] = full; pp[f] = pred; gd[f] = good;
            if (good) { gsum += g[f]; gn++; }
            goods += good; syms++;
        }
        /* weights that are due */
        for (int i = 0; i < 8; i++) if (wat[i] == b) {
            memcpy(wuse, w[i], sizeof wuse);
            dem.g_baked = wg[i]; dem.weights_valid = 1; wat[i] = -1;
            if (dem.pow_avg > 1.0f) dem.pow_avg *= wrat[i] * wrat[i];
            if (dem.pil_q8_avg > 1.0f) dem.pil_q8_avg *= wrat[i];
        }
        if (dem.weights_valid && b >= SIM_DELAY) {
            const int at = (b - SIM_DELAY) % RING;
            const Held &o = held[at];
            int16_t zp[4][(S2_OFDM_GATHER_POST_N + 28) * 2];
            for (int f = 0; f < 4; f++) {
                for (int k = 0; k < 1024; k++) {
                    int32_t zr = 0, zi = 0;
                    for (int a = 0; a < 4; a++) {
                        const int32_t wr = wuse[a * 2048 + 2 * k], wi = wuse[a * 2048 + 2 * k + 1];
                        const int32_t yr = ys[at][f][a][2 * k], yi = ys[at][f][a][2 * k + 1];
                        zr = std::clamp(zr + ((wr * yr + wi * yi) >> 15), -32768, 32767);
                        zi = std::clamp(zi + ((wr * yi - wi * yr) >> 15), -32768, 32767);
                    }
                    z[f][2 * k] = zr; z[f][2 * k + 1] = zi;
                }
                s2_ofdm_gather_emu(z[f], zp[f], tp, S2_OFDM_GATHER_POST_N);
                s2_ofdm_gather_emu(z[f], zp[f] + 2 * S2_OFDM_GATHER_POST_N, tq[o.pp[f]] + 36, 28);
            }
#ifdef SIM_REFINE
            const int16_t *zs[4] = { zp[0], zp[1], zp[2], zp[3] };
            float dgs[4]; int gi[4]; uint8_t comb[4]; uint32_t fix[S2_REFINE_STEPS], zf[S2_OFDM_GATHER_POST_N];
            for (int f = 0; f < 4; f++) { dgs[f] = o.g[f] - dem.g_baked; gi[f] = o.gd[f]; comb[f] = o.ph[f] == o.pp[f] ? o.ph[f] : 0xff; }
            (void)s2_ofdm_refine_bank(&ref, 4, zs, o.c, dgs, gi, comb, fix);
#endif
            for (int f = 0; f < 4; f++) {
                struct s2_ofdm_sym_pkt pkt; struct s2_ofdm_rot_slice_params rs;
                memset(&pkt, 0, sizeof pkt); memset(&rs, 0, sizeof rs);
                const float dg = o.g[f] - dem.g_baked;
                int done = 0;
                const int16_t *zq = zp[f];
#ifdef SIM_REFINE
                done = o.gd[f] && s2_ofdm_refine_prep(&ref, &dem, f, zq, fix, o.ph[f], o.bp[f], o.idx[f], &pkt, &rs);
                if (!done) { s2_ofdm_refine_post(&ref, zq, fix, zf); zq = (const int16_t *)(const void *)zf; }
#endif
                if (!done) s2_ofdm_demod_prep_slice_dg(&dem, zq, half, o.c[f], dg, o.gd[f], o.ph[f], o.bp[f], o.idx[f], &pkt, &rs);
                /* the slope over the band, in steps of 32 carriers as the DSP does it, and the correction, in steps of 16 */
                static int16_t zz[2048];
                for (int k = 0; k < 1024; k++) {
                    const float turn = -dg * 32.0f * (k < 512 ? k / 32 : (k - 544) / 32);
                    cf v = cf(z[f][2 * k], z[f][2 * k + 1]) * std::polar(1.0f, turn);
#ifdef SIM_REFINE
                    const uint32_t x = fix[s2_refine_step(k)];
                    v *= cf((int16_t)x, -(float)((int32_t)x >> 16)) * (1.0f / 32768.0f);
#endif
                    zz[2 * k] = lrintf(v.real()); zz[2 * k + 1] = lrintf(v.imag());
                }
                uint8_t nib[448];
                s2_ofdm_rot_slice_emu(zz, &rs, nib);
                ofdm_dsp_push(host, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15, pkt.band_pwr, pkt.dl_iq, nib, on_picture, &pic);
                if (b < 60) continue;
                pic.count = true;
                evm += pkt.evm_q15 / 32768.0; evn++;
                for (int j = 0; j < 889; j++) if (isr[at][f][j]) {
                    const int got = (nib[j >> 1] >> (4 * (j & 1))) & 15, want = txr[at][f][j];
                    cells++;
                    e_rx += got != want;
                    s_rx += __builtin_popcount((got ^ want) & 3);
                    cf m = 0; float p = 1e-12f;
                    for (int a = 0; a < 4; a++) { m += std::conj(Hss[at][a][f][j]) * Yks[at][a][f][j]; p += std::norm(Hss[at][a][f][j]); }
                    m /= p;
                    const int ge = (m.real() >= 0) | (m.imag() >= 0) << 1 | (fabsf(m.real()) > 0.67082f) << 2 | (fabsf(m.imag()) > 0.67082f) << 3;
                    e_ge += ge != want;
                    s_ge += __builtin_popcount((ge ^ want) & 3);
                }
            }
        }
        /* the radio's CP */
        s2_cp_follow2_bank(&fol, b, gpre, 4u, uf, pp, ph, gd, c, g, 0, 0);
        const int n_good = gd[0] + gd[1] + gd[2] + gd[3];
        if (fol.on && n_good >= 2 && b % SIM_EVERY == 0) {
            int i = 0; while (i < 7 && wat[i] >= 0) i++;
            const float n4[4] = { dem.noise[0], dem.noise[1], dem.noise[2], dem.noise[3] };
            s2_cp_follow2_weights(&fol, &eng, gn ? gsum / gn : dem.last_g, dem.clip_mask, n4, w[i], 0, 0);
#ifdef S2_CP_FOLLOW_EVERY2
            s2_cp_follow2_write(&fol, &eng, w[i], 0, 0);
#endif
            wg[i] = eng.g_baked; wrat[i] = eng.last_w_ratio; wat[i] = b + (dem.weights_valid ? SIM_LEAD : 1);
        }
    }
    if (cells) {
        r.err = (double)e_rx / cells; r.genie = (double)e_ge / cells; r.evm = 10 * log10(evm / evn);
        r.sign = 0.5 * s_rx / cells; r.gsign = 0.5 * s_ge / cells;
    }
    r.good = (double)goods / syms;
    r.shown = from_b ? std::min(1.0, (double)pic.pictures / from_b) : 0;
    r.broken = pic.blocks ? (double)pic.broken / pic.blocks : 1;
    ofdm_dsp_destroy(host);
    return r;
}

int main(int argc, char **argv) {
    const double lo = argc > 1 ? atof(argv[1]) : 0, hi = argc > 2 ? atof(argv[2]) : 12, st = argc > 3 ? atof(argv[3]) : 2;
    const double fd = argc > 4 ? atof(argv[4]) : 20, lsb = argc > 6 ? atof(argv[6]) : 0;
    const int banks = argc > 5 ? atoi(argv[5]) : 600;
    printf("Doppler %.0f Hz, 8-bit noise rms %.1f\n  dB/ant  wrong cells (genie)     wrong signs (genie)       evm   locked  pictures  blocks broken\n", fd, lsb);
    for (double s = lo; s <= hi + 1e-9; s += st) {
        double e = 0, g = 0, v = 0, k = 0, q = 0, qg = 0, sh = 0, br = 0; const int seeds = 6;
        for (int i = 0; i < seeds; i++) {
            const Result r = run(s, fd, banks, lsb, 1000u + i);
            e += r.err; g += r.genie; v += r.evm; k += r.good; q += r.sign; qg += r.gsign; sh += r.shown; br += r.broken;
        }
        printf("  %5.1f   %7.3f %% (%7.3f %%)   %7.4f %% (%7.4f %%)   %5.1f   %5.1f %%  %5.1f %%  %7.2f %%\n", s, 100 * e / seeds, 100 * g / seeds,
               100 * q / seeds, 100 * qg / seeds, v / seeds, 100 * k / seeds, 100 * sh / seeds, 100 * br / seeds);
        fflush(stdout);
    }
}
