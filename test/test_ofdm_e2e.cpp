/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Host end-to-end verification of mods/open_ofdm's C11 OpenOFDM decoder against fpvDROID's
 * synthetic OpenOFDM transmitter (fpvDROID/native/tools/hdz_tx.h):
 *   0. the channel table against fpvDROID's (native/dsp/spectrum.h)
 *   1. 40 MS/s 540p60 Narrowband (17 MS/s OFDM) + VTX status packet
 *   2. 40 MS/s 720p60 Wideband (27 MS/s OFDM) + VTX status packet
 *   3. Sparrow2 bw=5 simulation: 30.72 MS/s -> 3:2 shadd16 decimation -> 20.48 MS/s IQ44 -> C11 decoder!
 */
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <complex>
#include <cctype>
#include <algorithm>
#include <vector>

#include "hdz_tx.h"
#include "spectrum.h"

extern "C" {
#include "ofdm_blocks.h"
#include "ofdm_channels.h"
#include "ofdm_frontend.h"
#include "ofdm_iq.h"
#include "ofdm_nv12_qa.h"
#include "iq_pack.h"
#include "../hook/ap_mrc4.h"
#define CP_OFDM27_NEED_S8
#include "../hook/cp_ofdm27.h"
}
#include "../hook/s2/s2_ofdm_demod.h"

struct CheckCtx {
    int frames = 0;
    int w = 0, h = 0;
    const char *mode_name = nullptr;
    std::vector<uint8_t> rgbx;
    std::vector<uint8_t> nv12_y, nv12_uv;
    std::vector<uint8_t> row_y, row_uv;
    int row_stride = 0;
    const ofdm_mode_t *row_mode = nullptr;
    int row_mismatches = 0;
    int bar_checks_ok = 0;
};

static void on_row_check(void *vctx, int row, const uint8_t *row_cells, size_t n_cells, const ofdm_mode_t *mode) {
    auto *ctx = static_cast<CheckCtx *>(vctx);
    int stride = mode->w;
    if (row == 0 || ctx->row_mode != mode) {
        ctx->row_mode = mode;
        ctx->row_stride = stride;
        ctx->row_y.assign(size_t(stride) * size_t(mode->h), 0);
        ctx->row_uv.assign(size_t(stride) * size_t(mode->h / 2), 0);
    }
    ofdm_decode_row_nv12(mode, row_cells, n_cells, row, ctx->row_y.data(), ctx->row_uv.data(), stride);
}

static void on_frame_check(void *vctx, const uint8_t *cells, size_t n_cells, const ofdm_mode_t *mode) {
    auto *ctx = static_cast<CheckCtx *>(vctx);
    ctx->frames++;
    ctx->w = mode->w;
    ctx->h = mode->h;
    ctx->mode_name = mode->name;

    ctx->rgbx.resize(size_t(mode->w) * size_t(mode->h) * 4u);
    ofdm_decode_frame_rgbx(mode, cells, n_cells, ctx->rgbx.data());

    /* Also verify NV12 output matches Y luma of RGBX */
    int stride = mode->w;
    ctx->nv12_y.resize(size_t(stride) * size_t(mode->h));
    ctx->nv12_uv.resize(size_t(stride) * size_t(mode->h / 2));
    ofdm_decode_frame_nv12(mode, cells, n_cells, ctx->nv12_y.data(), ctx->nv12_uv.data(), stride);
    if (!ctx->row_y.empty() && ctx->row_mode == mode) {
        const size_t rc = ofdm_mode_row_cells(mode);
        if (n_cells >= size_t(mode->rows) * rc) {
            if (ctx->row_y != ctx->nv12_y || ctx->row_uv != ctx->nv12_uv) ctx->row_mismatches++;
        }
    }

    /* Sample middle of the 8 color bars at row y = mode->h / 4:
     * bar 0: grey (191,191,191), bar 1: yellow (191,191,0), bar 2: cyan (0,191,191),
     * bar 3: green (0,191,0), bar 4: magenta (191,0,191), bar 5: red (191,0,0),
     * bar 6: blue (0,0,191), bar 7: black (0,0,0) */
    static const int exp_rgb[8][3] = {
        {191,191,191}, {191,191,0}, {0,191,191}, {0,191,0},
        {191,0,191},   {191,0,0},   {0,0,191},   {0,0,0}
    };
    int y = mode->h / 4;
    int ok = 1, compared = 0;
    for (int b = 0; b < 8; b++) {
        int x = b * (mode->w / 8) + (mode->w / 16);
        const uint8_t *p = &ctx->rgbx[(size_t(y) * size_t(mode->w) + size_t(x)) * 4u];
        int dr = std::abs(int(p[0]) - exp_rgb[b][0]);
        int dg = std::abs(int(p[1]) - exp_rgb[b][1]);
        int db = std::abs(int(p[2]) - exp_rgb[b][2]);
        if (dr > 25 || dg > 25 || db > 25) {
            if (std::getenv("OFDM_DEBUG_BARS"))
                std::printf("  frame %d bar %d got=(%u,%u,%u) exp=(%d,%d,%d)\n",
                            ctx->frames, b, p[0], p[1], p[2], exp_rgb[b][0], exp_rgb[b][1], exp_rgb[b][2]);
            ok = 0;
        }
        /* NV12 has one colour for 2x2 pixels, so it can only be compared where RGBX has the same four: in a block broken by
         * a bit error the colour changes from pixel to pixel */
        int lo[3] = { 255, 255, 255 }, hi[3] = { 0, 0, 0 };
        for (int k = 0; k < 4; k++) {
            const uint8_t *q = &ctx->rgbx[(size_t((y & ~1) + (k >> 1)) * size_t(mode->w) + size_t((x & ~1) + (k & 1))) * 4u];
            for (int c = 0; c < 3; c++) { lo[c] = std::min(lo[c], int(q[c])); hi[c] = std::max(hi[c], int(q[c])); }
        }
        if (hi[0] - lo[0] > 4 || hi[1] - lo[1] > 4 || hi[2] - lo[2] > 4) continue;
        compared++;
        const double yn = double(ctx->nv12_y[size_t(y) * size_t(stride) + size_t(x)]);
        const double cbn = double(ctx->nv12_uv[size_t(y / 2) * size_t(stride) + size_t(x & ~1)]) - 128.0;
        const double crn = double(ctx->nv12_uv[size_t(y / 2) * size_t(stride) + size_t(x & ~1) + 1]) - 128.0;
        const int nr = std::clamp(int(std::lround(yn + 1.402 * crn)), 0, 255);
        const int ng = std::clamp(int(std::lround(yn - 0.344 * cbn - 0.714 * crn)), 0, 255);
        const int nb = std::clamp(int(std::lround(yn + 1.772 * cbn)), 0, 255);
        if (std::abs(nr - int(p[0])) > 6 || std::abs(ng - int(p[1])) > 6 || std::abs(nb - int(p[2])) > 6) {
            if (std::getenv("OFDM_DEBUG_BARS"))
                std::printf("  frame %d bar %d nv12=(%d,%d,%d) rgbx=(%u,%u,%u)\n",
                            ctx->frames, b, nr, ng, nb, p[0], p[1], p[2]);
            ctx->row_mismatches++;
        }
    }
    if (compared < 6) ctx->row_mismatches++;     /* too much of the picture broken to say anything about NV12 */
    if (ok) ctx->bar_checks_ok++;
}

static int run_40m_test(const char *label, const hdz::Mode &tx_mode, ofdm_band_t band, uint8_t exp_status) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = 0.0;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    ofdm_frontend_t *fe = ofdm_frontend_create(40000000u, 0.0, 8, band);
    if (!fe) return 1;

    CheckCtx ctx;
    std::vector<int16_t> chunk(65536 * 2);
    /* Generate ~0.25 s of 40 MS/s IQ (10M pairs -> ~15 frames at 60 fps) */
    for (int i = 0; i < 160; i++) {
        tx.next(chunk.data(), nullptr, 65536);
        ofdm_frontend_push(fe, chunk.data(), 65536, on_frame_check, &ctx);
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    std::printf("[%s] locked=%d mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, st.locked, st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Linear resampler 40 MS/s -> 30.72 MS/s (to simulate Sparrow2 bw=5 DMA ring) */
static void resample_40_to_3072(const std::vector<int16_t> &in40, std::vector<int16_t> &out3072) {
    size_t n_in = in40.size() / 2;
    size_t n_out = size_t(double(n_in) * 30.72 / 40.0) - 2;
    out3072.resize(n_out * 2);
    double step = 40.0 / 30.72;
    for (size_t i = 0; i < n_out; i++) {
        double pos = double(i) * step;
        size_t idx = size_t(pos);
        double f = pos - double(idx);
        double re = (1.0 - f) * in40[2 * idx]     + f * in40[2 * (idx + 1)];
        double im = (1.0 - f) * in40[2 * idx + 1] + f * in40[2 * (idx + 1) + 1];
        out3072[2 * i]     = int16_t(std::lround(re));
        out3072[2 * i + 1] = int16_t(std::lround(im));
    }
}

static int run_sparrow2_iq44_test(const char *label, const hdz::Mode &tx_mode, ofdm_band_t band,
                                  uint8_t exp_status, double cfo_hz, bool mirror_iq, double dc = 0.0,
                                  bool threaded = false, size_t quiet_pairs = 0, double fade_db = 0.0,
                                  int antennas = 0, double hop_ms = 0.0) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq3072;
    resample_40_to_3072(iq40, iq3072);
    if (dc != 0.0) {    /* the receiver's own DC offset (LO leakage), as a part of the signal's RMS */
        double p = 0;
        for (int16_t v : iq3072) p += double(v) * v;
        const double a = dc * std::sqrt(p / double(iq3072.size()));
        for (size_t i = 0; i < iq3072.size(); i += 2) {
            iq3072[i]     = int16_t(std::max(-32768.0, std::min(32767.0, iq3072[i] + a)));
            iq3072[i + 1] = int16_t(std::max(-32768.0, std::min(32767.0, iq3072[i + 1] - 0.6 * a)));
        }
    }

    if (fade_db != 0.0) {   /* fades of fade_db every 60 ms: the radio's shift follows the level frame by frame */
        const double T = 0.06 * 30720000.0;
        for (size_t i = 0; i < iq3072.size() / 2; i++) {
            const double g = std::pow(10.0, -fade_db / 40.0 * (1.0 - std::cos(2.0 * M_PI * double(i) / T)));
            iq3072[2 * i] = int16_t(iq3072[2 * i] * g);
            iq3072[2 * i + 1] = int16_t(iq3072[2 * i + 1] * g);
        }
    }
    if (antennas) {     /* the goggles' antennas: each its own gain, phase and receiver DC (in the signal's RMS) */
        static const double g[2] = { 1.0, 0.7 }, ph[2] = { 0.0, 1.9 }, dcr[2] = { 0.05, -0.12 }, dci[2] = { -0.08, 0.06 };
        double p = 0;
        for (int16_t v : iq3072) p += double(v) * v;
        const double rms = std::sqrt(p / double(iq3072.size()));
        const size_t hop = hop_ms > 0 ? size_t(hop_ms * 30720.0) : 0;
        for (size_t i = 0; i < iq3072.size() / 2; i++) {
            const int a = antennas == 2 ? int(hop ? (i / hop) & 1 : 1) : 1;    /* one antenna: B, the awkward one */
            const double c = g[a] * std::cos(ph[a]), sn = g[a] * std::sin(ph[a]);
            const double xr = iq3072[2 * i], xi = iq3072[2 * i + 1];
            iq3072[2 * i]     = int16_t(std::clamp(xr * c - xi * sn + dcr[a] * rms, -32768.0, 32767.0));
            iq3072[2 * i + 1] = int16_t(std::clamp(xr * sn + xi * c + dci[a] * rms, -32768.0, 32767.0));
        }
    }
    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_20M, peak, 99u);

    size_t n3072 = iq3072.size() / 2;
    std::vector<uint8_t> packed((n3072 / 3) * 2 + 4);
    /* as the hook sends them: frames of FR pairs, each at the shift its own peak picks (iqp_pick_shift) */
    const size_t FR = 8160;
    std::vector<uint8_t> fshift;
    size_t n_packed = 0;
    for (size_t in = 0, cur = 99; in + FR * 3 / 2 <= n3072; in += FR * 3 / 2) {
        uint32_t pk = 0;
        for (size_t i = in; i < in + FR * 3 / 2; i += 16) pk = std::max<uint32_t>(pk, uint32_t(std::abs(int(iq3072[2 * i]))));
        cur = fade_db != 0.0 ? iqp_pick_shift(IQP_FMT_IQ44_20M, pk, uint32_t(cur)) : shift;
        fshift.push_back(uint8_t(cur));
        n_packed += ofdm_pack_iq44_20m_ref(iq3072.data() + 2 * in, FR * 3 / 2, uint8_t(cur), packed.data() + n_packed);
    }
    if (quiet_pairs) {  /* the VTX switched on later: first an empty channel, the receiver's 4-bit noise */
        std::mt19937 rng(7);
        std::vector<uint8_t> q(quiet_pairs);
        for (auto &b : q) { int i = int(rng() % 3) - 1, r = int(rng() % 3) - 1; b = uint8_t(((i & 15) << 4) | (r & 15)); }
        packed.resize(n_packed);
        packed.insert(packed.begin(), q.begin(), q.end());
        n_packed += quiet_pairs;
        fshift.insert(fshift.begin(), (quiet_pairs + FR - 1) / FR, uint8_t(shift));
    }

    ofdm_frontend_t *fe = ofdm_frontend_create(20480000u, 0.0, 8, band);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 20480000u, 0.0, band) < 0) return 1;
    if (threaded && ofdm_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    if (const char *dir = std::getenv("OFDM_E2E_DUMPS")) {   /* the case as the radio's frames (open_ofdm_view --replay) */
        std::string fn = std::string(dir) + "/";
        for (const char *c = label; *c; c++) fn += std::isalnum((unsigned char)*c) ? *c : '_';
        if (FILE *df = std::fopen((fn + ".bin").c_str(), "wb")) {
            const size_t lead0 = quiet_pairs % FR;
            for (size_t off = 0, k = 0; off < n_packed; k++) {
                const size_t n = std::min<size_t>(k == 0 && lead0 ? lead0 : FR, n_packed - off);
                iqp_frame_hdr h = {};
                h.magic = IQP_MAGIC; h.seq = uint16_t(k); h.fmt = IQP_FMT_IQ44_20M; h.n = uint16_t(n);
                h.shift = fshift[std::min(k, fshift.size() - 1)]; h.peak = uint16_t(std::min<uint32_t>(0xffff, 15u << h.shift));
                std::fwrite(&h, sizeof h, 1, df);
                std::fwrite(packed.data() + off, 1, n, df);
                off += n;
            }
            std::fclose(df);
        }
    }
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR));
    /* the quiet part's frames are FR long from its start; the signal's frames follow it whole */
    const size_t lead = quiet_pairs % FR;
    for (size_t off = 0, k = 0; off < n_packed; k++) {
        size_t n = std::min<size_t>(k == 0 && lead ? lead : FR, n_packed - off);
        size_t got = ofdm_resampler_process_iq44(&rs, packed.data() + off, n, fshift[std::min(k, fshift.size() - 1)], rs_out.data());
        off += n;
        ofdm_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Simulate Sparrow2 bw=5 tap=1 direct (30.72 MS/s -> IQ44) -> C11 decoder */
static int run_sparrow2_30m_test(const char *label, const hdz::Mode &tx_mode, ofdm_band_t band,
                                 uint8_t exp_status, double cfo_hz, bool mirror_iq = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq3072;
    resample_40_to_3072(iq40, iq3072);

    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_30M, peak, 99u);

    size_t n3072 = iq3072.size() / 2;
    const size_t FR = 32752;
    std::vector<uint8_t> packed(n3072 + 4);
    size_t n_packed = 0;
    for (size_t in = 0; in + FR <= n3072; in += FR) {
        n_packed += ofdm_pack_iq44_30m_ref(iq3072.data() + 2 * in, FR, uint8_t(shift), packed.data() + n_packed);
    }

    ofdm_frontend_t *fe = ofdm_frontend_create(30720000u, 0.0, 8, band);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 30720000u, 0.0, band) < 0) return 1;
    if (ofdm_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR));
    for (size_t off = 0; off < n_packed;) {
        size_t n = std::min<size_t>(FR, n_packed - off);
        size_t got = ofdm_resampler_process_iq44(&rs, packed.data() + off, n, uint8_t(shift), rs_out.data());
        off += n;
        ofdm_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Simulate Sparrow2 CP offload: 30.72 MS/s SHARERAM ring -> cp_ofdm27_run() (27.00 MS/s IQ44) -> 1:1 bypass -> C11 decoder */
static int run_sparrow2_cp27_test(const char *label, const hdz::Mode &tx_mode, ofdm_band_t band,
                                   uint8_t exp_status, double cfo_hz, bool mirror_iq = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    if (mirror_iq) {
        for (size_t i = 0; i < n40; i++) iq40[2 * i + 1] = int16_t(-iq40[2 * i + 1]);
    }

    std::vector<int16_t> iq3072;
    resample_40_to_3072(iq40, iq3072);

    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ44_27M, peak, 99u);

    /* Lay out a realistic 737,280 B stride-2 SHARERAM ring so cp_ofdm27_run() exercises ring wraps */
    const uint32_t RING_SAMPLES = 92160u;
    const uint32_t RING_BYTES = RING_SAMPLES * 8u;
    std::vector<uint32_t> ring(RING_SAMPLES * 2u, 0u);
    const size_t n3072 = iq3072.size() / 2;
    size_t in_cursor = 0;
    auto fill_ring_span = [&](uint32_t dst_byte_off, uint32_t bytes) {
        uint32_t words = bytes / 8u;
        uint32_t idx = dst_byte_off / 8u;
        for (uint32_t k = 0; k < words && in_cursor < n3072; k++, in_cursor++) {
            uint32_t w = (uint16_t)iq3072[2 * in_cursor] | ((uint32_t)(uint16_t)iq3072[2 * in_cursor + 1] << 16);
            ring[(idx * 2u) % (RING_SAMPLES * 2u)] = w;
            idx = (idx + 1u) % RING_SAMPLES;
        }
    };
    fill_ring_span(0u, RING_BYTES);

    cp_ofdm27_t cp;
    cp_ofdm27_reset(&cp);

    ofdm_frontend_t *fe = ofdm_frontend_create(27000000u, 0.0, 8, band);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 27000000u, 0.0, band) < 0) return 1;
    if (ofdm_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    const uint32_t FR27 = 16368u;
    std::vector<uint8_t> pkt(FR27);
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR27));
    uint32_t rd_bytes = 0u;
    while (in_cursor < n3072) {
        uint32_t prev_rd = rd_bytes;
        uint32_t pk = cp_ofdm27_run(&cp, ring.data(), RING_BYTES, rd_bytes, FR27, shift, pkt.data(), &rd_bytes);
        (void)pk;
        uint32_t consumed = (rd_bytes >= prev_rd) ? (rd_bytes - prev_rd) : (RING_BYTES - prev_rd + rd_bytes);
        fill_ring_span(prev_rd, consumed);
        size_t got = ofdm_resampler_process_iq44(&rs, pkt.data(), FR27, uint8_t(shift), rs_out.data());
        ofdm_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames);

    int pass = (st.locked && st.conj == (mirror_iq ? 1 : 0) && ctx.frames >= 5 && ctx.bar_checks_ok >= 5
                && osd->have_status && osd->status[0] == exp_status);
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

static void fft_radix2(std::vector<std::complex<double>> &a, bool inv) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(a[i], a[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = (inv ? 2.0 : -2.0) * M_PI / double(len);
        std::complex<double> wlen(std::cos(ang), std::sin(ang));
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (size_t j = 0; j < len / 2; j++) {
                auto u = a[i + j], v = a[i + j + len / 2] * w;
                a[i + j] = u + v;
                a[i + j + len / 2] = u - v;
                w *= wlen;
            }
        }
    }
    if (inv) for (auto &x : a) x /= double(n);
}

/* Simulate Sparrow2 bw=5 RF channel rolloff (-2.4 dB @ 9 MHz, -17 dB @ 12+ MHz) via exact 65-tap zero-phase FIR + RF AWGN */
static void apply_bw5_filter_and_noise(std::vector<int16_t> &iq3072, double rf_snr_db) {
    const int M = 512, K = 32;
    static const double fp[10] = { 0.0, 7.0, 8.0, 9.0, 9.5, 10.0, 10.5, 11.0, 12.0, 15.36 };
    static const double dp[10] = { 0.0, 0.0, -0.5, -2.0, -5.0, -8.5, -13.0, -16.0, -17.0, -17.0 };
    std::vector<std::complex<double>> H(2 * M, {0.0, 0.0});
    for (int k = 0; k <= M; k++) {
        double fm = double(k) * (15.36 / double(M));
        double db = dp[9];
        for (int m = 0; m < 9; m++) {
            if (fm >= fp[m] && fm <= fp[m + 1]) {
                db = dp[m] + (fm - fp[m]) / (fp[m + 1] - fp[m]) * (dp[m + 1] - dp[m]);
                break;
            }
        }
        double mag = std::pow(10.0, db / 20.0);
        H[k] = { mag, 0.0 };
        if (k > 0 && k < M) H[2 * M - k] = { mag, 0.0 };
    }
    fft_radix2(H, true);
    auto i0 = [](double x) {
        double s = 1.0, t = 1.0;
        for (int k = 1; k < 30; k++) { double r = x / (2.0 * k); t *= r * r; s += t; }
        return s;
    };
    std::vector<double> taps(2 * K + 1, 0.0);
    double tsum = 0.0, ib = i0(3.0);
    for (int i = -K; i <= K; i++) {
        int idx = (i >= 0) ? i : (2 * M + i);
        double r = double(i) / double(K);
        double w = i0(3.0 * std::sqrt(std::max(0.0, 1.0 - r * r))) / ib;
        taps[i + K] = H[idx].real() * w;
        tsum += taps[i + K];
    }
    for (double &t : taps) t /= tsum;

    const size_t n_samp = iq3072.size() / 2;
    double pwr = 0.0;
    for (int16_t v : iq3072) pwr += double(v) * v;
    const double n_std = std::sqrt((pwr / double(n_samp)) / std::pow(10.0, rf_snr_db / 10.0) / 2.0);
    std::mt19937 rng(42);
    std::normal_distribution<double> gauss(0.0, n_std);
    std::vector<double> nr(n_samp), ni(n_samp);
    for (size_t i = 0; i < n_samp; i++) {
        nr[i] = double(iq3072[2 * i]) + gauss(rng);
        ni[i] = double(iq3072[2 * i + 1]) + gauss(rng);
    }
    for (size_t i = K; i + K < n_samp; i++) {
        double sr = 0.0, si = 0.0;
        for (int j = -K; j <= K; j++) {
            double c = taps[j + K];
            sr += nr[i + j] * c;
            si += ni[i + j] * c;
        }
        iq3072[2 * i]     = int16_t(std::clamp(std::lround(sr), -32768L, 32767L));
        iq3072[2 * i + 1] = int16_t(std::clamp(std::lround(si), -32768L, 32767L));
    }
}

/* 8-tap sinc resampler 40 -> 30.72 MS/s so IQ88 test isn't limited by linear-interp aliasing (-15 dB). */
static void resample_40_to_3072_hq(const std::vector<int16_t> &in40, std::vector<int16_t> &out3072) {
    const size_t n_in = in40.size() / 2;
    const size_t n_out = size_t(double(n_in) * 30.72 / 40.0) - 8;
    out3072.resize(n_out * 2);
    const double step = 40.0 / 30.72;
    for (size_t i = 0; i < n_out; i++) {
        double pos = double(i) * step;
        long c = std::lround(std::floor(pos));
        if (c < 4 || size_t(c + 4) >= n_in) { out3072[2 * i] = out3072[2 * i + 1] = 0; continue; }
        double frac = pos - double(c), sr = 0.0, si = 0.0, ws = 0.0;
        for (int k = -3; k <= 4; k++) {
            double x = frac - double(k);
            double sc = (std::abs(x) < 1e-9) ? 1.0 : std::sin(M_PI * 0.72 * x) / (M_PI * 0.72 * x);
            double w = 0.5 * (1.0 + std::cos(M_PI * x / 4.0)) * sc;
            sr += in40[2 * size_t(c + k)] * w;
            si += in40[2 * size_t(c + k) + 1] * w;
            ws += w;
        }
        out3072[2 * i]     = int16_t(std::clamp(std::lround(sr / ws), -32768L, 32767L));
        out3072[2 * i + 1] = int16_t(std::clamp(std::lround(si / ws), -32768L, 32767L));
    }
}

/* Simulate Sparrow2 CP offload IQ88/IQ66: 30.72 MS/s SHARERAM ring -> cp_ofdm27_run_iq{88,66}() -> 1:1 bypass + streaming row IDCT */
static int run_sparrow2_cp27_packed_test(const char *label, const hdz::Mode &tx_mode, ofdm_band_t band,
                                         uint8_t exp_status, double cfo_hz, double bw5_snr_db, bool iq66,
                                         bool ant_switch = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq3072;
    resample_40_to_3072_hq(iq40, iq3072);
    if (bw5_snr_db > 0.0) apply_bw5_filter_and_noise(iq3072, bw5_snr_db);

    const uint32_t fmt = iq66 ? IQP_FMT_IQ66_27M : IQP_FMT_IQ88_27M;
    uint32_t peak = 0;
    for (size_t i = 0; i < iq3072.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq3072[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(fmt, peak, 99u);

    const uint32_t RING_SAMPLES = 92160u;
    const uint32_t RING_BYTES = RING_SAMPLES * 8u;
    std::vector<uint32_t> ring(RING_SAMPLES * 2u, 0u);
    const size_t n3072 = iq3072.size() / 2;
    size_t in_cursor = 0;
    auto fill_ring_span = [&](uint32_t dst_byte_off, uint32_t bytes) {
        uint32_t words = bytes / 8u;
        uint32_t idx = dst_byte_off / 8u;
        for (uint32_t k = 0; k < words && in_cursor < n3072; k++, in_cursor++) {
            uint32_t w = (uint16_t)iq3072[2 * in_cursor] | ((uint32_t)(uint16_t)iq3072[2 * in_cursor + 1] << 16);
            ring[(idx * 2u) % (RING_SAMPLES * 2u)] = w;
            idx = (idx + 1u) % RING_SAMPLES;
        }
    };
    fill_ring_span(0u, RING_BYTES);

    cp_ofdm27_t cp;
    cp_ofdm27_reset(&cp);

    ofdm_frontend_t *fe = ofdm_frontend_create(27000000u, 0.0, 8, band);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 27000000u, 0.0, band) < 0) return 1;
    if (ofdm_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);
    const uint32_t FR27 = iq66 ? 16372u : 8184u;
    std::vector<uint8_t> pkt(iqp_payload_bytes(fmt, FR27) + 4u);
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR27));
    uint32_t rd_bytes = 0u;
    bool sw_done = false;
    while (in_cursor < n3072) {
        if (ant_switch && !sw_done && in_cursor >= n3072 / 2 + RING_SAMPLES) {
            sw_done = true;
            ofdm_resampler_reset_dc(&rs);
            ofdm_frontend_antenna_changed(fe);
        }
        uint32_t prev_rd = rd_bytes;
        const uint32_t frame_shift = shift;
        uint32_t pk = iq66 ? cp_ofdm27_run_iq66(&cp, ring.data(), RING_BYTES, rd_bytes, FR27, frame_shift, pkt.data(), &rd_bytes)
                           : cp_ofdm27_run_iq88(&cp, ring.data(), RING_BYTES, rd_bytes, FR27, frame_shift, pkt.data(), &rd_bytes);
        shift = iqp_pick_shift(fmt, pk, frame_shift);
        uint32_t consumed = (rd_bytes >= prev_rd) ? (rd_bytes - prev_rd) : (RING_BYTES - prev_rd + rd_bytes);
        fill_ring_span(prev_rd, consumed);
        size_t got = iq66 ? ofdm_resampler_process_iq66(&rs, pkt.data(), FR27, uint8_t(frame_shift), rs_out.data())
                          : ofdm_resampler_process_iq88(&rs, pkt.data(), FR27, uint8_t(frame_shift), rs_out.data());
        ofdm_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d row_mis=%d\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames, ctx.row_mismatches);

    double evm_max = iq66 ? ((bw5_snr_db > 0.0 || ant_switch) ? -21.0 : -22.0) : ((bw5_snr_db > 0.0) ? -20.0 : -24.0);
    int min_bars = (iq66 && bw5_snr_db > 0.0) ? (ctx.frames * 2 / 3) : ant_switch ? (ctx.frames - 2) : ctx.frames;
    uint64_t max_drop = ant_switch ? 2u : 0u;
    int pass = (st.locked && st.dropped <= max_drop && ctx.frames >= (ant_switch ? 10 : 5)
                && ctx.bar_checks_ok >= min_bars && ctx.row_mismatches == 0 && st.evm_db < evm_max
                && osd->have_status && osd->status[0] == exp_status);
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Every channel we offer is one of OpenOFDM's, at its frequency (L5-L8 were once 4 MHz low: ~240 bins, no lock),
 * and every one of OpenOFDM's in the Sparrow2's range is offered. */
static int check_channels() {
    int fail = 0, in_range = 0;
    for (const auto &c : kp::kHdzChannels) {
        const int mhz = int(c.hz / 1e6);
        if (mhz < 5470 || mhz > 5969) continue;
        in_range++;
        const int i = ofdm_ch_index(mhz);
        if (i < 0 || std::strcmp(OFDM_CH[i].label, c.name) != 0) { std::printf("channel %s %d MHz missing\n", c.name, mhz); fail = 1; }
    }
    if (in_range != OFDM_NUM_CH) { std::printf("channels: %d offered, %d of OpenOFDM's in range\n", OFDM_NUM_CH, in_range); fail = 1; }
    std::printf("[channels] %s (%d)\n", fail ? "FAIL" : "ok", OFDM_NUM_CH);
    return fail;
}

static int generate_iq66_bench(const char *out_path, int video_frames) {
    if (video_frames < 10) video_frames = 120;
    const uint32_t fmt = IQP_FMT_IQ66_27M;
    const uint32_t FR27 = 16372u;
    const size_t fbytes = sizeof(struct iqp_frame_hdr) + iqp_payload_bytes(fmt, FR27);

    kp::hdztx::Options opt;
    opt.mode = &hdz::k720p60;
    opt.offset_hz = -15500.0;
    opt.status = 0x99;
    kp::hdztx::Transmitter tx(opt);

    const double secs = double(video_frames) / 60.0 + 0.15;
    const size_t chunk40 = 2000000;
    const size_t overlap = 16;
    const size_t total40 = size_t(secs * 40000000.0);
    std::vector<int16_t> iq40((chunk40 + overlap) * 2, 0);

    const uint32_t RING_SAMPLES = 92160u;
    const uint32_t RING_BYTES = RING_SAMPLES * 8u;
    std::vector<uint32_t> ring(RING_SAMPLES * 2u, 0u);
    std::vector<uint8_t> pkt(fbytes, 0u);

    FILE *fp = std::fopen(out_path, "wb");
    if (!fp) { std::perror(out_path); return 1; }

    cp_ofdm27_t cp;
    cp_ofdm27_reset(&cp);
    uint32_t shift = 7u, rd_bytes = 0u, wr_idx = 0u;
    uint16_t seq = 0;
    uint64_t total_out = 0;

    /* Continuous overlap resampling 40 -> 30.72 MS/s with zero phase slip across chunks */
    double pos = double(overlap);
    const double step = 40.0 / 30.72;
    std::vector<int16_t> iq3072;
    size_t generated40 = 0;

    auto emit_from_ring = [&](uint32_t max_avail_in_ring) {
        while (max_avail_in_ring > 60000u) {
            const uint32_t prev_rd = rd_bytes;
            const uint32_t pk = cp_ofdm27_run_iq66(&cp, ring.data(), RING_BYTES, rd_bytes, FR27, shift,
                                                  pkt.data() + sizeof(struct iqp_frame_hdr), &rd_bytes);
            const uint32_t consumed_bytes = (rd_bytes >= prev_rd) ? (rd_bytes - prev_rd) : (RING_BYTES - prev_rd + rd_bytes);
            const uint32_t consumed_samp = consumed_bytes / 8u;
            if (consumed_samp >= max_avail_in_ring) break;
            max_avail_in_ring -= consumed_samp;

            auto *fh = reinterpret_cast<struct iqp_frame_hdr *>(pkt.data());
            fh->magic = IQP_MAGIC;
            fh->seq = seq++;
            fh->fmt = uint8_t(fmt | (2u << 4));
            fh->shift = uint8_t(shift);
            fh->n = uint16_t(FR27);
            fh->peak = uint16_t(pk > 0xffffu ? 0xffffu : pk);
            fh->lost = 0u;
            std::fwrite(pkt.data(), 1, fbytes, fp);
            total_out += FR27;
            shift = iqp_pick_shift(fmt, pk, shift);
        }
        return max_avail_in_ring;
    };

    uint32_t avail = 0;
    while (generated40 < total40) {
        const size_t n = std::min(chunk40, total40 - generated40);
        tx.next(iq40.data() + overlap * 2, nullptr, n);
        generated40 += n;
        const size_t n_buf = overlap + n;

        iq3072.clear();
        while (pos + 4.0 < double(n_buf)) {
            long c = std::lround(std::floor(pos));
            double frac = pos - double(c), sr = 0.0, si = 0.0, ws = 0.0;
            for (int k = -3; k <= 4; k++) {
                double x = frac - double(k);
                double sc = (std::abs(x) < 1e-9) ? 1.0 : std::sin(M_PI * 0.72 * x) / (M_PI * 0.72 * x);
                double w = 0.5 * (1.0 + std::cos(M_PI * x / 4.0)) * sc;
                sr += iq40[2 * size_t(c + k)] * w;
                si += iq40[2 * size_t(c + k) + 1] * w;
                ws += w;
            }
            iq3072.push_back(int16_t(std::clamp(std::lround(sr / ws), -32768L, 32767L)));
            iq3072.push_back(int16_t(std::clamp(std::lround(si / ws), -32768L, 32767L)));
            pos += step;
        }
        pos -= double(n);
        std::memcpy(iq40.data(), iq40.data() + n * 2, overlap * 2 * sizeof(int16_t));

        const size_t ns = iq3072.size() / 2;
        for (size_t i = 0; i < ns; i++) {
            uint32_t w = (uint16_t)iq3072[2 * i] | ((uint32_t)(uint16_t)iq3072[2 * i + 1] << 16);
            ring[wr_idx * 2u] = w;
            wr_idx = (wr_idx + 1u) % RING_SAMPLES;
            avail++;
            if (avail >= RING_SAMPLES - 1024u) avail = emit_from_ring(avail);
        }
    }
    avail = emit_from_ring(avail);
    (void)avail;
    std::fclose(fp);
    std::printf("[gen-iq66] wrote %s: %u frames (%llu samples, %.2f s @ 27 MS/s)\n",
                out_path, (unsigned)seq, (unsigned long long)total_out, double(total_out) / 27000000.0);
    return 0;
}

static int run_cp_s4_continuity_test() {
    const uint32_t CHUNK = 21152u;
    const uint32_t PKTS  = 40u;
    const uint32_t TOTAL = CHUNK * PKTS;
    const uint32_t TOTAL_IN = TOTAL + (31u * TOTAL) / 225u + 16u;
    std::vector<uint32_t> raw_in(TOTAL_IN * 2u, 0u);
    std::mt19937 rng(4242);
    std::uniform_int_distribution<int32_t> dist(-100, 100);
    for (uint32_t i = 0; i < TOTAL_IN; i++) {
        int8_t b[8];
        for (int a = 0; a < 8; a++) b[a] = int8_t(dist(rng));
        raw_in[2u * i] = uint32_t(uint8_t(b[0])) | (uint32_t(uint8_t(b[1])) << 8) |
                         (uint32_t(uint8_t(b[2])) << 16) | (uint32_t(uint8_t(b[3])) << 24);
        raw_in[2u * i + 1u] = uint32_t(uint8_t(b[4])) | (uint32_t(uint8_t(b[5])) << 8) |
                              (uint32_t(uint8_t(b[6])) << 16) | (uint32_t(uint8_t(b[7])) << 24);
    }

    ap_mrc4_t mrc;
    ap_mrc4_reset(&mrc);
    mrc.wr[0] = 52; mrc.wi[0] = -19;
    mrc.wr[1] = -31; mrc.wi[1] = 44;
    mrc.wr[2] = 63; mrc.wi[2] = 12;
    mrc.wr[3] = 28; mrc.wi[3] = -37;
    ap_mrc4_pack_weights(&mrc);

    const size_t out_bytes = (size_t(TOTAL) * 3u) / 2u;
    std::vector<uint8_t> ref_out(out_bytes), blk_out(out_bytes);
    const uint32_t shift_s4 = 8u;

    /* Untiled continuous single-pass reference over raw_in */
    std::vector<uint32_t> linear_ref(TOTAL_IN, 0u);
    ap_mrc4_combine_span_ring(&mrc.wr01, raw_in.data(), TOTAL_IN * 8u, 0u, TOTAL_IN, linear_ref.data());
    cp_ofdm27_t cp_ref;
    cp_ofdm27_reset(&cp_ref);
    cp_ofdm27_run_iq66_s4(&cp_ref, linear_ref.data(), TOTAL, shift_s4, ref_out.data());

    /* Tiled + horizontal 40/60 AP/CP split on wrapping SHARERAM ring */
    const uint32_t RING_SAMPLES = 92160u;
    const uint32_t RING_BYTES   = RING_SAMPLES * 8u;
    std::vector<uint32_t> ring(RING_SAMPLES * 2u, 0u);
    size_t in_cursor = 0;
    auto fill_ring4 = [&](uint32_t dst_byte_off, uint32_t bytes) {
        uint32_t words = bytes / 8u;
        uint32_t idx   = dst_byte_off / 8u;
        for (uint32_t k = 0; k < words && in_cursor < TOTAL_IN; k++, in_cursor++) {
            uint32_t pos = (idx * 2u) % (RING_SAMPLES * 2u);
            ring[pos]      = raw_in[2u * in_cursor];
            ring[pos + 1u] = raw_in[2u * in_cursor + 1u];
            idx = (idx + 1u) % RING_SAMPLES;
        }
    };
    fill_ring4(0u, RING_BYTES);

    uint32_t tile[304], out_tile[100];
    uint32_t rd_bytes = 0u, ph = 0u;
    for (uint32_t p = 0; p < PKTS; p++) {
        const uint32_t n_ap   = ((CHUNK * 12u / 25u) & ~63u) + 32u;
        const uint32_t n_cp   = CHUNK - n_ap;
        const uint32_t adv_ap = n_ap + (ph + 31u * n_ap) / 225u;
        const uint32_t ph_cp  = (ph + 31u * n_ap) % 225u;
        const uint32_t rd_cp  = (rd_bytes + adv_ap * 8u) % RING_BYTES;
        uint8_t *const dst    = blk_out.data() + p * ((CHUNK * 3u) / 2u);

        (void)cp_ofdm27_mrc4_iq66_tiled(&mrc.wr01, ring.data(), RING_BYTES, rd_bytes, ph, n_ap,
                                       shift_s4, dst, tile, out_tile);
        (void)cp_ofdm27_mrc4_iq66_tiled(&mrc.wr01, ring.data(), RING_BYTES, rd_cp, ph_cp, n_cp,
                                       shift_s4, dst + (n_ap >> 1) * 3u, tile, nullptr);

        const uint32_t adv_all  = CHUNK + (ph + 31u * CHUNK) / 225u;
        const uint32_t consumed = adv_all * 8u;
        fill_ring4(rd_bytes, consumed);
        rd_bytes = (rd_bytes + consumed) % RING_BYTES;
        ph       = (ph + 31u * CHUNK) % 225u;
    }

    int diffs = 0;
    for (size_t i = 0; i < out_bytes; i++) {
        if (ref_out[i] != blk_out[i]) diffs++;
    }
    const bool pass = diffs == 0;
    std::printf("[%-38s] bytes=%zu diffs=%d %s\n", "CP_OP_OFDM27_MRC4_IQ66 Continuity",
                out_bytes, diffs, pass ? "ok" : "FAIL");
    return pass ? 0 : 1;
}

static int run_sparrow2_mrc4_e2e_test(const char *label, bool clip_ant0, bool fast) {
    kp::hdztx::Options opt;
    opt.mode = &hdz::k720p60;
    opt.offset_hz = -15500.0;
    opt.status = 0x99;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    std::vector<int16_t> iq3072;
    resample_40_to_3072_hq(iq40, iq3072);

    const size_t n3072 = iq3072.size() / 2;
    double tx_peak = 1.0;
    for (size_t i = 0; i < iq3072.size(); i += 16) {
        double a = std::abs(double(iq3072[i]));
        if (a > tx_peak) tx_peak = a;
    }
    const double base_scale = 110.0 / tx_peak;
    const double ang_deg[4] = { 0.0, 73.0, -141.0, 162.0 };
    const double gain[4] = { clip_ant0 ? 6.0 : 0.65, 1.00, 0.80, 0.45 };
    double cr[4], ci[4];
    for (int a = 0; a < 4; a++) {
        double rad = ang_deg[a] * (M_PI / 180.0);
        cr[a] = gain[a] * base_scale * std::cos(rad);
        ci[a] = gain[a] * base_scale * std::sin(rad);
    }

    const uint32_t RING_SAMPLES = 92160u;
    const uint32_t RING_BYTES = RING_SAMPLES * 8u;
    std::vector<uint32_t> ring(RING_SAMPLES * 2u, 0u);
    std::mt19937 rng(clip_ant0 ? 9001u : 1337u);
    std::normal_distribution<double> noise(0.0, 1.1);

    size_t in_cursor = 0;
    auto fill_ring4 = [&](uint32_t dst_byte_off, uint32_t bytes) {
        uint32_t words = bytes / 8u;
        uint32_t idx = dst_byte_off / 8u;
        for (uint32_t k = 0; k < words && in_cursor < n3072; k++, in_cursor++) {
            const double xi = double(iq3072[2 * in_cursor]);
            const double xq = double(iq3072[2 * in_cursor + 1]);
            int8_t b[8];
            for (int a = 0; a < 4; a++) {
                double yi = cr[a] * xi - ci[a] * xq + noise(rng);
                double yq = cr[a] * xq + ci[a] * xi + noise(rng);
                long li = std::lround(yi), lq = std::lround(yq);
                b[2 * a]     = int8_t(std::clamp(li, -128L, 127L));
                b[2 * a + 1] = int8_t(std::clamp(lq, -128L, 127L));
            }
            uint32_t w0 = uint32_t(uint8_t(b[0])) | (uint32_t(uint8_t(b[1])) << 8) |
                          (uint32_t(uint8_t(b[2])) << 16) | (uint32_t(uint8_t(b[3])) << 24);
            uint32_t w1 = uint32_t(uint8_t(b[4])) | (uint32_t(uint8_t(b[5])) << 8) |
                          (uint32_t(uint8_t(b[6])) << 16) | (uint32_t(uint8_t(b[7])) << 24);
            uint32_t pos = (idx * 2u) % (RING_SAMPLES * 2u);
            ring[pos] = w0;
            ring[pos + 1u] = w1;
            idx = (idx + 1u) % RING_SAMPLES;
        }
    };
    fill_ring4(0u, RING_BYTES);

    ap_mrc4_t mrc;
    ap_mrc4_reset(&mrc);
    mrc.fast = fast;

    ofdm_frontend_t *fe = ofdm_frontend_create(27000000u, 0.0, 8, OFDM_BAND_WIDE);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 27000000u, 0.0, OFDM_BAND_WIDE) < 0) return 1;
    if (ofdm_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);
    const uint32_t FR27 = 21152u;
    uint32_t tile[304], out_tile[100];
    std::vector<uint8_t> pkt(iqp_payload_bytes(IQP_FMT_IQ66_27M, FR27) + 4u);
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR27));

    uint32_t rd_bytes = 0u, ph = 0u, shift = 99u;
    while (in_cursor < n3072) {
        const uint32_t adv = FR27 + (ph + 31u * FR27) / 225u;
        uint32_t w_half[6];
        if (fast) ap_mrc4_frame(&mrc, ring.data(), RING_BYTES, rd_bytes, adv, in_cursor > RING_SAMPLES, w_half);
        else      ap_mrc4_update(&mrc, ring.data(), RING_BYTES, rd_bytes, adv + 3u);
        shift = ap_mrc4_pick_shift(&mrc, shift);

        const uint32_t n_ap   = ((FR27 * 12u / 25u) & ~63u) + 32u;
        const uint32_t n_cp   = FR27 - n_ap;
        const uint32_t adv_ap = n_ap + (ph + 31u * n_ap) / 225u;
        const uint32_t ph_cp  = (ph + 31u * n_ap) % 225u;
        const uint32_t rd_cp  = (rd_bytes + adv_ap * 8u) % RING_BYTES;

        (void)cp_ofdm27_mrc4_iq66_tiled(fast ? w_half : &mrc.wr01, ring.data(), RING_BYTES, rd_bytes, ph, n_ap,
                                           shift + 4u, pkt.data(), tile, out_tile);
        (void)cp_ofdm27_mrc4_iq66_tiled(&mrc.wr01, ring.data(), RING_BYTES, rd_cp, ph_cp, n_cp,
                                       shift + 4u, pkt.data() + (n_ap >> 1) * 3u, tile, nullptr);

        const uint32_t consumed = adv * 8u;
        fill_ring4(rd_bytes, consumed);
        rd_bytes = (rd_bytes + consumed) % RING_BYTES;
        ph       = (ph + 31u * FR27) % 225u;

        size_t ns = ofdm_resampler_process_iq66(&rs, pkt.data(), FR27, uint8_t(shift), rs_out.data());
        ofdm_frontend_push_resampled(fe, rs_out.data(), ns, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    const bool ant0_zeroed = !clip_ant0 || (mrc.wr[0] == 0 && mrc.wi[0] == 0);
    const bool pass = st.locked && st.dropped == 0u && ctx.frames >= 5 &&
                      ctx.bar_checks_ok == ctx.frames && ctx.row_mismatches == 0 &&
                      st.evm_db <= -21.0 && ant0_zeroed &&
                      osd->packets > 0u && osd->have_status && osd->status[0] == 0x99u;
    std::printf("[%-38s] locked=%d mode=%s ref=%u wr0=(%d,%d) frames=%d row_mis=%d evm=%.1fdB %s\n",
                label, st.locked, st.mode ? st.mode->name : "?",
                mrc.ref, mrc.wr[0], mrc.wi[0],
                ctx.frames, ctx.row_mismatches, st.evm_db, pass ? "ok" : "FAIL");
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* 8-tap sinc resampler 40 -> 27.000 MS/s (simulates Sparrow2 native RXDFE 27.000 MS/s fractional resampler) */
static void resample_40_to_2700_hq(const std::vector<int16_t> &in40, std::vector<int16_t> &out27) {
    const size_t n_in = in40.size() / 2;
    const size_t n_out = size_t(double(n_in) * 27.0 / 40.0) - 8;
    out27.resize(n_out * 2);
    const double step = 40.0 / 27.0;
    for (size_t i = 0; i < n_out; i++) {
        double pos = double(i) * step;
        long c = std::lround(std::floor(pos));
        if (c < 4 || size_t(c + 4) >= n_in) { out27[2 * i] = out27[2 * i + 1] = 0; continue; }
        double frac = pos - double(c), sr = 0.0, si = 0.0, ws = 0.0;
        for (int k = -3; k <= 4; k++) {
            double x = frac - double(k);
            double sc = (std::abs(x) < 1e-9) ? 1.0 : std::sin(M_PI * 0.67 * x) / (M_PI * 0.67 * x);
            double w = 0.5 * (1.0 + std::cos(M_PI * x / 4.0)) * sc;
            sr += in40[2 * size_t(c + k)] * w;
            si += in40[2 * size_t(c + k) + 1] * w;
            ws += w;
        }
        out27[2 * i]     = int16_t(std::clamp(std::lround(sr / ws), -32768L, 32767L));
        out27[2 * i + 1] = int16_t(std::clamp(std::lround(si / ws), -32768L, 32767L));
    }
}

/* Simulate Sparrow2 native RXDFE 27.000 MS/s + HW +500 kHz NCO -> direct IQ66 -> 1:1 bypass + streaming row IDCT */
static int run_sparrow2_hw27_iq66_test(const char *label, const hdz::Mode &tx_mode, ofdm_band_t band,
                                       uint8_t exp_status, double cfo_hz, bool mirror_iq = false) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    /* Band 4 LO sits on X.5 MHz (-500 kHz offset); hardware RXDFE +500 kHz NCO cancels it to cfo_hz. */
    opt.offset_hz = cfo_hz - 500000.0;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = 10000000;
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    /* Apply exact hardware RXDFE +500 kHz NCO rotation (step 0x0084a9fa @ 247 MHz -> +500000.0126 Hz) */
    const double nco_hz = (double(0x0084a9fau) / double(1ULL << 32)) * 247000000.0;
    const double dph = 2.0 * M_PI * nco_hz / 40000000.0;
    for (size_t i = 0; i < n40; i++) {
        const double c = std::cos(dph * double(i)), s = std::sin(dph * double(i));
        const double re = double(iq40[2 * i]), im = double(iq40[2 * i + 1]);
        const double nr = re * c - im * s;
        const double ni = re * s + im * c;
        iq40[2 * i]     = int16_t(std::clamp(std::lround(nr), -32768L, 32767L));
        iq40[2 * i + 1] = int16_t(std::clamp(std::lround(mirror_iq ? -ni : ni), -32768L, 32767L));
    }

    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);

    /* Cross-check pk_span66_2_ofdm27's 8-sample -> 3-word little-endian bit packing against ofdm_pack_iq66_27m_ref */
    {
        uint8_t ref_b[24] = {}, w_b[24] = {};
        uint32_t w_u[6] = {};
        const uint8_t test_sh = 7u;
        ofdm_pack_iq66_27m_ref(iq27.data() + 2048, 16, test_sh, ref_b);
        for (int j = 0; j < 2; j++) {
            const int16_t *s = iq27.data() + 2048 + j * 16;
            auto packw = [&](int k) {
                return uint32_t(uint16_t(s[2 * k])) | (uint32_t(uint16_t(s[2 * k + 1])) << 16);
            };
            const uint32_t p0 = iqp_b66_sat(packw(0), test_sh) | (iqp_b66_sat(packw(1), test_sh) << 12);
            const uint32_t p1 = iqp_b66_sat(packw(2), test_sh) | (iqp_b66_sat(packw(3), test_sh) << 12);
            const uint32_t p2 = iqp_b66_sat(packw(4), test_sh) | (iqp_b66_sat(packw(5), test_sh) << 12);
            const uint32_t p3 = iqp_b66_sat(packw(6), test_sh) | (iqp_b66_sat(packw(7), test_sh) << 12);
            w_u[j * 3 + 0] = p0 | (p1 << 24);
            w_u[j * 3 + 1] = (p1 >> 8) | (p2 << 16);
            w_u[j * 3 + 2] = (p2 >> 16) | (p3 << 8);
        }
        std::memcpy(w_b, w_u, sizeof w_b);
        if (std::memcmp(ref_b, w_b, sizeof ref_b) != 0) {
            std::printf("[%s] FAIL: IQ66 word-packer mismatch vs ref\n", label);
            return 1;
        }
    }

    const size_t n27 = iq27.size() / 2;
    const uint32_t FR27 = 21152u;
    uint32_t peak = 0;
    for (size_t i = 0; i < iq27.size(); i += 32) {
        uint32_t a = uint32_t(std::abs(int(iq27[i])));
        if (a > peak) peak = a;
    }
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ66_27M, peak, 99u);

    ofdm_frontend_t *fe = ofdm_frontend_create(27000000u, 0.0, 8, band);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 27000000u, 0.0, band) < 0) return 1;
    if (ofdm_frontend_start_thread(fe) < 0) return 1;

    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);
    std::vector<uint8_t> pkt(iqp_payload_bytes(IQP_FMT_IQ66_27M, FR27) + 4u);
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR27));
    for (size_t off = 0; off + FR27 <= n27; off += FR27) {
        uint32_t fpk = 0;
        for (size_t i = off; i < off + FR27; i += 16) {
            uint32_t ai = uint32_t(std::abs(int(iq27[2 * i])));
            uint32_t aq = uint32_t(std::abs(int(iq27[2 * i + 1])));
            if (ai > fpk) fpk = ai;
            if (aq > fpk) fpk = aq;
        }
        const uint32_t frame_shift = shift;
        ofdm_pack_iq66_27m_ref(iq27.data() + 2 * off, FR27, uint8_t(frame_shift), pkt.data());
        shift = iqp_pick_shift(IQP_FMT_IQ66_27M, fpk, frame_shift);
        size_t got = ofdm_resampler_process_iq66(&rs, pkt.data(), FR27, uint8_t(frame_shift), rs_out.data());
        ofdm_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    const uint64_t max_drop = (&tx_mode == &hdz::k720p60) ? 0u : 2u; /* non-default modes switch after 2 status packets */
    const bool pass = st.locked && st.conj == (mirror_iq ? 1 : 0) && st.dropped <= max_drop &&
                      std::abs(st.acq_d) <= 2 && st.acq_hole <= 0.03f &&
                      ctx.frames >= 5 && ctx.bar_checks_ok == ctx.frames && ctx.row_mismatches == 0 &&
                      st.evm_db <= -22.0 && osd->have_status && osd->status[0] == exp_status;
    std::printf("[%s] shift=%u locked=%d conj=%d d=%d cp=%.2f hr=%.2f pil=%.2f mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d row_mis=%d %s\n",
                label, shift, st.locked, st.conj, st.acq_d, st.acq_cp, st.acq_hole, st.acq_pil,
                st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames, ctx.row_mismatches, pass ? "ok" : "FAIL");
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* Phase C end-to-end test: 2-antenna 27.000 MS/s TX -> Sparrow2 AP+DSP s2_ofdm_demod.h
 * (gather + Q15 MRC + rot_slice -> 480 B/sym s2_ofdm_sym_pkt) -> host ofdm_frontend_push_s2_pkt(). */
static int run_sparrow2_phase_c_test(const char *label, const hdz::Mode &tx_mode,
                                     ofdm_band_t band, uint8_t exp_status, double cfo_hz, double sec = 0.25) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = cfo_hz;
    opt.status = exp_status;
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = size_t(sec * 40e6);
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);

    /* Resample 40.00 -> 27.000 MS/s and build 2-antenna complex baseband with distinct
     * gain/phase and independent AWGN (simulating ANT2 + ANT3 at ~280 LSB RMS sweet spot). */
    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    const size_t n27 = iq27.size() / 2;

    double rms_acc = 0.0;
    for (size_t i = 0; i < n27; i += 8) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        rms_acc += r * r + q * q;
    }
    const double sc = 280.0 / std::sqrt(rms_acc / double(n27 / 8) + 1e-9);
    const double g_ant[2] = { 1.00 * sc, 0.78 * sc };
    const double ph_ant[2] = { 0.0, 1.35 }; /* 77 deg inter-antenna phase shift */
    const double cr[2] = { g_ant[0] * std::cos(ph_ant[0]), g_ant[1] * std::cos(ph_ant[1]) };
    const double ci[2] = { g_ant[0] * std::sin(ph_ant[0]), g_ant[1] * std::sin(ph_ant[1]) };

    std::mt19937 rng(7331u);
    std::normal_distribution<double> awgn(0.0, 10.0); /* ~26 dB SNR per antenna */
    std::vector<int16_t> ant_iq(n27 * 4u);
    for (size_t i = 0; i < n27; i++) {
        double r = double(iq27[2 * i]), q = double(iq27[2 * i + 1]);
        for (int a = 0; a < 2; a++) {
            double xr = r * cr[a] - q * ci[a] + awgn(rng);
            double xi = r * ci[a] + q * cr[a] + awgn(rng);
            ant_iq[i * 4u + 2 * a + 0] = int16_t(std::clamp(std::lround(xr), -2047L, 2047L));
            ant_iq[i * 4u + 2 * a + 1] = int16_t(std::clamp(std::lround(xi), -2047L, 2047L));
        }
    }

    /* Coarse 8-symbol CP acquire + HW NCO center (identical to Sparrow2 AP s2_auto_cp_acquire) */
    const double fs = 27000000.0;
    double best_m = -1.0;
    int best_off = 0;
    std::complex<double> best_c(0.0, 0.0);
    for (int off = 0; off < hdz::T; off += 2) {
        std::complex<double> acc(0.0, 0.0);
        for (int sym = 0; sym < 8; sym++) {
            size_t b = size_t(sym * hdz::T + off);
            for (int k = 0; k < hdz::CP; k++) {
                std::complex<double> x0(ant_iq[(b + k) * 4u], ant_iq[(b + k) * 4u + 1]);
                std::complex<double> x1(ant_iq[(b + k + hdz::N) * 4u], ant_iq[(b + k + hdz::N) * 4u + 1]);
                acc += std::conj(x0) * x1;
            }
        }
        if (std::abs(acc) > best_m) { best_m = std::abs(acc); best_off = off; best_c = acc; }
    }
    const double cfo_est = std::atan2(best_c.imag(), best_c.real()) * fs / (2.0 * M_PI * double(hdz::N));
    const double w_nco = -2.0 * M_PI * cfo_est / fs;

    struct s2_ofdm_demod dem;
    s2_ofdm_demod_init(&dem, 2);
    int16_t w0_q15[2048] = {}, w1_q15[2048] = {};
    int16_t y0[2048], y1[2048], z_mrc[2048];
    int16_t g0_buf[S2_OFDM_GATHER_PRE_FULL_N * 2], g1_buf[S2_OFDM_GATHER_PRE_FULL_N * 2];
    int16_t z_post[S2_OFDM_GATHER_POST_N * 2];
    uint32_t tbl_full[S2_OFDM_GATHER_PRE_FULL_N];
    uint32_t tbl_fast[4][S2_OFDM_GATHER_PRE_FAST_N];
    uint32_t tbl_post[S2_OFDM_GATHER_POST_N];
    uint8_t  post_half[S2_OFDM_POST_DATA_N];
    float xr[1024], xi[1024], yr[1024], yi[1024];

    ofdm_frontend_t *fe = ofdm_frontend_create(27000000u, 0.0, 8, band);
    if (!fe) return 1;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);

    auto q16_shl3 = [](float v) -> int16_t {
        float s = v / 8.0f; /* OP_VSHL3_16 (x8) -> OP_FFT1024 (/64) => net /8 */
        if (s > 32767.0f) s = 32767.0f;
        if (s < -32768.0f) s = -32768.0f;
        return int16_t(std::lrintf(s));
    };

    std::vector<int16_t> probe_ffts;
    probe_ffts.reserve(16u * 2048u);
    size_t pos = size_t(best_off);
    uint32_t syms_out = 0u;
    while (pos + size_t(hdz::T + 16) <= n27) {
        size_t base = pos + size_t(hdz::CP - 8);
        for (int a = 0; a < 2; a++) {
            for (int k = 0; k < 1024; k++) {
                size_t idx = base + size_t(k);
                double di = double(ant_iq[idx * 4u + 2 * a]);
                double dq = double(ant_iq[idx * 4u + 2 * a + 1]);
                double ang = w_nco * double(idx);
                double cs = std::cos(ang), sn = std::sin(ang);
                xr[k] = float(di * cs - dq * sn);
                xi[k] = float(di * sn + dq * cs);
            }
            hdz::fft1024(xr, xi, yr, yi);
            int16_t *dst = (a == 0) ? y0 : y1;
            for (int k = 0; k < 1024; k++) { dst[2 * k] = q16_shl3(yr[k]); dst[2 * k + 1] = q16_shl3(yi[k]); }
        }
        if (!dem.locked) {
            probe_ffts.insert(probe_ffts.end(), y0, y0 + 2048);
            if (probe_ffts.size() >= 16u * 2048u) {
                (void)s2_ofdm_demod_detect_shift(&dem, probe_ffts.data(), 16u);
                s2_ofdm_demod_build_gather_tables(&dem, tbl_full, tbl_fast, tbl_post, post_half);
            }
            pos += size_t(hdz::T);
            continue;
        }

        int use_full = 1;
        uint8_t pred_ph = 0u;
        s2_ofdm_demod_predict_gather(&dem, 0u, &use_full, &pred_ph);
        const uint32_t *gtbl = use_full ? tbl_full : tbl_fast[pred_ph];
        uint32_t gcnt = use_full ? S2_OFDM_GATHER_PRE_FULL_N : S2_OFDM_GATHER_PRE_FAST_N;
        s2_ofdm_gather_emu(y0, g0_buf, gtbl, gcnt);
        s2_ofdm_gather_emu(y1, g1_buf, gtbl, gcnt);

        float c = 0.0f, g = 0.0f, bpwr = 0.0f;
        int good = 0, need_w = 0, slip_req = 0;
        uint8_t ph = 0u;
        uint32_t sym_idx = 0u;
        s2_ofdm_demod_pre_mrc_gathered(&dem, g0_buf, g1_buf, use_full, pred_ph,
                                      &c, &g, &good, &ph, &bpwr, &need_w, &slip_req, &sym_idx);
        if (need_w) {
            s2_ofdm_demod_build_mrc_weights(&dem, g, w0_q15, w1_q15);
        }
        s2_ofdm_mrc_q15_emu(w0_q15, y0, w1_q15, y1, z_mrc, 1);
        s2_ofdm_gather_emu(z_mrc, z_post, tbl_post, S2_OFDM_GATHER_POST_N);

        struct s2_ofdm_sym_pkt pkt;
        struct s2_ofdm_rot_slice_params rsp;
        std::memset(&pkt, 0, sizeof pkt);
        std::memset(&rsp, 0, sizeof rsp);
        s2_ofdm_demod_prep_slice_dg(&dem, z_post, post_half, c, g - dem.g_baked,
                                   good, ph, bpwr, sym_idx, &pkt, &rsp);
        s2_ofdm_rot_slice_emu(z_mrc, &rsp, pkt.nib);

        /* Match ap_ofdm.c's 2-bank (8-symbol) pre-stream warm-start before emitting USB chunks */
        if (sym_idx >= 8u) {
            ofdm_frontend_push_s2_pkt(fe, pkt.sym_idx, pkt.ph, pkt.flags, pkt.inner_q15, pkt.evm_q15,
                                     pkt.band_pwr, pkt.dl_iq, pkt.nib, on_frame_check, &ctx);
            syms_out++;
        }
        pos += size_t(hdz::T);
        if (slip_req != 0) {
            if (slip_req < 0 && pos >= size_t(-slip_req)) pos -= size_t(-slip_req);
            else if (slip_req > 0) pos += size_t(slip_req);
        }
    }

    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    const uint64_t max_drop = (&tx_mode == &hdz::k720p60) ? 0u : 2u;
    /* the frames sent in sec, less the two before the mode was told, the first and the last */
    const double per_frame = (double(tx_mode.long_every) * tx_mode.frame + 1.0) / tx_mode.long_every;
    const int least = int(sec * 27e6 / (double(hdz::T) * per_frame)) - 4;
    const bool pass = st.locked && st.dropped <= max_drop &&
                      ctx.frames >= std::max(5, least) && ctx.bar_checks_ok == ctx.frames && ctx.row_mismatches == 0 &&
                      st.evm_db <= -18.0 && osd->have_status && osd->status[0] == exp_status;
    std::printf("[%s] syms=%u sh=%d locked=%d mode=%s frames=%llu dropped=%llu evm=%.1fdB osd_pkts=%llu status=0x%02x bar_ok=%d/%d row_mis=%d %s\n",
                label, syms_out, dem.sh, st.locked, st.mode ? st.mode->name : "?",
                (unsigned long long)st.frames, (unsigned long long)st.dropped, st.evm_db,
                (unsigned long long)osd->packets, osd->have_status ? osd->status[0] : 0,
                ctx.bar_checks_ok, ctx.frames, ctx.row_mismatches, pass ? "ok" : "FAIL");
    ofdm_frontend_destroy(fe);
    return pass ? 0 : 1;
}

/* One transmitter for `sec` seconds over the native 27.000 MS/s IQ66 path (E3T), at a given SNR and with or without
 * fades: what came of its frames. For comparing 540p90 (284 symbols a frame, 90 a second) with 720p60 (426, 60) under
 * the same channel. */
struct LongRun {
    const char *mode = nullptr;
    uint64_t frames = 0, dropped = 0;
    int shown = 0, bars_ok = 0, row_mis = 0;
    bool locked = false, status_ok = false;
};

static LongRun run_hw27_long(const hdz::Mode &tx_mode, int status, double snr_db, bool fades, double sec) {
    kp::hdztx::Options opt;
    opt.mode = &tx_mode;
    opt.offset_hz = -15500.0;
    opt.status = status;
    opt.snr_db = snr_db;
    opt.seed = 90u;
    /* fades of 40 ms down to 3 % every 0.25 s: a few frames each, at another place in the frame every time */
    if (fades) opt.fade_a = [](double t) { const double p = std::fmod(t, 0.25); return (p > 0.1 && p < 0.14) ? 0.03 : 1.0; };
    kp::hdztx::Transmitter tx(opt);

    const size_t n40 = size_t(sec * 40e6);
    std::vector<int16_t> iq40(n40 * 2);
    tx.next(iq40.data(), nullptr, n40);
    std::vector<int16_t> iq27;
    resample_40_to_2700_hq(iq40, iq27);
    std::vector<int16_t>().swap(iq40);
    const size_t n27 = iq27.size() / 2;
    const uint32_t FR27 = 21152u;

    uint32_t peak = 0;
    for (size_t i = 0; i < iq27.size(); i += 32) peak = std::max(peak, uint32_t(std::abs(int(iq27[i]))));
    uint32_t shift = iqp_pick_shift(IQP_FMT_IQ66_27M, peak, 99u);

    LongRun r;
    ofdm_frontend_t *fe = ofdm_frontend_create(27000000u, 0.0, 8, OFDM_BAND_WIDE);
    ofdm_resampler_t rs;
    if (!fe || ofdm_resampler_init(&rs, 27000000u, 0.0, OFDM_BAND_WIDE) < 0) return r;
    CheckCtx ctx;
    ofdm_frontend_set_row_cb(fe, on_row_check, &ctx);
    std::vector<uint8_t> pkt(iqp_payload_bytes(IQP_FMT_IQ66_27M, FR27) + 4u);
    std::vector<ofdm_cf_t> rs_out(ofdm_resampler_capacity(&rs, FR27));
    for (size_t off = 0; off + FR27 <= n27; off += FR27) {
        uint32_t fpk = 0;
        for (size_t i = off; i < off + FR27; i += 16)
            fpk = std::max({ fpk, uint32_t(std::abs(int(iq27[2 * i]))), uint32_t(std::abs(int(iq27[2 * i + 1]))) });
        const uint32_t frame_shift = shift;
        ofdm_pack_iq66_27m_ref(iq27.data() + 2 * off, FR27, uint8_t(frame_shift), pkt.data());
        shift = iqp_pick_shift(IQP_FMT_IQ66_27M, fpk, frame_shift);
        const size_t got = ofdm_resampler_process_iq66(&rs, pkt.data(), FR27, uint8_t(frame_shift), rs_out.data());
        ofdm_frontend_push_resampled(fe, rs_out.data(), got, on_frame_check, &ctx);
    }
    ofdm_frontend_drain(fe);
    ofdm_status_t st;
    ofdm_frontend_status(fe, &st);
    const ofdm_osd_t *osd = ofdm_frontend_osd(fe);
    r.mode = st.mode ? st.mode->name : "?";
    r.frames = st.frames;
    r.dropped = st.dropped;
    r.shown = ctx.frames;
    r.bars_ok = ctx.bar_checks_ok;
    r.row_mis = ctx.row_mismatches;
    r.locked = st.locked;
    r.status_ok = status < 0 || (osd->have_status && osd->status[0] == uint8_t(status));
    ofdm_resampler_free(&rs);
    ofdm_frontend_destroy(fe);
    return r;
}

/* 540p90 against 720p60 over the same channel, a second each: 540p90 has to bring its 90 pictures a second about as
 * whole as 720p60 its 60, stay in its mode through fades and long frames (one in 11), and not lose more of its
 * pictures than 720p60. Without the data link 540p90 is not told from 1080p30 by its symbols (mode.h ModeReader), and
 * no picture may be shown as another mode's. */
static int run_540p90_vs_720p60() {
    int fail = 0;
    struct Case { const char *name; double snr; bool fades; } cases[] = {
        { "clean", 30.0, false }, { "12 dB", 12.0, false }, { "fades", 30.0, true },
    };
    for (const Case &c : cases) {
        const double sec = 1.0;
        const LongRun a = run_hw27_long(hdz::k720p60, 0x99, c.snr, c.fades, sec);
        const LongRun b = run_hw27_long(hdz::k540p90, 0xEE, c.snr, c.fades, sec);
        const double fa = double(a.shown) / (sec * 60.0), fb = double(b.shown) / (sec * 90.0);
        const double ga = a.shown ? double(a.bars_ok) / a.shown : 0.0, gb = b.shown ? double(b.bars_ok) / b.shown : 0.0;
        const bool ok = b.locked && b.status_ok && std::strcmp(b.mode, "540p90") == 0 &&
                        fb >= fa - 0.08 && gb >= ga - 0.08 &&
                        (c.fades || c.snr < 20.0 || (fb >= 0.9 && gb == 1.0 && b.row_mis == 0));
        std::printf("[E3T 27.0M 1 s %-5s] 720p60: %d/%d shown (%.0f %%), whole %d, dropped %llu | 540p90: %d/%d shown (%.0f %%), "
                    "whole %d, dropped %llu, mode %s (nv12 %d/%d) %s\n",
                    c.name, a.shown, int(sec * 60), 100.0 * fa, a.bars_ok, (unsigned long long)a.dropped,
                    b.shown, int(sec * 90), 100.0 * fb, b.bars_ok, (unsigned long long)b.dropped, b.mode, a.row_mis, b.row_mis,
                    ok ? "ok" : "FAIL");
        fail |= !ok;
    }
    /* No data link: whatever is shown must be 540p90's own pictures, never cells laid out as 720p60 or 1080p30 */
    const LongRun n = run_hw27_long(hdz::k540p90, -1, 30.0, false, 0.5);
    const bool n_ok = n.bars_ok == n.shown && (n.shown == 0 || std::strcmp(n.mode, "540p90") == 0);
    std::printf("[E3T 27.0M 540p90 without data link] shown %d (whole %d), mode %s %s\n", n.shown, n.bars_ok, n.mode,
                n_ok ? "ok" : "FAIL");
    fail |= !n_ok;
    return fail;
}

int main(int argc, char **argv) {
    ofdm_blocks_init();
    if (argc >= 3 && std::strcmp(argv[1], "--gen-iq66") == 0) {
        int vf = (argc >= 4) ? std::atoi(argv[3]) : 120;
        return generate_iq66_bench(argv[2], vf);
    }
    int fail = check_channels();
    fail |= run_40m_test("40M 540p60 Narrow", hdz::k540p60, OFDM_BAND_NARROW, 0x33);
    fail |= run_40m_test("40M 720p60 Wide",   hdz::k720p60, OFDM_BAND_WIDE,   0x99);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60",              hdz::k540p60, OFDM_BAND_NARROW, 0x33,     0.0, false);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 -15.5kHz CFO", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 Mirrored IQ",  hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, true);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 receiver DC",  hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 1.0);
    /* as on the goggles: the equalizer on its own thread */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 two threads",  hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 1.0, true);
    /* fpvDROID #90: tries with no signal keep their sums; a VTX switched on locks as before, on an even and an odd try
     * (100 symbols = 127 200 input pairs later) */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 VTX on later", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 3000000);
    /* the radio's shift changes as the level moves: the samples must keep their scale across frames */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 fading, shift per frame", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 0, 12.0);
    /* one antenna, with its own phase, gain and receiver DC (the receiver now keeps one: view.c strongest_antenna) */
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 one antenna", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 0, 0.0, 1);
    (void)run_sparrow2_iq44_test("Sparrow2 20.48M 720p60 one antenna (info)", hdz::k720p60, OFDM_BAND_WIDE, 0x99, -15500.0, false, 0.0, false, 0, 0.0, 1);
    /* two antennas, the radio changing between them every millisecond (RADIO_ALL): what the receiver did before */
    run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 antennas hop 1ms (info)", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 0, 0.0, 2, 1.0);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 VTX on later+", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0, false, 0.0, false, 3127200);
    /* Informational: check what 20.48 MS/s sees on Wideband 720p60 (23.4 MHz > 20.48 MHz Nyquist) */
    (void)run_sparrow2_iq44_test("Sparrow2 20.48M 720p60 Wide (info)",    hdz::k720p60, OFDM_BAND_WIDE,   0x99, -15500.0, false);
    /* Sparrow2 bw=5 tap=1 direct (30.72 MS/s IQ44): fits both Wideband 720p60 (27 MS/s) and Narrowband 540p60 */
    fail |= run_sparrow2_30m_test("Sparrow2 30.72M direct 720p60 Wide",   hdz::k720p60, OFDM_BAND_WIDE,   0x99, -15500.0);
    fail |= run_sparrow2_30m_test("Sparrow2 30.72M direct 540p60 Narrow", hdz::k540p60, OFDM_BAND_NARROW, 0x33, -15500.0);
    /* Sparrow2 X.5 MHz LO grid (-500 kHz offset + CFO) */
    fail |= run_sparrow2_30m_test("Sparrow2 30.72M direct 720p60 -500kHz LO", hdz::k720p60, OFDM_BAND_WIDE,   0x99, -515500.0);
    fail |= run_sparrow2_iq44_test("Sparrow2 20.48M 540p60 -500kHz LO",       hdz::k540p60, OFDM_BAND_NARROW, 0x33, -515500.0, false);
    /* Sparrow2 CP offload (30.72 MS/s -> 27.00 MS/s polyphase + 1:1 bypass) */
    fail |= run_sparrow2_cp27_test("Sparrow2 CP 27.0M 720p60 Wide",           hdz::k720p60, OFDM_BAND_WIDE,   0x99,  -15500.0);
    fail |= run_sparrow2_cp27_test("Sparrow2 CP 27.0M 720p60 -500kHz LO",     hdz::k720p60, OFDM_BAND_WIDE,   0x99, -515500.0);
    /* Sparrow2 CP offload IQ88 (8-bit + wider filter + adaptive MMSE reg + streaming row IDCT) */
    fail |= run_sparrow2_cp27_packed_test("Sparrow2 CP 27.0M IQ88 720p60 Wide",         hdz::k720p60, OFDM_BAND_WIDE, 0x99,  -15500.0,  0.0, false);
    fail |= run_sparrow2_cp27_packed_test("Sparrow2 CP 27.0M IQ88 720p60 -500kHz+bw5",  hdz::k720p60, OFDM_BAND_WIDE, 0x99, -515500.0, 28.0, false);
    /* Sparrow2 CP offload IQ66 (6-bit packed 40.5 MB/s + wider filter + streaming row IDCT) */
    fail |= run_sparrow2_cp27_packed_test("Sparrow2 CP 27.0M IQ66 720p60 Wide",         hdz::k720p60, OFDM_BAND_WIDE, 0x99,  -15500.0,  0.0, true);
    fail |= run_sparrow2_cp27_packed_test("Sparrow2 CP 27.0M IQ66 720p60 -500kHz+bw5",  hdz::k720p60, OFDM_BAND_WIDE, 0x99, -515500.0, 28.0, true);
    fail |= run_sparrow2_cp27_packed_test("Sparrow2 CP 27.0M IQ66 720p60 Quad Switch",   hdz::k720p60, OFDM_BAND_WIDE, 0x99,  -15500.0,  0.0, true, true);
    fail |= run_cp_s4_continuity_test();
    fail |= run_sparrow2_mrc4_e2e_test("Sparrow2 MRC4 + CP S4 720p60 Wide", false, false);
    fail |= run_sparrow2_mrc4_e2e_test("Sparrow2 MRC4 + CP S4 1-Ant Clip",  true, false);
    fail |= run_sparrow2_mrc4_e2e_test("Sparrow2 MRC4 every frame", false, true);
    fail |= run_sparrow2_mrc4_e2e_test("Sparrow2 MRC4 every frame 1-Ant Clip", true, true);
    /* Sparrow2 native RXDFE 27.000 MS/s + HW +500 kHz NCO -> direct IQ66 (0% CP load) */
    fail |= run_sparrow2_hw27_iq66_test("Sparrow2 HW 27.0M IQ66 720p60 +NCO",   hdz::k720p60, OFDM_BAND_WIDE, 0x99, -15500.0, false);
    fail |= run_sparrow2_hw27_iq66_test("Sparrow2 HW 27.0M IQ66 720p60 Mirror", hdz::k720p60, OFDM_BAND_WIDE, 0x99, -15500.0, true);
    fail |= run_sparrow2_hw27_iq66_test("Sparrow2 HW 27.0M IQ66 540p90 +NCO",   hdz::k540p90, OFDM_BAND_WIDE, 0xEE, -15500.0, false);
    /* Sparrow2 Phase C standalone 2-ant MRC demodulator (AP+DSP -> 480 B/sym s2_ofdm_sym_pkt -> thin host) */
    fail |= run_sparrow2_phase_c_test("Sparrow2 Phase C 2-Ant MRC 720p60",      hdz::k720p60, OFDM_BAND_WIDE, 0x99, -15500.0);
    fail |= run_sparrow2_phase_c_test("Sparrow2 Phase C 2-Ant MRC 540p90",      hdz::k540p90, OFDM_BAND_WIDE, 0xEE,  +8200.0);
    fail |= run_sparrow2_phase_c_test("Sparrow2 Phase C 2-Ant MRC 540p90 1 s",  hdz::k540p90, OFDM_BAND_WIDE, 0xEE,  +8200.0, 1.0);
    /* 540p90 (90 pictures a second) over a second against 720p60 on the same channel */
    fail |= run_540p90_vs_720p60();

    /* Verify clean-room NV12 pixel-QA analyzer accepts structured color-bar frames and rejects solid/snow frames */
    {
        const uint32_t W = 1280u, H = 720u;
        std::vector<uint8_t> y_good(W * H), uv_good(W * (H / 2u));
        std::vector<uint8_t> y_snow(W * H), uv_snow(W * (H / 2u));
        std::vector<uint8_t> y_solid(W * H, 128u), uv_solid(W * (H / 2u), 128u);
        std::mt19937 qr(0x51415453u);
        for (uint32_t r = 0; r < H; r++) {
            for (uint32_t c = 0; c < W; c++) {
                y_good[r * W + c] = uint8_t(32u + ((c / 160u) * 28u));
                y_snow[r * W + c] = uint8_t(qr() & 0xffu);
            }
        }
        for (uint32_t r = 0; r < H / 2u; r++) {
            for (uint32_t c = 0; c < W; c++) {
                uv_good[r * W + c] = uint8_t(110u + ((c / 320u) * 12u));
                uv_snow[r * W + c] = uint8_t(qr() & 0xffu);
            }
        }
        ofdm_nv12_qa_t qa_g, qa_b;
        ofdm_nv12_qa_init(&qa_g, 1);
        ofdm_nv12_qa_init(&qa_b, 1);
        ofdm_nv12_qa_push(&qa_g, y_good.data(), uv_good.data(), W, H, W);
        /* Slight motion on frame 2 */
        for (auto &px : y_good) px = uint8_t(px + 2u);
        ofdm_nv12_qa_push(&qa_g, y_good.data(), uv_good.data(), W, H, W);
        ofdm_nv12_qa_push(&qa_b, y_solid.data(), uv_solid.data(), W, H, W);
        ofdm_nv12_qa_push(&qa_b, y_snow.data(), uv_snow.data(), W, H, W);
        ofdm_nv12_qa_summary_t sg, sb;
        ofdm_nv12_qa_finish(&qa_g, &sg);
        ofdm_nv12_qa_finish(&qa_b, &sb);
        ofdm_nv12_qa_free(&qa_g);
        ofdm_nv12_qa_free(&qa_b);
        const bool qa_ok = (sg.frames == 2 && sg.bad_vis == 0 && sg.y_std >= 15.0 && sg.spat_r >= 0.90 &&
                            sg.uv_jit <= 5.0 && sg.inter_med <= 5.0 && sg.frozen == 0 &&
                            sb.frames == 2 && sb.bad_vis == 2);
        std::printf("[NV12 Pixel-QA Analyzer             ] good(y_std=%.1f spat_r=%.3f uv_jit=%.2f bad=%d) bad_rej=%d/2 %s\n",
                    sg.y_std, sg.spat_r, sg.uv_jit, sg.bad_vis, sb.bad_vis, qa_ok ? "ok" : "FAIL");
        if (!qa_ok) fail = 1;
    }

    std::printf("RESULT: %s\n", fail ? "FAIL" : "ALL PASS");
    return fail;
}
