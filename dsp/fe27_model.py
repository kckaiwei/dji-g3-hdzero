#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
fe27_model.py — bit-exact model of the planned N3 DSP front end, checked against the host's float path.

The DSP front end replaces, for the N3 (zv300, 4 antennas, 30.72 MS/s int8 ring), the work the goggles'
main CPU does in view/ofdm_resample.c:

    ring int8 {I0 Q0 I1 Q1 I2 Q2 I3 Q3}  ->  combine (weights from the radio's ARM core)
      -> DC removal -> mix by +500 kHz -> resample 30.72 -> 27 MS/s (225/256, 4 taps) -> int16 [Q:I]

The int16 output goes back to the radio's ARM core, which packs it as IQ44 (or IQ66/IQ88) at 27 MS/s, as
`IQP_FMT_*_27M` with `IQP_F_NCO_500K`, so the host takes its direct path with no mix and no resampler.

Every integer step below copies what the CEVA-XC vector ops do in dsp/ceva_sim.py:
  * VA.vmpyxp{,conj} with a Q15 shift: (a*b +- c*d) >> 15, sum first, then floor; results wrap at 16 bits.
  * VB.vadd16 / vsub16 wrap at 16 bits; there is no saturating add.
The model counts every wrap: a wrap is a hard error, so the scales are chosen to rule it out.

Block = 1536 input samples = one period of the +500 kHz phasor (25/1536 turn per sample) = 6 periods of the
256-in/225-out resampler, so every block gives exactly 1350 outputs and the tables never change.

Run:  python dsp/fe27_model.py          (prints SNRs; exits 1 if a check fails)
"""
from __future__ import annotations

import sys

import numpy as np

FS_IN = 30_720_000
UP, DOWN, TAPS = 225, 256, 4
BLOCK = 1536                      # input samples per DSP block
OUT_PER_BLOCK = BLOCK * UP // DOWN  # 1350
LANES = 15                        # outputs per FIR group (225 = 15 * 15)
GROUPS = OUT_PER_BLOCK // LANES   # 90
FIR_SPAN = 7                      # per-lane taps after aligning (0..3 skips + 4 taps)
NCO_NUM = 25                      # +500 kHz = 25/1536 turn per sample
HOST_BLOCK = 4096                 # OFDM_RS_BLOCK
DC_KMAX = 64


# ---------------------------------------------------------------- helpers
def wrap16(v: np.ndarray) -> tuple[np.ndarray, int]:
    """Wrap to int16 as the vector unit does; also return how many values left the int16 range."""
    v = np.asarray(v, dtype=np.int64)
    bad = int(np.count_nonzero((v < -32768) | (v > 32767)))
    return ((v + 32768) & 0xFFFF) - 32768, bad


def prototype() -> np.ndarray:
    """The 900-tap Kaiser-windowed sinc of ofdm_resampler_init (wideband), normalised to DC gain `up`."""
    n = UP * TAPS
    fs = FS_IN * UP
    fc = 12.9e6 / fs
    beta = 2.5
    mid = (n - 1) * 0.5
    t = np.arange(n) - mid
    r = t / mid
    with np.errstate(invalid="ignore", divide="ignore"):
        sinc = np.where(t == 0, 2 * fc, np.sin(2 * np.pi * fc * t) / (np.pi * t))
    p = sinc * np.i0(beta * np.sqrt(np.clip(1 - r * r, 0, None))) / np.i0(beta)
    return p * UP / p.sum()       # host scale is up/sum/32768 for int16 input; here unity gain per phase


def out_index(j: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """For output j: the newest input sample n_j and the phase, as ofdm_resampler_process walks them."""
    t = j.astype(np.int64) * DOWN
    return t // UP, t % UP


# ---------------------------------------------------------------- the host path (float), as in ofdm_resample.c
def host_dc_mix_resample(z: np.ndarray, offset_hz: float = -500_000.0) -> np.ndarray:
    """Float copy of ofdm_resampler_process: running-mean DC per 4096 block, mix, 4-tap polyphase."""
    n = len(z)
    x = z.astype(np.complex128).copy()
    mean = 0j
    blocks = 0
    for b0 in range(0, n, HOST_BLOCK):
        if b0 > 0:
            k = min(blocks + 1, DC_KMAX)
            mean += (z[b0 - HOST_BLOCK:b0].sum() / HOST_BLOCK - mean) / k
            blocks = k
        x[b0:b0 + HOST_BLOCK] -= mean
    cps = -offset_hz / FS_IN
    x *= np.exp(2j * np.pi * cps * np.arange(n))
    return resample_float(x)


def resample_float(x: np.ndarray) -> np.ndarray:
    p = prototype()
    n_out = (len(x) * UP) // DOWN
    j = np.arange(n_out)
    nj, ph = out_index(j)
    y = np.zeros(n_out, dtype=np.complex128)
    for k in range(TAPS):
        idx = nj - k
        xs = np.where(idx >= 0, x[np.clip(idx, 0, None)], 0)
        y += p[ph + UP * k] * xs
    return y


# ---------------------------------------------------------------- DSP tables
def nco_table() -> np.ndarray:
    """1536 Q15 phasors e^{+j 2 pi 25 n / 1536}, packed per lane as [im:re] int16."""
    a = 2 * np.pi * NCO_NUM * np.arange(BLOCK) / BLOCK
    cr = np.round(np.cos(a) * 32767).astype(np.int64)
    ci = np.round(np.sin(a) * 32767).astype(np.int64)
    return cr, ci


def fir_tables():
    """Per group g (0..89) the input start (relative to the block) and per lane l (0..14) 7 Q15 taps.

    Lane l of group g makes output j = 15 g + l:  y_j = sum_s G[g, l, s] * x[base_g + l + s],
    with base_g = n_{15g} - 3, so the lane's 4 real taps sit at s = e_l .. e_l + 3, e_l = n_j - n_{15g} - l.
    The DSP reads x[base_g + s .. +15] with one unaligned vector load per s, so there is no gather.
    """
    p = prototype()
    coef = np.round(p * 32768).astype(np.int64)
    assert coef.max() <= 32767 and coef.min() >= -32768, "taps do not fit Q15"
    G = np.zeros((GROUPS, LANES + 1, FIR_SPAN), dtype=np.int64)   # lane 15 is spare (0 taps)
    base = np.zeros(GROUPS, dtype=np.int64)
    for g in range(GROUPS):
        n0, _ = out_index(np.array([LANES * g]))
        base[g] = n0[0] - (TAPS - 1)
        for l in range(LANES):
            nj, ph = out_index(np.array([LANES * g + l]))
            e = int(nj[0] - n0[0] - l)
            assert 0 <= e <= FIR_SPAN - TAPS, (g, l, e)
            for k in range(TAPS):
                G[g, l, e + (TAPS - 1) - k] = coef[ph[0] + UP * k]
    return base, G, coef


# ---------------------------------------------------------------- the DSP path (integer, bit-exact to the plan)
class Fe27:
    """State kept in DSP DMEM between blocks: 3+ samples of history and the DC filter."""

    def __init__(self, w: np.ndarray, wgain: int, dc_shift: int = 7, rnd: int = 2):
        # w: 4 complex weights (sum |w|^2 = 1); the ARM core writes W = round(w * wgain) as int16
        self.Wr = np.round(w.real * wgain).astype(np.int64)
        self.Wi = np.round(w.imag * wgain).astype(np.int64)
        self.cr, self.ci = nco_table()
        self.base, self.G, _ = fir_tables()
        self.hist = np.zeros(TAPS - 1, dtype=np.int64)  # mixed samples before the block (re, im)
        self.hist_i = np.zeros(TAPS - 1, dtype=np.int64)
        self.M_i = 0                     # 1536 * mean, fixed point, as the scalar unit keeps it
        self.M_q = 0
        self.blocks = 0
        self.dc_shift = dc_shift
        self.rnd = rnd                   # added to every output: the 4 floors of the FIR and 1 of the mix
        self.vsh = 0                     # then each half shifted by this (VB.vshiftw), as the ARM core's 4-bit pack wants
        self.wraps = 0

    def combine(self, raw: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """raw: (1536, 8) int8 [I0 Q0 I1 Q1 I2 Q2 I3 Q3]. Mirrors the vector sequence per antenna pair:
        A = I*256 (vshiftw +8), B = Q*256 (vand 0xFF00FF00), W = [w_hi:w_lo] of the pair,
        re = vmpyxp_conj(A, WR) - vmpyxp_conj(B, WI)    (low halves; one floor per product pair)
        im = vmpyxp_conj(B, WR) + vmpyxp_conj(A, WI)
        then the two pairs are added (vadd16; wrapping, so the order of the sums does not matter)."""
        I = raw[:, 0::2].astype(np.int64) * 256
        Q = raw[:, 1::2].astype(np.int64) * 256
        re = np.zeros(len(raw), dtype=np.int64)
        im = np.zeros(len(raw), dtype=np.int64)
        for a0 in (0, 2):
            a1 = a0 + 1
            r1 = (I[:, a0] * self.Wr[a0] + I[:, a1] * self.Wr[a1]) >> 15
            r2 = -((Q[:, a0] * self.Wi[a0] + Q[:, a1] * self.Wi[a1]) >> 15)
            i1 = (Q[:, a0] * self.Wr[a0] + Q[:, a1] * self.Wr[a1]) >> 15
            i2 = (I[:, a0] * self.Wi[a0] + I[:, a1] * self.Wi[a1]) >> 15
            for v in (r1, r2, i1, i2):
                self.wraps += wrap16(v)[1]
            pr, b1 = wrap16(r1 + r2)
            pi, b2 = wrap16(i1 + i2)
            self.wraps += b1 + b2
            re, b3 = wrap16(re + pr)
            im, b4 = wrap16(im + pi)
            self.wraps += b3 + b4
        return re, im

    def dc(self, re: np.ndarray, im: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Subtract the DC of earlier blocks; then update it from this block's sum (scalar unit, no divide).
        M = 1536 * mean; M += (sum - M) >> s with s growing 0..dc_shift; dc = (M * 43691) >> 26 (~ M / 1536)."""
        di = (self.M_i * 43691) >> 26
        dq = (self.M_q * 43691) >> 26
        si, sq = int(re.sum()), int(im.sum())
        s = min(int(np.log2(self.blocks + 1)), self.dc_shift)
        self.M_i += (si - self.M_i) >> s
        self.M_q += (sq - self.M_q) >> s
        self.blocks += 1
        xr, b1 = wrap16(re - di)
        xi, b2 = wrap16(im - dq)
        self.wraps += b1 + b2
        return xr, xi

    def mix(self, xr: np.ndarray, xi: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """vmpyxp (not conj) with the phasor table: re = (a cr - b ci) >> 15, im = (a ci + b cr) >> 15."""
        mr, b1 = wrap16((xr * self.cr - xi * self.ci) >> 15)
        mi, b2 = wrap16((xr * self.ci + xi * self.cr) >> 15)
        self.wraps += b1 + b2
        return mr, mi

    def shift(self, v: np.ndarray) -> np.ndarray:
        """VB.vshiftw{ar} by vsh per 16-bit half: << vsh (wrapping) or >> -vsh (arithmetic)."""
        if self.vsh >= 0:
            r, b = wrap16(v << self.vsh)
            self.wraps += b
            return r
        return v >> -self.vsh

    def fir(self, mr: np.ndarray, mi: np.ndarray) -> np.ndarray:
        """90 groups x 15 lanes x 7 taps; each tap is vmpyxp(x, [0:g]) -> (x*g) >> 15 per half, summed by vadd16."""
        xr = np.concatenate([self.hist, mr])
        xi = np.concatenate([self.hist_i, mi])
        h = TAPS - 1
        yr = np.zeros(OUT_PER_BLOCK, dtype=np.int64)
        yi = np.zeros(OUT_PER_BLOCK, dtype=np.int64)
        lanes = np.arange(LANES)
        for g in range(GROUPS):
            ar = np.zeros(LANES, dtype=np.int64)
            ai = np.zeros(LANES, dtype=np.int64)
            for s in range(FIR_SPAN):
                idx = h + self.base[g] + lanes + s
                c = self.G[g, :LANES, s]
                ar, b1 = wrap16(ar + ((xr[idx] * c) >> 15))
                ai, b2 = wrap16(ai + ((xi[idx] * c) >> 15))
                self.wraps += b1 + b2
            ar, b1 = wrap16(ar + self.rnd)
            ai, b2 = wrap16(ai + self.rnd)
            self.wraps += b1 + b2
            ar, ai = self.shift(ar), self.shift(ai)
            yr[LANES * g:LANES * (g + 1)] = ar
            yi[LANES * g:LANES * (g + 1)] = ai
        self.hist = mr[-h:].copy()
        self.hist_i = mi[-h:].copy()
        return yr + 1j * yi

    def block(self, raw: np.ndarray) -> np.ndarray:
        re, im = self.combine(raw)
        xr, xi = self.dc(re, im)
        mr, mi = self.mix(xr, xi)
        return self.fir(mr, mi)


LIVE_WGAIN = 89 * 32        # fe27_run.h fe27_w32: the Q7 weights of length AP_MRC4_NORM (89), x 32
LIVE_WSH = 2                # so the DSP's output is the AP's sum >> 2


def pack_params(sh: int, wsh: int = 1) -> tuple[int, int]:
    """The pack's shift sh (the frame header's) as the FIR's (vsh, rnd), for a DSP output of the AP's sum >> wsh
    (1: weights x 64, the device tests; 2: x 32, fe27_run.h live). k = sh - wsh >= 1: (y + r) >> k, r = 2^(k-1)
    folded into rnd; k <= 0: y << -k. The ARM core then only saturates."""
    k = sh - wsh
    if k <= 0:
        return -k, 2
    return -k, 2 + (1 << (k - 1))


def clamp12(yr, yi) -> np.ndarray:
    """The DSP's output word of a sample (fe27_kernels.emit_clamp12): I and Q saturated to -32..31, as 6-bit fields
    I6 at 5:0, Q6 at 11:6, nothing above."""
    i6 = np.clip(np.asarray(yr, dtype=np.int64), -32, 31) & 63
    q6 = np.clip(np.asarray(yi, dtype=np.int64), -32, 31) & 63
    return (i6 | (q6 << 6)).astype(np.uint32)


PACK66_WORDS = (GROUPS * 15 * 12 + 31) // 32          # 507: one block's 1350 samples, 2025 bytes, then 3 zero bytes


def pack66(c12) -> bytes:
    """A block's 12-bit words (clamp12, in order) as IQP_FMT_IQ66_27M: two samples a pair p = s0 | s1 << 12,
    3 bytes little-endian; padded with zero bytes to PACK66_WORDS words (fe27_kernels.emit_sub_fe_pack66)."""
    v = np.asarray(c12, dtype=np.uint32) & 0xFFF
    p = v[0::2] | (v[1::2] << 12)
    b = np.stack([p & 0xFF, (p >> 8) & 0xFF, (p >> 16) & 0xFF], axis=1).astype(np.uint8).tobytes()
    return b + b"\0" * (4 * PACK66_WORDS - len(b))


def realign_frame(blocks) -> bytes:
    """hook/fe27_run.h fe27_words_block + fe27_words_end: each block's PACK66_WORDS words (pack66) into the frame
    as whole words, block k shifted by 8 * (k mod 4) bits behind the carried tail. The frame should be the blocks'
    2025 bytes one after the other, plus up to 3 bytes past them."""
    M = 0xFFFFFFFF
    out, tail, n = [], 0, 0
    for b in blocks:
        t = [int(x) for x in np.frombuffer(b, dtype="<u4")]
        if n == 0:
            out += t[:506]
            tail = t[506]
        else:
            a, c = 8 * n, 32 - 8 * n
            for x in t[:506]:
                out.append(((x << a) | tail) & M)
                tail = x >> c
            x = ((t[506] << a) | tail) & M
            if n == 3:
                out.append(x)
                tail = 0
            else:
                tail = x
        n = (n + 1) & 3
    if n:
        out.append(tail)
    return np.array(out, dtype="<u4").tobytes()


def verify_realign(frames: int = 300, seed: int = 3) -> int:
    rng = np.random.default_rng(seed)
    bad = 0
    for _ in range(frames):
        blocks = [pack66(rng.integers(0, 4096, GROUPS * 15)) for _ in range(int(rng.integers(1, 9)))]
        want = b"".join(b[:2025] for b in blocks)
        got = realign_frame(blocks)
        bad += int(got[:len(want)] != want or not 0 <= len(got) - len(want) < 4)
    print(f"[{'PASS' if bad == 0 else 'FAIL'}] fe27 realign (hook/fe27_run.h): {frames} frames of 1..8 blocks, {bad} wrong")
    return bad


# ---------------------------------------------------------------- today's path: ARM combine to IQ44 at 30.72
def sat(v: np.ndarray, bits: int) -> np.ndarray:
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    return np.clip(v, lo, hi)


def rshift(v: np.ndarray, sh: int) -> np.ndarray:
    """Round to nearest (add half, then shift): a plain >> leaves a -0.5 step DC that nothing removes at 27M."""
    v = np.asarray(v, dtype=np.int64)
    return (v + ((1 << sh) >> 1)) >> sh


def pick_shift(sigma: float, target: float) -> int:
    """Power-of-two step nearest (in log) to sigma/target, as the ARM's level control picks a shift."""
    return max(0, int(round(np.log2(max(sigma, 1e-9) / target))))


def today_iq44(raw: np.ndarray, w: np.ndarray, target: float = 3.0) -> np.ndarray:
    """ap_mrc4_sum1: Q7 weights with |w| = 89, int sums, sat4(x >> sh) at 30.72; returned as nibble values."""
    wr = np.round(w.real * 89).astype(np.int64)
    wi = np.round(w.imag * 89).astype(np.int64)
    I = raw[:, 0::2].astype(np.int64)
    Q = raw[:, 1::2].astype(np.int64)
    oi = (I * wr - Q * wi).sum(axis=1)
    oq = (Q * wr + I * wi).sum(axis=1)
    sh = pick_shift(np.sqrt((oi.var() + oq.var()) / 2), target)
    return sat(oi >> sh, 4) + 1j * sat(oq >> sh, 4)


# ---------------------------------------------------------------- test signal
def make_raw(n: int, rng: np.random.Generator, rms: float, snr_db: list[float], gains: list[float],
             bw_hz: float = 9.0e6, center_hz: float = -500_000.0, dc=(3, -2)) -> tuple[np.ndarray, np.ndarray]:
    """Band-limited complex Gaussian (an OFDM-like stand-in) at -500 kHz, 4 antennas with random phases,
    own gains and noise, a small ADC DC, rounded and clipped to int8. Returns raw (n, 8) and the MRC weights."""
    f = np.fft.fftfreq(n, 1 / FS_IN)
    spec = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) * (np.abs(f - center_hz) < bw_hz)
    s = np.fft.ifft(spec)
    s /= np.sqrt(np.mean(np.abs(s) ** 2))
    h = np.array(gains) * np.exp(2j * np.pi * rng.random(4))
    raw = np.zeros((n, 8), dtype=np.int64)
    for a in range(4):
        noise = (rng.standard_normal(n) + 1j * rng.standard_normal(n)) / np.sqrt(2) * 10 ** (-snr_db[a] / 20)
        x = (h[a] * s + abs(h[a]) * noise) * rms
        raw[:, 2 * a] = np.clip(np.round(x.real + dc[0]), -128, 127)
        raw[:, 2 * a + 1] = np.clip(np.round(x.imag + dc[1]), -128, 127)
    # dominant eigenvector of the sample covariance, as ap_mrc4_frame estimates it; w = conj(v), sum |w|^2 = 1
    X = raw[:, 0::2] + 1j * raw[:, 1::2]
    X = X - X.mean(axis=0)
    C = X.conj().T @ X / n
    _, vec = np.linalg.eigh(C)
    v = vec[:, -1]
    return raw, np.conj(v) / np.linalg.norm(v)


def snr_db(ref: np.ndarray, y: np.ndarray) -> float:
    """SNR of y against ref after the best complex gain (scale and phase do not count)."""
    a = np.vdot(y, ref) / np.vdot(y, y)
    e = ref - a * y
    return 10 * np.log10(np.sum(np.abs(ref) ** 2) / np.sum(np.abs(e) ** 2))


# ---------------------------------------------------------------- checks
def bound_check(wgain: int) -> tuple[float, float]:
    """Worst case |re|, |im| through the chain for any int8 input and any unit-norm weights, against 32767."""
    _, G, coef = fir_tables()
    comb = 128 * np.sqrt(2) * 2 * wgain / 128          # |sum w_a x_a| <= |x|max * sum|w_a| <= 128 sqrt2 * 2
    after_dc = 2 * comb                                 # minus a DC no larger than the peak itself
    fir_l1 = max(np.abs(coef[ph + UP * np.arange(TAPS)]).sum() for ph in range(UP)) / 32768
    return comb, after_dc * fir_l1


def run(n_blocks: int = 200, seed: int = 1, rms: float = 18.0, snr=(22, 18, 12, 6), gains=(1.0, 0.8, 0.5, 0.3),
        wgain: int = 4096, verbose: bool = True) -> dict:
    rng = np.random.default_rng(seed)
    n = n_blocks * BLOCK
    raw, w = make_raw(n, rng, rms, list(snr), list(gains))
    # float reference: the same combine in float, then the host's DC / mix / resampler
    z = (raw[:, 0::2] + 1j * raw[:, 1::2]) @ w
    ref = host_dc_mix_resample(z)

    fe = Fe27(w, wgain)
    dsp = np.concatenate([fe.block(raw[b * BLOCK:(b + 1) * BLOCK]) for b in range(n_blocks)])

    # today: IQ44 at 30.72 on the ARM core, then the host float DC / mix / resampler
    today = host_dc_mix_resample(today_iq44(raw, w))

    skip = len(ref) // 4                                # let both DC filters settle
    r = ref[skip:]
    res = {"wraps": fe.wraps, "dsp_vs_float": snr_db(r, dsp[skip:]), "today_iq44": snr_db(r, today[skip:])}
    sigma = np.sqrt(np.mean(np.abs(dsp[skip:]) ** 2) / 2)
    for name, bits, target in (("new_iq44", 4, 3.0), ("new_iq66", 6, 7.6), ("new_iq88", 8, 25.0)):
        sh = pick_shift(sigma, target)
        q = sat(rshift(dsp.real, sh), bits) + 1j * sat(rshift(dsp.imag, sh), bits)
        res[name] = snr_db(r, q[skip:])
    # IQ44 with a free gain (the DSP can scale by any factor, not only powers of two)
    best = max((snr_db(r, sat(np.round(dsp.real[skip:] * g), 4) + 1j * sat(np.round(dsp.imag[skip:] * g), 4)), g)
               for g in 3.0 / sigma * np.linspace(0.7, 1.4, 15))
    res["new_iq44_free_gain"] = best[0]
    res["dsp_sigma"] = sigma
    if verbose:
        print(f"  seed {seed} rms {rms:5.1f} snr {snr}: wraps {fe.wraps}, DSP int16 vs float {res['dsp_vs_float']:.1f} dB, "
              f"sigma {sigma:.0f} LSB")
        print(f"    4-bit today (30.72, ARM) {res['today_iq44']:.2f} dB | new 27M IQ44 {res['new_iq44']:.2f} dB "
              f"(free gain {res['new_iq44_free_gain']:.2f}) | IQ66 {res['new_iq66']:.2f} | IQ88 {res['new_iq88']:.2f}")
    return res


def verify_live_scale(verbose: bool = True) -> bool:
    """fe27_run.h's live scale (weights x 32, pack_params(sh, 2)) against the earlier x 64 (pack_params(sh, 1)):
    the 6-bit samples nearly as good against the float path at normal levels (one bit less inside the DSP: its roundings
    cost up to about 0.5 dB on the 6 bits' own 26 dB, about 0.1 dB on a link at -20 dB EVM; the limit is 0.6 dB), and no 16-bit wrap at full scale on all four antennas with a DC step,
    where x 64 wraps."""
    ok = True
    rng = np.random.default_rng(7)
    nb = 40
    raw, w = make_raw(nb * BLOCK, rng, 18.0, [22, 18, 12, 6], [1.0, 0.8, 0.5, 0.3])
    ref = host_dc_mix_resample((raw[:, 0::2] + 1j * raw[:, 1::2]) @ w)
    skip = len(ref) // 4
    for sh in (2, 3, 4, 5, 6):
        snr = []
        for wg, wsh in ((89 * 64, 1), (LIVE_WGAIN, LIVE_WSH)):
            fe = Fe27(w, wg)
            fe.vsh, fe.rnd = pack_params(sh, wsh)
            y = np.concatenate([fe.block(raw[b * BLOCK:(b + 1) * BLOCK]) for b in range(nb)])
            q = np.clip(y.real, -32, 31) + 1j * np.clip(y.imag, -32, 31)
            snr.append((snr_db(ref[skip:], q[skip:]), fe.wraps))
        good = snr[1][0] >= snr[0][0] - 0.6 and snr[1][1] == 0
        ok &= good
        if verbose:
            print(f"[{'PASS' if good else 'FAIL'}] live scale sh {sh}: 6-bit SNR against float x 32 {snr[1][0]:.2f} dB, "
                  f"x 64 {snr[0][0]:.2f} dB, wraps {snr[1][1]}")
    # full scale: the same int8 on all four antennas (one signal, in phase), random signs, after 8 blocks of +127 (the DC
    # filter's mean high) a swing to -128: the worst the bound allows
    n = 24 * BLOCK
    s = rng.choice(np.array([-128, 127]), size=(n, 2))
    s[:8 * BLOCK] = 127
    s[8 * BLOCK:12 * BLOCK] = -128
    raw = np.repeat(s[:, None, :], 4, axis=1).reshape(n, 8).astype(np.int8)
    wf = np.ones(4, dtype=complex) / 2
    wr = {}
    for wg, wsh in ((89 * 64, 1), (LIVE_WGAIN, LIVE_WSH)):
        fe = Fe27(wf, wg)
        fe.vsh, fe.rnd = pack_params(2, wsh)
        for b in range(24):
            fe.block(raw[b * BLOCK:(b + 1) * BLOCK])
        wr[wg] = fe.wraps
    good = wr[LIVE_WGAIN] == 0
    ok &= good
    if verbose:
        print(f"[{'PASS' if good else 'FAIL'}] full scale with a DC step: wraps x 32 (live) {wr[LIVE_WGAIN]}, "
              f"x 64 (before) {wr[89 * 64]}")
    return ok


def main() -> int:
    ok = True
    base, G, coef = fir_tables()
    steps = np.diff(base)
    print(f"tables: {GROUPS} groups x {LANES} lanes x {FIR_SPAN} taps ({GROUPS * 16 * FIR_SPAN * 2} B as int16), "
          f"group advance {sorted(set(steps.tolist()))}, tap range {coef.min()}..{coef.max()}")
    for wg in (LIVE_WGAIN, 4096, 89 * 64):
        comb, fin = bound_check(wg)
        safe = comb <= 32767 and fin <= 32767
        print(f"bound wgain {wg}: combine |.| <= {comb:.0f}, after DC and FIR <= {fin:.0f} -> {'safe' if safe else 'CAN WRAP'}"
              + ("  (live, fe27_run.h)" if wg == LIVE_WGAIN else ""))
        if wg in (LIVE_WGAIN, 4096) and not safe:
            ok = False
    ok &= verify_live_scale()
    print("SNR against the float host path (higher is better):")
    cases = [dict(seed=1), dict(seed=2, rms=30.0), dict(seed=3, rms=8.0, snr=(10, 10, 10, 10), gains=(1, 1, 1, 1)),
             dict(seed=4, rms=45.0, snr=(30, 30, 25, 3))]
    for c in cases:
        r = run(**c)
        # the DSP's own error must stay 18 dB under 4-bit noise (~19 dB), and the new 27M IQ44 (gain set by the
        # weight scale, as the ARM core will do it) within 1 dB of today's IQ44 at 30.72 + host resampler
        if r["wraps"] or r["dsp_vs_float"] < 37 or r["new_iq44_free_gain"] < r["today_iq44"] - 1.0:
            ok = False
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
