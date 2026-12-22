#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
fe27_kernels.py — CEVA-XC kernels of the N3 DSP front end (see fe27_model.py for the maths and the SNRs).

  1. `emit_sub_fe_combine`: 4-antenna combine of int8 ring samples into dense complex int16 [im:re].
     Per 64-byte input vector V (8 samples; word 2k = [Q1 I1 Q0 I0] of sample k, word 2k+1 = [Q3 I3 Q2 I2]):
         A = vshiftw(V, +8)            -> halves I_lo*256, I_hi*256
         B = V & 0xFF00FF00            -> halves Q_lo*256, Q_hi*256
         X = vmpyxp_conj(A, WR) + vmpyxp_conj(B, NWI)       low half  = re of the antenna pair
         Y = vmpyxp(B, WRS)     + vmpyxp(A, WIS)            high half = im of the antenna pair
         Z = (X & 0x0000FFFF) + (Y & 0xFFFF0000)
         S = Z + Z[+1 lane]  (store, reload 4 bytes on)     even lanes = the sample, both pairs added
     then the scalar unit copies the 8 even words to the dense output.
     WR/NWI/WRS/WIS hold, per even lane, antennas 0,1 and per odd lane antennas 2,3 (see `weight_vectors`).

Every kernel is checked bit for bit against fe27_model.Fe27 in CevaSim(strict_timing=True).
Run:  python dsp/fe27_kernels.py
"""
from __future__ import annotations

import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ceva_asm as ca   # noqa: E402
import ceva_sim as cs   # noqa: E402
import fe27_model as fm  # noqa: E402

# combine parameter block (DMEM), written by the ARM core (or the test)
CB_SRC, CB_DST, CB_NGRP, CB_VEC = 0x00, 0x04, 0x08, 0x0C
CB_VECTORS = ("WR01", "WI01", "WR23", "WI23", "LO", "QM")   # 6 x 64 B at CB_VEC


def _h(lo: int, hi: int) -> int:
    return ((hi & 0xFFFF) << 16) | (lo & 0xFFFF)


def weight_vectors(Wr: np.ndarray, Wi: np.ndarray) -> bytes:
    """The 6 constant vectors of the combine (every lane the same), as the ARM core will write them."""
    words = {
        "WR01": _h(int(Wr[0]), int(Wr[1])), "WI01": _h(int(Wi[0]), int(Wi[1])),
        "WR23": _h(int(Wr[2]), int(Wr[3])), "WI23": _h(int(Wi[2]), int(Wi[3])),
        "LO": 0x0000FFFF, "QM": 0xFF00FF00,
    }
    return b"".join(struct.pack("<16I", *([words[k]] * 16)) for k in CB_VECTORS)


def emit_sub_fe_combine(asm: ca.CevaAsm, label: str = "sub_fe_combine") -> None:
    """a0 = parameter block: +0 src (int8 ring samples, 4-byte aligned), +4 dst (64-byte aligned, n_grp * 64 B),
    +8 n_grp (groups of 16 samples, >= 1), +12 the 6 constant vectors (64-byte aligned).

    Per group of 16 samples (128 B): 16 half-vector loads and 2 vtransdw put the antenna-0/1 words of samples
    0..15 in D01 and the antenna-2/3 words in D23, lane = sample (the FFT tile transpose uses the same pattern).
    Source row r of the first vtransdw: lanes 0..7 from word 2r, lanes 8..15 from word 16 + 2r, so column 0
    gives sample r and 8 + r; the second vtransdw (rows from words 8 + 2r and 24 + 2r) gives 4 + r and 12 + r."""
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed multiply
    asm.mov32_r(0x40, "s0")              # 64 B: output vector
    asm.mov32_r(0x08, "s1")              # 8 B: next row (two words = one sample) of the transpose
    asm.mov32_r(0x48, "s2")              # 72 B: last row, on to the next group
    asm.vmovi(8, 1)                      # vc1 = +8  (I byte -> high byte of the half)
    asm.vmovi(16, 2)                     # vc2 = +16 (low half -> high half)
    asm.mov_d_to_r(6, 0)
    asm.nop(2)
    asm.ld2dw(6, 1, mode="inc", unit=0)  # a1 = src, a2 = dst
    asm.ld2dw(6, 3, mode="inc", unit=0)  # a3 = n_grp, a4 = vec
    asm.nop(3)
    asm.mov_d_to_r(0, 1)                 # r0 = src       (lanes 0..7 of the rows)
    asm.add_imm(1, 64, 5)                # a5 = src + 64
    asm.mov_d_to_r(2, 2)                 # r2 = dst
    asm.mov_d_to_r(7, 4)                 # r7 = vec
    asm.sub_imm(3, 1, 3)                 # a3 = n_grp - 1 (lci0)
    asm.nop(3)
    asm.mov_d_to_r(1, 5)                 # r1 = src + 64  (lanes 8..15 of the rows)
    # constants: vi8 WR01, vi9 WI01, vi10 WR23, vi11 WI23 (VA reads vi0..vi11 only), vo0 LO, vo1 QM
    for vr in ("vi8", "vi9", "vi10", "vi11", "vo0", "vo1"):
        asm.vlddw(7, vr, mode="s0", unit=0)
    asm.nop(2)
    asm.mov_lci0(3)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    for k in range(8):
        m = "s2" if k == 7 else "s1"
        asm.pkt(ca.enc_vlddw(0, f"vi{k}", mode=m, unit=0, vu=0), ca.enc_vlddw(1, f"vi{k}", mode=m, unit=1, vu=1))
    asm.nop(4)
    asm.vtransdw("vi0", "vi1", "vi2", "vi3", 0, "vo2", "vo3", 0)   # D01 = vo2, D23 = vo3, lanes 0..3, 8..11
    asm.vtransdw("vi4", "vi5", "vi6", "vi7", 0, "vo2", "vo3", 1)   # lanes 4..7, 12..15
    asm.nop(3)
    asm.vshiftw("vo2", 1, "vi0")                  # A01
    asm.vand("vo2", "vo1", "vi1")                 # B01
    asm.vshiftw("vo3", 1, "vi2")                  # A23
    asm.vand("vo3", "vo1", "vi3")                 # B23
    asm.nop(3)
    asm.vmpyxp_conj("vi0", "vi8", "vi4")          # A01 WR01   re +
    asm.vmpyxp_conj("vi1", "vi9", "vi5")          # B01 WI01   re -
    asm.vmpyxp_conj("vi2", "vi10", "vi6")         # A23 WR23   re +
    asm.vmpyxp_conj("vi3", "vi11", "vi7")         # B23 WI23   re -
    asm.vmpyxp_conj("vi0", "vi9", "vi0")          # A01 WI01   im +
    asm.vmpyxp_conj("vi1", "vi8", "vi1")          # B01 WR01   im +
    asm.vmpyxp_conj("vi2", "vi11", "vi2")         # A23 WI23   im +
    asm.vmpyxp_conj("vi3", "vi10", "vi3")         # B23 WR23   im +
    asm.nop(5)
    asm.vsub16("vi4", "vi5", "vi4")
    asm.vsub16("vi6", "vi7", "vi6")
    asm.vadd16("vi0", "vi1", "vi0")
    asm.vadd16("vi2", "vi3", "vi2")
    asm.nop(3)
    asm.vadd16("vi4", "vi6", "vi4")               # re in the low halves
    asm.vadd16("vi0", "vi2", "vi0")               # im in the low halves
    asm.nop(3)
    asm.vand("vi4", "vo0", "vi4")
    asm.vshift("vi0", 2, "vi0", logical=True)     # im to the high halves
    asm.nop(3)
    asm.vadd16("vi4", "vi0", "vi4")               # [im:re]
    asm.nop(1)
    asm.label(endl)
    asm.vstdw("vi4", 2, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# DC + mix parameter block
DM_SRC, DM_DST, DM_NVEC, DM_NCO, DM_DC, DM_SUM = 0x00, 0x04, 0x08, 0x0C, 0x10, 0x14


def nco_bytes() -> bytes:
    cr, ci = fm.nco_table()
    return b"".join(struct.pack("<hh", int(r), int(i)) for r, i in zip(cr, ci))


def emit_sub_fe_dcmix(asm: ca.CevaAsm, label: str = "sub_fe_dcmix") -> None:
    """a0 = parameter block: +0 src (combined [im:re], 64-byte aligned), +4 dst (64-byte aligned), +8 n_vec
    (vectors of 16 samples, >= 1; one block = 96), +12 phasor table (1536 x [im:re] Q15, 64-byte aligned),
    +16 DC vector (16 x [dq:di]), +20 sums out (2 x 64 B: 16 int32 partial sums of re, then of im, of src).

    out = vmpyxp(src - dc, phasor) ; the sums are of src before the DC, for the DC filter of the next block."""
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")
    asm.vmovi(16, 2)                     # vc2 = +16
    asm.vmovi(-16, 3)                    # vc3 = -16 (arithmetic)
    asm.mov_d_to_r(6, 0)
    asm.nop(2)
    asm.ld2dw(6, 1, mode="inc", unit=0)  # a1 = src, a2 = dst
    asm.ld2dw(6, 3, mode="inc", unit=0)  # a3 = n_vec, a4 = nco
    asm.ld2dw(6, 5, mode="inc", unit=0)  # a5 = dc, a6 = sums
    asm.nop(3)
    asm.mov_d_to_r(0, 1)                 # r0 = src
    asm.mov_d_to_r(1, 4)                 # r1 = nco
    asm.mov_d_to_r(2, 2)                 # r2 = dst
    asm.mov_d_to_r(3, 5)                 # r3 = dc
    asm.mov_d_to_r(4, 6)                 # r4 = sums
    asm.sub_imm(3, 1, 3)                 # a3 = n_vec - 1
    asm.nop(4)
    asm.vlddw(3, "vi6", mode="none", unit=0)   # vi6 = DC
    asm.vxor("vo2", "vo2", "vo2")        # vo2 = sum re (int32 lanes)
    asm.vxor("vo3", "vo3", "vo3")        # vo3 = sum im
    asm.nop(1)
    asm.mov_lci0(3)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.nop(4)
    asm.vshift("vi0", 2, "vi2")                   # re << 16
    asm.vshift("vi0", 3, "vi3")                   # im, sign-extended
    asm.vsub16("vi0", "vi6", "vi4")               # minus DC
    asm.nop(2)
    asm.vshift("vi2", 3, "vi2")                   # re, sign-extended
    asm.vadd32("vo3", "vi3", "vo3")
    asm.vmpyxp("vi4", "vi1", "vi5", conj=False)   # times e^{+j 2 pi 25 n / 1536}
    asm.nop(2)
    asm.vadd32("vo2", "vi2", "vo2")
    asm.nop(3)
    asm.label(endl)
    asm.vstdw("vi5", 2, mode="s0")
    asm.nop(2)
    asm.vstdw("vo2", 4, mode="s0")
    asm.vstdw("vo3", 4, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# FIR parameter block
FR_X, FR_DST, FR_TAPS, FR_NPER, FR_RND = 0x00, 0x04, 0x08, 0x0C, 0x10
FIR_PERIOD = 15                         # groups per resampler period (256 inputs -> 225 outputs)


def fir_plan():
    """Group advances (in samples) and the tap table of one period, checked to repeat over the block."""
    base, G, _ = fm.fir_tables()
    n0 = base + (fm.TAPS - 1)            # start of group g in the buffer with 3 history samples in front
    for g in range(fm.GROUPS):
        assert np.array_equal(G[g], G[g % FIR_PERIOD]), g
        assert n0[g] == n0[g % FIR_PERIOD] + 256 * (g // FIR_PERIOD), g
    per_adv = [int(n0[g + 1] - n0[g]) for g in range(FIR_PERIOD - 1)] + [256 - int(n0[FIR_PERIOD - 1])]
    assert all(a in (17, 18) for a in per_adv) and sum(per_adv) == 256, per_adv
    taps = b"".join(struct.pack("<16I", *[(int(G[g, l, k]) & 0xFFFF) for l in range(16)])
                    for g in range(FIR_PERIOD) for k in range(fm.FIR_SPAN))
    return per_adv, taps


CLAMP_BYTES = 5 * 64


def clamp_vectors() -> bytes:
    """emit_clamp12's constants: K1 = -32, K2 = -33, K3 = 31 in every lane, M = 0x003f003f, M12 = 0x00000fff."""
    v = lambda w: struct.pack("<16I", *([w] * 16))
    return v(0xFFE0FFE0) + v(0xFFDFFFDF) + v(0x001F001F) + v(0x003F003F) + v(0x00000FFF)


def _clamp_loads(asm: ca.CevaAsm, which) -> None:
    regs = ("vi3", "vi5", "vi7", "vi9", "vi6")        # K1, K2, K3, M, M12 (r5 = the constants, on by 64 each)
    for k in which:
        asm.vlddw(5, regs[k], mode="s0", unit=0)


def emit_clamp12(asm: ca.CevaAsm, preloaded: bool = False) -> None:
    """vi0 (16 x [q:i], int16) to 16 x [q6 << 6 | i6] (fe27_model.clamp12), saturated to -32..31, with the
    instructions the front end already runs on silicon (no min, max or saturate is known on this DSP). r5 = the
    constants (a7), vc1 = -15, vc2 = -10. Uses vi1..vi9. preloaded: the FIR has loaded K1, K2, K3, M, M12 into
    vi3, vi5, vi7, vi9, vi6 already (in packets that were nops: its loop body must stay under SQ.bkrep's 4 KiB).
    Bits 12 and up are cleared (the Q copy at 21:16): the scalar pack (emit_sub_fe_pack66) shifts whole words.
      in range:  (y + K1) & (K2 - y) < 0      out of it: (y >> 15) ^ K3 (31 or -32)
    A VB result is read 4 packets on (the simulator wants 3; a margin, as the FIR's own adds)."""
    if not preloaded:
        asm.mov_d_to_r(5, 7)
        asm.nop(3)
        _clamp_loads(asm, range(5))
    else:
        asm.nop(3)                                # y (vi0) read 4 packets on
    asm.vadd16("vi3", "vi0", "vi1")               # a = y - 32
    asm.vsub16("vi5", "vi0", "vi2")               # b = -33 - y
    asm.vshiftw("vi0", 1, "vi4", logical=False)   # s = y >> 15
    asm.nop(2)
    asm.vand("vi1", "vi2", "vi1")                 # a & b: < 0 in range
    asm.vxor("vi7", "vi4", "vi4")                 # cl = s ^ 31
    asm.nop(2)
    asm.vshiftw("vi1", 1, "vi1", logical=False)   # mi = -1 in range, else 0
    asm.vxor("vi4", "vi0", "vi2")                 # cl ^ y
    asm.nop(3)
    asm.vand("vi2", "vi1", "vi2")                 # (cl ^ y) & mi
    asm.nop(3)
    asm.vxor("vi4", "vi2", "vi0")                 # r = y in range, else cl
    asm.nop(3)
    asm.vand("vi9", "vi0", "vi0")                 # r & 0x003f003f
    asm.nop(3)
    asm.vshift("vi0", 2, "vi1", logical=True)     # >> 10: Q6 to 11:6
    asm.nop(3)
    asm.vxor("vi0", "vi1", "vi0")                 # (disjoint bits: or)
    asm.nop(3)
    asm.vand("vi6", "vi0", "vi0")                 # bits 0..11 only


def emit_sub_fe_fir(asm: ca.CevaAsm, label: str = "sub_fe_fir") -> None:
    """a0 = parameter block: +0 x (mixed [im:re]; 3 history samples, then the block, then 1 spare word),
    +4 dst (64-byte aligned; 16 words per group, lane 15 is spare), +8 taps (one period, 64-byte aligned),
    +12 periods (6 per block), +16 rnd vector (16 x [rnd:rnd]), +20 shift (vshiftw: << it, or >> -it; fe27_model.pack_params),
    +24 the clamp's constants (CLAMP_BYTES: K1, K2, K3, M, M12, 64 B each).
    Lane l of group g: y = (rnd + sum_s vmpyxp(x[n_g + l + s], [0:G_gls])) shifted, then clamped to 6+6 bits as
    fe27_model.clamp12: word [Q6 at 11:6 | I6 at 5:0]."""
    per_adv, _ = fir_plan()
    asm.label(label)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(0x40, "s0")              # taps and output
    asm.mov32_r(0x04, "s1")              # x: next sample
    asm.mov32_r(0x2C, "s2")              # x: last tap, on to the next group (+17 samples)
    asm.mov32_r(0x30, "s3")              # x: last tap, on to the next group (+18 samples)
    asm.mov_d_to_r(6, 0)
    asm.nop(2)
    asm.ld2dw(6, 1, mode="inc", unit=0)  # a1 = x, a2 = dst
    asm.ld2dw(6, 3, mode="inc", unit=0)  # a3 = taps, a4 = periods
    asm.ld2dw(6, 5, mode="inc", unit=0)  # a5 = rnd vector, a6 = shift
    asm.ldw(6, 7)                        # a7 = the clamp's constants
    asm.nop(5)
    asm.mov_d_to_r(0, 1)                 # r0 = x
    asm.mov_d_to_r(2, 2)                 # r2 = dst
    asm.mov_d_to_r(7, 5)                 # r7 = rnd vector
    asm.mov_a_to_a(0, 6)                 # a0 = shift
    asm.sub_imm(4, 1, 4)                 # a4 = periods - 1
    asm.nop(3)
    asm.vlddw(7, "vi11", mode="none", unit=0)
    asm.nop(3)
    asm.vmova_a0_vc0()                   # vc0 = shift
    asm.vmovi(-15, 1)                    # vc1: a lane's sign (vshiftw, arithmetic)
    asm.vmovi(-10, 2)                    # vc2: Q6 from 21:16 to 11:6 (vshift, 32-bit logical)
    asm.mov_lci0(4)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.mov_d_to_r(1, 3)                 # r1 = taps of the period
    asm.nop(2)
    for g in range(FIR_PERIOD):
        last = "s2" if per_adv[g] == 17 else "s3"
        L = lambda xr, tr, m="s1": asm.pkt(ca.enc_vlddw(0, xr, mode=m, unit=0), ca.enc_vlddw(1, tr, mode="s0", unit=1))
        L("vi0", "vi4")                  # pk0  x0 t0
        L("vi1", "vi5")                  # pk1
        L("vi2", "vi6")                  # pk2
        L("vi3", "vi7")                  # pk3
        L("vi8", "vi9")                  # pk4  x4 t4
        asm.vmpyxp("vi0", "vi4", "vi0", conj=False)   # pk5  P0
        asm.vmpyxp("vi1", "vi5", "vi1", conj=False)   # pk6  P1
        L("vi4", "vi5")                  # pk7  x5 t5
        asm.vmpyxp("vi2", "vi6", "vi2", conj=False)   # pk8  P2
        asm.vmpyxp("vi3", "vi7", "vi3", conj=False)   # pk9  P3
        L("vi6", "vi7", last)            # pk10 x6 t6, x on to the next group
        asm.vmpyxp("vi8", "vi9", "vi8", conj=False)   # pk11 P4
        asm.vmpyxp("vi4", "vi5", "vi4", conj=False)   # pk12 P5
        asm.vadd16("vi0", "vi1", "vi0")               # pk13 P0+P1
        asm.mov_d_to_r(5, 7)                          # pk14 r5 = the clamp's constants
        asm.vmpyxp("vi6", "vi7", "vi6", conj=False)   # pk15 P6
        asm.vadd16("vi2", "vi3", "vi2")               # pk16 P2+P3
        asm.vadd16("vi8", "vi11", "vi8")              # pk17 P4+rnd
        asm.nop(2)
        asm.vadd16("vi0", "vi2", "vi0")               # pk20
        asm.vadd16("vi4", "vi6", "vi4")               # pk21 P5+P6
        _clamp_loads(asm, (0, 1, 2))                  # pk22-24 K1 K2 K3 (vi3, vi5, vi7: free since pk16)
        asm.vadd16("vi8", "vi4", "vi8")               # pk25
        _clamp_loads(asm, (3, 4))                     # pk26-27 M M12 (vi9, vi6: free since pk21)
        asm.nop(1)
        asm.vadd16("vi0", "vi8", "vi0")               # pk29
        asm.nop(2)
        asm.vshiftw("vi0", 0, "vi0", logical=False)   # pk32 the pack's shift (arithmetic, vc0)
        emit_clamp12(asm, preloaded=True)
        if g == FIR_PERIOD - 1:
            asm.label(endl)
        asm.vstdw("vi0", 2, mode="s0")
    asm.nop(2)
    # history: r0 = x + 4 * 1536 = the last 3 samples of the block; copy them to the 3 words in front
    asm.mov_d_to_r(3, 1)
    asm.nop(2)
    asm.ldw(0, 5, post_inc=True)
    asm.ldw(0, 6, post_inc=True)
    asm.ldw(0, 7, post_inc=True)
    asm.nop(4)
    asm.stw(5, 3, post_inc=True)
    asm.stw(6, 3, post_inc=True)
    asm.stw(7, 3, post_inc=True)
    asm.ret()
    asm.nop(2)


# ---------------------------------------------------------------- the 6+6-bit pack (IQP_FMT_IQ66_27M), in place
PACK_UNIT_ROUNDS = 4                    # 4 rounds of 2 groups: 120 samples, 15 chunks of 8, 45 words out
PACK_UNITS = fm.GROUPS // (2 * PACK_UNIT_ROUNDS)      # 11, then one round alone
assert PACK_UNITS * 2 * PACK_UNIT_ROUNDS + 2 == fm.GROUPS


class _Op:
    __slots__ = ("enc", "reads", "writes", "lat", "mem", "store")

    def __init__(self, enc, reads, writes, lat, mem=None, store=False):
        self.enc, self.reads, self.writes, self.lat, self.mem, self.store = enc, reads, writes, lat, mem, store


def _schedule(ops: list, window: int = 80) -> list:
    """One instruction a packet, None = nop. An op issues when its sources have landed (5 packets: loads and S
    results, the simulator's strict rules), after every earlier reader of what it writes (3 packets after a store's
    read, 1 after others) and every earlier writer of it. Loads stay in order, stores stay in order and after every
    earlier load (the pack is in place: a store only writes words that earlier loads have read)."""
    ready: dict = {}
    last_read: dict = {}
    done = [False] * len(ops)
    out: list = []
    first = 0
    while first < len(ops):
        pkt = len(out)
        pick = None
        pend_w: set = set()         # registers earlier pending ops write
        pend_r: set = set()         # and read
        pend_ld = pend_st = False
        for i in range(first, min(len(ops), first + window)):
            if done[i]:
                continue
            o = ops[i]
            ok = (all(ready.get(r, 0) <= pkt for r in o.reads)
                  and not any(r in pend_w for r in o.reads)
                  and not any(r in pend_w or r in pend_r for r in o.writes)
                  and all(last_read.get(r, -9) < pkt for r in o.writes)
                  and not (o.mem == "ld" and pend_ld)
                  and not (o.mem == "st" and (pend_st or pend_ld)))
            if ok:
                pick = i
                break
            pend_w.update(o.writes)
            pend_r.update(o.reads)
            pend_ld |= o.mem == "ld"
            pend_st |= o.mem == "st"
        if pick is None:
            out.append(None)
            continue
        o = ops[pick]
        done[pick] = True
        out.append(o)
        for r in o.reads:
            last_read[r] = max(last_read.get(r, -9), pkt + (2 if o.store else 0))
        for r in o.writes:
            ready[r] = pkt + o.lat
        while first < len(ops) and done[first]:
            first += 1
    return out


def _pack_ops(n_samples: int, skips: set, bank0: int) -> list:
    """The loads and arithmetic of n_samples samples in order (8 a chunk; the last chunk may hold 6), a dummy load
    over each word index in skips (the groups' spare lane 15), r0 = in (post-increment), r1 = out. Chunks alternate
    between a0..a7 and a8..a15, starting with bank0."""
    ops: list = []
    widx = 0
    LD = lambda d: _Op(ca.enc_ldw(0, d, post_inc=True), [], [f"a{d}"], 5, mem="ld")
    SH = lambda s_, imm, d: _Op(ca.enc_shift(s_, imm, d, logical=True), [f"a{s_}"], [f"a{d}"], 5)
    OR = lambda s_, d: _Op(ca.enc_or(s_, d), [f"a{s_}", f"a{d}"], [f"a{d}"], 5)
    ST = lambda d: _Op(ca.enc_stw(d, 1, post_inc=True), [f"a{d}"], [], 0, mem="st", store=True)
    n_chunks = (n_samples + 7) // 8
    for c in range(n_chunks):
        b = 8 * ((bank0 + c) & 1)
        x = [b + k for k in range(8)]
        ns = min(8, n_samples - 8 * c)
        for k in range(ns):
            while widx in skips:
                ops.append(LD(x[k]))
                widx += 1
            ops.append(LD(x[k]))
            widx += 1
        # W0 = s0 | s1 << 12 | s2 << 24
        ops += [SH(x[1], 12, x[1]), OR(x[1], x[0]), SH(x[2], 24, x[1]), OR(x[1], x[0]), ST(x[0])]
        # W1 = s2 >> 8 | s3 << 4 | s4 << 16 | s5 << 28
        ops += [SH(x[2], -8, x[2]), SH(x[3], 4, x[3]), SH(x[4], 16, x[4]), OR(x[3], x[2]), OR(x[4], x[2]),
                SH(x[5], 28, x[3]), OR(x[3], x[2]), ST(x[2])]
        # W2 = s5 >> 4 | s6 << 8 | s7 << 20
        ops.append(SH(x[5], -4, x[5]))
        if ns == 8:
            ops += [SH(x[6], 8, x[6]), SH(x[7], 20, x[7]), OR(x[6], x[5]), OR(x[7], x[5])]
        else:
            assert ns == 6
        ops.append(ST(x[5]))
    while widx in skips:            # a spare lane at the end: into the bank of the chunk that would come next
        ops.append(LD(8 * ((bank0 + n_chunks) & 1)))
        widx += 1
    return ops, widx


def _emit_sched(asm: ca.CevaAsm, sched: list, end_label: str | None = None) -> None:
    for k, o in enumerate(sched):
        if end_label and k == len(sched) - 1:
            assert o is not None
            asm.label(end_label)
        if o is None:
            asm.nop(1)
        else:
            asm.emit(o.enc)


def _unit_ops():
    return _pack_ops(30 * PACK_UNIT_ROUNDS, {32 * r + 15 for r in range(PACK_UNIT_ROUNDS)}
                     | {32 * r + 31 for r in range(PACK_UNIT_ROUNDS)}, 0)


def emit_sub_fe_pack66(asm: ca.CevaAsm, label: str = "sub_fe_pack66") -> None:
    """a0 = a block's FIR output (90 groups of 16 words, emit_clamp12's 12-bit words, lane 15 spare). Packs it in
    place to fe27_model.pack66: fe27_model.PACK66_WORDS words from a0 on, 6+6 bits a sample, 3 bytes a pair, the
    last word's 3 high bytes 0. The words after them are left as they were. Only scalar loads, shifts, ors and stores."""
    unit_ops, n = _unit_ops()
    assert n == 32 * PACK_UNIT_ROUNDS
    tail_ops, n = _pack_ops(30, {15}, 0)
    assert n == 31
    body = _schedule(unit_ops)
    while body[-1] is None:
        body.pop()
    tail = _schedule(tail_ops)
    asm.label(label)
    asm.mov_d_to_r(0, 0)                # r0 = in
    asm.mov_d_to_r(1, 0)                # r1 = out
    asm.mov32_d(PACK_UNITS - 1, 2)
    asm.nop(7)
    asm.mov_lci0(2)
    asm.nop(7)
    endl = f"{label}_end"
    asm.bkrep(endl)
    _emit_sched(asm, body, endl)
    asm.nop(2)                          # (the loop's two tail packets)
    _emit_sched(asm, tail)
    asm.nop(3)
    asm.ret()
    asm.nop(2)


def pack_stats() -> tuple[int, int]:
    """Packets of the pack's loop body and its tail (the simulator measures the whole)."""
    unit_ops, _ = _unit_ops()
    return len(_schedule(unit_ops)), len(unit_ops)


def verify_pack66(seed: int = 12) -> int:
    """sub_fe_pack66 alone, random 12-bit words (and junk in the spare lanes), against fe27_model.pack66."""
    rng = np.random.default_rng(seed)
    bad = 0
    for t in range(3):
        words = _build(emit_sub_fe_pack66, "sub_fe_pack66")
        c = rng.integers(0, 4096, size=(fm.GROUPS, 16), dtype=np.int64)
        if t == 1:
            c[:] = 0xFFF
        c[:, 15] = rng.integers(0, 1 << 32, size=fm.GROUPS, dtype=np.int64) if t != 2 else 0xFFFFFFFF
        sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
        sim.load_bytes(0x20000, c.astype("<u4").tobytes())        # _build: a0 = 0x20000
        pk = sim.run(max_packets=200000)
        got = sim.dump_bytes(0x20000, 4 * fm.PACK66_WORDS)
        want = fm.pack66(c[:, :15].ravel())
        rest = sim.dump_bytes(0x20000 + 4 * fm.PACK66_WORDS, fm.GROUPS * 64 - 4 * fm.PACK66_WORDS)
        bad += int(got != want) + int(rest != c.astype("<u4").tobytes()[4 * fm.PACK66_WORDS:])
    body, n_ops = pack_stats()
    print(f"[{'PASS' if bad == 0 else 'FAIL'}] fe27 pack66 in place x3: {pk} pkts ({pk / 624:.1f} us), loop body "
          f"{body} pkts for {n_ops} instructions, {bad} mismatches")
    return bad


# ---------------------------------------------------------------- verification
def _build(emit, call: str):
    asm = ca.CevaAsm(0x000002D0)
    asm.sp_init_dmem()
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.mov32_d(0x20000, 0)
    asm.nop(4)
    asm.call_label(call)
    asm.nop(2)
    asm.halt()
    emit(asm)
    _, words = asm.finalize()
    return words


def verify_combine(n_grp: int = 96, seed: int = 7) -> int:
    rng = np.random.default_rng(seed)
    n = n_grp * 16
    raw, w = fm.make_raw(n, rng, 40.0, [20, 15, 10, 5], [1.0, 0.7, 0.5, 0.3])
    raw[:64] = rng.integers(-128, 128, size=(64, 8))              # also full-scale random samples
    fe = fm.Fe27(w, 4096)
    er, ei = fe.combine(raw)
    assert fe.wraps == 0

    words = _build(emit_sub_fe_combine, "sub_fe_combine")
    sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
    src, dst, vec = 0x21004, 0x28000, 0x2F400      # src only 4-byte aligned, as a ring slice may be
    sim.load_bytes(src, raw.astype(np.int8).tobytes())
    sim.load_bytes(vec, weight_vectors(fe.Wr, fe.Wi))
    sim.load_bytes(0x20000, struct.pack("<4I", src, dst, n_grp, vec))
    pk = sim.run(max_packets=400000)
    got = np.frombuffer(sim.dump_bytes(dst, n * 4), dtype="<i2").reshape(n, 2).astype(np.int64)
    bad = int(np.count_nonzero((got[:, 0] != er) | (got[:, 1] != ei)))
    us = pk / 624.0
    print(f"[{'PASS' if bad == 0 else 'FAIL'}] sub_fe_combine {n} samples: {pk} pkts ({us:.1f} us @ 624 MHz, "
          f"{pk / n:.2f} pkts/sample, {us / (n / 30.72):.0%} of real time), {bad}/{n} mismatches")
    return bad


def verify_dcmix(seed: int = 8) -> int:
    rng = np.random.default_rng(seed)
    n = fm.BLOCK
    re = rng.integers(-11585, 11586, n)
    im = rng.integers(-11585, 11586, n)
    di, dq = int(rng.integers(-300, 300)), int(rng.integers(-300, 300))
    fe = fm.Fe27(np.ones(4) / 2, 4096)
    xr, b1 = fm.wrap16(re - di)
    xi, b2 = fm.wrap16(im - dq)
    er, ei = fe.mix(xr, xi)

    words = _build(emit_sub_fe_dcmix, "sub_fe_dcmix")
    sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
    src, dst, nco, dcv, sums = 0x21000, 0x23000, 0x25000, 0x27000, 0x27100
    sim.load_bytes(src, b"".join(struct.pack("<hh", int(a), int(b)) for a, b in zip(re, im)))
    sim.load_bytes(nco, nco_bytes())
    sim.load_bytes(dcv, struct.pack("<hh", di, dq) * 16)
    sim.load_bytes(0x20000, struct.pack("<6I", src, dst, n // 16, nco, dcv, sums))
    pk = sim.run(max_packets=400000)
    got = np.frombuffer(sim.dump_bytes(dst, n * 4), dtype="<i2").reshape(n, 2).astype(np.int64)
    bad = int(np.count_nonzero((got[:, 0] != er) | (got[:, 1] != ei)))
    sv = struct.unpack("<32i", sim.dump_bytes(sums, 128))
    sum_ok = sum(sv[:16]) == int(re.sum()) and sum(sv[16:]) == int(im.sum())
    bad += 0 if sum_ok else 1
    us = pk / 624.0
    print(f"[{'PASS' if bad == 0 else 'FAIL'}] sub_fe_dcmix {n} samples: {pk} pkts ({us:.1f} us, "
          f"{us / (n / 30.72):.0%} of real time), {bad} mismatches, block sums {'ok' if sum_ok else 'WRONG'}")
    return bad


def verify_fir(seed: int = 9, shifts=(0, 1, 2, 6, 12)) -> int:
    """sub_fe_fir against the model, for the pack shifts sh (fe27_model.pack_params) of the list."""
    words = _build(emit_sub_fe_fir, "sub_fe_fir")
    _, taps = fir_plan()
    bad_all = 0
    for sh in shifts:
        rng = np.random.default_rng(seed + sh)
        fe = fm.Fe27(np.ones(4) / 2, 4096)
        fe.vsh, fe.rnd = fm.pack_params(sh)
        hr = rng.integers(-20000, 20000, 3); hi_ = rng.integers(-20000, 20000, 3)
        mr = rng.integers(-20000, 20000, fm.BLOCK); mi = rng.integers(-20000, 20000, fm.BLOCK)
        fe.hist, fe.hist_i = hr.copy(), hi_.copy()
        ref = fe.fir(mr, mi)
        xr = np.concatenate([hr, mr, [0]]); xi = np.concatenate([hi_, mi, [0]])
        sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
        x, dst, tp = 0x21000 - 12, 0x23000, 0x26000
        sim.load_bytes(x, b"".join(struct.pack("<hh", int(a), int(b)) for a, b in zip(xr, xi)))
        sim.load_bytes(tp, taps)
        sim.load_bytes(0x28000, struct.pack("<16I", *([(fe.rnd & 0xFFFF) * 0x10001] * 16)))
        sim.load_bytes(0x28040, clamp_vectors())
        sim.load_bytes(0x20000, struct.pack("<5IiI", x, dst, tp, 6, 0x28000, fe.vsh, 0x28040))
        pk = sim.run(max_packets=400000)
        got = np.frombuffer(sim.dump_bytes(dst, fm.GROUPS * 64), dtype="<u4").reshape(fm.GROUPS, 16)[:, :15].ravel()
        bad = int(np.count_nonzero(got != fm.clamp12(ref.real, ref.imag)))
        sat_n = int(np.count_nonzero((np.abs(ref.real) > 31) | (np.abs(ref.imag) > 31)))
        us = pk / 624.0
        print(f"[{'PASS' if bad == 0 else 'FAIL'}] sub_fe_fir {fm.OUT_PER_BLOCK} outputs, pack shift {sh} (vsh {fe.vsh:+d}, "
              f"rnd {fe.rnd}): {pk} pkts ({us:.1f} us, {us / (fm.BLOCK / 30.72):.0%} of real time), {bad} mismatches, "
              f"{sat_n} samples saturated")
        bad_all += bad
    return bad_all


# one block: the three parameter blocks back to back, as the RPC handler will call them
PB = 0x20000
PB_COMB, PB_DCMIX, PB_FIR = PB, PB + 0x10, PB + 0x28
MEM = dict(src=0x30000, mix=0x34000, xbuf=0x36000, out=0x38000, taps=0x3A000, cvec=0x3C000,
           nco=0x3D000, dcv=0x3E800, sums=0x3E900, rnd=0x3EA00, clamp=0x3EA40)


def emit_fe27_block(asm: ca.CevaAsm) -> None:
    """Inline (RPC handler) code: combine -> DC + mix -> FIR -> 6+6-bit pack, each a one-level call."""
    for pb, sub in ((PB_COMB, "sub_fe_combine"), (PB_DCMIX, "sub_fe_dcmix"), (PB_FIR, "sub_fe_fir"),
                    (MEM["out"], "sub_fe_pack66")):
        asm.mov32_d(pb, 0)
        asm.nop(4)
        asm.call_label(sub)
        asm.nop(2)


def verify_block(n_blocks: int = 4, seed: int = 11) -> int:
    rng = np.random.default_rng(seed)
    raw, w = fm.make_raw(n_blocks * fm.BLOCK, rng, rms=24.0, snr_db=[20, 14, 8, 2], gains=[1.0, 0.8, 0.6, 0.4])
    fe = fm.Fe27(w, 4096)
    fe.vsh, fe.rnd = fm.pack_params(6)
    _, taps = fir_plan()

    asm = ca.CevaAsm(0x000002D0)
    asm.sp_init_dmem()
    asm.vec_init(enable_stride=True, include_modg=True)
    emit_fe27_block(asm)
    asm.halt()
    emit_sub_fe_combine(asm)
    emit_sub_fe_dcmix(asm)
    emit_sub_fe_fir(asm)
    emit_sub_fe_pack66(asm)
    _, words = asm.finalize()

    m = MEM
    M_i = M_q = 0
    hist = b"\0" * 12
    bad = pk_max = 0
    for b in range(n_blocks):
        rb = raw[b * fm.BLOCK:(b + 1) * fm.BLOCK]
        ref = fe.block(rb)
        di, dq = (M_i * 43691) >> 26, (M_q * 43691) >> 26           # the ARM core's half of the DC filter
        sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
        sim.load_bytes(PB_COMB, struct.pack("<4I", m["src"], m["mix"], fm.BLOCK // 16, m["cvec"]))
        sim.load_bytes(PB_DCMIX, struct.pack("<6I", m["mix"], m["xbuf"], fm.BLOCK // 16, m["nco"], m["dcv"], m["sums"]))
        sim.load_bytes(PB_FIR, struct.pack("<5IiI", m["xbuf"] - 12, m["out"], m["taps"], 6, m["rnd"], fe.vsh, m["clamp"]))
        sim.load_bytes(m["clamp"], clamp_vectors())
        sim.load_bytes(m["src"], rb.astype(np.int8).tobytes())
        sim.load_bytes(m["cvec"], weight_vectors(fe.Wr, fe.Wi))
        sim.load_bytes(m["nco"], nco_bytes())
        sim.load_bytes(m["taps"], taps)
        sim.load_bytes(m["dcv"], struct.pack("<hh", di, dq) * 16)
        sim.load_bytes(m["rnd"], struct.pack("<16I", *([(fe.rnd & 0xFFFF) * 0x10001] * 16)))
        sim.load_bytes(m["xbuf"] - 12, hist)
        pk = sim.run(max_packets=400000)
        pk_max = max(pk_max, pk)
        hist = sim.dump_bytes(m["xbuf"] - 12, 12)
        sv = struct.unpack("<32i", sim.dump_bytes(m["sums"], 128))
        si, sq = sum(sv[:16]), sum(sv[16:])
        s_ = min(int(np.log2(b + 1)), fe.dc_shift)
        M_i += (si - M_i) >> s_
        M_q += (sq - M_q) >> s_
        got = np.frombuffer(sim.dump_bytes(m["out"], 4 * fm.PACK66_WORDS), dtype="<u4")
        want = np.frombuffer(fm.pack66(fm.clamp12(ref.real, ref.imag)), dtype="<u4")
        bad += int(np.count_nonzero(got != want))
    us = pk_max / 624.0
    print(f"[{'PASS' if bad == 0 and fe.wraps == 0 else 'FAIL'}] fe27 block x{n_blocks} (real signal, history, DC, 6+6 pack): "
          f"{pk_max} pkts/block ({us:.1f} us of {fm.BLOCK / 30.72:.0f} us, {us / (fm.BLOCK / 30.72):.0%} of real time), "
          f"{bad} mismatches, {fe.wraps} wraps")
    return bad + fe.wraps


# ---------------------------------------------------------------- device test data (assets/fe27_test.bin)
# DMEM layout of the device test, clear of the RPC tables (< 0x2C000) and the live RXDFE area (0x40000..)
DEV = dict(pb=0x2C000, src=0x2C100, mix=0x2F100, xbuf=0x30940, out=0x32180, taps=0x33800, cvec=0x35280,
           nco=0x35400, dcv=0x36C00, sums=0x36C40, rnd=0x36CC0, clamp=0x36D00)
FE27_TEST_MAGIC = 0x37324546            # "FE27"
OP_FE27 = 26


def make_device_test(seed: int = 21) -> bytes:
    """One block of a realistic 4-antenna signal, the tables, and the model's result after each kernel.

    File: u32 magic, version, n_write, n_check, op, a0, a1, a2; then n_write x (u32 addr, u32 len, data),
    then n_check x (u32 addr, u32 len, char name[4], data). All lengths are multiples of 4."""
    d = DEV
    rng = np.random.default_rng(seed)
    raw, w = fm.make_raw(fm.BLOCK, rng, rms=24.0, snr_db=[20, 14, 8, 2], gains=[1.0, 0.8, 0.6, 0.4])
    fe = fm.Fe27(w, 4096)
    fe.vsh, fe.rnd = fm.pack_params(0)      # << 1: the one shift the live path uses that silicon has not run yet
    di, dq = 5, -3
    re, im = fe.combine(raw)
    xr, _ = fm.wrap16(re - di)
    xi, _ = fm.wrap16(im - dq)
    mr, mi = fe.mix(xr, xi)
    y = fe.fir(mr, mi)
    assert fe.wraps == 0
    _, taps = fir_plan()
    pk = lambda a, b: b"".join(struct.pack("<hh", int(u), int(v)) for u, v in zip(a, b))
    rndw = (fe.rnd & 0xFFFF) * 0x10001
    yr = np.full((fm.GROUPS, 16), int(fe.shift(np.array([fe.rnd]))[0]), dtype=np.int64); yi = yr.copy()   # lane 15
    yr[:, :15] = y.real.astype(np.int64).reshape(fm.GROUPS, 15)
    yi[:, :15] = y.imag.astype(np.int64).reshape(fm.GROUPS, 15)
    yw = fm.clamp12(yr.ravel(), yi.ravel())
    pb = (struct.pack("<4I", d["src"], d["mix"], fm.BLOCK // 16, d["cvec"])
          + struct.pack("<6I", d["mix"], d["xbuf"], fm.BLOCK // 16, d["nco"], d["dcv"], d["sums"])
          + struct.pack("<5IiI", d["xbuf"] - 12, d["out"], d["taps"], 6, d["rnd"], fe.vsh, d["clamp"]))
    assert len(pb) == PB_FIR - PB + 28
    writes = [(d["pb"], pb), (d["src"], raw.astype(np.int8).tobytes()), (d["cvec"], weight_vectors(fe.Wr, fe.Wi)),
              (d["nco"], nco_bytes()), (d["taps"], taps), (d["dcv"], struct.pack("<hh", di, dq) * 16),
              (d["rnd"], struct.pack("<16I", *([rndw] * 16))), (d["clamp"], clamp_vectors()), (d["xbuf"] - 16, b"\0" * 16),
              (d["out"], b"\0" * (fm.GROUPS * 64)), (d["sums"], b"\0" * 128)]
    lane_r = [int(re[l::16].sum()) for l in range(16)]
    lane_i = [int(im[l::16].sum()) for l in range(16)]
    checks = [(d["mix"], b"COMB", pk(re, im)), (d["xbuf"], b"MIX ", pk(mr, mi)),
              (d["out"], b"PK66", fm.pack66(yw.reshape(fm.GROUPS, 16)[:, :15].ravel())),
              (d["out"] + 4 * fm.PACK66_WORDS, b"FIR ", yw.astype("<u4").tobytes()[4 * fm.PACK66_WORDS:]),
              (d["sums"], b"SUMS", struct.pack("<32i", *lane_r, *lane_i)),
              (d["xbuf"] - 12, b"HIST", pk(mr[-3:], mi[-3:]))]
    out = struct.pack("<8I", FE27_TEST_MAGIC, 1, len(writes), len(checks), OP_FE27, d["pb"], d["pb"] + 0x10, d["pb"] + 0x28)
    for a, b in writes:
        assert len(b) % 4 == 0
        out += struct.pack("<2I", a, len(b)) + b
    for a, n, b in checks:
        out += struct.pack("<2I", a, len(b)) + n + b
    return out


def parse_device_test(blob: bytes):
    magic, ver, nw, nc, op, a0, a1, a2 = struct.unpack_from("<8I", blob, 0)
    assert magic == FE27_TEST_MAGIC and ver == 1
    o, writes, checks = 32, [], []
    for _ in range(nw):
        a, n = struct.unpack_from("<2I", blob, o); writes.append((a, blob[o + 8:o + 8 + n])); o += 8 + n
    for _ in range(nc):
        a, n = struct.unpack_from("<2I", blob, o)
        checks.append((a, blob[o + 8:o + 12].decode(), blob[o + 12:o + 12 + n])); o += 12 + n
    assert o == len(blob)
    return op, (a0, a1, a2), writes, checks


def emit_rpc_fe27(asm: ca.CevaAsm, reload_args) -> None:
    """RPC handler `do_fe27` (a0, a1, a2 = the three parameter blocks); the caller adds the subroutines."""
    asm.label("do_fe27")
    for k, sub in enumerate(("sub_fe_combine", "sub_fe_dcmix", "sub_fe_fir")):
        reload_args(asm)
        if k:
            asm.mov_a_to_a(0, k)
        asm.nop(4)
        asm.call_label(sub)
        asm.nop(2)
    reload_args(asm)                    # the pack, in place in the FIR's dst (its block +4)
    asm.nop(4)
    asm.mov_d_to_r(4, 2)
    asm.nop(3)
    asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 0)
    asm.nop(5)
    asm.call_label("sub_fe_pack66")
    asm.nop(2)


def emit_fe27_subs(asm: ca.CevaAsm) -> None:
    emit_sub_fe_combine(asm)
    emit_sub_fe_dcmix(asm)
    emit_sub_fe_fir(asm)
    emit_sub_fe_pack66(asm)


# ---------------------------------------------------------------- live: OP 27, many blocks from the sample ring
# The ARM core (hook.c, N3) writes the tables once (assets/fe27_live.bin, by the view) and, per call, a list of
# ring copies; the DSP takes block after block into one of LIVE_SLOTS slots, copies the slot out to SHARERAM (ext, where
# the ARM core reads at cache speed: its reads of DMEM cost about 100 cycles a word, measured 2026-12-21) and sets its
# flag; the ARM core reads the copy, packs it and clears the flag. No address arithmetic on the DSP: every pointer it follows is in a table.
# Must match hook/fe27_live.h (checked by check_live_header).
OP_FE27_RUN = 27
LIVE_SLOTS = 2
LIVE_MAX_BLK = 48
LIVE = dict(
    rb=0x2C000,           # run block: +0 next copy descriptor, +4 next slot descriptor, +8 blocks left
    pb_comb=0x2C040,      # sub_fe_combine's parameters (16 B)
    pb_dcmix=0x2C080,     # LIVE_SLOTS x 32 B: sub_fe_dcmix's (sums into the slot)
    pb_fir=0x2C100,       # LIVE_SLOTS x 32 B: sub_fe_fir's (out into the slot)
    flags=0x2C200,        # LIVE_SLOTS x 16 B: 1 = the slot holds a block not yet read
    clamp=0x2C240,        # CLAMP_BYTES: sub_fe_fir's 6-bit clamp constants
    cdesc=0x2C400,        # LIVE_MAX_BLK x 32 B: ext1, int1, n1, ext2, int2, n2 (0: none), next, 0
    sdesc=0x2CA00,        # LIVE_SLOTS x 32 B: pb_dcmix, pb_fir, flag address, next slot descriptor, slot, ext, bytes, 0
    src=0x2CC00,          # 12288 B: the block's ring records
    mix=0x2FC00,          # 6144 B
    xbuf=0x31440,         # 16 B before it: the FIR's 3 samples of history
    taps=0x33000,         # 6720 B
    cvec=0x34A40,         # 384 B: the weights (ARM core, between calls)
    nco=0x34C00,          # 6144 B
    dcv=0x36400,          # 64 B: the DC (ARM core, any time)
    rnd=0x36440,          # 64 B
    slot=0x36500,         # LIVE_SLOTS x LIVE_SLOT_BYTES: out (90 x 64 B; after the pack its first 507 words), then the sums (128 B)
    ext=0x733BC000,       # SHARERAM (not DMEM): LIVE_SLOTS x LIVE_SLOT_BYTES, the slots' copies; hook.c's quiet window
)
LIVE_SDESC_BYTES = 32
LIVE_OUT_BYTES = fm.GROUPS * 64
LIVE_SLOT_BYTES = LIVE_OUT_BYTES + 128
assert LIVE["slot"] + LIVE_SLOTS * LIVE_SLOT_BYTES <= 0x40000          # under the live RXDFE area
assert LIVE["flags"] + LIVE_SLOTS * 16 <= LIVE["clamp"] and LIVE["clamp"] + CLAMP_BYTES <= LIVE["cdesc"]
assert LIVE["cdesc"] + LIVE_MAX_BLK * 32 <= LIVE["sdesc"] and LIVE["sdesc"] + LIVE_SLOTS * LIVE_SDESC_BYTES <= LIVE["src"]
assert LIVE["ext"] + LIVE_SLOTS * LIVE_SLOT_BYTES <= 0x733C0000 and LIVE_SLOT_BYTES % 16 == 0 and LIVE["slot"] % 16 == 0


def _ld_ptr(asm: ca.CevaAsm, addr: int, dreg: int = 5) -> None:
    """r4 = *(u32 *)addr (through a{dreg})."""
    asm.mov32_r(addr, "r4")
    asm.nop(3)
    asm.ldw(4, dreg)
    asm.nop(5)
    asm.mov_d_to_r(4, dreg)
    asm.nop(3)


def emit_rpc_fe27_run(asm: ca.CevaAsm) -> None:
    """RPC handler `do_fe27_run` (no arguments: everything is in LIVE's tables). Ends with a0 = 0 (the caller
    branches to cmd_done)."""
    L = LIVE
    asm.label("do_fe27_run")
    asm.label("fe27r_loop")
    # copy 1: ext1 -> int1, n1
    _ld_ptr(asm, L["rb"])
    asm.ldw(4, 0, post_inc=True)
    asm.ldw(4, 1, post_inc=True)
    asm.ldw(4, 2, post_inc=True)
    asm.nop(5)
    asm.call_label("sub_ddma_in")
    asm.nop(2)
    # copy 2 (the ring's end in the block), and the next descriptor
    _ld_ptr(asm, L["rb"])
    for _ in range(3):
        asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 0, post_inc=True)
    asm.ldw(4, 1, post_inc=True)
    asm.ldw(4, 2, post_inc=True)
    asm.ldw(4, 6, post_inc=True)
    asm.nop(5)
    asm.mov32_r(L["rb"], "r5")
    asm.nop(3)
    asm.stw(6, 5)
    asm.mov_d_to_r(3, 2)
    asm.nop(3)
    asm.cmpzs(3, "prs1")
    asm.nop(3)
    asm.br("fe27r_one", cc="prs1")
    asm.nop(2)
    asm.call_label("sub_ddma_in")
    asm.nop(2)
    asm.label("fe27r_one")
    # wait for the slot to be free (its flag 0)
    asm.label("fe27r_wait")
    _ld_ptr(asm, L["rb"] + 4)
    asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 1, post_inc=True)
    asm.nop(5)
    asm.mov_d_to_r(4, 1)
    asm.nop(3)
    asm.ldw(4, 2)
    asm.nop(5)
    asm.mov_d_to_r(3, 2)
    asm.nop(3)
    asm.cmpzs(3, "prs1", neq=True)
    asm.nop(3)
    asm.br("fe27r_wait", cc="prs1")
    asm.nop(2)
    # the three kernels
    asm.mov32_d(L["pb_comb"], 0)
    asm.nop(5)
    asm.call_label("sub_fe_combine")
    asm.nop(2)
    for k, sub in ((0, "sub_fe_dcmix"), (1, "sub_fe_fir")):
        _ld_ptr(asm, L["rb"] + 4)
        for _ in range(k):
            asm.ldw(4, 6, post_inc=True)
        asm.ldw(4, 0)
        asm.nop(5)
        asm.call_label(sub)
        asm.nop(2)
    # the 6+6-bit pack in place in the slot (its address: the slot descriptor's +16)
    _ld_ptr(asm, L["rb"] + 4)
    for _ in range(4):
        asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 0)
    asm.nop(5)
    asm.call_label("sub_fe_pack66")
    asm.nop(2)
    # the slot out to SHARERAM (sub_ddma_out: a0 = dmem, a1 = ext, a2 = bytes; it returns when the copy is done)
    _ld_ptr(asm, L["rb"] + 4)
    for _ in range(4):
        asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 0, post_inc=True)
    asm.ldw(4, 1, post_inc=True)
    asm.ldw(4, 2, post_inc=True)
    asm.nop(5)
    asm.call_label("sub_ddma_out")
    asm.nop(2)
    # flag = 1, next slot
    _ld_ptr(asm, L["rb"] + 4)
    asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 6, post_inc=True)
    asm.ldw(4, 1, post_inc=True)
    asm.ldw(4, 2, post_inc=True)
    asm.mov32_d(1, 3)
    asm.nop(5)
    asm.mov_d_to_r(5, 1)
    asm.nop(3)
    asm.stw(3, 5)
    asm.mov32_r(L["rb"] + 4, "r5")
    asm.nop(3)
    asm.stw(2, 5)
    # blocks left
    asm.mov32_r(L["rb"] + 8, "r4")
    asm.nop(3)
    asm.ldw(4, 0)
    asm.nop(5)
    asm.sub_imm(0, 1, 0)
    asm.nop(5)
    asm.stw(0, 4)
    asm.mov_d_to_r(3, 0)
    asm.nop(3)
    asm.cmpzs(3, "prs1", neq=True)
    asm.nop(3)
    asm.br("fe27r_loop", cc="prs1")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.nop(4)


def live_tables(seed_w: np.ndarray | None = None) -> list[tuple[int, bytes]]:
    """What the view writes once into DMEM (assets/fe27_live.bin): every table but the copy descriptors and the
    run block, which the ARM core writes per call. Weights: one antenna (2) alone until the first call's."""
    L = LIVE
    _, taps = fir_plan()
    rndw = (2 & 0xFFFF) * 0x10001
    w = []
    w.append((L["pb_comb"], struct.pack("<4I", L["src"], L["mix"], fm.BLOCK // 16, L["cvec"])))
    for s in range(LIVE_SLOTS):
        slot = L["slot"] + s * LIVE_SLOT_BYTES
        w.append((L["pb_dcmix"] + 32 * s, struct.pack("<8I", L["mix"], L["xbuf"], fm.BLOCK // 16, L["nco"], L["dcv"],
                                                      slot + LIVE_OUT_BYTES, 0, 0)))
        w.append((L["pb_fir"] + 32 * s, struct.pack("<8I", L["xbuf"] - 12, slot, L["taps"], 6, L["rnd"], 0, L["clamp"], 0)))
        sd = LIVE_SDESC_BYTES
        w.append((L["sdesc"] + sd * s, struct.pack("<8I", L["pb_dcmix"] + 32 * s, L["pb_fir"] + 32 * s,
                                                   L["flags"] + 16 * s, L["sdesc"] + sd * ((s + 1) % LIVE_SLOTS),
                                                   slot, L["ext"] + s * LIVE_SLOT_BYTES, LIVE_SLOT_BYTES, 0)))
        w.append((L["flags"] + 16 * s, b"\0" * 16))
    Wr = np.zeros(4, dtype=np.int64); Wi = np.zeros(4, dtype=np.int64)
    Wr[2] = 89 * 64
    w += [(L["cvec"], weight_vectors(Wr, Wi)), (L["taps"], taps), (L["nco"], nco_bytes()),
          (L["dcv"], b"\0" * 64), (L["rnd"], struct.pack("<16I", *([rndw] * 16))), (L["clamp"], clamp_vectors()),
          (L["xbuf"] - 16, b"\0" * 16), (L["rb"], struct.pack("<4I", L["cdesc"], L["sdesc"], 0, 0))]
    return w


FE27_LIVE_MAGIC = 0x4C374546            # "FE7L"


def make_live_file() -> bytes:
    """assets/fe27_live.bin: u32 magic, version, n_write; then n_write x (u32 addr, u32 len, data)."""
    w = live_tables()
    out = struct.pack("<3I", FE27_LIVE_MAGIC, 4, len(w))      # v4: the slot holds the packed 6+6 bits (v3: 12-bit words)
    for a, b in w:
        assert len(b) % 4 == 0
        out += struct.pack("<2I", a, len(b)) + b
    return out


def copy_descriptors(ring: int, ring_len: int, rd: int, nblk: int) -> bytes:
    """The ARM core's list for nblk blocks from ring offset rd (as hook.c fe27_descs)."""
    L, B = LIVE, fm.BLOCK * 8
    out = b""
    for k in range(nblk):
        n1 = min(B, ring_len - rd)
        n2 = B - n1
        nxt = L["cdesc"] + 32 * (k + 1)
        out += struct.pack("<8I", ring + rd, L["src"], n1, ring if n2 else 0, L["src"] + n1 if n2 else 0, n2, nxt, 0)
        rd = (rd + B) % ring_len
    return out


def check_live_header(path: Path) -> None:
    """hook/fe27_live.h must say what LIVE says."""
    import re
    txt = path.read_text(encoding="utf-8")
    want = {f"FE27_{k.upper()}": v for k, v in LIVE.items()}
    want.update(FE27_SLOTS=LIVE_SLOTS, FE27_SDESC_BYTES=LIVE_SDESC_BYTES, FE27_MAX_BLK=LIVE_MAX_BLK, FE27_SLOT_BYTES=LIVE_SLOT_BYTES,
                FE27_OUT_BYTES=LIVE_OUT_BYTES, FE27_OP_RUN=OP_FE27_RUN, FE27_LIVE_MAGIC=FE27_LIVE_MAGIC)
    for k, v in want.items():
        m = re.search(rf"#define\s+{k}\s+(0x[0-9a-fA-F]+|\d+)u?\b", txt)
        assert m and int(m.group(1), 0) == v, f"{path.name}: {k} should be {v:#x}"


def main() -> int:
    bad = verify_pack66()
    bad += fm.verify_realign()
    bad += verify_block()
    bad += verify_fir()
    bad += verify_combine()
    bad += verify_dcmix()
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
