#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Two DVR recordings of the same flight, side by side, matched frame by frame.

The video link is a broadcast: two goggles on the same channel get the same pictures. The start, the length, the
speed, the frame rate, the colours and the shape of the two files may all differ, and frames may be missing
in either. The match uses the picture content only; the timestamps serve as a clock for one file (the
better one), never to pair the files.

THIS DOES NOT SHOW LATENCY. The files are lined up by content, so the same picture is always next to
itself, however late each goggle displayed it. A DVR file does not contain the display delay. To measure
latency film both goggles with a phone and use latency.py.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

import dvrlib as lib
from dvrlib import ToolError

TW, TH = 192, 108            # analysis picture
CW, CH = 48, 27              # coarse analysis picture
BW, BH, GX, GY = 480, 270, 32, 18   # broken-picture analysis: picture and grid


# ---------------------------------------------------------------- signatures

class Clip:
    def __init__(self, path, start=None, dur=None):
        self.path = path
        self.gray, self.pts, r = lib.read_all(path, (TW, TH), start=start, dur=dur)
        self.start, self.dur = start, dur
        self.info, self.errors = r.info, r.errors
        self.n = len(self.pts)
        order = np.diff(self.pts)
        if (order <= 0).sum() > 0.01 * self.n:
            raise ToolError('%s: the timestamps do not increase' % path)
        self.gap = float(np.median(order))
        d = np.zeros(self.n)
        for i in range(1, self.n):
            d[i] = cv2.absdiff(self.gray[i], self.gray[i - 1]).mean()
        self.delta = d
        # the same picture written twice: (almost) no change although the frames around it change
        k = np.ones(31) / 31
        around = np.convolve(d, k, 'same')
        self.dup = (d < 0.12 * around) & (around > 0.5)
        self.dup[0] = False
        self.box = self._bars()
        self.static = None
        self.pool = np.arange(self.n)           # frames that tell what stands still

    def _bars(self):
        """Part of the frame that is not black bars, as x0, y0, x1, y1 in 0..1."""
        s = self.gray[::max(1, self.n // 200)]
        p = np.percentile(s, 95, axis=0)
        out = []
        for prof, size in ((np.percentile(p, 70, axis=0), TW), (np.percentile(p, 70, axis=1), TH)):
            on = np.flatnonzero(prof > 24)
            lo, hi = (on[0], on[-1] + 1) if len(on) else (0, size)
            # bars are symmetric and leave at least 60 % of the picture
            if abs(lo - (size - hi)) > 0.03 * size or hi - lo < 0.6 * size or hi - lo > 0.97 * size:
                lo, hi = 0, size
            out.append((lo / size, hi / size))
        return out[0][0], out[1][0], out[0][1], out[1][1]

    def warped(self, idx, geo):
        """Frames idx seen through geo (sx, sy, tx, ty: output 0..1 -> this clip 0..1)."""
        m = np.float32([[geo[0], 0, geo[2] * TW + (geo[0] - 1) * 0.5], [0, geo[1], geo[3] * TH + (geo[1] - 1) * 0.5]])
        if np.allclose(geo, (1, 1, 0, 0)):
            return [self.gray[i] for i in idx]
        return [cv2.warpAffine(self.gray[i], m, (TW, TH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                               borderMode=cv2.BORDER_REPLICATE) for i in idx]

    def sig(self, idx, geo, small=False, keep=None):
        """Rows of unit length: local contrast without brightness, colour, OSD and anything that stands still."""
        raw = []
        for f in self.warped(idx, geo):
            f = f.astype(np.float32)
            h = cv2.GaussianBlur(f, (0, 0), 0.8) - cv2.GaussianBlur(f, (0, 0), 6)
            raw.append(h / np.sqrt(cv2.GaussianBlur(h * h, (0, 0), 9) + 9))
        raw = np.array(raw)
        key = tuple(np.round(geo, 5))
        if self.static is None or self.static[0] != key:
            s = self.sig_static(geo)
            self.static = (key, s, np.clip(1.5 - 2.5 * np.abs(s), 0, 1))
        raw = (raw - self.static[1]) * self.static[2]
        if keep is not None:
            raw = raw * keep
        if small:
            raw = np.array([cv2.resize(r, (CW, CH), interpolation=cv2.INTER_AREA) for r in raw])
        raw = raw.reshape(len(raw), -1)
        raw -= raw.mean(1, keepdims=True)
        return raw / (np.linalg.norm(raw, axis=1, keepdims=True) + 1e-6)

    def sig_static(self, geo):
        idx = self.pool[np.linspace(0, len(self.pool) - 1, min(len(self.pool), 150)).astype(int)]
        raw = []
        for f in self.warped(idx, geo):
            f = f.astype(np.float32)
            h = cv2.GaussianBlur(f, (0, 0), 0.8) - cv2.GaussianBlur(f, (0, 0), 6)
            raw.append(h / np.sqrt(cv2.GaussianBlur(h * h, (0, 0), 9) + 9))
        return np.median(np.array(raw), axis=0)


# ---------------------------------------------------------------- coarse search

BASE = 0.12     # similarity that counts as "nothing in common"


def coarse_path(C, ta, tb, ban=None):
    """Best run of anchors (rows) through clip B's frames (columns) with a plausible speed.

    Local alignment: the run may start and end anywhere, so partial overlap costs nothing."""
    na, nb = C.shape
    S = C - BASE
    if ban is not None:
        S = np.where(ban, -1.0, S)
    dp = np.zeros((na, nb), np.float32)
    back = np.full((na, nb), -1, np.int32)
    fb = 1 / np.median(np.diff(tb))
    dp[0] = S[0]
    for a in range(1, na):
        step = (ta[a] - ta[a - 1]) * fb
        shifts = np.unique(np.round(np.concatenate([np.linspace(0.6, 1.6, 41), np.linspace(1.7, 5, 12)]) * step).astype(int))
        best, arg = np.zeros(nb, np.float32), np.full(nb, -1, np.int32)
        for k in shifts:
            if k < 0 or k >= nb:
                continue
            r = k / step
            pen = 0.0 if 0.8 <= r <= 1.3 else 0.1 + 0.15 * abs(np.log(r))
            v = dp[a - 1, :nb - k] - pen
            t = best[k:]
            m = v > t
            t[m] = v[m]
            arg[k:][m] = np.arange(nb - k)[m]
        dp[a] = S[a] + best
        back[a] = arg
    a, j = np.unravel_index(np.argmax(dp), dp.shape)
    score, path = float(dp[a, j]), []
    while j >= 0:
        path.append((a, j))
        j, a = back[a, j], a - 1
        if a < 0:
            break
    return score, np.array(path[::-1])


def coarse(A, B, log):
    """Find the common part. Tries the likely picture shapes; returns geo (A 0..1 -> B 0..1) and the path."""
    anchors = np.unique(np.searchsorted(A.pts, np.arange(A.pts[0], A.pts[-1], 0.4)).clip(0, A.n - 1))
    if len(anchors) < 8:
        raise ToolError('%s is too short (need at least 4 s)' % A.path)
    sa = A.sig(anchors, (1, 1, 0, 0), True)
    # a frame that is hardly changing the whole time has no signature; its row is left at zero
    ax0, ay0, ax1, ay1 = A.box
    bx0, by0, bx1, by1 = B.box
    boxed = ((bx1 - bx0) / (ax1 - ax0), (by1 - by0) / (ay1 - ay0))
    cands = {'shape without black bars': boxed + (bx0 - ax0 * boxed[0], by0 - ay0 * boxed[1]),
             'same shape': (1, 1, 0, 0), '4:3 inside 16:9': (0.75, 1, 0.125, 0),
             '16:9 cut to 4:3': (4 / 3, 1, -1 / 6, 0), '4:3 cut to 16:9': (1, 0.75, 0, 0.125)}
    res, seen = [], []
    cols = np.arange(0, B.n, 3)                # every third frame is dense enough to find the place
    for name, geo in cands.items():
        if any(np.allclose(geo, g, atol=0.02) for g in seen):
            continue
        seen.append(geo)
        C = sa @ np.concatenate([B.sig(cols[i:i + 500], geo, True) for i in range(0, len(cols), 500)]).T
        score, path = coarse_path(C, A.pts[anchors], B.pts[cols])
        res.append((score, name, geo, path, C))
        if score > 10 and np.mean([C[a, j] for a, j in path]) > 0.6:
            break                               # no doubt, the other shapes need no look
    res.sort(key=lambda r: -r[0])
    score, name, geo, path, C = res[0]
    ban = np.zeros(C.shape, bool)       # the best answer that is somewhere else
    w = int(1.0 / B.gap / 3)
    for a, j in path:
        ban[a, max(0, j - w):j + w + 1] = True
    second, _ = coarse_path(C, A.pts[anchors], B.pts[cols], ban)
    sim = float(np.mean([C[a, j] for a, j in path]))
    log('  coarse: %s; %d anchors in a row, similarity %.2f, score %.1f, next best place %.1f'
        % (name, len(path), sim, score, second))
    return dict(geo=geo, ia=anchors[path[:, 0]], ib=cols[path[:, 1]], score=score, second=second, sim=sim, shape=name)


def refine_geo(A, B, ia, ib, geo, log):
    """Scale and shift between the two pictures, by the best matching pairs."""
    c = np.sum(A.sig(ia, (1, 1, 0, 0)) * B.sig(ib, geo), axis=1)
    keep = np.argsort(-c)[:24]
    ia, ib = np.asarray(ia)[keep], np.asarray(ib)[keep]
    sa = A.sig(ia, (1, 1, 0, 0))
    st = {}

    def score(g):
        k = tuple(np.round(g, 5))
        if k not in st:
            # leave the static part out of the search: it would need a pass over the clip per try
            B.static = (k, B0[1], B0[2])
            st[k] = float(np.median(np.sum(sa * B.sig(ib, g), axis=1)))
        return st[k]
    B.sig(ib[:1], geo)
    B0 = B.static
    g, best = list(geo), score(geo)
    first = best
    for step in (0.02, 0.01, 0.005, 0.002, 0.001):
        for _ in range(6):
            old = best
            for k in range(4):
                for sgn in (1, -1):
                    while True:
                        t = list(g)
                        t[k] += sgn * step
                        if k < 2:       # scale about the middle of the picture
                            t[k + 2] -= sgn * step * 0.5
                        v = score(t)
                        if v <= best + 1e-5:
                            break
                        g, best = t, v
            if best - old < 1e-4:
                break
    B.static = None
    log('  geometry: scale %.3f x %.3f, shift %+.1f%% %+.1f%% (similarity %.3f -> %.3f)'
        % (g[0], g[1], g[2] * 100, g[3] * 100, first, best))
    return tuple(g)


# ---------------------------------------------------------------- fine matching

TILE = 12


def tiles(sig, use):
    """Cut signatures into TILE x TILE pixel tiles, each of unit length."""
    n = len(sig)
    t = sig.reshape(n, TH // TILE, TILE, TW // TILE, TILE).transpose(0, 1, 3, 2, 4).reshape(n, -1, TILE * TILE)[:, use]
    t = t - t.mean(2, keepdims=True)
    return t / (np.linalg.norm(t, axis=2, keepdims=True) + 2e-3)


def textured(clip, geo):
    """Tiles that usually show something (not the black rim, not plain sky)."""
    idx = clip.pool[np.linspace(0, len(clip.pool) - 1, min(len(clip.pool), 200)).astype(int)]
    s = clip.sig(idx, geo).reshape(len(idx), TH // TILE, TILE, TW // TILE, TILE)
    e = np.median(s.std(axis=(2, 4)), axis=0).ravel()
    return e > 0.4 * np.percentile(e, 75)


def better_half(c):
    k = c.shape[1] // 2
    return np.partition(c, k, axis=1)[:, k:].mean(1)


def fine(A, B, geo, ia, ib, half=20):
    """Position in B of every A frame inside the common part, in half frames: 2j = frame j, 2j+1 = a frame
    that B lacks between j and j+1. Viterbi over the picture similarity with a weak preference for steps of one."""
    slope = np.median(np.diff(ib) / np.maximum(1, np.diff(ia)))
    first = max(0, int(ia[0] - ib[0] / slope))
    last = min(A.n - 1, int(ia[-1] + (B.n - 1 - ib[-1]) / slope))
    # extend the path at both ends with the average speed
    xa = np.concatenate([[first - 1], ia, [last + 1]]) if first < ia[0] else np.concatenate([ia, [last + 1]])
    xb = np.interp(xa, ia, ib)
    xb = np.where(xa < ia[0], ib[0] - (ia[0] - xa) * slope, np.where(xa > ia[-1], ib[-1] + (xa - ia[-1]) * slope, xb))
    idx = np.arange(first, last + 1)
    centre = np.round(np.interp(idx, xa, xb)).astype(int)
    ns = 2 * half + 1
    cs = np.full((len(idx), ns), np.nan, np.float32)     # similarity with frames centre-half..centre+half
    hs = np.full((len(idx), ns), np.nan, np.float32)     # similarity with the mean of two neighbours j, j+1
    use = textured(A, (1, 1, 0, 0)) & textured(B, geo)
    if use.sum() < 12:
        use[:] = True
    for c0 in range(0, len(idx), 300):
        part = slice(c0, min(c0 + 300, len(idx)))
        lo = max(0, centre[part].min() - half)
        hi = min(B.n, centre[part].max() + half + 2)
        if hi - lo < 2:
            continue
        sb = np.concatenate([tiles(B.sig(range(i, min(i + 400, hi)), geo), use) for i in range(lo, hi, 400)])
        sa = tiles(A.sig(idx[part], (1, 1, 0, 0)), use)
        nn = np.einsum('ijk,ijk->ij', sb[:-1], sb[1:])
        for r in range(len(sa)):
            j0 = centre[c0 + r] - half
            a, b = max(j0, lo), min(j0 + ns, hi)
            if b <= a:
                continue
            # tile by tile, and the better half of the tiles counts: broken tiles in either picture do not matter
            c = np.einsum('ijk,jk->ij', sb[a - lo:b - lo], sa[r])
            cs[c0 + r, a - j0:b - j0] = better_half(c)
            if b - a > 1:
                h = (c[:-1] + c[1:]) / np.sqrt(2 + 2 * np.maximum(nn[a - lo:b - lo - 1], -0.5))
                hs[c0 + r, a - j0:b - j0 - 1] = better_half(h)
    S = np.full((len(idx), 2 * ns), np.nan, np.float32)
    S[:, 0::2] = cs
    S[:, 1::2] = hs
    top = np.nanmax(np.where(np.isnan(S), -1, S), axis=1)
    good = top[top > 0.3]
    floor = float(np.median(1 - good)) if len(good) else 0.5
    K = 1 / max(0.004, 0.25 * floor)
    E = np.where(np.isnan(S), -4.0, np.maximum(-12, (S - top[:, None]) * K))   # flat where nothing is similar
    E[:, 1::2] -= 4.0
    # The mean of two frames has less noise than one and can win although nothing is missing. So a half position
    # needs both neighbours to be clearly worse than matches usually are around here.
    typ = np.array([np.median(top[max(0, i - 30):i + 31]) for i in range(len(top))])
    best2 = np.full((len(idx), ns), np.nan, np.float32)
    best2[:, :-1] = np.fmax(cs[:, :-1], cs[:, 1:])
    best2[:, -1] = cs[:, -1]
    near = np.nan_to_num(best2, nan=1) > (typ - 4 / K)[:, None]
    E[:, 1::2] -= 8.0 * near
    # step (in half frames) -> cost
    steps = np.arange(0, 2 * half)
    pen = np.where(steps == 2, 0, np.where(steps < 2, 2.5 + (steps == 1) * -1.5, 0.35 + 0.45 * (steps / 2 - 1)))
    dp, back = E[0].copy(), np.zeros((len(idx), 2 * ns), np.int16)
    for i in range(1, len(idx)):
        sh = 2 * (centre[i] - centre[i - 1])
        best, arg = np.full(2 * ns, -1e9, np.float32), np.zeros(2 * ns, np.int16)
        for s, p in zip(steps, pen):
            if p > 9:
                break
            # state x now was state x + sh - s before
            o = sh - s
            a, b = max(0, -o), min(2 * ns, 2 * ns - o)
            if b <= a:
                continue
            v = dp[a + o:b + o] - p
            m = v > best[a:b]
            best[a:b][m] = v[m]
            arg[a:b][m] = np.arange(a + o, b + o)[m]
        dp = best + E[i]
        back[i] = arg
    x = int(np.argmax(dp))
    pos, sim = np.zeros(len(idx), int), np.zeros(len(idx))
    for i in range(len(idx) - 1, -1, -1):
        pos[i] = 2 * (centre[i] - half) + x
        sim[i] = S[i, x] if np.isfinite(S[i, x]) else 0
        x = back[i, x]
    inside = (pos >= 0) & (pos <= 2 * (B.n - 1))
    return idx[inside], pos[inside], sim[inside], cs[inside], centre[inside], half


# ---------------------------------------------------------------- common clock

def nominal(fps):
    """The camera's rate a file's rate belongs to: 90 (HDZero 540p90) or 60. A file of fewer, such as DJI's of
    about 50, says nothing about it: 60 then, unless --source-fps tells."""
    return 90 if 75 < fps < 105 else 60


def own_ticks(clip, fps_src=None):
    """Number each frame of the reference on the source clock (1/60 s, 1/90 s for 540p90), gaps included."""
    g = np.diff(clip.pts)
    run = g[(g > 0.5 * clip.gap) & (g < 1.5 * clip.gap)]
    fps = 1 / run.mean()
    if fps_src:
        fps = float(fps_src)
    elif not (55 < fps < 65 or 85 < fps < 95):
        fps = 60.0
    t = np.zeros(clip.n, int)
    phase = clip.pts[0]
    for i in range(1, clip.n):
        inc = max(1, int(round((clip.pts[i] - phase) * fps)))
        t[i] = t[i - 1] + inc
        phase += inc / fps
        phase += 0.2 * (clip.pts[i] - phase)
    return t, fps


def steadiness(clip, fps_src=None):
    """How believable the file's clock is for a 60 fps (or 90 fps) source (lower is better)."""
    g = np.diff(clip.pts)
    rate = fps_src or nominal(1 / clip.gap)
    return abs(np.log(rate * clip.gap)) + (np.abs(g - clip.gap) > 0.3 * clip.gap).mean()


def build(O, R, idx, pos, fps_src=None):
    """Tick tables: which frame of the reference R and of the other clip O shows source frame t."""
    tr, fps = own_ticks(R, fps_src)
    # frames of O between two R frames that follow each other without a gap in R's file: R lost them silently
    # (count what sits between, but a single one is only possible per half position)
    extra = np.zeros(R.n, int)
    halves = {}
    for i, p in zip(idx, pos):
        if p % 2 and not O.dup[i]:
            halves.setdefault(p // 2, []).append(i)
    for j, fr in halves.items():
        if j + 1 < R.n:
            extra[j + 1] = max(0, len(fr) - (tr[j + 1] - tr[j] - 1))
    tr = tr + np.cumsum(extra)
    lo, hi = pos[0] // 2, (pos[-1] + 1) // 2
    t0, t1 = tr[lo], tr[min(hi, R.n - 1)]
    n = t1 - t0 + 1
    fo, fr_ = np.full(n, -1), np.full(n, -1)
    for j in range(lo, min(hi, R.n - 1) + 1):
        if not R.dup[j]:
            fr_[tr[j] - t0] = j
    used = {}
    for i, p in zip(idx, pos):
        if O.dup[i]:
            continue
        j = p // 2
        if p % 2 == 0:
            t = tr[j]
        else:
            k = used.get(j, 0)
            used[j] = k + 1
            t = min(tr[j] + 1 + k, tr[min(j + 1, R.n - 1)])
        t -= t0
        if 0 <= t < n and fo[t] < 0:
            fo[t] = i
    return dict(fo=fo, fr=fr_, n=n, fps=fps, silent=int(extra[lo + 1:hi + 1].sum()))


# ---------------------------------------------------------------- how sure

def motion_signal(clip, frames, geo):
    """Picture shift (x, y) per source frame between consecutive frames of the tick table."""
    win = cv2.createHanningWindow((TW // 2, TH // 2), cv2.CV_32F)
    out = np.full((len(frames), 2), np.nan)
    prev, pt = None, None
    for t, i in enumerate(frames):
        if i < 0:
            continue
        f = cv2.resize(clip.sig([i], geo)[0].reshape(TH, TW), (TW // 2, TH // 2), interpolation=cv2.INTER_AREA).astype(np.float32)
        if prev is not None:
            (dx, dy), _ = cv2.phaseCorrelate(prev, f, win)
            out[pt + 1:t + 1] = (dx / (t - pt), dy / (t - pt))
        prev, pt = f, t
    return out


def certainty(A, B, geo, tab, idx, pos, cs, centre, half, sim):
    """Test the finished match: would every window still choose shift 0?"""
    w = []
    whole = pos % 2 == 0
    size = 300
    for s in range(0, len(idx), size):
        sel = np.arange(s, min(s + size, len(idx)))
        sel = sel[whole[sel] & (sim[sel] > 0.4)]
        if len(sel) < 60:
            continue
        cur = []
        for d in range(-4, 5):
            k = pos[sel] // 2 + d - centre[sel] + half
            ok = (k >= 0) & (k < cs.shape[1])
            cur.append(np.nanmean(np.where(ok, cs[sel, np.clip(k, 0, cs.shape[1] - 1)], np.nan)))
        cur = np.array(cur)
        d = int(np.nanargmax(cur)) - 4
        sharp = cur[4] - max(cur[3], cur[5])
        w.append((d, sharp, float(cur[4]), int(idx[sel[0]]), int(idx[sel[-1]])))
    mo, mr = motion_signal(A, tab['fo'], (1, 1, 0, 0)), motion_signal(B, tab['fr'], geo)
    best = None
    for lag in range(-12, 13):
        a = mo[max(0, lag):len(mo) + min(0, lag)]
        b = mr[max(0, -lag):len(mr) + min(0, -lag)]
        ok = np.isfinite(a).all(1) & np.isfinite(b).all(1)
        if ok.sum() < 60:
            continue
        a, b = np.clip(a[ok], -6, 6), np.clip(b[ok], -6, 6)
        c = np.mean([np.corrcoef(a[:, k], b[:, k])[0, 1] for k in (0, 1) if a[:, k].std() > 1e-3 and b[:, k].std() > 1e-3] or [0])
        if best is None or c > best[0]:
            best = (float(c), lag)
    return w, best or (0.0, 0)


def analyse(pa, pb, clock='auto', log=print, start_a=None, start_b=None, fps_src=None):
    log('reading %s' % pa)
    A = Clip(pa, start_a)
    log('reading %s' % pb)
    B = Clip(pb, start_b)
    for c in (A, B):
        log('  %s: %dx%d, %d frames, %.1f s, usual frame gap %.1f ms, %d repeated pictures%s'
            % (os.path.basename(c.path), c.info['w'], c.info['h'], c.n, c.pts[-1] - c.pts[0], c.gap * 1000,
               c.dup.sum(), ', %d decoder errors' % c.errors if c.errors else ''))
    ref = clock if clock != 'auto' else ('a' if steadiness(A, fps_src) < steadiness(B, fps_src) else 'b')
    O, R = (B, A) if ref == 'a' else (A, B)       # O is matched to the reference R
    log('  clock: %s' % os.path.basename(R.path))
    c = coarse(O, R, log)
    unique = c['score'] / max(c['second'], 1e-6)
    weak = c['sim'] < 0.3 or unique < 1.35
    if len(c['ia']) < 8 or c['score'] < 2.0 or (weak and not (unique > 4 and c['score'] > 4)):
        raise ToolError('these clips do not belong together: the best place where they could overlap has a '
                        'similarity of %.2f over %d samples of 0.4 s, the next best place is %.0f%% as good. Nothing was written.'
                        % (c['sim'], len(c['ia']), 100 * c['second'] / max(1e-6, c['score'])))
    # from here on only the common part says what stands still: the rest may be another place or a menu
    O.pool, R.pool, O.static, R.static = c['ia'], c['ib'], None, None
    geo = refine_geo(O, R, c['ia'], c['ib'], c['geo'], log)
    res = fine(O, R, geo, c['ia'], c['ib'])
    ok = (res[1] % 2 == 0) & (res[2] > 0.3)
    if ok.sum() > 50:       # once more with exact pairs
        pick = np.flatnonzero(ok)[np.linspace(0, ok.sum() - 1, 60).astype(int)]
        geo = refine_geo(O, R, res[0][pick], res[1][pick] // 2, geo, log)
        res = fine(O, R, geo, res[0][::24], res[1][::24] // 2)
    idx, pos, sim, cs, centre, half = res
    tab = build(O, R, idx, pos, fps_src)
    win, (mc, mlag) = certainty(O, R, geo, tab, idx, pos, cs, centre, half, sim)
    off = [w for w in win if w[0] != 0]
    sharp = float(np.median([w[1] for w in win])) if win else 0
    med = float(np.median(sim))
    log('  fine: %d frames matched, similarity %.3f, %d of %d windows (300 frames) choose shift 0, '
        'neighbour frame is %.3f worse' % (len(idx), med, len(win) - len(off), len(win), sharp))
    log('  motion signal: correlation %.2f, best at shift %d' % (mc, mlag))
    secs = tab['n'] / tab['fps']
    if med < 0.35 or len(win) == 0 or secs < 2:
        raise ToolError('these clips do not belong together: matched frame by frame the pictures agree only %.2f '
                        '(same flight: above 0.5). Nothing was written.' % med)
    level = 'good'
    against = mlag != 0 and mc > 0.5            # a weak motion signal (hovering, broken pictures) says nothing
    if len(off) > 0.1 * len(win) or against or sharp < 0.004 or (len(win) < 2 and mc < 0.5):
        level = 'fair'
    if len(off) > 0.4 * len(win) or (against and abs(mlag) > 1) or med < 0.5:
        level = 'poor'
    # speed of each file against the common clock
    def speed(clip, fr):
        t = np.flatnonzero(fr >= 0)
        x, y = clip.pts[fr[t]], t / tab['fps']
        return float(np.polyfit(x - x.mean(), y, 1)[0]), float(clip.pts[fr[t[0]]])
    fa, fb = (tab['fo'], tab['fr']) if ref == 'b' else (tab['fr'], tab['fo'])
    sa, ta = speed(A, fa)
    sb, tb = speed(B, fb)
    g = geo if ref == 'b' else (1 / geo[0], 1 / geo[1], -geo[2] / geo[0], -geo[3] / geo[1])   # A -> B
    return dict(A=A, B=B, fa=fa, fb=fb, n=tab['n'], fps=tab['fps'], rate=nominal(tab['fps']), geo=g, ref=ref, silent=tab['silent'],
                speed_a=sa, speed_b=sb, start_a=ta, start_b=tb, sim=med, level=level, sharp=sharp,
                windows=len(win), windows_off=len(off), motion=mc, motion_lag=mlag,
                unique=c['score'] / max(c['second'], 1e-6), checks=win, res=(idx, pos, sim), coarse=c)


# ---------------------------------------------------------------- broken picture

def frames_at(clip, table, **kw):
    """Yield (tick, frame or None) for a tick table, reading the file once."""
    it = iter(lib.Reader(clip.path, start=clip.start, **kw))
    cur = -1
    for t, i in enumerate(table):
        if i < 0:
            yield t, None
            continue
        f = None
        while cur < i:
            f = next(it, None)
            cur += 1
            if f is None:
                return
        yield t, f


def broken(m, log):
    """Share of the picture (grid cells) that is broken, per tick, for A and B.

    Only ticks where both files have the frame. A cell counts when the two pictures disagree far more than this
    cell usually does; it is charged to the side that also disagrees with the other side's frames before and after."""
    A, B, n = m['A'], m['B'], m['n']
    sx, sy, tx, ty = m['geo']
    M = np.float32([[sx, 0, tx * BW + (sx - 1) * 0.5], [0, sy, ty * BH + (sy - 1) * 0.5]])

    def prep(f, warp):
        f = f.astype(np.float32)
        if warp:
            f = cv2.warpAffine(f, M, (BW, BH), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_REPLICATE)
        f = cv2.GaussianBlur(f, (0, 0), 1.0)
        return f - cv2.GaussianBlur(f, (0, 0), 8)

    cell = lambda d: cv2.resize(np.abs(d), (GX, GY), interpolation=cv2.INTER_AREA)
    nan = np.full((GY, GX), np.nan, np.float32)
    D, SA, SB, EA, EB = [np.full((n, GY, GX), np.nan, np.float32) for _ in range(5)]
    ga, gb = None, None
    hist = []
    for (t, a), (_, b) in zip(frames_at(A, m['fa'], size=(BW, BH)), frames_at(B, m['fb'], size=(BW, BH))):
        a = prep(a, False) if a is not None else None
        b = prep(b, True) if b is not None else None
        if a is not None and b is not None:
            # contrast of the two files, slowly followed, so that sharpening or gamma is not "broken"
            s = float(np.sum(a * b) / (np.sum(b * b) + 1e-3))
            if np.sum(a * b) > 0.6 * np.sqrt(np.sum(a * a) * np.sum(b * b)):
                ga = s if ga is None else ga + 0.05 * (s - ga)
        g = ga or 1.0
        if b is not None:
            b = b * g
        hist.append((t, a, b))
        if len(hist) > 5:
            hist.pop(0)
        if len(hist) < 3:
            continue
        # judge the middle one of the last frames, with the nearest frames of the other side around it
        k = len(hist) - 3 if len(hist) == 5 else 0
        tt, ca, cb = hist[k]
        if ca is None or cb is None:
            continue
        D[tt] = cell(ca - cb)
        EA[tt], EB[tt] = cell(ca), cell(cb)
        oa, ob = nan, nan
        for q in (k - 1, k + 1):
            if 0 <= q < len(hist):
                if hist[q][2] is not None:
                    oa = np.fmin(oa, cell(ca - hist[q][2]))
                if hist[q][1] is not None:
                    ob = np.fmin(ob, cell(cb - hist[q][1]))
        SA[tt], SB[tt] = oa, ob
    have = np.isfinite(D[:, 0, 0])
    if have.sum() < 30:
        return np.zeros(n), np.zeros(n), have
    usual = np.zeros_like(D)                      # what this cell differs by anyway, over +-2 s
    s2 = 2 * m.get('rate', 60)                    # ticks in 2 s
    for t in range(0, n, 30):
        win = D[max(0, t - s2):t + s2 + 30]
        with np.errstate(all='ignore'):
            usual[t:t + 30] = np.nan_to_num(np.nanmedian(win, axis=0), nan=1e3)
    calm = np.maximum(EA, EB)
    hit = have[:, None, None] & (D > 4.0) & (D > 3.0 * usual) & (D > 0.55 * calm)
    ra, rb = np.nan_to_num(SA, nan=0), np.nan_to_num(SB, nan=0)
    to_a = ra > 1.15 * rb
    to_b = rb > 1.15 * ra
    # undecided (fast motion, or both broken): the side with clearly more detail than the other is the noisy one
    und = ~to_a & ~to_b
    more_a, more_b = EA > 1.4 * EB, EB > 1.4 * EA
    ua, ub = np.full_like(EA, np.inf), np.full_like(EB, np.inf)
    for t in range(0, n, 30):
        with np.errstate(all='ignore'):
            ua[t:t + 30] = np.nan_to_num(np.nanmedian(EA[max(0, t - s2):t + s2 + 30], axis=0), nan=1e3)
            ub[t:t + 30] = np.nan_to_num(np.nanmedian(EB[max(0, t - s2):t + s2 + 30], axis=0), nan=1e3)
    both = und & ~more_a & ~more_b & (EA > 1.5 * ua) & (EB > 1.5 * ub)
    ba = hit & (to_a | (und & more_a) | both)
    bb = hit & (to_b | (und & more_b) | both)
    m['cells'] = (ba, bb)
    return ba.mean((1, 2)), bb.mean((1, 2)), have


# ---------------------------------------------------------------- output

def measure(m, log):
    sa, sb, have = broken(m, log)
    n = m['n']
    out = {}
    for k, fr, s in (('a', m['fa'], sa), ('b', m['fb'], sb)):
        lost = fr < 0
        runs, r = [], 0
        for v in np.append(lost, False):
            if v:
                r += 1
            elif r:
                runs.append(r)
                r = 0
        out[k] = dict(lost=int(lost.sum()), lost_pct=100.0 * lost.mean(), longest=int(max(runs or [0])),
                      broken_pct=100.0 * float(s[have].mean()) if have.any() else 0.0,
                      broken_frames=int((s[have] > 0.02).sum()), compared=int(have.sum()), share=s)
    out['lost_both'] = int(((m['fa'] < 0) & (m['fb'] < 0)).sum())
    out['n'] = n
    return out


def fit(img, w, h):
    """Whole picture inside w x h, aspect kept."""
    ih, iw = img.shape[:2]
    s = min(w / iw, h / ih)
    nw, nh = max(2, int(round(iw * s))), max(2, int(round(ih * s)))
    r = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA if s < 1 else cv2.INTER_CUBIC)
    out = np.full((h, w, 3), 12, np.uint8)
    y, x = (h - nh) // 2, (w - nw) // 2
    out[y:y + nh, x:x + nw] = r
    return out


def render(m, q, args, log):
    A, B, n = m['A'], m['B'], m['n']
    W = args.width // 2 * 2
    gap = max(8, W // 128)
    pw = (W - 3 * gap) // 2 // 2 * 2
    ph = int(round(pw * 9 / 16)) // 2 * 2
    u = W / 2560.0                              # text sizes are for a 2560 wide picture
    head = int(84 * u)
    zh = int(ph * 0.55) if args.zoom else 0
    foot = 0 if args.no_stats else int(190 * u)
    tail = int(44 * u)
    H = (head + ph + (zh + gap if zh else 0) + foot + tail + 1) // 2 * 2
    xs = (gap, W - gap - pw)
    full = bool(args.zoom)
    size = lambda c: None if full else (pw, ph) if abs(c.info['w'] * c.info['sar'] / c.info['h'] - 16 / 9) < 0.03 else None
    zoom = None
    if args.zoom:
        z = np.array(args.zoom, float)
        if z.max() > 1:
            z /= (A.info['w'], A.info['h'], A.info['w'], A.info['h'])
        x, y, w, h = z
        sx, sy, tx, ty = m['geo']
        zoom = ((x, y, w, h), (x * sx + tx, y * sy + ty, w * sx, h * sy))
        for side, r in zip('AB', zoom):
            if r[0] < -0.001 or r[1] < -0.001 or r[0] + r[2] > 1.001 or r[1] + r[3] > 1.001:
                raise ToolError('the zoom region lies outside the picture of %s' % side)
    base = np.full((H, W, 3), lib.SURFACE, np.uint8)
    cols = (lib.COL_A, lib.COL_B)
    for x, lab, col in zip(xs, (args.label_a, args.label_b), cols):
        cv2.rectangle(base, (x, int(24 * u)), (x + int(10 * u), int(60 * u)), col, -1)
        lib.text(base, lab, (x + int(26 * u), int(56 * u)), int(38 * u), lib.INK, 600)
    lib.text(base, 'Same moment, matched by picture content. This does NOT show latency.',
             (W // 2, H - int(15 * u)), int(22 * u), lib.INK2, 400, 'center')
    y0 = head + ph + (zh + gap if zh else 0)
    rate = m.get('rate', 60)                   # the source clock: one tick a picture
    out = lib.Writer(args.out, W, H, rate, args.crf)
    ra = frames_at(A, m['fa'], size=size(A), pix='bgr24')
    rb = frames_at(B, m['fb'], size=size(B), pix='bgr24')
    cur, zcur = [None, None], [None, None]
    lost = [np.cumsum(m['fa'] < 0), np.cumsum(m['fb'] < 0)]
    both = np.flatnonzero(m['have'])
    share = [q['a']['share'], q['b']['share']]
    csum = [np.cumsum(s) for s in share]
    cn = np.cumsum(m['have'])
    tables = (m['fa'], m['fb'])
    span = 5 * rate                            # ticks in the strip: 5 s
    t_from, t_to = args.range
    for (t, a), (_, b) in zip(ra, rb):
        if t >= t_to:
            break
        for k, (f, c) in enumerate(((a, A), (b, B))):
            if f is None:
                continue
            if c.info['sar'] != 1 and abs(c.info['sar'] - 1) > 0.01:
                f = cv2.resize(f, (int(round(f.shape[1] * c.info['sar'])), f.shape[0]))
            cur[k] = f if f.shape[:2] == (ph, pw) else fit(f, pw, ph)
            if zoom:
                fh, fw = f.shape[:2]
                zx, zy, zw, zzh = zoom[k]
                p = f[max(0, int(zy * fh)):int(np.ceil((zy + zzh) * fh)), max(0, int(zx * fw)):int(np.ceil((zx + zw) * fw))]
                # both details fill the same box, so a 4:3 / 16:9 difference does not change their size
                ar = args.zoom_ar
                bw, bh = (pw, int(pw / ar)) if pw / ar <= zh else (int(zh * ar), zh)
                d = np.full((zh, pw, 3), 12, np.uint8)
                r = cv2.resize(p, (bw, bh), interpolation=cv2.INTER_CUBIC if bw > p.shape[1] else cv2.INTER_AREA)
                d[(zh - bh) // 2:(zh - bh) // 2 + bh, (pw - bw) // 2:(pw - bw) // 2 + bw] = r
                zcur[k] = d
        if t < t_from:
            continue
        img = base.copy()
        for k, x in enumerate(xs):
            if cur[k] is not None:
                img[head:head + ph, x:x + pw] = cur[k]
                if zoom and zcur[k] is not None:
                    img[head + ph + gap:head + ph + gap + zh, x:x + pw] = zcur[k]
            if zoom and t == t_from:
                pass
            if not foot:
                continue
            nl = int(lost[k][t])
            bp = 100 * csum[k][t] / max(1, cn[t])
            yb = y0 + int(48 * u)
            w = lib.text(img, 'Frames missing in the file', (x, yb), int(26 * u), lib.INK2)
            lib.text(img, '%d of %d  (%.1f%%)' % (nl, t + 1, 100 * nl / (t + 1)), (x + w + int(14 * u), yb), int(30 * u), lib.INK, 600)
            s = '%.2f%%' % bp
            w = lib.text(img, s, (x + pw, yb), int(30 * u), lib.INK, 600, 'right')
            lib.text(img, 'Broken picture area', (x + pw - w - int(14 * u), yb), int(26 * u), lib.INK2, 400, 'right')
            # strip of the last 5 s: one column per source frame
            ys, hs = y0 + int(72 * u), int(66 * u)
            cv2.rectangle(img, (x, ys), (x + pw, ys + hs), (40, 40, 40), -1)
            f0 = t - span + 1
            for i in range(max(0, f0), t + 1):
                xa, xb = x + (i - f0) * pw // span, x + (i - f0 + 1) * pw // span
                if tables[k][i] < 0:
                    cv2.rectangle(img, (xa, ys), (xb - 1, ys + hs), lib.INK, -1)
                elif share[k][i] > 0.005:
                    hh = int(hs * min(1, max(0.06, share[k][i])))
                    cv2.rectangle(img, (xa, ys + hs - hh), (xb - 1, ys + hs), cols[k], -1)
            yl = ys + hs + int(30 * u)
            lib.text(img, 'last 5 s', (x, yl), int(20 * u), lib.INK2)
            xl = x + int(120 * u)
            cv2.rectangle(img, (xl, yl - int(15 * u)), (xl + int(5 * u), yl + 2), lib.INK, -1)
            w = lib.text(img, 'frame missing', (xl + int(14 * u), yl), int(20 * u), lib.INK2)
            xl += w + int(44 * u)
            cv2.rectangle(img, (xl, yl - int(15 * u)), (xl + int(14 * u), yl + 2), cols[k], -1)
            lib.text(img, 'broken part of the picture (bar height)', (xl + int(24 * u), yl), int(20 * u), lib.INK2)
        out.write(img)
        if (t - t_from) % (10 * rate) == 10 * rate - 1:
            log('  %d of %d s' % ((t - t_from + 1) // rate, (t_to - t_from) // rate))
    out.close()


def summary(m, q, la, lb):
    lines = []
    fps = m['fps']
    lines.append('common part: %d source frames (%.1f s at %.2f fps); starts at %.3f s in A and %.3f s in B'
                 % (m['n'], m['n'] / fps, fps, m['start_a'], m['start_b']))
    for k, lab, sp in (('a', la, m['speed_a']), ('b', lb, m['speed_b'])):
        s = q[k]
        sp_t = 'plays at the right speed' if abs(sp - 1) < 0.004 else 'plays %.1f%% too %s' % (abs(1 - 1 / sp) * 100, 'slow' if sp < 1 else 'fast')
        lines.append('%s: %d frames missing (%.2f%%, at most %d in a row), broken picture %.2f%% of the area '
                     '(%d of %d compared frames with more than 2%%); file %s against the clock of %s'
                     % (lab, s['lost'], s['lost_pct'], s['longest'], s['broken_pct'], s['broken_frames'], s['compared'],
                        sp_t, m['ref'].upper()))
    lines.append('missing in both: %d; missing in the clock file without a gap in its timestamps: %d' % (q['lost_both'], m['silent']))
    lines.append('alignment: %s. Pictures agree %.2f, %d of %d windows confirm the exact frame, motion correlation %.2f at shift %d, '
                 '%.1fx better than any other place' % (m['level'].upper(), m['sim'], m['windows'] - m['windows_off'],
                                                         m['windows'], m['motion'], m['motion_lag'], m['unique']))
    return lines


DEFS = """how the numbers are counted (the same rule for both files):
  Source frames  the common part on the 60 fps clock (90 for 540p90) of the better file, plus frames that only the other file has.
  Missing frames source frames for which a file has no picture of its own. A repeated picture counts as missing.
                 This is about the recording. The goggles may well have shown the frame.
                 A frame missing in both without a trace in the timestamps cannot be seen.
  Broken area    only frames that both files have. The picture is cut into 32 x 18 cells. A cell is broken when the
                 two files disagree much more than usual there; it is charged to the file that also disagrees with the
                 other file's frames before and after, or to both. Damage that is the same in both (sent by the quad)
                 is not counted. The two goggles have different aerials and places: the number compares a whole setup."""


def main():
    ap = argparse.ArgumentParser(description=__doc__, epilog=DEFS, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('a', metavar='A')
    ap.add_argument('b', metavar='B')
    ap.add_argument('-o', '--out', default='sidebyside.mp4')
    ap.add_argument('--label-a', default='DJI Goggles 3 (mod)')
    ap.add_argument('--label-b', default='Goggles B')
    ap.add_argument('--zoom', metavar='x,y,w,h', help='show this detail of A enlarged below (pixels of A, or 0..1); the same place is found in B')
    ap.add_argument('--no-stats', action='store_true', help='leave the row of numbers out')
    ap.add_argument('--start', type=float, default=0, help='first second of the common part to render')
    ap.add_argument('--dur', type=float, help='seconds to render')
    ap.add_argument('--skip-a', type=float, help='ignore the first seconds of A')
    ap.add_argument('--skip-b', type=float, help='ignore the first seconds of B')
    ap.add_argument('--clock', choices=('auto', 'a', 'b'), default='auto', help='file whose timestamps are the real time (auto: the steadier 60 or 90 fps one)')
    ap.add_argument('--source-fps', type=float, help='the camera\'s rate, e.g. 90 for 540p90 when neither file has all its pictures '
                    '(auto: from the clock file, 60 unless it runs at about 90)')
    ap.add_argument('--width', type=int, default=2560)
    ap.add_argument('--crf', type=int, default=18)
    ap.add_argument('--json', help='write the numbers and the frame table to this file')
    ap.add_argument('--no-video', action='store_true', help='only measure')
    args = ap.parse_args()
    log = lambda s: print(s, flush=True)
    try:
        if args.zoom:
            args.zoom = [float(v) for v in args.zoom.split(',')]
            if len(args.zoom) != 4 or min(args.zoom) < 0 or min(args.zoom[2:]) <= 0:
                raise ToolError('--zoom needs x,y,w,h')
        m = analyse(args.a, args.b, args.clock, log, args.skip_a, args.skip_b, args.source_fps)
        log('comparing the pictures')
        q = measure(m, log)
        m['have'] = (m['fa'] >= 0) & (m['fb'] >= 0)
        for s in summary(m, q, args.label_a, args.label_b):
            log(s)
        if m['level'] == 'poor':
            log('WARNING: the match is poor. Look at the video before you use the numbers.')
        if args.json:
            keys = ('n', 'fps', 'rate', 'geo', 'ref', 'silent', 'speed_a', 'speed_b', 'start_a', 'start_b', 'sim', 'level',
                    'sharp', 'windows', 'windows_off', 'motion', 'motion_lag', 'unique')
            j = {k: m[k] for k in keys}
            for k in 'ab':
                j[k] = {x: y for x, y in q[k].items() if x != 'share'}
                j['frame_' + k] = m['f' + k].tolist()
                j['broken_' + k] = [round(float(v), 4) for v in q[k]['share']]
            j['lost_both'] = q['lost_both']
            j['checks'] = [dict(shift=w[0], margin=round(w[1], 4), similarity=round(w[2], 3), frames=w[3:]) for w in m['checks']]
            j['matched'] = [[int(i), int(p), round(float(v), 3)] for i, p, v in zip(*m['res'])]   # frame, 2 x frame of the clock file, similarity
            with open(args.json, 'w') as f:
                json.dump(j, f, default=float)
        if args.no_video:
            return
        rate = m['rate']
        t0 = int(args.start * rate)
        t1 = m['n'] if args.dur is None else min(m['n'], t0 + int(round(args.dur * rate)))
        if t0 >= t1:
            raise ToolError('--start is behind the end of the common part (%.1f s)' % (m['n'] / rate))
        args.range = (t0, t1)
        if args.zoom:
            z = args.zoom
            k = (m['A'].info['w'] * m['A'].info['sar'] / m['A'].info['h']) if max(z) <= 1 else m['A'].info['sar']
            args.zoom_ar = z[2] * k / z[3]
        log('writing %s' % args.out)
        render(m, q, args, log)
        log('done: %s' % args.out)
    except ToolError as e:
        lib.die(str(e))


if __name__ == '__main__':
    main()
