import argparse
import json
from pathlib import Path

import cv2
import numpy as np

TOOL_DIR = Path(__file__).resolve().parent
DEFAULT_CAL_PATH = TOOL_DIR / "bench_calibration.json"

ROW_CHANNELS = [
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
    (0.5, 0.5, 0.0),
    (0.0, 0.5, 0.5),
    (0.5, 0.0, 0.5),
    (0.33, 0.33, 0.34),
]

ROW_OPPONENT_WEIGHTS = [
    (1.0, -0.30, -0.30),
    (-0.30, 1.0, -0.30),
    (-0.30, -0.30, 1.0),
    (0.60, 0.60, -0.35),
    (-0.35, 0.60, 0.60),
    (0.60, -0.35, 0.60),
    (0.34, 0.34, 0.34),
]

WALK_PERIOD_SEC = 0.112


def load_calibrated_rois(cal_path=None):
    p = Path(cal_path) if cal_path else DEFAULT_CAL_PATH
    if p.exists():
        try:
            cal = json.loads(p.read_text(encoding="utf-8"))
            rois = cal.get("verified_rois_1080p", {})
            ref_r = rois.get("ref")
            oled_r = rois.get("eye_r")
            if ref_r and oled_r and len(ref_r) == 4 and len(oled_r) == 4:
                return tuple(int(v) for v in ref_r), tuple(int(v) for v in oled_r)
        except Exception:
            pass
    return (1225, 590, 1390, 735), (585, 600, 755, 770)


def load_roi_crop_frames(mp4_path, ref_roi, oled_roi):
    cap = cv2.VideoCapture(str(mp4_path))
    if not cap.isOpened():
        raise RuntimeError(f"Failed to open {mp4_path}")
    fps = cap.get(cv2.CAP_PROP_FPS)
    meta_p = Path(str(mp4_path)).with_suffix(".capture_meta.json")
    if meta_p.exists():
        meta = json.loads(meta_p.read_text(encoding="utf-8"))
        fps = float(meta.get("device_telemetry", {}).get("measured_sensor_fps", fps))
    ref_frames = []
    oled_frames = []
    while True:
        ret, fr = cap.read()
        if not ret:
            break
        rgb = fr[:, :, ::-1]
        ref_frames.append(rgb[ref_roi[1]:ref_roi[3], ref_roi[0]:ref_roi[2]].copy())
        oled_frames.append(rgb[oled_roi[1]:oled_roi[3], oled_roi[0]:oled_roi[2]].copy())
    cap.release()
    if not ref_frames:
        raise RuntimeError(f"Zero frames decoded from {mp4_path}")
    return np.stack(ref_frames, axis=0), np.stack(oled_frames, axis=0), float(fps)


def _bilinear_sample_complex(grid_maps, xs, ys):
    _, H_img, W_img = grid_maps.shape
    out = np.zeros(xs.shape, dtype=np.complex64)
    valid = (xs >= 0.0) & (xs <= float(W_img - 1)) & (ys >= 0.0) & (ys <= float(H_img - 1))
    if not np.any(valid):
        return out
    r_idx, c_idx = np.where(valid)
    xv = xs[r_idx, c_idx]
    yv = ys[r_idx, c_idx]
    x0 = np.floor(xv).astype(np.int32)
    y0 = np.floor(yv).astype(np.int32)
    x1 = np.minimum(x0 + 1, W_img - 1)
    y1 = np.minimum(y0 + 1, H_img - 1)
    fx = (xv - x0).astype(np.float32)
    fy = (yv - y0).astype(np.float32)
    v00 = grid_maps[r_idx, y0, x0]
    v10 = grid_maps[r_idx, y0, x1]
    v01 = grid_maps[r_idx, y1, x0]
    v11 = grid_maps[r_idx, y1, x1]
    out[r_idx, c_idx] = (
        v00 * ((1.0 - fx) * (1.0 - fy))
        + v10 * (fx * (1.0 - fy))
        + v01 * ((1.0 - fx) * fy)
        + v11 * (fx * fy)
    )
    return out


def _blur_complex_maps(z_maps, sigma):
    if sigma <= 0.0:
        return z_maps
    out = np.empty_like(z_maps)
    for r in range(z_maps.shape[0]):
        re_b = cv2.GaussianBlur(np.real(z_maps[r]).astype(np.float32), (0, 0), sigma)
        im_b = cv2.GaussianBlur(np.imag(z_maps[r]).astype(np.float32), (0, 0), sigma)
        out[r] = re_b + 1j * im_b
    return out


def _refine_grid_phase_coherent(z_row_maps, box, is_oled=False):
    rr, cc = np.meshgrid(np.arange(7, dtype=np.float32), np.arange(8, dtype=np.float32), indexing="ij")
    derot = np.exp(-1j * (2.0 * np.pi * (8.0 * rr + cc) / 56.0)).astype(np.complex64)
    src_quad = np.array([[0.0, 0.0], [7.0, 0.0], [7.0, 6.0], [0.0, 6.0]], dtype=np.float32)
    src_pts = np.stack([cc, rr], axis=-1).reshape(-1, 1, 2).astype(np.float32)
    z_coarse = _blur_complex_maps(z_row_maps, 1.2 if is_oled else 2.5)

    cx0 = float(np.mean(box[:, 0]))
    cy0 = float(np.mean(box[:, 1]))
    v01 = box[1] - box[0]
    v12 = box[2] - box[1]
    l1 = float(np.linalg.norm(v01)) + 1e-6
    l2 = float(np.linalg.norm(v12)) + 1e-6
    e1 = v01 / l1
    e2 = v12 / l2

    def para_vectors(cx, cy, pc, pr, ang_c, skew, hand):
        ang_r = ang_c + hand * (0.5 * np.pi) + skew
        vcx, vcy = pc * float(np.cos(ang_c)), pc * float(np.sin(ang_c))
        vrx, vry = pr * float(np.cos(ang_r)), pr * float(np.sin(ang_r))
        ox = cx - 3.5 * vcx - 3.0 * vrx
        oy = cy - 3.5 * vcy - 3.0 * vry
        return ox, oy, vcx, vcy, vrx, vry

    def eval_para(z_maps, cx, cy, pc, pr, ang_c, skew, hand):
        ox, oy, vcx, vcy, vrx, vry = para_vectors(cx, cy, pc, pr, ang_c, skew, hand)
        xs = ox + cc * vcx + rr * vrx
        ys = oy + cc * vcy + rr * vry
        vals = _bilinear_sample_complex(z_maps, xs, ys)
        s = vals * derot
        return float(np.abs(np.sum(s))), s

    def eval_quad(z_maps, quad4):
        H = cv2.getPerspectiveTransform(src_quad, quad4.astype(np.float32))
        pts = cv2.perspectiveTransform(src_pts, H).reshape(7, 8, 2)
        vals = _bilinear_sample_complex(z_maps, pts[:, :, 0], pts[:, :, 1])
        s = vals * derot
        return float(np.abs(np.sum(s))), pts, H, s

    best_coh = -1.0
    best_p = None
    best_hand = 1.0
    orient_seeds = [
        (e1, l1, e2, l2),
        (-e1, l1, e2, l2),
        (e1, l1, -e2, l2),
        (-e1, l1, -e2, l2),
        (e2, l2, e1, l1),
        (-e2, l2, e1, l1),
        (e2, l2, -e1, l1),
        (-e2, l2, -e1, l1),
    ]
    for uc, lc, ur, lr in orient_seeds:
        hand = 1.0 if float(uc[0] * ur[1] - uc[1] * ur[0]) >= 0.0 else -1.0
        ang_c0 = float(np.arctan2(uc[1], uc[0]))
        pc0 = max(lc / 7.8, 2.5)
        pr0 = max(lr / 6.8, 2.5)
        for deg_s in (-16.0, -8.0, 0.0, 8.0, 16.0):
            sk = float(np.deg2rad(deg_s))
            for sc in (0.94, 1.0, 1.07):
                c_val, _ = eval_para(z_coarse, cx0, cy0, pc0 * sc, pr0 * sc, ang_c0, sk, hand)
                if c_val > best_coh:
                    best_coh = c_val
                    best_p = [cx0, cy0, pc0 * sc, pr0 * sc, ang_c0, sk]
                    best_hand = hand

    cx_b, cy_b, pc_b, pr_b, ang_b, sk_b = best_p
    for deg_a in (-8.0, -4.0, 0.0, 4.0, 8.0):
        ang = ang_b + float(np.deg2rad(deg_a))
        for deg_s in (-16.0, -8.0, 0.0, 8.0, 16.0):
            sk = float(np.clip(sk_b + np.deg2rad(deg_s * 0.5), -0.40, 0.40))
            for sc in (0.93, 1.0, 1.08):
                for sr in (0.90, 1.0, 1.10):
                    pc = pc_b * sc
                    pr = pr_b * sr
                    if pr / max(pc, 1e-3) < 0.72 or pr / max(pc, 1e-3) > 1.32:
                        continue
                    _, _, vcx, vcy, vrx, vry = para_vectors(cx_b, cy_b, pc, pr, ang, sk, best_hand)
                    for dr in (-0.8, 0.0, 0.8):
                        for dc in (-0.6, 0.0, 0.6):
                            cand = [cx_b + dr * vrx + dc * vcx, cy_b + dr * vry + dc * vcy, pc, pr, ang, sk]
                            c_val, _ = eval_para(z_coarse, *cand, best_hand)
                            if c_val > best_coh:
                                best_coh = c_val
                                best_p = cand

    p = list(best_p)
    for z_use, steps in (
        (z_coarse, (1.5, 0.6) if is_oled else (3.0, 1.2)),
        (z_row_maps, (0.6, 0.25, 0.1) if is_oled else (1.2, 0.45, 0.15)),
    ):
        best_coh, _ = eval_para(z_use, *p, best_hand)
        for step in steps:
            deltas = (
                step,
                step,
                step / 4.5,
                step / 4.0,
                float(np.deg2rad(step * 0.9)),
                float(np.deg2rad(step * 1.1)),
            )
            for _ in range(4):
                improved = False
                for idx in range(6):
                    d = deltas[idx]
                    for sgn in (-1.0, 1.0):
                        cand = list(p)
                        cand[idx] += sgn * d
                        if cand[2] < 2.0 or cand[3] < 2.0:
                            continue
                        ratio = cand[3] / max(cand[2], 1e-3)
                        if ratio < 0.72 or ratio > 1.32:
                            continue
                        cand[5] = float(np.clip(cand[5], -0.40, 0.40))
                        c_val, _ = eval_para(z_use, *cand, best_hand)
                        if c_val > best_coh + 1e-4:
                            best_coh = c_val
                            p = cand
                            improved = True
                if not improved:
                    break

    ox, oy, vcx, vcy, vrx, vry = para_vectors(*p, best_hand)
    quad0 = np.array(
        [
            [ox, oy],
            [ox + 7.0 * vcx, oy + 7.0 * vcy],
            [ox + 7.0 * vcx + 6.0 * vrx, oy + 7.0 * vcy + 6.0 * vry],
            [ox + 6.0 * vrx, oy + 6.0 * vry],
        ],
        dtype=np.float32,
    )
    quad = quad0.copy()
    max_dev = min(1.8, 0.14 * 0.5 * (p[2] + p[3]))
    q_coh, _, _, _ = eval_quad(z_row_maps, quad)
    for step in ((0.4, 0.15) if is_oled else (0.7, 0.25)):
        for _ in range(3):
            improved = False
            for ci in range(4):
                for ax in range(2):
                    for sgn in (-1.0, 1.0):
                        cand_q = quad.copy()
                        cand_q[ci, ax] += sgn * step
                        if float(np.linalg.norm(cand_q[ci] - quad0[ci])) > max_dev:
                            continue
                        c_val, _, _, _ = eval_quad(z_row_maps, cand_q)
                        if c_val > q_coh + 1e-4:
                            q_coh = c_val
                            quad = cand_q
                            improved = True
            if not improved:
                break

    q_coh, centers, H, s_best = eval_quad(z_row_maps, quad)
    phi0 = float(np.angle(np.sum(s_best)))
    return centers.astype(np.float32), quad, H, phi0, q_coh


def _snap_centers_high_energy_core(z_map, centers, phi0):
    _, H_img, W_img = z_map.shape
    pitch_c = float(np.median(np.linalg.norm(centers[:, 1:] - centers[:, :-1], axis=2)))
    pitch_r = float(np.median(np.linalg.norm(centers[1:, :] - centers[:-1, :], axis=2)))
    pitch = max(2.0, 0.5 * (pitch_c + pitch_r))
    rad = max(2, int(round(0.28 * pitch)))
    snapped = centers.copy()
    for r in range(7):
        for c in range(8):
            phi_rc = float(phi0) + 2.0 * np.pi * (8.0 * r + c) / 56.0
            pm = np.maximum(np.real(z_map[r] * np.exp(-1j * phi_rc)), 0.0)
            cx0, cy0 = float(centers[r, c, 0]), float(centers[r, c, 1])
            ix0, iy0 = int(round(cx0)), int(round(cy0))
            if not (0 <= ix0 < W_img and 0 <= iy0 < H_img):
                continue
            x0, x1 = max(0, ix0 - rad), min(W_img, ix0 + rad + 1)
            y0, y1 = max(0, iy0 - rad), min(H_img, iy0 + rad + 1)
            patch = pm[y0:y1, x0:x1]
            if patch.size == 0:
                continue
            pmax = float(patch.max())
            if pmax <= 1e-4:
                continue
            w_core = np.maximum(patch - 0.72 * pmax, 0.0) ** 2
            w_sum = float(w_core.sum())
            if w_sum <= 1e-6:
                continue
            yy, xx = np.mgrid[y0:y1, x0:x1]
            cx_core = float((xx * w_core).sum() / w_sum)
            cy_core = float((yy * w_core).sum() / w_sum)
            cand_x = 0.25 * cx0 + 0.75 * cx_core
            cand_y = 0.25 * cy0 + 0.75 * cy_core
            icx = int(np.clip(round(cand_x), 0, W_img - 1))
            icy = int(np.clip(round(cand_y), 0, H_img - 1))
            if float(pm[icy, icx]) >= float(pm[iy0, ix0]):
                snapped[r, c, 0] = cand_x
                snapped[r, c, 1] = cand_y
    return snapped


def solve_grid_lockin(frames_rgb, fps, is_oled=False):
    f32 = frames_rgb.astype(np.float32)
    N, H_img, W_img, _ = f32.shape
    trim = min(24, N // 10) if N >= 160 else 0
    f32_ss = f32[trim:N - trim] if trim > 0 else f32
    M = len(f32_ss)

    med = np.median(f32_ss, axis=0)
    d = f32_ss - med[None, :, :, :]

    t = np.arange(M, dtype=np.float32) / float(fps)
    omega = 2.0 * np.pi / WALK_PERIOD_SEC
    cos_w = np.cos(omega * t)[:, None, None, None]
    sin_w = np.sin(omega * t)[:, None, None, None]
    re_c = (d * cos_w).mean(axis=0)
    im_c = -(d * sin_w).mean(axis=0)
    z_rgb = (re_c - 1j * im_c).astype(np.complex64)

    z_norm = np.zeros_like(z_rgb)
    for ch in range(3):
        mag_ch = np.abs(z_rgb[:, :, ch])
        sc = max(float(np.percentile(mag_ch, 99.5)), 1e-3)
        zn = z_rgb[:, :, ch] / sc
        abs_zn = np.abs(zn)
        z_norm[:, :, ch] = zn / np.maximum(abs_zn / 2.0, 1.0)

    mag_eq = np.minimum(np.sqrt(np.sum(np.abs(z_norm) ** 2, axis=2)), 1.5)

    mx = np.max(f32_ss, axis=0)
    act_rgb = np.maximum(mx - med, 0.0)
    act_norm = np.zeros_like(act_rgb)
    for ch in range(3):
        ac_sc = max(float(np.percentile(act_rgb[:, :, ch], 99.5)), 1e-3)
        act_norm[:, :, ch] = np.minimum(act_rgb[:, :, ch] / ac_sc, 2.0)
    act_eq = np.minimum(np.sqrt(np.sum(act_norm ** 2, axis=2)), 1.5)

    score = mag_eq * np.sqrt(np.maximum(act_eq, 0.0))

    z_row_maps = np.zeros((7, H_img, W_img), dtype=np.complex64)
    for r in range(7):
        wr, wg, wb = ROW_OPPONENT_WEIGHTS[r]
        z_row_maps[r] = wr * z_norm[:, :, 0] + wg * z_norm[:, :, 1] + wb * z_norm[:, :, 2]

    if is_oled:
        z_fit = z_row_maps - 0.85 * _blur_complex_maps(z_row_maps, 14.0)
        z_spot = _blur_complex_maps(z_row_maps, 0.7) - 0.90 * _blur_complex_maps(z_row_maps, 5.5)
        e_spot = np.max(np.abs(z_spot), axis=0)
        e_pk = max(float(np.percentile(e_spot, 99.8)), 1e-6)
        high_e = (np.maximum(e_spot / e_pk - 0.35, 0.0) ** 2.5).astype(np.float32)
        score_hp = np.maximum(score - 0.85 * cv2.GaussianBlur(score.astype(np.float32), (0, 0), 14.0), 0.0)
        cand_specs = [
            (score, 0.20),
            (score, 0.48),
            (score_hp, 0.30),
            (high_e, 0.15),
            (high_e, 0.35),
        ]
    else:
        z_fit = z_row_maps
        z_spot = z_row_maps
        cand_specs = [(score, 0.20)]

    k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    c_sz = max(11, min(H_img, W_img) // 7)
    if c_sz % 2 == 0:
        c_sz += 1
    k_close_lg = cv2.getStructuringElement(cv2.MORPH_RECT, (c_sz, c_sz))
    k_close_sm = cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7))

    boxes = []
    for s_map, frac in cand_specs:
        p995 = float(np.percentile(s_map, 99.5))
        if p995 <= 1e-6:
            continue
        mask = (s_map >= p995 * frac).astype(np.uint8)
        if mask.sum() < 16:
            continue
        k_cl = k_close_sm if (is_oled and frac >= 0.30) else k_close_lg
        clean_mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open) if mask.sum() > 25 else mask
        merged = cv2.morphologyEx(clean_mask, cv2.MORPH_CLOSE, k_cl)
        num, labels, stats, _ = cv2.connectedComponentsWithStats(merged, connectivity=8)
        if num <= 1:
            continue
        best_lbl = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        closed = (labels == best_lbl).astype(np.uint8)
        cnts, _ = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            continue
        cnt = max(cnts, key=cv2.contourArea)
        box = cv2.boxPoints(cv2.minAreaRect(cnt))
        dup = False
        for prev in boxes:
            if float(np.mean(np.abs(prev - box))) < 3.0:
                dup = True
                break
        if not dup:
            boxes.append(box)

    if not boxes:
        raise RuntimeError("No 8.93 Hz active LED matrix found")

    best_res = None
    best_coh = -1.0
    for box in boxes:
        centers_i, quad_i, H_i, phi0_i, coh_i = _refine_grid_phase_coherent(z_fit, box, is_oled=is_oled)
        if coh_i > best_coh:
            best_coh = coh_i
            best_res = (centers_i, quad_i, H_i, phi0_i)

    centers, quad, H, phi0 = best_res
    if is_oled:
        centers = _snap_centers_high_energy_core(z_spot, centers, phi0)
    return centers, H, med, score, (quad[0], quad[1], quad[2], quad[3])


def sample_per_led_series(frames_rgb, med_rgb, centers, radius=1):
    N, H_img, W_img, _ = frames_rgb.shape
    f32 = frames_rgb.astype(np.float32) - med_rgb[None, :, :, :]
    series = np.zeros((7, 8, N), dtype=np.float32)
    for r in range(7):
        wr, wg, wb = ROW_CHANNELS[r]
        for c in range(8):
            cx, cy = int(round(centers[r, c, 0])), int(round(centers[r, c, 1]))
            x0, x1 = max(0, cx - radius), min(W_img, cx + radius + 1)
            y0, y1 = max(0, cy - radius), min(H_img, cy + radius + 1)
            rgb_t = f32[:, y0:y1, x0:x1, :].mean(axis=(1, 2))
            luma_val = np.maximum(rgb_t.mean(axis=1), 0.0)
            col_val = np.maximum(wr * rgb_t[:, 0] + wg * rgb_t[:, 1] + wb * rgb_t[:, 2], 0.0)
            series[r, c] = 0.5 * luma_val + 0.5 * col_val
    return series


def _bilinear_sample_rgb_series(f32, x, y):
    _, H_img, W_img, _ = f32.shape
    xv = float(np.clip(x, 0.0, max(float(W_img) - 1.001, 0.0)))
    yv = float(np.clip(y, 0.0, max(float(H_img) - 1.001, 0.0)))
    x0 = int(np.floor(xv))
    y0 = int(np.floor(yv))
    x1 = min(x0 + 1, W_img - 1)
    y1 = min(y0 + 1, H_img - 1)
    fx = xv - float(x0)
    fy = yv - float(y0)
    return (
        f32[:, y0, x0, :] * ((1.0 - fx) * (1.0 - fy))
        + f32[:, y0, x1, :] * (fx * (1.0 - fy))
        + f32[:, y1, x0, :] * ((1.0 - fx) * fy)
        + f32[:, y1, x1, :] * (fx * fy)
    )


def sample_per_led_series_debloomed(frames_rgb, med_rgb, H_mat, centers=None):
    N = frames_rgb.shape[0]
    f32 = frames_rgb.astype(np.float32) - med_rgb[None, :, :, :]
    series = np.zeros((7, 8, N), dtype=np.float32)

    grid_coords = []
    for r in range(7):
        for c in range(8):
            grid_coords.append([float(c), float(r)])
            for dr in (-0.5, 0.5):
                for dc in (-0.5, 0.5):
                    grid_coords.append([float(c) + dc, float(r) + dr])
    pts_in = np.array(grid_coords, dtype=np.float32).reshape(-1, 1, 2)
    pts_out = cv2.perspectiveTransform(pts_in, H_mat).reshape(7, 8, 5, 2)

    for r in range(7):
        wr, wg, wb = ROW_CHANNELS[r]
        for c in range(8):
            hx, hy = float(pts_out[r, c, 0, 0]), float(pts_out[r, c, 0, 1])
            cx, cy = (float(centers[r, c, 0]), float(centers[r, c, 1])) if centers is not None else (hx, hy)
            dx_c, dy_c = cx - hx, cy - hy
            rgb_c = _bilinear_sample_rgb_series(f32, cx, cy)
            sig_c = 0.5 * np.maximum(rgb_c.mean(axis=1), 0.0) + 0.5 * np.maximum(
                wr * rgb_c[:, 0] + wg * rgb_c[:, 1] + wb * rgb_c[:, 2], 0.0
            )
            saddle_sum = np.zeros(N, dtype=np.float32)
            for s_idx in range(1, 5):
                sx = float(pts_out[r, c, s_idx, 0]) + dx_c
                sy = float(pts_out[r, c, s_idx, 1]) + dy_c
                rgb_s = _bilinear_sample_rgb_series(f32, sx, sy)
                sig_s = 0.5 * np.maximum(rgb_s.mean(axis=1), 0.0) + 0.5 * np.maximum(
                    wr * rgb_s[:, 0] + wg * rgb_s[:, 1] + wb * rgb_s[:, 2], 0.0
                )
                saddle_sum += sig_s
            series[r, c] = np.maximum(sig_c - 0.25 * saddle_sum, 0.0)
    return series


def measure_per_led_impulse_latency(s_ref, s_oled, fps):
    results = np.full((7, 8, 5), np.nan, dtype=np.float32)
    grid_df = np.arange(-4.0, 28.01, 0.25, dtype=np.float32)
    row_ir = {}
    for r in range(7):
        row_profiles = []
        for c in range(8):
            xr = s_ref[r, c]
            xo = s_oled[r, c]
            pk_r = float(np.percentile(xr, 99.5))
            if pk_r < 5.0:
                continue
            thr = pk_r * 0.45
            peaks = []
            i = 5
            while i < len(xr) - 32:
                if xr[i] >= thr:
                    w0, w1 = max(0, i - 1), min(len(xr), i + 3)
                    seg = xr[w0:w1]
                    ts = np.arange(w0, w1, dtype=np.float32)
                    t_cent = float((ts * seg).sum() / (seg.sum() + 1e-6))
                    peaks.append(t_cent)
                    i += 20
                else:
                    i += 1
            if len(peaks) < 3:
                continue

            t_all = np.arange(len(xo), dtype=np.float32)
            acc = np.zeros_like(grid_df)
            for tp in peaks:
                acc += np.interp(tp + grid_df, t_all, xo)
            acc /= float(len(peaks))

            pre_mask = (grid_df >= -4.0) & (grid_df <= 1.0)
            base = float(np.median(acc[pre_mask]))
            noise = float(np.std(acc[pre_mask])) + 1e-6
            prof = acc - base

            phys_mask = (grid_df >= 0.5) & (grid_df <= 22.0)
            phys_idx = np.where(phys_mask)[0]
            pk_rel = phys_idx[int(np.argmax(prof[phys_idx]))]
            pk_val = float(prof[pk_rel])
            snr = pk_val / noise
            if snr < 3.5 or pk_val < 1.5:
                continue

            def find_left_cross(frac):
                tgt = pk_val * frac
                for k in range(pk_rel, 1, -1):
                    if prof[k] >= tgt > prof[k - 1]:
                        frac_step = (tgt - prof[k - 1]) / max(prof[k] - prof[k - 1], 1e-6)
                        return float(grid_df[k - 1] + frac_step * (grid_df[k] - grid_df[k - 1]))
                return np.nan

            def find_right_cross(frac):
                tgt = pk_val * frac
                for k in range(pk_rel, len(prof) - 1):
                    if prof[k] >= tgt > prof[k + 1]:
                        frac_step = (prof[k] - tgt) / max(prof[k] - prof[k + 1], 1e-6)
                        return float(grid_df[k] + frac_step * (grid_df[k + 1] - grid_df[k]))
                return np.nan

            r25 = find_left_cross(0.25) * 1000.0 / fps
            r50 = find_left_cross(0.50) * 1000.0 / fps
            pk_ms = float(grid_df[pk_rel]) * 1000.0 / fps
            f50 = find_right_cross(0.50) * 1000.0 / fps
            width = f50 - r50 if not (np.isnan(f50) or np.isnan(r50)) else np.nan
            results[r, c] = [r25, r50, pk_ms, width, snr]
            row_profiles.append(prof / max(pk_val, 1e-6))
        if row_profiles:
            row_ir[r] = (grid_df * 1000.0 / fps, np.mean(row_profiles, axis=0))
    return results, row_ir


def save_verification_visuals(ref_frames, oled_frames, c_ref, c_oled, results, out_png):
    rmax = np.max(ref_frames, axis=0)
    omax = np.max(oled_frames, axis=0)
    scale = 3
    v_ref = cv2.resize(rmax[:, :, ::-1], (rmax.shape[1] * scale, rmax.shape[0] * scale), interpolation=cv2.INTER_NEAREST)
    v_oled = cv2.resize(omax[:, :, ::-1], (omax.shape[1] * scale, omax.shape[0] * scale), interpolation=cv2.INTER_NEAREST)
    for r in range(7):
        for c in range(8):
            xr, yr = int(round(c_ref[r, c, 0] * scale)), int(round(c_ref[r, c, 1] * scale))
            xo, yo = int(round(c_oled[r, c, 0] * scale)), int(round(c_oled[r, c, 1] * scale))
            col = (0, 255, 0) if not np.isnan(results[r, c, 1]) else (0, 0, 255)
            cv2.circle(v_ref, (xr, yr), 4, col, 1)
            cv2.circle(v_oled, (xo, yo), 3, col, 1)
            if c in (0, 7) and r in (0, 6):
                lbl = f"R{r}C{c}"
                cv2.putText(v_ref, lbl, (xr + 5, yr), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
                cv2.putText(v_oled, lbl, (xo + 5, yo), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    h = max(v_ref.shape[0], v_oled.shape[0])

    def pad_h(img, th):
        if img.shape[0] == th:
            return img
        return cv2.copyMakeBorder(img, 0, th - img.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(0, 0, 0))

    combo = np.hstack([pad_h(v_oled, h), pad_h(v_ref, h)])
    cv2.putText(combo, "OLED (8.93Hz Lock-In 56-LED Grid)", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    cv2.putText(combo, "REF (Physical 56-LED Grid)", (v_oled.shape[1] + 8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)
    cv2.imwrite(str(out_png), combo)


def analyze_per_led(mp4_path, ref_roi=None, oled_roi=None, out_json=None, out_png=None, cal_path=None, debloom=True):
    cal_ref, cal_oled = load_calibrated_rois(cal_path)
    if ref_roi is None:
        ref_roi = cal_ref
    if oled_roi is None:
        oled_roi = cal_oled

    ref_f, oled_f, fps = load_roi_crop_frames(mp4_path, ref_roi, oled_roi)
    c_ref, _, med_ref, _, _ = solve_grid_lockin(ref_f, fps, is_oled=False)
    c_oled, H_oled, med_oled, _, _ = solve_grid_lockin(oled_f, fps, is_oled=True)

    s_ref = sample_per_led_series(ref_f, med_ref, c_ref, radius=2)
    if debloom:
        s_oled = sample_per_led_series_debloomed(oled_f, med_oled, H_oled, centers=c_oled)
    else:
        s_oled = sample_per_led_series(oled_f, med_oled, c_oled, radius=1)
    oled_cm = np.median(s_oled.reshape(56, -1), axis=0)[None, None, :]
    s_oled = np.maximum(s_oled - oled_cm, 0.0)
    results, _ = measure_per_led_impulse_latency(s_ref, s_oled, fps)

    all_r25, all_r50, all_pk, all_w, all_snr = [], [], [], [], []
    row_summary = {}
    per_led_r50 = []
    for r in range(7):
        r25s, r50s, pks, ws = [], [], [], []
        row_cells = []
        for c in range(8):
            r25, r50, pk, w, snr = results[r, c]
            if np.isnan(r50):
                row_cells.append(None)
            else:
                val50 = round(float(r50), 3)
                row_cells.append(val50)
                r25s.append(float(r25))
                r50s.append(float(r50))
                pks.append(float(pk))
                ws.append(float(w))
                all_r25.append(float(r25))
                all_r50.append(float(r50))
                all_pk.append(float(pk))
                all_w.append(float(w))
                all_snr.append(float(snr))
        per_led_r50.append(row_cells)
        row_summary[f"R{r}"] = {
            "valid": len(r50s),
            "r25_median_ms": round(float(np.median(r25s)), 3) if r25s else None,
            "r50_median_ms": round(float(np.median(r50s)), 3) if r50s else None,
            "peak_median_ms": round(float(np.median(pks)), 3) if pks else None,
            "fwhm_median_ms": round(float(np.nanmedian(ws)), 3) if ws else None,
        }

    locked = len(all_r50)
    med_snr = float(np.median(all_snr)) if all_snr else 0.0
    r6_cells = per_led_r50[6]
    bloom_slope_r6_ms = (
        round(float(r6_cells[7] - r6_cells[0]), 3)
        if (r6_cells[0] is not None and r6_cells[7] is not None)
        else None
    )
    bloom_ok = (bloom_slope_r6_ms is None) or (bloom_slope_r6_ms >= -8.0)
    valid_gate = bool(locked >= 40 and med_snr >= 10.0 and bloom_ok)

    report = {
        "analyzer": "per_led_g2g",
        "sampling_mode": "subpx_saddle4_debloom" if debloom else "legacy_r1",
        "video_path": str(Path(mp4_path).resolve()),
        "frames": int(len(ref_f)),
        "fps": round(float(fps), 4),
        "ref_roi": list(ref_roi),
        "oled_roi": list(oled_roi),
        "locked_leds": locked,
        "total_leds": 56,
        "median_snr_sigma": round(med_snr, 2),
        "first_photon_rise25_ms": round(float(np.median(all_r25)), 3) if all_r25 else None,
        "rise25_iqr_ms": [round(float(np.percentile(all_r25, 25)), 3), round(float(np.percentile(all_r25, 75)), 3)] if all_r25 else None,
        "mid_edge_rise50_ms": round(float(np.median(all_r50)), 3) if all_r50 else None,
        "rise50_p90_ms": round(float(np.percentile(all_r50, 90)), 3) if all_r50 else None,
        "full_frame_r0_r50_ms": row_summary["R0"]["r50_median_ms"],
        "bloom_slope_r6_ms": bloom_slope_r6_ms,
        "rise50_std_ms": round(float(np.std(all_r50)), 3) if all_r50 else None,
        "rise50_min_ms": round(float(np.min(all_r50)), 3) if all_r50 else None,
        "rise50_max_ms": round(float(np.max(all_r50)), 3) if all_r50 else None,
        "peak_ms": round(float(np.median(all_pk)), 3) if all_pk else None,
        "hold_fwhm_ms": round(float(np.nanmedian(all_w)), 3) if all_w else None,
        "valid_quality_gate": valid_gate,
        "row_summary": row_summary,
        "per_led_r50_ms": per_led_r50,
    }

    if out_png:
        save_verification_visuals(ref_f, oled_f, c_ref, c_oled, results, out_png)
        report["verify_png"] = str(Path(out_png).resolve())
    if out_json:
        Path(out_json).write_text(json.dumps(report, indent=2), encoding="utf-8")
    return report


def print_per_led_summary(report):
    print(f"=== PER-LED TIME ATTRIBUTION ({Path(report['video_path']).name}, N={report['frames']}, fps={report['fps']:.3f}) ===")
    header = "Row  | " + " ".join(f"  C{c}  " for c in range(8)) + " | RowMed(r50) RowMed(r25) Peak(ms) Width(ms) Valid"
    print(header)
    print("-" * len(header))
    for r in range(7):
        row_cells = report["per_led_r50_ms"][r]
        rs = report["row_summary"][f"R{r}"]
        vals = [f"{v:6.2f}" if v is not None else "   -- " for v in row_cells]
        m50 = f"{rs['r50_median_ms']:6.2f}" if rs["r50_median_ms"] is not None else "   -- "
        m25 = f"{rs['r25_median_ms']:6.2f}" if rs["r25_median_ms"] is not None else "   -- "
        mpk = f"{rs['peak_median_ms']:6.2f}" if rs["peak_median_ms"] is not None else "   -- "
        mw = f"{rs['fwhm_median_ms']:6.2f}" if rs["fwhm_median_ms"] is not None else "   -- "
        print(f"R{r}   | " + " ".join(vals) + f" |   {m50}      {m25}     {mpk}    {mw}   {rs['valid']}/8")

    gate_s = "PASS" if report["valid_quality_gate"] else "FAIL"
    print(
        f"PER_LED_G2G mode={report.get('sampling_mode', 'legacy_r1')} "
        f"locked={report['locked_leds']}/{report['total_leds']} "
        f"snr={report['median_snr_sigma']:.1f}s "
        f"rise25={report['first_photon_rise25_ms']}ms "
        f"rise50={report['mid_edge_rise50_ms']}ms "
        f"p90={report.get('rise50_p90_ms')}ms "
        f"r0_full={report.get('full_frame_r0_r50_ms')}ms "
        f"r6_slope={report.get('bloom_slope_r6_ms')}ms "
        f"peak={report['peak_ms']}ms "
        f"fwhm={report['hold_fwhm_ms']}ms "
        f"gate={gate_s}"
    )


def _interp_crossing_frame(trace_norm, start_idx, end_idx, level, rising=True):
    n = len(trace_norm)
    i0 = max(1, int(start_idx))
    i1 = min(n - 1, int(end_idx))
    for k in range(i0, i1 + 1):
        v0 = float(trace_norm[k - 1])
        v1 = float(trace_norm[k])
        if rising:
            if v0 < level <= v1:
                denom = v1 - v0
                frac = (level - v0) / denom if abs(denom) > 1e-9 else 0.5
                return float(k - 1) + float(np.clip(frac, 0.0, 1.0))
        else:
            if v0 > level >= v1:
                denom = v0 - v1
                frac = (v0 - level) / denom if abs(denom) > 1e-9 else 0.5
                return float(k - 1) + float(np.clip(frac, 0.0, 1.0))
    return None


def save_flash_verification_visuals(ref_f, oled_f, fps, flash_events, grid_ms, ref_stack, oled_stack, summary, out_png):
    plot_w, plot_h = 1152, 300
    plot = np.full((plot_h, plot_w, 3), 20, dtype=np.uint8)
    m_left, m_right, m_top, m_bot = 64, 24, 38, 38
    pw = plot_w - m_left - m_right
    ph = plot_h - m_top - m_bot
    t_min, t_max = float(grid_ms[0]), float(grid_ms[-1])

    def to_xy(t_val, y_val):
        px = int(round(m_left + (float(t_val) - t_min) / max(t_max - t_min, 1e-6) * pw))
        py = int(round(m_top + (1.0 - float(np.clip(y_val, -0.08, 1.15)) / 1.23 - (0.08 / 1.23)) * ph))
        return int(np.clip(px, 0, plot_w - 1)), int(np.clip(py, 0, plot_h - 1))

    for lv in (0.0, 0.25, 0.50, 0.90, 1.0):
        _, yy = to_xy(0.0, lv)
        cv2.line(plot, (m_left, yy), (plot_w - m_right, yy), (48, 48, 48), 1)
        cv2.putText(plot, f"{int(round(lv * 100))}%", (10, yy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (165, 165, 165), 1, cv2.LINE_AA)

    for tv in range(-20, 81, 10):
        if t_min <= tv <= t_max:
            xx, _ = to_xy(tv, 0.0)
            col = (85, 85, 85) if tv == 0 else (42, 42, 42)
            cv2.line(plot, (xx, m_top), (xx, plot_h - m_bot), col, 1)
            cv2.putText(plot, f"{tv}ms", (xx - 16, plot_h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (165, 165, 165), 1, cv2.LINE_AA)

    for tr in oled_stack:
        pts = np.array([to_xy(tm, yv) for tm, yv in zip(grid_ms, tr)], dtype=np.int32)
        cv2.polylines(plot, [pts], False, (40, 120, 55), 1, cv2.LINE_AA)

    if len(ref_stack) > 0:
        ref_med = np.median(ref_stack, axis=0)
        pts_r = np.array([to_xy(tm, yv) for tm, yv in zip(grid_ms, ref_med)], dtype=np.int32)
        cv2.polylines(plot, [pts_r], False, (255, 220, 0), 2, cv2.LINE_AA)

    if len(oled_stack) > 0:
        oled_med = np.median(oled_stack, axis=0)
        pts_o = np.array([to_xy(tm, yv) for tm, yv in zip(grid_ms, oled_med)], dtype=np.int32)
        cv2.polylines(plot, [pts_o], False, (0, 240, 255), 2, cv2.LINE_AA)

    r50 = summary.get("rise50_median_ms")
    if r50 is not None:
        x50, y50 = to_xy(r50, 0.50)
        cv2.circle(plot, (x50, y50), 5, (0, 80, 255), -1)

    title = (
        f"DARK -> FULL WHITE FLASH ({summary.get('valid_flashes', 0)} flashes @ {fps:.1f}fps) | "
        f"r25={summary.get('rise25_median_ms')}ms  r50={summary.get('rise50_median_ms')}ms  "
        f"r90={summary.get('rise90_median_ms')}ms  IQR={summary.get('rise50_iqr_ms')}ms"
    )
    cv2.putText(plot, title, (14, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (240, 240, 240), 1, cv2.LINE_AA)

    offsets = list(range(-1, 11))
    tile_w, tile_h = 96, 96
    strip_h = tile_h * 2 + 36
    strip = np.full((strip_h, plot_w, 3), 16, dtype=np.uint8)
    if flash_events:
        mid_ev = flash_events[len(flash_events) // 2]
        tp = float(mid_ev["ref_t50_frame"])
        f0 = int(round(tp))
        for ci, df in enumerate(offsets):
            fi = int(np.clip(f0 + df, 0, len(ref_f) - 1))
            dt_ms = (fi - tp) * 1000.0 / fps
            x0 = ci * tile_w
            r_tile = cv2.resize(ref_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
            o_tile = cv2.resize(oled_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
            strip[28:28 + tile_h, x0:x0 + tile_w] = r_tile
            strip[28 + tile_h:28 + 2 * tile_h, x0:x0 + tile_w] = o_tile
            cv2.putText(strip, f"{dt_ms:+.1f}ms", (x0 + 8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(strip, "REF", (6, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 220, 0), 1, cv2.LINE_AA)
        cv2.putText(strip, "OLED", (6, 46 + tile_h), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 240, 255), 1, cv2.LINE_AA)

    combo = np.vstack([plot, strip])
    cv2.imwrite(str(out_png), combo)


def analyze_dark_to_white_flash(mp4_path, ref_roi=None, oled_roi=None, out_json=None, out_png=None, cal_path=None):
    cal_ref, cal_oled = load_calibrated_rois(cal_path)
    if ref_roi is None:
        ref_roi = cal_ref
    if oled_roi is None:
        oled_roi = cal_oled

    ref_f, oled_f, fps = load_roi_crop_frames(mp4_path, ref_roi, oled_roi)
    n_frames = len(ref_f)
    if n_frames < 30:
        raise RuntimeError(f"Too few frames ({n_frames}) for flash analysis: {mp4_path}")

    ref_lin = (ref_f.astype(np.float32) / 255.0) ** 2.2
    oled_lin = (oled_f.astype(np.float32) / 255.0) ** 2.2

    ref_swing = (np.percentile(ref_lin, 95, axis=0) - np.percentile(ref_lin, 15, axis=0)).mean(axis=2)
    oled_swing = (np.percentile(oled_lin, 95, axis=0) - np.percentile(oled_lin, 15, axis=0)).mean(axis=2)

    ref_thr = max(float(np.percentile(ref_swing, 60)), float(ref_swing.max()) * 0.20, 1e-4)
    oled_thr = max(float(np.percentile(oled_swing, 60)), float(oled_swing.max()) * 0.20, 1e-4)
    ref_mask = ref_swing >= ref_thr
    oled_mask = oled_swing >= oled_thr
    if not np.any(ref_mask):
        ref_mask = np.ones(ref_swing.shape, dtype=bool)
    if not np.any(oled_mask):
        oled_mask = np.ones(oled_swing.shape, dtype=bool)

    ref_trace = ref_lin[:, ref_mask, :].mean(axis=(1, 2))
    oled_trace = oled_lin[:, oled_mask, :].mean(axis=(1, 2))

    ys_act = np.where(oled_mask.any(axis=1))[0]
    if len(ys_act) >= 6:
        ya, yb = int(ys_act.min()), int(ys_act.max()) + 1
    else:
        ya, yb = 0, oled_lin.shape[1]
    span = max(3, yb - ya)
    y_t1 = ya + span // 3
    y_t2 = ya + (2 * span) // 3
    top_mask = np.zeros_like(oled_mask)
    mid_mask = np.zeros_like(oled_mask)
    bot_mask = np.zeros_like(oled_mask)
    top_mask[ya:y_t1, :] = oled_mask[ya:y_t1, :]
    mid_mask[y_t1:y_t2, :] = oled_mask[y_t1:y_t2, :]
    bot_mask[y_t2:yb, :] = oled_mask[y_t2:yb, :]
    oled_top = oled_lin[:, top_mask, :].mean(axis=(1, 2)) if np.any(top_mask) else oled_trace
    oled_mid = oled_lin[:, mid_mask, :].mean(axis=(1, 2)) if np.any(mid_mask) else oled_trace
    oled_bot = oled_lin[:, bot_mask, :].mean(axis=(1, 2)) if np.any(bot_mask) else oled_trace

    r_low = float(np.percentile(ref_trace, 20))
    r_high = float(np.percentile(ref_trace, 90))
    r_amp = r_high - r_low
    if r_amp < 0.01:
        raise RuntimeError(f"No dark-to-white flash modulation detected on REF (swing={r_amp:.5f})")
    r_norm = (ref_trace - r_low) / r_amp

    pre_win = max(6, int(round(0.080 * fps)))
    hold_win = max(6, int(round(0.040 * fps)))
    search_win = max(12, int(round(0.140 * fps)))
    refrac = max(15, int(round(0.180 * fps)))

    cand_rising = []
    idx = pre_win + 2
    while idx < n_frames - search_win - 4:
        if r_norm[idx - 1] < 0.50 <= r_norm[idx]:
            pre_med = float(np.median(r_norm[idx - pre_win:idx - 1]))
            post_med = float(np.median(r_norm[idx + 1:min(n_frames, idx + 1 + hold_win)]))
            if pre_med < 0.20 and post_med > 0.72:
                cand_rising.append(idx)
                idx += refrac
                continue
        idx += 1

    grid_ms = np.arange(-20.0, 80.5, 0.5, dtype=np.float32)
    t_frames = np.arange(n_frames, dtype=np.float32)
    ref_stack = []
    oled_stack = []
    flash_events = []
    r10_list, r25_list, r50_list, r90_list, r90_from_r50_list = [], [], [], [], []
    top50_list, mid50_list, bot50_list, snr_list = [], [], [], []

    for ci in cand_rising:
        w0 = max(0, ci - pre_win)
        w1 = min(n_frames, ci + search_win)
        r_base = float(np.median(ref_trace[w0:max(w0 + 2, ci - 2)]))
        r_lit = float(np.percentile(ref_trace[ci:min(n_frames, ci + hold_win + 6)], 85))
        if r_lit - r_base < 0.35 * r_amp:
            continue
        rn_loc = (ref_trace - r_base) / max(r_lit - r_base, 1e-6)
        tr10 = _interp_crossing_frame(rn_loc, ci - 3, ci + 3, 0.10, rising=True)
        tr25 = _interp_crossing_frame(rn_loc, ci - 3, ci + 3, 0.25, rising=True)
        tr50 = _interp_crossing_frame(rn_loc, ci - 3, ci + 3, 0.50, rising=True)
        tr90 = _interp_crossing_frame(rn_loc, ci - 3, ci + 4, 0.90, rising=True)
        if tr50 is None or tr25 is None:
            continue

        o_pre = oled_trace[w0:max(w0 + 3, ci - 1)]
        o_base = float(np.median(o_pre))
        o_noise = float(np.std(o_pre)) + 1e-6
        lit_start = min(n_frames - 2, ci + max(4, int(round(0.025 * fps))))
        lit_end = min(n_frames, ci + max(hold_win + 10, int(round(0.180 * fps))))
        if lit_end <= lit_start + 2:
            continue
        o_lit = float(np.percentile(oled_trace[lit_start:lit_end], 85))
        o_amp = o_lit - o_base
        snr = o_amp / o_noise
        if o_amp < 0.003 or snr < 5.0:
            continue

        on_loc = (oled_trace - o_base) / o_amp
        to10 = _interp_crossing_frame(on_loc, ci - 1, w1 - 1, 0.10, rising=True)
        to25 = _interp_crossing_frame(on_loc, ci - 1, w1 - 1, 0.25, rising=True)
        to50 = _interp_crossing_frame(on_loc, ci - 1, w1 - 1, 0.50, rising=True)
        to90 = _interp_crossing_frame(on_loc, ci - 1, w1 - 1, 0.90, rising=True)
        if to50 is None or to25 is None:
            continue

        d25 = (to25 - tr25) * 1000.0 / fps
        d50 = (to50 - tr50) * 1000.0 / fps
        if not (1.0 <= d50 <= 120.0):
            continue
        d10 = ((to10 - tr10) * 1000.0 / fps) if (to10 is not None and tr10 is not None) else None
        d90 = ((to90 - tr90) * 1000.0 / fps) if (to90 is not None and tr90 is not None) else None
        d90_from_50 = ((to90 - tr50) * 1000.0 / fps) if (to90 is not None) else None

        def _zone_d50(z_trace):
            zb = float(np.median(z_trace[w0:max(w0 + 3, ci - 1)]))
            zl = float(np.percentile(z_trace[lit_start:lit_end], 85))
            if zl - zb < 0.002:
                return None
            zn = (z_trace - zb) / (zl - zb)
            tz = _interp_crossing_frame(zn, ci - 1, w1 - 1, 0.50, rising=True)
            return ((tz - tr50) * 1000.0 / fps) if (tz is not None and 1.0 <= (tz - tr50) * 1000.0 / fps <= 120.0) else None

        dt_top = _zone_d50(oled_top)
        dt_mid = _zone_d50(oled_mid)
        dt_bot = _zone_d50(oled_bot)

        r25_list.append(float(d25))
        r50_list.append(float(d50))
        snr_list.append(float(snr))
        if d10 is not None:
            r10_list.append(float(d10))
        if d90 is not None:
            r90_list.append(float(d90))
        if d90_from_50 is not None:
            r90_from_r50_list.append(float(d90_from_50))
        if dt_top is not None:
            top50_list.append(float(dt_top))
        if dt_mid is not None:
            mid50_list.append(float(dt_mid))
        if dt_bot is not None:
            bot50_list.append(float(dt_bot))

        q_frames = tr50 + (grid_ms * float(fps) / 1000.0)
        ref_stack.append(np.interp(q_frames, t_frames, rn_loc))
        oled_stack.append(np.interp(q_frames, t_frames, on_loc))

        flash_events.append({
            "flash_idx": len(flash_events) + 1,
            "ref_t50_frame": round(float(tr50), 3),
            "ref_t50_sec": round(float(tr50 / fps), 4),
            "rise10_ms": round(float(d10), 3) if d10 is not None else None,
            "rise25_ms": round(float(d25), 3),
            "rise50_ms": round(float(d50), 3),
            "rise90_ms": round(float(d90), 3) if d90 is not None else None,
            "full_white_90_from_ref50_ms": round(float(d90_from_50), 3) if d90_from_50 is not None else None,
            "top_third_r50_ms": round(float(dt_top), 3) if dt_top is not None else None,
            "mid_third_r50_ms": round(float(dt_mid), 3) if dt_mid is not None else None,
            "bot_third_r50_ms": round(float(dt_bot), 3) if dt_bot is not None else None,
            "snr_sigma": round(float(snr), 2),
        })

    cand_falling = []
    idx = pre_win + 2
    while idx < n_frames - search_win - 4:
        if r_norm[idx - 1] > 0.50 >= r_norm[idx]:
            pre_med = float(np.median(r_norm[idx - hold_win:idx - 1]))
            post_med = float(np.median(r_norm[idx + 2:min(n_frames, idx + pre_win)]))
            if pre_med > 0.72 and post_med < 0.20:
                cand_falling.append(idx)
                idx += refrac
                continue
        idx += 1

    fall50_list = []
    for ci in cand_falling:
        w0 = max(0, ci - hold_win)
        w1 = min(n_frames, ci + search_win)
        r_lit = float(np.median(ref_trace[w0:max(w0 + 2, ci - 1)]))
        r_base = float(np.median(ref_trace[min(n_frames - 3, ci + 3):w1]))
        if r_lit - r_base < 0.35 * r_amp:
            continue
        rn_loc = (ref_trace - r_base) / max(r_lit - r_base, 1e-6)
        tf_ref = _interp_crossing_frame(rn_loc, ci - 3, ci + 3, 0.50, rising=False)
        o_lit = float(np.percentile(oled_trace[w0:max(w0 + 3, ci - 1)], 85))
        o_base = float(np.median(oled_trace[min(n_frames - 3, ci + max(6, int(round(0.050 * fps)))):w1]))
        if tf_ref is None or o_lit - o_base < 0.003:
            continue
        on_loc = (oled_trace - o_base) / (o_lit - o_base)
        tf_oled = _interp_crossing_frame(on_loc, ci - 1, w1 - 1, 0.50, rising=False)
        if tf_oled is not None:
            df50 = (tf_oled - tf_ref) * 1000.0 / fps
            if 1.0 <= df50 <= 120.0:
                fall50_list.append(float(df50))

    def _stat(vals, fn):
        return round(float(fn(vals)), 3) if vals else None

    r50_arr = np.array(r50_list, dtype=np.float64) if r50_list else np.array([], dtype=np.float64)
    iqr_50 = round(float(np.percentile(r50_arr, 75) - np.percentile(r50_arr, 25)), 3) if len(r50_arr) >= 2 else None
    med_snr = round(float(np.median(snr_list)), 2) if snr_list else 0.0
    valid_gate = bool(len(r50_list) >= 5 and med_snr >= 8.0)

    summary = {
        "mode": "dark_to_full_white_flash",
        "video_path": str(Path(mp4_path).resolve()),
        "fps": round(float(fps), 4),
        "frames": int(n_frames),
        "ref_roi": list(ref_roi),
        "oled_roi": list(oled_roi),
        "valid_flashes": len(r50_list),
        "median_snr_sigma": med_snr,
        "valid_quality_gate": valid_gate,
        "rise10_median_ms": _stat(r10_list, np.median),
        "rise25_median_ms": _stat(r25_list, np.median),
        "rise50_median_ms": _stat(r50_list, np.median),
        "rise50_mean_ms": _stat(r50_list, np.mean),
        "rise50_std_ms": _stat(r50_list, np.std),
        "rise50_iqr_ms": iqr_50,
        "rise50_p10_ms": _stat(r50_list, lambda x: np.percentile(x, 10)),
        "rise50_p90_ms": _stat(r50_list, lambda x: np.percentile(x, 90)),
        "rise50_min_ms": _stat(r50_list, np.min),
        "rise50_max_ms": _stat(r50_list, np.max),
        "rise90_median_ms": _stat(r90_list, np.median),
        "full_white_90_from_ref50_median_ms": _stat(r90_from_r50_list, np.median),
        "zones_r50_median_ms": {
            "top_third": _stat(top50_list, np.median),
            "mid_third": _stat(mid50_list, np.median),
            "bot_third": _stat(bot50_list, np.median),
        },
        "white_to_dark_fall50_median_ms": _stat(fall50_list, np.median),
        "events": flash_events,
    }

    if out_png:
        save_flash_verification_visuals(
            ref_f, oled_f, fps, flash_events, grid_ms,
            np.array(ref_stack, dtype=np.float32) if ref_stack else np.zeros((0, len(grid_ms)), dtype=np.float32),
            np.array(oled_stack, dtype=np.float32) if oled_stack else np.zeros((0, len(grid_ms)), dtype=np.float32),
            summary, out_png,
        )
        summary["verify_png"] = str(Path(out_png).resolve())
    if out_json:
        Path(out_json).write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


def print_flash_summary(summary):
    gate_s = "PASS" if summary.get("valid_quality_gate") else "FAIL"
    z = summary.get("zones_r50_median_ms", {})
    print(
        f"FLASH_DARK_TO_WHITE flashes={summary.get('valid_flashes')} "
        f"snr={summary.get('median_snr_sigma')}s "
        f"r10={summary.get('rise10_median_ms')}ms "
        f"r25={summary.get('rise25_median_ms')}ms "
        f"r50={summary.get('rise50_median_ms')}ms "
        f"(mean={summary.get('rise50_mean_ms')} std={summary.get('rise50_std_ms')} iqr={summary.get('rise50_iqr_ms')} "
        f"p10={summary.get('rise50_p10_ms')} p90={summary.get('rise50_p90_ms')}) "
        f"r90={summary.get('rise90_median_ms')}ms "
        f"zones[top={z.get('top_third')},mid={z.get('mid_third')},bot={z.get('bot_third')}]ms "
        f"fall50={summary.get('white_to_dark_fall50_median_ms')}ms "
        f"gate={gate_s}"
    )


def parse_xyxy_roi(s):
    parts = [int(v.strip()) for v in s.split(",")]
    if len(parts) != 4:
        raise ValueError(f"Expected x0,y0,x1,y1 ROI, got: {s}")
    return tuple(parts)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Per-LED 56-cell G2G time attribution analyzer (8.93 Hz lock-in)")
    parser.add_argument("mp4", help="Path to 2ms single-LED walk MP4 (-p w)")
    parser.add_argument("--cal", default=None, help="Path to bench_calibration.json (auto-loaded if present)")
    parser.add_argument("--ref-roi", default=None, help="Explicit REF x0,y0,x1,y1")
    parser.add_argument("--oled-roi", default=None, help="Explicit OLED x0,y0,x1,y1")
    parser.add_argument("--out-json", default=None, help="Output JSON report path")
    parser.add_argument("--out-png", default=None, help="Output 56-LED overlay PNG path")
    parser.add_argument("--legacy-r1", action="store_true", help="Disable sub-pixel saddle-4 bloom subtraction")
    parser.add_argument("--flash", action="store_true", help="Analyze dark-to-full-white flash clip (-p f)")
    args = parser.parse_args(argv)

    if args.flash:
        f_rep = analyze_dark_to_white_flash(
            mp4_path=args.mp4,
            ref_roi=parse_xyxy_roi(args.ref_roi) if args.ref_roi else None,
            oled_roi=parse_xyxy_roi(args.oled_roi) if args.oled_roi else None,
            out_json=args.out_json,
            out_png=args.out_png,
            cal_path=args.cal,
        )
        print_flash_summary(f_rep)
        return 0 if f_rep["valid_quality_gate"] else 2

    report = analyze_per_led(
        mp4_path=args.mp4,
        ref_roi=parse_xyxy_roi(args.ref_roi) if args.ref_roi else None,
        oled_roi=parse_xyxy_roi(args.oled_roi) if args.oled_roi else None,
        out_json=args.out_json,
        out_png=args.out_png,
        cal_path=args.cal,
        debloom=not args.legacy_r1,
    )
    print_per_led_summary(report)
    return 0 if report["valid_quality_gate"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
