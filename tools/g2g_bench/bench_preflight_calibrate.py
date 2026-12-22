import argparse
import json
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

TOOL_DIR = Path(__file__).resolve().parent
if str(TOOL_DIR) not in sys.path:
    sys.path.insert(0, str(TOOL_DIR))

import per_led_g2g as plg
import run_variant_g2g as rvg

DEFAULT_CAL_PATH = TOOL_DIR / "bench_calibration.json"
DEFAULT_OUT_DIR = TOOL_DIR / "captures"
DEFAULT_SCORECARD = DEFAULT_OUT_DIR / "audit_g2g_scorecard.jsonl"

BRIGHTNESS_STEPS = ["3", "5", "7", "10"]
ISO_STEPS = [150, 250, 400, 600]


def load_cal(cal_path=DEFAULT_CAL_PATH):
    p = Path(cal_path)
    if p.exists():
        return json.loads(p.read_text(encoding="utf-8"))
    return {
        "calibrated_at": datetime.now().strftime("%Y-%m-%d"),
        "camera_device": os.environ.get("PIXEL_ADB_SERIAL", ""),
        "focus_diopters": 2.7,
        "exposure_us": 1000,
        "iso": 250,
        "awb_mode": "DAYLIGHT_LOCKED",
        "esp_pattern": "w",
        "esp_brightness": "5",
        "analyzer": "per_led_g2g.py",
        "verified_rois_1080p": {
            "eye_r": [290, 640, 455, 795],
            "ref": [1220, 485, 1380, 610],
        },
    }


def save_cal(cal, cal_path=DEFAULT_CAL_PATH):
    cal["calibrated_at"] = datetime.now().strftime("%Y-%m-%dT%H:%M:%S")
    Path(cal_path).write_text(json.dumps(cal, indent=2), encoding="utf-8")


def read_g3_runner_fingerprint(adb_path, g3_serial):
    cmd = (
        "set -- $(pidof lightbridge_dev_runner open_ofdm_view glassline_runner 2>/dev/null); pid=${1:-0}; "
        "echo PID=$pid; "
        "exe_path=/data/local/tmp/lightbridge_dev/lightbridge_dev_runner; "
        "if [ \"$pid\" != \"0\" ] && [ -r \"/proc/$pid/cmdline\" ]; then "
        "  echo CMD=$(tr '\\0' ' ' < \"/proc/$pid/cmdline\"); "
        "  rp=$(readlink \"/proc/$pid/exe\" 2>/dev/null); "
        "  if [ -n \"$rp\" ] && [ -r \"$rp\" ]; then exe_path=\"$rp\"; fi; "
        "fi; "
        "set -- $(md5sum \"$exe_path\" 2>/dev/null); "
        "echo MD5=${1:-none}; "
        "gfx=$(cat /data/local/tmp/fb_gfx0_cleared 2>/dev/null || echo missing); "
        "if [ \"$gfx\" = \"missing\" ] && { [ -e /data/tinkerglass/run/display/gui_hidden ] || [ -e /data/tinkerglass/run/display/gui_hide ]; }; then "
        "  gfx=2; "
        "fi; "
        "echo GFX0=$gfx; "
        "dp=$(cat /proc/display/plane 2>/dev/null); "
        "echo P4_EN=$(printf '%s\\n' \"$dp\" | grep -A 3 'plane 4 - video' | grep -c 'actually enabled'); "
        "echo P6_EN=$(printf '%s\\n' \"$dp\" | grep -A 3 'plane 6 - gfx1' | grep -c 'actually enabled')"
    )
    rc, out, err = rvg.run_g3_shell(adb_path, g3_serial, cmd, timeout=45)
    info = {
        "adb_rc": rc,
        "pid": 0,
        "runner_md5": None,
        "gfx0_cleared": None,
        "gfx0_cleared_count": 0,
        "plane4_enabled": False,
        "plane6_enabled": False,
        "cmdline": "",
    }
    if rc != 0:
        info["error"] = err or out
        return info
    for line in out.splitlines():
        if line.startswith("PID="):
            try:
                info["pid"] = int(line.split("=", 1)[1].strip())
            except ValueError:
                pass
        elif line.startswith("MD5="):
            info["runner_md5"] = line.split("=", 1)[1].strip()
        elif line.startswith("GFX0="):
            val = line.split("=", 1)[1].strip()
            info["gfx0_cleared"] = val
            try:
                info["gfx0_cleared_count"] = int(val)
            except ValueError:
                info["gfx0_cleared_count"] = 0
        elif line.startswith("P4_EN="):
            info["plane4_enabled"] = line.split("=", 1)[1].strip() == "1"
        elif line.startswith("P6_EN="):
            info["plane6_enabled"] = line.split("=", 1)[1].strip() == "1"
        elif line.startswith("CMD="):
            info["cmdline"] = line.split("=", 1)[1].strip()
    return info


def validate_g3_hdzero_live(adb_path, g3_serial, min_gfx0_cleared=2):
    g3_fp = read_g3_runner_fingerprint(adb_path, g3_serial)
    reasons = []
    if g3_fp.get("adb_rc", -1) != 0:
        reasons.append(f"g3_adb_unreachable({g3_fp.get('error', 'rc!=0')})")
    if g3_fp.get("pid", 0) <= 0:
        reasons.append("hdzero_runner_not_running(pid=0)")
    if g3_fp.get("gfx0_cleared_count", 0) < min_gfx0_cleared:
        reasons.append(
            f"dji_blue_bg_gfx0_not_cleared(fb_gfx0_cleared={g3_fp.get('gfx0_cleared')},need>={min_gfx0_cleared})"
        )
    if not g3_fp.get("plane4_enabled", False):
        reasons.append("plane4_video_disabled")

    g3_fps_est = None
    if not reasons:
        try:
            g3_fps_est = rvg.check_g3_live_stream(adb_path, g3_serial)
        except RuntimeError as exc:
            fc_now, raw_now = rvg.read_plane4_frame_cnt(adb_path, g3_serial)
            if fc_now is not None and fc_now >= 1 and "actually enabled" in raw_now and g3_fp.get("pid", 0) > 0:
                g3_fps_est = 0
                print(f"[AUDIT][G3] plane 4 PINNED FRONT-RACE LIVE (frame cnt={fc_now}, runner_pid={g3_fp['pid']})")
            else:
                reasons.append(f"plane4_not_live({exc})")

    if reasons:
        raise RuntimeError(
            "AUDIT_REJECTED: HDZERO_NOT_RUNNING_OR_DJI_BLUE_BG: " + "; ".join(reasons)
        )
    return g3_fp, g3_fps_est


def detect_dji_blue_standby_bg(
    oled_frames,
    max_blue_bg_frac=0.22,
    max_blue_of_lit_frac=0.72,
    max_hard_blue_bg_frac=0.32,
):
    of32 = oled_frames.astype(np.float32)
    med = np.median(of32, axis=0)
    r = med[:, :, 0]
    g = med[:, :, 1]
    b = med[:, :, 2]
    lit_mask = med.max(axis=2) >= 35.0
    blue_mask = (b >= 50.0) & ((b - r) >= 25.0) & (r <= b * 0.50) & (b >= g * 0.85)
    lit_frac = float(np.mean(lit_mask))
    blue_bg_frac = float(np.mean(blue_mask))
    lit_count = int(np.sum(lit_mask))
    blue_of_lit_frac = float(np.sum(blue_mask) / max(lit_count, 1))
    mean_b_minus_r = float(np.mean(b - r))
    b_over_r = float(np.mean(b) / max(float(np.mean(r)), 0.5))
    detected = bool(
        (blue_bg_frac >= max_blue_bg_frac and blue_of_lit_frac >= max_blue_of_lit_frac and b_over_r >= 3.5)
        or (blue_bg_frac >= max_hard_blue_bg_frac and b_over_r >= 3.5)
        or (lit_frac >= 0.20 and mean_b_minus_r >= 35.0 and b_over_r >= 4.0)
    )
    return {
        "detected": detected,
        "lit_frac": round(lit_frac, 4),
        "blue_bg_frac": round(blue_bg_frac, 4),
        "blue_of_lit_frac": round(blue_of_lit_frac, 4),
        "mean_b_minus_r": round(mean_b_minus_r, 2),
        "b_over_r": round(b_over_r, 2),
    }


def check_mp4_oled_dji_blue_bg(mp4_path, oled_roi, max_frames=90):
    cap = cv2.VideoCapture(str(mp4_path))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open MP4 for blue-bg check: {mp4_path}")
    x0, y0, x1, y1 = [int(v) for v in oled_roi]
    frames = []
    idx = 0
    while len(frames) < max_frames:
        ok, fr = cap.read()
        if not ok:
            break
        if idx % 2 == 0:
            crop = fr[y0:y1, x0:x1]
            if crop.size > 0:
                frames.append(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))
        idx += 1
    cap.release()
    if not frames:
        return {"detected": False, "lit_frac": 0.0, "blue_bg_frac": 0.0, "blue_of_lit_frac": 0.0, "mean_b_minus_r": 0.0, "b_over_r": 1.0}
    return detect_dji_blue_standby_bg(np.stack(frames, axis=0))


def discover_active_rois_from_mp4(
    mp4_path,
    existing_ref=None,
    existing_oled=None,
    existing_comp=None,
    pad=24,
    sample_step=2,
):
    cap = cv2.VideoCapture(str(mp4_path))
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open probe MP4: {mp4_path}")
    frames = []
    idx = 0
    while True:
        ok, fr = cap.read()
        if not ok:
            break
        if idx % sample_step == 0:
            frames.append(fr)
        idx += 1
    cap.release()
    if len(frames) < 20:
        raise RuntimeError(f"Probe MP4 too short ({len(frames)} sampled frames)")

    arr = np.stack(frames, axis=0)
    H, W = arr.shape[1], arr.shape[2]
    mx = arr.max(axis=0).astype(np.int16)
    mn = arr.min(axis=0).astype(np.int16)
    diff = (mx - mn).max(axis=2).astype(np.uint8)

    windows = [
        (0, 0, int(0.36 * W), H),
        (int(0.32 * W), 0, int(0.68 * W), H),
        (int(0.64 * W), 0, W, H),
        (0, 0, int(0.50 * W), H),
        (int(0.15 * W), 0, int(0.65 * W), H),
        (int(0.25 * W), 0, int(0.75 * W), H),
        (int(0.35 * W), 0, int(0.85 * W), H),
        (int(0.50 * W), 0, W, H),
    ]
    for prior in (existing_oled, existing_ref, existing_comp):
        if prior is not None and len(prior) == 4:
            px0, py0, px1, py1 = [int(v) for v in prior]
            windows.append((
                max(0, px0 - 200),
                max(0, py0 - 160),
                min(W, px1 + 200),
                min(H, py1 + 160),
            ))

    raw_cands = []
    k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (25, 25))
    for x_lo, y_lo, x_hi, y_hi in windows:
        if x_hi - x_lo < 60 or y_hi - y_lo < 60:
            continue
        sub = diff[y_lo:y_hi, x_lo:x_hi]
        nz = sub[sub >= 14]
        if nz.size < 120:
            continue
        p995 = float(np.percentile(nz, 95.0))
        if p995 < 16.0:
            continue
        thr = max(15.0, p995 * 0.35)
        mask = (sub >= thr).astype(np.uint8) * 255
        if p995 >= 75.0:
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        win_w = x_hi - x_lo
        win_h = y_hi - y_lo
        for c in cnts:
            x, y, w, h = cv2.boundingRect(c)
            if x_lo > 0 and x <= 2:
                continue
            if x_hi < W and (x + w) >= win_w - 2:
                continue
            if y_lo > 0 and y <= 2:
                continue
            if y_hi < H and (y + h) >= win_h - 2:
                continue
            area = w * h
            aspect = float(w) / max(float(h), 1.0)
            if 35 <= w <= 360 and 35 <= h <= 360 and 0.45 <= aspect <= 2.2 and area >= 1600:
                score = float(sub[y:y + h, x:x + w].mean()) * float(np.sqrt(float(area)))
                raw_cands.append((score, x_lo + x, y_lo + y, x_lo + x + w, y_lo + y + h, p995))

    def _box_iou(a, b):
        ix0 = max(a[0], b[0])
        iy0 = max(a[1], b[1])
        ix1 = min(a[2], b[2])
        iy1 = min(a[3], b[3])
        inter = max(0, ix1 - ix0) * max(0, iy1 - iy0)
        if inter <= 0:
            return 0.0
        area_a = max(1, (a[2] - a[0]) * (a[3] - a[1]))
        area_b = max(1, (b[2] - b[0]) * (b[3] - b[1]))
        return float(inter) / float(area_a + area_b - inter)

    raw_cands.sort(key=lambda t: t[0], reverse=True)
    kept = []
    for cand in raw_cands:
        _, bx0, by0, bx1, by1, _ = cand
        cx = 0.5 * (bx0 + bx1)
        cy = 0.5 * (by0 + by1)
        bw = bx1 - bx0
        bh = by1 - by0
        dup = False
        for kc in kept:
            _, kx0, ky0, kx1, ky1, _ = kc
            if _box_iou((bx0, by0, bx1, by1), (kx0, ky0, kx1, ky1)) >= 0.25:
                dup = True
                break
            kcx = 0.5 * (kx0 + kx1)
            kcy = 0.5 * (ky0 + ky1)
            avg_sz = 0.5 * (max(bw, bh) + max(kx1 - kx0, ky1 - ky0))
            if float(np.hypot(cx - kcx, cy - kcy)) < 0.85 * avg_sz:
                dup = True
                break
        if not dup:
            kept.append(cand)

    def _to_padded_roi(item):
        if item is None:
            return None, {"reason": "no_matrix_sized_contour"}
        _, bx0, by0, bx1, by1, p995 = item
        roi = (
            max(0, bx0 - pad),
            max(0, by0 - pad),
            min(W, bx1 + pad),
            min(H, by1 + pad),
        )
        return roi, {"p995_diff": round(p995, 1), "raw_box": [bx0, by0, bx1, by1]}

    oled_item = None
    ref_item = None
    comp_item = None
    if len(kept) >= 3:
        top3 = sorted(kept[:3], key=lambda t: 0.5 * (t[1] + t[3]))
        oled_item, ref_item, comp_item = top3[0], top3[1], top3[2]
    elif len(kept) == 2:
        pair = sorted(kept, key=lambda t: 0.5 * (t[1] + t[3]))
        if 0.5 * (pair[0][1] + pair[0][3]) < 0.48 * W:
            oled_item, ref_item = pair[0], pair[1]
        else:
            ref_item, comp_item = pair[0], pair[1]
    elif len(kept) == 1:
        cx_only = 0.5 * (kept[0][1] + kept[0][3])
        if cx_only < 0.40 * W:
            oled_item = kept[0]
        elif cx_only > 0.65 * W:
            comp_item = kept[0]
        else:
            ref_item = kept[0]

    oled_roi, oled_meta = _to_padded_roi(oled_item)
    ref_roi, ref_meta = _to_padded_roi(ref_item)
    comp_roi, comp_meta = _to_padded_roi(comp_item)

    def roi_has_good_margin(roi, raw_box):
        if roi is None or raw_box is None:
            return False
        return (
            raw_box[0] - roi[0] >= 8
            and raw_box[1] - roi[1] >= 8
            and roi[2] - raw_box[2] >= 8
            and roi[3] - raw_box[3] >= 8
        )

    keep_oled = existing_oled is not None and roi_has_good_margin(existing_oled, oled_meta.get("raw_box"))
    keep_ref = existing_ref is not None and roi_has_good_margin(existing_ref, ref_meta.get("raw_box"))
    keep_comp = existing_comp is not None and roi_has_good_margin(existing_comp, comp_meta.get("raw_box"))
    final_oled = tuple(existing_oled) if keep_oled else oled_roi
    final_ref = tuple(existing_ref) if keep_ref else ref_roi
    final_comp = tuple(existing_comp) if keep_comp else comp_roi
    return {
        "oled_roi": list(final_oled) if final_oled else None,
        "ref_roi": list(final_ref) if final_ref else None,
        "comp_roi": list(final_comp) if final_comp else None,
        "oled_recentered": not keep_oled and final_oled is not None,
        "ref_recentered": not keep_ref and final_ref is not None,
        "comp_recentered": not keep_comp and final_comp is not None,
        "oled_meta": oled_meta,
        "ref_meta": ref_meta,
        "comp_meta": comp_meta,
        "detected_count": len(kept),
    }


def evaluate_probe_image_quality(
    mp4_path,
    ref_roi,
    oled_roi,
    min_locked=48,
    min_snr=15.0,
    max_dark_bar_frac=0.04,
    max_jitter_px=0.85,
    max_clipped_frac=0.22,
    min_oled_peak_luma=40.0,
    min_oled_sharpness=75.0,
    min_bloom_slope_r6=-8.0,
):
    ref_f, oled_f, fps = plg.load_roi_crop_frames(mp4_path, ref_roi, oled_roi)
    of32 = oled_f.astype(np.float32)
    rf32 = ref_f.astype(np.float32)

    dji_blue_bg = detect_dji_blue_standby_bg(oled_f)

    mean_lum = of32.mean(axis=(1, 2, 3))
    p90_lum = float(np.percentile(mean_lum, 90))
    dark_bar_frac = float(np.mean(mean_lum < max(p90_lum * 0.65, 1.0)))

    oled_max_gray = cv2.cvtColor(np.max(oled_f, axis=0), cv2.COLOR_RGB2GRAY)
    ref_max_gray = cv2.cvtColor(np.max(ref_f, axis=0), cv2.COLOR_RGB2GRAY)
    oled_sharp = float(cv2.Laplacian(oled_max_gray, cv2.CV_64F).var())
    ref_sharp = float(cv2.Laplacian(ref_max_gray, cv2.CV_64F).var())

    oled_med = np.median(of32, axis=0)
    oled_act = np.max(of32, axis=0) - oled_med
    oled_peak_luma = float(np.percentile(oled_act, 99.8))
    active_mask = oled_act.max(axis=2) >= max(oled_peak_luma * 0.45, 10.0)
    if np.any(active_mask):
        oled_clipped_frac = float(np.mean(np.max(oled_f, axis=0)[active_mask].max(axis=1) >= 252))
    else:
        oled_clipped_frac = 0.0

    bright_idx = np.where(mean_lum >= p90_lum * 0.85)[0]
    shifts = []
    if len(bright_idx) >= 24:
        chunks = np.array_split(bright_idx, 4)
        meds = []
        for ch in chunks:
            if len(ch) >= 4:
                m_rgb = np.median(oled_f[ch].astype(np.float32), axis=0).astype(np.uint8)
                meds.append(cv2.cvtColor(m_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32))
        if len(meds) >= 2:
            ref_img = meds[0]
            if float(np.std(ref_img)) > 1.0:
                hann = cv2.createHanningWindow((ref_img.shape[1], ref_img.shape[0]), cv2.CV_32F)
                for cur_img in meds[1:]:
                    (dx, dy), _ = cv2.phaseCorrelate(ref_img, cur_img, window=hann)
                    shifts.append(float(np.hypot(dx, dy)))
    camera_jitter_px = float(np.max(shifts)) if shifts else 0.0

    report = plg.analyze_per_led(mp4_path, ref_roi=ref_roi, oled_roi=oled_roi, debloom=True)
    c_oled, _, _, _, _ = plg.solve_grid_lockin(oled_f, fps, is_oled=True)
    ys, xs = c_oled[:, :, 1], c_oled[:, :, 0]
    y0, y1 = max(0, int(ys.min()) - 2), min(oled_f.shape[1], int(ys.max()) + 3)
    x0, x1 = max(0, int(xs.min()) - 2), min(oled_f.shape[2], int(xs.max()) + 3)
    ym = (y0 + y1) // 2
    dt_top = np.mean(np.abs(of32[1:, y0:ym, x0:x1, :] - of32[:-1, y0:ym, x0:x1, :]), axis=(1, 2, 3))
    dt_bot = np.mean(np.abs(of32[1:, ym:y1, x0:x1, :] - of32[:-1, ym:y1, x0:x1, :]), axis=(1, 2, 3))
    bright_mask = mean_lum >= p90_lum * 0.85
    valid_pair = bright_mask[1:] & bright_mask[:-1]
    both_ev = int(np.sum(valid_pair & (dt_top > 2.5) & (dt_bot > 2.5)))
    top_only = int(np.sum(valid_pair & (dt_top > 2.5) & (dt_bot <= 1.5)))
    bot_only = int(np.sum(valid_pair & (dt_bot > 2.5) & (dt_top <= 1.5)))

    checks = {
        "hdzero_no_dji_blue_bg_ok": not dji_blue_bg["detected"],
        "zero_bfi_ok": dark_bar_frac <= max_dark_bar_frac,
        "rig_steady_ok": camera_jitter_px <= max_jitter_px,
        "focus_sharp_ok": oled_sharp >= min_oled_sharpness,
        "exposure_range_ok": oled_peak_luma >= min_oled_peak_luma,
        "clipping_ok": oled_clipped_frac <= max_clipped_frac,
        "led_lock_ok": report["locked_leds"] >= min_locked,
        "snr_ok": report["median_snr_sigma"] >= min_snr,
        "bloom_ok": (report["bloom_slope_r6_ms"] is None) or (report["bloom_slope_r6_ms"] >= min_bloom_slope_r6),
        "quality_gate_ok": bool(report["valid_quality_gate"]),
    }
    stabilized = all(checks.values())
    failed = [k for k, v in checks.items() if not v]

    return {
        "stabilized": stabilized,
        "failed_checks": failed,
        "checks": checks,
        "metrics": {
            "fps": round(float(fps), 4),
            "frames": int(len(ref_f)),
            "dji_blue_bg": dji_blue_bg,
            "dark_bar_frac": round(dark_bar_frac, 4),
            "oled_sharpness_lap": round(oled_sharp, 1),
            "ref_sharpness_lap": round(ref_sharp, 1),
            "oled_peak_luma": round(oled_peak_luma, 1),
            "oled_clipped_frac": round(oled_clipped_frac, 4),
            "camera_jitter_px": round(camera_jitter_px, 3),
            "partial_band_updates": {
                "both": both_ev,
                "top_only": top_only,
                "bot_only": bot_only,
            },
        },
        "per_led_report": report,
    }


def choose_next_tuning_step(eval_res, cur_brightness, cur_iso, cur_focus):
    failed = set(eval_res["failed_checks"])
    m = eval_res["metrics"]
    action = {
        "reapply_oled_bright": False,
        "run_focus_sweep": False,
        "esp_brightness": str(cur_brightness),
        "iso": int(cur_iso),
        "focus_diopters": float(cur_focus),
        "reason": [],
    }
    if "zero_bfi_ok" in failed:
        action["reapply_oled_bright"] = True
        action["reason"].append(f"dark_bar_frac={m['dark_bar_frac']:.3f}>0.04 -> re-apply OLED 693/700")
    if "focus_sharp_ok" in failed:
        action["run_focus_sweep"] = True
        action["reason"].append(f"oled_sharpness_lap={m['oled_sharpness_lap']:.1f}<75 -> run focus micro-sweep")
    if "bloom_ok" in failed or "clipping_ok" in failed:
        if str(cur_brightness) in BRIGHTNESS_STEPS:
            bi = BRIGHTNESS_STEPS.index(str(cur_brightness))
            if bi > 0:
                action["esp_brightness"] = BRIGHTNESS_STEPS[bi - 1]
                action["reason"].append(f"step down LED brightness {cur_brightness}% -> {action['esp_brightness']}%")
        if int(cur_iso) in ISO_STEPS:
            ii = ISO_STEPS.index(int(cur_iso))
            if ii > 0 and action["esp_brightness"] == str(cur_brightness):
                action["iso"] = ISO_STEPS[ii - 1]
                action["reason"].append(f"step down ISO {cur_iso} -> {action['iso']}")
    elif "exposure_range_ok" in failed or "snr_ok" in failed:
        if int(cur_iso) in ISO_STEPS:
            ii = ISO_STEPS.index(int(cur_iso))
            if ii + 1 < len(ISO_STEPS):
                action["iso"] = ISO_STEPS[ii + 1]
                action["reason"].append(f"step up ISO {cur_iso} -> {action['iso']}")
        elif str(cur_brightness) in BRIGHTNESS_STEPS:
            bi = BRIGHTNESS_STEPS.index(str(cur_brightness))
            if bi + 1 < len(BRIGHTNESS_STEPS):
                action["esp_brightness"] = BRIGHTNESS_STEPS[bi + 1]
                action["reason"].append(f"step up LED brightness {cur_brightness}% -> {action['esp_brightness']}%")
    return action


def capture_probe_mp4(adb_path, out_dir, mp4_name, duration_sec, focus_d, exp_us, iso, esp_br, pixel_serial=None, esp_port=None, esp_pattern="w"):
    cmd = [
        sys.executable,
        str(TOOL_DIR / "pixel8_capture.py"),
        "--adb", str(adb_path),
        "--duration-sec", str(duration_sec),
        "--out-dir", str(out_dir),
        "--output-name", mp4_name,
        "--focus-diopters", f"{focus_d:.3f}",
        "--exposure-us", str(int(exp_us)),
        "--iso", str(int(iso)),
        "--esp-pattern", str(esp_pattern),
        "--esp-brightness", str(esp_br),
    ]
    if pixel_serial:
        cmd += ["--serial", pixel_serial]
    if esp_port:
        cmd += ["--esp-port", esp_port]
    proc = subprocess.run(cmd)
    if proc.returncode != 0:
        raise RuntimeError(f"pixel8_capture.py failed with rc={proc.returncode}")
    return Path(out_dir) / mp4_name


def run_focus_micro_sweep(adb_path, out_dir, cur_focus, exp_us, iso, esp_br, oled_roi, ref_roi, pixel_serial=None, esp_port=None):
    cands = [round(float(np.clip(cur_focus + d, 1.1, 3.5)), 2) for d in (-0.20, -0.10, 0.0, 0.10, 0.20)]
    cands = sorted(set(cands))
    scores = []
    for d in cands:
        mp4 = capture_probe_mp4(
            adb_path, out_dir, f"_focus_sweep_{int(round(d * 100))}.mp4", 1, d, exp_us, iso, esp_br,
            pixel_serial=pixel_serial, esp_port=esp_port, esp_pattern="k",
        )
        rf, of, _ = plg.load_roi_crop_frames(mp4, ref_roi, oled_roi)
        o_sharp = float(cv2.Laplacian(cv2.cvtColor(np.max(of, axis=0), cv2.COLOR_RGB2GRAY), cv2.CV_64F).var())
        r_sharp = float(cv2.Laplacian(cv2.cvtColor(np.max(rf, axis=0), cv2.COLOR_RGB2GRAY), cv2.CV_64F).var())
        scores.append((d, o_sharp, r_sharp))
        print(f"[AUDIT][FOCUS] {d:.2f}D -> oled_lap={o_sharp:.1f}, ref_lap={r_sharp:.1f}")
    max_o = max(s[1] for s in scores) + 1e-6
    max_r = max(s[2] for s in scores) + 1e-6
    best = max(scores, key=lambda s: 0.70 * (s[1] / max_o) + 0.30 * (s[2] / max_r))
    print(f"[AUDIT][FOCUS] Locked best focus={best[0]:.2f}D (oled_lap={best[1]:.1f}, ref_lap={best[2]:.1f})")
    return best[0], scores


def save_audit_sequence_png(mp4_path, ref_roi, oled_roi, out_png, led_rc=(0, 4)):
    ref_f, oled_f, fps = plg.load_roi_crop_frames(mp4_path, ref_roi, oled_roi)
    c_ref, _, med_ref, _, _ = plg.solve_grid_lockin(ref_f, fps, is_oled=False)
    c_oled, H_oled, med_oled, _, _ = plg.solve_grid_lockin(oled_f, fps, is_oled=True)
    s_ref = plg.sample_per_led_series(ref_f, med_ref, c_ref, radius=2)
    s_oled = plg.sample_per_led_series_debloomed(oled_f, med_oled, H_oled)

    r, c = led_rc
    xr = s_ref[r, c]
    pk_r = float(np.percentile(xr, 99.5))
    thr = pk_r * 0.45
    peaks = []
    i = 5
    while i < len(xr) - 24:
        if xr[i] >= thr:
            w0, w1 = max(0, i - 1), min(len(xr), i + 3)
            seg = xr[w0:w1]
            ts = np.arange(w0, w1, dtype=np.float32)
            peaks.append(float((ts * seg).sum() / (seg.sum() + 1e-6)))
            i += 20
        else:
            i += 1
    if not peaks:
        return None
    tp = peaks[len(peaks) // 2]
    f0 = int(round(tp))

    offsets = list(range(-1, 11))
    tile_w, tile_h = 128, 128
    canvas = np.full((tile_h * 2 + 44, tile_w * len(offsets), 3), 18, dtype=np.uint8)
    for ci, df in enumerate(offsets):
        fi = int(np.clip(f0 + df, 0, len(ref_f) - 1))
        dt_ms = (fi - tp) * 1000.0 / fps
        r_tile = cv2.resize(ref_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        o_tile = cv2.resize(oled_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        sx_r = tile_w / float(ref_f.shape[2])
        sy_r = tile_h / float(ref_f.shape[1])
        sx_o = tile_w / float(oled_f.shape[2])
        sy_o = tile_h / float(oled_f.shape[1])
        cv2.circle(r_tile, (int(round(c_ref[r, c, 0] * sx_r)), int(round(c_ref[r, c, 1] * sy_r))), 6, (255, 255, 0), 1)
        cv2.circle(o_tile, (int(round(c_oled[r, c, 0] * sx_o)), int(round(c_oled[r, c, 1] * sy_o))), 5, (255, 255, 0), 1)
        x0 = ci * tile_w
        canvas[24:24 + tile_h, x0:x0 + tile_w] = r_tile
        canvas[24 + tile_h:24 + 2 * tile_h, x0:x0 + tile_w] = o_tile
        cv2.putText(canvas, f"{dt_ms:+.1f}ms", (x0 + 6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(
        canvas,
        f"Audit 240fps strip LED R{r}C{c} (Top=REF, Bot=OLED) | {Path(mp4_path).name}",
        (8, tile_h * 2 + 38),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.52,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    cv2.imwrite(str(out_png), canvas)
    return str(Path(out_png).resolve())


def save_dual_comparison_sequence_png(mp4_path, ref_roi, oled_roi, comp_roi, out_png, led_rc=(0, 4)):
    ref_f, oled_f, fps = plg.load_roi_crop_frames(mp4_path, ref_roi, oled_roi)
    _, comp_f, _ = plg.load_roi_crop_frames(mp4_path, ref_roi, comp_roi)
    c_ref, _, med_ref, _, _ = plg.solve_grid_lockin(ref_f, fps, is_oled=False)
    c_oled, _, _, _, _ = plg.solve_grid_lockin(oled_f, fps, is_oled=True)
    c_comp, _, _, _, _ = plg.solve_grid_lockin(comp_f, fps, is_oled=True)
    s_ref = plg.sample_per_led_series(ref_f, med_ref, c_ref, radius=2)

    r, c = led_rc
    xr = s_ref[r, c]
    pk_r = float(np.percentile(xr, 99.5))
    thr = pk_r * 0.45
    peaks = []
    i = 5
    while i < len(xr) - 24:
        if xr[i] >= thr:
            w0, w1 = max(0, i - 1), min(len(xr), i + 3)
            seg = xr[w0:w1]
            ts = np.arange(w0, w1, dtype=np.float32)
            peaks.append(float((ts * seg).sum() / (seg.sum() + 1e-6)))
            i += 20
        else:
            i += 1
    if not peaks:
        return None
    tp = peaks[len(peaks) // 2]
    f0 = int(round(tp))

    offsets = list(range(-1, 13))
    tile_w, tile_h = 128, 128
    canvas = np.full((tile_h * 3 + 48, tile_w * len(offsets), 3), 18, dtype=np.uint8)
    for ci, df in enumerate(offsets):
        fi = int(np.clip(f0 + df, 0, len(ref_f) - 1))
        dt_ms = (fi - tp) * 1000.0 / fps
        r_tile = cv2.resize(ref_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        o_tile = cv2.resize(oled_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        k_tile = cv2.resize(comp_f[fi][:, :, ::-1], (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        cv2.circle(r_tile, (int(round(c_ref[r, c, 0] * tile_w / float(ref_f.shape[2]))), int(round(c_ref[r, c, 1] * tile_h / float(ref_f.shape[1])))), 6, (255, 255, 0), 1)
        cv2.circle(o_tile, (int(round(c_oled[r, c, 0] * tile_w / float(oled_f.shape[2]))), int(round(c_oled[r, c, 1] * tile_h / float(oled_f.shape[1])))), 5, (255, 255, 0), 1)
        cv2.circle(k_tile, (int(round(c_comp[r, c, 0] * tile_w / float(comp_f.shape[2]))), int(round(c_comp[r, c, 1] * tile_h / float(comp_f.shape[1])))), 5, (255, 255, 0), 1)
        x0 = ci * tile_w
        canvas[24:24 + tile_h, x0:x0 + tile_w] = r_tile
        canvas[24 + tile_h:24 + 2 * tile_h, x0:x0 + tile_w] = o_tile
        canvas[24 + 2 * tile_h:24 + 3 * tile_h, x0:x0 + tile_w] = k_tile
        cv2.putText(canvas, f"{dt_ms:+.1f}ms", (x0 + 6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(canvas, "SOURCE", (6, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    cv2.putText(canvas, "DJI G3", (6, 42 + tile_h), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
    cv2.putText(canvas, "2ND SYS", (6, 42 + 2 * tile_h), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 180, 0), 1, cv2.LINE_AA)
    cv2.putText(
        canvas,
        f"Dual-Goggle 240fps strip LED R{r}C{c} (Row1=SOURCE, Row2=DJI G3, Row3=2ND GOGGLE) | {Path(mp4_path).name}",
        (8, tile_h * 3 + 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    cv2.imwrite(str(out_png), canvas)
    return str(Path(out_png).resolve())


def run_audited_benchmark(args):
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    cal = load_cal(args.cal)

    safe_tag = re.sub(r"[^A-Za-z0-9._-]+", "_", args.variant.strip())
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    g3_fps_est = None
    g3_fp = {"pid": 0, "runner_md5": None, "gfx0_cleared": None}
    panel_max_c = None
    bright_changed = False

    if not args.skip_g3_check:
        g3_fp, g3_fps_est = validate_g3_hdzero_live(args.adb, args.g3_serial)
        print(
            f"[AUDIT][G3] HDZero LIVE verified: plane 4 enabled (fps_est={g3_fps_est}), "
            f"runner_pid={g3_fp['pid']}, md5={g3_fp['runner_md5']}, gfx0_cleared={g3_fp['gfx0_cleared']}"
        )

    cur_focus = float(cal.get("focus_diopters", 2.7))
    cur_exp = int(cal.get("exposure_us", 1000))
    cur_iso = int(cal.get("iso", 250))
    cur_br = str(cal.get("esp_brightness", "5"))
    cur_ref_roi = tuple(cal.get("verified_rois_1080p", {}).get("ref", [1220, 485, 1380, 610]))
    cur_oled_roi = tuple(cal.get("verified_rois_1080p", {}).get("eye_r", [290, 640, 455, 795]))
    _comp_cfg = cal.get("verified_rois_1080p", {}).get("comp_oled")
    cur_comp_roi = tuple(_comp_cfg) if (_comp_cfg and len(_comp_cfg) == 4) else None

    calibration_history = []
    stabilized = False

    try:
        if not args.no_g3_bright:
            _, panel_max_c, _ = rvg.check_g3_panel_temp(args.adb, args.g3_serial)
            if panel_max_c is not None and panel_max_c > args.max_panel_temp_c:
                raise RuntimeError(f"G3 OLED panel temp {panel_max_c}C exceeds safety cap {args.max_panel_temp_c}C")
            bright_changed = True
            rc_b, out_b, _ = rvg.set_g3_oled_brightness(args.adb, args.g3_serial, args.bright_val)
            if rc_b != 0:
                raise RuntimeError(f"Failed setting G3 OLED brightness={args.bright_val}: {out_b}")
            print(f"[AUDIT][G3] OLED brightness set to {args.bright_val}/700 (temp={panel_max_c}C)")
            time.sleep(0.35)

        for it in range(1, args.max_cal_iters + 1):
            probe_name = f"_calprobe_{safe_tag}_{stamp}_i{it}.mp4"
            print(f"[AUDIT][CAL {it}/{args.max_cal_iters}] Probe 2s: focus={cur_focus:.2f}D exp={cur_exp}us iso={cur_iso} esp_br={cur_br}%")
            probe_mp4 = capture_probe_mp4(
                args.adb, out_dir, probe_name, 2, cur_focus, cur_exp, cur_iso, cur_br,
                pixel_serial=args.pixel_serial, esp_port=args.esp_port,
            )
            blue_check = check_mp4_oled_dji_blue_bg(probe_mp4, cur_oled_roi)
            if blue_check["detected"]:
                calibration_history.append({"iter": it, "dji_blue_bg": blue_check, "stabilized": False})
                raise RuntimeError(
                    f"AUDIT_REJECTED: DJI_BLUE_STANDBY_BACKGROUND detected on OLED ({blue_check}) — HDZero video is NOT visible on the glasses!"
                )
            roi_info = discover_active_rois_from_mp4(
                probe_mp4,
                existing_ref=cur_ref_roi,
                existing_oled=cur_oled_roi,
                existing_comp=cur_comp_roi,
            )
            if roi_info["ref_roi"] is None or roi_info["oled_roi"] is None:
                calibration_history.append({"iter": it, "roi_info": roi_info, "dji_blue_bg": blue_check, "stabilized": False})
                raise RuntimeError(f"RIG_ALIGNMENT_FAIL: could not locate both LED matrices ({roi_info})")
            roi_changed = False
            if roi_info["ref_recentered"] or roi_info["oled_recentered"]:
                cur_ref_roi = tuple(roi_info["ref_roi"])
                cur_oled_roi = tuple(roi_info["oled_roi"])
                cal.setdefault("verified_rois_1080p", {})["ref"] = list(cur_ref_roi)
                cal.setdefault("verified_rois_1080p", {})["eye_r"] = list(cur_oled_roi)
                roi_changed = True
            if roi_info.get("comp_roi") is not None and (roi_info.get("comp_recentered") or cur_comp_roi is None):
                cur_comp_roi = tuple(roi_info["comp_roi"])
                cal.setdefault("verified_rois_1080p", {})["comp_oled"] = list(cur_comp_roi)
                roi_changed = True
            if roi_changed:
                save_cal(cal, args.cal)
                print(f"[AUDIT][CAL {it}] Auto-recentered ROIs -> OLED={cur_oled_roi}, REF={cur_ref_roi}, COMP={cur_comp_roi}")

            ev = evaluate_probe_image_quality(probe_mp4, cur_ref_roi, cur_oled_roi)
            if not ev["checks"]["hdzero_no_dji_blue_bg_ok"]:
                calibration_history.append({
                    "iter": it,
                    "dji_blue_bg": ev["metrics"]["dji_blue_bg"],
                    "checks": ev["checks"],
                    "failed_checks": ev["failed_checks"],
                    "stabilized": False,
                })
                raise RuntimeError(
                    f"AUDIT_REJECTED: DJI_BLUE_STANDBY_BACKGROUND detected on OLED ({ev['metrics']['dji_blue_bg']}) — HDZero video is NOT visible on the glasses!"
                )
            rep = ev["per_led_report"]
            print(
                f"[AUDIT][CAL {it}] stabilized={ev['stabilized']} failed={ev['failed_checks']} | "
                f"lock={rep['locked_leds']}/56 snr={rep['median_snr_sigma']}s dark_bar={ev['metrics']['dark_bar_frac']*100:.1f}% "
                f"jitter={ev['metrics']['camera_jitter_px']:.2f}px clip={ev['metrics']['oled_clipped_frac']*100:.1f}% "
                f"r6_slope={rep['bloom_slope_r6_ms']}ms"
            )
            calibration_history.append({
                "iter": it,
                "params": {"focus_diopters": cur_focus, "exposure_us": cur_exp, "iso": cur_iso, "esp_brightness": cur_br},
                "metrics": ev["metrics"],
                "checks": ev["checks"],
                "failed_checks": ev["failed_checks"],
                "stabilized": ev["stabilized"],
            })
            if ev["stabilized"]:
                stabilized = True
                cal["focus_diopters"] = cur_focus
                cal["exposure_us"] = cur_exp
                cal["iso"] = cur_iso
                cal["esp_brightness"] = cur_br
                save_cal(cal, args.cal)
                break

            nxt = choose_next_tuning_step(ev, cur_br, cur_iso, cur_focus)
            if nxt["reapply_oled_bright"] and not args.no_g3_bright:
                rvg.set_g3_oled_brightness(args.adb, args.g3_serial, args.bright_val)
                time.sleep(0.4)
            if nxt["run_focus_sweep"]:
                cur_focus, _ = run_focus_micro_sweep(
                    args.adb, out_dir, cur_focus, cur_exp, cur_iso, cur_br, cur_oled_roi, cur_ref_roi,
                    pixel_serial=args.pixel_serial, esp_port=args.esp_port,
                )
            else:
                cur_focus = nxt["focus_diopters"]
            cur_br = nxt["esp_brightness"]
            cur_iso = nxt["iso"]
            print(f"[AUDIT][CAL {it}] Tuning next pass: {nxt['reason'] or ['re-check stability']}")

        if not stabilized:
            raise RuntimeError(
                f"CALIBRATION_UNSTABLE after {args.max_cal_iters} attempts; last failed checks={calibration_history[-1]['failed_checks']}"
            )

        final_name = f"audit_{safe_tag}_{stamp}_g2g.mp4"
        print(f"[AUDIT][CAPTURE 1/2] Stabilized! Running official {args.duration_sec}s running-lights capture -> {final_name}")
        final_mp4 = capture_probe_mp4(
            args.adb, out_dir, final_name, args.duration_sec, cur_focus, cur_exp, cur_iso, cur_br,
            pixel_serial=args.pixel_serial, esp_port=args.esp_port,
        )
        flash_mp4 = None
        if not args.no_flash_test:
            flash_name = f"audit_{safe_tag}_{stamp}_flash_w100.mp4"
            f_dur = int(args.flash_duration_sec) if int(args.flash_duration_sec) > 0 else max(10, int(args.duration_sec))
            f_exp = int(args.flash_exposure_us) if int(args.flash_exposure_us) > 0 else min(int(cur_exp), 1000)
            f_iso = int(args.flash_iso) if int(args.flash_iso) > 0 else min(int(cur_iso), 150)
            print(
                f"[AUDIT][CAPTURE 2/2] Running {f_dur}s dark-to-full-white flash capture -> {flash_name} "
                f"(focus={cur_focus:.2f}D exp={f_exp}us iso={f_iso} pattern=f 100%)"
            )
            flash_mp4 = capture_probe_mp4(
                args.adb, out_dir, flash_name, f_dur, cur_focus, f_exp, f_iso, "100",
                pixel_serial=args.pixel_serial, esp_port=args.esp_port, esp_pattern="f",
            )
    finally:
        if bright_changed and not args.keep_bright:
            rvg.set_g3_oled_brightness(args.adb, args.g3_serial, args.restore_bright)
            print(f"[AUDIT][G3] OLED brightness restored to {args.restore_bright}/700")

    out_json = out_dir / f"{final_mp4.stem}_perled_report.json"
    out_png = out_dir / f"{final_mp4.stem}_perled_verify.png"
    seq_r6_png = out_dir / f"{final_mp4.stem}_audit_seq_R6C0.png"
    seq_r0_png = out_dir / f"{final_mp4.stem}_audit_seq_R0C4.png"
    verdict_json = out_dir / f"{final_mp4.stem}_audit_verdict.json"

    final_ev = evaluate_probe_image_quality(final_mp4, cur_ref_roi, cur_oled_roi)
    report = plg.analyze_per_led(
        mp4_path=str(final_mp4),
        ref_roi=cur_ref_roi,
        oled_roi=cur_oled_roi,
        out_json=str(out_json),
        out_png=str(out_png),
        debloom=True,
    )
    plg.print_per_led_summary(report)
    seq_r6_path = save_audit_sequence_png(final_mp4, cur_ref_roi, cur_oled_roi, seq_r6_png, led_rc=(6, 0))
    seq_r0_path = save_audit_sequence_png(final_mp4, cur_ref_roi, cur_oled_roi, seq_r0_png, led_rc=(0, 4))

    r50 = report["mid_edge_rise50_ms"]
    r25 = report["first_photon_rise25_ms"]
    r0_full = report["full_frame_r0_r50_ms"]
    p90 = report["rise50_p90_ms"]
    audit_ok = bool(final_ev["stabilized"] and report["valid_quality_gate"])

    comp_section = None
    final_roi_info = discover_active_rois_from_mp4(
        final_mp4,
        existing_ref=cur_ref_roi,
        existing_oled=cur_oled_roi,
        existing_comp=cur_comp_roi,
    )
    active_comp_roi = tuple(final_roi_info["comp_roi"]) if final_roi_info.get("comp_roi") else None
    if active_comp_roi is not None:
        comp_json = out_dir / f"{final_mp4.stem}_comp_perled_report.json"
        comp_png = out_dir / f"{final_mp4.stem}_comp_perled_verify.png"
        dual_r6_png = out_dir / f"{final_mp4.stem}_dual_comp_seq_R6C0.png"
        dual_r0_png = out_dir / f"{final_mp4.stem}_dual_comp_seq_R0C4.png"
        try:
            comp_rep = plg.analyze_per_led(
                mp4_path=str(final_mp4),
                ref_roi=cur_ref_roi,
                oled_roi=active_comp_roi,
                out_json=str(comp_json),
                out_png=str(comp_png),
                debloom=True,
            )
            dual_r6_path = save_dual_comparison_sequence_png(final_mp4, cur_ref_roi, cur_oled_roi, active_comp_roi, dual_r6_png, led_rc=(6, 0))
            dual_r0_path = save_dual_comparison_sequence_png(final_mp4, cur_ref_roi, cur_oled_roi, active_comp_roi, dual_r0_png, led_rc=(0, 4))

            def _delta(a, b):
                return round(float(a) - float(b), 3) if (a is not None and b is not None) else None

            comp_section = {
                "comp_roi": list(active_comp_roi),
                "locked_leds": comp_rep["locked_leds"],
                "median_snr_sigma": comp_rep["median_snr_sigma"],
                "valid_quality_gate": bool(comp_rep["valid_quality_gate"]),
                "latency_ms": {
                    "first_photon_r25": comp_rep["first_photon_rise25_ms"],
                    "mid_edge_r50": comp_rep["mid_edge_rise50_ms"],
                    "top_r6_r50": comp_rep["row_summary"]["R6"]["r50_median_ms"],
                    "bottom_r0_r50_full_frame": comp_rep["full_frame_r0_r50_ms"],
                    "p90_all56_r50": comp_rep["rise50_p90_ms"],
                    "peak": comp_rep["peak_ms"],
                    "hold_fwhm": comp_rep["hold_fwhm_ms"],
                    "bloom_slope_r6": comp_rep["bloom_slope_r6_ms"],
                },
                "delta_dji_minus_comp_ms": {
                    "first_photon_r25": _delta(r25, comp_rep["first_photon_rise25_ms"]),
                    "mid_edge_r50": _delta(r50, comp_rep["mid_edge_rise50_ms"]),
                    "bottom_r0_r50_full_frame": _delta(r0_full, comp_rep["full_frame_r0_r50_ms"]),
                    "p90_all56_r50": _delta(p90, comp_rep["rise50_p90_ms"]),
                },
                "artifacts": {
                    "comp_perled_report_json": str(comp_json),
                    "comp_perled_verify_png": str(comp_png),
                    "dual_comp_seq_r6c0_png": dual_r6_path,
                    "dual_comp_seq_r0c4_png": dual_r0_path,
                },
            }
        except Exception as exc:
            comp_section = {"comp_roi": list(active_comp_roi), "error": str(exc)}

    flash_section = None
    if flash_mp4 is not None and flash_mp4.exists():
        flash_json = out_dir / f"{flash_mp4.stem}_flash_report.json"
        flash_png = out_dir / f"{flash_mp4.stem}_flash_verify.png"
        try:
            flash_rep = plg.analyze_dark_to_white_flash(
                mp4_path=str(flash_mp4),
                ref_roi=cur_ref_roi,
                oled_roi=cur_oled_roi,
                out_json=str(flash_json),
                out_png=str(flash_png),
            )
            plg.print_flash_summary(flash_rep)
            comp_flash_section = None
            if active_comp_roi is not None:
                comp_flash_json = out_dir / f"{flash_mp4.stem}_comp_flash_report.json"
                comp_flash_png = out_dir / f"{flash_mp4.stem}_comp_flash_verify.png"
                try:
                    cf_rep = plg.analyze_dark_to_white_flash(
                        mp4_path=str(flash_mp4),
                        ref_roi=cur_ref_roi,
                        oled_roi=active_comp_roi,
                        out_json=str(comp_flash_json),
                        out_png=str(comp_flash_png),
                    )
                    comp_flash_section = {
                        "comp_roi": list(active_comp_roi),
                        "valid_flashes": cf_rep["valid_flashes"],
                        "valid_quality_gate": cf_rep["valid_quality_gate"],
                        "rise25_median_ms": cf_rep["rise25_median_ms"],
                        "rise50_median_ms": cf_rep["rise50_median_ms"],
                        "rise90_median_ms": cf_rep["rise90_median_ms"],
                        "delta_dji_minus_comp_r50_ms": (
                            round(float(flash_rep["rise50_median_ms"]) - float(cf_rep["rise50_median_ms"]), 3)
                            if (flash_rep["rise50_median_ms"] is not None and cf_rep["rise50_median_ms"] is not None)
                            else None
                        ),
                        "comp_flash_report_json": str(comp_flash_json),
                        "comp_flash_verify_png": str(comp_flash_png),
                    }
                except Exception as exc:
                    comp_flash_section = {"comp_roi": list(active_comp_roi), "error": str(exc)}
            flash_section = {
                "mp4": str(flash_mp4),
                "valid_flashes": flash_rep["valid_flashes"],
                "median_snr_sigma": flash_rep["median_snr_sigma"],
                "valid_quality_gate": bool(flash_rep["valid_quality_gate"]),
                "rise10_median_ms": flash_rep["rise10_median_ms"],
                "rise25_median_ms": flash_rep["rise25_median_ms"],
                "rise50_median_ms": flash_rep["rise50_median_ms"],
                "rise50_mean_ms": flash_rep["rise50_mean_ms"],
                "rise50_std_ms": flash_rep["rise50_std_ms"],
                "rise50_iqr_ms": flash_rep["rise50_iqr_ms"],
                "rise50_p10_ms": flash_rep["rise50_p10_ms"],
                "rise50_p90_ms": flash_rep["rise50_p90_ms"],
                "rise90_median_ms": flash_rep["rise90_median_ms"],
                "full_white_90_from_ref50_median_ms": flash_rep["full_white_90_from_ref50_median_ms"],
                "zones_r50_median_ms": flash_rep["zones_r50_median_ms"],
                "white_to_dark_fall50_median_ms": flash_rep["white_to_dark_fall50_median_ms"],
                "comparison_goggle_flash": comp_flash_section,
                "flash_report_json": str(flash_json),
                "flash_verify_png": str(flash_png),
            }
        except Exception as exc:
            flash_section = {"mp4": str(flash_mp4), "valid_quality_gate": False, "error": str(exc)}
        audit_ok = bool(audit_ok and flash_section.get("valid_quality_gate", False))

    verdict = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "variant": args.variant,
        "audit_passed": audit_ok,
        "meets_sub10ms_g2g_r50": bool(audit_ok and r50 is not None and r50 < 10.0),
        "meets_sub10ms_g2g_r25": bool(audit_ok and r25 is not None and r25 < 10.0),
        "meets_sub15ms_full_frame_r0": bool(audit_ok and r0_full is not None and r0_full < 15.0),
        "meets_sub15ms_full_frame_p90": bool(audit_ok and p90 is not None and p90 < 15.0),
        "g3_fingerprint": g3_fp,
        "g3_plane4_fps_est": g3_fps_est,
        "g3_panel_temp_c": panel_max_c,
        "stabilized_params": {
            "focus_diopters": cur_focus,
            "exposure_us": cur_exp,
            "iso": cur_iso,
            "esp_brightness": cur_br,
            "oled_roi": list(cur_oled_roi),
            "ref_roi": list(cur_ref_roi),
            "comp_roi": list(active_comp_roi) if active_comp_roi else None,
        },
        "calibration_iters": len(calibration_history),
        "calibration_history": calibration_history,
        "final_image_quality": final_ev["metrics"],
        "final_checks": final_ev["checks"],
        "latency_ms": {
            "first_photon_r25": r25,
            "mid_edge_r50": r50,
            "top_r6_r50": report["row_summary"]["R6"]["r50_median_ms"],
            "bottom_r0_r50_full_frame": r0_full,
            "p90_all56_r50": p90,
            "peak": report["peak_ms"],
            "hold_fwhm": report["hold_fwhm_ms"],
            "bloom_slope_r6": report["bloom_slope_r6_ms"],
        },
        "comparison_goggle": comp_section,
        "flash_dark_to_white": flash_section,
        "artifacts": {
            "mp4": str(final_mp4),
            "flash_mp4": str(flash_mp4) if flash_mp4 is not None else None,
            "perled_report_json": str(out_json),
            "perled_verify_png": str(out_png),
            "flash_report_json": flash_section.get("flash_report_json") if isinstance(flash_section, dict) else None,
            "flash_verify_png": flash_section.get("flash_verify_png") if isinstance(flash_section, dict) else None,
            "audit_seq_r6c0_png": seq_r6_path,
            "audit_seq_r0c4_png": seq_r0_path,
            "audit_verdict_json": str(verdict_json),
        },
    }
    verdict_json.write_text(json.dumps(verdict, indent=2), encoding="utf-8")
    with Path(args.scorecard_jsonl).open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(verdict) + "\n")

    print("\n=== INDEPENDENT AUDIT VERDICT ===")
    print(json.dumps({
        "variant": args.variant,
        "audit_passed": verdict["audit_passed"],
        "runner_md5": g3_fp.get("runner_md5"),
        "latency_ms": verdict["latency_ms"],
        "flash_dark_to_white": flash_section,
        "comparison_goggle": comp_section,
        "meets_sub10ms_g2g_r50": verdict["meets_sub10ms_g2g_r50"],
        "meets_sub15ms_full_frame_r0": verdict["meets_sub15ms_full_frame_r0"],
        "verdict_json": str(verdict_json),
    }, indent=2))
    return 0 if audit_ok else 2


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Independent Pre-Capture Calibration, Image Stabilization & Optical G2G Audit Harness"
    )
    parser.add_argument("--variant", required=True, help="Variant tag under audit")
    parser.add_argument("--duration-sec", type=int, default=3, help="Official capture duration after stabilization")
    parser.add_argument("--max-cal-iters", type=int, default=3, help="Max preflight calibration/tuning passes")
    parser.add_argument("--cal", default=str(DEFAULT_CAL_PATH), help="Path to bench_calibration.json")
    parser.add_argument("--adb", default=rvg.DEFAULT_ADB, help="Path to adb.exe")
    parser.add_argument("--g3-serial", default=rvg.DEFAULT_G3_SERIAL, help="Goggles 3 ADB serial")
    parser.add_argument("--pixel-serial", default=None, help="Optional Pixel 8 Pro ADB serial")
    parser.add_argument("--esp-port", default=None, help="Optional ESP32-S3 COM port")
    parser.add_argument("--bright-val", type=int, default=693, help="G3 OLED zero-BFI brightness")
    parser.add_argument("--restore-bright", type=int, default=185, help="G3 OLED restore brightness")
    parser.add_argument("--keep-bright", action="store_true")
    parser.add_argument("--no-g3-bright", action="store_true")
    parser.add_argument("--skip-g3-check", action="store_true")
    parser.add_argument("--max-panel-temp-c", type=int, default=55)
    parser.add_argument("--no-flash-test", action="store_true", help="Skip stage-2 dark-to-full-white flash capture")
    parser.add_argument("--flash-duration-sec", type=int, default=12, help="Duration of stage-2 dark-to-full-white flash capture")
    parser.add_argument("--flash-exposure-us", type=int, default=1000, help="Camera shutter (us) for 100% white flash capture")
    parser.add_argument("--flash-iso", type=int, default=150, help="Camera ISO for 100% white flash capture")
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT_DIR))
    parser.add_argument("--scorecard-jsonl", default=str(DEFAULT_SCORECARD))
    parser.add_argument(
        "--evaluate-existing-mp4",
        default=None,
        help="Offline audit mode: evaluate an existing MP4 without touching hardware",
    )
    args = parser.parse_args(argv)

    if args.evaluate_existing_mp4:
        mp4 = Path(args.evaluate_existing_mp4).resolve()
        cal = load_cal(args.cal)
        ref_roi = tuple(cal.get("verified_rois_1080p", {}).get("ref", [1220, 485, 1380, 610]))
        oled_roi = tuple(cal.get("verified_rois_1080p", {}).get("eye_r", [290, 640, 455, 795]))
        _comp_cfg = cal.get("verified_rois_1080p", {}).get("comp_oled")
        comp_roi = tuple(_comp_cfg) if (_comp_cfg and len(_comp_cfg) == 4) else None
        roi_info = discover_active_rois_from_mp4(mp4, existing_ref=ref_roi, existing_oled=oled_roi, existing_comp=comp_roi)
        if roi_info["ref_roi"] and roi_info["oled_roi"]:
            ref_roi = tuple(roi_info["ref_roi"])
            oled_roi = tuple(roi_info["oled_roi"])
        if roi_info.get("comp_roi"):
            comp_roi = tuple(roi_info["comp_roi"])
        blue_bg = check_mp4_oled_dji_blue_bg(mp4, oled_roi)
        if blue_bg["detected"]:
            print(json.dumps({
                "mp4": str(mp4),
                "rejected": True,
                "reject_reason": "DJI_BLUE_STANDBY_BACKGROUND",
                "dji_blue_bg": blue_bg,
                "roi_info": roi_info,
                "stabilized": False,
                "failed_checks": ["hdzero_no_dji_blue_bg_ok"],
            }, indent=2))
            return 3
        ev = evaluate_probe_image_quality(mp4, ref_roi, oled_roi)
        comp_summary = None
        if comp_roi is not None:
            try:
                cr = plg.analyze_per_led(str(mp4), ref_roi=ref_roi, oled_roi=comp_roi, debloom=True)
                comp_summary = {
                    "comp_roi": list(comp_roi),
                    "locked": cr["locked_leds"],
                    "snr": cr["median_snr_sigma"],
                    "r25": cr["first_photon_rise25_ms"],
                    "r50": cr["mid_edge_rise50_ms"],
                    "r0_full": cr["full_frame_r0_r50_ms"],
                    "p90": cr["rise50_p90_ms"],
                }
            except Exception as exc:
                comp_summary = {"comp_roi": list(comp_roi), "error": str(exc)}
        print(json.dumps({
            "mp4": str(mp4),
            "roi_info": roi_info,
            "stabilized": ev["stabilized"],
            "failed_checks": ev["failed_checks"],
            "metrics": ev["metrics"],
            "latency_summary": {
                "locked": ev["per_led_report"]["locked_leds"],
                "snr": ev["per_led_report"]["median_snr_sigma"],
                "r25": ev["per_led_report"]["first_photon_rise25_ms"],
                "r50": ev["per_led_report"]["mid_edge_rise50_ms"],
                "r0_full": ev["per_led_report"]["full_frame_r0_r50_ms"],
                "p90": ev["per_led_report"]["rise50_p90_ms"],
                "r6_slope": ev["per_led_report"]["bloom_slope_r6_ms"],
            },
            "comparison_goggle": comp_summary,
        }, indent=2))
        return 0 if ev["stabilized"] else 2

    return run_audited_benchmark(args)


if __name__ == "__main__":
    raise SystemExit(main())
