import argparse
import json
import math
import shutil
import subprocess
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw

GRID_ROWS = 8
GRID_COLS = 8
ACTIVE_ROWS = 7
ACTIVE_LEDS = 56
DEFAULT_STEP_MS = 2.0
ANCHOR_BLUE_IDX = 56
ANCHOR_RED_IDX = 63

ROW_COLOR_NAMES = ("R", "G", "B", "Y", "C", "M", "W", "ANCHOR")
ROW_EXPECTED_RGB = np.array(
    [
        [255.0, 0.0, 0.0],
        [0.0, 255.0, 0.0],
        [0.0, 0.0, 255.0],
        [255.0, 255.0, 0.0],
        [0.0, 255.0, 255.0],
        [255.0, 0.0, 255.0],
        [255.0, 255.0, 255.0],
    ],
    dtype=np.float32,
)
ROW_EXPECTED_UNIT = ROW_EXPECTED_RGB / np.linalg.norm(ROW_EXPECTED_RGB, axis=1, keepdims=True)


@dataclass
class GridSpec:
    mode: str
    roi: tuple
    anchor_blue: tuple
    anchor_red: tuple
    u_vec: tuple
    v_up_vec: tuple
    cell_radius: float

    @classmethod
    def from_roi(cls, x, y, w, h, mode="manual"):
        cw = float(w) / GRID_COLS
        ch = float(h) / GRID_ROWS
        bx = float(x) + 0.5 * cw
        by = float(y) + 7.5 * ch
        rx = float(x) + 7.5 * cw
        ry = float(y) + 7.5 * ch
        return cls(
            mode=mode,
            roi=(int(round(x)), int(round(y)), int(round(w)), int(round(h))),
            anchor_blue=(bx, by),
            anchor_red=(rx, ry),
            u_vec=(cw, 0.0),
            v_up_vec=(0.0, -ch),
            cell_radius=max(1.5, 0.25 * min(cw, ch)),
        )

    @classmethod
    def from_anchors(cls, bx, by, rx, ry, v_up_vec=None, mode="anchor"):
        ux = (float(rx) - float(bx)) / 7.0
        uy = (float(ry) - float(by)) / 7.0
        if v_up_vec is None:
            vx, vy = uy, -ux
        else:
            vx, vy = float(v_up_vec[0]), float(v_up_vec[1])
        pitch = math.hypot(ux, uy)
        corners = []
        for r in (-0.5, 7.5):
            for c in (-0.5, 7.5):
                px = float(bx) + c * ux + (7.0 - r) * vx
                py = float(by) + c * uy + (7.0 - r) * vy
                corners.append((px, py))
        xs = [p[0] for p in corners]
        ys = [p[1] for p in corners]
        min_x = int(math.floor(min(xs)))
        min_y = int(math.floor(min(ys)))
        max_x = int(math.ceil(max(xs)))
        max_y = int(math.ceil(max(ys)))
        return cls(
            mode=mode,
            roi=(min_x, min_y, max(8, max_x - min_x), max(8, max_y - min_y)),
            anchor_blue=(float(bx), float(by)),
            anchor_red=(float(rx), float(ry)),
            u_vec=(ux, uy),
            v_up_vec=(vx, vy),
            cell_radius=max(1.5, 0.25 * pitch),
        )

    def cell_center(self, row, col):
        cx = self.anchor_blue[0] + col * self.u_vec[0] + (7.0 - row) * self.v_up_vec[0]
        cy = self.anchor_blue[1] + col * self.u_vec[1] + (7.0 - row) * self.v_up_vec[1]
        return cx, cy

    def to_dict(self):
        return {
            "mode": self.mode,
            "roi": [int(v) for v in self.roi],
            "anchor_blue": [round(float(self.anchor_blue[0]), 2), round(float(self.anchor_blue[1]), 2)],
            "anchor_red": [round(float(self.anchor_red[0]), 2), round(float(self.anchor_red[1]), 2)],
            "u_vec": [round(float(self.u_vec[0]), 3), round(float(self.u_vec[1]), 3)],
            "v_up_vec": [round(float(self.v_up_vec[0]), 3), round(float(self.v_up_vec[1]), 3)],
            "cell_radius": round(float(self.cell_radius), 2),
        }


@dataclass
class LedDetection:
    valid: bool
    leading_idx: int
    cluster: list
    peak_val: float
    snr: float
    color_sim: float
    color_ok: bool
    row_color: str
    rgb: tuple
    reject_reason: str


def led_index_to_row_col(idx, serpentine=False):
    row = int(idx) // GRID_COLS
    col = int(idx) % GRID_COLS
    if serpentine and (row % 2 == 1):
        col = GRID_COLS - 1 - col
    return row, col


def parse_roi_arg(text):
    parts = [int(p.strip()) for p in text.split(",")]
    if len(parts) != 4 or parts[2] <= 0 or parts[3] <= 0:
        raise ValueError(f"Invalid ROI '{text}', expected x,y,w,h with positive w,h")
    return tuple(parts)


def parse_anchors_arg(text):
    parts = [float(p.strip()) for p in text.split(",")]
    if len(parts) != 4:
        raise ValueError(f"Invalid anchors '{text}', expected bx,by,rx,ry")
    return tuple(parts)


def compute_latency_ms(idx_ref, idx_oled, step_ms=DEFAULT_STEP_MS):
    delta_steps = (int(idx_ref) - int(idx_oled) + ACTIVE_LEDS) % ACTIVE_LEDS
    return delta_steps, float(delta_steps) * float(step_ms)


def sample_grid_cells(frame_rgb, grid_spec):
    h, w = frame_rgb.shape[:2]
    rad = max(1, int(round(grid_spec.cell_radius)))
    cells = np.zeros((GRID_ROWS, GRID_COLS, 3), dtype=np.float32)
    for r in range(GRID_ROWS):
        for c in range(GRID_COLS):
            cx, cy = grid_spec.cell_center(r, c)
            ix = int(round(cx))
            iy = int(round(cy))
            x0 = max(0, ix - rad)
            x1 = min(w, ix + rad + 1)
            y0 = max(0, iy - rad)
            y1 = min(h, iy + rad + 1)
            if x1 > x0 and y1 > y0:
                patch = frame_rgb[y0:y1, x0:x1]
                cells[r, c] = np.mean(patch, axis=(0, 1))
    return cells


def check_row_color_match(rgb_vec, row_idx):
    r, g, b = float(rgb_vec[0]), float(rgb_vec[1]), float(rgb_vec[2])
    norm = math.sqrt(r * r + g * g + b * b)
    if norm < 1e-3:
        return 0.0, False
    expected_u = ROW_EXPECTED_UNIT[row_idx]
    cos_sim = float((r * expected_u[0] + g * expected_u[1] + b * expected_u[2]) / norm)
    max_ch = max(r, g, b)
    if row_idx == 0:
        ok = (r >= 0.88 * max_ch) and (cos_sim >= 0.65)
    elif row_idx == 1:
        ok = (g >= 0.88 * max_ch) and (cos_sim >= 0.65)
    elif row_idx == 2:
        ok = (b >= 0.88 * max_ch) and (cos_sim >= 0.65)
    elif row_idx == 3:
        ok = (min(r, g) >= 0.45 * max_ch) and (b <= 0.85 * min(r, g)) and (cos_sim >= 0.72)
    elif row_idx == 4:
        ok = (min(g, b) >= 0.45 * max_ch) and (r <= 0.85 * min(g, b)) and (cos_sim >= 0.72)
    elif row_idx == 5:
        ok = (min(r, b) >= 0.45 * max_ch) and (g <= 0.85 * min(r, b)) and (cos_sim >= 0.72)
    else:
        ok = (min(r, g, b) >= 0.45 * max_ch) and (cos_sim >= 0.85)
    return cos_sim, ok


def detect_active_led(
    cells_rgb,
    bg_rgb=None,
    serpentine=False,
    min_peak_delta=25.0,
    rel_thresh=0.30,
    max_blur_dots=4,
    stray_ratio=0.78,
):
    if bg_rgb is not None:
        delta = np.clip(cells_rgb.astype(np.float32) - bg_rgb.astype(np.float32), 0.0, 255.0)
    else:
        delta = np.clip(cells_rgb.astype(np.float32), 0.0, 255.0)

    act_rgb = np.zeros((ACTIVE_LEDS, 3), dtype=np.float32)
    vals = np.zeros(ACTIVE_LEDS, dtype=np.float32)
    sims = np.zeros(ACTIVE_LEDS, dtype=np.float32)
    oks = [False] * ACTIVE_LEDS

    for idx in range(ACTIVE_LEDS):
        r, c = led_index_to_row_col(idx, serpentine=serpentine)
        rgb = delta[r, c]
        act_rgb[idx] = rgb
        vals[idx] = float(np.max(rgb))
        sim, ok = check_row_color_match(rgb, r)
        sims[idx] = sim
        oks[idx] = ok

    scores = vals * (0.45 + 0.55 * sims)
    floor_val = float(np.median(vals))
    peak_idx = int(np.argmax(scores))
    peak_val = float(vals[peak_idx])
    peak_score = float(scores[peak_idx])
    snr = peak_val - floor_val

    if snr < min_peak_delta or peak_score <= 1e-3:
        return LedDetection(
            valid=False,
            leading_idx=-1,
            cluster=[],
            peak_val=peak_val,
            snr=snr,
            color_sim=0.0,
            color_ok=False,
            row_color="NONE",
            rgb=(0.0, 0.0, 0.0),
            reject_reason="low_snr",
        )

    val_thresh = floor_val + max(min_peak_delta * 0.45, rel_thresh * snr)
    score_thresh = rel_thresh * 0.85 * peak_score
    lit_set = {
        i
        for i in range(ACTIVE_LEDS)
        if float(vals[i]) >= val_thresh and float(scores[i]) >= score_thresh
    }
    lit_set.add(peak_idx)

    start = peak_idx
    steps_back = 0
    while ((start - 1) % ACTIVE_LEDS) in lit_set and steps_back < ACTIVE_LEDS - 1:
        start = (start - 1) % ACTIVE_LEDS
        steps_back += 1

    end = peak_idx
    steps_fwd = 0
    while ((end + 1) % ACTIVE_LEDS) in lit_set and (steps_back + steps_fwd) < ACTIVE_LEDS - 1:
        end = (end + 1) % ACTIVE_LEDS
        steps_fwd += 1

    cluster = []
    cur = start
    while True:
        cluster.append(cur)
        if cur == end or len(cluster) >= ACTIVE_LEDS:
            break
        cur = (cur + 1) % ACTIVE_LEDS

    if len(cluster) > max_blur_dots:
        return LedDetection(
            valid=False,
            leading_idx=-1,
            cluster=cluster,
            peak_val=peak_val,
            snr=snr,
            color_sim=float(sims[peak_idx]),
            color_ok=oks[peak_idx],
            row_color=ROW_COLOR_NAMES[peak_idx // GRID_COLS],
            rgb=tuple(float(x) for x in act_rgb[peak_idx]),
            reject_reason="cluster_too_wide",
        )

    cluster_guard = set(cluster)
    cluster_guard.add((cluster[0] - 1) % ACTIVE_LEDS)
    cluster_guard.add((cluster[-1] + 1) % ACTIVE_LEDS)

    max_outside_score = 0.0
    max_outside_val = 0.0
    for i in range(ACTIVE_LEDS):
        if i not in cluster_guard:
            if float(scores[i]) > max_outside_score:
                max_outside_score = float(scores[i])
                max_outside_val = float(vals[i])

    if max_outside_score > stray_ratio * peak_score and max_outside_val > floor_val + min_peak_delta:
        return LedDetection(
            valid=False,
            leading_idx=-1,
            cluster=cluster,
            peak_val=peak_val,
            snr=snr,
            color_sim=float(sims[cluster[-1]]),
            color_ok=oks[cluster[-1]],
            row_color=ROW_COLOR_NAMES[cluster[-1] // GRID_COLS],
            rgb=tuple(float(x) for x in act_rgb[cluster[-1]]),
            reject_reason="ambiguous_multiple_clusters",
        )

    leading_idx = cluster[-1]
    return LedDetection(
        valid=True,
        leading_idx=leading_idx,
        cluster=cluster,
        peak_val=peak_val,
        snr=snr,
        color_sim=float(sims[leading_idx]),
        color_ok=oks[leading_idx],
        row_color=ROW_COLOR_NAMES[leading_idx // GRID_COLS],
        rgb=tuple(float(x) for x in act_rgb[leading_idx]),
        reject_reason="",
    )


def find_peak_centroid(score_map, min_score=35.0):
    blurred = cv2.GaussianBlur(score_map.astype(np.float32), (5, 5), 0)
    peak = float(np.max(blurred))
    if peak < min_score:
        return None, peak
    py, px = np.unravel_index(int(np.argmax(blurred)), blurred.shape)
    mask = (blurred >= 0.55 * peak).astype(np.uint8)
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask)
    label_id = int(labels[py, px])
    if label_id > 0 and label_id < num_labels:
        cx, cy = float(centroids[label_id][0]), float(centroids[label_id][1])
        return (cx, cy), peak
    return (float(px), float(py)), peak


def measure_activity_in_grid(activity_lum, grid_spec):
    h, w = activity_lum.shape[:2]
    rad = max(1, int(round(grid_spec.cell_radius)))
    total = 0.0
    in_bounds = 0
    for r in range(ACTIVE_ROWS):
        for c in range(GRID_COLS):
            cx, cy = grid_spec.cell_center(r, c)
            ix = int(round(cx))
            iy = int(round(cy))
            if 0 <= ix < w and 0 <= iy < h:
                in_bounds += 1
                x0 = max(0, ix - rad)
                x1 = min(w, ix + rad + 1)
                y0 = max(0, iy - rad)
                y1 = min(h, iy + rad + 1)
                total += float(np.mean(activity_lum[y0:y1, x0:x1]))
    if in_bounds < 40:
        return 0.0
    return total / float(ACTIVE_LEDS)


def detect_matrix_grid_in_region(frames_rgb, region_box):
    x0, y0, rw, rh = region_box
    sub_stack = np.stack(
        [f[y0 : y0 + rh, x0 : x0 + rw].astype(np.float32) for f in frames_rgb],
        axis=0,
    )
    persistent = np.percentile(sub_stack, 20.0, axis=0)
    peak_map = np.max(sub_stack, axis=0)
    activity = np.clip(peak_map - persistent, 0.0, 255.0)
    activity_lum = np.max(activity, axis=2)

    blue_score = persistent[:, :, 2] - 0.55 * np.maximum(persistent[:, :, 0], persistent[:, :, 1])
    red_score = persistent[:, :, 0] - 0.55 * np.maximum(persistent[:, :, 1], persistent[:, :, 2])

    b_pt, b_peak = find_peak_centroid(blue_score, min_score=35.0)
    r_pt, r_peak = find_peak_centroid(red_score, min_score=35.0)

    if b_pt is not None and r_pt is not None:
        dist = math.hypot(r_pt[0] - b_pt[0], r_pt[1] - b_pt[1])
        min_dim = float(min(rw, rh))
        if 21.0 <= dist <= 0.96 * min_dim:
            ux = (r_pt[0] - b_pt[0]) / 7.0
            uy = (r_pt[1] - b_pt[1]) / 7.0
            cand_a = GridSpec.from_anchors(b_pt[0], b_pt[1], r_pt[0], r_pt[1], v_up_vec=(uy, -ux), mode="anchor")
            cand_b = GridSpec.from_anchors(b_pt[0], b_pt[1], r_pt[0], r_pt[1], v_up_vec=(-uy, ux), mode="anchor")
            act_a = measure_activity_in_grid(activity_lum, cand_a)
            act_b = measure_activity_in_grid(activity_lum, cand_b)
            chosen_local = cand_a if act_a >= act_b else cand_b
            best_act = max(act_a, act_b)
            if best_act >= 5.0:
                return GridSpec.from_anchors(
                    chosen_local.anchor_blue[0] + x0,
                    chosen_local.anchor_blue[1] + y0,
                    chosen_local.anchor_red[0] + x0,
                    chosen_local.anchor_red[1] + y0,
                    v_up_vec=chosen_local.v_up_vec,
                    mode="anchor",
                )

    max_act = float(np.max(activity_lum))
    if max_act >= 25.0:
        thresh = max(25.0, 0.35 * max_act)
        ys, xs = np.where(activity_lum >= thresh)
        if xs.size >= 16:
            ax0 = int(np.min(xs))
            ax1 = int(np.max(xs))
            ay0 = int(np.min(ys))
            ay1 = int(np.max(ys))
            aw = max(16, ax1 - ax0 + 1)
            ah7 = max(14, ay1 - ay0 + 1)
            row_h = ah7 / 7.0
            col_w = aw / 8.0
            full_h = int(round(ah7 + row_h))
            rx = max(0, int(round(ax0 - 0.1 * col_w)))
            ry = max(0, int(round(ay0 - 0.1 * row_h)))
            rw_fit = min(rw - rx, int(round(aw + 0.2 * col_w)))
            rh_fit = min(rh - ry, int(round(full_h + 0.2 * row_h)))
            return GridSpec.from_roi(x0 + rx, y0 + ry, max(16, rw_fit), max(16, rh_fit), mode="activity_fallback")

    margin_x = max(4, rw // 10)
    margin_y = max(4, rh // 10)
    return GridSpec.from_roi(
        x0 + margin_x,
        y0 + margin_y,
        max(16, rw - 2 * margin_x),
        max(16, rh - 2 * margin_y),
        mode="half_default",
    )


def compute_split_regions(frame_w, frame_h, split_mode="horizontal", ref_side="left"):
    if split_mode == "vertical":
        mid = frame_h // 2
        top_box = (0, 0, frame_w, mid)
        bot_box = (0, mid, frame_w, frame_h - mid)
        if ref_side in ("top", "left"):
            return top_box, bot_box
        return bot_box, top_box
    mid = frame_w // 2
    left_box = (0, 0, mid, frame_h)
    right_box = (mid, 0, frame_w - mid, frame_h)
    if ref_side in ("left", "top"):
        return left_box, right_box
    return right_box, left_box


def load_frames_from_video(video_path, max_frames=None, start_frame=0, frame_stride=1):
    path = Path(video_path)
    if path.is_dir():
        img_files = sorted(
            p for p in path.iterdir() if p.suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp")
        )
        frames = []
        for idx, p in enumerate(img_files):
            if idx < start_frame:
                continue
            if (idx - start_frame) % frame_stride != 0:
                continue
            arr = np.array(Image.open(p).convert("RGB"))
            frames.append((idx, arr))
            if max_frames is not None and len(frames) >= max_frames:
                break
        return frames, 240.0, len(img_files)

    cap = cv2.VideoCapture(str(path))
    if cap.isOpened():
        fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
        total_reported = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
        frames = []
        idx = 0
        while True:
            ok, bgr = cap.read()
            if not ok or bgr is None:
                break
            if idx >= start_frame and ((idx - start_frame) % frame_stride == 0):
                frames.append((idx, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)))
                if max_frames is not None and len(frames) >= max_frames:
                    break
            idx += 1
        cap.release()
        if frames:
            return frames, fps if fps > 0.0 else 240.0, max(total_reported, idx)

    ffmpeg = shutil.which("ffmpeg")
    ffprobe = shutil.which("ffprobe")
    if ffmpeg and ffprobe:
        probe_cmd = [
            ffprobe,
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=width,height,r_frame_rate,nb_frames",
            "-of",
            "json",
            str(path),
        ]
        probe_res = subprocess.run(probe_cmd, capture_output=True, text=True, check=True)
        info = json.loads(probe_res.stdout)["streams"][0]
        w = int(info["width"])
        h = int(info["height"])
        rate_str = info.get("r_frame_rate", "240/1")
        num, den = rate_str.split("/")
        fps = float(num) / max(1.0, float(den))
        raw_cmd = [
            ffmpeg,
            "-v",
            "error",
            "-i",
            str(path),
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-",
        ]
        proc = subprocess.Popen(raw_cmd, stdout=subprocess.PIPE)
        frame_bytes = w * h * 3
        frames = []
        idx = 0
        while True:
            buf = proc.stdout.read(frame_bytes)
            if len(buf) < frame_bytes:
                break
            if idx >= start_frame and ((idx - start_frame) % frame_stride == 0):
                arr = np.frombuffer(buf, dtype=np.uint8).reshape((h, w, 3)).copy()
                frames.append((idx, arr))
                if max_frames is not None and len(frames) >= max_frames:
                    break
            idx += 1
        proc.stdout.close()
        proc.wait()
        return frames, fps, idx

    raise RuntimeError(f"Unable to read video frames from {video_path}")


def compute_latency_stats(latencies_ms):
    if not latencies_ms:
        return {
            "count": 0,
            "mean": None,
            "median": None,
            "std": None,
            "std_sample": None,
            "min": None,
            "max": None,
            "p5": None,
            "p25": None,
            "p50": None,
            "p75": None,
            "p95": None,
            "p99": None,
            "iqr": None,
        }
    arr = np.array(latencies_ms, dtype=np.float64)
    p25 = float(np.percentile(arr, 25))
    p75 = float(np.percentile(arr, 75))
    return {
        "count": int(arr.size),
        "mean": round(float(np.mean(arr)), 4),
        "median": round(float(np.median(arr)), 4),
        "std": round(float(np.std(arr)), 4),
        "std_sample": round(float(np.std(arr, ddof=1)), 4) if arr.size >= 2 else 0.0,
        "min": round(float(np.min(arr)), 4),
        "max": round(float(np.max(arr)), 4),
        "p5": round(float(np.percentile(arr, 5)), 4),
        "p25": round(p25, 4),
        "p50": round(float(np.percentile(arr, 50)), 4),
        "p75": round(p75, 4),
        "p95": round(float(np.percentile(arr, 95)), 4),
        "p99": round(float(np.percentile(arr, 99)), 4),
        "iqr": round(p75 - p25, 4),
    }


def draw_grid_overlay(draw, grid_spec, det, border_color, label_prefix, scale_x=1.0, scale_y=1.0, offset_x=0.0, offset_y=0.0):
    rx, ry, rw, rh = grid_spec.roi
    x0 = offset_x + rx * scale_x
    y0 = offset_y + ry * scale_y
    x1 = offset_x + (rx + rw) * scale_x
    y1 = offset_y + (ry + rh) * scale_y
    draw.rectangle([x0, y0, x1, y1], outline=border_color, width=2)

    for r in range(GRID_ROWS):
        for c in range(GRID_COLS):
            cx, cy = grid_spec.cell_center(r, c)
            px = offset_x + cx * scale_x
            py = offset_y + cy * scale_y
            rad = max(2.0, grid_spec.cell_radius * 0.55 * min(scale_x, scale_y))
            draw.ellipse([px - rad, py - rad, px + rad, py + rad], outline=(90, 90, 90), width=1)

    bx, by = grid_spec.anchor_blue
    ax, ay = offset_x + bx * scale_x, offset_y + by * scale_y
    draw.ellipse([ax - 5, ay - 5, ax + 5, ay + 5], outline=(60, 140, 255), width=2)

    rx_a, ry_a = grid_spec.anchor_red
    arx, ary = offset_x + rx_a * scale_x, offset_y + ry_a * scale_y
    draw.ellipse([arx - 5, ary - 5, arx + 5, ary + 5], outline=(255, 80, 80), width=2)

    if det is not None and det.valid:
        for idx in det.cluster:
            r, c = led_index_to_row_col(idx)
            cx, cy = grid_spec.cell_center(r, c)
            px = offset_x + cx * scale_x
            py = offset_y + cy * scale_y
            is_lead = idx == det.leading_idx
            rad = max(5.0, grid_spec.cell_radius * 1.15 * min(scale_x, scale_y))
            col = (255, 255, 0) if is_lead else (255, 160, 60)
            draw.ellipse([px - rad, py - rad, px + rad, py + rad], outline=col, width=3 if is_lead else 1)
        tag = f"{label_prefix} #{det.leading_idx} ({det.row_color}) cl={det.cluster}"
    else:
        tag = f"{label_prefix} INVALID"
    draw.rectangle([x0, max(0, y0 - 18), x0 + max(180, len(tag) * 7), y0], fill=(15, 15, 20))
    draw.text((x0 + 4, max(0, y0 - 15)), tag, fill=border_color)


def render_crop_panel(frame_rgb, grid_spec, det, title, border_color, panel_size=280):
    h, w = frame_rgb.shape[:2]
    rx, ry, rw, rh = grid_spec.roi
    pad = max(6, int(round(0.08 * max(rw, rh))))
    x0 = max(0, rx - pad)
    y0 = max(0, ry - pad)
    x1 = min(w, rx + rw + pad)
    y1 = min(h, ry + rh + pad)
    crop = frame_rgb[y0:y1, x0:x1]
    if crop.size == 0:
        crop = np.zeros((64, 64, 3), dtype=np.uint8)
    cw, ch = crop.shape[1], crop.shape[0]
    img = Image.fromarray(crop).resize((panel_size, panel_size), Image.NEAREST)
    draw = ImageDraw.Draw(img)
    sx = panel_size / float(max(1, cw))
    sy = panel_size / float(max(1, ch))
    local_grid = GridSpec(
        mode=grid_spec.mode,
        roi=(rx - x0, ry - y0, rw, rh),
        anchor_blue=(grid_spec.anchor_blue[0] - x0, grid_spec.anchor_blue[1] - y0),
        anchor_red=(grid_spec.anchor_red[0] - x0, grid_spec.anchor_red[1] - y0),
        u_vec=grid_spec.u_vec,
        v_up_vec=grid_spec.v_up_vec,
        cell_radius=grid_spec.cell_radius,
    )
    draw_grid_overlay(draw, local_grid, det, border_color, title, scale_x=sx, scale_y=sy)
    return img


def render_verification_png(
    out_png_path,
    rep_frame_rgb,
    rep_entry,
    ref_grid,
    oled_grid,
    ref_det,
    oled_det,
    per_frame,
    stats,
    video_fps,
    step_ms,
):
    canvas_w = 1040
    top_h = 540
    mid_h = 310
    bot_h = 210
    header_h = 56
    canvas_h = header_h + top_h + mid_h + bot_h

    canvas = Image.new("RGB", (canvas_w, canvas_h), (16, 18, 24))
    draw = ImageDraw.Draw(canvas)

    if stats["count"] > 0:
        header_line1 = (
            f"G2G Latency: mean={stats['mean']:.2f}ms  median={stats['median']:.2f}ms  "
            f"std={stats['std']:.2f}ms  p95={stats['p95']:.2f}ms  p99={stats['p99']:.2f}ms  "
            f"min={stats['min']:.2f}ms  max={stats['max']:.2f}ms"
        )
    else:
        header_line1 = "G2G Latency: NO VALID FRAMES DETECTED"
    header_line2 = (
        f"Valid={stats['count']}/{len(per_frame)} frames | FPS={video_fps:.2f} | "
        f"Step={step_ms:.3f}ms (Wrap={ACTIVE_LEDS * step_ms:.1f}ms) | "
        f"ROI=({ref_grid.mode}/{oled_grid.mode})"
    )
    draw.rectangle([0, 0, canvas_w, header_h], fill=(24, 28, 38))
    draw.text((16, 10), header_line1, fill=(130, 255, 180))
    draw.text((16, 30), header_line2, fill=(200, 215, 235))

    fh, fw = rep_frame_rgb.shape[:2]
    max_fw = canvas_w - 32
    max_fh = top_h - 20
    scale = min(max_fw / float(max(1, fw)), max_fh / float(max(1, fh)))
    disp_w = max(1, int(round(fw * scale)))
    disp_h = max(1, int(round(fh * scale)))
    ox = (canvas_w - disp_w) // 2
    oy = header_h + (top_h - disp_h) // 2

    resized_frame = Image.fromarray(rep_frame_rgb).resize((disp_w, disp_h), Image.BILINEAR)
    canvas.paste(resized_frame, (ox, oy))
    draw_grid_overlay(draw, ref_grid, ref_det, (80, 255, 120), "REF", scale_x=scale, scale_y=scale, offset_x=ox, offset_y=oy)
    draw_grid_overlay(draw, oled_grid, oled_det, (80, 220, 255), "OLED", scale_x=scale, scale_y=scale, offset_x=ox, offset_y=oy)

    mid_y = header_h + top_h + 10
    panel_sz = 280
    ref_crop = render_crop_panel(rep_frame_rgb, ref_grid, ref_det, "REF", (80, 255, 120), panel_size=panel_sz)
    oled_crop = render_crop_panel(rep_frame_rgb, oled_grid, oled_det, "OLED", (80, 220, 255), panel_size=panel_sz)
    canvas.paste(ref_crop, (60, mid_y))
    canvas.paste(oled_crop, (canvas_w - 60 - panel_sz, mid_y))

    mid_cx = canvas_w // 2
    info_lines = [
        f"Representative Frame #{rep_entry['frame_idx']}",
        f"REF leading:  #{rep_entry['idx_ref']} ({ref_det.row_color if ref_det else 'N/A'})",
        f"OLED leading: #{rep_entry['idx_oled']} ({oled_det.row_color if oled_det else 'N/A'})",
        f"Delta steps:  {rep_entry['delta_steps']} / {ACTIVE_LEDS}",
        f"Frame G2G:    {rep_entry['latency_ms']:.2f} ms" if rep_entry["latency_ms"] is not None else "Frame G2G:    N/A",
        f"REF cluster:  {rep_entry['ref_cluster']}",
        f"OLED cluster: {rep_entry['oled_cluster']}",
        f"Color check:  REF={rep_entry['ref_color_ok']} OLED={rep_entry['oled_color_ok']}",
    ]
    for i, line in enumerate(info_lines):
        draw.text((mid_cx - 140, mid_y + 30 + i * 26), line, fill=(235, 240, 248))

    plot_x0 = 64
    plot_y0 = header_h + top_h + mid_h + 18
    plot_x1 = canvas_w - 32
    plot_y1 = canvas_h - 32
    draw.rectangle([plot_x0, plot_y0, plot_x1, plot_y1], fill=(10, 12, 16), outline=(80, 90, 110), width=1)
    draw.text((plot_x0 + 8, plot_y0 + 6), "Per-Frame G2G Latency Timeline (ms)", fill=(190, 200, 220))

    valid_pts = [(e["frame_idx"], e["latency_ms"]) for e in per_frame if e["valid"] and e["latency_ms"] is not None]
    if valid_pts:
        f_min = min(p[0] for p in valid_pts)
        f_max = max(p[0] for p in valid_pts)
        l_vals = [p[1] for p in valid_pts]
        y_min = max(0.0, min(l_vals) - 4.0)
        y_max = max(y_min + 8.0, max(l_vals) + 4.0)

        def map_pt(fi, lat):
            tx = (fi - f_min) / float(max(1, f_max - f_min))
            ty = (lat - y_min) / float(max(1e-3, y_max - y_min))
            px = plot_x0 + 8 + tx * (plot_x1 - plot_x0 - 16)
            py = plot_y1 - 8 - ty * (plot_y1 - plot_y0 - 28)
            return px, py

        for ref_val, col, lbl in (
            (stats["mean"], (90, 255, 130), f"mean {stats['mean']:.1f}"),
            (stats["p95"], (255, 180, 60), f"p95 {stats['p95']:.1f}"),
        ):
            if ref_val is not None:
                _, ly = map_pt(f_min, ref_val)
                draw.line([plot_x0 + 1, ly, plot_x1 - 1, ly], fill=col, width=1)
                draw.text((plot_x1 - 88, max(plot_y0 + 4, ly - 12)), lbl, fill=col)

        mapped = [map_pt(fi, lat) for fi, lat in valid_pts]
        if len(mapped) >= 2:
            draw.line(mapped, fill=(70, 190, 255), width=2)
        for px, py in mapped:
            draw.ellipse([px - 2, py - 2, px + 2, py + 2], fill=(160, 235, 255))

        draw.text((8, plot_y0 + 18), f"{y_max:.0f}ms", fill=(160, 170, 185))
        draw.text((8, plot_y1 - 16), f"{y_min:.0f}ms", fill=(160, 170, 185))
        draw.text((plot_x0, plot_y1 + 6), f"Frame {f_min}", fill=(160, 170, 185))
        draw.text((plot_x1 - 70, plot_y1 + 6), f"Frame {f_max}", fill=(160, 170, 185))

    out_path = Path(out_png_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(out_path)
    return str(out_path)


def analyze_frames(
    indexed_frames,
    video_fps=240.0,
    step_ms=DEFAULT_STEP_MS,
    ref_roi=None,
    oled_roi=None,
    ref_anchors=None,
    oled_anchors=None,
    split_mode="horizontal",
    ref_side="left",
    serpentine=False,
    subtract_bg=True,
    min_peak_delta=25.0,
    rel_thresh=0.30,
    max_blur_dots=4,
    require_color_match=False,
    video_path="<memory>",
    total_video_frames=None,
    out_json=None,
    out_png=None,
):
    if not indexed_frames:
        raise ValueError("No frames provided for G2G analysis")

    sample_count = min(len(indexed_frames), 90)
    sample_indices = np.linspace(0, len(indexed_frames) - 1, sample_count, dtype=int)
    sample_rgb = [indexed_frames[int(i)][1] for i in sample_indices]
    fh, fw = indexed_frames[0][1].shape[:2]

    ref_region, oled_region = compute_split_regions(fw, fh, split_mode=split_mode, ref_side=ref_side)

    if ref_anchors is not None:
        ref_grid = GridSpec.from_anchors(*ref_anchors, mode="manual_anchors")
    elif ref_roi is not None:
        ref_grid = GridSpec.from_roi(*ref_roi, mode="manual")
    else:
        ref_grid = detect_matrix_grid_in_region(sample_rgb, ref_region)

    if oled_anchors is not None:
        oled_grid = GridSpec.from_anchors(*oled_anchors, mode="manual_anchors")
    elif oled_roi is not None:
        oled_grid = GridSpec.from_roi(*oled_roi, mode="manual")
    else:
        oled_grid = detect_matrix_grid_in_region(sample_rgb, oled_region)

    ref_cells_all = [sample_grid_cells(rgb, ref_grid) for _, rgb in indexed_frames]
    oled_cells_all = [sample_grid_cells(rgb, oled_grid) for _, rgb in indexed_frames]

    if subtract_bg and len(indexed_frames) >= 5:
        ref_bg = np.percentile(np.stack(ref_cells_all, axis=0), 20.0, axis=0).astype(np.float32)
        oled_bg = np.percentile(np.stack(oled_cells_all, axis=0), 20.0, axis=0).astype(np.float32)
    else:
        ref_bg = None
        oled_bg = None

    per_frame = []
    valid_latencies = []
    ref_dets = []
    oled_dets = []
    ref_color_hits = 0
    oled_color_hits = 0

    for idx_pos, (frame_idx, _) in enumerate(indexed_frames):
        ref_det = detect_active_led(
            ref_cells_all[idx_pos],
            bg_rgb=ref_bg,
            serpentine=serpentine,
            min_peak_delta=min_peak_delta,
            rel_thresh=rel_thresh,
            max_blur_dots=max_blur_dots,
        )
        oled_det = detect_active_led(
            oled_cells_all[idx_pos],
            bg_rgb=oled_bg,
            serpentine=serpentine,
            min_peak_delta=min_peak_delta,
            rel_thresh=rel_thresh,
            max_blur_dots=max_blur_dots,
        )
        ref_dets.append(ref_det)
        oled_dets.append(oled_det)

        reject_reason = ""
        if not ref_det.valid:
            reject_reason = f"ref:{ref_det.reject_reason}"
        elif not oled_det.valid:
            reject_reason = f"oled:{oled_det.reject_reason}"
        elif require_color_match and (not ref_det.color_ok or not oled_det.color_ok):
            reject_reason = "color_mismatch"

        valid = reject_reason == ""
        if valid:
            delta_steps, latency_ms = compute_latency_ms(ref_det.leading_idx, oled_det.leading_idx, step_ms=step_ms)
            valid_latencies.append(latency_ms)
            if ref_det.color_ok:
                ref_color_hits += 1
            if oled_det.color_ok:
                oled_color_hits += 1
        else:
            delta_steps = None
            latency_ms = None

        per_frame.append(
            {
                "frame_idx": int(frame_idx),
                "timestamp_ms": round(1000.0 * frame_idx / max(1.0, float(video_fps)), 3),
                "idx_ref": int(ref_det.leading_idx) if ref_det.valid else None,
                "idx_oled": int(oled_det.leading_idx) if oled_det.valid else None,
                "delta_steps": delta_steps,
                "latency_ms": round(latency_ms, 4) if latency_ms is not None else None,
                "ref_cluster": list(ref_det.cluster),
                "oled_cluster": list(oled_det.cluster),
                "ref_color": ref_det.row_color,
                "oled_color": oled_det.row_color,
                "ref_color_ok": bool(ref_det.color_ok),
                "oled_color_ok": bool(oled_det.color_ok),
                "valid": bool(valid),
                "reject_reason": reject_reason,
            }
        )

    stats = compute_latency_stats(valid_latencies)
    valid_count = stats["count"]

    rep_pos = 0
    if valid_count > 0:
        med = stats["median"]
        best_err = float("inf")
        for i, entry in enumerate(per_frame):
            if entry["valid"] and entry["latency_ms"] is not None:
                err = abs(entry["latency_ms"] - med)
                if err < best_err:
                    best_err = err
                    rep_pos = i

    png_saved = None
    if out_png:
        png_saved = render_verification_png(
            out_png_path=out_png,
            rep_frame_rgb=indexed_frames[rep_pos][1],
            rep_entry=per_frame[rep_pos],
            ref_grid=ref_grid,
            oled_grid=oled_grid,
            ref_det=ref_dets[rep_pos],
            oled_det=oled_dets[rep_pos],
            per_frame=per_frame,
            stats=stats,
            video_fps=video_fps,
            step_ms=step_ms,
        )

    report = {
        "video_path": str(video_path),
        "frame_size": [int(fw), int(fh)],
        "video_fps": round(float(video_fps), 3),
        "frame_count_total": int(total_video_frames if total_video_frames is not None else len(indexed_frames)),
        "analyzed_frames": int(len(indexed_frames)),
        "valid_frames": int(valid_count),
        "rejected_frames": int(len(indexed_frames) - valid_count),
        "step_ms": float(step_ms),
        "active_leds": ACTIVE_LEDS,
        "cycle_ms": round(ACTIVE_LEDS * float(step_ms), 3),
        "ref_grid": ref_grid.to_dict(),
        "oled_grid": oled_grid.to_dict(),
        "color_match_rate_ref": round(ref_color_hits / float(valid_count), 4) if valid_count > 0 else 0.0,
        "color_match_rate_oled": round(oled_color_hits / float(valid_count), 4) if valid_count > 0 else 0.0,
        "representative_frame_idx": int(per_frame[rep_pos]["frame_idx"]),
        "verification_png": png_saved,
        "stats_ms": stats,
        "per_frame": per_frame,
    }

    if out_json:
        out_json_path = Path(out_json)
        out_json_path.parent.mkdir(parents=True, exist_ok=True)
        out_json_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    return report


def analyze_video(
    video_path,
    step_ms=DEFAULT_STEP_MS,
    ref_roi=None,
    oled_roi=None,
    ref_anchors=None,
    oled_anchors=None,
    split_mode="horizontal",
    ref_side="left",
    serpentine=False,
    subtract_bg=True,
    min_peak_delta=25.0,
    rel_thresh=0.30,
    max_blur_dots=4,
    require_color_match=False,
    start_frame=0,
    max_frames=None,
    frame_stride=1,
    out_json=None,
    out_png=None,
):
    frames, fps, total_frames = load_frames_from_video(
        video_path=video_path,
        max_frames=max_frames,
        start_frame=start_frame,
        frame_stride=frame_stride,
    )
    return analyze_frames(
        indexed_frames=frames,
        video_fps=fps,
        step_ms=step_ms,
        ref_roi=ref_roi,
        oled_roi=oled_roi,
        ref_anchors=ref_anchors,
        oled_anchors=oled_anchors,
        split_mode=split_mode,
        ref_side=ref_side,
        serpentine=serpentine,
        subtract_bg=subtract_bg,
        min_peak_delta=min_peak_delta,
        rel_thresh=rel_thresh,
        max_blur_dots=max_blur_dots,
        require_color_match=require_color_match,
        video_path=video_path,
        total_video_frames=total_frames,
        out_json=out_json,
        out_png=out_png,
    )


def print_summary(report):
    stats = report["stats_ms"]
    print(f"Video: {report['video_path']} ({report['frame_size'][0]}x{report['frame_size'][1]} @ {report['video_fps']} fps)")
    print(
        f"Frames: analyzed={report['analyzed_frames']} valid={report['valid_frames']} "
        f"rejected={report['rejected_frames']} | ROI=({report['ref_grid']['mode']}/{report['oled_grid']['mode']})"
    )
    if stats["count"] > 0:
        print(
            f"G2G Latency (ms): mean={stats['mean']:.2f}  median={stats['median']:.2f}  "
            f"std={stats['std']:.2f}  p95={stats['p95']:.2f}  p99={stats['p99']:.2f}  "
            f"min={stats['min']:.2f}  max={stats['max']:.2f}"
        )
        print(
            f"Row-color match: ref={report['color_match_rate_ref'] * 100:.1f}%  "
            f"oled={report['color_match_rate_oled'] * 100:.1f}%"
        )
    else:
        print("G2G Latency (ms): no valid frames detected")
    if report.get("verification_png"):
        print(f"Verification PNG: {report['verification_png']}")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Analyze ESP32-S3 8x8 LED matrix Glass-to-Glass (G2G) latency")
    parser.add_argument("video", help="Input MP4/MOV video file or directory of RGB frame images")
    parser.add_argument("--ref-roi", default=None, help="Manual Reference matrix ROI x,y,w,h")
    parser.add_argument("--oled-roi", default=None, help="Manual Goggles OLED matrix ROI x,y,w,h")
    parser.add_argument("--ref-anchors", default=None, help="Manual Reference Row 7 anchors bx,by,rx,ry")
    parser.add_argument("--oled-anchors", default=None, help="Manual OLED Row 7 anchors bx,by,rx,ry")
    parser.add_argument("--split", choices=("horizontal", "vertical"), default="horizontal")
    parser.add_argument("--ref-side", choices=("left", "right", "top", "bottom"), default="left")
    parser.add_argument("--step-ms", type=float, default=DEFAULT_STEP_MS)
    parser.add_argument("--serpentine", action="store_true")
    parser.add_argument("--no-bg-sub", action="store_true")
    parser.add_argument("--min-peak-delta", type=float, default=25.0)
    parser.add_argument("--rel-thresh", type=float, default=0.30)
    parser.add_argument("--max-blur-dots", type=int, default=4)
    parser.add_argument("--require-color-match", action="store_true")
    parser.add_argument("--start-frame", type=int, default=0)
    parser.add_argument("--max-frames", type=int, default=None)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--out-json", default=None, help="Output JSON report path")
    parser.add_argument("--out-png", default=None, help="Output annotated verification PNG path")
    args = parser.parse_args(argv)

    video_path = Path(args.video)
    stem_base = video_path.parent / video_path.stem if video_path.is_file() else video_path / "g2g_analysis"
    out_json = args.out_json or f"{stem_base}_g2g_report.json"
    out_png = args.out_png or f"{stem_base}_g2g_verify.png"

    report = analyze_video(
        video_path=str(video_path),
        step_ms=args.step_ms,
        ref_roi=parse_roi_arg(args.ref_roi) if args.ref_roi else None,
        oled_roi=parse_roi_arg(args.oled_roi) if args.oled_roi else None,
        ref_anchors=parse_anchors_arg(args.ref_anchors) if args.ref_anchors else None,
        oled_anchors=parse_anchors_arg(args.oled_anchors) if args.oled_anchors else None,
        split_mode=args.split,
        ref_side=args.ref_side,
        serpentine=args.serpentine,
        subtract_bg=not args.no_bg_sub,
        min_peak_delta=args.min_peak_delta,
        rel_thresh=args.rel_thresh,
        max_blur_dots=args.max_blur_dots,
        require_color_match=args.require_color_match,
        start_frame=args.start_frame,
        max_frames=args.max_frames,
        frame_stride=args.stride,
        out_json=out_json,
        out_png=out_png,
    )
    print_summary(report)
    print(f"JSON report: {out_json}")
    return 0 if report["valid_frames"] > 0 else 2


if __name__ == "__main__":
    sys.exit(main())
