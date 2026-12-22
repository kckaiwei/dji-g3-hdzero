import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np
from PIL import Image

TOOL_DIR = Path(__file__).resolve().parent
if str(TOOL_DIR) not in sys.path:
    sys.path.insert(0, str(TOOL_DIR))

import analyze_g2g_matrix as g2g
import pixel8_capture as cap


def render_matrix_into_frame(
    frame_rgb,
    roi,
    active_weights,
    include_anchors=True,
    ambient=6.0,
    bloom_sigma=0.0,
    color_override=None,
):
    x, y, w, h = roi
    cw = w / 8.0
    ch = h / 8.0
    sub = np.full((h, w, 3), ambient, dtype=np.float32)

    def draw_cell(r, c, rgb_color):
        cx = (c + 0.5) * cw
        cy = (r + 0.5) * ch
        rx0 = max(0, int(round(cx - cw * 0.32)))
        rx1 = min(w, int(round(cx + cw * 0.32)))
        ry0 = max(0, int(round(cy - ch * 0.32)))
        ry1 = min(h, int(round(cy + ch * 0.32)))
        sub[ry0:ry1, rx0:rx1] = np.maximum(sub[ry0:ry1, rx0:rx1], rgb_color)

    if include_anchors:
        draw_cell(7, 0, np.array([0.0, 0.0, 255.0], dtype=np.float32))
        draw_cell(7, 7, np.array([255.0, 0.0, 0.0], dtype=np.float32))

    for led_idx, weight in active_weights.items():
        r, c = g2g.led_index_to_row_col(led_idx)
        base_rgb = color_override if color_override is not None else g2g.ROW_EXPECTED_RGB[r]
        scaled = np.clip(base_rgb * float(weight), 0.0, 255.0)
        draw_cell(r, c, scaled)

    if bloom_sigma > 0.0:
        sub = cv2.GaussianBlur(sub, (0, 0), bloom_sigma)

    frame_rgb[y : y + h, x : x + w] = np.clip(sub, 0.0, 255.0).astype(np.uint8)


def generate_synthetic_sequence(
    num_frames=80,
    fps=240.0,
    delay_steps_seq=None,
    start_ref_idx=0,
    frame_size=(640, 360),
    ref_roi=(60, 80, 192, 192),
    oled_roi=(388, 92, 192, 192),
    blur_pattern=None,
    bloom_sigma=1.2,
    noise_std=2.0,
    seed=42,
):
    rng = np.random.default_rng(seed)
    w, h = frame_size
    frames = []
    for fi in range(num_frames):
        t_ms = fi * (1000.0 / fps)
        ref_idx = (start_ref_idx + int(t_ms // g2g.DEFAULT_STEP_MS)) % g2g.ACTIVE_LEDS
        if delay_steps_seq is None:
            delay_steps = 7
        elif callable(delay_steps_seq):
            delay_steps = int(delay_steps_seq(fi))
        else:
            delay_steps = int(delay_steps_seq[fi % len(delay_steps_seq)])
        oled_idx = (ref_idx - delay_steps) % g2g.ACTIVE_LEDS

        frame = np.full((h, w, 3), 8, dtype=np.uint8)
        if blur_pattern is None:
            ref_weights = {ref_idx: 1.0}
            oled_weights = {oled_idx: 1.0}
        else:
            ref_weights = {
                (ref_idx - offset) % g2g.ACTIVE_LEDS: weight
                for offset, weight in blur_pattern
            }
            oled_weights = {
                (oled_idx - offset) % g2g.ACTIVE_LEDS: weight
                for offset, weight in blur_pattern
            }

        render_matrix_into_frame(frame, ref_roi, ref_weights, include_anchors=True, bloom_sigma=bloom_sigma)
        render_matrix_into_frame(frame, oled_roi, oled_weights, include_anchors=True, bloom_sigma=bloom_sigma)

        if noise_std > 0.0:
            noise = rng.normal(0.0, noise_std, size=frame.shape)
            frame = np.clip(frame.astype(np.float32) + noise, 0.0, 255.0).astype(np.uint8)

        frames.append((fi, frame))
    return frames, ref_roi, oled_roi


class TestG2GMatrixAnalyzer(unittest.TestCase):
    def test_constant_delay_14ms_240fps(self):
        frames, ref_roi, oled_roi = generate_synthetic_sequence(
            num_frames=96,
            fps=240.0,
            delay_steps_seq=lambda _: 7,
            start_ref_idx=3,
        )
        report = g2g.analyze_frames(
            frames,
            video_fps=240.0,
            ref_roi=ref_roi,
            oled_roi=oled_roi,
            require_color_match=True,
        )
        self.assertEqual(report["valid_frames"], 96)
        self.assertEqual(report["rejected_frames"], 0)
        self.assertAlmostEqual(report["stats_ms"]["mean"], 14.0, places=4)
        self.assertAlmostEqual(report["stats_ms"]["median"], 14.0, places=4)
        self.assertAlmostEqual(report["stats_ms"]["std"], 0.0, places=4)
        self.assertAlmostEqual(report["color_match_rate_ref"], 1.0, places=4)
        self.assertAlmostEqual(report["color_match_rate_oled"], 1.0, places=4)

    def test_constant_delay_24ms_wraparound_55_to_0(self):
        ref_roi = (40, 60, 192, 192)
        oled_roi = (360, 60, 192, 192)
        frames = []
        ref_indices = [50, 51, 52, 53, 54, 55, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
        for fi, r_idx in enumerate(ref_indices):
            o_idx = (r_idx - 12) % g2g.ACTIVE_LEDS
            frame = np.full((320, 600, 3), 5, dtype=np.uint8)
            render_matrix_into_frame(frame, ref_roi, {r_idx: 1.0}, include_anchors=True)
            render_matrix_into_frame(frame, oled_roi, {o_idx: 1.0}, include_anchors=True)
            frames.append((fi, frame))

        report = g2g.analyze_frames(
            frames,
            video_fps=240.0,
            ref_roi=ref_roi,
            oled_roi=oled_roi,
            subtract_bg=True,
            require_color_match=True,
        )
        self.assertEqual(report["valid_frames"], len(ref_indices))
        self.assertAlmostEqual(report["stats_ms"]["mean"], 24.0, places=4)
        self.assertAlmostEqual(report["stats_ms"]["min"], 24.0, places=4)
        self.assertAlmostEqual(report["stats_ms"]["max"], 24.0, places=4)

        wrap_entry = report["per_frame"][6]
        self.assertEqual(wrap_entry["idx_ref"], 0)
        self.assertEqual(wrap_entry["idx_oled"], 44)
        self.assertEqual(wrap_entry["delta_steps"], 12)
        self.assertAlmostEqual(wrap_entry["latency_ms"], 24.0, places=4)

    def test_multi_dot_exposure_blur_leading_edge_and_wraparound(self):
        ref_roi = (40, 60, 192, 192)
        oled_roi = (360, 60, 192, 192)

        two_dot_blur = [(0, 0.72), (1, 1.0)]
        frames, _, _ = generate_synthetic_sequence(
            num_frames=72,
            fps=240.0,
            delay_steps_seq=lambda _: 9,
            start_ref_idx=48,
            ref_roi=ref_roi,
            oled_roi=oled_roi,
            blur_pattern=two_dot_blur,
            bloom_sigma=0.8,
        )
        report = g2g.analyze_frames(
            frames,
            video_fps=240.0,
            ref_roi=ref_roi,
            oled_roi=oled_roi,
        )
        self.assertEqual(report["valid_frames"], 72)
        self.assertAlmostEqual(report["stats_ms"]["mean"], 18.0, places=4)
        self.assertAlmostEqual(report["stats_ms"]["std"], 0.0, places=4)

        cells = np.zeros((8, 8, 3), dtype=np.float32)
        r54, c54 = g2g.led_index_to_row_col(54)
        r55, c55 = g2g.led_index_to_row_col(55)
        r0, c0 = g2g.led_index_to_row_col(0)
        cells[r54, c54] = g2g.ROW_EXPECTED_RGB[r54] * 0.65
        cells[r55, c55] = g2g.ROW_EXPECTED_RGB[r55] * 1.0
        cells[r0, c0] = g2g.ROW_EXPECTED_RGB[r0] * 0.55

        det = g2g.detect_active_led(cells)
        self.assertTrue(det.valid)
        self.assertEqual(det.cluster, [54, 55, 0])
        self.assertEqual(det.leading_idx, 0)
        self.assertEqual(det.row_color, "R")
        self.assertTrue(det.color_ok)

    def test_row_color_crosscheck_and_rejection_cases(self):
        for row_idx in range(g2g.ACTIVE_ROWS):
            cells = np.zeros((8, 8, 3), dtype=np.float32)
            col_idx = row_idx % g2g.GRID_COLS
            clipped = np.clip(g2g.ROW_EXPECTED_RGB[row_idx] + 35.0, 0.0, 255.0)
            cells[row_idx, col_idx] = clipped
            det = g2g.detect_active_led(cells)
            self.assertTrue(det.valid)
            self.assertEqual(det.leading_idx, row_idx * 8 + col_idx)
            self.assertTrue(det.color_ok)

        dark_cells = np.full((8, 8, 3), 5.0, dtype=np.float32)
        dark_det = g2g.detect_active_led(dark_cells)
        self.assertFalse(dark_det.valid)
        self.assertEqual(dark_det.reject_reason, "low_snr")

        flooded = np.full((8, 8, 3), 240.0, dtype=np.float32)
        flooded_det = g2g.detect_active_led(flooded)
        self.assertFalse(flooded_det.valid)

        wrong_color_cells = np.zeros((8, 8, 3), dtype=np.float32)
        wrong_color_cells[0, 3] = np.array([0.0, 0.0, 255.0], dtype=np.float32)
        wrong_det = g2g.detect_active_led(wrong_color_cells)
        self.assertTrue(wrong_det.valid)
        self.assertFalse(wrong_det.color_ok)

    def test_auto_anchor_roi_detection_without_manual_roi(self):
        frames, _, _ = generate_synthetic_sequence(
            num_frames=100,
            fps=240.0,
            delay_steps_seq=lambda _: 11,
            start_ref_idx=10,
            frame_size=(640, 360),
            ref_roi=(36, 68, 208, 208),
            oled_roi=(376, 84, 192, 192),
            bloom_sigma=1.0,
            noise_std=1.5,
        )
        report = g2g.analyze_frames(
            frames,
            video_fps=240.0,
            ref_roi=None,
            oled_roi=None,
            require_color_match=True,
        )
        self.assertEqual(report["ref_grid"]["mode"], "anchor")
        self.assertEqual(report["oled_grid"]["mode"], "anchor")
        self.assertEqual(report["valid_frames"], 100)
        self.assertAlmostEqual(report["stats_ms"]["mean"], 22.0, places=4)
        self.assertAlmostEqual(report["stats_ms"]["median"], 22.0, places=4)

    def test_end_to_end_mp4_analysis_and_verification_png(self):
        jitter_steps = [8, 9, 9, 10, 9, 8, 9, 10]
        frames, ref_roi, oled_roi = generate_synthetic_sequence(
            num_frames=64,
            fps=240.0,
            delay_steps_seq=jitter_steps,
            start_ref_idx=40,
            frame_size=(640, 360),
            ref_roi=(56, 72, 192, 192),
            oled_roi=(380, 72, 192, 192),
            bloom_sigma=1.0,
            noise_std=1.0,
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            mp4_path = tmp / "synthetic_240fps.mp4"
            out_json = tmp / "report.json"
            out_png = tmp / "verify.png"

            writer = cv2.VideoWriter(
                str(mp4_path),
                cv2.VideoWriter_fourcc(*"mp4v"),
                240.0,
                (640, 360),
            )
            self.assertTrue(writer.isOpened())
            for _, rgb in frames:
                writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            writer.release()

            probe = cap.probe_video_metadata(mp4_path)
            self.assertEqual(probe["width"], 640)
            self.assertEqual(probe["height"], 360)
            self.assertAlmostEqual(probe["container_fps"], 240.0, delta=1.0)
            self.assertEqual(probe["frame_count"], 64)

            report = g2g.analyze_video(
                video_path=str(mp4_path),
                out_json=str(out_json),
                out_png=str(out_png),
            )
            self.assertTrue(out_json.exists())
            self.assertTrue(out_png.exists())

            loaded = json.loads(out_json.read_text(encoding="utf-8"))
            self.assertEqual(loaded["valid_frames"], 64)
            self.assertAlmostEqual(loaded["stats_ms"]["mean"], 18.0, places=3)
            self.assertAlmostEqual(loaded["stats_ms"]["median"], 18.0, places=3)
            self.assertAlmostEqual(loaded["stats_ms"]["min"], 16.0, places=3)
            self.assertAlmostEqual(loaded["stats_ms"]["max"], 20.0, places=3)
            self.assertGreaterEqual(loaded["stats_ms"]["p95"], 18.0)
            self.assertGreaterEqual(loaded["stats_ms"]["p99"], 18.0)

            with Image.open(out_png) as img:
                self.assertEqual(img.mode, "RGB")
                self.assertGreater(img.size[0], 600)
                self.assertGreater(img.size[1], 600)


class TestPixel8AdbSafetyAndProbing(unittest.TestCase):
    SAMPLE_ADB_LIST = (
        "List of devices attached\n"
        "987654321ABCDEF        device product:e3t_zv902 model:Android_NATIVE_on_E3T_zv902 device:e3t_zv902 transport_id:1\n"
        "PIXEL8PRO_TEST_01         device product:husky model:Pixel_8_Pro device:husky transport_id:2\n"
    )

    def test_adb_filter_excludes_blocked_serial_and_selects_pixel8_pro(self):
        parsed = cap.parse_adb_devices_output(self.SAMPLE_ADB_LIST)
        self.assertEqual(len(parsed), 2)

        safe = cap.filter_safe_devices(parsed)
        self.assertEqual(len(safe), 1)
        self.assertEqual(safe[0].serial, "PIXEL8PRO_TEST_01")

        selected = cap.select_pixel_device(parsed)
        self.assertEqual(selected.serial, "PIXEL8PRO_TEST_01")
        self.assertEqual(selected.model, "Pixel_8_Pro")

    def test_adb_refuses_blocked_serial_explicit_and_when_only_device(self):
        only_blocked = cap.parse_adb_devices_output(
            "List of devices attached\n"
            "987654321ABCDEF        device product:e3t_zv902 model:Android_NATIVE_on_E3T_zv902 device:e3t_zv902 transport_id:1\n"
        )
        self.assertEqual(cap.filter_safe_devices(only_blocked), [])
        with self.assertRaises(RuntimeError):
            cap.select_pixel_device(only_blocked)

        with self.assertRaises(ValueError):
            cap.assert_serial_allowed("987654321ABCDEF")
        with self.assertRaises(ValueError):
            cap.assert_serial_allowed("987654321abcdef")

        with mock.patch("subprocess.run") as mock_run:
            with self.assertRaises(ValueError):
                cap.run_adb("adb.exe", "987654321ABCDEF", ["shell", "id"])
            mock_run.assert_not_called()

    def test_mp4_android_capture_fps_atom_parser(self):
        payload = b"\x00\x00\x00\x20mdta" + b"com.android.capture.fps" + b"\x00\x00\x00\x10data" + struct.pack(">IIf", 23, 0, 240.0)
        with tempfile.TemporaryDirectory() as tmpdir:
            fake_mp4 = Path(tmpdir) / "slowmo.mp4"
            fake_mp4.write_bytes(payload)
            fps = cap.extract_mp4_android_capture_fps(fake_mp4)
            self.assertAlmostEqual(fps, 240.0, places=3)

    def test_esp32_focus_lock_flash_record_and_off_sequence(self):
        events = []

        class FakeEsp:
            def set_focus_led(self):
                events.append("esp:focus_1led")
                return "MODE: FOCUS_LED"

            def set_mode_cmd(self, pat="2"):
                events.append(f"esp:pattern_{pat}")
                return "MODE: WALK_2MS"

            def set_off(self):
                events.append("esp:off")
                return "MODE: OFF"

        status_seq = iter(
            [
                {"status": "focusing"},
                {"status": "focus_locked", "locked_focus_diopters": 2.71, "af_locked": True, "af_state": 4},
                {"status": "recording"},
                {"status": "done", "output_path": "/sdcard/Movies/g2g_capture/test.mp4"},
            ]
        )

        def fake_run_adb(_adb, _serial, args, check=True, timeout=60):
            if "am" in args and "start" in args:
                if cap.ACTION_FOCUS_LOCK in args:
                    events.append("adb:focus_lock")
                elif cap.ACTION_CAPTURE in args:
                    events.append("adb:capture")
                    self.assertIn("locked_focus_diopters", args)
                    idx = args.index("locked_focus_diopters")
                    self.assertEqual(args[idx + 1], "2.7100")
            if args and args[0] == "pull":
                Path(args[2]).write_bytes(b"fake_mp4")
            return mock.MagicMock(returncode=0, stdout="", stderr="")

        with tempfile.TemporaryDirectory() as tmpdir:
            with (
                mock.patch.object(cap, "ensure_apk_installed"),
                mock.patch.object(cap, "wake_device_if_asleep"),
                mock.patch.object(cap, "run_adb", side_effect=fake_run_adb),
                mock.patch.object(cap, "read_device_status_json", side_effect=lambda *_: next(status_seq)),
                mock.patch.object(cap, "remote_file_size", return_value=1234),
                mock.patch.object(cap, "probe_video_metadata", return_value={"width": 1920, "height": 1080, "frame_count": 480, "container_fps": 240.0, "effective_fps": 240.0}),
            ):
                res = cap.capture_via_apk(
                    adb_path="adb.exe",
                    serial="PIXEL8PRO_TEST_01",
                    out_dir=tmpdir,
                    duration_sec=2,
                    auto_focus=True,
                    esp_controller=FakeEsp(),
                    esp_pattern="2",
                )
        self.assertEqual(
            events,
            ["esp:focus_1led", "adb:focus_lock", "esp:pattern_2", "adb:capture", "esp:off"],
        )
        self.assertEqual(res["focus_telemetry"]["locked_focus_diopters"], 2.71)

    def test_esp32_led_always_turns_off_on_capture_error(self):
        events = []

        class FakeEsp:
            def set_focus_led(self):
                events.append("esp:focus_1led")

            def set_mode_cmd(self, pat="2"):
                events.append(f"esp:pattern_{pat}")

            def set_off(self):
                events.append("esp:off")

        with tempfile.TemporaryDirectory() as tmpdir:
            with (
                mock.patch.object(cap, "ensure_apk_installed"),
                mock.patch.object(cap, "wake_device_if_asleep"),
                mock.patch.object(cap, "run_adb", return_value=mock.MagicMock(returncode=0, stdout="", stderr="")),
                mock.patch.object(cap, "read_device_status_json", return_value={"status": "error", "message": "boom"}),
            ):
                with self.assertRaises(RuntimeError):
                    cap.capture_via_apk(
                        adb_path="adb.exe",
                        serial="PIXEL8PRO_TEST_01",
                        out_dir=tmpdir,
                        duration_sec=2,
                        auto_focus=True,
                        esp_controller=FakeEsp(),
                    )
        self.assertEqual(events, ["esp:focus_1led", "esp:off"])

    def test_esp32_dim_brightness_command_precedes_pattern_and_always_turns_off(self):
        events = []

        class FakeEsp:
            def set_focus_led(self):
                events.append("esp:focus_1led")

            def set_mode_cmd(self, pat="2"):
                events.append(f"esp:cmd_{pat}")

            def set_off(self):
                events.append("esp:off")

        status_seq = iter(
            [
                {"status": "focus_locked", "locked_focus_diopters": 4.06, "af_locked": True, "af_state": 4},
                {"status": "done", "output_path": "/sdcard/Movies/g2g_capture/dim.mp4"},
            ]
        )

        def fake_run_adb(_adb, _serial, args, check=True, timeout=60):
            if args and args[0] == "pull":
                Path(args[2]).write_bytes(b"fake_mp4")
            return mock.MagicMock(returncode=0, stdout="", stderr="")

        with tempfile.TemporaryDirectory() as tmpdir:
            with (
                mock.patch.object(cap, "ensure_apk_installed"),
                mock.patch.object(cap, "wake_device_if_asleep"),
                mock.patch.object(cap, "run_adb", side_effect=fake_run_adb),
                mock.patch.object(cap, "read_device_status_json", side_effect=lambda *_: next(status_seq)),
                mock.patch.object(cap, "remote_file_size", return_value=1234),
                mock.patch.object(cap, "probe_video_metadata", return_value={"width": 1920, "height": 1080, "frame_count": 720, "container_fps": 240.0, "effective_fps": 240.0}),
            ):
                cap.capture_via_apk(
                    adb_path="adb.exe",
                    serial="PIXEL8PRO_TEST_01",
                    out_dir=tmpdir,
                    duration_sec=3,
                    auto_focus=True,
                    esp_controller=FakeEsp(),
                    esp_pattern="d",
                    esp_brightness_cmd="m",
                )
        self.assertEqual(events, ["esp:focus_1led", "esp:cmd_m", "esp:cmd_d", "esp:off"])

    def test_manual_locked_focus_diopters_skips_af_and_passes_diopter(self):
        events = []

        class FakeEsp:
            def set_focus_led(self):
                events.append("esp:focus_1led")

            def set_mode_cmd(self, pat="2"):
                events.append(f"esp:cmd_{pat}")

            def set_off(self):
                events.append("esp:off")

        def fake_run_adb(_adb, _serial, args, check=True, timeout=60):
            if "am" in args and "start" in args:
                if cap.ACTION_FOCUS_LOCK in args:
                    events.append("adb:focus_lock")
                elif cap.ACTION_CAPTURE in args:
                    events.append("adb:capture")
                    self.assertIn("locked_focus_diopters", args)
                    idx = args.index("locked_focus_diopters")
                    self.assertEqual(args[idx + 1], "2.9000")
            if args and args[0] == "pull":
                Path(args[2]).write_bytes(b"fake_mp4")
            return mock.MagicMock(returncode=0, stdout="", stderr="")

        with tempfile.TemporaryDirectory() as tmpdir:
            with (
                mock.patch.object(cap, "ensure_apk_installed"),
                mock.patch.object(cap, "wake_device_if_asleep"),
                mock.patch.object(cap, "run_adb", side_effect=fake_run_adb),
                mock.patch.object(cap, "read_device_status_json", return_value={"status": "done", "output_path": "/sdcard/Movies/g2g_capture/locked.mp4"}),
                mock.patch.object(cap, "remote_file_size", return_value=1234),
                mock.patch.object(cap, "probe_video_metadata", return_value={"width": 1920, "height": 1080, "frame_count": 720, "container_fps": 240.0, "effective_fps": 240.0}),
            ):
                cap.capture_via_apk(
                    adb_path="adb.exe",
                    serial="PIXEL8PRO_TEST_01",
                    out_dir=tmpdir,
                    duration_sec=3,
                    auto_focus=False,
                    focus_diopters=2.9,
                    esp_controller=FakeEsp(),
                    esp_pattern="d",
                    esp_brightness_cmd="5",
                )
        self.assertEqual(events, ["esp:cmd_5", "esp:cmd_d", "adb:capture", "esp:off"])


class TestPerLedLockInAttribution(unittest.TestCase):
    def test_synthetic_56_led_walk_exact_delay_and_json_report(self):
        import per_led_g2g

        fps = 240.0
        n_frames = 360
        true_delay_ms = 14.0
        hold_ms = 16.0
        w, h = 640, 360
        ref_roi = (360, 60, 560, 260)
        oled_roi = (60, 60, 260, 260)

        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            mp4_path = tmp / "synth_walk56.mp4"
            out_json = tmp / "synth_perled.json"
            out_png = tmp / "synth_perled.png"

            writer = cv2.VideoWriter(
                str(mp4_path),
                cv2.VideoWriter_fourcc(*"mp4v"),
                fps,
                (w, h),
            )
            self.assertTrue(writer.isOpened())

            def led_pos(roi, r, c):
                x0, y0, x1, y1 = roi
                px = x0 + 30 + c * 20
                py = y0 + 30 + r * 20
                return px, py

            for fi in range(n_frames):
                t_ms = fi * 1000.0 / fps
                img = np.full((h, w, 3), 18, dtype=np.uint8)
                k_ref = int(t_ms / 2.0) % 56
                rr, rc = divmod(k_ref, 8)
                col_rgb = tuple(int(round(ch * 220)) for ch in per_led_g2g.ROW_CHANNELS[rr])
                col_bgr = (max(col_rgb[2], 60 if rr == 6 else 0), max(col_rgb[1], 60 if rr == 6 else 0), max(col_rgb[0], 60 if rr == 6 else 0))
                if rr == 6:
                    col_bgr = (210, 210, 210)
                cv2.circle(img, led_pos(ref_roi, rr, rc), 5, col_bgr, -1)

                for r in range(7):
                    for c in range(8):
                        k = r * 8 + c
                        phase = (t_ms - true_delay_ms - k * 2.0) % 112.0
                        if 0.0 <= phase < hold_ms:
                            c_rgb = per_led_g2g.ROW_CHANNELS[r]
                            if r == 6:
                                c_bgr = (180, 180, 180)
                            else:
                                c_bgr = (int(c_rgb[2] * 200), int(c_rgb[1] * 200), int(c_rgb[0] * 200))
                            cv2.circle(img, led_pos(oled_roi, r, c), 4, c_bgr, -1)
                writer.write(img)
            writer.release()

            report = per_led_g2g.analyze_per_led(
                mp4_path=str(mp4_path),
                ref_roi=ref_roi,
                oled_roi=oled_roi,
                out_json=str(out_json),
                out_png=str(out_png),
            )
            self.assertTrue(out_json.exists())
            self.assertTrue(out_png.exists())
            self.assertGreaterEqual(report["locked_leds"], 50)
            self.assertTrue(report["valid_quality_gate"])
            self.assertEqual(report["sampling_mode"], "subpx_saddle4_debloom")
            self.assertAlmostEqual(report["mid_edge_rise50_ms"], true_delay_ms, delta=2.5)
            self.assertAlmostEqual(report["hold_fwhm_ms"], hold_ms, delta=3.5)

    def test_synthetic_56_led_walk_rejects_heavy_white_row_bloom(self):
        import per_led_g2g

        fps = 240.0
        n_frames = 360
        true_delay_ms = 22.0
        hold_ms = 22.0
        H_img, W_img = 160, 160
        pitch = 14.0
        ox, oy = 30.0, 30.0

        src_q = np.array([[0.0, 0.0], [7.0, 0.0], [7.0, 6.0], [0.0, 6.0]], dtype=np.float32)
        dst_q = np.array(
            [
                [ox, oy],
                [ox + 7.0 * pitch, oy],
                [ox + 7.0 * pitch, oy + 6.0 * pitch],
                [ox, oy + 6.0 * pitch],
            ],
            dtype=np.float32,
        )
        H_mat = cv2.getPerspectiveTransform(src_q, dst_q)
        centers = np.zeros((7, 8, 2), dtype=np.float32)
        for r in range(7):
            for c in range(8):
                centers[r, c] = [ox + c * pitch, oy + r * pitch]

        yy, xx = np.mgrid[0:H_img, 0:W_img].astype(np.float32)
        ref_frames = np.full((n_frames, H_img, W_img, 3), 10, dtype=np.uint8)
        oled_frames = np.full((n_frames, H_img, W_img, 3), 10, dtype=np.uint8)

        for fi in range(n_frames):
            t_ms = fi * 1000.0 / fps
            k_ref = int(t_ms / 2.0) % 56
            rr, rc = divmod(k_ref, 8)
            c_rgb = per_led_g2g.ROW_CHANNELS[rr]
            col_ref = (210, 210, 210) if rr == 6 else tuple(int(ch * 210) for ch in c_rgb)
            cv2.circle(ref_frames[fi], (int(centers[rr, rc, 0]), int(centers[rr, rc, 1])), 3, col_ref, -1)

            canvas = np.full((H_img, W_img, 3), 10.0, dtype=np.float32)
            for r in range(7):
                for c in range(8):
                    k = r * 8 + c
                    phase = (t_ms - true_delay_ms - k * 2.0) % 112.0
                    if 0.0 <= phase < hold_ms:
                        px, py = centers[r, c]
                        if r == 6:
                            dot = 32.0 * np.exp(-((xx - px) ** 2 + (yy - py) ** 2) / (2.0 * 1.8 * 1.8))
                            halo = 38.0 * np.exp(-((xx - px) ** 2 / (2.0 * 44.0 * 44.0) + (yy - py) ** 2 / (2.0 * 16.0 * 16.0)))
                            canvas += (dot + halo)[:, :, None]
                        else:
                            cr = per_led_g2g.ROW_CHANNELS[r]
                            dot = 180.0 * np.exp(-((xx - px) ** 2 + (yy - py) ** 2) / (2.0 * 2.2 * 2.2))
                            canvas += dot[:, :, None] * np.array(cr, dtype=np.float32)[None, None, :]
            oled_frames[fi] = np.clip(canvas, 0.0, 255.0).astype(np.uint8)

        med_ref = np.median(ref_frames.astype(np.float32), axis=0)
        med_oled = np.median(oled_frames.astype(np.float32), axis=0)
        s_ref = per_led_g2g.sample_per_led_series(ref_frames, med_ref, centers, radius=2)

        s_legacy = per_led_g2g.sample_per_led_series(oled_frames, med_oled, centers, radius=1)
        s_legacy = np.maximum(s_legacy - np.median(s_legacy.reshape(56, -1), axis=0)[None, None, :], 0.0)
        res_legacy, _ = per_led_g2g.measure_per_led_impulse_latency(s_ref, s_legacy, fps)

        s_deb = per_led_g2g.sample_per_led_series_debloomed(oled_frames, med_oled, H_mat)
        s_deb = np.maximum(s_deb - np.median(s_deb.reshape(56, -1), axis=0)[None, None, :], 0.0)
        res_deb, _ = per_led_g2g.measure_per_led_impulse_latency(s_ref, s_deb, fps)

        leg_slope = float(res_legacy[6, 7, 1] - res_legacy[6, 0, 1])
        deb_slope = float(res_deb[6, 7, 1] - res_deb[6, 0, 1])
        self.assertLess(leg_slope, -6.0)
        self.assertGreater(deb_slope, -3.5)
        self.assertEqual(int(np.sum(~np.isnan(res_deb[:, :, 1]))), 56)
        self.assertAlmostEqual(float(np.median(res_deb[6, :, 1])), true_delay_ms, delta=2.5)
        self.assertAlmostEqual(float(res_deb[6, 7, 1]), true_delay_ms, delta=3.0)
        self.assertLess(float(res_legacy[6, 7, 1]), float(res_deb[6, 7, 1]) - 1.5)
        self.assertLess(leg_slope, deb_slope - 3.0)


class TestPreflightCalibrationAndStabilization(unittest.TestCase):
    def test_tuning_step_selection_handles_bfi_focus_bloom_and_dark(self):
        import bench_preflight_calibrate as bpc

        ev_bfi_soft = {
            "failed_checks": ["zero_bfi_ok", "focus_sharp_ok"],
            "metrics": {"dark_bar_frac": 0.14, "oled_sharpness_lap": 42.0},
        }
        act1 = bpc.choose_next_tuning_step(ev_bfi_soft, "5", 250, 2.7)
        self.assertTrue(act1["reapply_oled_bright"])
        self.assertTrue(act1["run_focus_sweep"])

        ev_bloom = {
            "failed_checks": ["bloom_ok", "clipping_ok"],
            "metrics": {"dark_bar_frac": 0.0, "oled_sharpness_lap": 150.0},
        }
        act2 = bpc.choose_next_tuning_step(ev_bloom, "5", 250, 2.7)
        self.assertEqual(act2["esp_brightness"], "3")
        self.assertEqual(act2["iso"], 250)

        ev_dark = {
            "failed_checks": ["exposure_range_ok", "snr_ok"],
            "metrics": {"dark_bar_frac": 0.0, "oled_sharpness_lap": 150.0},
        }
        act3 = bpc.choose_next_tuning_step(ev_dark, "5", 250, 2.7)
        self.assertEqual(act3["iso"], 400)

    def test_discover_rois_and_stabilization_gate_on_synthetic_mp4(self):
        import bench_preflight_calibrate as bpc
        import per_led_g2g

        fps = 240.0
        n_frames = 320
        true_delay_ms = 18.0
        hold_ms = 16.0
        w, h = 640, 360
        ref_roi = (380, 60, 580, 260)
        oled_roi = (60, 60, 260, 260)

        with tempfile.TemporaryDirectory() as tmpdir:
            mp4_path = Path(tmpdir) / "synth_preflight.mp4"
            writer = cv2.VideoWriter(str(mp4_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
            self.assertTrue(writer.isOpened())
            for fi in range(n_frames):
                t_ms = fi * 1000.0 / fps
                img = np.full((h, w, 3), 16, dtype=np.uint8)
                rr, rc = divmod(int(t_ms / 2.0) % 56, 8)
                c_rgb = per_led_g2g.ROW_CHANNELS[rr]
                c_bgr = (210, 210, 210) if rr == 6 else (int(c_rgb[2] * 210), int(c_rgb[1] * 210), int(c_rgb[0] * 210))
                cv2.circle(img, (ref_roi[0] + 30 + rc * 18, ref_roi[1] + 30 + rr * 18), 4, c_bgr, -1)
                for r in range(7):
                    for c in range(8):
                        phase = (t_ms - true_delay_ms - (r * 8 + c) * 2.0) % 112.0
                        if 0.0 <= phase < hold_ms:
                            cr = per_led_g2g.ROW_CHANNELS[r]
                            cb = (180, 180, 180) if r == 6 else (int(cr[2] * 190), int(cr[1] * 190), int(cr[0] * 190))
                            cv2.circle(img, (oled_roi[0] + 30 + c * 18, oled_roi[1] + 30 + r * 18), 4, cb, -1)
                writer.write(img)
            writer.release()

            rois = bpc.discover_active_rois_from_mp4(mp4_path, existing_ref=None, existing_oled=None, pad=24)
            self.assertIsNotNone(rois["ref_roi"])
            self.assertIsNotNone(rois["oled_roi"])
            ev = bpc.evaluate_probe_image_quality(
                mp4_path,
                tuple(rois["ref_roi"]),
                tuple(rois["oled_roi"]),
                min_oled_sharpness=20.0,
            )
            self.assertTrue(ev["stabilized"], f"failed_checks={ev['failed_checks']}")
            self.assertTrue(ev["checks"]["hdzero_no_dji_blue_bg_ok"])
            self.assertLessEqual(ev["metrics"]["dark_bar_frac"], 0.04)
            self.assertGreaterEqual(ev["per_led_report"]["locked_leds"], 50)

    def test_detect_dji_blue_standby_bg_rejects_blue_wallpaper_and_passes_live_hdzero(self):
        import bench_preflight_calibrate as bpc

        h, w = 160, 160
        blue_frames = np.full((30, h, w, 3), 2, dtype=np.uint8)
        yy, xx = np.ogrid[:h, :w]
        eye_mask = (xx - w // 2) ** 2 + (yy - h // 2) ** 2 <= 62 ** 2
        blue_frames[:, eye_mask, 0] = 6
        blue_frames[:, eye_mask, 1] = 85
        blue_frames[:, eye_mask, 2] = 120
        res_blue = bpc.detect_dji_blue_standby_bg(blue_frames)
        self.assertTrue(res_blue["detected"])
        self.assertGreater(res_blue["blue_bg_frac"], 0.35)
        self.assertGreater(res_blue["blue_of_lit_frac"], 0.90)

        live_frames = np.full((30, h, w, 3), 14, dtype=np.uint8)
        live_frames[:, 120:130, 20:30, :] = [5, 10, 220]
        res_live = bpc.detect_dji_blue_standby_bg(live_frames)
        self.assertFalse(res_live["detected"])
        self.assertLess(res_live["blue_bg_frac"], 0.05)

    def test_validate_g3_hdzero_live_rejects_stopped_runner_and_uncleared_gfx0(self):
        import bench_preflight_calibrate as bpc

        with mock.patch.object(
            bpc,
            "read_g3_runner_fingerprint",
            return_value={
                "adb_rc": 0,
                "pid": 0,
                "runner_md5": "abc",
                "gfx0_cleared": "missing",
                "gfx0_cleared_count": 0,
                "plane4_enabled": False,
                "plane6_enabled": True,
                "cmdline": "",
            },
        ):
            with self.assertRaises(RuntimeError) as ctx:
                bpc.validate_g3_hdzero_live("adb.exe", "987654321ABCDEF")
            self.assertIn("AUDIT_REJECTED", str(ctx.exception))
            self.assertIn("hdzero_runner_not_running", str(ctx.exception))
            self.assertIn("dji_blue_bg_gfx0_not_cleared", str(ctx.exception))

        with mock.patch.object(
            bpc,
            "read_g3_runner_fingerprint",
            return_value={
                "adb_rc": 0,
                "pid": 1234,
                "runner_md5": "abc",
                "gfx0_cleared": "2",
                "gfx0_cleared_count": 2,
                "plane4_enabled": True,
                "plane6_enabled": True,
                "cmdline": "lightbridge_dev_runner",
            },
        ), mock.patch.object(bpc.rvg, "check_g3_live_stream", return_value=60):
            fp, fps_est = bpc.validate_g3_hdzero_live("adb.exe", "987654321ABCDEF")
            self.assertEqual(fp["pid"], 1234)
            self.assertEqual(fps_est, 60)

    def test_esp32_rom_download_watchdog_reset_recovery(self):
        events = []

        class FakeSerialPort:
            def __init__(self):
                self.port = None
                self.baudrate = 115200
                self.timeout = 0.3
                self.write_timeout = 1.0
                self.dtr = False
                self.rts = False
                self.is_open = False
                self.calls = 0

            def open(self):
                self.is_open = True
                events.append(("open", self.dtr, self.rts))

            def close(self):
                self.is_open = False
                events.append(("close",))

            def reset_input_buffer(self):
                pass

            def write(self, data):
                self.calls += 1
                events.append(("write", data))
                return len(data)

            def flush(self):
                pass

            def read(self, _n):
                if self.calls == 1:
                    return b"ESP-ROM:esp32s3-20210327\r\nwaiting for download\r\n"
                return b"STATE: OFF DIM_LEVEL=38\r\n"

        class FakeRom:
            RTC_CNTL_OPTION1_REG = 0x6000812C
            RTC_CNTL_FORCE_DOWNLOAD_BOOT_MASK = 1

            def __init__(self, port, baud):
                self._port = mock.MagicMock(is_open=True)
                events.append(("rom_init", port, baud))

            def connect(self, mode):
                events.append(("rom_connect", mode))

            def write_reg(self, addr, val, mask):
                events.append(("rom_write_reg", addr, val, mask))

            def watchdog_reset(self):
                events.append(("rom_watchdog_reset",))

        fake_ser = FakeSerialPort()
        fake_esptool_mod = mock.MagicMock(ESP32S3ROM=FakeRom)
        with (
            mock.patch.dict(sys.modules, {"serial": mock.MagicMock(Serial=lambda: fake_ser), "esptool.targets.esp32s3": fake_esptool_mod}),
            mock.patch.object(cap.time, "sleep"),
        ):
            ctrl = cap.Esp32MatrixController("COM6")
            reply = ctrl.send_cmd("?")
        self.assertEqual(reply, "STATE: OFF DIM_LEVEL=38")
        self.assertIn(("rom_connect", "no_reset"), events)
        self.assertIn(("rom_watchdog_reset",), events)
        for ev in events:
            if ev[0] == "open":
                self.assertTrue(ev[1])
                self.assertFalse(ev[2])

    def test_discover_rois_3_region_dual_goggle_comparison_layout(self):
        import bench_preflight_calibrate as bpc
        import per_led_g2g

        fps = 240.0
        n_frames = 324
        w, h = 1920, 1080
        dji_roi = (160, 520, 340, 700)
        ref_roi = (870, 450, 1050, 630)
        comp_roi = (1450, 710, 1630, 890)

        with tempfile.TemporaryDirectory() as tmpdir:
            mp4_path = Path(tmpdir) / "synth_3region.mp4"
            writer = cv2.VideoWriter(str(mp4_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
            self.assertTrue(writer.isOpened())
            for fi in range(n_frames):
                t_ms = fi * 1000.0 / fps
                img = np.full((h, w, 3), 12, dtype=np.uint8)
                rr, rc = divmod(int(t_ms / 2.0) % 56, 8)
                c_rgb = per_led_g2g.ROW_CHANNELS[rr]
                c_bgr = (230, 230, 230) if rr == 6 else (int(c_rgb[2] * 230), int(c_rgb[1] * 230), int(c_rgb[0] * 230))
                cv2.circle(img, (ref_roi[0] + 30 + rc * 18, ref_roi[1] + 30 + rr * 18), 4, c_bgr, -1)
                for roi, delay_ms, scale in ((dji_roi, 12.5, 150), (comp_roi, 20.8, 140)):
                    for r in range(7):
                        for c in range(8):
                            phase = (t_ms - delay_ms - (r * 8 + c) * 2.0) % 112.0
                            if 0.0 <= phase < 16.0:
                                cr = per_led_g2g.ROW_CHANNELS[r]
                                cb = (scale, scale, scale) if r == 6 else (int(cr[2] * scale), int(cr[1] * scale), int(cr[0] * scale))
                                cv2.circle(img, (roi[0] + 30 + c * 18, roi[1] + 30 + r * 18), 4, cb, -1)
                writer.write(img)
            writer.release()

            rois = bpc.discover_active_rois_from_mp4(mp4_path, existing_ref=None, existing_oled=None, existing_comp=None, pad=20)
            self.assertEqual(rois["detected_count"], 3)
            self.assertIsNotNone(rois["oled_roi"])
            self.assertIsNotNone(rois["ref_roi"])
            self.assertIsNotNone(rois["comp_roi"])
            cx_oled = 0.5 * (rois["oled_roi"][0] + rois["oled_roi"][2])
            cx_ref = 0.5 * (rois["ref_roi"][0] + rois["ref_roi"][2])
            cx_comp = 0.5 * (rois["comp_roi"][0] + rois["comp_roi"][2])
            self.assertLess(cx_oled, cx_ref)
            self.assertLess(cx_ref, cx_comp)
            rep_dji = per_led_g2g.analyze_per_led(mp4_path, ref_roi=tuple(rois["ref_roi"]), oled_roi=tuple(rois["oled_roi"]), debloom=True)
            rep_comp = per_led_g2g.analyze_per_led(mp4_path, ref_roi=tuple(rois["ref_roi"]), oled_roi=tuple(rois["comp_roi"]), debloom=True)
            self.assertGreaterEqual(rep_dji["locked_leds"], 48)
            self.assertGreaterEqual(rep_comp["locked_leds"], 48)
            self.assertLess(rep_dji["mid_edge_rise50_ms"], rep_comp["mid_edge_rise50_ms"] - 4.0)

    def test_analyze_dark_to_full_white_flash_subframe_accuracy_and_zones(self):
        import per_led_g2g

        fps = 240.0
        n_frames = 960
        w, h = 640, 360
        oled_roi = (40, 60, 220, 240)
        ref_roi = (380, 60, 560, 240)

        flash_starts_ms = [150.0, 643.0, 1150.0, 1673.0, 2180.0, 2689.0, 3200.0]
        flash_on_dur_ms = 230.0
        delays_zone_ms = (15.2, 19.2, 23.2)

        def step_level(t_ms, delay_ms):
            best = 0.0
            for t0 in flash_starts_ms:
                dt = t_ms - (t0 + delay_ms)
                if -2.0 <= dt < flash_on_dur_ms + 4.0:
                    up = np.clip((dt + 2.0) / 4.0, 0.0, 1.0)
                    dn = np.clip((flash_on_dur_ms + 2.0 - dt) / 4.0, 0.0, 1.0)
                    best = max(best, float(min(up, dn)))
            return best

        with tempfile.TemporaryDirectory() as tmpdir:
            mp4_path = Path(tmpdir) / "synth_dark_to_white_flash.mp4"
            out_json = Path(tmpdir) / "flash_report.json"
            out_png = Path(tmpdir) / "flash_verify.png"
            writer = cv2.VideoWriter(str(mp4_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
            self.assertTrue(writer.isOpened())
            for fi in range(n_frames):
                t_ms = fi * 1000.0 / fps
                img = np.full((h, w, 3), 10, dtype=np.uint8)
                rl = step_level(t_ms, 0.0)
                rv = int(round(10 + 235 * (rl ** (1.0 / 2.2))))
                img[ref_roi[1] + 24:ref_roi[3] - 24, ref_roi[0] + 24:ref_roi[2] - 24] = (rv, rv, rv)

                oy0, oy1 = oled_roi[1] + 24, oled_roi[3] - 24
                ox0, ox1 = oled_roi[0] + 24, oled_roi[2] - 24
                bh = (oy1 - oy0) // 3
                for zi, zd in enumerate(delays_zone_ms):
                    ol = step_level(t_ms, zd)
                    ov = int(round(12 + 210 * (ol ** (1.0 / 2.2))))
                    ya = oy0 + zi * bh
                    yb = oy1 if zi == 2 else (oy0 + (zi + 1) * bh)
                    img[ya:yb, ox0:ox1] = (ov, ov, ov)
                writer.write(img)
            writer.release()

            rep = per_led_g2g.analyze_dark_to_white_flash(
                mp4_path=str(mp4_path),
                ref_roi=ref_roi,
                oled_roi=oled_roi,
                out_json=str(out_json),
                out_png=str(out_png),
            )
            self.assertTrue(rep["valid_quality_gate"])
            self.assertEqual(rep["valid_flashes"], len(flash_starts_ms))
            self.assertAlmostEqual(rep["rise50_median_ms"], 19.2, delta=1.0)
            self.assertLess(rep["zones_r50_median_ms"]["top_third"], rep["zones_r50_median_ms"]["mid_third"] - 2.0)
            self.assertLess(rep["zones_r50_median_ms"]["mid_third"], rep["zones_r50_median_ms"]["bot_third"] - 2.0)
            self.assertTrue(out_json.exists())
            self.assertTrue(out_png.exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
