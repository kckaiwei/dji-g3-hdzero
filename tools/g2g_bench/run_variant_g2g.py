import argparse
import json
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

TOOL_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOL_DIR.parent.parent
CAPTURE_SCRIPT = TOOL_DIR / "pixel8_capture.py"
_WORKSPACE_ADB = REPO_ROOT / "platform-tools" / "adb.exe"
DEFAULT_ADB = str(_WORKSPACE_ADB) if _WORKSPACE_ADB.exists() else str(Path.home() / "AppData/Local/Android/Sdk/platform-tools/adb.exe")
DEFAULT_G3_SERIAL = "987654321ABCDEF"


def run_g3_shell(adb_path, g3_serial, cmd, timeout=30):
    proc = subprocess.run(
        [adb_path, "-s", g3_serial, "shell", cmd],
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    return proc.returncode, proc.stdout.strip(), proc.stderr.strip()


def read_plane4_frame_cnt(adb_path, g3_serial):
    rc, out, _ = run_g3_shell(
        adb_path,
        g3_serial,
        "cat /proc/display/plane | grep -A 4 'plane 4 - video' | head -n 5",
    )
    if rc != 0:
        return None, out
    if "actually enabled" not in out:
        return -1, out
    m = re.search(r"frame cnt:\s*(\d+)", out)
    return (int(m.group(1)) if m else -1), out


def check_g3_live_stream(adb_path, g3_serial):
    fc1, raw1 = read_plane4_frame_cnt(adb_path, g3_serial)
    if fc1 is None:
        raise RuntimeError(f"Goggles 3 ({g3_serial}) unreachable over ADB")
    if fc1 < 0:
        raise RuntimeError(f"Goggles 3 plane 4 is NOT active (start live HDZero stream first):\n{raw1}")
    time.sleep(1.0)
    fc2, raw2 = read_plane4_frame_cnt(adb_path, g3_serial)
    if fc2 is None or fc2 <= fc1:
        raise RuntimeError(f"Goggles 3 plane 4 frame cnt did not advance ({fc1} -> {fc2}):\n{raw2}")
    return fc2 - fc1


def set_g3_oled_brightness(adb_path, g3_serial, value):
    rc, out, err = run_g3_shell(
        adb_path,
        g3_serial,
        f"/system/bin/seeya_bright_v2.sh {int(value)} >/dev/null",
        timeout=90,
    )
    return rc, out, err


def check_g3_panel_temp(adb_path, g3_serial):
    rc, out, _ = run_g3_shell(
        adb_path,
        g3_serial,
        "/system/bin/test_panel_temp.sh",
        timeout=60,
    )
    temps = [int(x) for x in re.findall(r"(?:left|right):(\d+)|temperature is\s+(\d+)", out) for x in (x if isinstance(x, tuple) else (x,)) if x]
    max_t = max(temps) if temps else None
    return rc, max_t, out


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Turnkey 1-command Optical Per-LED G2G Latency Benchmark for DJI Goggles 3 variants"
    )
    parser.add_argument("--variant", required=True, help="Variant/branch tag (e.g. r18_base, p1_ceva, p2_bandrace)")
    parser.add_argument("--duration-sec", type=int, default=3, help="Capture duration in seconds (default: 3)")
    parser.add_argument("--adb", default=DEFAULT_ADB, help="Path to adb.exe")
    parser.add_argument("--g3-serial", default=DEFAULT_G3_SERIAL, help="Goggles 3 ADB serial for plane4 & OLED brightness")
    parser.add_argument("--pixel-serial", default=None, help="Optional explicit Pixel 8 Pro ADB serial")
    parser.add_argument("--esp-port", default=None, help="Optional explicit ESP32-S3 COM port")
    parser.add_argument("--bright-val", type=int, default=693, help="G3 Seeya OLED bench brightness (max 693 = 99%)")
    parser.add_argument("--restore-bright", type=int, default=185, help="G3 Seeya OLED restore brightness on exit")
    parser.add_argument("--keep-bright", action="store_true", help="Keep 99% OLED brightness after capture (for back-to-back sweeps)")
    parser.add_argument("--no-g3-bright", action="store_true", help="Skip G3 OLED brightness adjustment")
    parser.add_argument("--skip-g3-check", action="store_true", help="Skip G3 plane 4 live-frame check")
    parser.add_argument("--max-panel-temp-c", type=int, default=55, help="Safety abort if Seeya OLED exceeds this temp (C)")
    parser.add_argument("--out-dir", default=str(TOOL_DIR / "captures"), help="Output directory for MP4/JSON/PNG")
    parser.add_argument("--scorecard-jsonl", default=str(TOOL_DIR / "captures" / "variant_g2g_scorecard.jsonl"))
    parser.add_argument("--extra-capture-args", nargs=argparse.REMAINDER, default=[])
    args = parser.parse_args(argv)

    safe_tag = re.sub(r"[^A-Za-z0-9._-]+", "_", args.variant.strip())
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    mp4_name = f"{safe_tag}_{stamp}_g2g.mp4"
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    g3_fps_est = None
    panel_max_c = None
    bright_changed = False

    if not args.skip_g3_check:
        g3_fps_est = check_g3_live_stream(args.adb, args.g3_serial)
        print(f"[G3] plane 4 LIVE (~{g3_fps_est} frames/s advancing)")

    try:
        if not args.no_g3_bright:
            _, panel_max_c, _ = check_g3_panel_temp(args.adb, args.g3_serial)
            if panel_max_c is not None and panel_max_c > args.max_panel_temp_c:
                raise RuntimeError(
                    f"G3 OLED panel temp {panel_max_c}C exceeds safety cap {args.max_panel_temp_c}C"
                )
            bright_changed = True
            rc_b, out_b, _ = set_g3_oled_brightness(args.adb, args.g3_serial, args.bright_val)
            if rc_b != 0:
                raise RuntimeError(f"Failed setting G3 OLED brightness={args.bright_val}: {out_b}")
            print(f"[G3] OLED brightness set to {args.bright_val}/700 (temp={panel_max_c}C)")
            time.sleep(0.3)

        cmd = [
            sys.executable,
            str(CAPTURE_SCRIPT),
            "--adb",
            args.adb,
            "--duration-sec",
            str(args.duration_sec),
            "--out-dir",
            str(out_dir),
            "--output-name",
            mp4_name,
            "--analyze",
            "--analyzer",
            "per-led",
        ]
        if args.pixel_serial:
            cmd += ["--serial", args.pixel_serial]
        if args.esp_port:
            cmd += ["--esp-port", args.esp_port]
        if args.extra_capture_args:
            cmd += args.extra_capture_args

        proc = subprocess.run(cmd)
        if proc.returncode != 0:
            raise RuntimeError(f"pixel8_capture.py exited with rc={proc.returncode}")
    finally:
        if bright_changed and not args.keep_bright:
            set_g3_oled_brightness(args.adb, args.g3_serial, args.restore_bright)
            print(f"[G3] OLED brightness restored to {args.restore_bright}/700")

    report_path = out_dir / f"{Path(mp4_name).stem}_perled_report.json"
    meta_path = out_dir / f"{Path(mp4_name).stem}.capture_meta.json"
    if not report_path.exists():
        raise RuntimeError(f"Expected per-LED JSON report missing: {report_path}")

    report = json.loads(report_path.read_text(encoding="utf-8"))
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    dt = meta.get("device_telemetry", {})
    record = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "variant": args.variant,
        "mp4": str(out_dir / mp4_name),
        "report_json": str(report_path),
        "verify_png": report.get("verify_png"),
        "g3_plane4_fps_est": g3_fps_est,
        "g3_panel_temp_c": panel_max_c,
        "focus_diopters": dt.get("actual_focus_diopters"),
        "measured_fps": dt.get("measured_sensor_fps"),
        "exposure_us": dt.get("actual_exposure_us"),
        "iso": dt.get("actual_iso"),
        "locked_leds": report.get("locked_leds"),
        "total_leds": report.get("total_leds"),
        "median_snr_sigma": report.get("median_snr_sigma"),
        "first_photon_rise25_ms": report.get("first_photon_rise25_ms"),
        "mid_edge_rise50_ms": report.get("mid_edge_rise50_ms"),
        "rise50_std_ms": report.get("rise50_std_ms"),
        "peak_ms": report.get("peak_ms"),
        "hold_fwhm_ms": report.get("hold_fwhm_ms"),
        "r6_top_r50_ms": report.get("row_summary", {}).get("R6", {}).get("r50_median_ms"),
        "r0_bot_r50_ms": report.get("row_summary", {}).get("R0", {}).get("r50_median_ms"),
        "valid_quality_gate": report.get("valid_quality_gate"),
    }

    sc_path = Path(args.scorecard_jsonl)
    sc_path.parent.mkdir(parents=True, exist_ok=True)
    with sc_path.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(record) + "\n")

    print("\n=== VARIANT G2G SCORECARD ROW ===")
    print(
        f"| `{record['variant']}` | `{record['first_photon_rise25_ms']} ms` | "
        f"`{record['mid_edge_rise50_ms']} ms` (±`{record['rise50_std_ms']}`) | "
        f"`{record['r6_top_r50_ms']}` / `{record['r0_bot_r50_ms']} ms` | "
        f"`{record['peak_ms']} ms` / `{record['hold_fwhm_ms']} ms` | "
        f"`{record['locked_leds']}/{record['total_leds']}` (`{record['median_snr_sigma']}σ`) | "
        f"`{'PASS' if record['valid_quality_gate'] else 'FAIL'}` |"
    )
    print(f"Scorecard appended: {sc_path}")
    return 0 if record["valid_quality_gate"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
