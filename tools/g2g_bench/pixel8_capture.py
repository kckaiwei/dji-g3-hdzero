import argparse
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

import cv2

TOOL_DIR = Path(__file__).resolve().parent
REPO_ROOT = TOOL_DIR.parent.parent
APP_PACKAGE = "com.glassline.g2gcapture"
APP_ACTIVITY = f"{APP_PACKAGE}/.CaptureActivity"
APP_RECEIVER = f"{APP_PACKAGE}/.CaptureBroadcastReceiver"
ACTION_CAPTURE = f"{APP_PACKAGE}.ACTION_CAPTURE"
ACTION_FOCUS_LOCK = f"{APP_PACKAGE}.ACTION_FOCUS_LOCK"
DEFAULT_APK_PATH = TOOL_DIR / "android_app" / "build" / "pixel8_g2g_capture-debug.apk"
DEVICE_STATUS_JSON = f"/sdcard/Android/data/{APP_PACKAGE}/files/last_capture.json"
DEVICE_APK_MOVIES_DIR = "/sdcard/Movies/g2g_capture"
DEVICE_CAMERA_DCIM_DIR = "/sdcard/DCIM/Camera"

BLOCKED_SERIALS = frozenset(("987654321ABCDEF",))
BLOCKED_TOKENS = ("987654321abcdef", "e3t", "zv902", "native_on_e3t")
PIXEL_TOKENS = (
    "pixel",
    "husky",
    "shiba",
    "caiman",
    "komodo",
    "tokay",
    "cheetah",
    "panther",
    "akita",
    "felix",
    "google",
)


@dataclass
class AdbDevice:
    serial: str
    state: str
    product: str = ""
    model: str = ""
    device: str = ""
    transport_id: str = ""

    def is_blocked(self):
        if self.serial.strip().upper() in BLOCKED_SERIALS:
            return True
        combined = f"{self.serial} {self.product} {self.model} {self.device}".lower()
        return any(tok in combined for tok in BLOCKED_TOKENS)

    def is_pixel_like(self):
        combined = f"{self.product} {self.model} {self.device}".lower()
        return any(tok in combined for tok in PIXEL_TOKENS)


def assert_serial_allowed(serial):
    if serial is None or not str(serial).strip():
        raise ValueError("ADB target serial must be explicitly provided and non-empty")
    norm = str(serial).strip().upper()
    if norm in BLOCKED_SERIALS:
        raise ValueError(f"Refusing ADB command to blocked device serial: {serial}")


def parse_adb_devices_output(text):
    devices = []
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if not line or line.startswith("List of devices") or line.startswith("*"):
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        serial = parts[0]
        state = parts[1]
        kv = {}
        for tok in parts[2:]:
            if ":" in tok:
                k, v = tok.split(":", 1)
                kv[k] = v
        devices.append(
            AdbDevice(
                serial=serial,
                state=state,
                product=kv.get("product", ""),
                model=kv.get("model", ""),
                device=kv.get("device", ""),
                transport_id=kv.get("transport_id", ""),
            )
        )
    return devices


def filter_safe_devices(devices):
    return [d for d in devices if not d.is_blocked()]


def select_pixel_device(devices, requested_serial=None):
    if requested_serial:
        assert_serial_allowed(requested_serial)
        safe = filter_safe_devices(devices)
        for d in safe:
            if d.serial == requested_serial:
                if d.state != "device":
                    raise RuntimeError(f"Requested device {d.serial} is not ready (state={d.state})")
                return d
        raise RuntimeError(f"Requested safe device serial '{requested_serial}' not found")

    safe = [d for d in filter_safe_devices(devices) if d.state == "device"]
    if not safe:
        raise RuntimeError("No authorized Pixel/Android capture phone found (blocked devices are excluded)")
    for d in safe:
        if "pixel_8_pro" in d.model.lower() or "husky" in d.product.lower() or "husky" in d.device.lower():
            return d
    for d in safe:
        if d.is_pixel_like():
            return d
    return safe[0]


def find_adb(explicit_adb=None):
    candidates = []
    if explicit_adb:
        candidates.append(Path(explicit_adb))
    exe = "adb.exe" if os.name == "nt" else "adb"
    candidates.append(REPO_ROOT / "platform-tools" / exe)
    for env_key in ("ANDROID_HOME", "ANDROID_SDK_ROOT"):
        val = os.environ.get(env_key)
        if val:
            candidates.append(Path(val) / "platform-tools" / exe)
    candidates.append(Path.home() / "AppData" / "Local" / "Android" / "Sdk" / "platform-tools" / exe)
    candidates.append(Path.home() / "AppData/Local/Android/Sdk/platform-tools" / exe)
    in_path = shutil.which("adb")
    if in_path:
        candidates.append(Path(in_path))

    for cand in candidates:
        if cand.exists():
            return str(cand.resolve())
    raise RuntimeError("adb executable not found")


def list_all_adb_devices(adb_path):
    res = subprocess.run([adb_path, "devices", "-l"], capture_output=True, text=True, check=True)
    return parse_adb_devices_output(res.stdout)


def run_adb(adb_path, serial, args, check=True, timeout=60):
    assert_serial_allowed(serial)
    cmd = [adb_path, "-s", serial] + [str(a) for a in args]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    if check and res.returncode != 0:
        raise RuntimeError(
            f"ADB command failed (rc={res.returncode}): {' '.join(cmd)}\n"
            f"stdout={res.stdout.strip()}\nstderr={res.stderr.strip()}"
        )
    return res


def extract_mp4_android_capture_fps(file_path):
    data = Path(file_path).read_bytes()
    needle = b"com.android.capture.fps"
    idx = data.find(needle)
    if idx < 0:
        return None
    window = data[idx : idx + 256]
    data_pos = window.find(b"data")
    if data_pos >= 0 and data_pos + 16 <= len(window):
        type_code = struct.unpack(">I", window[data_pos + 4 : data_pos + 8])[0]
        if type_code == 23:
            fps_val = struct.unpack(">f", window[data_pos + 12 : data_pos + 16])[0]
            if 10.0 <= fps_val <= 2000.0:
                return round(float(fps_val), 3)
        if type_code == 24 and data_pos + 20 <= len(window):
            fps_val = struct.unpack(">d", window[data_pos + 12 : data_pos + 20])[0]
            if 10.0 <= fps_val <= 2000.0:
                return round(float(fps_val), 3)
    m = re.search(rb"com\.android\.capture\.fps.{0,40}?(\d{2,4}(?:\.\d+)?)", window, re.DOTALL)
    if m:
        return round(float(m.group(1)), 3)
    return None


def probe_video_metadata(video_path):
    path = Path(video_path)
    info = {
        "path": str(path.resolve()),
        "size_bytes": path.stat().st_size if path.exists() else 0,
        "width": 0,
        "height": 0,
        "container_fps": 0.0,
        "frame_count": 0,
        "duration_sec": 0.0,
        "android_capture_fps_tag": None,
        "effective_fps": 0.0,
        "probe_backend": "",
    }
    if not path.exists():
        return info

    info["android_capture_fps_tag"] = extract_mp4_android_capture_fps(path)

    ffprobe = shutil.which("ffprobe")
    if ffprobe:
        try:
            res = subprocess.run(
                [
                    ffprobe,
                    "-v",
                    "error",
                    "-select_streams",
                    "v:0",
                    "-show_entries",
                    "stream=width,height,avg_frame_rate,r_frame_rate,nb_frames,duration",
                    "-of",
                    "json",
                    str(path),
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            st = json.loads(res.stdout)["streams"][0]
            info["width"] = int(st.get("width") or 0)
            info["height"] = int(st.get("height") or 0)
            rate_str = st.get("avg_frame_rate") or st.get("r_frame_rate") or "0/1"
            num, den = rate_str.split("/")
            info["container_fps"] = round(float(num) / max(1.0, float(den)), 3)
            if st.get("nb_frames") and str(st["nb_frames"]).isdigit():
                info["frame_count"] = int(st["nb_frames"])
            if st.get("duration"):
                info["duration_sec"] = round(float(st["duration"]), 4)
            info["probe_backend"] = "ffprobe"
        except Exception:
            pass

    if info["container_fps"] <= 0.0 or info["frame_count"] <= 0:
        cap = cv2.VideoCapture(str(path))
        if cap.isOpened():
            info["width"] = info["width"] or int(cap.get(cv2.CAP_PROP_FRAME_WIDTH) or 0)
            info["height"] = info["height"] or int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT) or 0)
            cv_fps = float(cap.get(cv2.CAP_PROP_FPS) or 0.0)
            cv_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
            if info["container_fps"] <= 0.0:
                info["container_fps"] = round(cv_fps, 3)
            if info["frame_count"] <= 0:
                info["frame_count"] = cv_frames
            if info["duration_sec"] <= 0.0 and info["container_fps"] > 0.0 and info["frame_count"] > 0:
                info["duration_sec"] = round(info["frame_count"] / info["container_fps"], 4)
            info["probe_backend"] = info["probe_backend"] or "cv2"
            cap.release()

    info["effective_fps"] = (
        info["android_capture_fps_tag"]
        if (info["android_capture_fps_tag"] and info["android_capture_fps_tag"] > info["container_fps"])
        else info["container_fps"]
    )
    return info


def is_package_installed(adb_path, serial, package_name):
    res = run_adb(adb_path, serial, ["shell", "pm", "path", package_name], check=False)
    return res.returncode == 0 and "package:" in res.stdout


def ensure_apk_installed(adb_path, serial, apk_path, force_install=False, auto_build=True):
    apk = Path(apk_path)
    if not apk.exists() and auto_build:
        build_script = TOOL_DIR / "android_app" / "build_apk.py"
        if build_script.exists():
            subprocess.run([sys.executable, str(build_script), "--out", str(apk)], check=True)
    if not apk.exists():
        raise FileNotFoundError(f"Companion APK not found at {apk}; build it with android_app/build_apk.py")

    if force_install or not is_package_installed(adb_path, serial, APP_PACKAGE):
        remote_tmp = "/data/local/tmp/pixel8_g2g_capture.apk"
        run_adb(adb_path, serial, ["push", str(apk), remote_tmp], timeout=60)
        try:
            inst = run_adb(adb_path, serial, ["shell", "pm", "install", "-r", "-t", remote_tmp], check=False, timeout=120)
            if inst.returncode != 0 or "Success" not in inst.stdout:
                run_adb(adb_path, serial, ["install", "--no-incremental", "-r", "-t", str(apk)], timeout=120)
        finally:
            run_adb(adb_path, serial, ["shell", "rm", "-f", remote_tmp], check=False)
    run_adb(adb_path, serial, ["shell", "pm", "grant", APP_PACKAGE, "android.permission.CAMERA"], check=False)


def wake_device_if_asleep(adb_path, serial):
    res = run_adb(adb_path, serial, ["shell", "dumpsys", "power"], check=False)
    if "mWakefulness=Asleep" in res.stdout or "mWakefulness=Dozing" in res.stdout:
        run_adb(adb_path, serial, ["shell", "input", "keyevent", "KEYCODE_WAKEUP"], check=False)
        time.sleep(0.4)


def read_device_status_json(adb_path, serial):
    res = run_adb(adb_path, serial, ["shell", "cat", DEVICE_STATUS_JSON], check=False)
    if res.returncode != 0 or not res.stdout.strip():
        return None
    try:
        return json.loads(res.stdout.strip())
    except json.JSONDecodeError:
        return None


def list_remote_mp4s(adb_path, serial, remote_dir):
    res = run_adb(
        adb_path,
        serial,
        ["shell", "ls", "-1t", remote_dir],
        check=False,
    )
    if res.returncode != 0:
        return []
    files = []
    for line in res.stdout.splitlines():
        name = line.strip()
        if name.lower().endswith(".mp4"):
            files.append(f"{remote_dir.rstrip('/')}/{name}")
    return files


def remote_file_size(adb_path, serial, remote_path):
    res = run_adb(adb_path, serial, ["shell", "stat", "-c", "%s", remote_path], check=False)
    if res.returncode == 0 and res.stdout.strip().isdigit():
        return int(res.stdout.strip())
    return -1


def find_esp32_port(explicit_port=None):
    if explicit_port:
        return str(explicit_port).strip()
    try:
        import serial.tools.list_ports as list_ports
    except ImportError:
        return None
    for port in list_ports.comports():
        vid = getattr(port, "vid", None)
        pid = getattr(port, "pid", None)
        hwid = (getattr(port, "hwid", "") or "").upper()
        if (vid == 0x303A and pid == 0x1001) or ("VID:PID=303A:1001" in hwid) or ("VID_303A&PID_1001" in hwid):
            return port.device
    for port in list_ports.comports():
        vid = getattr(port, "vid", None)
        hwid = (getattr(port, "hwid", "") or "").upper()
        if vid == 0x303A or "303A" in hwid:
            return port.device
    return None


class Esp32MatrixController:
    def __init__(self, port, baudrate=115200, timeout=0.3, write_timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.write_timeout = write_timeout
        self._ser = None
        self._recovered_once = False

    def open(self):
        if self._ser is not None and self._ser.is_open:
            return
        import serial

        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baudrate
        ser.timeout = self.timeout
        ser.write_timeout = self.write_timeout
        ser.dtr = True
        ser.rts = False
        ser.open()
        time.sleep(0.15)
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
        self._ser = ser

    def close(self):
        if self._ser is not None:
            try:
                if self._ser.is_open:
                    self._ser.close()
            finally:
                self._ser = None

    def recover_from_rom_download(self):
        self.close()
        try:
            from esptool.targets.esp32s3 import ESP32S3ROM
        except Exception:
            ESP32S3ROM = None
        if ESP32S3ROM is not None:
            for before in ("no_reset", "usb_reset"):
                rom = None
                try:
                    rom = ESP32S3ROM(str(self.port), self.baudrate)
                    rom.connect(before)
                    rom.write_reg(
                        rom.RTC_CNTL_OPTION1_REG,
                        0,
                        rom.RTC_CNTL_FORCE_DOWNLOAD_BOOT_MASK,
                    )
                    rom.watchdog_reset()
                    break
                except Exception:
                    continue
                finally:
                    if rom is not None:
                        p = getattr(rom, "_port", None)
                        if p is not None and getattr(p, "is_open", False):
                            try:
                                p.close()
                            except Exception:
                                pass
        time.sleep(1.2)
        last_exc = None
        for _ in range(6):
            try:
                self.open()
                return
            except Exception as exc:
                last_exc = exc
                time.sleep(0.35)
        if last_exc is not None:
            raise last_exc

    def _send_cmd_once(self, cmd_char, wait_sec=0.12):
        self.open()
        payload = str(cmd_char)[0].encode("ascii")
        self._ser.write(payload)
        self._ser.flush()
        if wait_sec > 0.0:
            time.sleep(wait_sec)
        try:
            raw = self._ser.read(512)
        except Exception:
            raw = b""
        return raw.decode("utf-8", errors="replace").strip()

    def send_cmd(self, cmd_char, wait_sec=0.12):
        ch = str(cmd_char)[0]
        try:
            text = self._send_cmd_once(ch, wait_sec=wait_sec)
        except Exception:
            if self._recovered_once:
                raise
            self._recovered_once = True
            self.recover_from_rom_download()
            return self._send_cmd_once(ch, wait_sec=wait_sec)
        needs_recover = (
            ("waiting for download" in text)
            or ("DOWNLOAD(USB" in text)
            or (ch == "?" and not text)
        )
        if needs_recover and not self._recovered_once:
            self._recovered_once = True
            self.recover_from_rom_download()
            return self._send_cmd_once(ch, wait_sec=wait_sec)
        return text

    def set_off(self):
        return self.send_cmd("0", wait_sec=0.08)

    def set_focus_led(self):
        return self.send_cmd("c", wait_sec=0.12)

    def set_walk_2ms(self):
        return self.send_cmd("2", wait_sec=0.08)

    def set_mode_cmd(self, pattern="2"):
        ch = str(pattern).strip()[:1] if pattern else "2"
        return self.send_cmd(ch, wait_sec=0.08)

    def query_state(self):
        return self.send_cmd("?", wait_sec=0.12)

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb):
        try:
            self.set_off()
        except Exception:
            pass
        self.close()
        return False


def capture_via_apk(
    adb_path,
    serial,
    out_dir,
    apk_path=DEFAULT_APK_PATH,
    install_apk=False,
    duration_sec=4,
    fps=240,
    width=1920,
    height=1080,
    exposure_us=1000,
    iso=800,
    focus_m=0.40,
    bitrate=35000000,
    output_name=None,
    trigger="activity",
    auto_focus=True,
    focus_timeout_ms=3000,
    focus_diopters=None,
    esp_controller=None,
    esp_pattern="2",
    esp_brightness_cmd=None,
    esp_color_cmd=None,
):
    ensure_apk_installed(adb_path, serial, apk_path=apk_path, force_install=install_apk, auto_build=True)
    wake_device_if_asleep(adb_path, serial)

    run_adb(adb_path, serial, ["shell", "rm", "-f", DEVICE_STATUS_JSON], check=False)
    run_adb(adb_path, serial, ["shell", "am", "force-stop", APP_PACKAGE], check=False)
    time.sleep(0.2)

    if not output_name:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_name = f"pixel8_g2g_{stamp}_{fps}fps.mp4"

    focus_telemetry = None
    locked_focus_diopters = float(focus_diopters) if focus_diopters is not None else None
    status = None

    try:
        if auto_focus and locked_focus_diopters is None:
            if esp_controller is not None:
                esp_controller.set_focus_led()

            focus_extras = [
                "--ez", "focus_lock_only", "true",
                "--ez", "auto_record", "false",
                "--ez", "finish_after", "false",
                "--ez", "reset_focus_lock", "true",
                "--ei", "focus_timeout_ms", str(int(focus_timeout_ms)),
                "--ei", "fps", str(int(fps)),
                "--ei", "width", str(int(width)),
                "--ei", "height", str(int(height)),
                "--ef", "focus_m", f"{float(focus_m):.3f}",
            ]
            if trigger == "broadcast":
                focus_cmd = ["shell", "am", "broadcast", "-a", ACTION_FOCUS_LOCK, "-n", APP_RECEIVER] + focus_extras
            else:
                focus_cmd = ["shell", "am", "start", "-W", "-n", APP_ACTIVITY, "-a", ACTION_FOCUS_LOCK] + focus_extras
            run_adb(adb_path, serial, focus_cmd, timeout=30)

            focus_deadline = time.time() + max(5.0, float(focus_timeout_ms) / 1000.0 + 4.0)
            while time.time() < focus_deadline:
                st = read_device_status_json(adb_path, serial)
                if st is not None:
                    if st.get("status") == "focus_locked":
                        focus_telemetry = st
                        val = st.get("locked_focus_diopters")
                        if val is not None and float(val) >= 0.0:
                            locked_focus_diopters = float(val)
                        break
                    if st.get("status") == "error":
                        raise RuntimeError(f"Companion APK focus lock failed: {st}")
                time.sleep(0.2)
            if focus_telemetry is None:
                raise RuntimeError("Timed out waiting for companion APK 1-LED focus lock")

        if esp_controller is not None:
            if esp_brightness_cmd:
                esp_controller.set_mode_cmd(esp_brightness_cmd)
            if esp_color_cmd:
                esp_controller.set_mode_cmd(esp_color_cmd)
            esp_controller.set_mode_cmd(esp_pattern)

        extra_args = [
            "--ez", "focus_lock_only", "false",
            "--ez", "auto_record", "true",
            "--ez", "finish_after", "true",
            "--ei", "duration_sec", str(int(duration_sec)),
            "--ei", "fps", str(int(fps)),
            "--ei", "width", str(int(width)),
            "--ei", "height", str(int(height)),
            "--ei", "exposure_us", str(int(exposure_us)),
            "--ei", "iso", str(int(iso)),
            "--ef", "focus_m", f"{float(focus_m):.3f}",
            "--ei", "bitrate", str(int(bitrate)),
            "--es", "output_name", output_name,
        ]
        if locked_focus_diopters is not None:
            extra_args += ["--ef", "locked_focus_diopters", f"{locked_focus_diopters:.4f}"]

        if trigger == "broadcast":
            cmd = ["shell", "am", "broadcast", "-a", ACTION_CAPTURE, "-n", APP_RECEIVER] + extra_args
        else:
            cmd = ["shell", "am", "start", "-W", "-n", APP_ACTIVITY, "-a", ACTION_CAPTURE] + extra_args

        run_adb(adb_path, serial, cmd, timeout=30)

        deadline = time.time() + max(15.0, float(duration_sec) + 15.0)
        while time.time() < deadline:
            st = read_device_status_json(adb_path, serial)
            if st is not None:
                status = st
                if st.get("status") in ("done", "error"):
                    break
            time.sleep(0.35)
    finally:
        if esp_controller is not None:
            try:
                esp_controller.set_off()
            except Exception:
                pass

    if status is None:
        raise RuntimeError("Timed out waiting for companion APK capture status JSON")
    if status.get("status") != "done":
        raise RuntimeError(f"Companion APK capture failed: {status}")

    remote_path = status.get("output_path") or f"{DEVICE_APK_MOVIES_DIR}/{output_name}"
    pull_remote = re.sub(r"/\.pending-\d+-", "/", remote_path)
    if remote_file_size(adb_path, serial, pull_remote) <= 0:
        fallback_remote = f"{DEVICE_APK_MOVIES_DIR}/{output_name}"
        if remote_file_size(adb_path, serial, fallback_remote) > 0:
            pull_remote = fallback_remote

    out_path_dir = Path(out_dir).resolve()
    out_path_dir.mkdir(parents=True, exist_ok=True)
    local_mp4 = out_path_dir / Path(pull_remote).name
    run_adb(adb_path, serial, ["pull", pull_remote, str(local_mp4)], timeout=120)

    telemetry_path = local_mp4.with_suffix(".capture_meta.json")
    video_probe = probe_video_metadata(local_mp4)
    combined_meta = {
        "mode": "apk",
        "device_serial": serial,
        "remote_path": pull_remote,
        "local_path": str(local_mp4),
        "focus_telemetry": focus_telemetry,
        "device_telemetry": status,
        "video_probe": video_probe,
    }
    telemetry_path.write_text(json.dumps(combined_meta, indent=2), encoding="utf-8")
    return combined_meta


def capture_via_pixel_camera_fallback(
    adb_path,
    serial,
    out_dir,
    duration_sec=4,
    auto_shutter=True,
    wait_timeout_sec=30,
):
    wake_device_if_asleep(adb_path, serial)
    before = set(list_remote_mp4s(adb_path, serial, DEVICE_CAMERA_DCIM_DIR))

    run_adb(
        adb_path,
        serial,
        [
            "shell",
            "am",
            "start",
            "-a",
            "android.media.action.VIDEO_CAPTURE",
            "-p",
            "com.google.android.GoogleCamera",
        ],
        check=False,
    )
    time.sleep(1.5)

    if auto_shutter:
        run_adb(adb_path, serial, ["shell", "input", "keyevent", "KEYCODE_VOLUME_DOWN"], check=False)
        time.sleep(float(duration_sec))
        run_adb(adb_path, serial, ["shell", "input", "keyevent", "KEYCODE_VOLUME_DOWN"], check=False)

    deadline = time.time() + float(wait_timeout_sec)
    newest_remote = None
    while time.time() < deadline:
        after = list_remote_mp4s(adb_path, serial, DEVICE_CAMERA_DCIM_DIR)
        new_files = [p for p in after if p not in before]
        if new_files:
            cand = new_files[0]
            sz1 = remote_file_size(adb_path, serial, cand)
            time.sleep(0.5)
            sz2 = remote_file_size(adb_path, serial, cand)
            if sz1 > 0 and sz1 == sz2:
                newest_remote = cand
                break
        time.sleep(0.5)

    if newest_remote is None:
        raise RuntimeError(
            "No newly finalized MP4 appeared in /sdcard/DCIM/Camera/. "
            "Switch Pixel Camera to Slow Motion (1/8x 240fps) and record a clip, or use --mode apk."
        )

    out_path_dir = Path(out_dir).resolve()
    out_path_dir.mkdir(parents=True, exist_ok=True)
    local_mp4 = out_path_dir / Path(newest_remote).name
    run_adb(adb_path, serial, ["pull", newest_remote, str(local_mp4)], timeout=120)

    video_probe = probe_video_metadata(local_mp4)
    meta = {
        "mode": "camera-app",
        "device_serial": serial,
        "remote_path": newest_remote,
        "local_path": str(local_mp4),
        "video_probe": video_probe,
    }
    local_mp4.with_suffix(".capture_meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    return meta


def pull_latest_mp4(adb_path, serial, out_dir, remote_dirs=None):
    dirs = remote_dirs or (DEVICE_APK_MOVIES_DIR, DEVICE_CAMERA_DCIM_DIR)
    for d in dirs:
        files = list_remote_mp4s(adb_path, serial, d)
        if files:
            remote_path = files[0]
            out_path_dir = Path(out_dir).resolve()
            out_path_dir.mkdir(parents=True, exist_ok=True)
            local_mp4 = out_path_dir / Path(remote_path).name
            run_adb(adb_path, serial, ["pull", remote_path, str(local_mp4)], timeout=120)
            video_probe = probe_video_metadata(local_mp4)
            return {
                "mode": "pull-latest",
                "device_serial": serial,
                "remote_path": remote_path,
                "local_path": str(local_mp4),
                "video_probe": video_probe,
            }
    raise RuntimeError(f"No MP4 files found in {dirs}")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Pixel 8 Pro high-speed (240fps) ADB G2G capture controller")
    parser.add_argument("--adb", default=None, help="Explicit path to adb executable")
    parser.add_argument("--serial", default=None, help="Explicit target Android serial (blocked serials rejected)")
    parser.add_argument("--list-devices", action="store_true", help="List detected safe ADB devices and exit")
    parser.add_argument("--mode", choices=("apk", "camera-app", "pull-latest"), default="apk")
    parser.add_argument("--trigger", choices=("activity", "broadcast"), default="activity")
    parser.add_argument("--apk", default=str(DEFAULT_APK_PATH), help="Path to Camera2 companion APK")
    parser.add_argument("--install", action="store_true", help="Force reinstall companion APK before capture")
    parser.add_argument("--duration-sec", type=int, default=4)
    parser.add_argument("--fps", type=int, default=240)
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    parser.add_argument("--exposure-us", type=int, default=None)
    parser.add_argument("--iso", type=int, default=None)
    parser.add_argument("--focus-m", type=float, default=0.40)
    parser.add_argument("--focus-diopters", type=float, default=None, help="Explicit manual lens focus in diopters (0.0=infinity; skips AF and locks LENS_FOCUS_DISTANCE)")
    parser.add_argument("--no-autofocus", action="store_true", help="Skip 1-LED autofocus lock and use fixed --focus-diopters / --focus-m")
    parser.add_argument("--focus-timeout-ms", type=int, default=3000)
    parser.add_argument("--no-bench-cal", action="store_true", help="Ignore bench_calibration.json locked defaults")
    parser.add_argument("--esp-port", default=None, help="Explicit ESP32-S3 COM port (auto-detected if omitted)")
    parser.add_argument("--no-esp", action="store_true", help="Disable automatic ESP32-S3 serial focus/flash/off control")
    parser.add_argument(
        "--esp-pattern",
        choices=("2", "s", "f", "w", "a", "b", "d", "e", "t", "k"),
        default=None,
        help="ESP32-S3 recording pattern key",
    )
    parser.add_argument(
        "--esp-brightness",
        choices=("3", "5", "7", "10", "15", "20", "100"),
        default=None,
        help="ESP32-S3 brightness percent for dim modes (3/5/7/10=l/15=m/20=h/100=u)",
    )
    parser.add_argument(
        "--esp-cmd",
        choices=("0", "c", "2", "s", "f", "w", "a", "b", "d", "e", "t", "k", "3", "5", "7", "l", "m", "h", "u", "!", "r", "g", "n", "y", "q", "p", "i", "?"),
        default=None,
        help="Send one ESP32-S3 serial command and exit",
    )
    parser.add_argument(
        "--esp-color",
        choices=("multi", "red", "green", "blue", "yellow", "cyan", "magenta", "white"),
        default=None,
        help="Optional solid-color override for ESP32-S3 matrix",
    )
    parser.add_argument("--bitrate", type=int, default=35000000)
    parser.add_argument("--output-name", default=None)
    parser.add_argument("--out-dir", default=str(TOOL_DIR / "captures"))
    parser.add_argument("--no-auto-shutter", action="store_true")
    parser.add_argument("--analyze", action="store_true", help="Run G2G latency analyzer immediately on pulled MP4")
    parser.add_argument(
        "--analyzer",
        choices=("auto", "per-led", "matrix"),
        default="auto",
        help="Analyzer backend when --analyze is set (auto selects per_led_g2g.py for pattern 'w')",
    )
    parser.add_argument("--ref-roi", default=None)
    parser.add_argument("--oled-roi", default=None)
    args = parser.parse_args(argv)

    if args.esp_cmd is not None:
        esp_port = find_esp32_port(args.esp_port)
        if not esp_port:
            raise RuntimeError("No ESP32-S3 serial port found (connect board or pass --esp-port)")
        ctrl = Esp32MatrixController(esp_port)
        try:
            resp = ctrl.send_cmd(args.esp_cmd, wait_sec=0.15)
            print(f"ESP32 ({esp_port}) cmd={args.esp_cmd} -> {resp}")
        finally:
            ctrl.close()
        return 0

    adb_path = find_adb(args.adb)
    all_devices = list_all_adb_devices(adb_path)
    safe_devices = filter_safe_devices(all_devices)
    blocked_count = len(all_devices) - len(safe_devices)

    if args.list_devices:
        payload = {
            "adb": adb_path,
            "blocked_excluded_count": blocked_count,
            "safe_devices": [asdict(d) for d in safe_devices],
        }
        print(json.dumps(payload, indent=2))
        return 0

    target = select_pixel_device(all_devices, requested_serial=args.serial)
    print(f"Selected capture device: serial={target.serial} model={target.model} product={target.product}")

    cal_path = TOOL_DIR / "bench_calibration.json"
    cal = {}
    if not args.no_bench_cal and cal_path.exists():
        try:
            cal = json.loads(cal_path.read_text(encoding="utf-8"))
        except Exception:
            cal = {}

    if args.focus_diopters is None and not args.no_autofocus and "focus_diopters" in cal:
        args.focus_diopters = float(cal["focus_diopters"])
    if args.exposure_us is None:
        args.exposure_us = int(cal.get("exposure_us", 1000))
    if args.iso is None:
        args.iso = int(cal.get("iso", 800))
    if args.esp_pattern is None:
        args.esp_pattern = str(cal.get("esp_pattern", "2"))
    if args.esp_brightness is None and "esp_brightness" in cal:
        args.esp_brightness = str(cal["esp_brightness"])

    esp_ctrl = None
    if not args.no_esp and args.mode == "apk":
        esp_port = find_esp32_port(args.esp_port)
        if esp_port:
            esp_ctrl = Esp32MatrixController(esp_port)
            fdesc = f"locked focus={args.focus_diopters:.3f}D" if args.focus_diopters is not None else ("fixed focus-m" if args.no_autofocus else "1-LED AF")
            print(f"ESP32-S3 matrix controller: port={esp_port} ({fdesc} -> pattern='{args.esp_pattern}' br={args.esp_brightness or 'default'}% -> auto-off)")
        elif args.esp_port:
            raise RuntimeError(f"Requested ESP32-S3 port not found: {args.esp_port}")
        else:
            print("ESP32-S3 matrix controller: not connected (proceeding with Pixel 8 Pro only)")

    brightness_map = {"3": "3", "5": "5", "7": "7", "10": "l", "15": "m", "20": "h", "100": "u"}
    esp_brightness_cmd = brightness_map.get(args.esp_brightness) if args.esp_brightness else None
    color_map = {"multi": "!", "red": "r", "green": "g", "blue": "n", "yellow": "y", "cyan": "q", "magenta": "p", "white": "i"}
    esp_color_cmd = color_map.get(args.esp_color) if args.esp_color else None

    if args.mode == "apk":
        try:
            result = capture_via_apk(
                adb_path=adb_path,
                serial=target.serial,
                out_dir=args.out_dir,
                apk_path=args.apk,
                install_apk=args.install,
                duration_sec=args.duration_sec,
                fps=args.fps,
                width=args.width,
                height=args.height,
                exposure_us=args.exposure_us,
                iso=args.iso,
                focus_m=args.focus_m,
                bitrate=args.bitrate,
                output_name=args.output_name,
                trigger=args.trigger,
                auto_focus=(not args.no_autofocus) and (args.focus_diopters is None),
                focus_timeout_ms=args.focus_timeout_ms,
                focus_diopters=args.focus_diopters,
                esp_controller=esp_ctrl,
                esp_pattern=args.esp_pattern,
                esp_brightness_cmd=esp_brightness_cmd,
                esp_color_cmd=esp_color_cmd,
            )
        finally:
            if esp_ctrl is not None:
                esp_ctrl.close()
    elif args.mode == "camera-app":
        result = capture_via_pixel_camera_fallback(
            adb_path=adb_path,
            serial=target.serial,
            out_dir=args.out_dir,
            duration_sec=args.duration_sec,
            auto_shutter=not args.no_auto_shutter,
        )
    else:
        result = pull_latest_mp4(adb_path=adb_path, serial=target.serial, out_dir=args.out_dir)

    vp = result["video_probe"]
    print(
        f"Pulled MP4: {result['local_path']} ({vp['width']}x{vp['height']}, "
        f"frames={vp['frame_count']}, container_fps={vp['container_fps']}, effective_fps={vp['effective_fps']})"
    )
    if "focus_telemetry" in result and result["focus_telemetry"]:
        ft = result["focus_telemetry"]
        print(
            f"Focus lock: af_locked={ft.get('af_locked')} af_state={ft.get('af_state')} "
            f"locked_focus_diopters={ft.get('locked_focus_diopters')} msg={ft.get('message')}"
        )
    if "device_telemetry" in result:
        dt = result["device_telemetry"]
        print(
            f"Sensor telemetry: measured_fps={dt.get('measured_sensor_fps')} "
            f"sensor_frames={dt.get('sensor_frames')} actual_exp_us={dt.get('actual_exposure_us')} "
            f"actual_iso={dt.get('actual_iso')} actual_focus_diopters={dt.get('actual_focus_diopters')}"
        )

    if args.analyze:
        sys.path.insert(0, str(TOOL_DIR))
        mp4_path = Path(result["local_path"])
        use_per_led = args.analyzer == "per-led" or (
            args.analyzer == "auto" and (args.esp_pattern == "w" or cal.get("analyzer") == "per_led_g2g.py")
        )
        if use_per_led:
            import per_led_g2g

            out_json = str(mp4_path.parent / f"{mp4_path.stem}_perled_report.json")
            out_png = str(mp4_path.parent / f"{mp4_path.stem}_perled_verify.png")
            report = per_led_g2g.analyze_per_led(
                mp4_path=str(mp4_path),
                ref_roi=per_led_g2g.parse_xyxy_roi(args.ref_roi) if args.ref_roi else None,
                oled_roi=per_led_g2g.parse_xyxy_roi(args.oled_roi) if args.oled_roi else None,
                out_json=out_json,
                out_png=out_png,
            )
            per_led_g2g.print_per_led_summary(report)
            print(f"JSON report: {out_json}")
            print(f"Verify PNG : {out_png}")
        else:
            import analyze_g2g_matrix

            out_json = str(mp4_path.parent / f"{mp4_path.stem}_g2g_report.json")
            out_png = str(mp4_path.parent / f"{mp4_path.stem}_g2g_verify.png")
            report = analyze_g2g_matrix.analyze_video(
                video_path=str(mp4_path),
                ref_roi=analyze_g2g_matrix.parse_roi_arg(args.ref_roi) if args.ref_roi else None,
                oled_roi=analyze_g2g_matrix.parse_roi_arg(args.oled_roi) if args.oled_roi else None,
                out_json=out_json,
                out_png=out_png,
            )
            analyze_g2g_matrix.print_summary(report)
            print(f"JSON report: {out_json}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
