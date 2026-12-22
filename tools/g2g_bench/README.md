# Pixel 8 Pro 240 fps G2G Optical Latency Capture & Matrix Analyzer

Automated high-speed capture and Glass-to-Glass (G2G) optical latency measurement toolkit for our Waveshare ESP32-S3 8x8 LED Matrix benchmark setup.

## Safety Isolation

`pixel8_capture.py` hard-blocks ADB serial `987654321ABCDEF` (plus `e3t`/`zv902` product tokens) in both device discovery and command dispatch (`assert_serial_allowed`). It will never send ADB commands to the goggles.

## ESP32-S3 8x8 Matrix Firmware Layout

Firmware source: `esp32s3_firmware/src/main.cpp` (Waveshare ESP32-S3-Matrix, GPIO 14, `RGB` byte order).

- **Idle / Off by default (`0` / `x`):** All 64 LEDs stay OFF at boot and after every recording (plus automatic hardware auto-off safety timeout if the host disconnects).
- **Single-LED Focus mode (`c` / `1`):** Lights only center LED `27` (steady pure white) so Camera2 autofocus locks sharply on the exact matrix plane before recording starts.
- **Active timing LEDs (`0..55`, triggered by `2`):** Rows `0..6` (8 columns per row, row-major), stepping 1 LED every `2.000 ms` (`112.0 ms` full wrap cycle) only while recording.
- **100%-duty pure row colors**:
  - Row 0 (`0..7`): Red `(R)`
  - Row 1 (`8..15`): Green `(G)`
  - Row 2 (`16..23`): Blue `(B)`
  - Row 3 (`24..31`): Yellow `(Y)`
  - Row 4 (`32..39`): Cyan `(C)`
  - Row 5 (`40..47`): Magenta `(M)`
  - Row 6 (`48..55`): White `(W)`
- **Static Row 7 corner anchors**:
  - LED `56` (bottom-left): Static Blue
  - LED `63` (bottom-right): Static Red
- **Latency formula**: `((idx_ref - idx_oled + 56) % 56) * 2.0 ms`, using the forward-most (leading-edge) lit pixel in cyclic modulo-56 order to cleanly reject trailing exposure blur across 1..3 adjacent dots.

## Quick Start (Windows PowerShell)

### 1. Check Connected Pixel 8 Pro

```powershell
python tools\g2g_bench\pixel8_capture.py --list-devices
```

### 2. Build the Companion Camera2 240 fps Debug APK

```powershell
python tools\g2g_bench\android_app\build_apk.py
```

Outputs: `tools\g2g_bench\android_app\build\pixel8_g2g_capture-debug.apk`.

### 3. One-Command 240 fps Capture + Automated G2G Analysis

Frame the **Reference ESP32-S3 Matrix** in the left half and the **Goggles OLED** in the right half of the Pixel 8 Pro viewfinder (center cyan divider line assists framing), then run:

```powershell
python tools\g2g_bench\pixel8_capture.py --duration-sec 4 --fps 240 --exposure-us 1000 --iso 800 --focus-m 0.40 --analyze
```

What this does:
1. Auto-selects the connected Pixel 8 Pro (explicitly excluding `987654321ABCDEF`).
2. Installs the Camera2 `ConstrainedHighSpeedCaptureSession` APK if missing and grants `CAMERA` permission.
3. Locks `1920x1080 @ 240 fps` (automatic `120 fps` / `1280x720` fallback if unsupported), `1/1000 s` shutter, `ISO 800`, and `0.40 m` manual focus (`2.5 diopters`).
4. Records to `/sdcard/Movies/g2g_capture/`, pulls the MP4 + hardware sensor telemetry JSON, verifies actual video FPS, and runs `analyze_g2g_matrix.py` to produce `*_g2g_report.json` and `*_g2g_verify.png`.

You can also trigger capture via ADB broadcast (`--trigger broadcast`), or open the app manually on the Pixel 8 Pro to align focus/framing before invoking ADB capture.

### 4. Zero-APK Fallback (Google Pixel Camera Slow-Motion)

If you prefer not to install the companion APK, switch Google Pixel Camera to **Slow Motion (1/4x 120 fps or 1/8x 240 fps)** and run:

```powershell
python tools\g2g_bench\pixel8_capture.py --mode camera-app --duration-sec 4 --analyze
```

Or pull the newest MP4 already recorded on the phone:

```powershell
python tools\g2g_bench\pixel8_capture.py --mode pull-latest --analyze
```

### 5. Offline Analysis on Any MP4 / MOV

Auto anchor-assisted dual-half detection (default: Reference on left, Goggles OLED on right):

```powershell
python tools\g2g_bench\analyze_g2g_matrix.py path\to\capture.mp4
```

Manual ROI override (`x,y,w,h`) or manual Row 7 anchor override (`bx,by,rx,ry`):

```powershell
python tools\g2g_bench\analyze_g2g_matrix.py path\to\capture.mp4 --ref-roi 120,180,320,320 --oled-roi 1180,210,300,300
```

Outputs:
- `<video>_g2g_report.json` — per-frame indices, exposure-blur clusters, color cross-check, and summary stats (`mean`, `median`, `std`, `p95`, `p99`, `min`, `max`).
- `<video>_g2g_verify.png` — full annotated representative frame, zoomed side-by-side Reference vs OLED 8x8 crops, and per-frame latency timeline plot.

## Running Offline Unit Tests

```powershell
python tools\g2g_bench\test_g2g_capture.py
```
