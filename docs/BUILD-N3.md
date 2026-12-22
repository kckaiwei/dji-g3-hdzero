# Build OpenOFDM for the Goggles N3

One command builds `tinkerglass-mod-zv300.zip`, OpenOFDM for the **Goggles N3** (platform `zv300`, firmware
`01.00.0900`). You install it from the tinkerglass web app. Nothing is flashed: a try in RAM is undone by a restart of
the goggles. For the Goggles 3 (`zv902`) see [INSTALL.md](INSTALL.md).

## What you need

| Item | Version | Notes |
| --- | --- | --- |
| Node.js | 24 or newer | `node -v` |
| pnpm | any recent | `npm i -g pnpm` |
| Android NDK | r25 or newer (tested: 28.2.13676358) | builds the goggles programs |
| Git | any | two checkouts, below |
| tinkerglass with N3 support | commit `79b643f` (pull request #285, `v0.4.0-170`) | the plain `v0.4.0` tag has no `zv300` platform |
| OpenOFDM | branch `n3` of `fpvdangy/dji-goggles-3-dangy-ofdm` | the N3 work |
| Python 3 | 3.10 or newer | only for the offline checks |

The commands below are for Windows PowerShell. On Mac or Linux use `./tg` instead of `./tg.cmd` and
`export ANDROID_NDK_HOME=...` instead of `$env:ANDROID_NDK_HOME=...`.

## One-time setup

Put the two checkouts side by side in one folder:

```powershell
# tinkerglass with N3 support
git clone https://github.com/tinkerglass-org/tinkerglass tinkerglass-n3
cd tinkerglass-n3
git fetch origin pull/285/head:pr285
git checkout 79b643f
pnpm install
./tg.cmd doctor
cd ..

# OpenOFDM, branch n3
git clone --branch n3 https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm
```

- Later updates: `git pull` in the OpenOFDM folder. Leave tinkerglass on `79b643f` unless a newer N3 commit is needed.
- Your own fork: `git remote add fork <your fork's URL>`, then `git push fork n3`.

## Build the zip

From the tinkerglass folder:

```powershell
$env:ANDROID_NDK_HOME = 'C:\path\to\android-sdk\ndk\28.2.13676358'
./tg.cmd dev pack --dir=../dji-goggles-3-dangy-ofdm --platform=zv300
```

- Output: `out\tinkerglass-mod-zv300.zip` in the tinkerglass folder.
- It takes a few minutes the first time and less after that (an object cache).
- A warning about the code-size budget is expected; the build still finishes.
- For the Goggles 3: `--platform=zv902` gives `out\tinkerglass-mod.zip`. Leave out `--platform` to build both.

`dev pack` compiles the radio-chip hooks from `hook/` (`radio_hook.bin`, `cp_hook.bin` and the others listed under
`images` in `mod.json`) for the chosen goggles. The DSP images in `assets/` are prebuilt and only copied: after a change
in `dsp/`, run `python dsp/build_dsp.py` first, and `python hook/build_ap_ofdm.py` after a change to `hook/ap_ofdm.c`.

## Install and test

1. Open the tinkerglass web app with the goggles connected over USB and install the zip.
2. Turn on **Developer mode** in the web app to see alpha mods.
3. On the goggles: **Settings → More → tinkerglass → Mods → OpenOFDM** for the settings
   ([SETTINGS.md](SETTINGS.md)), and **Apps → OpenOFDM** for the channels.
4. **Recording** has the same options as on the Goggles 3. **Lossless** and **Both** are not tested on the N3, whose CPU is
   already 91-96 % busy: if recording hangs or stutters, set **DJI 30 fps** or **Off**.

### Tests on the card: `OPENOFDM/test.txt`

Tests are chosen on the microSD card, with no new build. Put a file `OPENOFDM/test.txt` on the card, one `key=value`
a line. The log line `open_ofdm: tests: ...` shows what was read. Without the file the defaults hold.

| Key | Default | What it does |
| --- | --- | --- |
| `cp` | 1 | 0: no second core, one antenna at 30.72 MS/s |
| `ant` | -1 (all) | 0 to 3 (R0 R1 A3 A2): that antenna alone |
| `ant_test` | 0 | 1: each antenna alone in turn after 20 s, 12 s each |
| `filter_ab` | 0 | 1: the stock filter first, the wide one after 20 s |
| `cpmode` | 0 | a test mode of the second core |
| `cal` | 3 | I/Q correction: 0 none, 2 a cycle, 3 each antenna trimmed from its own balance |
| `dsp_test` | 0 | 1: the DSP self-test once at the start, into the log; automatically enabled when `dsp_live=1` |
| `dsp_live` | 1 (N3) | N3 default: keep the DSP for the stream after its self-test passes; set 0 to opt out |
| `dsp_fe` | 1 | with `dsp_live`: use the N3 4-antenna 6+6 front end only after its FE27 check passes; 0 keeps it out of the stream |
| `gain4` | 0 | 1 (N3): per-antenna clipping backoff, test only |
| `rf_survey` | 0 | 1: the tuned radio's registers read into the log folder |
| `s2_load` | 0 | 1 to 10: load our own radio firmware that many times, radio receivers off |
| `s2_dsp` | 0 | 1 to 10: the same, and start the DSP |
| `s2_iq` | 0 | 1: one round with the receivers on, per-antenna levels into the log |
| `s2_live` | menu | without it the menu's **Engine** decides (default DSP). 0: E3T. 1: the 4-antenna DSP engine. The keys above, down to `s2_iq`, act with E3T only |
| `s2_trim` | 0 | 1, with the DSP engine: use this goggles' factory gain trims |
| `s2_dcoc` | 0 | 1, with the DSP engine: analog DC calibration (does nothing on the N3 so far) |
| `amt_copy` | 0 | 1: copy the factory calibration file to `OPENOFDM/amt.bin`. It is your unit's data: do not share it |

Example N3 override to disable the default DSP front end:

```
dsp_live=0
```

### The log

- On the card: `OPENOFDM/open_ofdm.log`, written every 2 s, only while `OPENOFDM/test.txt` exists (it may be empty). Read it with a card reader; no ADB needed.
- On the goggles: **Home → OpenOFDM log**.
- Look for: the DSP self-test `PASS`, the radio core's `cyc` (about 17) and `rlost 0`, the video mode it locked on,
  EVM, and the `cpu cores` lines.
- If the goggles hang, open the log before restarting if you can; the last lines show where it stopped.
- Read a log before you share it, and remove serial numbers.

## Offline checks (no goggles)

From the OpenOFDM folder:

```sh
python dsp/fe27_model.py      # the DSP front end's model: scale, wrap bounds, 6-bit SNR
python dsp/fe27_kernels.py    # the DSP kernels against the model
python dsp/build_dsp.py       # assembles the DSP images and runs them in the simulator
python tools/test/test_manifest_size.py   # after every change to mod.json
```

The C tests in `test/*_test.c` have their build command in each file's header comment (see [TESTING.md](TESTING.md)).

## Common problems

| Problem | Fix |
| --- | --- |
| `ANDROID_NDK_HOME` not set or wrong | set it in the same PowerShell window before `dev pack` |
| `zv300` not found or no N3 zip | tinkerglass is not on the N3 commit: `git checkout 79b643f` |
| Build fails on `mod.json` | run `python tools/test/test_manifest_size.py`; limits are in [AGENTS.md](../AGENTS.md) |
| Zip installed but no picture | **RF Band → Wide** for 720p60, **Engine → E3T**, then BACK and open the channel again |
| `test.txt` seems ignored | it must be `OPENOFDM/test.txt` exactly; a copy such as `test - Copy.txt` is not read |
| Recording hangs | **Recording → DJI 30 fps** on the N3 |
