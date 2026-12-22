# OpenOFDM for DJI Goggles 3 and Goggles N3

**A [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) mod that lets DJI Goggles 3 and Goggles N3 receive HDZero-compatible 5.8 GHz OFDM digital video, with the goggles' own radio. No extra receiver, no soldering.**

[![Discord](https://img.shields.io/badge/Discord-join%20us-5865F2?logo=discord&logoColor=white)](https://discord.gg/6zQ3ApQqKN)
![Status](https://img.shields.io/badge/status-experimental-orange)

<a href="media/demo.mp4"><img src="media/demo.jpg" alt="Demo video: a flight seen through the goggles" width="480"></a>

*Click for the demo video. Music: ZERTAL, "pyro - slowed" (not covered by this repository's license).*

> [!CAUTION]
> **Experimental. Do not rely on it for flying.** The picture can break up, freeze or disappear at any time. No warranty.

## Supported goggles

| Goggles | Firmware | Platform | State |
|---|---|---|---|
| DJI Goggles 3 | **01.00.1600** | `zv902` | Experimental. Released builds, flown |
| DJI Goggles N3 | **01.00.0900** | `zv300` | Early work on one pair. Bench tests only, built from source: [Goggles N3](#goggles-n3) |

Any other firmware is not supported. Do not update or downgrade the goggles for this mod.

## What you need

- One of the goggles above
- An HDZero VTX (720p60 tested most)
- A computer with Chrome, Edge or Brave and a USB cable

## Install on Goggles 3

This section is for the Goggles 3. For the N3 see [Goggles N3](#goggles-n3).

Read tinkerglass' [safety notes](https://github.com/tinkerglass-org/tinkerglass/blob/main/docs/safety.md) first. There is no known way to reflash Goggles 3 if something goes badly wrong.

**Easiest: from the tinkerglass mod catalog**

<img src="media/readme/catalog.png" alt="The mod in the tinkerglass catalog" width="260" align="right">

1. Open <https://dev.tinkerglass.org/app/> and connect the goggles by USB. Install tinkerglass (or update to the version it offers).
2. **More → Developer mode** on, then tick **Show and install untrusted mods** (only for this page visit).
3. **Mods**: find **OpenOFDM** (from fpvdangy), pick the newest version (**v0.2.3**) and install. **Try** keeps it until the next restart.
4. On the goggles: **Apps → OpenOFDM**, pick your channel or press **Scan Now**. **BACK** leaves the mod and brings the DJI radio back.

dev.tinkerglass.org is tinkerglass' development build; *untrusted* means not reviewed by tinkerglass yet.

**Or on tinkerglass 0.4.0 (tinkerglass.org):** download `tinkerglass-0.4.0-open-ofdm-0.2.3.zip` from the [latest release](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases/latest) (tinkerglass 0.4.0 with the mod built in), run `node serve.mjs`, open <http://localhost:5199/app/>, turn on Developer mode and tick OpenOFDM.

Step by step: [docs/INSTALL.md](docs/INSTALL.md)

## Settings

<img src="media/readme/settings-simple.png" alt="The Simple settings page on the goggles" width="420">

| Setting | Options | Start with |
|---|---|---|
| **Settings** | Simple / Advanced | Simple |
| **Engine** | DSP / E3T | DSP (recommended) |
| **Recording** | Off / DJI 30 fps / Lossless 60 fps / Both | Lossless 60 fps |
| **Start recording** | Switch or button / Automatic | Switch or button |
| **Resume last channel** | On / Off | On |
| **OSD** | On / Off | On |
| **HUD** | Position of the reception strip, or Off | Your choice |

- **DSP** decodes on the radio chip with all 4 antennas: lowest latency, cleanest picture in flight tests.
- **E3T** decodes on the goggles' processor: about 10 ms more latency, needed for 540p60 / narrow band.

Advanced settings: [docs/SETTINGS.md](docs/SETTINGS.md)

## Your recordings as videos

**Lossless 60 fps** is the default: the goggles write every received picture to the SD card (folder `OpenOFDM`, about 620 MB a minute, use a fast card). These `.cells` files do not play in the goggles; one command turns them into normal MP4 videos on your computer, at the camera's rate (60 fps; 90 fps for 540p90, about 550 MB a minute), with the OSD in it:

1. Put the goggles' SD card into your computer.
2. Get this repository (`git clone` or **Code → Download ZIP**) and install [ffmpeg](https://ffmpeg.org/download.html) (macOS: `brew install ffmpeg`, Linux: `sudo apt install ffmpeg build-essential`).
3. In the repository's folder run:

```bash
python3 tools/cells2video.py
```

It finds the card by itself, builds its converter the first time (needs a C compiler: macOS `xcode-select --install`), and writes `OpenOFDM-videos/OFDM_0001.mp4` and so on. The card is only read. Options: `-o FOLDER`, `--small` for sharing, `--no-osd`, `--raw` (broken blocks as received, for comparing reception), `--list`. Windows: run it in WSL (Ubuntu), the card is `/mnt/d` or similar.

*Both* (DJI's own recorder and lossless at the same time) is still there, but DJI's recording often breaks up then; use it only if you need the DJI file. More: [tools/README.md](tools/README.md#cells2videopy-lossless-recordings-to-mp4-the-easy-way).

## Goggles N3

> [!WARNING]
> **Early work on one pair of goggles. Bench and side-by-side tests only: do not fly with it.**

| | |
|---|---|
| Goggles | DJI Goggles N3 |
| Firmware | **01.00.0900** (platform `zv300`) |
| tinkerglass | a checkout with N3 support: commit `79b643f` (after `v0.4.0`; the `v0.4.0` tag itself has no `zv300`) |
| Code | branch `n3` of this repository |
| Build | `./tg dev pack --dir=<this repository> --platform=zv300` gives `out/tinkerglass-mod-zv300.zip` |

There is no ready-made download. Step by step, with tests and logs: [docs/BUILD-N3.md](docs/BUILD-N3.md).

### What works

- **4-antenna DSP engine (default).** The whole demodulation on the radio chip, see below.
- **E3T engine, 720p60 wideband.** All four antennas (R0, R1, A2, A3) are combined, with weights that follow the signal. No antenna is preferred by name.
- **DSP front end for E3T, on by default.** The radio's DSP combines the antennas, removes DC, resamples to 27 MS/s and packs 6+6-bit samples. A self-test runs first; if it fails, the mod goes on without the DSP. First run: no samples lost, EVM -19 to -22 dB (4+4 bits: about -17 dB).

### The 4-antenna DSP engine (default)

The engine that does the whole demodulation on the radio chip runs on the N3 with our own radio firmware. It is what **Engine → DSP** (the default) selects; pick **Engine → E3T** to go back. `s2_live` in `OPENOFDM/test.txt` overrides the menu ([test keys](docs/BUILD-N3.md#tests-on-the-card-openofdmtesttxt)). It is new on the N3 and has open faults.

- It has shown a clean picture on the bench.
- Open faults: a noise bar at the bottom right that comes and goes; the HUD shows `-- dB` because the engine reports no signal level; analog DC calibration does nothing.
- Not done: a long stability run, a CPU measurement, and which antenna is which lane.
- With the v0.2.3 radio programs it has run on the bench. Half-screen flashes seen before did not show in the latest run. **E3T** has not been run on an N3 since that merge.

### How it differs from the Goggles 3

| | Goggles 3 | Goggles N3 |
|---|---|---|
| Engine | DSP (default) or E3T | DSP (default) or E3T. DSP has open faults, see above |
| Antennas | DSP: all four. E3T: the **Antennas** setting, Quad (default) or Single (strongest) | always all four; **Antennas → Single** has no effect. One alone only for tests (`ant=` in `test.txt`) |
| Resampling to 27 MS/s | the radio chip's own resampler | the radio sends 30.72 MS/s, resampled on the DSP or in software |
| Radio firmware | DJI's, hooked (E3T and 2-antenna DSP) | our own (DSP); DJI's, hooked (E3T) |
| Stock receiver taking the radio back | not an issue | stopped by a small stub in radio RAM (from OpenN3Display) |
| Screen | retuned to 60 Hz | fixed 60 Hz panel, nothing to retune |
| Recording button | Record | OK |
| Recording | Lossless 60 fps (default) | same options and default |
| Headband antennas | yes | none |
| DJI's camera view (double tap) while OpenOFDM runs | yes | not yet: a tap goes to DJI unchanged, as before v0.2.3 |

With E3T the goggles' processor is nearly full (equalizer 80 to 91 % of one core, tracker 57 to 68 % of another). A few dropped pictures at the start of each channel are normal.

Open work: [docs/N3-TODO.md](docs/N3-TODO.md). Notes: [N3-L1C-MAP](docs/N3-L1C-MAP.md), [N3-DSP-MIGRATION](docs/N3-DSP-MIGRATION.md), [N3-IMPROVEMENT-ITEMS](docs/N3-IMPROVEMENT-ITEMS.md).

## Results

Goggles 3 (for the N3 see [What works](#what-works)):

- **Latency:** about 3 ms behind the HDZero Goggle 2 on the same flashes (own bench +2.6 ms with lossy DVR, Spacebug's LED bench +2.6 ms).
- **In flight (R5, DSP):** 88 % of 2-second windows with a clean picture.
- Small tests on few goggles: take them as a rough guide.

Details: [docs/RESULTS.md](docs/RESULTS.md) · [docs/MEASUREMENTS.md](docs/MEASUREMENTS.md) · Help testing: [docs/TESTING.md](docs/TESTING.md)

## For AI agents

Read [AGENTS.md](AGENTS.md) first.

## More

- [Integrating into tinkerglass](docs/TINKERGLASS.md)
- [Technical notes](docs/TECHNICAL.md): how reception works, logs, command line
- [Tools](tools/README.md): lossless recordings to video, repair recordings, measure latency
- **Help:** ask on [Discord](https://discord.gg/6zQ3ApQqKN) with your goggles firmware, VTX, camera, video mode, channel and the log (**Home → OpenOFDM log**; look through it before you post it).

## Credits

- **[yi5 / 0x796935](https://github.com/0x796935)**: the E3T demodulator, most of the code this mod runs on.
- **[earlynerd](https://github.com/earlynerd)**: the Sparrow2 / DSP engine and the [original mod](https://github.com/earlynerd/tinkerglass-mod-open-ofdm).
- **[Spacebug](https://github.com/SpaceBug199)**: had HDZero video running on Goggles 3 on his own early on ([r/hackg3](https://www.reddit.com/r/hackg3/comments/1ym4q04/)) and joined forces; latency bench and measurements, panel and radio fixes, Setup D (on `dev`), testing.
- **[j4sper](https://github.com/j4sper-FPV)**: switching from Analog to OpenOFDM in Select Aircraft ([#2](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/pull/2)).
- **[DoTheDIY](https://github.com/apoorv1in)**: support for the N3 goggles, on the [`n3`](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/tree/n3) branch ([#3](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/pull/3)).
- **Decoder:** [Auburn/fpvDROID](https://github.com/Auburn/fpvDROID) and [gilankpam/kepyur](https://github.com/gilankpam/kepyur) (`GPL-2.0`).
- **Platform and hook:** [tinkerglass](https://github.com/tinkerglass-org/tinkerglass), [OpenDJI](https://github.com/LAP87/OpenDJI); Sparrow2 DSP tracking work by lukdmine (see [NOTICE](NOTICE)).
- **Goggles N3:** tinkerglass-mod-analog PR #33 (addresses), [OpenN3Display](https://github.com/nitinbngowda/OpenN3Display) by nitinbngowda (seize gate, scan slot), [TamairNV/analog-n3](https://github.com/TamairNV/analog-n3) (DSP boot through L1C, `GPL-3.0-or-later`).
- **OSD font:** [betaflight-configurator](https://github.com/betaflight/betaflight-configurator) (`GPL-3.0`).

## License

`AGPL-3.0-or-later`: see [LICENSE](LICENSE), [NOTICE](NOTICE) and [THIRD-PARTY-NOTICES](THIRD-PARTY-NOTICES). The decoder files in `view/ofdm_*` are ported from fpvDROID and kepyur (`GPL-2.0`). This repository is a modified version of [earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm); NOTICE lists what came from where.

- **Receive-only, RAM-only:** nothing is written to flash and all transmit paths stay off. Leaving the mod or restarting the goggles restores the stock radio. You are responsible for hardware safety and local RF rules.
- **No affiliation:** not affiliated with, endorsed by or supported by DJI, HDZero or any other maker. Product names and trademarks belong to their owners.
- **No third-party firmware:** the repository contains no firmware files, keys or artwork of DJI or of a video system's maker. Where the stock `l1c.img` is used, it is the one already on the user's goggles, in RAM.
