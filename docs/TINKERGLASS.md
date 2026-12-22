# OpenOFDM in the tinkerglass catalog

How OpenOFDM can become a listed mod of the official tinkerglass app, and what is still missing. Checked against tinkerglass `v0.4.0` and its `main` branch (the coming 0.5.0) in December 2026.

## How tinkerglass takes third-party mods

There is no pull request into tinkerglass itself. From 0.5.0 on, every mod, the official ones too, is its own repository (`tinkerglass-org/tinkerglass-mod-analog`, `…-background`, …):

1. **A public repository** with `mod.json` at its root. The name is free; the mod's id comes from `mod.json`.
2. **The topic `tinkerglass-mod`** in the repository's About settings. Without it the proxy and the CLI refuse the repository.
3. **A release built on GitHub** by tinkerglass' reusable workflows: `mod-build.yaml` for branches and pull requests, `mod-release.yml` for a tag `v<version>`. It builds `tinkerglass-mod.zip`, signs build provenance and announces the release to the public proxy `api.tinkerglass.org`, which feeds the catalog.
4. **A review** in [tinkerglass-org/tinkerglass-mods](https://github.com/tinkerglass-org/tinkerglass-mods): a *Mod review* issue with the release link. A workflow checks topic, release, archive size and provenance. A maintainer reads the source (an AI-assisted review is advisory), then `/attest` signs a vouch for the archive.
5. **Listed.** Attested mods show in the catalog by default. Unattested ones show only with *Developer mode → untrusted mods* in the app or `--allow-untrusted` in the CLI.

Every new release is new code and needs a new review.

tinkerglass `v0.4.0`, the version the app ships today, has none of this: it installs only mods built into its own bundle. Hence our two install ways in [INSTALL.md](INSTALL.md).

## Where OpenOFDM stands

| Needed | State |
|---|---|
| Own public repository, AGPL-3.0-or-later | done; the same license as tinkerglass, MIT parts are compatible |
| Schema 3 `mod.json`, `sdk`, `platforms` | done: `"sdk": "^1.0.0"`, `"platforms": { "zv902": "1.0.1600" }` |
| `.github/workflows/ci.yml` with `mod-build.yaml` and `mod-release.yml`, pinned to a tinkerglass commit | done |
| `tools/pack.sh`: the same zip locally, byte for byte with the same NDK | done |
| Topic `tinkerglass-mod` | done |
| A release `v<version>` with `tinkerglass-mod.zip` | done from v0.2.1: tags run `mod-release.yml` and announce to the catalog (listed as untrusted) |
| Manifest within limits | 11388 of 12288 bytes, 32 of 32 settings: no room left, see below |
| Mod id | **to settle**: `open_ofdm` is also the id of [earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm). An install refuses two repositories with one id, and tinkerglass asks non-official mods for `<owner>_<name>` |
| Sources of every binary | the `.bin` files in `assets/` and `ant4*/` are built outside `build.images`; reviewers need to rebuild them |
| Goggles N3 (`zv300`) | not supported: other radio, other firmware. Keep `platforms` to `zv902` |
| A release the app 0.4.0 can use | 0.4.0 cannot read `tinkerglass-mod.zip`; releases also carry the full 0.4.0 download. The catalog is in tinkerglass 0.5.0 / dev.tinkerglass.org |

## What to do

1. **Agree on the id with earlynerd** first. Either one repository carries `open_ofdm` and the other a new id, or both become `<owner>_open_ofdm`. A new id renames `config/<id>.conf`, the run folder and `gen/tg_<id>_contract.h`, so do it before the first release.
2. **Make the binaries reproducible.** Best: build the radio and DSP images through `build.images` (as `hook/hook.c` already is), or a script that rebuilds every `.bin` from `hook/`, `dsp/`, `ant4/`, `ant4u/` and compares the hashes. The review looks for anything that could brick the goggles; a blob without a build is the first question.
3. **Write down what touches hardware** for the review form: the radio chip is restarted in RAM with our images, receive only, no flash writes, DJI's firmware restored on exit; the panel rate change; the USB streaming. [TECHNICAL.md](TECHNICAL.md) has the details.
4. **Make room in `mod.json`.** Move help texts to [SETTINGS.md](SETTINGS.md), shorten `capabilities`, merge settings. tinkerglass may add fields later.
5. **Drop the development menu entries** (*Next test*, *Restart tests*) from release builds, or explain them in the review.
6. **When tinkerglass 0.5.0 is released:** move the workflow pin in `ci.yml` to a commit of that release (it sets the SDK the archive needs), test the install on the goggles with `./tg mod plan` / `./tg mod apply --allow-untrusted`, then add the topic, tag `v<version>` and open the review issue.
7. **Until then** keep the 0.4.0 download (full bundle) described in [INSTALL.md](INSTALL.md).

## Draft of the review issue

To open in [tinkerglass-org/tinkerglass-mods](https://github.com/tinkerglass-org/tinkerglass-mods/issues/new?template=mod-review.yml) once a release exists.

**Title:** New mod: open_ofdm v0.2.1 *(id as agreed)*

**Release:** `https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases/tag/v0.2.1`

**What the mod does:**
Receives 5.8 GHz OFDM digital FPV video (HDZero-compatible, 720p60 tested) with the Goggles 3's own radio, no extra hardware. Three reception engines: E3T (demodulation on the main processor) and two on the radio chip's DSP (2 and 4 antennas). Shows the flight controller's OSD, records with the goggles' recorder, and gives the DJI radio back on exit. Alpha.

**Tested on:** Goggles 3 · **Firmware:** `01.00.1600`

**Anything reviewers should look at:**
- The radio chip (Sparrow2) is restarted in RAM with our images (`hook/`, `ant4/`, `ant4u/`, DSP images from `dsp/`). Receive only; the transmit path is never enabled. Nothing is written to flash. On exit the stock radio firmware is loaded again; a restart of the goggles also restores it.
- Preload into `dji_glasses`: hides stock link messages, keeps the goggles awake, caches background clip polls, starts and stops recordings, adds an aircraft entry. Entry point `entry.c`, the rest in `stock_ui.c`, `clip_poll.c`, `record.c`, `aircraft.c`.
- Files include the mod's own tinkerglass folders and the frame times of recordings it started, rewritten in place (`movtime.c`). To switch from Analog, it checks Analog's `service.lock` and `radio`, then writes `analog-leave` only after confirmation. *(Check this list against the code before sending.)*
- Optional panel at 60 Hz in step with the camera (display controller registers), restored on exit.
- Sources of every binary in `assets/` are in the repository; `tools/pack.sh` rebuilds the archive.
