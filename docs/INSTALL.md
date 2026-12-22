# Installing OpenOFDM

OpenOFDM is a [tinkerglass](https://github.com/tinkerglass-org/tinkerglass) mod. It runs on **tinkerglass 0.4.0**, the version the tinkerglass web app ships today.

This page is for the **Goggles 3**. For the **Goggles N3** (firmware `01.00.0900`) see [BUILD-N3.md](BUILD-N3.md).

> [!WARNING]
> Goggles 3 have no known way to be reflashed if something goes badly wrong. Read tinkerglass' [safety notes](https://github.com/tinkerglass-org/tinkerglass/blob/v0.4.0/docs/safety.md) first. You do this at your own risk. Never fly with this mod: fly with goggles of the video system, the Goggles 3 only watch.

## Before you start

| Check | How |
|---|---|
| Goggles 3 on firmware `01.00.1600` | On the goggles: **Settings → About**. Any other version: stop here, do not update or downgrade for this mod |
| A USB-C data cable | The goggles' USB port to the computer |
| A Chromium browser | Chrome, Edge, Brave or Opera on a computer (WebUSB). iPhone and iPad cannot connect |
| Windows only | The goggles' *BULK Interface (Interface 4)* needs the WinUSB driver once, with [Zadig](https://zadig.akeo.ie) (Options → List All Devices) |

There are two ways. **A** needs only Node.js. **B** builds everything from the sources.

## Easiest: the tinkerglass mod catalog (dev.tinkerglass.org)

The mod is in tinkerglass' catalog, still marked *untrusted* (built by our GitHub Actions, not yet reviewed by
tinkerglass), so it only shows up with one setting on.

1. Open <https://dev.tinkerglass.org/app/> in Chrome, Edge or Brave and connect the goggles by USB.
2. Install tinkerglass. If the goggles already run 0.4.0, the page offers **Update** first; take it.
   If it refuses because of old mods ("legacy mods need an explicit repository or removal"), uninstall tinkerglass on
   the **More** page (or `tg uninstall`) and install again.
3. **More → Developer mode** on. In the **Developer** box tick **Show and install untrusted mods**. It holds only for
   this page visit: tick it again after a reload.
4. **Mods**: the list now shows *Untrusted* mods too. Find **OpenOFDM** from **fpvdangy**, select it, **Preview**, then
   install. **Try** runs it until the goggles restart.
5. On the goggles: **Apps → OpenOFDM**, pick your channel or **Scan Now**.

<img src="../media/readme/catalog.png" alt="OpenOFDM in the catalog, marked Alpha and Untrusted" width="300">

dev.tinkerglass.org is tinkerglass' development build of the main branch, so expect the odd hiccup there. Everything
below is for tinkerglass **0.4.0** (tinkerglass.org), which has no catalog.

## A. The ready-made download

A release on the [Releases page](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases) carries a zip whose name starts with `tinkerglass-0.4.0`. It is tinkerglass 0.4.0 itself with OpenOFDM added, built by us from tinkerglass' `v0.4.0` tag and this repository. If no release has that file yet, use **B**.

tinkerglass 0.4.0 cannot add a single mod file (`tinkerglass-mod.zip`) to an installation; that comes with a later tinkerglass. This is why the download is the whole tinkerglass.

1. Install [Node.js](https://nodejs.org) 24 or newer.
2. Unpack the zip, open a terminal in its folder and run:
   ```sh
   node serve.mjs
   ```
3. Open <http://localhost:5199/app/> in your browser, connect the goggles by USB, click **Connect**.
4. Choose the mods. OpenOFDM is experimental, so the list shows it only with **Developer mode** on. If it is missing: install without it, then **More → Developer mode → On**, then **Mods → Add or remove mods** and tick **OpenOFDM**.
5. Click **Just try it (until restart)** for a first test, or **Install** to keep it.

> [!NOTE]
> Later, do not click an update offered by tinkerglass.org: the official 0.4.0 has no OpenOFDM and would remove it. Install a newer OpenOFDM download the same way instead.

## B. Build it yourself

**You need:** git, Node.js 24 or newer, pnpm (`npm install -g pnpm`), adb (Android platform-tools) and the Android NDK r25 or newer. If the NDK is not where Android Studio puts it: `export ANDROID_NDK_HOME=<the NDK's folder>`.

**1. Get the sources.** Use the `v0.4.0` tag: tinkerglass' `main` is the next, unreleased version and does not install OpenOFDM this way.

```sh
git clone --branch v0.4.0 https://github.com/tinkerglass-org/tinkerglass
cd tinkerglass
git clone https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm mods/open_ofdm
pnpm install
./tg doctor            # says what is missing; with the goggles connected it also checks them
```

**2. Build.** OpenOFDM is an alpha mod, so it needs `--experimental`.

```sh
./tg dev build --experimental      # writes out/tinkerglass-0.4.0-dev-<commit>.zip
```

**3. Try it in memory.** Connect the goggles by USB. A restart of the goggles removes it again.

```sh
./tg dev push open_ofdm --experimental
```

**4. Keep it** (optional). This installs to the goggles and keeps the mods you already have:

```sh
./tg install open_ofdm --experimental
```

Or install the zip from step 2 and name every mod you want, OpenOFDM included:

```sh
./tg install --bundle=out/<the zip> --mods=<your other mods>,open_ofdm
```

`--mods` is the whole list: a mod you leave out is removed. With two goggles connected add `--serial=<the serial adb devices shows>`. Coming from natartos: `./tg doctor` says so, and the first install needs `--replace-natartos`.

**Update:** `git -C mods/open_ofdm pull`, then steps 2 to 4 again.

## Use

1. On the goggles open **Apps → OpenOFDM**.
2. Pick your channel or press **Scan Now**. **UP / DOWN** changes the channel.
3. **BACK** leaves the mod and brings the DJI radio back.

Settings: **More → tinkerglass → Mods → OpenOFDM**. What each one does: [SETTINGS.md](SETTINGS.md).

## Troubleshooting

| Problem | Try |
|---|---|
| No connection | Another cable or port (many cables only charge). Close the Betaflight app, DJI Assistant and other tabs of the tinkerglass app: one program at a time can hold the USB port. CLI: `./tg adb`, then `./tg doctor`. Windows: the Zadig step above |
| OpenOFDM is not in the list | Way A: turn on **Developer mode**. Way B: build with `--experimental`, and check that `mods/open_ofdm/mod.json` exists (not `mods/open_ofdm/<another folder>/mod.json`) |
| `firmware … is not supported` | The goggles are not on `01.00.1600`. Do not go on |
| Black picture, no picture | Set **RF Band** to **Wide** for 720p60. Set **Reception engine** to `E3T` (the default), then press **BACK** and open the channel again. Channels L1 to L3 are too low for the goggles' radio. Check the VTX channel and power |
| Picture breaks up | Expected at distance, see the README. Try *Receiver* `v4` with `E3T` |
| Goggles stuck in the mod | **BACK**. If nothing reacts: restart the goggles (a try in memory is gone then) |

**Logs.** On the goggles: **Home → OpenOFDM log**. On the computer:

```sh
./tg logs --mod=open_ofdm                                     # tinkerglass' log of the mod
adb shell cat /data/tinkerglass/run/open_ofdm/open_ofdm.log   # the mod's own log
```

The web app has **Logs → Download report** too. Look through a log before you post it. Ask on [Discord](https://discord.gg/6zQ3ApQqKN) or in an [issue](https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/issues) with: goggles firmware, VTX, camera, video mode, channel, the settings you changed and what you saw.

## Remove it, back to stock

| You want | Do |
|---|---|
| The DJI radio back now | **BACK** in the mod |
| End a try in memory | Restart the goggles, or `./tg dev push --undo` |
| Remove only OpenOFDM | Web app: **Mods → Add or remove mods**, untick OpenOFDM, install. CLI: `./tg install --mods=<the mods you keep>` |
| Remove tinkerglass completely | Web app: **More → Uninstall…**. CLI: `./tg uninstall` (`--purge` also deletes settings and data) |

tinkerglass never writes the stock system partitions, so after an uninstall the goggles run DJI's firmware as before.

## For maintainers: making download A

In a tinkerglass `v0.4.0` checkout with this repository at the release commit in `mods/open_ofdm`:

```sh
./tg dev build --experimental --no-cache
./tg web --build --experimental --bundle="$(ls out/tinkerglass-*.zip)"
node host/release/pack-release.mjs out/tinkerglass-*.zip
```

The zip in `out/` then also holds the web app, `serve.mjs`, tinkerglass' LICENSE, NOTICE and THIRD-PARTY-NOTICES. Upload it to the release with its SHA-256. For a tinkerglass newer than 0.4.0 the release file is `tinkerglass-mod.zip` instead (see [INSTALL.md](../INSTALL.md#install-a-release) and [TINKERGLASS.md](TINKERGLASS.md)).
