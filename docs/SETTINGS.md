# Settings

![Advanced settings](../media/readme/settings-advanced.png)

![What do these do? on the goggles](../media/readme/what-do-these-do.png)

![Channel list: last used, edge of band, outside 5.8 GHz SRD](../media/readme/channels.png)

![Status page while searching, with the channel shown after UP/DOWN](../media/readme/status-page.png)

The released defaults are the ones that flew best here. "Flown" means a few flights by one pilot with one pair of Goggles 3.
The goggles do not show a mod's help texts: **What do these do?** on the mod's page explains the main settings there.

The first setting, **Settings**, is `Simple` by default and shows only the main ones. `Advanced` shows the rest; a
setting that belongs to one engine only is shown with that engine. A hidden setting keeps its value.

## Simple

| Setting | Default | What it does | Tested |
|---|---|---|---|
| **Settings** | `Simple` | `Simple`: the settings of this table. `Advanced`: all | – |
| **Engine** | `DSP (recommended)` | `DSP` (by earlynerd): in the radio chip, all 4 antennas, weights that follow, faster; about 3 ms behind the HDZero goggles, the cleanest picture in our flights, wide band only. `E3T` (by yi5): in the goggles' main processor, about 10 ms more and more glitches; needed for 540p60 (narrow band). Used the next time a channel is opened | Both flown |
| **Recording** | `Lossless (60 fps)` | What the Record button and the radio switch start. `Off`: nothing. `DJI (30 fps)`: the goggles' own recorder, small files. `Lossless (60 fps)`: every received picture as it is, 620 MB a minute, folder `OpenOFDM`; [`tools/cells2video.py`](../tools/README.md#cells2videopy-lossless-recordings-to-mp4-the-easy-way) makes videos of it. `Both`: the two side by side; DJI's recording often breaks up then | DJI flown, Lossless on the computer |
| **Start recording** | `Switch or button` | The Record button, and the sign `&0`..`&9` of the flight controller's OSD (Betaflight: AUX value, see the [README](../README.md#record-with-a-switch-on-your-radio)), always. A switch that is already on when the channel opens starts the recording too. `Automatic`: also starts once by itself at the first picture of each opening; the button or the switch stop it | Switch flown |
| **Resume last channel** | On | Opens the channel last watched once after power-on, with either engine. If the radio is not ready yet for `DSP` (`IPC not ready` in the log), it is opened again after 5 s, twice at most | Flown with `E3T` |
| **OSD** | On | The flight controller's MSP DisplayPort OSD | Flown |
| **HUD** | `Center` | Antenna, channel, signal, mode, battery | Flown |

## Advanced

| Setting | Default | What it does | Tested |
|---|---|---|---|
| **E3T receiver** | `Flown` | Only `E3T`. `v3`: new gain control and a surer lock. `v4`: also a better channel estimation, and it holds its lock through a fade | `v4` a few flights; `v3` simulated |
| **DC per radio frame** | On | Only `E3T` with `v3` or `v4`. Removes the receiver's own offset in every radio frame, for weak signals | Gain simulated |
| **Antennas** | Quad | Only `E3T`. All 4 antennas or only the strongest | Flown |
| **Glitch cleanup** | `Hide` | `Soften`: draws broken blocks soft instead of as coloured flashes. `Hide`: replaces single odd blocks by the same place of the picture before, or by a smooth patch, only where the reception was uncertain; nothing is more than 2 pictures old. `Hide rows`: also a row with an eighth of its cells in doubt, whole, from the picture before (at most 6 in a row). **With `E3T`, `Hide` and `Hide rows` soften**: E3T could not be flown with them | `Hide` flown with `DSP` |
| **RF Band** | `Auto` | `Wide` for 720p60, 540p90, 1080p30; `Narrow` for 540p60 (`E3T` only). `DSP` always receives `Wide` | Wide flown |
| **Picture** | 16:9 | Full screen, 1:1, or the camera's own shape | 16:9 flown |
| **Early display** | On | Hands the picture over before its last rows are written | Flown |
| **Panel at camera rate** | On | Runs the panel at 60 Hz in step with the camera instead of 100 Hz: about 6 ms less latency. The panel goes black for a moment when it changes | Flown |
| **Set the panel first** | Off | With *Panel at camera rate*: lets a recording wait until the panel is set | Simulated |
| **Record all 60 pictures** | Off | With *Panel at camera rate*: DJI's recording gets all 60 pictures a second instead of 30 | Not tried live |
| **Recordings at true speed** | Off | Writes the true frame times into the finished file | Hardly |
| **OSD characters** | Letters only | Adds Betaflight's symbols, or uses its whole font | Not tried live |
| **Warnings** | `Signal and battery` | WEAK SIGNAL, SIGNAL LOST on a picture that stands still, the goggles' battery; `Recording too`: also NO REC. `Off`: none, SIGNAL LOST neither | Not tried live |
| **Open what the scan finds** | Off | Opens the channel when the scan finds a single transmitter | Not tried live |
| **HUD position**, **HUD size** | Top, Medium | Where and how large the HUD is | Flown |

## Development: dev.conf

The switches for development are not in the menu. They are read from `/data/tinkerglass/data/open_ofdm/dev.conf`, one
`key=value` a line with the keys and values the menu had ([`view/dev_conf.h`](../view/dev_conf.h)); without the file,
everything is as released. A key in `dev.conf` also wins over the same key of the menu.

| Key | Values (default) | What it does |
|---|---|---|
| `engine` | `E3T`, `DSP`, `DSP 4 antennas`, `DSP 4 antennas (upstream)`, `DSP (recommended)` | `DSP`: 2 antennas. `DSP 4 antennas (upstream)`: earlynerd's firmware of `67d9f44` unchanged ([`ant4u/`](../ant4u/README.md)) |
| `weights` | `Off`, `On`, `Faster` (default with DSP), `On + corrected`, `Faster + corrected`, `Steadier`, `Steadier + corrected` | DSP 4 antennas: how the weights follow, see [TECHNICAL.md](TECHNICAL.md). The raw switches of before (`follow`, `follow_fast`, `steady`, `follow_fix`) work too |
| `rx_log` | `0`, `1` | With weights that follow: the radio chip's gain, levels and weights in the log. Never run on the radio |
| `pair` | `0`, `1` | E3T v4, Quad, wide: the best mix of the antennas for every carrier. Never run on the radio |
| `ant_fast` | `0`, `1` | E3T v4, 4 antennas: new weights every 0.8 ms instead of 1.6 ms. Simulated |
| `look_short` | `0`, `1` | E3T v4: 11 symbols looked ahead instead of 15. Simulated |
| `c2d` | `Off`, `4 strips`, `9 strips`, `15 strips` | The 2D unit stretches the picture. Never run on the goggles |
| `panel_rows` | `0`, `1` | With Panel at camera rate: the panel reads its rows faster. Simulated |
| `direct` | `0`, `1`, `2` | Writes every row into the shown picture. Bench only. `2`: only while the panel runs at the camera's rate, never at its own 100 Hz, where it tears all the time. `2` was never run on the goggles |
| `radio_part` | `32`, `16`, `8`, `4` | DSP 4 antennas: symbols in one USB transfer, for less latency ([below](#less-latency)). Takes the firmware `ap_ofdm4p2.bin`; not with `Steadier`, `+ corrected` or `rx_log`. Never run on the radio |
| `radio_soon` | `0`, `1` | With `radio_part`: the radio chip slices 4 symbols right after its work on them instead of after the next 4, whenever it has the time ([below](#less-latency)). Never run on the radio |
| `ahead` | us, `100` to `3000` (`800`) | With Panel at camera rate: how much sooner than needed a picture is ready for the panel. Less is sooner, and tears or repeats more often. Simulated |
| `trim` | `0`, `1` | With Panel at camera rate: sets the panel once more, at most 3 times a camera, when it is going to be late or early ([below](#the-panel-drifts)). Only while the OSD says `DISARMED`; the picture is black for a moment each time. Not while DJI's recorder runs. Simulated |
| `panel90` | `0`, `1` | With Panel at camera rate: the panel at 90 Hz for 540p90, which else runs at 100 Hz. This panel was never given that rate. Simulated |
| `cpu_awake` | `0`, `1` | Keeps the goggles' processor out of deep sleep while OpenOFDM runs (`/dev/cpu_dma_latency`). Costs battery and heat; the log says whether it was allowed. Never run on the goggles |
| `gain` | dB (`12`) | The receiver's gain at the start and for the scan |
| `hide`, `conceal` | `0`, `1` (`conceal` also `2`) | Glitch cleanup's two halves, over the menu's choice |
| `lost` | `0`, `1` | SIGNAL LOST apart from Warnings |
| `rec_switch` | `1`, `0` | `0`: the OSD's `&0`..`&9` start nothing and are drawn |
| `testmode` | `0`, `1` | **What do these do?** also runs the test plan `data/open_ofdm/testplan.txt` ([`testplan.h`](../testplan.h)): OK is *Next test*, RIGHT *Restart tests*. A test's keys that the menu does not have, and its `engine`, are written into `dev.conf` |

### Less latency

From a row complete on the air to the panel showing it, DSP with 4 antennas, by `test/genlock_test.c`. The radio chip's times in it
are counted from its source, not measured, so take the differences and not the absolute values. None of it was run on the goggles.

| `dev.conf` | 720p60 | 540p90 |
|---|---|---|
| nothing | 4.56 ms | 8.18 ms (panel at 100 Hz) |
| `panel90=1` | | 5.63 ms |
| `radio_part=8` (with `panel90=1` for 540p90, as all below) | 3.59 ms | 4.67 ms |
| `direct=2` | 3.80 ms | 4.17 ms |
| `radio_part=8`, `direct=2` | 2.77 ms | 3.18 ms |
| `radio_part=8`, `direct=2`, `ahead=400` | 2.38 ms | 2.81 ms |
| `radio_part=4`, `direct=2`, `ahead=400` | 2.21 ms | 2.63 ms |
| the same and `radio_soon=1`, if the chip has the time | 2.05 ms | 2.47 ms |

Try them one at a time, on the bench. `usb2sync` in the log counts from the USB transfer, so it does not show what `radio_part`
gains: only filming both goggles does.

Whether the radio chip has the time decides what `radio_part` and `radio_soon` gain. Four symbols last 156 us. `radio_part` gains its
full amount if the DSP's work on them and the slicing take less than about 136 us together, `radio_soon` if they and the AP's part do. The
firmware measures all three and takes the slower way by itself while they do not fit. The log says at the end how often `radio_soon` was
used (`sliced right after their own work`) and what the DSP and the AP took for 32 symbols (`ap_avg`).

#### The panel drifts

The table above is for the first minute. The panel's rate cannot be corrected without the picture going black, so it is set a few ppm slow
on purpose, and the camera's own rate moves by some ppm while it warms up. 5 ppm are 1.5 ms after five minutes, for every row. `trim=1`
puts that right on the ground, once the rate is better known, and aims at where the rate is going. In flight nothing is done.

Five minutes at 720p60, armed after two, with the camera's rate known from an earlier run; mean of the whole time, simulated:

| Camera's rate moves by | Nothing | `trim=1` | `radio_part=8`, `direct=2`, `ahead=400` | The same and `trim=1` |
|---|---|---|---|---|
| 0 | 5.60 ms | 5.14 ms | 2.96 ms | 2.02 ms |
| 8 ppm slower | 6.40 ms | 4.70 ms | 2.92 ms | 2.26 ms |
| 8 ppm faster | 5.01 ms | 4.87 ms | 2.45 ms | 2.34 ms |

- How much a real camera drifts was not measured: the 8 ppm are an assumption. The log's `slack` tells how late the sync is, and with `trim`
  also `soon` (how late it will be in two minutes) and `trims`.
- It needs Betaflight's OSD element *Disarmed*, and about a minute and a half on the ground to do most of its work.
- The stored rate being another camera's, or a camera that moves by 15 ppm, and arming after 45 s: with `direct` up to a quarter of the pictures
  tear on average then, with `trim` or without it.

## Known problems

- **Panel at camera rate**: when the first seconds of reception were uneven, the panel may be set once more, only while the OSD says `DISARMED`: the picture is black for another moment. If you arm before that, it can stay a few milliseconds later than it has to be until you land.
- **With a weak signal** `DSP` loses the picture earlier than `E3T` (simulated). Use `E3T` for distance.
- **A `DSP` engine that does not start** shows a message and brings the DJI radio back. `E3T` is not tried in its place.

## Full descriptions

The goggles keep a mod.json of at most 12 KiB as compact JSON (`limits.mod_manifest_max`, checked by
`tools/test/test_manifest_size.py`). The full text of each setting:

- **Settings** (`ui_mode`): Simple shows Engine, Recording, Start recording, Resume last channel, OSD and HUD; Advanced all the settings. Only what is shown changes: a hidden setting keeps its value and still counts.
- **Engine** (`engine`): Where the signal is demodulated. DSP (recommended), by earlynerd: in the radio chip itself, with all 4 antennas and weights that follow a moving aircraft, faster; the lowest latency (about 3 ms behind the HDZero goggles) and the cleanest picture in our flights; wide band only. E3T, by yi5: in the goggles' main processor, from raw samples of 4 antennas; about 10 ms more latency and more glitches, but it also receives the narrow band (540p60) and holds on longer at distance. Takes effect the next time a channel is opened: leave with BACK and open it again. If DSP does not start, a message says so; nothing else is tried in its place. A file of before with DSP, DSP 4 antennas or DSP 4 antennas (upstream) is read as DSP (recommended); the others are in dev.conf.
- **Recording** (`recording`): What the Record button and the radio switch start, as long as OpenOFDM runs. Off: nothing. DJI (30 fps): the goggles' own recorder, a DJI_nnnn.MOV with the OSD in it. Lossless (60 fps): every received picture written to the SD card as it came off the air, all 60 a second, at their true times, not encoded again; 620 MB a minute and a fast card; the files (folder OpenOFDM) do not play in the goggles, tools/cells2video.py turns them into MP4 videos on a computer. The default since v0.2.2 (before: Both). Both: the two at the same time, but DJI's recording often breaks up then; if DJI's recorder stops by itself (a full card), the lossless one stops too. Takes the place of Lossless recording (cells): Off there is DJI here, Both is Both, Lossless only is Lossless.
- **Start recording** (`rec_start`): Switch or button: the Record button, and Betaflight's OSD element AUX value as &0 .. &9 (the radio switch), which is always on now: a change of the switch starts or stops, and a switch that is on already when the channel opens starts too. The sign comes with the picture, so a picture of another pilot can carry it as well. Automatic: also once by itself at the first picture each time a channel is opened; the button or the switch stop it, and it does not start again until the channel is opened again. Leaving OpenOFDM ends every recording. Record by radio switch (rec_switch) is gone; dev.conf rec_switch=0 turns the switch off.
- **Resume last channel** (`at_start`): Opens the channel last watched by itself, once after the goggles are switched on, 10 seconds after the menus are up, with either engine. If the radio's own processors are not through with their start yet for DSP (IPC not ready in the log), it is opened again 5 seconds later, twice at most. BACK leads to DJI's menus as always. Not while Analog has the radio.
- **OSD** (`osd`): Decode and display the flight controller's MSP DisplayPort OSD from the OpenOFDM data link.
- **HUD** (`hud_side`): Active antenna, channel, signal level, mode, and goggles battery. Center draws a slim single-row strip at the top or bottom edge (top center by default); hides under DJI menus.
- **E3T receiver** (`rx`): E3T only. Flown is the receiver with the most flights, the one of the first version. v3 has a new gain control, a surer lock and picture starts found deeper in noise. v4 also has a better channel estimation and holds its lock through a fade. v4 has flown only a few times, v3 not yet. A change tunes anew: the picture is gone for a second or two, so change it on the ground.
- **DC per radio frame** (`dc_frame`): With v3 and v4: takes the receiver's own offset off every radio frame instead of following it slowly. Meant for weak signals. Flown never does it. A change tunes anew, as with Receiver.
- **Antennas** (`diversity`): Quad monitors all four antennas and switches with OFDM-safe hysteresis when another antenna is stronger; Single locks onto the strongest antenna at tune time.
- **Glitch cleanup** (`broken`): Show: as received. Soften: a block that was received badly is drawn soft and in the colour around it instead of as a coloured flash; nothing old is shown, but thin things such as wires and branches can vanish in a soft spot. Hide: single white, black or coloured blocks that stand out are replaced by the same place of the picture before (never more than 2 pictures old) or by a smooth patch between the neighbours; only where reception was uncertain. Hide rows: also a row with an eighth of its cells in doubt is shown whole as in the picture before (at most 6 pictures in a row). With E3T, Hide and Hide rows soften instead: E3T could not be flown with them. When the signal is really gone most of the picture stays broken: land or turn back as without them.
- **RF Band** (`band`): Auto detects Wide (720p60/540p90/1080p30, 27 MS/s) vs Narrow (540p60, 17 MS/s) from cyclic prefix on each tune. DSP always receives Wide.
- **Picture** (`aspect`): 16:9 Fullscreen stretches the picture over the whole panel, as the goggles these transmitters are made for show a 16:9 camera (720p60 arrives squeezed to 960x720). Native shows it pixel for pixel in the middle. Camera shape is as high as Fullscreen, but 4:3 with black sides for a 4:3 camera (as the transmitter reports it) and for the 540 modes.
- **Early display** (`early`): Hands a picture to the display while its last rows are still being written, timed to be ahead of the panel: up to one refresh (10 ms) less latency. Turn it off if the bottom of the picture tears.
- **Panel at camera rate** (`match`): Experimental. The panel is set to the camera's 60 Hz, in step with it: less latency and even motion. The picture goes black for a moment then: after 20 seconds of clear picture the first time, about 2 seconds after the picture once the camera's rate is known, and once more about 4 seconds after a new battery. Never in flight if Betaflight's OSD element Disarmed is on the screen: the panel is then set only while it says DISARMED. Needs Early display and a stretched Picture; for 720p60, 1080p30 and 540p60, the last two only simulated. DJI's recorder gets only 30 pictures a second meanwhile, or all 60 with Record all 60 pictures.
- **Set the panel first** (`match_first`): Not flown yet. For Panel at camera rate, which has no effect while DJI's recorder runs. A recording asked for while the panel is about to be set starts right after it, 6 seconds later at the latest (the link bar says WAIT). While the OSD says DISARMED, the first 2 or 3 seconds of a known camera are kept back, so that the picture does not go black once it is there, and a recording that runs already is interrupted once for about a second and goes on in a new file. In flight nothing of this happens: the panel stays at 100 Hz and the recording goes on.
- **Record all 60 pictures** (`rec_all`): Experimental, not tested on the goggles yet. While the panel runs at the camera's 60 Hz (Panel at camera rate), a recording gets every picture instead of every second one, as DJI does it with an aircraft of 60 fps. Only for a recording begun after the panel has changed its rate. Changes one value in DJI's media service while a recording of ours runs. Nothing changes at the panel's own 100 Hz.
- **Recordings at true speed** (`rec_times`): Once a recording is over, its file gets frame times that add up to the time it really took: DJI's own make it play too slow. Only the times are written, never the pictures. Off by default: it changes the finished file on the SD card and has hardly been tested.
- **OSD characters** (`osd_font`): With symbols adds Betaflight's own signs to the large letters: battery, link quality, arrows, horizon, cross hairs, units. Betaflight font has its smaller letters as well. Letters only leaves the signs out.
- **Warnings** (`warnings`): Signal and battery: WEAK SIGNAL when more than about a tenth of the picture is wrong, SIGNAL LOST on the last picture when nothing new came for 0.3 seconds (afterwards the first picture is shown only once it is whole), and the goggles' battery at 15 %. Recording too: also NO REC when the radio's record switch is on, or the quad is armed, and nothing is recorded, and when the SD card is missing or nearly full. Armed is known only if the OSD has Betaflight's element Disarmed. Off: none of them. Signal lost warning (lost) is part of this now.
- **Open what the scan finds** (`scan_open`): When Scan Now finds a single transmitter, its channel opens after 3 seconds. With a second one about as strong on another channel, the strongest is marked and you choose.
- **HUD position** (`hud_vpos`): Top, Middle or Bottom when on the Left or Right side; with Center, Bottom moves the strip to the bottom edge.
- **HUD size** (`hud_size`): The reception HUD's size.
