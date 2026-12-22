#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""cells2video.py - the goggles' lossless recordings (.cells) to normal MP4 videos, in one go.

    python3 tools/cells2video.py                      # finds the SD card by itself, videos into ./OpenOFDM-videos
    python3 tools/cells2video.py /Volumes/SDCARD      # a card, its OpenOFDM folder, or single .cells files
    python3 tools/cells2video.py -o ~/Movies/fpv --small

Needs Python 3.8+, ffmpeg in the PATH and, the first time, a C compiler (cc, clang or gcc): it builds the
converter tools/cells.c next to this script by itself. Windows: run it in WSL (Ubuntu), the card is under /mnt/<letter>.
The card is only read. Each video has the camera's rate (60 pictures a second, 90 for 540p90). A recording that the goggles split into parts (OFDM_0001.cells, OFDM_0001_2.cells, ...) becomes
one video. Videos that are there already are skipped (--force makes them again).
"""
import argparse
import glob
import os
import platform
import re
import shutil
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)                     # the mod's folder: view/ and tools/
EXE = os.path.join(HERE, "cells.exe" if os.name == "nt" else "cells")
SOURCES = ["tools/cells.c", "view/ofdm_blocks.c", "view/ofdm_tables.c", "view/ofdm_conceal.c"]
PART = re.compile(r"^(OFDM_\d+)(?:_(\d+))?\.cells$", re.I)


def die(msg):
    print("cells2video: " + msg, file=sys.stderr)
    sys.exit(1)


def converter():
    """The cells program: next to this script, in the PATH, or built now."""
    for c in (EXE, shutil.which("cells")):
        if c and os.path.isfile(c) and os.access(c, os.X_OK):
            if not os.path.isfile(os.path.join(ROOT, SOURCES[0])) or os.path.getmtime(c) >= max(
                    os.path.getmtime(os.path.join(ROOT, s)) for s in SOURCES if os.path.isfile(os.path.join(ROOT, s))):
                return c
    if not all(os.path.isfile(os.path.join(ROOT, s)) for s in SOURCES):
        die("tools/cells.c and view/ are missing: run this script from a full copy of the mod (git clone or the source zip)")
    cc = next((shutil.which(c) for c in ("cc", "clang", "gcc") if shutil.which(c)), None)
    if not cc:
        hint = {"Darwin": "xcode-select --install", "Linux": "sudo apt install build-essential"}.get(platform.system(), "use WSL")
        die("no C compiler found to build the converter once (%s)" % hint)
    print("building the converter (once): tools/cells ...", flush=True)
    cmd = [cc, "-O3", "-D_GNU_SOURCE", "-I" + os.path.join(ROOT, "view"), "-o", EXE] + [os.path.join(ROOT, s) for s in SOURCES] + ["-lm"]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode:
        die("building failed:\n" + r.stderr[-2000:])
    return EXE


def first_picture(path):
    """(bytes, seconds) of the first picture of a .cells file (view/cells_file.h), or None."""
    try:
        with open(path, "rb") as f:
            h = f.read(128)
    except OSError:
        return None
    if len(h) < 128 or struct.unpack_from("<I", h, 0)[0] != 0x4C43464F or struct.unpack_from("<H", h, 4)[0] not in (1, 2):
        return None
    version, size = struct.unpack_from("<H", h, 4)[0], struct.unpack_from("<I", h, 8)[0]
    band, long_every, frame = h[46], h[47], struct.unpack_from("<H", h, 48)[0]
    period = struct.unpack_from("<I", h, 120)[0]                # 0 in files from before 0.2.3: the mode's rate then
    early = struct.unpack_from("<I", h, 84)[0]                  # 540p90 test builds wrote it where marks and engine are now
    if not period and version == 1 and not h[92] and 1000000 <= early <= 100000000:
        period = early
    period *= 1e-9
    if not period and long_every:
        period = (long_every * frame + 1) * 1056 / ((17 if band else 27) * 1e6) / long_every
    return (size, period) if size and period else None


def about_seconds(parts, mb):
    """Length of a recording by the size of its first picture and its rate (60 or 90 a second); else 620 MB a minute."""
    first = first_picture(parts[0])
    return mb * 1e6 / first[0] * first[1] if first else mb / 620 * 60


def card_folders():
    """OpenOFDM folders on mounted cards and drives."""
    pats = ["/Volumes/*/OpenOFDM", "/media/*/*/OpenOFDM", "/media/*/OpenOFDM", "/run/media/*/*/OpenOFDM", "/mnt/*/OpenOFDM"]
    if os.name == "nt":
        pats = ["%s:/OpenOFDM" % d for d in "DEFGHIJKLMNOPQRSTUVWXYZ"]
    return sorted({p for pat in pats for p in glob.glob(pat) if os.path.isdir(p)})


def recordings(paths):
    """{name: [part files in order]} from cards, folders and files."""
    files = []
    for p in paths:
        if os.path.isdir(p):
            sub = os.path.join(p, "OpenOFDM")
            files += glob.glob(os.path.join(sub if os.path.isdir(sub) else p, "*.cells"))
        elif os.path.isfile(p):
            files.append(p)
        else:
            die("not found: " + p)
    rec = {}
    for f in files:
        m = PART.match(os.path.basename(f))
        if not m:
            print("skipping %s (not a recording's name)" % f)
            continue
        rec.setdefault(m.group(1).upper(), []).append((int(m.group(2) or 1), f))
    return {k: [f for _, f in sorted(v)] for k, v in sorted(rec.items())}


def main():
    a = argparse.ArgumentParser(description="Lossless recordings (.cells) of the goggles to MP4 videos.")
    a.add_argument("paths", nargs="*", help="SD card, OpenOFDM folder or .cells files (default: every card found)")
    a.add_argument("-o", "--out", default="OpenOFDM-videos", help="folder for the videos (default ./OpenOFDM-videos)")
    a.add_argument("--no-osd", action="store_true", help="without the flight controller's OSD (default: drawn in, as in the goggles)")
    a.add_argument("--raw", action="store_true", help="broken blocks as received, not hidden (for comparing reception)")
    a.add_argument("--native", action="store_true", help="the picture's own pixels (720p60: 960x720, 540p: 720x536) instead of 16:9")
    a.add_argument("--small", action="store_true", help="smaller files for sharing (crf 23 instead of 16)")
    a.add_argument("--force", action="store_true", help="make videos again that exist already")
    a.add_argument("--list", action="store_true", help="only list the recordings found")
    o = a.parse_args()

    paths = o.paths or card_folders()
    if not paths:
        die("no card with an OpenOFDM folder found; give the card's folder, e.g. cells2video.py /Volumes/NAME")
    recs = recordings(paths)
    if not recs:
        die("no .cells recordings in " + ", ".join(paths))
    for name, parts in recs.items():
        mb = sum(os.path.getsize(f) for f in parts) / 1e6
        print("%s: %d file%s, %.0f MB, about %.0f s" % (name, len(parts), "s" if len(parts) > 1 else "", mb, about_seconds(parts, mb)))
    if o.list:
        return
    if not shutil.which("ffmpeg"):
        die("ffmpeg is not in the PATH (macOS: brew install ffmpeg, Linux: sudo apt install ffmpeg)")
    exe = converter()
    os.makedirs(o.out, exist_ok=True)
    done = failed = 0
    for name, parts in recs.items():
        out = os.path.join(o.out, name + ".mp4")
        if os.path.exists(out) and not o.force:
            print("%s: there already, skipped" % out)
            continue
        cmd = [exe, "video", "--crf", "23" if o.small else "16"]
        cmd += [] if o.no_osd else ["--osd"]
        cmd += [] if o.raw else ["--hide"]
        cmd += ["--native"] if o.native else []
        cmd += ["-o", out + ".part.mp4"] + parts
        print("%s -> %s ..." % (name, out), flush=True)
        r = subprocess.run(cmd)
        if r.returncode == 0 and os.path.exists(out + ".part.mp4"):
            os.replace(out + ".part.mp4", out)
            done += 1
        else:
            failed += 1
            if os.path.exists(out + ".part.mp4"):
                os.remove(out + ".part.mp4")
            print("%s: FAILED" % name, file=sys.stderr)
    print("done: %d video%s in %s%s" % (done, "" if done == 1 else "s", os.path.abspath(o.out), ", %d failed" % failed if failed else ""))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
