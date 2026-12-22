# SPDX-License-Identifier: AGPL-3.0-or-later
"""python3 tools/test/test_cells2video.py [FOLDER]: cells2video.py tells a recording's length by its first picture's size
and rate, for 720p60 and 540p90, in files with the rate in the record (0.2.3 on) and from before. FOLDER: for the made-up
files (default: a temporary one under $TMPDIR)."""
import os
import struct
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import cells2video as cv


def record(path, size, frame, long_every, band, period_ns, pictures, at=120, version=1):
    """A file of `pictures` records of `size` bytes whose headers are as view/cells_file.h writes them (at=84: as the
    540p90 test builds wrote the rate)."""
    h = bytearray(128)
    struct.pack_into('<IHHII', h, 0, 0x4C43464F, version, 1, size, 0)
    h[46], h[47] = band, long_every
    struct.pack_into('<H', h, 48, frame)
    struct.pack_into('<I', h, at, period_ns)
    with open(path, 'wb') as f:
        for _ in range(pictures):
            f.write(h + bytes(size - 128))


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else None
    with tempfile.TemporaryDirectory(dir=folder) as d:
        cases = (  # mode, size, frame, long_every, band, period, pictures: 2 s each
            ('720p60', 172032, 426, 7, 0, 16666920, 120),
            ('540p90', 102400, 284, 11, 0, 11111111, 180),
        )
        for name, size, frame, every, band, period, n in cases:
            for keep, at, version in ((True, 120, 1), (True, 120, 2), (True, 84, 1), (False, 120, 1)):
                p = os.path.join(d, 'OFDM_0001.cells')
                record(p, size, frame, every, band, period if keep else 0, n, at, version)
                got = cv.first_picture(p)
                assert got and got[0] == size and abs(got[1] - period * 1e-9) < 1e-6, (name, keep, got)
                mb = os.path.getsize(p) / 1e6
                s = cv.about_seconds([p], mb)
                assert abs(s - 2.0) < 0.01, (name, keep, s)
        p = os.path.join(d, 'junk.cells')
        with open(p, 'wb') as f:
            f.write(b'x' * 4096)
        assert cv.first_picture(p) is None and abs(cv.about_seconds([p], 620) - 60) < 1e-9
    print('cells2video ok')


if __name__ == '__main__':
    main()
