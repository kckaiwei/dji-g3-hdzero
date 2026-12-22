# SPDX-License-Identifier: AGPL-3.0-or-later
"""python3 tools/test/test_source_rate.py: sidebyside.py's source clock at 60 and at 90 pictures a second (540p90), on
made-up timestamps. Needs numpy only (OpenCV is stood in for, nothing is drawn)."""
import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
try:
    import cv2  # noqa: F401
except ImportError:
    sys.modules['cv2'] = types.ModuleType('cv2')
import sidebyside as sb


class Clip:
    def __init__(self, fps, n=900, drop=(), jitter=0.0015, seed=1):
        rng = np.random.default_rng(seed)
        k = np.array([i for i in range(n) if i not in set(drop)])
        self.pts = k / fps + rng.uniform(-jitter, jitter, len(k))
        self.n = len(k)
        self.gap = float(np.median(np.diff(self.pts)))
        self.k = k


def main():
    for fps in (60, 90):
        c = Clip(fps, drop=range(300, 305))
        t, f = sb.own_ticks(c)
        assert abs(f - fps) < 0.5 and np.array_equal(t, c.k - c.k[0]), (fps, f)
        assert sb.nominal(f) == fps
    assert sb.nominal(50) == 60 and sb.nominal(59.94) == 60 and sb.nominal(89.9) == 90
    dji = Clip(50)                                   # DJI's ~50 of a 90 fps camera: 60 unless told
    assert sb.own_ticks(dji)[1] == 60.0 and abs(sb.own_ticks(dji, 90)[1] - 90) < 1e-9
    a, b = Clip(90, seed=2), Clip(90, jitter=0.004, seed=3)  # the steadier 90 fps clock wins, as at 60
    assert sb.steadiness(a) < sb.steadiness(b)
    assert sb.steadiness(Clip(60)) < sb.steadiness(Clip(50))
    print('source rate ok')


if __name__ == '__main__':
    main()
