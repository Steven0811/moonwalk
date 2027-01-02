"""Run first on the robot computer: python3 selftest.py  (numpy only). Replays test_vectors.npz through slow_ctrl.py."""
from pathlib import Path

import numpy as np

from slow_ctrl import LeanFilter, SlowCtrl

H = Path(__file__).resolve().parent
d, c = np.load(H / "test_vectors.npz"), SlowCtrl(H / "params.npz")
e = max(float(np.abs(c.step(t, q, l, r, 0.02) - g).max()) for t, q, l, r, g in zip(d["t"], d["enc"], d["lean"], d["rate"], d["cmd"]))
print(f"max difference {e:.6f} deg over {len(d['t'])} steps:", "PASS" if e < 1e-3 else "FAIL")
f = LeanFilter()                       # body tilts forward at 2 deg/s for 1 s, accelerometer reads the same
for i in range(50):
    y = f.step(0.04 * i, 2.0, 0.02)
print(f"LeanFilter after a 2 deg forward tilt: {y:+.2f} deg:", "PASS" if 1.8 < y < 2.2 else "FAIL")
