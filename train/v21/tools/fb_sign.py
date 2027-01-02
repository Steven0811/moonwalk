"""v21: sign of the lean feedback per stage from contact geometry (tools/kin_lean.py) on the real v21 runs: median d(lean)/d(ankle) of each foot.
u is added to BOTH ankles; it is stabilising only where the sum is > 0.   python3 tools/fb_sign.py"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from kin_lean import solve, gap
from lib.stage_data import load_v21
print("| stage | s | n | d lean/d L ankle | d lean/d R ankle | sum (both, as run) | L bears on | R bears on | R contact - L contact mm |\n|---|---|---|---|---|---|---|---|---|")
S = load_v21(None, 15); off = {}
for s in S:                                              # flat readings: L at the start of 2 R up / 2 L up, R at the start of 2 L up
    if s["step"] == "2 L up": off[s["folder"]] = np.median(s["fp"][:50], 0)
d0 = np.median(list(off.values()), 0)
for st in ["1 L down", "2 R up", "3 L slide", "1 R down", "2 L up", "3 R slide"]:
    for a, b in ((0, .33), (.33, .67), (.67, 1.01)):
        R, c = [], []
        for s in S:
            if s["step"] != st: continue
            o = off.get(s["folder"], d0)
            for i in np.flatnonzero((s["s"] >= a) & (s["s"] < b))[::25]:
                m = s["meas"][i].copy(); m[2] -= o[0]; m[5] -= o[1]
                k = solve(m, s["lean"][i])
                if k is None: continue
                d = []
                for j in (2, 5):
                    p, q = m.copy(), m.copy(); p[j] += .3; q[j] -= .3
                    x, y = solve(p, k), solve(q, k); d.append(np.nan if x is None or y is None else (x - y) / .6)
                lo = gap(m, k)[1]; R.append((*d, lo["R"][2] - lo["L"][2])); c.append((lo["L"][1], lo["R"][1]))
        if R:
            R = np.array(R, float); md = np.nanmedian(R, 0); w = [max(set(x), key=x.count) for x in zip(*c)]
            print(f"| {st} | {a:.2f}-{min(b,1):.2f} | {len(R)} | {md[0]:+.2f} | {md[1]:+.2f} | {md[0]+md[1]:+.2f} | {w[0]} | {w[1]} | {md[2]:+.0f} |")
