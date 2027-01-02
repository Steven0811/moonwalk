"""v21: where is the centre of mass relative to the front contact in the real v21-controller stages? Static model of cad/v7 with the
measured masses; encoders + filter lean, flat-foot reading removed per foot. Output: margin (mm) to the R front wheel in `2 L up`, and whether
the robot was turning forward faster or slower there (the balance point is where the acceleration changes sign).
    python3 tools/tip_margin.py"""
import sys
from pathlib import Path
import numpy as np
V = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(V), str(V / "snapshot" / "fw" / "firmware" / "host")]
import static_model as sm
from lib.stage_data import load_v21
sm.use_measured(True)
if sm.ELECTRONICS:
    sm.ELECTRONICS.append(("battery (by difference, position assumed)", 15.99, (0.0, 0.0, 50.0)))
print("electronics", bool(sm.ELECTRONICS), "mass", round(sm.body({"L": (0, 0, 0), "R": (0, 0, 0)})[2], 1))
pts = []
for s in load_v21(["2 L up"], 15):
    # encoder + mount offset of the R foot: flat at the stage start and end -> median reading there
    oR = float(np.median(s["fp"][:50, 1])); oL = float(np.median(s["fp"][:50, 0]))
    print(s["folder"], s["outcome"], f"flat reading L {oL:+.1f} R {oR:+.1f}")
    rt = np.convolve(s["rate"], np.ones(7) / 7, "same"); ac = np.gradient(rt, 0.02)
    for i in range(20, s["n"] - 4, 4):
        m = s["meas"][i].copy(); m[2] -= oL; m[5] -= oR
        legs, com = None, None
        r = sm.body({"L": tuple(m[:3]), "R": tuple(m[3:])}, pelvis_pitch=-s["lean"][i])
        legs, com = r[0], r[1]
        f = legs["R"]["pts"]; l = legs["L"]["pts"]
        pts.append((s["s"][i], com[1] - f["front_wheel"][0], l["front_wheel"][0] - f["front_wheel"][0], l["pad_rear"][1] - min(v[1] for v in l.values()), s["lean"][i], rt[i], ac[i], s["fp"][i, 1] - oR, s["outcome"] != "done"))
        if 0.55 < s["s"][i] and i % 12 == 8:
            p = pts[-1]; print(f"  s {p[0]:.2f} com - R front wheel {p[1]:+6.1f} mm | L wheel - R wheel {p[2]:+6.1f} | L pad above lowest {p[3]:+.1f} | lean {p[4]:+.1f} rate {p[5]:+.1f} acc {p[6]:+.0f} R pitch {p[7]:+.1f}")
P = np.array(pts, float)
up = P[:, 7] < -1.5
print("R heel up: n", up.sum()); 
for a, b in ((-20, -8), (-8, -4), (-4, -2), (-2, 0), (0, 2), (2, 4), (4, 8), (8, 20)):
    k = up & (P[:, 1] >= a) & (P[:, 1] < b)
    if k.sum() > 3: print(f"  com ahead {a:+d}..{b:+d} mm: n {k.sum():3d} median forward acceleration {np.median(P[k, 6]):+.0f} deg/s2")
