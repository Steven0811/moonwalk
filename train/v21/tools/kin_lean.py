"""v21: is the lean in the real `2 L up` / `3 R slide` set by geometry? Solve, from the encoders alone, the lean at which the robot rests on both
feet (lowest point of L and of R on one floor), compare it with the gyro-filter lean, and give d(lean)/d(ankle) for each ankle.
Feedback that is to push the body back when it leans forward needs d(lean)/d(ankle) > 0 (u < 0 then).   python3 tools/kin_lean.py [step]"""
import sys
from pathlib import Path
import numpy as np
V = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(V), str(V / "snapshot" / "fw" / "firmware" / "host")]
import static_model as sm
from lib.stage_data import load_v21


def gap(m, lean):
    lo = {}
    for c, a in (("L", 0), ("R", 3)):
        p = sm.leg_fk(m[a], m[a + 1], m[a + 2], pitch=-lean)["pts"]
        n = min(p, key=lambda k: p[k][1]); lo[c] = (p[n][1], n, p[n][0])
    return lo["L"][0] - lo["R"][0], lo


def solve(m, near):
    """Root of gap(lean) nearest to `near`, and its slope; None if there is none within 8 deg."""
    g = np.arange(near - 8, near + 8.01, 0.1)
    v = np.array([gap(m, x)[0] for x in g])
    k = np.flatnonzero(np.sign(v[:-1]) != np.sign(v[1:]))
    if not len(k):
        return None
    r = [g[i] - v[i] * 0.1 / (v[i + 1] - v[i]) for i in k]
    return min(r, key=lambda x: abs(x - near))


if __name__ == "__main__":
    for s in load_v21([sys.argv[1] if len(sys.argv) > 1 else "2 L up"], 15):
        oL, oR = np.median(s["fp"][:50], 0)
        M = s["meas"].copy(); M[:, 2] -= oL; M[:, 5] -= oR
        print(s["folder"], s["step"], s["outcome"])
        idx = [i for i in range(0, s["n"], 8) if 0.45 < s["s"][i] < 0.995]
        R = []
        for i in idx:
            m, ln = M[i], s["lean"][i]
            dz, lo = gap(m, ln); k = solve(m, ln)
            d = []
            for j in (2, 5):
                a, b = m.copy(), m.copy(); a[j] += 0.3; b[j] -= 0.3
                x, y = solve(a, k if k is not None else ln), solve(b, k if k is not None else ln)
                d.append((x - y) / 0.6 if x is not None and y is not None else np.nan)
            R.append((s["s"][i], ln, np.nan if k is None else k, dz, d[0], d[1]))
            print(f"  s {s['s'][i]:.2f} lean {ln:+5.1f} geometry {R[-1][2]:+5.1f} | L-R height {dz:+.2f} mm | bears on L {lo['L'][1]}, R {lo['R'][1]}, {lo['R'][2] - lo['L'][2]:+.0f} mm apart | d lean/d ankle L {d[0]:+.1f} R {d[1]:+.1f} | u {s['u'][i]:+.1f}")
        R = np.array(R, float); ok = np.isfinite(R[:, 2])
        print(f"  corr(lean, geometry) {np.corrcoef(R[ok, 1], R[ok, 2])[0, 1]:+.2f}, rms difference after the mean {np.std(R[ok, 1] - R[ok, 2]):.2f} deg")
