"""v18 stage 1: score servo_fit results against the bench (pure numpy; no Isaac).

    python3 tools/servo_score.py step runs/servo_fit/<dir>        # vs firmware/bench/step_response (mean curves)
    python3 tools/servo_score.py playback runs/servo_fit/<dir>    # effective lag / p99 vs the real gait.csv
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lib.lag_metric import effective_lag  # noqa: E402

J = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]
VD = Path(__file__).resolve().parents[1]


def real_steps():
    d = np.load(VD / "runs" / "servo_fit" / "step_real.npz")
    out = {}
    for j in J:
        for dr in ("out", "back"):
            c = d[f"{j}_{dr}"]
            out[f"{j}_{dr}"] = c * np.sign(c[-50:].mean())      # + = toward the goal
    return out


def step_metrics(c, t=None):
    """latency (first > 2 counts), t50, peak speed (5 ms windows), final (mean of last 50 ms)."""
    th = 2 * 360 / 4096
    lat = int(np.argmax(c > th))
    fin = c[-50:].mean()
    t50 = int(np.argmax(c > 0.5 * fin))
    v = np.max(np.diff(c[::5])) / 0.005 if len(c) > 10 else 0
    return lat, t50, v, fin


def score_step(d):
    r = np.load(d / "result.npz")
    grid = json.loads((d / "grid.json").read_text())
    real = real_steps()
    N = len(grid)
    err = np.zeros((N, 6))
    for jj, j in enumerate(J):
        for dr in ("out", "back"):
            s = r[f"{j}_{dr}"]                       # (N, 500)
            rc = real[f"{j}_{dr}"]
            err[:, jj] += np.sqrt(np.mean((s[:, :300] - rc[None, :300]) ** 2, 1)) / 2
    return grid, err, r, real


def score_playback(d, t_steady=8.0):
    r = np.load(d / "result.npz")
    grid = json.loads((d / "grid.json").read_text())
    enc, T, gt, meas = r["enc_deg"], r["target_deg"], r["gait_t_s"], r["meas_deg"]
    st = gt >= t_steady
    real = []
    for jj in range(6):
        lag, rms, _ = effective_lag(T[:, jj], meas[:, jj], st)
        e = meas[1:, jj] - T[:-1, jj]
        real.append((lag * 1e3, rms, np.percentile(np.abs(e[st[1:]]), 99)))
    sim = np.zeros((len(grid), 6, 3))
    for i in range(len(grid)):
        for jj in range(6):
            lag, rms, _ = effective_lag(T[:, jj], enc[:, i, jj], st)
            e = enc[1:, i, jj] - T[:-1, jj]
            sim[i, jj] = (lag * 1e3, rms, np.percentile(np.abs(e[st[1:]]), 99))
    return grid, np.array(real), sim


if __name__ == "__main__":
    mode, d = sys.argv[1], Path(sys.argv[2])
    if mode == "step":
        grid, err, r, real = score_step(d)
        for jj, j in enumerate(J):
            best = np.argsort(err[:, jj])[:5]
            lr = step_metrics(real[f"{j}_out"])
            print(f"{j}: real out lat {lr[0]} ms t50 {lr[1]} v {lr[2]:.0f} final {lr[3]:.2f}")
            for b in best:
                m = step_metrics(r[f"{j}_out"][b])
                print(f"   rms {err[b, jj]:.2f}°  {grid[b]}  -> lat {m[0]} t50 {m[1]} v {m[2]:.0f} final {m[3]:.2f}")
    else:
        grid, real, sim = score_playback(d)
        print("real lag ms / rms / p99:", [f"{x[0]:.0f}/{x[1]:.2f}/{x[2]:.1f}" for x in real])
        for i, g in enumerate(grid):
            dl = sim[i, :, 0] - real[:, 0]
            print(f"{i:3d} lag {[f'{x:.0f}' for x in sim[i, :, 0]]} d {[f'{x:+.0f}' for x in dl]} "
                  f"p99 {[f'{x:.1f}' for x in sim[i, :, 2]]}  {g}")
