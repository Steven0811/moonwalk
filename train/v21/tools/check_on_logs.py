"""v21: run the exported controller on REAL logs (open loop: what would it have commanded) and check the IMU signs.
    python3 tools/check_on_logs.py handoff/slow_ctrl_8s/params.npz"""
import csv, sys
from pathlib import Path
import numpy as np
V = Path(__file__).resolve().parents[1]; sys.path[:0] = [str(V), str(V / "handoff" / "slow_ctrl_8s")]
from lib.stage_data import BENCH, J, load
from slow_ctrl import SlowCtrl
import yaml
cal = yaml.safe_load((V.parents[1] / "firmware" / "calibration.yaml").read_text())
ax = -np.array(cal["imu_mount"]["pitch_axis"])      # measured: forward lean rate = -(gyr . pitch_axis)
NM = ["1 L down", "2 R up", "3 L slide", "1 R down", "2 L up", "3 R slide"]
cc, gain, lag, rows = [], [], [], {n: [] for n in NM}
for s in load(t_max=60):
    d = list(csv.DictReader(open(BENCH / "slow_gait" / s["folder"] / "move.csv")))
    g = lambda k: np.array([float(x.get(k) or 0) for x in d])
    t, ln = g("wall_s"), g("lean_deg")
    gyr = np.stack([g(f"imu_gyr_{a}_dps") for a in "xyz"], 1) @ ax
    tt = np.arange(t[0], t[-1], 0.02); L = np.interp(tt, t, ln); G = np.interp(tt, t, gyr)
    sm = lambda x: np.convolve(x, np.ones(11) / 11, "same")
    dl = np.gradient(sm(L), 0.02)
    c = [np.corrcoef(sm(G)[20:-20 - k], dl[20 + k:len(dl) - 20])[0, 1] for k in range(0, 15)]
    k = int(np.argmax(np.abs(c))); cc.append(c[k]); lag.append(k * 20)
    gain.append(np.polyfit(sm(G)[20:-20 - k], dl[20 + k:len(dl) - 20], 1)[0])
    ctl = SlowCtrl(sys.argv[1]); ctl.tau = 0.0
    k0 = NM.index(s["step"]); u = []; rate = 0
    enc = np.stack([g(f"{j}_meas_deg") for j in J], 1)
    sent = np.stack([g(f"{j}_goal_sent_deg") for j in (J[2], J[5])], 1)
    for i in range(len(t)):
        x = np.clip(float(g_s), 0, 1) if (g_s := d[i]["s"]) else 0
        # invert the quintic for the time inside the stage
        lo, hi = 0.0, 1.0
        for _ in range(24):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if m ** 3 * (10 - 15 * m + 6 * m * m) < x else (lo, m)
        q = ctl.step(ctl.T[:k0].sum() + min(lo, 0.9999) * ctl.T[k0], enc[i], ln[i], gyr[i], 0.02)
        u.append([ctl.u, q[2] - sent[i, 0], q[5] - sent[i, 1]])
    u = np.array(u); rows[s["step"]].append([np.abs(u[:, 0]).max(), np.median(u[:, 0]), np.std(np.diff(u[:, 0])), np.median(u[:, 1]), np.median(u[:, 2])])
print(f"d(lean)/dt against -(gyro.pitch_axis): corr median {np.median(cc):+.2f} (min {np.min(cc):+.2f}), slope median {np.median(gain):+.2f}, lean lags the gyro by {np.median(lag):.0f} ms, {len(cc)} stages")
print("| stage | n | feedback max abs | median | step noise std | new - sent ankle goal, median L / R |\n|---|---|---|---|---|---|")
for n in NM:
    r = np.median(rows[n], 0); print(f"| {n} | {len(rows[n])} | {r[0]:.2f} | {r[1]:+.2f} | {r[2]:.3f} | {r[3]:+.2f} / {r[4]:+.2f} |")
d = np.load(sys.argv[1]); tab = d["table"]; T = d["T"]
q = tab.copy(); q[..., 4] -= q[..., 0] - q[..., 1]; q[..., 5] -= q[..., 2] - q[..., 3]
print("ranges hip", q[..., [0, 2]].min().round(1), q[..., [0, 2]].max().round(1), "knee", q[..., [1, 3]].min().round(1), q[..., [1, 3]].max().round(1), "ankle (no bias / feedback)", q[..., 4:].min().round(1), q[..., 4:].max().round(1))
print("peak plan speed deg/s", max(float(np.abs(np.diff(q[k], axis=0)).max() * 100 * 1.875 / T[k]) for k in range(6)).__round__(1), "| jump between stages deg", round(max(float(np.abs(q[k, -1] - q[(k + 1) % 6, 0]).max()) for k in range(6)), 3))
print("ready pose (t = 0): L hip, knee, ankle", (q[0, 0, [0, 1, 4]] + [0, 0, d["bias"][0, 5]]).round(2), "R", (q[0, 0, [2, 3, 5]] + [0, 0, d["bias"][1, 5]]).round(2))
