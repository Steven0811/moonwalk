"""v6: dynamic (actual) servo torque folded over one gait cycle, with the speed-dependent available torque.

    ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/dynamic_torque.py OUT.csv rl=<run> rule=<run> [...]

Uses the torque the servo model applied at every physics step (1 kHz, `tau` in trace.npz: gravity, ground reaction,
inertia and the servo's PD action, no smoothing) and the available torque at that instant (`avail`: stall torque on the
linear torque-speed curve, 0.88 N·m x (1 - |speed| / 7.64 rad/s) when torque and motion share a direction). Steady
cycles only (as tools/rl_report_data.py). Per run, joint and one of 80 bins over the cycle:
    tau   lo / mid / hi = p5 / median / p95 of the signed torque [N·m]
    avail lo / mid / hi = p5 / median / p95 of the available torque [N·m]
    ratio lo / mid / hi = p50 / p99 / max of |tau| / avail
Also prints per joint: RMS, p99, max of |tau| and max / p99 of |tau| / avail.
Output CSV: t_s, panel (tau / avail / ratio), series (joint), run, lo, mid, hi.
"""
import sys
from pathlib import Path

import numpy as np

JOINTS = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]


def main():
    out, runs = Path(sys.argv[1]), dict(a.split("=", 1) for a in sys.argv[2:])
    rows = []
    for name, r in runs.items():
        z = np.load(Path(r) / "trace.npz", allow_pickle=True)
        t, T = z["t"], float(z["cycle"])
        tg = np.nan_to_num(z["tc"], nan=-1.0)
        st = (t >= float(z["t_startup"])) & (tg >= T)                 # control steps (100 Hz)
        n = min(len(t), len(z["tau"]) // 10)
        k = np.repeat(np.arange(n), 10)                               # physics step -> control step
        tau, av = z["tau"][: n * 10], z["avail"][: n * 10]
        sel = st[k]
        tau, av, kk = tau[sel], av[sel], k[sel]
        e = np.linspace(0, T, 81)
        b = np.clip(np.digitize(np.mod(tg[kk], T), e) - 1, 0, 79)
        ratio = np.abs(tau) / np.maximum(av, 1e-6)
        for j, J in enumerate(JOINTS):
            a = np.abs(tau[:, j])
            print(f"{name:5s} {J:14s} RMS {np.sqrt((tau[:, j] ** 2).mean()):.3f}  p99 {np.percentile(a, 99):.3f}  "
                  f"max {a.max():.3f} N·m  |tau|/avail p99 {100 * np.percentile(ratio[:, j], 99):.1f} %  "
                  f"max {100 * ratio[:, j].max():.1f} %  avail min {av[:, j].min():.3f}")
            for i in range(80):
                m = b == i
                tb = round(float(e[i] + e[i + 1]) / 2, 4)
                x = tau[m, j]
                rows.append((tb, "tau", J, name, *np.percentile(x, [5, 50, 95])))
                if name == "rl":
                    rows.append((tb, "avail", J, name, *np.percentile(av[m, j], [5, 50, 95])))
                    rr = ratio[m, j]
                    rows.append((tb, "ratio", J, name, np.median(rr), np.percentile(rr, 99), rr.max()))
    with open(out, "w") as f:
        f.write("t_s,panel,series,run,lo,mid,hi\n")
        for r_ in rows:
            f.write(f"{r_[0]},{r_[1]},{r_[2]},{r_[3]},{r_[4]:.4f},{r_[5]:.4f},{r_[6]:.4f}\n")
    print(f"-> {out} ({len(rows)} rows)")


if __name__ == "__main__":
    main()
