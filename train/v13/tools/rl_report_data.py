"""Data for the v5 RL report: per-cycle profiles, pelvis V-t, training curves (CSV, for charts).

  python tools/rl_report_data.py OUT_DIR --run rl=runs/gait/<rl run> --run rule=runs/gait/<zero-policy run> \
         --events runs/rl/<train run>

cycle.csv     t_s, panel, series, run, lo, mid, hi        (80 bins over one 4 s cycle, steady cycles only)
  margin        back / front / left / right static margin, mm (mid = median, lo = min over cycles)
  angle         6 joint angles, deg (median, lo/hi = min/max)
  torque        6 joint quasi-static torques, N·m: servo torque at every physics step, 50 ms moving average (removes
                the servo's ripple), signed median per bin, lo/hi = p5/p95. With a 4 s cycle the inertial part is
                small (link inertia ~3e-4 kg·m² x swap acceleration ~26 rad/s² ~ 0.008 N·m), so this is gravity +
                ground reaction, i.e. the static load in the motor rules' sense.
  speed         pelvis backward speed, mm/s (0.1 s moving average; median, p10, p90)
vt.csv        t_s, run, v_mm_s                               pelvis backward speed every 0.05 s over the whole run
training.csv  iteration, tag, value                          TensorBoard scalars of the training run
"""
import sys
from pathlib import Path

import numpy as np

JOINTS = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]
sm = lambda x, w: np.convolve(x, np.ones(w) / w, "same")


def margins_series(z):
    """Static margins (m) per control step from the trace, as tools/cycle_profile.py (lib/contact.py)."""
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from lib.contact import FootContacts, hull, margins4
    from lib.snapshot import robot
    if "m_vec" in z.files:
        return z["m_vec"]                                          # back, front, left, right (vectorized, = numpy)
    fc, out = FootContacts(robot(), "wheel"), []
    for i in range(len(z["t"])):
        pts = []
        for k in range(2):
            P = fc.points(z["feet"][i, k], z["foot_quat"][i, k], z["wheels"][i, k])
            for Q in P.values():
                pts += [q[:2] for q in Q[Q[:, 2] < 0.0005]]
        m = margins4(hull(np.array(pts)), z["com"][i, :2]) if len(pts) >= 3 else {}
        out.append([m.get(k, np.nan) for k in ("back", "front", "left", "right")])
    return np.array(out)


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    runs, events = {}, None
    args = sys.argv[2:]
    for i, x in enumerate(args):
        if x == "--run":
            k, v = args[i + 1].split("=", 1)
            runs[k] = Path(v)
        if x == "--events":
            events = Path(args[i + 1])
    rows, vt = [], []
    for name, r in runs.items():
        z = np.load(r / "trace.npz", allow_pickle=True)
        t, T = z["t"], float(z["cycle"])
        tg = np.nan_to_num(z["tc"], nan=-1.0)
        st = (t >= float(z["t_startup"])) & (tg >= T)
        e = np.linspace(0, T, 81)
        b = np.clip(np.digitize(np.mod(tg, T), e) - 1, 0, 79)
        v = -sm(np.gradient(z["base"][:, 1] * 1000, 0.01), 10)
        m = margins_series(z) * 1000
        q = z["q"] * 180 / np.pi
        tau_f = np.stack([sm(z["tau"][:, j], 50) for j in range(6)], 1)[9::10][:len(t)]   # physics -> control step
        for j in range(80):
            sel = st & (b == j)
            tb = round(float(e[j] + e[j + 1]) / 2, 3)
            for s, col in zip(("back", "front", "left", "right"), m[sel].T):
                col = col[np.isfinite(col)]
                rows.append((tb, "margin", s, name, np.min(col), np.median(col), np.max(col)))
            for jj, J in enumerate(JOINTS):
                rows.append((tb, "angle", J, name, q[sel, jj].min(), np.median(q[sel, jj]), q[sel, jj].max()))
                tt = tau_f[sel, jj]
                rows.append((tb, "torque", J, name, np.percentile(tt, 5), np.median(tt), np.percentile(tt, 95)))
            vv = v[sel]
            rows.append((tb, "speed", "pelvis", name, np.percentile(vv, 10), np.median(vv), np.percentile(vv, 90)))
        for k in range(0, len(t), 5):
            vt.append((round(float(t[k]), 2), name, round(float(v[k]), 2)))
        g = st
        print(f"{name}: steady cycles {g.sum() * 0.01 / T:.1f}; quasi-static torque |p99| per joint "
              + ", ".join(f"{J} {np.percentile(np.abs(tau_f[g, jj]), 99):.3f}" for jj, J in enumerate(JOINTS)))
    with open(out / "cycle.csv", "w") as f:
        f.write("t_s,panel,series,run,lo,mid,hi\n")
        for r_ in rows:
            f.write(f"{r_[0]},{r_[1]},{r_[2]},{r_[3]},{r_[4]:.4f},{r_[5]:.4f},{r_[6]:.4f}\n")
    with open(out / "vt.csv", "w") as f:
        f.write("t_s,run,v_mm_s\n")
        for r_ in vt:
            f.write(f"{r_[0]},{r_[1]},{r_[2]}\n")
    if events:
        from tensorboard.backend.event_processing.event_accumulator import EventAccumulator
        ea = EventAccumulator(str(next(events.glob("events*"))), size_guidance={"scalars": 0})
        ea.Reload()
        with open(out / "training.csv", "w") as f:
            f.write("iteration,tag,value\n")
            for tag in ea.Tags()["scalars"]:
                if tag.startswith(("rew/", "metric/", "Train/mean_reward", "Policy/mean_std", "Train/mean_episode_length")) \
                        and not tag.endswith("/time"):
                    for ev in ea.Scalars(tag):
                        f.write(f"{ev.step},{tag},{ev.value:.5f}\n")
    print(f"-> {out}")


if __name__ == "__main__":
    main()
