"""Per-version cycle analysis (train/CLAUDE.md version rule 7): one gait cycle on the horizontal axis.

    ~/Desktop/IsaacLab/_isaac_sim/python.sh ~/Desktop/moonwalk/train/v2/tools/cycle_profile.py <runs/gait/... folder> [--bins 80]

Pure numpy + matplotlib (Isaac Sim's bundled Python), no simulator. Folds a run_gait trace into one cycle:
  margin  static margin to the support-polygon edge in each direction (mm): front (+Y), back (-Y), right (+X),
          left (-X), along the Y / X lines through the CoM projection; polygon = collision-primitive bottoms within
          0.5 mm of the ground (validate.py rule). Per bin: min, median, max over the control steps (100 Hz).
  angle   all six motors (deg): min, median, max over the control steps in the bin.
  torque  all six motors, |tau| (N·m) from the 1 kHz servo log: median, p99, max over the physics steps in the bin.
and the ground trajectory: pelvis (base) x, y over the whole gait part against the intended straight path (the -Y
line through the base position at the end of start-up). Lateral deviation is also normalised by the distance
travelled (hard rule 4).
Cycle clock 0 = slide_start of the half in which the LEFT leg is the toe-raised support. Steady state only (the first
two half cycles after start-up are skipped). Every curve is a physical motor / side for the whole cycle.
Writes into the run folder: cycle_profile.csv (t_s, panel, series, lo, mid, hi), trajectory.csv,
cycle_profile.json (summary), cycle_margin.png, cycle_angle.png, cycle_torque.png, trajectory.png.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

VDIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VDIR))
from lib.contact import FootContacts, hull, margins4  # noqa: E402
from lib.snapshot import robot as load_robot  # noqa: E402

D = 180 / math.pi
TOL, FMIN = 0.0005, -1.0
JOINTS = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]
DIRS = ["front", "back", "right", "left"]


def cycle_clock(z, t0, T2):
    if "tc" in z.files:
        return np.nan_to_num(z["tc"], nan=-1.0)
    return z["t"] - t0 + 0.25 * T2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--bins", type=int, default=80)
    a = ap.parse_args()
    folder = Path(a.run)
    z = np.load(folder / "trace.npz", allow_pickle=True)
    meta = json.loads((folder / "summary.json").read_text())
    robot = load_robot()
    variant = meta["variant"]
    T = float(z["cycle"])
    T2 = T / 2
    t0 = float(z["t_startup"])
    t = z["t"]
    tg = cycle_clock(z, t0, T2)
    steady = (t >= t0) & (tg >= 2 * T2)
    edges = np.linspace(0.0, T, a.bins + 1)
    mids = (edges[:-1] + edges[1:]) / 2
    bin_c = np.clip(np.digitize(np.mod(tg, T), edges) - 1, 0, a.bins - 1)

    # --- four-direction static margin per control step
    fc = FootContacts(robot, variant)
    feet, fq, com = z["feet"], z["foot_quat"], z["com"]
    wheels = z["wheels"] if variant == "wheel" else None
    f_feet = z["f_feet"]
    f_wheels = z["f_wheels"] if variant == "wheel" else None
    marg = {d: np.full(len(t), np.nan) for d in DIRS}
    for i in np.where(steady)[0]:
        pts = []
        for k in range(2):
            P = fc.points(feet[i, k], fq[i, k], wheels[i, k] if wheels is not None else None)
            for zone, Q in P.items():
                force = f_wheels[i, k] if zone == "wheel" else f_feet[i, k]
                touch = Q[Q[:, 2] < TOL] if force > FMIN else Q[:0]
                pts += [q[:2] for q in touch]
        if len(pts) >= 3:
            m = margins4(hull(np.array(pts)), com[i, :2])
            for d in DIRS:
                marg[d][i] = m[d] * 1000

    rows = []

    def agg_ctrl(panel, series, v):
        for b in range(a.bins):
            m = steady & (bin_c == b) & ~np.isnan(v)
            if m.any():
                rows.append((mids[b], panel, series, float(v[m].min()), float(np.median(v[m])), float(v[m].max())))

    for d in DIRS:
        agg_ctrl("margin", d, marg[d])
    q = z["q"]
    for k, j in enumerate(JOINTS):
        agg_ctrl("angle", j, q[:, k] * D)

    # --- torque per physics step; the cycle clock of a control step applies to its 10 physics steps
    tau = z["tau"]
    skip = int(round(t0 / 0.001))
    tau = tau[skip:]
    i0 = int(np.searchsorted(t, t0 - 1e-9))
    tg_p = np.repeat(tg[i0:], 10)[: len(tau)] + np.tile(np.arange(10) * 0.001, len(tg) - i0)[: len(tau)]
    tau = tau[: len(tg_p)]
    steady_p = tg_p >= 2 * T2
    bin_p = np.clip(np.digitize(np.mod(tg_p, T), edges) - 1, 0, a.bins - 1)
    for k, j in enumerate(JOINTS):
        v = np.abs(tau[:, k])
        for b in range(a.bins):
            m = steady_p & (bin_p == b)
            if m.any():
                rows.append((mids[b], "torque", j, float(np.median(v[m])), float(np.percentile(v[m], 99)),
                             float(v[m].max())))

    with (folder / "cycle_profile.csv").open("w") as f:
        f.write("t_s,panel,series,lo,mid,hi\n")
        for r in rows:
            f.write(f"{r[0]:.4f},{r[1]},{r[2]},{r[3]:.4f},{r[4]:.4f},{r[5]:.4f}\n")

    # --- trajectory (pelvis / base), whole gait part
    g = t >= t0
    base = z["base"][g] * 1000
    x0, y0 = base[0, 0], base[0, 1]
    back = -(base[:, 1] - y0)                       # > 0 = travelled backward (-Y)
    lat = base[:, 0] - x0                           # > 0 = drifted to the robot's right (+X)
    dist = float(back[-1])
    np.savetxt(folder / "trajectory.csv", np.column_stack([t[g] - t0, base[:, 0], base[:, 1], back, lat]),
               delimiter=",", header="t_s,x_mm,y_mm,backward_mm,lateral_dev_mm", comments="", fmt="%.4f")
    # heading drift: slope of a line fit of lateral deviation against backward distance
    slope = float(np.polyfit(back, lat, 1)[0]) if dist > 1 else float("nan")

    allm = np.vstack([marg[d][steady] for d in DIRS])
    summary = {
        "run": folder.name, "variant": variant, "cycle_s": T, "bins": a.bins,
        "steady_cycles": float((tg[steady].max() - 2 * T2) / T) if steady.any() else 0.0,
        "conditions": meta.get("conditions"), "timing": meta.get("timing", "v2"),
        "keyframes": ([[str(n), float(v)] for n, v in zip(z["kf_names"], z["kf_t"])] if "kf_t" in z.files else
                      [["slide_start", 0.0], ["slide_mid", 0.25], ["slide_end", 0.5], ["transfer", 0.7],
                       ["raise", 0.85], ["swap_end", 1.0]]),
        "margin_min_mm": {d: float(np.nanmin(marg[d][steady])) for d in DIRS},
        "margin_p5_mm": {d: float(np.nanpercentile(marg[d][steady], 5)) for d in DIRS},
        "margin_time_below_10mm_pct": float(100 * np.mean(np.nanmin(allm, axis=0) < 10)),
        "torque_p99_Nm": {j: float(np.percentile(np.abs(tau[steady_p, k]), 99)) for k, j in enumerate(JOINTS)},
        "angle_range_deg": {j: [float(q[steady, k].min() * D), float(q[steady, k].max() * D)]
                            for k, j in enumerate(JOINTS)},
        "trajectory": {"backward_mm": dist, "lateral_final_mm": float(lat[-1]),
                       "lateral_max_abs_mm": float(np.abs(lat).max()),
                       "lateral_per_m_backward_mm": float(lat[-1] / dist * 1000) if dist > 1 else None,
                       "heading_drift_deg": float(math.degrees(math.atan(slope))) if slope == slope else None,
                       "sign": "backward > 0 toward -Y; lateral > 0 toward +X (robot's right)"},
    }
    (folder / "cycle_profile.json").write_text(json.dumps(summary, indent=1))
    plots(folder, rows, summary, t[g] - t0, base, back, lat, T)
    print(f"[cycle_profile] {folder.name}: {summary['steady_cycles']:.1f} steady cycles")
    print("[cycle_profile] margin min mm " + ", ".join(f"{d} {v:.1f}" for d, v in summary["margin_min_mm"].items())
          + f"; time with any margin < 10 mm: {summary['margin_time_below_10mm_pct']:.1f} %")
    tr = summary["trajectory"]
    print(f"[cycle_profile] trajectory: backward {tr['backward_mm']:.0f} mm, lateral end {tr['lateral_final_mm']:+.1f} mm "
          f"(max |{tr['lateral_max_abs_mm']:.1f}|, {tr['lateral_per_m_backward_mm']} mm per m), heading drift "
          f"{tr['heading_drift_deg']}°")
    print(f"[cycle_profile] -> {folder}/cycle_*.png, trajectory.png, cycle_profile.csv/json")


def plots(folder, rows, summary, tt, base, back, lat, T):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    def series(panel, s):
        r = sorted((x for x in rows if x[1] == panel and x[2] == s), key=lambda x: x[0])
        return np.array([x[0] for x in r]), np.array([x[3] for x in r]), np.array([x[4] for x in r]), \
            np.array([x[5] for x in r])

    kfs = [v for n, v in summary["keyframes"]]

    def deco(ax):
        for h in (0, 1):
            for v in kfs:
                ax.axvline((v + h) * T / 2, color="0.85", lw=0.8, zorder=0)
        ax.axvspan(0, T / 2, color="0.97", zorder=-1)
        ax.set_xlim(0, T)
        ax.grid(axis="y", color="0.9", lw=0.6)

    title = f"{summary['run']} — timing {summary['timing']}, {summary['steady_cycles']:.1f} steady cycles (shaded: left leg = support; grey lines = keyframes)"
    cols = {"front": "#2a6fdb", "back": "#d9534f", "right": "#3aa76d", "left": "#e08e0b"}
    fig, ax = plt.subplots(figsize=(10, 4.2))
    for d in DIRS:
        x, lo, md, hi = series("margin", d)
        ax.fill_between(x, lo, hi, color=cols[d], alpha=0.12, lw=0)
        ax.plot(x, md, color=cols[d], lw=1.8, label=f"{d} (min {summary['margin_min_mm'][d]:.1f})")
    ax.axhline(10, color="crimson", lw=1, ls="-", label="criterion 10 mm")
    deco(ax)
    ax.set_ylabel("static margin [mm]")
    ax.set_xlabel("cycle time [s]")
    ax.set_title("Static margin per direction (line = median, band = min–max over cycles)\n" + title, fontsize=9)
    ax.legend(fontsize=8, ncol=5, loc="upper center")
    fig.tight_layout()
    fig.savefig(folder / "cycle_margin.png", dpi=110)
    plt.close(fig)

    jc = {"hip": "#2a6fdb", "knee": "#e08e0b", "ankle": "#3aa76d"}
    for panel, ylab, fn in (("angle", "joint angle [deg] (median)", "cycle_angle.png"),
                            ("torque", "|torque| [N·m] (p99 per bin)", "cycle_torque.png")):
        fig, ax = plt.subplots(figsize=(10, 4.2))
        for j in JOINTS:
            x, lo, md, hi = series(panel, j)
            kind = j.split("_")[1]
            ax.plot(x, md, color=jc[kind], lw=1.6, ls="-" if j[0] == "L" else "--", label=j)
        if panel == "torque":
            ax.axhline(0.216, color="crimson", lw=1, label="rated 0.216 N·m")
            ax.set_ylim(0, 0.25)
        deco(ax)
        ax.set_ylabel(ylab)
        ax.set_xlabel("cycle time [s]")
        ax.set_title(f"All six motors — {panel} (solid = left, dashed = right)\n" + title, fontsize=9)
        ax.legend(fontsize=8, ncol=4)
        fig.tight_layout()
        fig.savefig(folder / fn, dpi=110)
        plt.close(fig)

    tr = summary["trajectory"]
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.2), gridspec_kw={"width_ratios": [1, 1.6]})
    axs[0].plot(base[:, 0] - base[0, 0], base[:, 1] - base[0, 1], color="#2a6fdb", lw=1.2, label="pelvis path")
    axs[0].axvline(0, color="0.5", ls="--", lw=1, label="intended path (−Y)")
    axs[0].set_xlabel("x [mm] (+ = robot's right)")
    axs[0].set_ylabel("y [mm] (+ = forward)")
    axs[0].set_title("Top view", fontsize=9)
    axs[0].legend(fontsize=8)
    axs[1].plot(back, lat, color="#2a6fdb", lw=1.2)
    axs[1].axhline(0, color="0.5", ls="--", lw=1)
    axs[1].set_xlabel("backward distance [mm]")
    axs[1].set_ylabel("lateral deviation [mm] (+ = right)")
    axs[1].set_title(f"Deviation from the straight path: end {tr['lateral_final_mm']:+.1f} mm "
                     f"({tr['lateral_per_m_backward_mm']:+.1f} mm per m), heading drift "
                     f"{tr['heading_drift_deg']:+.2f}°", fontsize=9)
    fig.suptitle(summary["run"], fontsize=9)
    fig.tight_layout()
    fig.savefig(folder / "trajectory.png", dpi=110)
    plt.close(fig)


if __name__ == "__main__":
    main()
