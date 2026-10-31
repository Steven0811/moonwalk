"""v9: compare the three structures fwf9 / fwf14 / fwf19 from their cycle_profile.py outputs (train/CLAUDE.md version rule 7).

    ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/compare_structures.py [--tag final] [--out runs/analysis/structures]

Pure numpy + matplotlib, no simulator. Reads the latest runs/gait/*_<tag>_<structure>/ of each structure (written by
play_rl + cycle_profile.py) and overlays them: one gait cycle on the horizontal axis (clock 0 = slide_start of the half
with the LEFT leg as toe-raised support), median per bin with the min-max band.
  compare_margin.png   static margin front / back / left / right (mm)
  compare_torque.png   |tau| p99 per bin of the six motors (N·m)
  compare_angle.png    angle median of the six motors (deg)
  compare_trajectory.png  pelvis ground path and lateral deviation from the intended straight -Y line
"""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

VDIR = Path(__file__).resolve().parents[1]
STRUCTURES = ("fwf9", "fwf14", "fwf19")
COLORS = {"fwf9": "#2a6fdb", "fwf14": "#e08a1e", "fwf19": "#2e9e5b"}
JOINTS = ("hip_pitch", "knee_pitch", "ankle_pitch")


def load(run):
    prof = defaultdict(lambda: defaultdict(list))
    with open(run / "cycle_profile.csv") as f:
        for r in csv.DictReader(f):
            d = prof[(r["panel"], r["series"])]
            for k in ("t_s", "lo", "mid", "hi"):
                d[k].append(float(r[k]))
    tr = np.genfromtxt(run / "trajectory.csv", delimiter=",", names=True)
    return {k: {kk: np.array(vv) for kk, vv in v.items()} for k, v in prof.items()}, tr, json.loads(
        (run / "cycle_profile.json").read_text())


def keyframes(ax, js):
    T = js["cycle_s"]
    for h in (0.0, 0.5):
        for name, f in js["keyframes"][:-1]:
            ax.axvline((h + f / 2) * T, color="0.8", lw=0.6, zorder=0)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--tag", default="final")
    p.add_argument("--out", default="runs/analysis/structures")
    a = p.parse_args()
    out = VDIR / a.out
    out.mkdir(parents=True, exist_ok=True)
    data = {}
    for s in STRUCTURES:
        run = sorted((VDIR / "runs" / "gait").glob(f"*_{a.tag}_{s}"))[-1]
        data[s] = (run.name,) + load(run)
    cond = next(iter(data.values()))[3]["conditions"].split(" (")[0]
    note = f"tag '{a.tag}', 1 cycle {next(iter(data.values()))[3]['cycle_s']} s, median + min-max band; {cond}"

    def panel_fig(panel, series, ylabel, fname, title, field="mid", band=True):
        fig, axs = plt.subplots(len(series) // 2, 2, figsize=(11, 2.6 * (len(series) // 2)), sharex=True, squeeze=False)
        for ax, ser in zip(axs.flat, series):
            for s, (name, prof, tr, js) in data.items():
                d = prof[(panel, ser)]
                ax.plot(d["t_s"], d[field], color=COLORS[s], lw=1.4, label=s)
                if band:
                    ax.fill_between(d["t_s"], d["lo"], d["hi"], color=COLORS[s], alpha=0.12, lw=0)
            keyframes(ax, js)
            if panel == "margin":
                ax.axhline(10, color="crimson", ls="--", lw=0.8)
            ax.set_title(ser, fontsize=9)
            ax.set_ylabel(ylabel)
            ax.grid(alpha=0.25)
        for ax in axs[-1]:
            ax.set_xlabel("time in gait cycle [s]")
        axs.flat[0].legend(fontsize=8)
        fig.suptitle(f"{title} — fwf9 / fwf14 / fwf19\n{note}", fontsize=9)
        fig.tight_layout()
        fig.savefig(out / fname, dpi=130)
        plt.close(fig)

    panel_fig("margin", ("front", "back", "left", "right"), "margin [mm]", "compare_margin.png",
              "Static margin to the support polygon (dashed: 10 mm)")
    sides = [f"{sd}_{j}" for j in JOINTS for sd in ("L", "R")]
    panel_fig("torque", sides, "|tau| p99 per bin [N·m]", "compare_torque.png", "Motor torque (1 kHz servo log)",
              field="hi", band=False)
    panel_fig("angle", sides, "angle [deg]", "compare_angle.png", "Motor angle")

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4))
    for s, (name, prof, tr, js) in data.items():
        t = js["trajectory"]
        lab = f"{s}: {t['backward_mm']:.0f} mm back, lateral {t['lateral_final_mm']:+.0f} mm " \
              f"({t['lateral_per_m_backward_mm']:.0f} mm/m), heading {t['heading_drift_deg']:+.1f}°"
        a1.plot(tr["x_mm"], tr["y_mm"], color=COLORS[s], lw=1.2, label=lab)
        a2.plot(tr["t_s"], tr["lateral_dev_mm"], color=COLORS[s], lw=1.2, label=s)
    a1.set_xlabel("x [mm] (+ = robot's right)")
    a1.set_ylabel("y [mm] (robot moves toward −Y)")
    a1.set_aspect("equal", adjustable="datalim")
    a1.legend(fontsize=7, loc="lower left")
    a1.grid(alpha=0.25)
    a1.set_title("Pelvis ground path", fontsize=9)
    a2.axhline(0, color="0.5", lw=0.8)
    a2.set_xlabel("time after start-up [s]")
    a2.set_ylabel("lateral deviation from the −Y line [mm]")
    a2.legend(fontsize=8)
    a2.grid(alpha=0.25)
    a2.set_title("Deviation from the intended straight path", fontsize=9)
    fig.suptitle(f"Trajectory — {note}", fontsize=9)
    fig.tight_layout()
    fig.savefig(out / "compare_trajectory.png", dpi=130)
    plt.close(fig)
    (out / f"compare_{a.tag}_runs.json").write_text(json.dumps({s: v[0] for s, v in data.items()}, indent=1))
    print("->", out, {s: v[0] for s, v in data.items()})


if __name__ == "__main__":
    main()
