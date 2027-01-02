"""v21: real slow-gait stages (firmware/bench, raw logs) as 50 Hz arrays. Pure numpy, no Isaac.

Commands as really sent (RESIDUAL_POLICY_BRIEF §3.3): hip target + hip_comp, knee target, ankle goal_sent.
Lean: forward > 0. Foot world pitch fp = -lean + hip - knee + ankle (encoders), toe up > 0.
"""
import csv
from pathlib import Path

import numpy as np

V = Path(__file__).resolve().parents[1]
BENCH = V.parents[1] / "firmware" / "bench"
J = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]
DT = 0.02


def load(epoch="C_L_ankle_free", steps=None, play_model="mix4", t_max=60.0):
    out = []
    for r in csv.DictReader(open(BENCH / "dataset_index.csv")):
        if (r["kind"] != "slow_gait" or r["epoch"] != epoch or r["is_hold"] != "0" or r["play_model"] != play_model
                or r["theta_deg"] != "18.0" or r["H_mm"] != "174.0" or r["step"] == "enter"
                or (steps and r["step"] not in steps)):
            continue
        rows = list(csv.DictReader(open(BENCH / r["folder"] / "move.csv")))
        g = lambda k: np.array([float(x.get(k) or 0.0) for x in rows])
        t = np.maximum.accumulate(g("wall_s"))
        t = t - t[0]
        cmd = np.stack([g(f"{j}_target_deg") + g(f"{j}_hip_comp_deg") if "hip" in j else
                        g(f"{j}_target_deg") if "knee" in j else g(f"{j}_goal_sent_deg") for j in J], 1)
        meas = np.stack([g(f"{j}_meas_deg") for j in J], 1)
        n = int(min(t[-1], t_max) / DT) + 1
        i = np.clip(np.searchsorted(t, np.arange(n) * DT, side="right") - 1, 0, len(t) - 1)      # zero-order hold
        lean = g("lean_deg")
        out.append({"folder": r["folder"].split("/")[1], "step": r["step"], "outcome": r["outcome"], "n": n,
                    "cmd": cmd[i], "meas": meas[i], "lean": lean[i], "s": g("s")[i], "gyr": g("imu_gyr_x_dps")[i],
                    "acc_y": g("imu_acc_y_g")[i], "lean0": float(np.mean(lean[:5])), "meas0": meas[:5].mean(0),
                    "fp": np.stack([g("L_foot_world_pitch_deg"), g("R_foot_world_pitch_deg")], 1)[i]})
    return out


def snap(lean, w=0.3):
    """Largest lean rise (deg) within w seconds and the sample where it ends; lean (T,) or (T, N)."""
    k = int(round(w / DT))
    best = np.zeros(lean.shape[1:])
    at = np.zeros(lean.shape[1:], int)
    for d in range(1, k + 1):
        r = lean[d:] - lean[:-d]
        m, i = r.max(0), r.argmax(0) + d
        at = np.where(m > best, i, at)
        best = np.maximum(best, m)
    return best, at
