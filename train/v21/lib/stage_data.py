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


def load_v21(steps=None, t_max=60.0, glob="*floor*", pre=0.0):
    """Floor runs of the v21 controller (firmware/bench/v21_ctrl), cut into stages, same fields as load(). lean = the gyro
    filter's lean (close to the true pitch), not the accelerometer's lean_deg. A fall is cut where the change passes 8.5 deg."""
    out = []
    for d in sorted((BENCH / "v21_ctrl").glob(glob)):
        rows = list(csv.DictReader(open(d / "move.csv")))
        st = np.array([x["stage"] for x in rows])
        G = lambda k: np.array([float(x.get(k) or 0.0) for x in rows])
        t_all, cols = np.maximum.accumulate(G("t_s")), {}
        cols["cmd"] = np.stack([G(f"{j}_goal_sent_deg") for j in J], 1)
        cols["meas"] = np.stack([G(f"{j}_meas_deg") for j in J], 1)
        cols["lean"], cols["s"], cols["rate"] = G("lean_filt_deg"), G("s"), G("rate_dps")
        cols["fp"] = np.stack([-cols["lean"] + cols["meas"][:, a] - cols["meas"][:, a + 1] + cols["meas"][:, a + 2] for a in (0, 3)], 1)
        cols["ctrl"] = np.stack([G(f"{j}_ctrl_goal_deg") for j in J], 1)
        cols["paused"], cols["side"], cols["u"] = G("guard_paused"), G("side_deg"), G("u_deg")
        for name in dict.fromkeys(st):
            if name[:1] not in "123" or (steps and name not in steps):
                continue
            m = np.flatnonzero(st == name)
            ln = cols["lean"][m]
            bad = np.flatnonzero(np.abs(ln - ln[0]) > 8.5)
            if len(bad):
                m = m[:bad[0] + 1]
            t = t_all[m] - t_all[m[0]]
            n = int(min(t[-1], t_max) / DT) + 1
            i = m[np.clip(np.searchsorted(t, np.arange(n) * DT, side="right") - 1, 0, len(m) - 1)]
            o = {k: v[i] for k, v in cols.items()}
            o.update(folder=d.name, step=name, outcome="aborted" if len(bad) else "done", n=n,
                     lean0=float(o["lean"][:5].mean()), meas0=o["meas"][:5].mean(0))
            out.append(o)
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
