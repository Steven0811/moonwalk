"""Offline feasibility of a slow, quasi-static moonwalk cycle (pure Python, cad/v7 r1 static model).

World frame on the floor, +y forward; the robot moves toward -y. Feet are described by the y of their front axle
(the toe foot's pivot) and their plantarflexion theta (0 = flat). Half cycle, starting from the ready pose
(toe foot T on its pad at y = 0, flat foot F at y = -D):
  1 T_down   T lowers from theta to flat              (both feet flat: the longest support)
  2 F_up     F (behind) rocks forward onto its toe pad
  3 T_slide  T, flat, rolls backward from y = 0 to y = -2D, past F    (one-way wheels roll backward; F's pad grips)
End: F on its toe at -D, T flat at -2D = the ready pose mirrored and shifted by -D. The second half swaps the feet.
No foot ever has to move forward on the floor; only the pelvis does.

Per sample the pelvis fore-aft position maximises the CoM depth inside the support polygon (pelvis level, one hip
height for the whole cycle). Reports the smallest margin per stage, joint ranges and approximate static torques
(vertical loads split between the feet by the fore-aft lever rule, link weights ignored below the joint).

    python3 slow_gait.py                 # sweep and write firmware/analysis/slow_gait_feasibility.md
"""

from __future__ import annotations

import math
import pathlib

import ready_pose as rp
from ready_pose import KNEE_MIN, LIM, foot_place, ik_leg, TH_SW
from static_model import static

OUT = pathlib.Path(__file__).resolve().parents[1] / "analysis" / "slow_gait_feasibility.md"
G = 9.81
RATED_NM = 0.216


def pose(feet: dict, pel_y: float, H: float):
    q = {}
    for s, (y, th) in feet.items():
        an, af = foot_place(th, y)
        r = ik_leg((pel_y, H), an, af)
        if r is None:
            return None
        q[s] = r
    return q


def ok(q):
    return all(LIM["hip"][0] <= h <= LIM["hip"][1] and KNEE_MIN <= k <= LIM["knee"][1]
               and LIM["ankle"][0] <= a <= LIM["ankle"][1] for h, k, a in q.values())


def _scan(feet, H, ys):
    res = []
    for y in ys:
        q = pose(feet, y, H)
        if q is None or not ok(q):
            continue
        res.append((static(q, tol=0.3, toe_on_axle=rp.TOE_ON_AXLE)["margin"], y))
    return res


def best_y(feet, H, lo=-150.0, hi=60.0):
    """Coarse 3 mm scan, then 0.5 mm around the best; on a plateau take its middle."""
    coarse = _scan(feet, H, [lo + 3.0 * i for i in range(int((hi - lo) / 3.0) + 1)])
    if not coarse:
        return None
    m0 = max(r[0] for r in coarse)
    cand = [y for mm, y in coarse if mm >= m0 - 3.0]
    a, b = min(cand) - 3.0, max(cand) + 3.0
    res = _scan(feet, H, [a + 0.5 * i for i in range(int((b - a) / 0.5) + 1)])
    if not res:
        return None
    m = max(r[0] for r in res)
    ys = [y for mm, y in res if mm >= m - 0.3]
    return (ys[0] + ys[-1]) / 2


def best_y_full(feet, H, lo=-150.0, hi=60.0, step=0.5):
    res = []
    for i in range(int((hi - lo) / step) + 1):
        y = lo + i * step
        q = pose(feet, y, H)
        if q is None or not ok(q):
            continue
        res.append((static(q, tol=0.3, toe_on_axle=rp.TOE_ON_AXLE)["margin"], y))
    if not res:
        return None
    m = max(r[0] for r in res)
    ys = [y for mm, y in res if mm >= m - 0.3]
    return (ys[0] + ys[-1]) / 2


def cycle_feet(D, theta, n=30):
    """Samples of (stage, feet) for one full cycle starting from the ready pose with L on its toe."""
    out = []
    def half(T, F, y0):
        # ready: T toe at y0, F flat at y0 - D
        for i in range(n + 1):
            out.append(("1 " + T + " down", {T: (y0, theta * (1 - i / n)), F: (y0 - D, 0.0)}))
        for i in range(1, n + 1):
            out.append(("2 " + F + " up", {T: (y0, 0.0), F: (y0 - D, theta * i / n)}))
        for i in range(1, 2 * n + 1):
            out.append(("3 " + T + " slide", {T: (y0 - 2 * D * i / (2 * n), 0.0), F: (y0 - D, theta)}))
    half("L", "R", 0.0)
    half("R", "L", -D)
    return out


def loads_and_torques(q, st):
    """Approximate static joint torques (N*m): weight split between the feet by their contact centroids."""
    legs, com = st["legs"], st["com"]
    W = st["mass"] / 1000 * G
    cen = {}
    for s in "LR":
        ys = [legs[s]["pts"][c.split(":")[1]][0] for c in st["contacts"] if c.startswith(s + ":")]
        if ys:
            cen[s] = sum(ys) / len(ys)
    if len(cen) == 1:
        F = {s: W if s in cen else 0.0 for s in "LR"}
    else:
        yl, yr = cen["L"], cen["R"]
        if abs(yl - yr) < 5.0:          # feet side by side: the lever rule is ill-conditioned, split evenly
            F = {"L": W / 2, "R": W / 2}
        else:
            fl = min(W, max(0.0, W * (com[1] - yr) / (yl - yr)))
            F = {"L": fl, "R": W - fl}
    tau = {}
    for s in cen:
        for j, p in (("hip", legs[s]["hip"]), ("knee", legs[s]["knee"]), ("ankle", legs[s]["ankle"])):
            tau[f"{s}_{j}"] = F[s] * (cen[s] - p[0]) / 1000
    return F, tau


def analyse(D, theta, H, n=30, toe_on_axle=None):
    if toe_on_axle is not None:
        rp.TOE_ON_AXLE = toe_on_axle if toe_on_axle == "both" else bool(toe_on_axle)
    samples = cycle_feet(D, theta, n)
    ys = []
    for stg, f in samples:
        toe = [k for k, (y, th) in f.items() if th > 0]
        if len(toe) == 1 and abs(f[toe[0]][1] - theta) < 1e-9:   # a ready pose: same rule as ready_pose.py
            y0 = f[toe[0]][0]
            back = [k for k in f if k != toe[0]][0]
            yb = rp.best_pelvis(y0 - f[back][0], theta, H, toe[0])
            ys.append(None if yb is None else yb + y0)
        else:
            ys.append(best_y(f, H))
    if any(y is None for y in ys):
        i = ys.index(None)
        return {"feasible": False, "why": f"no reachable pose in stage '{samples[i][0]}'", "D": D, "theta": theta, "H": H}
    # smooth inside each stage only; stage boundaries (key poses) stay exact
    sm = ys[:]
    bound = {i for i in range(len(samples)) if i == 0 or i == len(samples) - 1
             or samples[i][0] != samples[i + 1][0]}
    for i in range(len(ys)):
        if i in bound:
            continue
        lo = max(j for j in bound if j < i)
        hi = min(j for j in bound if j > i)
        w = [ys[j] for j in range(max(lo, i - 2), min(hi, i + 2) + 1)]
        sm[i] = sum(w) / len(w)
    stages, rows = {}, []
    for k, ((stg, feet), y) in enumerate(zip(samples, sm)):
        q = pose(feet, y, H)
        if q is None or not ok(q):          # smoothing pulled the pelvis out of reach: keep the raw optimum here
            y = sm[k] = ys[k]
            q = pose(feet, y, H)
            if q is None or not ok(q):
                return {"feasible": False, "why": f"pelvis track leaves the joint limits in stage '{stg}'", "D": D,
                        "theta": theta, "H": H}
        st = static(q, tol=0.3, toe_on_axle=rp.TOE_ON_AXLE)
        F, tau = loads_and_torques(q, st)
        rows.append((stg, feet, y, q, st, tau))
        S = stages.setdefault(stg, {"min_margin": 1e9, "where": None, "max_tau": {}, "pel": [1e9, -1e9]})
        if st["margin"] < S["min_margin"]:
            S["min_margin"], S["where"] = st["margin"], (feet, st["contacts"])
        for k, v in tau.items():
            S["max_tau"][k] = max(S["max_tau"].get(k, 0.0), abs(v))
        S["pel"] = [min(S["pel"][0], y), max(S["pel"][1], y)]
    rng = {j: [min(r[3][s][m] for r in rows for s in "LR"), max(r[3][s][m] for r in rows for s in "LR")]
           for m, j in enumerate(("hip", "knee", "ankle"))}
    # pelvis travel per sample (smoothness) and joint travel per cycle
    jump = max(abs(b - a) for a, b in zip(sm, sm[1:]))
    if jump > 10.0:
        return {"feasible": False, "why": f"pelvis jumps {jump:.0f} mm between samples (optimum switches branch)",
                "D": D, "theta": theta, "H": H}
    travel = sum(max(abs(b[3][s][m] - a[3][s][m]) for s in "LR" for m in range(3)) for a, b in zip(rows, rows[1:]))
    return {"feasible": True, "D": D, "theta": theta, "H": H, "stages": stages, "rows": rows, "ranges": rng,
            "min_margin": min(S["min_margin"] for S in stages.values()),
            "max_tau": max(max(S["max_tau"].values()) for S in stages.values()), "joint_travel_deg": travel,
            "max_pelvis_step_mm": jump, "pelvis_range_mm": [min(sm), max(sm)]}


def main():
    lines = ["# Slow (quasi-static) moonwalk — offline feasibility", "",
             "Model: cad/v7 r1 URDF static model (firmware/host/static_model.py; standing hip height 176.1 mm = cad).",
             "Pelvis level, one hip height per cycle, pelvis fore-aft chosen for the deepest CoM at every sample.",
             "Margin = distance of the CoM projection inside the support polygon (wheel lines +-20 mm, toe pad edge +-22 mm).",
             f"Toe pad first touches at {TH_SW:.2f} deg plantarflexion (pivot about the front axle, URDF collision box).",
             "Torques: weight split between the feet by the fore-aft lever rule, link weights below each joint ignored "
             f"(rough; rated load {RATED_NM} N*m).", "",
             "Not modelled: backlash and compliance (the real ready pose lifted the back heel at theta 14 deg), "
             "added masses (IMU, LDO, wiring), wheel rolling resistance, toe-pad slip, dynamics.", ""]
    lines += ["## Sweep", "", "| step D (mm) | toe theta (deg) | hip H (mm) | feasible | min margin (mm) | weakest stage | "
              "max |torque| (N*m) | knee range | ankle range | max pelvis step / sample (mm) |", "|---|---|---|---|---|---|---|---|---|---|"]
    best = None
    for D in (20, 25, 30, 35, 40):
        for th in (12,):
            for H in (166, 168, 170, 172, 174, 176):
                r = analyse(D, th, H, n=20)
                if not r["feasible"]:
                    lines.append(f"| {D} | {th} | {H} | no: {r['why']} | | | | | | |")
                    continue
                weak = min(r["stages"].items(), key=lambda kv: kv[1]["min_margin"])[0]
                lines.append(f"| {D} | {th} | {H} | yes | {r['min_margin']:.1f} | {weak} | {r['max_tau']:.3f} | "
                             f"{r['ranges']['knee'][0]:.0f}…{r['ranges']['knee'][1]:.0f} | "
                             f"{r['ranges']['ankle'][0]:.0f}…{r['ranges']['ankle'][1]:.0f} | {r['max_pelvis_step_mm']:.1f} |")
                key = (r["min_margin"], D)
                if best is None or key > best[0]:
                    best = (key, D, th, H)
                print(D, th, H, round(r["min_margin"], 1), weak, flush=True)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text("\n".join(lines) + "\n")
    return best


if __name__ == "__main__":
    print(main())


STAGE_NAMES = ("1 L down", "2 R up", "3 L slide", "1 R down", "2 L up", "3 R slide")


def build_plan(D=35.0, theta=12.0, H=172.0, n=30, toe_on_axle=False):
    """Executable plan for servo_ui: the L-toe ready path, the R-toe ready path (for leaving at the half cycle) and the
    six stages. Every stage starts with the previous stage's last sample. Raises ValueError if infeasible."""
    r = analyse(D, theta, H, n, toe_on_axle=toe_on_axle)
    if not r["feasible"]:
        raise ValueError(r["why"])
    PL = rp.plan(toe="L", back_mm=D, theta_deg=theta, hip_mm=H, toe_on_axle=toe_on_axle)
    PR = rp.plan(toe="R", back_mm=D, theta_deg=theta, hip_mm=H, toe_on_axle=toe_on_axle)

    def sample(q, st, feet, y):
        return {"q": {s: [round(v, 4) for v in q[s]] for s in "LR"},
                "phi": {s: round(q[s][0] - q[s][1] + q[s][2], 4) for s in "LR"},
                "margin_mm": round(st["margin"], 2), "contacts": st["contacts"],
                "feet": {k: [round(v[0], 2), round(v[1], 2)] for k, v in feet.items()}, "pelvis_y_mm": round(y, 2)}

    rows = r["rows"]
    stages, prev = [], sample(rows[0][3], rows[0][4], rows[0][1], rows[0][2])
    for name in STAGE_NAMES:
        mine = [sample(q, st, feet, y) for stg, feet, y, q, st, tau in rows if stg == name]
        if name == STAGE_NAMES[0]:
            mine = mine[1:]           # rows[0] is the ready pose itself (already 'prev')
        S = [prev] + mine
        stages.append({"name": name, "slide": "slide" in name, "samples": S,
                       "min_margin_mm": round(min(o["margin_mm"] for o in S), 2),
                       "max_tau_nm": round(max(r["stages"][name]["max_tau"].values()), 3)})
        prev = S[-1]
    return {"toe_on_axle": toe_on_axle, "D": D, "theta": theta, "H": H, "min_margin_mm": round(r["min_margin"], 2),
            "ranges": {k: [round(v[0], 1), round(v[1], 1)] for k, v in r["ranges"].items()},
            "max_tau_nm": round(r["max_tau"], 3), "ready_L": PL, "ready_R": PR, "stages": stages,
            "back_per_cycle_mm": 2 * D}
