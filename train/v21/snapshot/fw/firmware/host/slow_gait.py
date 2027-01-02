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
from static_model import static_robust as static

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


DP_STEP_MM = 4.0      # rate-limited pelvis track: most pelvis travel per sample (~1 s per sample at 20 s stages)
DP_PAD_MM = 30.0      # candidates around the per-sample optima nearby
DP_RES_MM = 1.0


def _dp_track(samples, ys, fixed, H):
    """Pelvis y per sample maximising (worst margin, then summed margin) with |dy| <= DP_STEP_MM per sample;
    the samples in `fixed` (the ready poses) keep their y. None if no such track exists."""
    N = len(samples)
    cand, marg = [], []
    for i, (stg, feet) in enumerate(samples):
        if i in fixed:
            c = [ys[i]]
        else:
            near = [ys[j] for j in range(max(0, i - 4), min(N, i + 5)) if ys[j] is not None]
            lo, hi = min(near) - DP_PAD_MM, max(near) + DP_PAD_MM
            c = [lo + DP_RES_MM * k for k in range(int((hi - lo) / DP_RES_MM) + 1)]
        m = []
        for y in c:
            q = pose(feet, y, H)
            m.append(static(q, tol=0.3, toe_on_axle=rp.TOE_ON_AXLE)["margin"] if q is not None and ok(q) else None)
        cand.append(c)
        marg.append(m)
    best = [((m, m) if m is not None else None) for m in marg[0]]
    back = [[None] * len(c) for c in cand]
    for i in range(1, N):
        cur = []
        for k, (y, m) in enumerate(zip(cand[i], marg[i])):
            if m is None:
                cur.append(None)
                continue
            top, arg = None, None
            for j, (yp, b) in enumerate(zip(cand[i - 1], best)):
                if b is None or abs(y - yp) > DP_STEP_MM + 1e-9:
                    continue
                v = (min(b[0], m), b[1] + m)
                if top is None or v > top:
                    top, arg = v, j
            cur.append(top)
            back[i][k] = arg
        best = cur
    ks = [k for k, b in enumerate(best) if b is not None]
    if not ks:
        return None
    k = max(ks, key=lambda k: best[k])
    out = [None] * N
    for i in range(N - 1, -1, -1):
        out[i] = cand[i][k]
        k = back[i][k] if i else k
    return out


def analyse(D, theta, H, n=30, toe_on_axle=None, track="auto"):
    """track: "auto" = per-sample optimum smoothed inside each stage, falling back to a rate-limited track
    (_dp_track) if that jumps; "smooth" = the per-sample optimum only (no fallback); a list = these pelvis y."""
    if toe_on_axle is not None:
        rp.TOE_ON_AXLE = toe_on_axle if toe_on_axle in ("both", "all", "pad_only") else bool(toe_on_axle)
    samples = cycle_feet(D, theta, n)
    ys, bound_fixed = [], set()
    for i_s, (stg, f) in enumerate(samples):
        toe = [k for k, (y, th) in f.items() if th > 0]
        if isinstance(track, list):
            ys.append(track[i_s])
            continue
        if len(toe) == 1 and abs(f[toe[0]][1] - theta) < 1e-9:   # a ready pose: same rule as ready_pose.py
            bound_fixed.add(i_s)
            y0 = f[toe[0]][0]
            back = [k for k in f if k != toe[0]][0]
            yb = rp.best_pelvis(y0 - f[back][0], theta, H, toe[0])
            ys.append(None if yb is None else yb + y0)
        else:
            ys.append(best_y(f, H))
    if any(y is None for y in ys):
        i = ys.index(None)
        return {"feasible": False, "why": f"no reachable pose in stage '{samples[i][0]}'", "D": D, "theta": theta, "H": H}
    # smooth inside each stage only; stage boundaries (key poses) stay exact (a given track is used as it is)
    sm = ys[:]
    bound = {i for i in range(len(samples)) if i == 0 or i == len(samples) - 1
             or samples[i][0] != samples[i + 1][0]}
    if isinstance(track, list):
        bound = set(range(len(samples)))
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
    if jump > 10.0 and track == "auto":
        # 2026-12-30: at toe angles >= 12 deg the per-sample optimum jumps ~20 mm where the up foot's rear wheel
        # leaves the floor (the support polygon shrinks at once), right at the down -> up join where nothing is
        # smoothed. Re-plan the pelvis as a rate-limited max-min track: it then moves forward early, in the down stage
        # (both feet flat, the widest support), instead of jumping.
        dp = _dp_track(samples, ys, bound_fixed, H)
        if dp is not None:
            return analyse(D, theta, H, n, toe_on_axle, track=dp)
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


GLIDE_STAGE_NAMES = ("1 L glide", "2 R glide", "3 L glide", "4 R glide", "5 L glide", "6 R glide")


def build_glide_plan(D=40.0, H=174.0, n=20, toe_on_axle="both"):
    """Wheel test (user 2026-12-27): no toe rise, both feet flat on all four wheels the whole time. Ready pose: R
    flat D behind L (the stand -> ready path without its toe phase). Each stage glides the front foot back by 2D, past
    the other foot, which grips on its locked one-way wheels; the joint path only changes the feet's relative
    position, so the one-way wheels decide that the gliding foot is the one that rolls (backward). Same plan
    structure as build_plan (6 stages, ready poses at 0 and 3: L in front at 0, R in front at 3)."""
    if toe_on_axle is not None:
        rp.TOE_ON_AXLE = toe_on_axle if toe_on_axle in ("both", "all", "pad_only") else bool(toe_on_axle)

    def ready(toe):
        P = rp.plan(toe=toe, back_mm=D, theta_deg=0.0, hip_mm=H, n=n)
        P["samples"] = P["samples"][:n + 1]          # drop the (empty) toe phase
        P["min_margin_mm"] = min(o["margin_mm"] for o in P["samples"])
        return P
    PL, PR = ready("L"), ready("R")
    samples, bound_y = [], {}
    feetpos = {"L": 0.0, "R": -D}
    for k, name in enumerate(GLIDE_STAGE_NAMES):
        g = name.split()[1]
        o = "R" if g == "L" else "L"
        y0 = feetpos[g]
        for i in range(0 if k == 0 else 1, 2 * n + 1):
            f = {g: (y0 - 2 * D * i / (2 * n), 0.0), o: (feetpos[o], 0.0)}
            samples.append((name, f))
            if i in (0, 2 * n):                      # key pose: front foot, the other flat D behind
                front = g if i == 0 else o
                yb = rp.best_pelvis(D, 0.0, H, front)
                bound_y[len(samples) - 1] = None if yb is None else yb + f[front][0]
        feetpos[g] = y0 - 2 * D
    def by(f):                                       # search around the feet (best_y scans a fixed window)
        c = sum(v[0] for v in f.values()) / len(f)
        y = best_y({kk: (v[0] - c, v[1]) for kk, v in f.items()}, H)
        return None if y is None else y + c
    ys = [bound_y[i] if i in bound_y else by(f) for i, (stg, f) in enumerate(samples)]
    if any(y is None for y in ys):
        raise ValueError(f"no reachable pose in stage '{samples[ys.index(None)][0]}'")
    sm = ys[:]
    bound = sorted(bound_y)
    for i in range(len(ys)):
        if i in bound_y:
            continue
        lo = max(j for j in bound if j < i)
        hi = min(j for j in bound if j > i)
        w = [ys[j] for j in range(max(lo, i - 2), min(hi, i + 2) + 1)]
        sm[i] = sum(w) / len(w)
    jump = max(abs(b - a) for a, b in zip(sm, sm[1:]))
    if jump > 10.0:
        raise ValueError(f"pelvis jumps {jump:.0f} mm between samples")

    def sample(q, st, feet, y):
        return {"q": {s: [round(v, 4) for v in q[s]] for s in "LR"},
                "phi": {s: round(q[s][0] - q[s][1] + q[s][2], 4) for s in "LR"},
                "margin_mm": round(st["margin"], 2), "contacts": st["contacts"],
                "feet": {kk: [round(v[0], 2), round(v[1], 2)] for kk, v in feet.items()}, "pelvis_y_mm": round(y, 2)}
    stages, prev, taus, allq = [], None, [], []
    for name in GLIDE_STAGE_NAMES:
        S = [] if prev is None else [prev]
        mt = 0.0
        for (stg, f), y in zip(samples, sm):
            if stg != name:
                continue
            q = pose(f, y, H)
            if q is None or not ok(q):
                raise ValueError(f"pelvis track leaves the joint limits in stage '{name}'")
            st = static(q, tol=0.3, toe_on_axle=rp.TOE_ON_AXLE)
            F, tau = loads_and_torques(q, st)
            mt = max([mt] + [abs(v) for v in tau.values()])
            S.append(sample(q, st, f, y))
            allq.append(q)
        stages.append({"name": name, "slide": True, "samples": S,
                       "min_margin_mm": round(min(o["margin_mm"] for o in S), 2), "max_tau_nm": round(mt, 3)})
        taus.append(mt)
        prev = S[-1]
    rng = {j: [round(min(q[s][m] for q in allq for s in "LR"), 1), round(max(q[s][m] for q in allq for s in "LR"), 1)]
           for m, j in enumerate(("hip", "knee", "ankle"))}
    return {"gait": "glide", "toe_on_axle": toe_on_axle, "D": D, "theta": 0.0, "H": H,
            "min_margin_mm": round(min(st["min_margin_mm"] for st in stages), 2), "ranges": rng,
            "max_tau_nm": round(max(taus), 3), "ready_L": PL, "ready_R": PR, "stages": stages,
            "back_per_cycle_mm": 6 * D, "max_pelvis_step_mm": round(jump, 2)}


def build_mixed_plan(D=40.0, theta=10.0, H=174.0, n=20, toe_on_axle="both", play_a=(0.0, 3.0), play_b=(-1.0, 0.0, 1.0),
                     r_slide_play=None, r_slide_blend_to=0.35):
    """Two play models in one cycle (user 2026-12-29): the R-up half (1 L down, 2 R up, 3 L slide) from a plan made
    robust to play_a, the L-up half (1 R down, 2 L up, 3 R slide) from one made robust to play_b. On the real robot
    play (0, +3) kept R up standing but every L up fell forward; (-1, 0, +1) fell back at the end of R up. The two
    plans' joint poses differ by ~3.3 deg at the half-cycle joins, so the 'down' stages (both feet flat, the widest
    support) move the pelvis from one plan's track to the other's (pelvis y blended, joints by IK). Ready poses:
    L-toe from plan B (= the end of B's R slide), R-toe from plan A (= the end of A's L slide).

    r_slide_play (user 2027-01-01, "mix4"): "3 R slide" from a third plan C instead of B. With mix3 (B = fwd2) the
    pelvis in 3 R slide sits ~8 mm behind the mid plan's, the L toe ankle loads ~5-10x the R toe ankle of 3 L slide and
    every R slide tipped backward at s 0.40-0.45. C's feet are the same as B's; the pelvis moves from B's track to C's
    over s 0 .. r_slide_blend_to (joints by IK, checked for limits and margin), then follows C. 1 L down then starts
    from C and the L-toe ready pose is C's."""
    import static_model as sm
    old = sm.PLAY_DEG
    try:
        sm.PLAY_DEG = tuple(play_a)
        PA = build_plan(D, theta, H, n, toe_on_axle)
        sm.PLAY_DEG = tuple(play_b)
        PB = build_plan(D, theta, H, n, toe_on_axle)
        sm.PLAY_DEG = tuple(sorted(set(play_a) | set(play_b)))   # the blended stages are checked against both

        PC = PB
        if r_slide_play is not None:
            sm.PLAY_DEG = tuple(r_slide_play)
            PC = build_plan(D, theta, H, n, toe_on_axle)
            sm.PLAY_DEG = tuple(sorted(set(play_a) | set(play_b) | set(r_slide_play)))
        else:
            sm.PLAY_DEG = tuple(sorted(set(play_a) | set(play_b)))

        def blend(name, src, dst, upto=1.0, slide=False):
            a = next(s for s in src["stages"] if s["name"] == name)["samples"]
            b = next(s for s in dst["stages"] if s["name"] == name)["samples"]
            out, mt = [], 0.0
            for i, (oa, ob) in enumerate(zip(a, b)):
                u = min(1.0, i / (len(a) - 1) / upto)
                w = u * u * (3 - 2 * u)
                y = (1 - w) * oa["pelvis_y_mm"] + w * ob["pelvis_y_mm"]
                feet = {k: tuple(v) for k, v in ob["feet"].items()}
                if i == 0:
                    out.append(oa)
                    continue
                if i == len(a) - 1 or u >= 1.0:
                    out.append(ob)
                    continue
                q = pose(feet, y, H)
                if q is None or not ok(q):
                    raise ValueError(f"mixed plan: pelvis blend leaves the joint limits in stage '{name}'")
                st = static(q, tol=0.3, toe_on_axle=rp.TOE_ON_AXLE)
                F, tau = loads_and_torques(q, st)
                mt = max([mt] + [abs(v) for v in tau.values()])
                out.append({"q": {s: [round(v, 4) for v in q[s]] for s in "LR"},
                            "phi": {s: round(q[s][0] - q[s][1] + q[s][2], 4) for s in "LR"},
                            "margin_mm": round(st["margin"], 2), "contacts": st["contacts"],
                            "feet": {k: [round(v[0], 2), round(v[1], 2)] for k, v in feet.items()},
                            "pelvis_y_mm": round(y, 2)})
            src_st = next(s for s in src["stages"] if s["name"] == name)
            dst_st = next(s for s in dst["stages"] if s["name"] == name)
            return {"name": name, "slide": slide, "samples": out, "min_margin_mm": round(min(o["margin_mm"] for o in out), 2),
                    "max_tau_nm": round(max(mt, src_st["max_tau_nm"], dst_st["max_tau_nm"]), 3)}

        byname = {**{s["name"]: s for s in PB["stages"]}, **{s["name"]: s for s in PA["stages"][1:3]}}
        r_slide = byname["3 R slide"] if PC is PB else blend("3 R slide", PB, PC, upto=r_slide_blend_to, slide=True)
        stages = [blend("1 L down", PC, PA), byname["2 R up"], byname["3 L slide"],
                  blend("1 R down", PA, PB), byname["2 L up"], r_slide]
    finally:
        sm.PLAY_DEG = old
    for a, b in zip(stages, stages[1:] + stages[:1]):   # every stage starts where the previous one ended
        e, s0 = a["samples"][-1]["q"], b["samples"][0]["q"]
        g = max(abs(e[sd][i] - s0[sd][i]) for sd in "LR" for i in range(3))
        if g > 0.05:
            raise ValueError(f"mixed plan: {a['name']} -> {b['name']} jumps {g:.2f} deg")
    allq = [o["q"] for st in stages for o in st["samples"]]
    rng = {j: [round(min(q[s][m] for q in allq for s in "LR"), 1), round(max(q[s][m] for q in allq for s in "LR"), 1)]
           for m, j in enumerate(("hip", "knee", "ankle"))}
    return {"toe_on_axle": toe_on_axle, "D": D, "theta": theta, "H": H,
            "min_margin_mm": round(min(st["min_margin_mm"] for st in stages), 2), "ranges": rng,
            "max_tau_nm": round(max(st["max_tau_nm"] for st in stages), 3), "ready_L": PC["ready_L"], "ready_R": PA["ready_R"],
            "stages": stages, "back_per_cycle_mm": 2 * D,
            "mix": {"r_up_half_play": list(play_a), "l_up_half_play": list(play_b),
                    "r_slide_play": list(r_slide_play) if r_slide_play is not None else None,
                    "r_slide_blend_to": r_slide_blend_to if r_slide_play is not None else None}}
