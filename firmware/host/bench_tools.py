"""Step-3 bench helpers for servo_ui: joint gravity torques from the cad/v7 r1 model (with the measured
electronics), step-response metrics, and the Kp fit from sag captures. Pure Python (no numpy).

Conventions: joint angles in degrees, joint convention of robot.yaml (hip + = leg forward, knee + = flexion,
ankle - = plantarflexion). G_j = generalized gravity (+ ground reaction) force on joint j, N*m, positive = pushes
the joint toward + angles. The servo holds it with Kp * (goal - theta), so in equilibrium
    sag = theta - goal = G / Kp.
"""

from __future__ import annotations

import math

import static_model as sm

G0 = 9.81
DQ = math.radians(0.05)          # finite-difference step for dz/dq
JOINTS = ("hip_pitch", "knee_pitch", "ankle_pitch")


def _leg_points(s: str, q3, pitch: float):
    """(leg fk, [(mass g, y mm, z mm)]) of the leg's links with the pelvis fixed at the origin."""
    lg = sm.leg_fk(*q3, pitch=pitch)
    pts = []
    for seg, o, ang in (("thigh", lg["hip"], lg["at"]), ("shank", lg["knee"], lg["as"]), ("foot", lg["ankle"], lg["af"])):
        m, c = sm.inert(f"{s}_{seg}")
        yy, zz = sm.R(ang, c[1], c[2])
        pts.append((m, o[0] + yy, o[1] + zz))
    m, _ = sm.inert(f"{s}_wheel")
    for w in ("fa", "ra"):
        pts.append((m, lg[w][0], lg[w][1]))
    return lg, pts


def _foot_point(lg, wy: float, wz: float):
    """World (y, z) -> foot frame (y, z) of this leg."""
    return sm.R(-lg["af"], wy - lg["ankle"][0], wz - lg["ankle"][1])


def _foot_world(lg, fy: float, fz: float):
    q = sm.R(lg["af"], fy, fz)
    return lg["ankle"][0] + q[0], lg["ankle"][1] + q[1]


def gravity_torques(q: dict, mode: str, pelvis_pitch_deg: float = 0.0) -> dict:
    """q = {joint name: deg} for all six joints (e.g. 'L_hip_pitch'). mode 'hung' = feet in the air, pelvis pitch
    given (static_model sign: + = leaning back); 'standing' = both feet flat on the floor, pelvis pitch from the joints,
    vertical ground reactions only, split left / right by the CoM x and acting under the CoM (static, symmetric
    fore-aft load sharing). Returns {"G": {name: N*m}, "pitch_deg", "warnings": [...], "com", "foot_pitch_deg"}."""
    qq = {s: tuple(float(q[f"{s}_{n}"]) for n in JOINTS) for s in "LR"}
    warn = []
    if mode == "standing":
        ps = {s: -(h - k + a) for s, (h, k, a) in qq.items()}
        pitch = (ps["L"] + ps["R"]) / 2
        if abs(ps["L"] - ps["R"]) > 1.0:
            warn.append(f"the two feet cannot both be flat (pelvis pitch from L {ps['L']:+.1f}, R {ps['R']:+.1f} deg)")
    elif mode == "hung":
        pitch = float(pelvis_pitch_deg)
    else:
        raise ValueError(f"mode {mode!r}")
    legs, com, m_tot = sm.body(qq, pitch)
    G, foot_pitch = {}, {}
    grf = {}
    if mode == "standing":
        xl, xr = sm.HIPX["L"], sm.HIPX["R"]
        share = {"L": (xr - com[0]) / (xr - xl), "R": (com[0] - xl) / (xr - xl)}
        for s in "LR":
            lg = legs[s]
            ys = [lg["pts"]["front_wheel"][0], lg["pts"]["rear_wheel"][0]]
            fz = min(lg["pts"]["front_wheel"][1], lg["pts"]["rear_wheel"][1])
            if not (min(ys) - 0.5 <= com[1] <= max(ys) + 0.5):
                warn.append(f"CoM y {com[1]:+.1f} mm is outside the {s} wheel axles ({min(ys):+.1f} .. {max(ys):+.1f}): "
                            "the robot would tip, the standing model does not apply")
            grf[s] = (share[s] * m_tot, _foot_point(lg, com[1], fz))
    for s in "LR":
        base = qq[s]
        foot_pitch[s] = math.degrees(legs[s]["af"])
        for i, n in enumerate(JOINTS):
            tot = 0.0
            for sgn in (+1, -1):
                qd = list(base)
                qd[i] += sgn * math.degrees(DQ)
                lg, pts = _leg_points(s, qd, pitch)
                # only links distal to joint i move; proximal ones cancel in the difference
                v = sum(m * z for m, _, z in pts)                       # g*mm (potential / g)
                if s in grf:
                    mn, (fy, fzz) = grf[s]
                    v -= mn * _foot_world(lg, fy, fzz)[1]           # upward reaction: work = +N dz
                tot += sgn * v
            dvdq = tot / (2 * DQ)                                       # g*mm per rad
            G[f"{s}_{n}"] = -dvdq * 1e-6 * G0                           # N*m
    return {"G": G, "pitch_deg": pitch, "warnings": warn, "com_mm": com, "mass_g": m_tot, "foot_pitch_deg": foot_pitch}


# ----- step response -----
def step_metrics(rows, p0: float, goal: float, deg_per_count: float, move_counts: float = 2.0) -> dict:
    """rows = [(t_ms since the command, pos counts, speed register)], one step from p0 to goal."""
    out = {"n": len(rows), "p0": p0, "goal": goal}
    if len(rows) < 20:
        return out | {"error": "too few samples"}
    amp = goal - p0
    d = 1 if amp >= 0 else -1
    t = [r[0] for r in rows]
    x = [(r[1] - p0) * d for r in rows]            # progress toward the goal, counts, positive
    A = abs(amp)
    first = next((i for i, v in enumerate(x) if v > move_counts), None)
    out["latency_ms"] = None if first is None else t[first]
    def cross(frac):
        i = next((i for i, v in enumerate(x) if v >= frac * A), None)
        return None if i is None else t[i]
    t10, t90 = cross(0.1), cross(0.9)
    out["rise_10_90_ms"] = None if t10 is None or t90 is None else t90 - t10
    out["t90_ms"] = t90
    out["overshoot_counts"] = max(0.0, max(x) - A)
    tail = [v for ti, v in zip(t, x) if ti >= t[-1] - 50]
    out["final_err_counts"] = (sum(tail) / len(tail)) - A          # + = past the goal
    # settle: last time outside +-3 counts of the final value
    fin = A + out["final_err_counts"]
    out_i = [i for i, v in enumerate(x) if abs(v - fin) > 3]
    out["settle_ms"] = t[out_i[-1]] if out_i else 0.0
    # peak speed from positions over >= 5 ms windows
    best, j = 0.0, 0
    for i in range(len(t)):
        while j < len(t) and t[j] < t[i] + 5.0:
            j += 1
        if j >= len(t):
            break
        v = (x[j] - x[i]) / ((t[j] - t[i]) / 1000)
        best = max(best, v)
    out["peak_dps"] = best * deg_per_count
    out["peak_speed_reg"] = max((abs(r[2]) for r in rows if r[2] is not None), default=None)
    dts = [b - a for a, b in zip(t, t[1:])]
    out["sample_ms"] = sum(dts) / len(dts)
    return out


def describe(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return None
    m = sum(v) / len(v)
    sd = math.sqrt(sum((a - m) ** 2 for a in v) / (len(v) - 1)) if len(v) > 1 else 0.0
    return {"mean": round(m, 3), "sd": round(sd, 3), "min": round(min(v), 3), "max": round(max(v), 3), "n": len(v)}


# ----- Kp fit -----
def fit_kp(points):
    """points = [(G N*m, sag rad)]. Returns Kp through the origin (sag = G / Kp) and a fit with an offset."""
    p = [(g, s) for g, s in points if g is not None and s is not None]
    if len(p) < 2:
        return None
    sgg = sum(g * g for g, _ in p)
    sgs = sum(g * s for g, s in p)
    res = {"n": len(p), "G_range_nm": [round(min(g for g, _ in p), 4), round(max(g for g, _ in p), 4)]}
    res["kp_origin"] = None if sgs <= 0 else round(sgg / sgs, 2)
    mg, ms = sum(g for g, _ in p) / len(p), sum(s for _, s in p) / len(p)
    sxx = sum((g - mg) ** 2 for g, _ in p)
    if sxx > 1e-8:
        b = sum((g - mg) * (s - ms) for g, s in p) / sxx          # rad per N*m
        a = ms - b * mg
        res["kp_offset_fit"] = None if b <= 0 else round(1 / b, 2)
        res["offset_deg"] = round(math.degrees(a), 3)
        ss = sum((s - (a + b * g)) ** 2 for g, s in p)
        st = sum((s - ms) ** 2 for _, s in p)
        res["r2"] = None if st <= 0 else round(1 - ss / st, 3)
    return res
