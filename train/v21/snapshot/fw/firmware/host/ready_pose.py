"""Slow, statically stable move from the standing pose to a moonwalk-ready pose and back (pure Python).

Ready pose: the toe foot stands on its toe pad (plantarflexed), the other foot is flat and slid back. Path:
  phase A  both feet flat: the back foot rolls backward on its wheels (one-way wheels roll backward) by back_mm,
           the pelvis lowers from the standing height to hip_mm
  phase B  the toe foot rocks forward about its front axle until the pad touches (~9.7 deg), then pivots on the
           pad edge up to theta_deg
At every sample the pelvis fore-aft position is chosen so the CoM projection is as deep inside the support polygon
as possible (static model, static_model.py); the plan reports the smallest margin along the path. Pelvis level.

Each sample stores, per leg, hip, knee and the foot's absolute pitch phi (deg). The controller plays hip and knee and
computes ankle = phi - (measured hip - measured knee), like the rule-based gait.

    python3 ready_pose.py            # print a plan summary
"""

from __future__ import annotations

import json
import math
import pathlib

from static_model import FA, PAD, SHANK, THIGH, WR, R, static_robust as static

PARAMS = pathlib.Path(__file__).resolve().parents[1] / "handoff" / "data" / "params.json"
LIM = {"hip": (-28.0, 88.0), "knee": (2.0, 118.0), "ankle": (-33.0, 28.0)}   # calibration.yaml soft limits
KNEE_MIN = 8.0        # keep the knee bent (no straight-leg singularity)


def ik_leg(hip, ankle, af_deg):
    dy, dz = ankle[0] - hip[0], ankle[1] - hip[1]
    c = (dy * dy + dz * dz - THIGH ** 2 - SHANK ** 2) / (2 * THIGH * SHANK)
    if not -1.0 <= c <= 1.0:
        return None
    k = math.acos(c)
    u = math.atan2(dy, -dz) + math.atan2(SHANK * math.sin(k), THIGH + SHANK * math.cos(k))
    h, kd = math.degrees(u), math.degrees(k)
    return (h, kd, af_deg - (h - kd))


def _switch():
    for i in range(3001):
        th = i * 0.01
        for e in (0, 1):
            if R(math.radians(-th), PAD[e][0] - FA[1], PAD[e][1] - FA[2])[1] <= -WR:
                return th, e
    raise RuntimeError("toe pad never touches")


TH_SW, PAD_EDGE = _switch()


def _flat():
    """Plantarflexion at which the other pad edge reaches the floor, pivoting about PAD_EDGE (the wedge face lies
    flat): 18 deg for the cad/v7 r1 pad (2026-12-30, with the URDF roll of the pad box)."""
    o = 1 - PAD_EDGE
    for i in range(int(TH_SW * 100), 9001):
        th = i * 0.01
        a = math.radians(-th)
        if R(a, PAD[o][0], PAD[o][1])[1] <= R(a, PAD[PAD_EDGE][0], PAD[PAD_EDGE][1])[1] + 1e-6:
            return th
    return None


TH_FLAT = _flat()


def foot_place(theta, y_axle):
    """Ankle (y, z above the floor) and foot pitch for plantarflexion theta >= 0, front axle at y_axle (the pivot up
    to the switch angle, then the pad edge that touched)."""
    a = math.radians(-theta)
    if theta <= TH_SW:
        ry, rz = R(a, FA[1], FA[2])
        return (y_axle - ry, WR - rz), -theta
    a0 = math.radians(-TH_SW)
    ry, rz = R(a0, FA[1], FA[2])
    ank0 = (y_axle - ry, WR - rz)
    py, pz = R(a0, *PAD[PAD_EDGE])
    pad = (ank0[0] + py, ank0[1] + pz)
    if TH_FLAT is not None and theta > TH_FLAT:      # past the flat face: pivot about the other pad edge
        a1 = math.radians(-TH_FLAT)
        qy, qz = R(a1, *PAD[PAD_EDGE])
        ank1 = (pad[0] - qy, pad[1] - qz)
        o = PAD[1 - PAD_EDGE]
        py, pz = R(a1, *o)
        pad2 = (ank1[0] + py, ank1[1] + pz)
        qy, qz = R(a, *o)
        return (pad2[0] - qy, pad2[1] - qz), -theta
    qy, qz = R(a, *PAD[PAD_EDGE])
    return (pad[0] - qy, pad[1] - qz), -theta


def pose(d_back, theta, pel_y, H, toe):
    back = "R" if toe == "L" else "L"
    q = {}
    for s, (an, af) in ((toe, foot_place(theta, 0.0)), (back, foot_place(0.0, -d_back))):
        r = ik_leg((pel_y, H), an, af)
        if r is None:
            return None
        q[s] = r
    return q


def within(q):
    return all(LIM["hip"][0] <= h <= LIM["hip"][1] and KNEE_MIN <= k <= LIM["knee"][1]
               and LIM["ankle"][0] <= a <= LIM["ankle"][1] for h, k, a in q.values())


TOE_ON_AXLE = False   # module switch: plan with the toe foot bearing under its front axle only (see static_model)


def best_pelvis(d_back, theta, H, toe, lo=-60.0, hi=40.0, step=0.5):
    """Pelvis y with the deepest CoM; on a plateau (within 0.3 mm of the best) take its middle."""
    res = []
    n = int((hi - lo) / step) + 1
    for i in range(n):
        y = lo + step * i
        q = pose(d_back, theta, y, H, toe)
        if q is None or not within(q):
            continue
        res.append((static(q, tol=0.3, toe_on_axle=TOE_ON_AXLE)["margin"], y))
    if not res:
        return None
    m = max(r[0] for r in res)
    ys = [y for mm, y in res if mm >= m - 0.3]
    return (ys[0] + ys[-1]) / 2


def plan(toe="L", back_mm=30.0, theta_deg=14.0, hip_mm=172.0, n=60, toe_on_axle=None):
    global TOE_ON_AXLE
    if toe_on_axle is not None:
        TOE_ON_AXLE = toe_on_axle if toe_on_axle in ("both", "all", "pad_only") else bool(toe_on_axle)
    p = json.loads(PARAMS.read_text())
    stand = [math.degrees(v) for v in p["q_stand_rad"][:3]]
    H0 = None
    # standing pose through this model: hip height and pelvis position with both feet flat, d = 0
    best = None
    for i in range(0, 201):
        H = 170.0 + 0.05 * i
        for j in range(-80, 1):
            y = j * 0.5
            q = pose(0.0, 0.0, y, H, toe)
            if q is None:
                continue
            err = max(abs(a - b) for a, b in zip(q[toe], stand))
            if best is None or err < best[0]:
                best = (err, H, y)
    _, H0, _ = best
    # samples: (d, theta, H)
    samp = []
    for i in range(n + 1):
        u = i / n
        samp.append((back_mm * u, 0.0, H0 + (hip_mm - H0) * u))
    for i in range(1, n + 1):
        u = i / n
        samp.append((back_mm, theta_deg * u, hip_mm))
    ys = [best_pelvis(d, th, H, toe) for d, th, H in samp]
    if any(y is None for y in ys):
        bad = samp[ys.index(None)]
        raise ValueError(f"no reachable pose at back {bad[0]:.1f} mm, theta {bad[1]:.1f} deg, hip {bad[2]:.1f} mm")
    # smooth the pelvis track (5-sample moving average, ends kept)
    sm = ys[:]
    for i in range(2, len(ys) - 2):
        sm[i] = sum(ys[i - 2:i + 3]) / 5
    out = []
    for (d, th, H), y in zip(samp, sm):
        q = pose(d, th, y, H, toe)
        if q is None or not within(q):
            raise ValueError(f"smoothed path leaves the joint limits at back {d:.1f} mm, theta {th:.1f} deg")
        st = static(q, tol=0.3, toe_on_axle=TOE_ON_AXLE)
        out.append({"back_mm": d, "theta_deg": th, "hip_mm": H, "pelvis_y_mm": y,
                    "q": {s: [round(v, 4) for v in q[s]] for s in q},
                    "phi": {s: round(q[s][0] - q[s][1] + q[s][2], 4) for s in q},
                    "margin_mm": round(st["margin"], 2), "contacts": st["contacts"],
                    "com_mm": [round(v, 2) for v in st["com"]]})
    # the first sample is the standing pose of params.json exactly (the IK pose differs by a fraction of a degree)
    for s in "LR":
        out[0]["q"][s] = [round(v, 4) for v in stand]
        out[0]["phi"][s] = round(stand[0] - stand[1] + stand[2], 4)
    return {"toe_on_axle": TOE_ON_AXLE, "toe": toe, "back_mm": back_mm, "theta_deg": theta_deg, "hip_mm": hip_mm, "stand_hip_mm": round(H0, 2),
            "switch_deg": round(TH_SW, 2), "min_margin_mm": min(o["margin_mm"] for o in out), "samples": out}


if __name__ == "__main__":
    P = plan()
    print(f"toe {P['toe']}, back {P['back_mm']} mm, theta {P['theta_deg']} deg, hip {P['stand_hip_mm']} -> "
          f"{P['hip_mm']} mm, pad touches at {P['switch_deg']} deg; min static margin {P['min_margin_mm']} mm")
    for o in P["samples"][::10] + [P["samples"][-1]]:
        print(f"  back {o['back_mm']:5.1f} th {o['theta_deg']:5.1f} pel_y {o['pelvis_y_mm']:6.1f} margin {o['margin_mm']:5.1f} "
              f"L {o['q']['L']} R {o['q']['R']} {','.join(o['contacts'])}")
