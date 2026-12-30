"""v18 stage 2: the 8.0 s moonwalk, planned again as a (quasi-)static gait on the robot as built.

World frame on the floor, +Y forward; the robot moves toward -Y. Each foot is described by the y of its flat
position (kinematics.Foot.pose: the ankle y when the foot is flat; the foot rolls without slip about its front axle
up to the switch angle, then about the toe-pad edge) and its plantarflexion theta (0 = flat). Half cycle (user
geometry: 65 mm of body travel per cycle, so D = 32.5 mm per half), starting from the ready pose (toe foot A on its
pad at y = 0, flat foot B at y = -D):

    1 A_down   A lowers from theta_toe to flat               (both feet flat: the longest support, "flat-first")
    2 B_up     B (behind) rocks forward onto its toe          (B's rear axle lifts: the weakest support)
    3 A_slide  A, flat, rolls backward from 0 to -2D, past B (B's pad grips)

The second half swaps A and B, shifted by -D. Per sample the pelvis y is free (pelvis level, one hip height H):
`interval()` returns the pelvis-y range whose static CoM margin (lib/static_model.py, the worse of "toe pad bears"
and "front axle bears", HANDBACK §3.10; body lean applied) is at least `need` mm, and `best()` the y of the largest
margin. Joint limits: the real soft limits (calibration.yaml: robot.yaml - 2 deg) minus a planning headroom.
"""
from __future__ import annotations

import math

import numpy as np

from .kinematics import Foot, Leg
from .static_model import StaticModel

D2R = math.pi / 180
SOFT = {"hip": (-28.0, 88.0), "knee": (2.0, 118.0), "ankle": (-33.0, 28.0)}     # calibration.yaml soft limits


class Planner:
    def __init__(self, robot: dict, headroom_deg: float = 2.0, knee_min_deg: float = 8.0):
        g = robot["geometry"]
        self.foot = Foot.from_robot(robot, "wheel")
        self.leg = Leg(g["thigh"], g["shank"])
        self.sm = StaticModel()
        self.hr = headroom_deg
        self.knee_min = knee_min_deg

    def legs(self, feet: dict, pel_y: float, H: float):
        """feet = {L: (y_flat, theta)}; returns q {s: (hip, knee, ankle)} rad or None (unreachable / limits)."""
        q = {}
        for s, (y, th) in feet.items():
            (ay, az), pitch = self.foot.pose(y, th)
            dy, dz = ay - pel_y, az - H
            if math.hypot(dy, dz) > self.leg.L1 + self.leg.L2 - 0.5:
                return None
            qh, qk = self.leg.ik(dy, dz)
            qa = pitch - (qh - qk)
            hd, kd, ad = qh / D2R, qk / D2R, qa / D2R
            if not (SOFT["hip"][0] + self.hr <= hd <= SOFT["hip"][1] - self.hr and
                    max(SOFT["knee"][0] + self.hr, self.knee_min) <= kd <= SOFT["knee"][1] - self.hr and
                    SOFT["ankle"][0] + self.hr <= ad <= SOFT["ankle"][1] - self.hr):
                return None
            q[s] = (qh, qk, qa)
        return q

    def margin(self, feet, pel_y, H, lean_deg):
        q = self.legs(feet, pel_y, H)
        if q is None:
            return None
        ms = []
        for axle in (False, True):
            r = self.sm.evaluate((pel_y, H, 0.0), q, lean=lean_deg * D2R, toe_on_axle=axle)
            ms.append(r["margin"])
        return min(ms)

    def scan(self, feet, H, lean_deg, lo=-140.0, hi=60.0, step=0.5):
        ys = np.arange(lo, hi + 1e-9, step)
        m = np.array([(self.margin(feet, y, H, lean_deg) if True else 0) or -99.0 for y in ys])
        return ys, m

    def interval(self, feet, H, lean_deg, need=10.0, **kw):
        ys, m = self.scan(feet, H, lean_deg, **kw)
        ok = ys[m >= need]
        return (float(ok.min()), float(ok.max())) if len(ok) else None, float(m.max()), float(ys[int(np.argmax(m))])


def half_cycle_samples(D: float, th_toe: float, n: int = 20):
    """Foot states of one half cycle (A = L toe at 0, B = R flat at -D), n samples per stage (end points included
    once). Returns list of (stage, u, feet)."""
    out = []
    for st in ("A_down", "B_up", "A_slide"):
        for i in range(n + 1 if st == "A_slide" else n):
            u = i / n
            if st == "A_down":
                feet = {"L": (0.0, th_toe * (1 - u) * D2R), "R": (-D, 0.0)}
            elif st == "B_up":
                feet = {"L": (0.0, 0.0), "R": (-D, th_toe * u * D2R)}
            else:
                feet = {"L": (-2 * D * u, 0.0), "R": (-D, th_toe * D2R)}
            out.append((st, u, feet))
    return out
