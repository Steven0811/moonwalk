"""Sagittal-plane kinematics: foot contact geometry, foot rolling, leg IK/FK.

Conventions (root CLAUDE.md): Z up, +Y forward, +X right. Angles in the config are degrees; this module
works in radians internally and returns degrees for joint angles.
Rotation about +X by a:  (y, z) -> (y cos a - z sin a,  y sin a + z cos a).  Toe-down = negative a.
Foot world pitch = hip - knee + ankle (pelvis level).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

D2R = np.pi / 180.0


def rot(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


@dataclass
class FootGeom:
    """Foot contact geometry in the foot frame (origin on the ankle axis, mm). Ground = z -h when flat.

    The sliding element (`slider`) is either a pair of wheels on one axle ("wheel": v1 `wheel`, v2 `fwheel`) or a
    flat low-friction patch from `sole_rear` to `sole_front` ("patch": v1 `ptfe` and v2 `sole` = whole sole,
    `sole_rear` None = from the heel; v2 `fpad` = a patch under the ball only). A heel that is not part of the
    slider sits `heel_clear` above the ground with the foot flat. The gripping toe pad is always at the tip.
    """

    variant: str
    h: float
    toe: float
    heel: float
    width: float
    pad_len: float
    face: float                  # rad
    switch: float                # rad (target switch-over angle)
    wheel_r: float = 0.0
    wheel_y: float = 0.0
    wheel_w: float = 0.0
    heel_clear: float = 0.0
    sole_front: float = 0.0      # patch slider: front edge (y)
    heel_split: float = 0.0
    sole_rear: float | None = None   # patch slider: rear edge (y); None = the heel end (whole sole)
    slider: str = ""             # "wheel" | "patch" | "wheel2"; derived from the variant name if empty
    wheel_y2: float = 0.0        # v4 "wheel2": rear axle (y); front axle = wheel_y
    sole_clear: float = 0.0      # v4: sole plate underside above the ground with the foot flat
    outboard: float = 0.0        # cad/v8: whole sole (pad, wheels, plate) shifted this far away from the robot centre
    pad_rear_recess: float = field(init=False)
    pivot1: np.ndarray = field(init=False)

    def __post_init__(self):
        if not self.slider:
            self.slider = "wheel" if self.variant in ("wheel", "fwheel") else "patch"
        yp = self.toe - self.pad_len
        if self.slider in ("wheel", "wheel2"):
            self.pivot1 = np.array([self.wheel_y, -self.h + self.wheel_r])     # foot rotates about the (front) axle
        else:
            self.pivot1 = np.array([self.sole_front, -self.h])                 # about the sole front edge
        y1, z1 = self.pivot1
        th = self.switch
        # recess e such that rotating about pivot1 by `switch` brings the pad rear edge (yp, -h+e) to the ground
        self.pad_rear_recess = self.h + z1 + (-self.h - z1 + (yp - y1) * np.sin(th)) / np.cos(th)

    # --- named points in the foot frame (y, z) ---
    @property
    def pad_rear(self) -> np.ndarray:
        return np.array([self.toe - self.pad_len, -self.h + self.pad_rear_recess])

    @property
    def pad_tip(self) -> np.ndarray:
        return np.array([self.toe, -self.h + self.pad_rear_recess + self.pad_len * np.tan(self.face)])

    @property
    def track(self) -> float:
        return self.width - self.wheel_w

    def contact_features(self):
        """List of (kind, x_offsets, (y, z), radius). kind is used to name contacts in the report."""
        f = []
        hw = self.width / 2
        f.append(("pad", (-hw, hw), tuple(self.pad_rear), 0.0))
        f.append(("pad", (-hw, hw), tuple(self.pad_tip), 0.0))
        if self.slider == "wheel":
            t = self.track / 2
            f.append(("wheel", (-t, t), (self.wheel_y, -self.h + self.wheel_r), self.wheel_r))
            hb = hw - self.wheel_w - 1.0
            f.append(("heel", (-hb, hb), (-self.heel, -self.h + self.heel_clear), 0.0))
        elif self.slider == "wheel2":
            # v4: wheels under the front and the rear of a flat sole; the sole plate (heel end included) is
            # `sole_clear` above the ground and never touches
            t = self.track / 2
            f.append(("wheel", (-t, t), (self.wheel_y, -self.h + self.wheel_r), self.wheel_r))
            f.append(("wheel", (-t, t), (self.wheel_y2, -self.h + self.wheel_r), self.wheel_r))
            hb = hw - 1.0
            f.append(("heel", (-hb, hb), (-self.heel, -self.h + self.sole_clear), 0.0))
        else:
            f.append(("sole", (-hw, hw), (self.patch_rear, -self.h), 0.0))
            f.append(("sole", (-hw, hw), (self.sole_front, -self.h), 0.0))
            if self.patch_rear > -self.heel + 1e-9:
                f.append(("heel", (-hw, hw), (-self.heel, -self.h + self.heel_clear), 0.0))
        return f

    @property
    def patch_rear(self) -> float:
        return -self.heel if self.sole_rear is None else self.sole_rear

    def slide_extent(self) -> tuple[float, float]:
        """Fore-aft extent (y0, y1) of the sliding contact with the foot flat (foot frame)."""
        if self.slider == "wheel":
            return self.wheel_y, self.wheel_y
        if self.slider == "wheel2":
            return self.wheel_y2, self.wheel_y
        return self.patch_rear, self.sole_front


CONCEPT_OVERRIDES = ("toe_length", "heel_length", "heel_clearance", "toe_pad")   # never `width`: the wheel's own key


def foot_concept(robot: dict, variant: str) -> dict:
    """concepts.common with the concept's overrides of CONCEPT_OVERRIDES on top (toe_pad merged key by key).
    The concept's slider keys (slider, diameter, axle_y, width = wheel width, front, length) are not merged."""
    concepts = robot["geometry"]["foot"]["concepts"]
    cm = {k: (dict(v) if isinstance(v, dict) else v) for k, v in concepts["common"].items()}
    if "foot_width" in concepts[variant]:                 # v4: the concept's own foot width (`width` = the wheel's)
        cm["width"] = concepts[variant]["foot_width"]
    for k in CONCEPT_OVERRIDES:
        if k in concepts[variant]:
            if k == "toe_pad":
                cm["toe_pad"].update(concepts[variant][k])
            else:
                cm[k] = concepts[variant][k]
    return cm


def foot_geom(robot: dict, variant: str | None = None) -> FootGeom:
    g = robot["geometry"]
    ft = g["foot"]
    v = variant or robot["foot_variant"]
    concepts = ft.get("concepts", {})
    if v in concepts and v != "common":
        # v2 foot concepts: shared foot dimensions in concepts.common, the slider per concept
        cm, c = foot_concept(robot, v), concepts[v]
        pad = cm["toe_pad"]
        kw = dict(variant=v, h=g["ankle_height"], toe=cm["toe_length"], heel=cm["heel_length"], width=cm["width"],
                  pad_len=pad["length"], face=pad["face_angle"] * D2R, switch=pad["switch_angle"] * D2R,
                  heel_clear=cm["heel_clearance"], slider=c["slider"])
        if c["slider"] == "wheel":
            kw.update(wheel_r=c["diameter"] / 2, wheel_y=c["axle_y"], wheel_w=c["width"])
        elif c["slider"] == "wheel2":
            kw.update(wheel_r=c["diameter"] / 2, wheel_y=c["axle_y"], wheel_y2=c["axle_y2"], wheel_w=c["width"],
                      sole_clear=c["sole_clearance"], heel_clear=c["sole_clearance"], outboard=c.get("outboard", 0.0))
        else:
            kw.update(sole_front=c["front"], sole_rear=None if c.get("length") is None else c["front"] - c["length"])
        return FootGeom(**kw)
    pad = ft["toe_pad"]
    kw = dict(variant=v, h=g["ankle_height"], toe=ft["toe_length"], heel=ft["heel_length"], width=ft["width"],
              pad_len=pad["length"], face=pad["face_angle"] * D2R, switch=pad["switch_angle"] * D2R)
    if v == "wheel":
        w = ft["wheel"]
        kw.update(wheel_r=w["diameter"] / 2, wheel_y=w["axle_y"], wheel_w=w["width"], heel_clear=w["heel_clearance"])
    else:
        p = ft["ptfe"]
        kw.update(sole_front=ft["toe_length"] - pad["length"] - p["pad_gap"], heel_split=p["heel_split"])
    return FootGeom(**kw)


def foot_pose(fg: FootGeom, y_flat: float, theta: float) -> tuple[np.ndarray, float]:
    """Ankle (y, z) in the world and foot pitch for plantarflexion `theta` (rad, ≥ 0).

    The foot rolls without slipping: about pivot1 (axle / sole front edge) up to the switch angle, then about
    the pad rear edge up to the face angle, then about the pad tip. y_flat = ankle y with the foot flat.
    """
    ankle = np.array([y_flat, fg.h])
    stages = [(fg.pivot1, 0.0, fg.switch), (fg.pad_rear, fg.switch, fg.face), (fg.pad_tip, fg.face, np.inf)]
    pitch = 0.0
    for piv_local, lo, hi in stages:
        if theta <= lo:
            break
        d = min(theta, hi) - lo
        P = ankle + rot(pitch) @ piv_local
        ankle = P + rot(-d) @ (ankle - P)
        pitch -= d
    return ankle, pitch


def contacts(fg: FootGeom, x_center: float, ankle: np.ndarray, pitch: float, tol: float = 0.05):
    """World contact points (x, y, kind) of a foot posed at (ankle, pitch); also returns the lowest height."""
    R = rot(pitch)
    pts = []
    if fg.outboard and x_center:                         # cad/v8: the sole sits outboard of the leg plane
        x_center = x_center + np.sign(x_center) * fg.outboard
    for kind, xs, yz, r in fg.contact_features():
        p = ankle + R @ np.array(yz)
        z = p[1] - r
        for xo in xs:
            pts.append((x_center + xo, p[0], z, kind))
    zmin = min(p[2] for p in pts)
    return [(x, y, k) for x, y, z, k in pts if z - zmin <= tol], zmin


@dataclass
class Leg:
    L1: float
    L2: float

    def ik(self, dy: float, dz: float) -> tuple[float, float] | None:
        """Hip pitch and knee (rad) placing the ankle at (dy, dz) relative to the hip axis. None if unreachable."""
        d2 = dy * dy + dz * dz
        c = (d2 - self.L1**2 - self.L2**2) / (2 * self.L1 * self.L2)
        if c > 1.0 or c < -1.0:
            return None
        qk = np.arccos(c)                                  # ≥ 0: human-style flexion
        alpha = np.arctan2(dy, -dz)                         # hip->ankle line, from straight down toward +Y
        beta = np.arctan2(self.L2 * np.sin(qk), self.L1 + self.L2 * np.cos(qk))
        return alpha + beta, qk

    def fk(self, qh: float, qk: float) -> tuple[np.ndarray, np.ndarray]:
        """Knee and ankle (y, z) relative to the hip for hip pitch qh and knee qk (rad)."""
        down = np.array([0.0, -1.0])
        knee = rot(qh) @ down * self.L1
        ankle = knee + rot(qh - qk) @ down * self.L2
        return knee, ankle


def leg(robot: dict) -> Leg:
    g = robot["geometry"]
    return Leg(g["thigh"], g["shank"])
