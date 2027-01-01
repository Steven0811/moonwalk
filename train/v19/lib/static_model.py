"""v18 stage 2: pure-numpy static model of the robot as built (snapshot USD after the mass override).

Link masses / CoMs and joint frames come from runs/static_model/links.json (tools/dump_links.py, read from the
snapshot USD; no cad/ import). Frames: world Z up, +Y forward, X lateral (L hip at x = -28 mm, links.json); every joint rotates about the body X axis (the knee's frame is flipped: + = flexion).

Pose = pelvis (y, z, pitch psi) + six joint angles. Body pitch of each link (about +X, nose / toe up > 0):
    thigh = psi + hip,  shank = psi + hip - knee,  foot = psi + hip - knee + ankle
Ground contacts (collision geometry of the USD, as imported from cad/v7 out/urdf):
    wheels: spheres r 6 mm at x = +-20 mm in the foot frame on the front (y +14) and rear (y -15) axles, z -22
    toe pad: box 44 x 8.41 x 3 mm at (0, 35.54, -22.19) tilted 18 deg; its four bottom corners
Support polygon = convex hull of the contact points that touch the floor (within `tol` mm of the lowest point of each
foot, which is placed on the floor). Margin = signed distance of the CoM ground projection to the hull boundary
(positive inside), fore-aft and lateral both.

Body lean (firmware/HANDBACK.md §3.3, §3.6): the real robot sits ~3.4 deg back of what its joint readings say
(play at the ankle). Applied as a rigid rotation of everything above the feet about the X axis through the mean of
the two ankle axes, by `lean` (rad, back < 0); feet and contacts stay where they are.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

VD = Path(__file__).resolve().parents[1]
LINKS = VD / "runs" / "static_model" / "links.json"
G = 9.81


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class StaticModel:
    def __init__(self, path: Path = LINKS):
        d = json.loads(Path(path).read_text())
        self.L = {k: (v["mass"], np.array(v["com"]) * 1e3) for k, v in d["links"].items()}   # kg, mm
        j = d["joints"]
        self.hip = {s: np.array(j[f"{s}_hip_pitch"]["pos0"]) * 1e3 for s in "LR"}
        self.knee = {s: np.array(j[f"{s}_knee_pitch"]["pos0"]) * 1e3 for s in "LR"}
        self.ankle = {s: np.array(j[f"{s}_ankle_pitch"]["pos0"]) * 1e3 for s in "LR"}
        self.axle = {s: {"front": np.array(j[f"{s}_wheel_axle"]["pos0"]) * 1e3,
                         "rear": np.array(j[f"{s}_rear_wheel_axle"]["pos0"]) * 1e3} for s in "LR"}
        self.total = sum(m for m, _ in self.L.values())
        r = _rx(0.314159)
        c = np.array([0.0, 35.5365, -22.1924])
        self.pad = np.array([c + r @ np.array([x, y, -1.5]) for x in (-22.0, 22.0) for y in (-4.2059, 4.2059)])
        self.wheel_r, self.wheel_x = 6.0, 20.0
        self.outboard = 0.0
        self.wheel_ox = False
        from .foot_variant import active
        # v19: the foot always comes from the snapshot (cad/v8) through the cad formulas (foot_variant.prims); v18 used
        # the constants above (cad/v7 r1) unless a what-if variant was active
        from .foot_variant import pad_corners, prims
        from .snapshot import robot
        rb = robot()
        pr = prims(rb)
        self.pad = pad_corners(rb)
        self.wheel_r, self.wheel_x = pr["wheel_r"], pr["wheel_x"]
        self.outboard = pr["outboard"]
        self.wheel_ox = bool(active())                # cad/v8 USD: the wheel joints already sit outboard (links.json)
        for s in "LR":
            for k, key in (("front", "axle_front"), ("rear", "axle_rear")):
                a = np.array(pr[key], float)
                a[0] = self.axle[s][k][0]
                self.axle[s][k] = a

    # ------------------------------------------------------------------ kinematics
    def frames(self, pel, q):
        """pel = (y, z, psi) mm / rad; q = {L: (hip, knee, ankle), R: ...} rad. Returns {link: (R, p)} world."""
        y, z, psi = pel
        Rb, pb = _rx(psi), np.array([0.0, y, z])
        F = {"base_link": (Rb, pb)}
        for s in "LR":
            qh, qk, qa = q[s]
            Rt = Rb @ _rx(qh); pt = pb + Rb @ self.hip[s]
            Rs = Rt @ _rx(-qk); ps = pt + Rt @ self.knee[s]
            Rf = Rs @ _rx(qa); pf = ps + Rs @ self.ankle[s]
            F[f"{s}_thigh"], F[f"{s}_shank"], F[f"{s}_foot"] = (Rt, pt), (Rs, ps), (Rf, pf)
            for k, nm in (("front", f"{s}_wheel"), ("rear", f"{s}_rear_wheel")):
                F[nm] = (Rf, pf + Rf @ self.axle[s][k])
        return F

    def contacts(self, F, s):
        """Candidate floor-contact points of foot s (world, mm): wheel sphere bottoms and toe-pad corners."""
        Rf, pf = F[f"{s}_foot"]
        ox = np.array([-self.outboard if s == "L" else self.outboard, 0.0, 0.0])   # outward: L -x, R +x
        pts, tags = [], []
        for k, nm in (("front", f"{s}_wheel"), ("rear", f"{s}_rear_wheel")):
            _, pw = F[nm]
            for x in (-self.wheel_x, self.wheel_x):
                pts.append(pw + Rf @ (np.array([x, 0, 0]) + (ox if self.wheel_ox else 0.0)) - np.array([0, 0, self.wheel_r]))
                tags.append(f"{k}_wheel")
        for c in self.pad:
            pts.append(pf + Rf @ (c + ox)); tags.append("pad")
        return np.array(pts), tags

    def com(self, F, lean=0.0, pivot=None):
        num, M = np.zeros(3), 0.0
        Rl = _rx(-lean)                               # lean < 0 = back (HANDBACK IMU sign): top moves to -y
        for nm, (m, c) in self.L.items():
            R, p = F[nm]
            w = p + R @ c
            if lean and pivot is not None and not nm.endswith(("foot", "wheel")):
                w = pivot + Rl @ (w - pivot)
            num += m * w; M += m
        return num / M

    # ------------------------------------------------------------------ support
    def evaluate(self, pel, q, lean=0.0, tol=0.3, toe_on_axle=False):
        """Feet are put on the floor (each foot's lowest point at z = 0 by shifting the whole robot so that the
        LOWER foot touches; the other must also touch within tol, else it is reported). Returns dict."""
        F = self.frames(pel, q)
        pts = {s: self.contacts(F, s) for s in "LR"}
        zmin = min(pts[s][0][:, 2].min() for s in "LR")
        dz = -zmin
        touch, poly = {}, []
        for s in "LR":
            P, tags = pts[s]
            low = P[:, 2] + dz
            if low.min() > tol:
                touch[s] = []
                continue
            sel = [i for i in range(len(P)) if low[i] <= low.min() + tol]
            if toe_on_axle and any(tags[i] == "pad" for i in sel):
                # HANDBACK §3.10: the toe foot behaved as if standing on its front wheel: use the front axle line
                # instead of the pad (planning takes the worse of the two)
                fw = [i for i in range(len(P)) if tags[i] == "front_wheel"]
                sel = fw
            touch[s] = sorted({tags[i] for i in sel})
            poly += [P[i, :2] for i in sel]
        pivot = 0.5 * (F["L_foot"][1] + F["R_foot"][1])
        c = self.com(F, lean, pivot)
        return {"com": c, "margin": signed_margin(np.array(poly), c[:2]) if len(poly) >= 3 else -99.0,
                "touch": touch, "dz": dz, "frames": F}


def hull(P):
    P = sorted(map(tuple, P))
    if len(P) < 3:
        return np.array(P)
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return np.array(lo[:-1] + up[:-1])


def signed_margin(P, c):
    H = hull(P)
    if len(H) < 3:
        return -99.0
    d = []
    for i in range(len(H)):
        a, b = H[i], H[(i + 1) % len(H)]
        e = b - a
        n = np.array([-e[1], e[0]]) / np.linalg.norm(e)      # inward normal for a counter-clockwise hull
        d.append(float(np.dot(c - a, n)))
    return min(d)
