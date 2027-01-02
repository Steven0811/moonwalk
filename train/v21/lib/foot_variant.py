"""v18 foot-structure sweep (what-if study, user 2026-12-28): hypothetical foot geometries on the cad/v7 r1 robot.

A foot variant is a small yaml (runs/footsweep/variants/<name>.yaml) whose `foot:` block is deep-merged into
snapshot geometry.foot. It is selected per process by the environment variable MOONWALK_FOOT (path to the yaml).
With MOONWALK_FOOT unset nothing changes (the snapshot as copied from cad/v7).

This does NOT replace a cad version: a variant only moves the collision primitives of the snapshot USD
(tools/make_foot_usd.py) and the planner's contact model, with the formulas of cad/v7 urdf.py (foot collisions).
Link masses and the visual meshes stay the r1 ones, except the wheel mass, scaled with diameter². A variant chosen
from the sweep must go through a new cad version (phase 1 analysis, build.py, checks.py) before it is built.

Derived geometry (all mm, foot frame, origin on the ankle axis, +Y forward, Z up), as cad/v7 urdf.py:
    axle z      = -ankle_height + d/2
    sole plate  = clutch seat: d/2 - 4.25 above the floor (HF0306 Ø6.5 + 1 mm wall) unless given
    toe pad     = box (width, length/cos(face), thickness) with its bottom face on the wedge face; the rear-edge recess
                  follows from the switch angle and the front axle (kinematics.Foot)
    foot body   = box from heel + 2 to the pad rear edge - 1, z -13 … -4
    sole        = box from the heel to the front axle, 2 mm thick, sole_clearance above the floor
    wheels      = spheres r = d/2 at x = ±(width/2 - tyre width/2)
"""
from __future__ import annotations

import copy
import math
import os
from pathlib import Path

import yaml

VD = Path(__file__).resolve().parents[1]
SWEEP = VD / "runs" / "footsweep"
CLUTCH_SEAT = 4.25          # HF0306 Ø6.5 / 2 + 1 mm wall: sole plate bottom = axle z - this


def active() -> dict | None:
    p = os.environ.get("MOONWALK_FOOT")
    if not p:
        return None
    d = yaml.safe_load(Path(p).read_text())
    d.setdefault("name", Path(p).stem)
    return d


def _merge(a: dict, b: dict) -> dict:
    out = copy.deepcopy(a)
    for k, v in b.items():
        out[k] = _merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def apply(robot: dict, var: dict | None = None) -> dict:
    """robot.yaml dict with the active (or given) foot variant merged into geometry.foot."""
    var = var if var is not None else active()
    if not var:
        return robot
    r = copy.deepcopy(robot)
    ft = _merge(r["geometry"]["foot"], var.get("foot", {}))
    w = ft["wheel"]
    given = var.get("foot", {}).get("wheel", {})
    if "sole_clearance" not in given:
        w["sole_clearance"] = w["diameter"] / 2 - CLUTCH_SEAT
        w["heel_clearance"] = w["sole_clearance"]
    ft["structure_name"] = f"r1+{var['name']}"
    r["geometry"]["foot"] = ft
    if "ankle_height" in var:
        r["geometry"]["ankle_height"] = var["ankle_height"]
    r["foot_variant"] = var
    return r


def prims(robot: dict) -> dict:
    """Collision primitives of one (left) foot in the foot frame, mm / rad, as cad/v7 urdf.py writes them."""
    from .kinematics import Foot
    g = robot["geometry"]
    ft = g["foot"]
    w = ft["wheel"]
    h = g["ankle_height"]
    f = Foot.from_robot(robot, "wheel")
    hw = ft["width"] / 2
    pad = ft["toe_pad"]
    a = f.face
    L = pad["length"] / math.cos(a)
    t = pad["thickness"]
    r, tip = f.pad_rear, f.pad_tip
    mid = ((r[0] + tip[0]) / 2 - math.sin(a) * t / 2, (r[1] + tip[1]) / 2 + math.cos(a) * t / 2)
    s = 1.0
    z0 = -h + w["sole_clearance"]
    heel = ft["heel_length"]
    az = -h + w["diameter"] / 2
    return {
        "toe_pad": {"center": (0.0, mid[0], mid[1]), "size": (2 * hw, L, t), "angle": a},
        "sole": {"center": (0.0, (-heel + w["axle_y"]) / 2, z0 + 1.0), "size": (2 * hw - 2 * s, heel + w["axle_y"], 2.0)},
        "body": {"center": (0.0, (-heel + 2 * s + r[0] - s) / 2, -8.5),
                 "size": (2 * hw - 2 * s, (r[0] - s) - (-heel + 2 * s), 9.0)},
        "axle_front": (0.0, w["axle_y"], az),
        "axle_rear": (0.0, w["axle_y2"], az),
        "wheel_r": w["diameter"] / 2,
        "wheel_x": hw - w["width"] / 2,
        "pad_rear": r, "pad_tip": tip, "switch_deg": math.degrees(f.switch),
        "pad_recess": r[1] + h,                       # pad rear edge above the floor, foot flat
        "sole_clearance": w["sole_clearance"],
        "outboard": ft.get("outboard", 0.0),          # v18 toe-gait search: whole sole shifted outward (mm), wheels too
    }


def pad_corners(robot: dict):
    """The toe-pad box's four bottom corners (foot frame, mm)."""
    import numpy as np
    p = prims(robot)["toe_pad"]
    a = p["angle"]
    c, s = math.cos(a), math.sin(a)
    R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    cc = np.array(p["center"])
    W, L, t = p["size"]
    return np.array([cc + R @ np.array([x, y, -t / 2]) for x in (-W / 2, W / 2) for y in (-L / 2, L / 2)])


def usd_path(var: dict) -> str:
    d = SWEEP / "usd" / var["name"]
    f = d / "moonwalk_mini_r1" / "moonwalk_mini_r1.usda"
    if not f.exists():
        raise FileNotFoundError(f"{f}: run tools/make_foot_usd.py --foot <variant.yaml> first")
    return str(f)
