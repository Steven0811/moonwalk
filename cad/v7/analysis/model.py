"""Load config/robot.yaml and config/gait.yaml for the phase-1 analysis (plain Python, no CAD).

Everything here stays in the config's units (mm, g, deg). Torques are converted to N·m in exactly one
place: statics.G_NMM (g·mm -> N·m).
"""
from __future__ import annotations

import copy
from pathlib import Path

import yaml

VDIR = Path(__file__).resolve().parents[1]      # this cad version's folder (cad/vN)
ROOT = VDIR.parents[1]                           # repository root
CONFIG = VDIR / "config"


def load_yaml(name: str) -> dict:
    with open(CONFIG / name) as f:
        return yaml.safe_load(f)


def load() -> tuple[dict, dict]:
    return load_yaml("robot.yaml"), load_yaml("gait.yaml")


def set_path(d: dict, dotted: str, value) -> None:
    keys = dotted.split(".")
    for k in keys[:-1]:
        d = d[k]
    d[keys[-1]] = value


def get_path(d: dict, dotted: str):
    for k in dotted.split("."):
        d = d[k]
    return d


GEOMETRY_KEYS = ("thigh", "shank", "ankle_height", "hip_spacing")


def apply_variant(robot: dict, var: str) -> dict:
    """A robot variant's robot-level overrides (robot.yaml `variant_overrides`), deep-copied; unchanged if the variant
    has none. v3: stance width `hip_spacing`, ankle range `ankle_range`. v4 adds the leg geometry `thigh`, `shank`,
    `ankle_height`; the phase-1 thigh CoM follows the knee (the knee servo sits there), the thigh mass grows with its
    length at `structure.leg_mass_per_mm` (printed tube + wiring), the shank likewise."""
    ov = robot.get("variant_overrides", {}).get(var)
    if not ov:
        return robot
    r = copy.deepcopy(robot)
    g = r["geometry"]
    me = r["mass_estimate"]
    k = r.get("structure", {}).get("leg_mass_per_mm", 0.0)
    for key in GEOMETRY_KEYS:
        if key in ov:
            d = ov[key] - g[key]
            if key == "thigh":
                me["thigh"]["com"][2] -= d
                me["thigh"]["mass"] += k * d
            elif key == "shank":
                me["shank"]["mass"] += k * d
            g[key] = ov[key]
    if "ankle_range" in ov:
        r["joints"]["ankle_pitch"]["range"] = list(ov["ankle_range"])
    for link in ("base_link", "thigh", "shank"):         # v4: measured per-robot link masses replace the scaling
        if f"{link}_{var}" in me:
            me[link] = copy.deepcopy(me[f"{link}_{var}"])
    return r


def variant(robot: dict, gait: dict, **overrides) -> tuple[dict, dict]:
    """Deep-copied (robot, gait) with dotted-path overrides, e.g. {'robot.geometry.thigh': 85}."""
    r, g = copy.deepcopy(robot), copy.deepcopy(gait)
    for k, v in overrides.items():
        root, path = k.split(".", 1)
        set_path(r if root == "robot" else g, path, v)
    return r, g
