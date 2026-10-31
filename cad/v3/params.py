"""Reads this version's config/robot.yaml (and gait.yaml) for the CAD side. All lengths mm, masses g, angles deg.

Part code reads every dimension from here; nothing dimensional is typed in the part functions.
Derived foot quantities (pad recess, pivot) come from cad/analysis/kinematics.py so phase 1 and the CAD
share one derivation.
"""
from __future__ import annotations

import sys
from pathlib import Path

import yaml

CAD = Path(__file__).resolve().parent          # this cad version's folder (cad/vN)
ROOT = CAD.parents[1]                            # repository root (vendor paths in robot.yaml are relative to it)
OUT = CAD / "out"
sys.path.insert(0, str(CAD / "analysis"))

import kinematics as _kin  # noqa: E402


class NS(dict):
    """dict with attribute access (recursively)."""

    def __getitem__(self, k):
        v = dict.__getitem__(self, k)
        return NS(v) if isinstance(v, dict) and not isinstance(v, NS) else v

    def __getattr__(self, k):
        try:
            return self[k]
        except KeyError as e:
            raise AttributeError(k) from e


def load_robot(path: Path | None = None) -> NS:
    with open(path or CAD / "config" / "robot.yaml") as f:
        return NS(yaml.safe_load(f))


def load_gait() -> NS:
    with open(CAD / "config" / "gait.yaml") as f:
        return NS(yaml.safe_load(f))


P = load_robot()
_DEFAULTS = dict(hip_spacing=P.geometry.hip_spacing, ankle_range=list(P.joints.ankle_pitch.range))


def activate(variant: str | None = None) -> None:
    """v3: apply a foot variant's robot-level overrides (robot.yaml `variant_overrides`: stance width, ankle range)
    to P in place, or the defaults for a variant without any. Every entry point that builds or poses a variant calls
    it first; the part / link caches are keyed by the variant, so they never mix two variants' values."""
    ov = P.get("variant_overrides", {}).get(variant or P.foot_variant) or {}
    dict.__getitem__(P, "geometry")["hip_spacing"] = ov.get("hip_spacing", _DEFAULTS["hip_spacing"])
    dict.__getitem__(P, "joints")["ankle_pitch"]["range"] = list(ov.get("ankle_range", _DEFAULTS["ankle_range"]))


def foot_geom(variant: str | None = None):
    return _kin.foot_geom(dict(P), variant or P.foot_variant)


def foot_cfg(variant: str | None = None) -> NS:
    """Foot dimensions of a variant in v1's layout (toe_length, heel_length, width, toe_pad, wheel{...}).
    v1 variants (wheel / ptfe) read geometry.foot; v2/v3 concepts merge concepts.common with the concept."""
    v = variant or P.foot_variant
    ft = P.geometry.foot
    if v not in ft.get("concepts", {}):
        return ft
    c = _kin.foot_concept(dict(P), v)
    s = ft.concepts[v]                                            # slider keys (width here = wheel width)
    out = {k: c[k] for k in ("toe_length", "heel_length", "width", "toe_pad")}
    if s.get("slider") == "wheel":
        out["wheel"] = dict(diameter=s["diameter"], axle_y=s["axle_y"], width=s["width"],
                            axle_diameter=ft.wheel.axle_diameter, heel_clearance=c["heel_clearance"])
    out["heel_clearance"] = c["heel_clearance"]
    return NS(out)


def is_wheel(variant: str | None = None) -> bool:
    return foot_geom(variant).slider == "wheel"


def leg_plane_x(side: str) -> float:
    """x of a leg's centre plane in the base frame (left = -X)."""
    return (-1.0 if side == "L" else 1.0) * P.geometry.hip_spacing / 2


def servo_bands() -> dict:
    """Lateral bands (distance from the leg/servo centre plane, mm) derived from the servo geometry.

    case     : |x| ≤ case/2
    horn     : case/2 … case/2 + horn protrusion (horn lives here)
    arm      : horn face - recess … horn face - recess + arm thickness (horn-mounted bracket plates)
    """
    g = P.servo.geometry
    half_span = (g.horn_face_to_case * 2 + g.case[2]) / 2           # horn face to horn face / 2 = 14.5
    s = P.structure
    a0 = half_span - P["print"]["horn_recess_depth"]
    return dict(case=g.case[2] / 2, horn_face=half_span, arm=(a0, a0 + s.arm_thickness))
