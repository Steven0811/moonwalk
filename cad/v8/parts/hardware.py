"""Purchased mechanical hardware drawn as simple solids (bearings, clutch, pins) — left leg, link frames.

Masses are the given part masses (robot.yaml); they replace the lumped point masses used before.
Bearings and the clutch are press-fitted: their overlap with the printed seat is a designed overlap.
"""
from __future__ import annotations

import math

from build123d import Pos

from params import P, servo_bands
from parts.common import Body, bolt_x, ring_x

S = P.structure


def _press(D: float, B: float) -> float:
    """Expected overlap (mm³) of a part of Ø D, length B pressed into a seat of Ø D + print.bearing_press."""
    return math.pi * D * abs(P["print"].bearing_press) / 2 * B


def _steel(name, shape, mass, note="", press=None):
    return Body(name, shape, "purchased", mass=mass, mirror="rotate",
                press_fit=_press(*press) if press else 0.0, note=note)


def ankle_bearings() -> list[Body]:
    """Two MR63ZZ pressed into the faces of the shank tongue (shank frame)."""
    b = S.ankle.bearing
    t = S.shank.tongue_half_width
    za = -P.geometry.shank
    return [_steel(f"ankle_bearing_{nm}", ring_x((0, za), b.D, b.d, x0, x1), b.mass, b.name, press=(b.D, b.B))
            for nm, (x0, x1) in (("out", (-t, -t + b.B)), ("in", (t - b.B, t)))]


def ankle_pin() -> Body:
    """M3 screw (robot.yaml structure.ankle.pin) through lever, fork arms and the two bearings, nylock nut on the inner side (foot frame)."""
    a1 = servo_bands()["arm"][1]
    F = S.foot
    p, n = S.ankle.pin, S.ankle.nut
    x_in = F.fork_inner + F.fork_thickness
    shape = bolt_x((0, 0), p.d, (-a1, x_in), tuple(p.head), -1, (n.D, n.h))
    return _steel("ankle_pin", shape, p.mass + n.mass, f"{p.name} + {n.name}")


def ankle_shims() -> list[Body]:
    """Two shims on the MR63 inner rings, in the gaps between the shank tongue faces and the fork arms (foot frame):
    the pin clamps fork + shims + inner rings, the tongue turns on the outer rings."""
    sh = S.ankle.shim
    t = S.shank.tongue_half_width
    return [_steel(f"ankle_shim_{nm}", ring_x((0, 0), sh.D, sh.d, x0, x1), sh.mass, sh.name)
            for nm, (x0, x1) in (("out", (-t - sh.t, -t)), ("in", (t, t + sh.t)))]


def linkage_hardware(q_deg: float = 0.0) -> list[Body]:
    """MR52ZZ in both rod ends, the two M2x6 screws (crank pin, lever pin) into the crank / lever inserts and a shim
    on each side of each bearing's inner ring, posed like the rod (shank frame)."""
    k = S.linkage
    a0, a1 = servo_bands()["arm"]
    zs = S.shank.ankle_servo_shaft_z
    za = -P.geometry.shank
    x1 = -a1 - k.rod_gap
    x0 = x1 - k.rod_thickness
    off = Pos(0, k.crank_length * math.cos(math.radians(q_deg)), k.crank_length * math.sin(math.radians(q_deg)))
    out = []
    for nm, zc in (("crank", zs), ("lever", za)):
        out.append(_steel(f"rod_bearing_{nm}", off * ring_x((0, zc), k.bearing.D, k.bearing.d, x0, x1),
                          k.bearing.mass, k.bearing.name, press=(k.bearing.D, k.bearing.B)))
        xh = x0 - k.shim.t                                          # under-head face
        out.append(_steel(f"pin_{nm}", off * bolt_x((0, zc), k.pin.d, (xh, xh + k.pin.length), tuple(k.pin.head), -1),
                          k.pin.mass, k.pin.name))
        for side, (s0, s1) in (("head", (xh, x0)), ("gap", (x1, x1 + k.shim.t))):
            out.append(_steel(f"rod_shim_{nm}_{side}", off * ring_x((0, zc), k.shim.D, k.shim.d, s0, s1),
                              k.shim.mass, k.shim.name))
    return out


def wheel_bearings(variant: str | None = None, axle_y: float | None = None, prefix: str = "") -> list[Body]:
    """HF0306 one-way clutch at one end of the wheel block and one MR63ZZ at the other (cad/v7; cad/v4: clutch in a
    closed centre cavity, two bearings) on an axle (foot frame); one set per axle (`prefix` 'rear_' for the rear one)."""
    from params import foot_cfg, foot_xo
    ws = S.wheel_set
    w = foot_cfg(variant).wheel
    c = (w.axle_y if axle_y is None else axle_y, -P.geometry.ankle_height + w.diameter / 2)
    hb = S.foot.heel_block.half_width
    xo = foot_xo(variant)                                       # cad/v8: blocks shifted outboard
    cl, br = ws.clutch, ws.bearing
    sc = -1 if ws.clutch_end == "out" else 1                    # cad/v7: clutch at one block end, bearing at the other
    xc0, xc1 = sorted((sc * hb, sc * (hb - cl.B)))
    xb0, xb1 = sorted((-sc * hb, -sc * (hb - br.B)))
    return [_steel(f"{prefix}wheel_clutch", ring_x(c, cl.D, cl.d, xc0 + xo, xc1 + xo), cl.mass,
                   f"{cl.name} one-way needle clutch, pressed in from the {ws.clutch_end}er block end", press=(cl.D, cl.B)),
            _steel(f"{prefix}wheel_bearing", ring_x(c, br.D, br.d, xb0 + xo, xb1 + xo), br.mass, br.name, press=(br.D, br.B))]
