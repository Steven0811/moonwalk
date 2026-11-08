"""Foot, toe pad, heel skid, wheel set — left leg, foot frame (origin on the ankle axis; ground at
z = -ankle_height with the foot flat).

v2: every dimension of the foot comes from params.foot_cfg(variant) (v1 variants: geometry.foot; v2 wheeled
forefoot feet fw4 / fw9 / fw14: geometry.foot.concepts). Wheel feet carry the bearing / clutch block centred on the
axle (structure.foot.wheel_block), wherever the axle is; a foot whose heel touches (heel_clearance 0) gets a
PTFE-taped heel skid (structure.foot.heel_skid) under the heel, the body itself stays clear of the ground.

Contact geometry (pad recess, pivots, switch-over angle) comes from cad/analysis/kinematics.foot_geom, the
same derivation phase 1 used.
"""
from __future__ import annotations

import math

from build123d import Pos, Rot

from params import P, axles, foot_cfg, foot_geom, servo_bands
from parts.common import Body, box, carve_joint, circle, cyl_x, lumped, poly, prism, rect, ring_x, strip

S = P.structure
PR = P["print"]
F = S.foot


def pad_polygon(fg):
    """Toe pad cross-section (y, z): the wedge face from the rear edge to the tip, thickness normal to it."""
    t = foot_cfg(fg.variant).toe_pad.thickness
    a = fg.face
    n = (-math.sin(a), math.cos(a))
    r, tip = tuple(fg.pad_rear), tuple(fg.pad_tip)
    return [r, tip, (tip[0] + t * n[0], tip[1] + t * n[1]), (r[0] + t * n[0], r[1] + t * n[1])]


def underside(fg, y: float) -> float:
    """Lowest allowed z of the foot body (wheel variant) at y between the axle and the pad: above the flat
    ground and above the ground line of the switch posture, plus clearance. v4 (two axles): the sole plate is flat,
    `sole_clear` above the ground (parallel to the floor), and rises only ahead of the front axle where the switch
    posture's ground line needs it."""
    ground = -fg.h
    sw_line = fg.pad_rear[1] + (y - fg.pad_rear[0]) * math.tan(fg.switch)
    if fg.slider == "wheel2":
        return max(ground + fg.sole_clear, sw_line + F.underside_clearance)
    return max(ground, sw_line) + F.underside_clearance


def wheel_block_y(fg, axle_y: float | None = None) -> tuple[float, float]:
    """Fore-aft extent of the bearing / clutch block around an axle (default: the front one)."""
    hl = F.wheel_block.half_length
    y = fg.wheel_y if axle_y is None else axle_y
    return max(-fg.heel, y - hl), min(y + hl, fg.pad_rear[0])


def heel_skid_on(fg) -> bool:
    return fg.slider == "wheel" and fg.heel_clear <= 1e-9


def foot(variant: str | None = None) -> Body:
    fg = foot_geom(variant)
    FC = foot_cfg(variant)
    v = fg.variant
    b = servo_bands()
    a0, a1 = b["arm"]
    hw = FC.width / 2
    h = fg.h
    pt = F.plate_thickness
    fi, ft = F.fork_inner, F.fork_thickness
    pad = pad_polygon(fg)
    seat_t = F.pad_seat_thickness
    wheel = fg.slider in ("wheel", "wheel2")
    skid_top = -h + fg.heel_clear + F.heel_skid.thickness

    def zbot(y):
        """Underside of the sole plate (wheel feet): clear of the ground flat and in the switch posture; over
        the heel skid it sits on the skid."""
        z = underside(fg, y)
        if heel_skid_on(fg) and y <= -fg.heel + F.heel_skid.length + 1e-9:
            z = max(z, skid_top)
        return z

    # ---- sole plate (side view), extruded over the full width
    if wheel:
        w = FC.wheel
        blocks = [wheel_block_y(fg, ay) for _k, ay in axles(variant)]
        ys = sorted({-fg.heel, -fg.heel + F.heel_skid.length, fg.pad_rear[0]} | {y for bb in blocks for y in bb}
                    | {-fg.heel + (fg.pad_rear[0] + fg.heel) * i / 16 for i in range(17)})
        ys = [y for y in ys if -fg.heel <= y <= fg.pad_rear[0]]
        bottom = [(y, zbot(y)) for y in ys]
        prof = poly(*bottom, *[(y, z + pt) for y, z in reversed(bottom)])
        # bearing / clutch block around each axle (carries the friction-pad tabs over the wheels)
        blk_top = -h + w.diameter + 0.8 + F.friction_pad_tab.thickness
        for b0, b1 in blocks:
            yb = [b0 + (b1 - b0) * i / 6 for i in range(7)]
            prof = prof + poly(*[(y, zbot(y)) for y in yb], (b1, blk_top), (b0, blk_top))
        body = prism(prof, -hw, hw)
        # the block is narrower than the foot: the wheels run outside it
        hb = F.heel_block
        for b0, b1 in blocks:
            for s in (-1, 1):
                x0, x1 = sorted((s * hb.half_width, s * (hw + 1)))
                body = body - box(x0, x1, b0 - 1, b1 + 0.49, -h - 1, -h + w.diameter + 1.0)
    else:
        sole_front = fg.sole_front
        bottom = [(-fg.heel, -h), (sole_front, -h)]
        # recessed underside between the sole front edge and the pad (rises to the pad rear edge + clearance)
        prof = poly((-fg.heel, -h), (sole_front, -h), (fg.pad_rear[0], fg.pad_rear[1] + F.underside_clearance),
                    (fg.pad_rear[0], fg.pad_rear[1] + F.underside_clearance + pt), (sole_front, -h + pt),
                    (-fg.heel, -h + pt))
        body = prism(prof, -hw, hw)
    # ---- pad seat: plate above the toe pad, joined to the sole plate
    (ry, rz), (ty, tz), (ty2, tz2), (ry2, rz2) = pad
    n = (-math.sin(fg.face), math.cos(fg.face))
    seat = poly((ry2, rz2), (ty2, tz2), (ty2 + seat_t * n[0], tz2 + seat_t * n[1]),
                (ry2 + seat_t * n[0] - 3.0, rz2 + seat_t * n[1]), (ry2 - 3.0, rz2 - 0.5))
    body = body + prism(seat, -hw, hw)
    z_top_front = max(rz2 + seat_t * n[1], tz2 + seat_t * n[1])
    # ---- fork arms around the shank tongue, outer one thickened into the lever spacer + lever
    hub_r = F.hub_radius
    y_top = lambda y: (zbot(y) + pt) if wheel else (-h + pt)
    z_plate = min(y_top(-hub_r), y_top(hub_r))
    arm_prof = circle((0, 0), hub_r) + rect(-hub_r, hub_r, z_plate - 0.5, 0)
    body = body + prism(arm_prof, fi, fi + ft)
    body = body + prism(arm_prof, -a0, -fi)                       # outer fork arm + spacer up to the arm band
    k = S.linkage
    lever = circle((0, 0), hub_r) + circle((k.crank_length, 0), k.lobe_radius) + \
        rect(0, k.crank_length, -k.lobe_radius, k.lobe_radius)
    body = body + prism(lever + arm_prof, -a1, -a0)
    body = body - cyl_x((k.crank_length, 0), PR.insert_m2_hole / 2, -a1 - 1, -a0 + 1)
    # ankle pin hole
    body = body - cyl_x((0, 0), S.ankle.pin.d / 2 + PR.shaft_clear, -a1 - 1, fi + ft + 1)
    # ---- ankle hard stops: blocks between the fork arms, cut by the shank keel sweep
    lo, hi = P.joints.ankle_pitch.range
    xb = fi - 0.4
    blk = box(-xb, xb, -16.0, 16.0, z_plate - 0.5, F.stop_top)
    blk = carve_joint(blk, (0, 0), S.shank.keel.half_width, S.shank.keel.length, -hi, -lo, [(-xb - 1, xb + 1)])
    blk = blk - cyl_x((0, 0), S.shank.tongue_radius + S.hub_clearance, -xb - 1, xb + 1)
    body = body + blk
    if wheel:
        # the wheel block may sit under the ankle (axle close to it): clear the shank keel sweep there too, with
        # the same sweep as the stop blocks, so the keel still stops on the stop faces at the joint limits
        body = carve_joint(body, (0, 0), S.shank.keel.half_width, S.shank.keel.length, -hi, -lo, [(-xb - 1, xb + 1)])
    # ---- wheel feet: axle bore, clutch and bearing seats, friction-pad tabs over the wheels
    if wheel:
        w = FC.wheel
        ws = S.wheel_set
        hb = F.heel_block
        tab = F.friction_pad_tab
        z0 = -h + w.diameter + 0.8
        for _k, ay in axles(variant):
            c = (ay, -h + w.diameter / 2)
            body = body - cyl_x(c, ws.clutch.d / 2 + PR.shaft_clear, -hw - 1, hw + 1)
            body = body - cyl_x(c, ws.clutch.D / 2 + PR.bearing_press / 2, -ws.clutch.B / 2, ws.clutch.B / 2)
            for s in (-1, 1):
                x0, x1 = sorted((s * hb.half_width, s * (hb.half_width - ws.bearing.B)))
                body = body - cyl_x(c, ws.bearing.D / 2 + PR.bearing_press / 2, x0 - 0.01, x1)
            for s in (-1, 1):
                x0, x1 = sorted((s * (hb.half_width - 2), s * hw))
                t_ = box(x0, x1, ay - 3, ay + 3, z0, z0 + tab.thickness)
                t_ = t_ - Pos(s * (hw - w.width / 2), ay, z0 + 1) * _cyl_z(tab.hole / 2, 4)
                body = body + t_
    # the pad (with its locating nubs) is glued into the seat: subtract it so the seat fits exactly
    body = body - toe_pad(variant).shape
    return Body(f"foot", body, "petg_structural", printed=True, print_rot=(0, 90, 0),
                note=f"{v} variant; print on its side (X vertical)")


def heel_skid(variant: str | None = None) -> Body | None:
    """PTFE-taped skid under the heel of a wheel foot whose heel touches (slides with the foot)."""
    fg = foot_geom(variant)
    if not heel_skid_on(fg):
        return None
    hw = foot_cfg(variant).width / 2
    k = F.heel_skid
    z0 = -fg.h + fg.heel_clear
    sh = box(-hw + 1.0, hw - 1.0, -fg.heel, -fg.heel + k.length, z0, z0 + k.thickness)
    return Body("heel_skid", sh, "petg_structural", printed=True, print_rot=(0, 0, 0),
                note="screwed / glued under the heel; PTFE tape on its bottom face")


def _cyl_z(r, hgt):
    from build123d import Cylinder
    return Cylinder(r, hgt)


def toe_pad(variant: str | None = None) -> Body:
    """TPU wedge pad (same part for both variants; only its seat height differs)."""
    fg = foot_geom(variant)
    FC = foot_cfg(variant)
    hw = FC.width / 2
    sh = prism(poly(*pad_polygon(fg)), -hw, hw)
    n = (-math.sin(fg.face), math.cos(fg.face))
    (ry, rz), (ty, tz) = fg.pad_rear, fg.pad_tip
    nub = S.foot.pad_nub
    t = FC.toe_pad.thickness
    for s in (-1, 1):
        cy, cz = (ry + ty) / 2 + n[0] * (t + nub.h / 2), (rz + tz) / 2 + n[1] * (t + nub.h / 2)
        sh = sh + Pos(s * hw / 2, cy, cz) * Rot(-math.degrees(fg.face), 0, 0) * _cyl_z(nub.d / 2, nub.h)
    return Body("toe_pad", sh, "tpu_85a", printed=True, print_rot=(-math.degrees(fg.face) + 180, 0, 0),
                note="print face down")


def wheel_set(variant: str | None = None) -> list[Body]:
    """L_wheel link bodies (wheel frame: origin on the axle): two PETG hubs with NBR O-ring tyres, fixed to a 3 mm
    steel axle by a grub screw each, and a shim between each hub and its bearing's inner ring (2026-11-05: the TPU
    press-fit wheels could slip on the axle and had no axial location)."""
    FC = foot_cfg(variant)
    w = FC.wheel
    ws = S.wheel_set
    hb = F.heel_block.half_width
    h, ty, sh = ws.hub, ws.tyre, ws.shim
    rg = h.groove_d / 2
    out = []
    for s, nm in ((-1, "out"), (1, "in")):
        xa, xb = s * (hb + ws.tyre_gap), s * (FC.width / 2)            # hub inner / outer face
        x0, x1 = sorted((xa, xb))
        xm = (x0 + x1) / 2
        g0, g1 = xm - h.groove_w / 2, xm + h.groove_w / 2
        hub = (cyl_x((0, 0), h.flange_d / 2, x0, g0) + cyl_x((0, 0), rg, g0, g1) + cyl_x((0, 0), h.flange_d / 2, g1, x1)
               - cyl_x((0, 0), w.axle_diameter / 2, x0 - 1, x1 + 1))
        hub = hub - Pos(xm, 0, rg / 2 + 0.5) * _cyl_z(PR.screw_m2_tap / 2, rg)   # grub-screw hole (radial, +z)
        out.append(Body(f"wheel_{nm}", hub, "petg_structural", printed=True, print_rot=(0, 90, 0),
                        note="PETG hub; M2 grub screw onto the axle, O-ring tyre in the groove"))
        # O-ring on the groove: torus approximated by a ring of the cord's width (contact at r = groove + cord)
        tyre = cyl_x((0, 0), rg + ty.cs, xm - ty.cs / 2, xm + ty.cs / 2) - cyl_x((0, 0), rg, xm - 2, xm + 2)
        out.append(Body(f"wheel_tyre_{nm}", tyre, "purchased", mass=ty.mass, mirror="rotate", note=ty.name))
        xs0, xs1 = sorted((s * hb, xa))
        out.append(Body(f"axle_shim_{nm}", ring_x((0, 0), sh.D, sh.d, xs0, xs1), "purchased", mass=sh.mass,
                        mirror="rotate", note=f"{sh.name} on the MR63 inner ring"))
        out.append(lumped(f"wheel_grub_{nm}", ws.grub.mass, (xm, 0, rg - 1.0), note=ws.grub.name))
    out.append(Body("axle", cyl_x((0, 0), w.axle_diameter / 2, -ws.axle_length / 2, ws.axle_length / 2), "purchased",
                    mass=ws.axle_mass, mirror="rotate", note=f"Ø3 x {ws.axle_length:g} hardened steel pin"))
    return out


def foot_hardware(variant: str | None = None) -> list[Body]:
    fg = foot_geom(variant)
    f = S.fasteners
    from parts import hardware
    out = [hardware.ankle_pin(), *hardware.ankle_shims(),
           lumped("lever_insert", f.m2_insert, (-15, S.linkage.crank_length, 0))]
    if fg.slider in ("wheel", "wheel2"):
        for k, ay in axles(variant):
            out += hardware.wheel_bearings(variant, ay, "" if k == "wheel" else "rear_")
        if heel_skid_on(fg):
            out.append(lumped("heel_skid_ptfe", 0.2, (0, -fg.heel + F.heel_skid.length / 2, -fg.h + 1.0),
                              note="PTFE tape on the heel skid"))
    else:
        out.append(lumped("ptfe_tape", 1.0, (0, (-fg.heel + fg.sole_front) / 2, -fg.h + 0.5), note="PTFE tape on the sole"))
    return out
