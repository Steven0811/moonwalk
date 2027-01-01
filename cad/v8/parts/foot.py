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

from params import P, axles, foot_cfg, foot_geom, foot_xo, servo_bands
from parts.common import Body, box, carve_joint, circle, cyl_x, lumped, poly, prism, rect, ring_x, strip
from parts.common import hr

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
    # cad/v8: no clip at the heel end: the rear axle sits at the heel (axle_y2 = -heel), so its block reaches hl behind
    # the sole plate (cad/v7: max(-heel, y - hl), which only trimmed r1's rear block by 1 mm)
    return y - hl, min(y + hl, fg.pad_rear[0])


def heel_skid_on(fg) -> bool:
    return fg.slider == "wheel" and fg.heel_clear <= 1e-9


def foot(variant: str | None = None) -> Body:
    fg = foot_geom(variant)
    FC = foot_cfg(variant)
    v = fg.variant
    b = servo_bands()
    a0, a1 = b["arm"]
    hw = FC.width / 2
    xo = foot_xo(variant)          # cad/v8: sole, blocks, pad seat, wedge and wheels outboard; fork / lever / stops not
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
        body = prism(prof, -hw + xo, hw + xo)
        # the block is narrower than the foot: the wheels run outside it
        hb = F.heel_block
        rw = w.diameter / 2 + 1.0         # cad/v8: the Ø20 wheel is longer than the block (half length 8): clear the
        for (b0, b1), (_k, ay) in zip(blocks, axles(variant)):   # wheel's own run (axle ± r + 1) as well
            for s in (-1, 1):
                x0, x1 = sorted((s * hb.half_width + xo, s * (hw + 1) + xo))
                body = body - box(x0, x1, min(b0 - 1, ay - rw), max(b1 + 0.49, ay + rw), -h - 1, -h + w.diameter + 1.0)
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
    body = body + prism(seat, -hw + xo, hw + xo)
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
    body = body - cyl_x((k.crank_length, 0), hr(PR.insert_m2_hole / 2), -a1 - 1, -a0 + 1)
    # ankle pin hole
    body = body - cyl_x((0, 0), hr(S.ankle.pin.d / 2 + PR.shaft_clear), -a1 - 1, fi + ft + 1)
    # ---- ankle hard stops: blocks between the fork arms, cut by the shank keel sweep
    lo, hi = P.joints.ankle_pitch.range
    xb = fi - 0.4
    blk = box(-xb, xb, -16.0, 16.0, z_plate - 0.5, F.stop_top)
    blk = carve_joint(blk, (0, 0), S.shank.keel.half_width, S.shank.keel.length, -hi, -lo, [(-xb - 1, xb + 1)])
    blk = blk - cyl_x((0, 0), hr(S.shank.tongue_radius + S.hub_clearance), -xb - 1, xb + 1)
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
            body = body - cyl_x(c, hr(ws.clutch.d / 2 + PR.shaft_clear), -hw - 1 + xo, hw + 1 + xo)
            # cad/v7: clutch seat open at one end (pressed in from outside), bearing seat at the other end
            sc = -1 if ws.clutch_end == "out" else 1
            x0, x1 = sorted((sc * (hb.half_width + 0.01), sc * (hb.half_width - ws.clutch.B)))
            body = body - cyl_x(c, hr(ws.clutch.D / 2 + PR.bearing_press / 2), x0 + xo, x1 + xo)
            x0, x1 = sorted((-sc * (hb.half_width + 0.01), -sc * (hb.half_width - ws.bearing.B)))
            body = body - cyl_x(c, hr(ws.bearing.D / 2 + PR.bearing_press / 2), x0 + xo, x1 + xo)
            for s in (-1, 1):
                x0, x1 = sorted((s * (hb.half_width - 2) + xo, s * hw + xo))
                t_ = box(x0, x1, ay - 3, ay + 3, z0, z0 + tab.thickness)
                t_ = t_ - Pos(s * (hw - w.width / 2) + xo, ay, z0 + 1) * _cyl_z(hr(tab.hole / 2), 4)
                body = body + t_
    # cad/v7: the toe wedge is part of the PETG foot (only PETG available); its face sits one anti-slip layer above the
    # pad face, the layer (toe_pad) is stuck on it
    g = F.toe_grip.thickness
    (ry, rz), (ty, tz), (ty2, tz2), (ry2, rz2) = pad_polygon(fg)
    nn = (-math.sin(fg.face), math.cos(fg.face))
    wedge = poly((ry + g * nn[0], rz + g * nn[1]), (ty + g * nn[0], tz + g * nn[1]), (ty2, tz2), (ry2, rz2))
    body = body + prism(wedge, -hw + xo, hw + xo) - toe_pad(variant).shape   # keep the layer's space clear of PETG
    if wheel:
        # cad/v8: the Ø20 front wheel reaches under the pad seat (9.6 mm from the axle): clear a cylinder of r + 1 around
        # each axle in the two wheel strips (outside the blocks), after every addition
        w = FC.wheel
        for _k, ay in axles(variant):
            for s_ in (-1, 1):
                x0, x1 = sorted((s_ * F.heel_block.half_width + xo, s_ * (hw + 1) + xo))
                body = body - cyl_x((ay, -h + w.diameter / 2), w.diameter / 2 + 1.0, x0, x1)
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
    """cad/v7: the anti-slip layer stuck on the PETG toe wedge of the foot (the contact surface of the support foot);
    same face as cad/v4's TPU pad, `structure.foot.toe_grip.thickness` thick (cad/v4: a separate 3 mm TPU pad)."""
    fg = foot_geom(variant)
    FC = foot_cfg(variant)
    hw = FC.width / 2
    g = F.toe_grip
    (ry, rz), (ty, tz), _, _ = pad_polygon(fg)
    n = (-math.sin(fg.face), math.cos(fg.face))
    xo = foot_xo(variant)
    sh = prism(poly((ry, rz), (ty, tz), (ty + g.thickness * n[0], tz + g.thickness * n[1]),
                    (ry + g.thickness * n[0], rz + g.thickness * n[1])), -hw + xo, hw + xo)
    return Body("toe_pad", sh, "purchased", mass=g.density * sh.volume / 1000.0, mirror="rotate",
                note=g.name + ", stuck on the toe face")


def wheel_set(variant: str | None = None) -> list[Body]:
    """L_wheel link bodies (wheel frame: origin on the axle): two one-piece PETG wheels glued to a 3 mm steel axle and a
    shim between each wheel and the block end (bearing inner ring on one end, clutch face on the other).
    cad/v7 (user 2026-11-14): replaces the PETG hub + NBR O-ring + M2 grub screw of cad/v4."""
    FC = foot_cfg(variant)
    w = FC.wheel
    ws = S.wheel_set
    hb = F.heel_block.half_width
    sh = ws.shim
    out = []
    for s, nm in ((-1, "out"), (1, "in")):
        xa, xb = s * (hb + ws.tyre_gap), s * (FC.width / 2)            # wheel inner / outer face
        x0, x1 = sorted((xa, xb))
        whl = cyl_x((0, 0), w.diameter / 2, x0, x1) - cyl_x((0, 0), hr(w.axle_diameter / 2 + ws.wheel.glue_clear), x0 - 1, x1 + 1)
        out.append(Body(f"wheel_{nm}", whl, "petg_structural", printed=True, print_rot=(0, 90, 0),
                        note="one-piece PETG wheel, pressed + glued on the axle (bore Ø2.9, user 2026-12-08)"))
        xs0, xs1 = sorted((s * hb, xa))
        out.append(Body(f"axle_shim_{nm}", ring_x((0, 0), sh.D, sh.d, xs0, xs1), "purchased", mass=sh.mass,
                        mirror="rotate", note=f"{sh.name} between the wheel and the block end"))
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
