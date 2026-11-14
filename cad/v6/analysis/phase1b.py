"""v4 phase 1, step B for the five robots r1 … r5 -> out/phase1b_report.md, out/analysis/phase1.json

    conda run -n cad python cad/v4/analysis/phase1b.py

Per robot (robot.yaml concepts.<r> + variant_overrides.<r>; gait.yaml half_cycle.<r>), with the criteria of
analysis/design.py:
  1. fast gait (2.0 s, step 40 mm): hip height (1 mm grid), planned CoM / ZMP path, ZMP margins, body lean, knee,
     torques
  2. electronics mass x 0.5 / 1.0 / 1.5 and the battery's fore-aft position -> allowed battery region (ZMP margin
     >= 10 mm and every pose reachable at the selected hip height, CoM path re-planned for each case)
  3. standing pose (train/ reset pose, must be STATIC): feet side by side, flat (front + rear wheels on the ground,
     the whole sole parallel) or switch, whichever has the larger margin; knees 25°, CoM centred fore-aft
  4. pelvis keyframes (gait.yaml half_cycle pelvis_y) sampled from the planned pelvis path, for views and train/
Writes phase1.json in the format checks.py reads (battery_region, standing pose, mass) plus the planned path.
"""
from __future__ import annotations

import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from design import LEAN_MAX_DEG, TAU_RATED, evaluate                                 # noqa: E402
from dynamic import MARGIN_MIN                                                       # noqa: E402
from gait import GaitModel                                                           # noqa: E402
from kinematics import D2R, contacts, foot_pose                                      # noqa: E402
from model import VDIR, apply_variant, load                                          # noqa: E402
from statics import LegState, _ray_extent, com, convex_hull, link_points, margins     # noqa: E402

OUT = VDIR / "out"
FIG = OUT / "analysis"
VARS = ("r1",)                     # cad/v6: r1 only (user 2026-11-13)
STAND_KNEE = 25.0
DYS = tuple(np.arange(-60.0, 60.01, 10.0))
FACTORS = (20.0, 60.0, 100.0)      # cad/v6: battery mass (g) = robot.yaml battery.mass_range ends + centre (v4: electronics mass factors 0.5 / 1 / 1.5)
H_FINE = tuple(np.arange(146.0, 186.1, 1.0))


def setup(var, elec_factor=1.0, battery_dy=0.0, battery_g=None):
    robot, gait = load()
    robot = apply_variant(robot, var)
    if battery_g is not None:                            # cad/v6: the battery mass itself (pack not chosen yet)
        robot["electronics"]["battery"]["mass"] = battery_g
    return robot, gait, GaitModel(robot, gait, var, elec_factor, battery_dy)


def standing(var, battery_g=None):
    _r, _g, gm = setup(var, battery_g=battery_g)
    L1, L2 = gm.leg.L1, gm.leg.L2
    best = None
    for state, th in (("flat", 0.0), ("switch", gm.fg.switch)):
        an, p = foot_pose(gm.fg, 0.0, th)
        d = np.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * np.cos(STAND_KNEE * D2R))
        py = 0.0
        for _ in range(10):
            Hs = an[1] + np.sqrt(d * d - (an[0] - py) ** 2)
            qh, qk = gm.leg.ik(an[0] - py, an[1] - Hs)
            qa = p - (qh - qk)
            ls = [LegState(x, np.array([py, Hs]), qh, qk, qa, an, p, contacts(gm.fg, x, an, p)[0])
                  for x in (-gm.w / 2, gm.w / 2)]
            c = com(link_points(gm.mm, ls, L1, np.array([py, Hs])))
            hull = convex_hull(np.array([[q[0], q[1]] for lg in ls for q in lg.contacts]))
            ext = _ray_extent(hull, c[:2], 1)
            py += 0.5 * (ext[0] + ext[1]) - c[1]
        mg = margins(hull, c[:2])
        lo, hi = gm.ranges["ankle"]
        in_range = bool(lo <= qa <= hi and gm.ranges["knee"][0] <= qk and gm.ranges["hip"][0] <= qh <= gm.ranges["hip"][1])
        r = dict(mass=gm.mm.total, standing_H=float(Hs), standing_pelvis_y=float(py), standing_com_z=float(c[2]),
                 standing_q={"hip_pitch": float(qh / D2R), "knee_pitch": float(qk / D2R), "ankle_pitch": float(qa / D2R)},
                 standing_margin={k: float(v) for k, v in mg.items()}, foot_state=state, standing_in_range=in_range)
        if best is None or (in_range, min(mg["fore_aft"], mg["lateral"])) > \
                (best["standing_in_range"], min(best["standing_margin"]["fore_aft"], best["standing_margin"]["lateral"])):
            best = r
    return best


def _plan(var):
    robot, gait, _gm = setup(var)
    return evaluate(robot, gait, var, True, H_FINE)


def _battery(args):
    var, H, f, dy = args
    robot, gait, _gm = setup(var, battery_g=f)
    r = evaluate(robot, gait, var, False, (H,), 1.0, dy)
    if "zmp_fa" not in r or not r["feasible"]:
        return var, f, dy, -1e3
    return var, f, dy, min(r["m_star"], r["zmp_lat"])   # cad/v6: m* (the plan itself is capped at M_SMOOTH)


def main():
    t0 = time.time()
    with Pool(len(VARS)) as P:
        sel = dict(zip(VARS, P.map(_plan, VARS)))
    jobs = [(v, sel[v]["H"], f, dy) for v in VARS for f in FACTORS for dy in DYS if "H" in sel[v]]
    with Pool(min(24, os.cpu_count() or 4)) as P:
        bat = P.map(_battery, jobs)
    ph1, L = {}, []
    w = L.append
    w("# cad/v6 phase 1B — r1 (cad/v4 r1 with the v6 battery tray; flat whole-sole wheel feet)\n")
    w(f"Generated by `analysis/phase1b.py` on {time.strftime('%Y-%m-%d %H:%M')}. Do not edit by hand.\n")
    w("Fast gait 2.0 s, step 40 mm, O4n timing; planned CoM path (LIPM) as `analysis/design.py`; support foot on its "
      "toe pad, sliding foot flat on its front + rear wheels (sole plate parallel, 1.75 mm above the floor). Battery "
      "region: the battery centre moved along Y by Δy, battery mass 20 / 60 / 100 g (cad/v6), CoM path re-planned at the "
      "selected hip height; allowed where the ZMP margin stays ≥ 10 mm with every pose reachable. Standing: static, "
      "feet side by side (flat or switch, the larger margin), knees 25°.\n")
    rows = {}
    for v in VARS:
        r = sel[v]
        m = {(f, dy): mm for vv, f, dy, mm in bat if vv == v}
        reg = None
        if m:
            ok = np.array([all(m[(f, dy)] >= MARGIN_MIN - 1e-6 for f in FACTORS) for dy in DYS])
            i0 = list(DYS).index(0.0)
            if ok[i0]:
                a = b = i0
                while a - 1 >= 0 and ok[a - 1]:
                    a -= 1
                while b + 1 < len(DYS) and ok[b + 1]:
                    b += 1
                reg = (float(DYS[a]), float(DYS[b]))
        st = standing(v)
        rows[v] = dict(r=r, reg=reg, st=st, m=m)
        if "trace" not in r:
            continue
        _rb, gait, gm = setup(v)
        tr = r["trace"]
        Th = gait["fast"]["cycle_time"] / 2
        kf_py = [float(np.interp(k["t"] * Th, tr["t"], tr["py"])) for k in gm.kf[:-1]]
        ph1[v] = dict(st, H=r["H"], zmp_fa=r["zmp_fa"], zmp_lat=r["zmp_lat"], m_star=r["m_star"],
                      knee_back=r["knee_back"], tau_worst_p99=r.get("tau_worst_p99"), com_z_gait=r["com_z"],
                      lean_mean=r["lean_mean"], lean_deg=r["lean_deg"], lean_max=r["lean_max"],
                      battery_region=reg, step=gm.s, cycle_time=2 * Th, keyframe_pelvis_y=kf_py,
                      keyframes=[k["name"] for k in gm.kf[:-1]],
                      plan={k: tr[k] for k in ("t", "y", "p", "py", "lo", "hi", "amid")})
    w("## 1. Phase-1 criteria per robot\n")
    w("| | " + " | ".join(VARS) + " | Criterion |\n|---" + "|---" * (len(VARS) + 1) + "|")

    def row(label, f, crit=""):
        w(f"| {label} | " + " | ".join((f(rows[v]) if "H" in rows[v]["r"] else "—") for v in VARS) + f" | {crit} |")
    row("Hip height (fast gait)", lambda x: f"{x['r']['H']:.0f} mm")
    row("Reachable, joints in range", lambda x: "yes" if x["r"]["feasible"] else f"NO: {x['r']['why']}", "yes")
    row("Knee at the back of the slide", lambda x: f"{x['r']['knee_back']:.1f}°", "15–30°")
    row("Ankle range used", lambda x: f"{x['r']['q_min'][2]:.1f} … {x['r']['q_max'][2]:.1f}°")
    row("**ZMP margin fore-aft / lateral**", lambda x: f"**{x['r']['zmp_fa']:.1f} / {x['r']['zmp_lat']:.1f} mm** "
        f"({x['r']['zmp_fa_where']})", "≥ 10 mm")
    row("Max achievable ZMP margin m*", lambda x: f"{x['r']['m_star']:.1f} mm")
    row("**Body lean** (pelvis ahead of the ankles' midpoint) mean (max)",
        lambda x: f"**{x['r']['lean_mean']:+.1f} mm = {x['r']['lean_deg']:+.1f}°** ({x['r']['lean_max']:.1f} mm)",
        f"≤ {LEAN_MAX_DEG:.0f}°")
    row("Foot length / leg length", lambda x: f"{x['r']['foot_len']:.0f} mm / {x['r']['foot_ratio']:.2f}", "≤ 0.36")
    row("CoM speed CoV / peak acceleration", lambda x: f"{x['r']['v_cov']:.2f} / {x['r']['acc_max']:.2f} m/s²")
    row("τ p99 worst hip / knee / ankle", lambda x: " / ".join(f"{t:.3f}" for t in x["r"]["tau_worst_p99"]) + " N·m",
        f"≤ {TAU_RATED}")
    row("Battery region Δy (battery 20–100 g, m* ≥ 10 mm)", lambda x: f"[{x['reg'][0]:+.0f}, {x['reg'][1]:+.0f}] mm" if x["reg"] else "empty",
        "non-empty")
    row("Standing: feet / H / pelvis y", lambda x: f"{x['st']['foot_state']} / {x['st']['standing_H']:.1f} / "
        f"{x['st']['standing_pelvis_y']:+.1f} mm")
    row("Standing static margin fore-aft / lateral", lambda x: f"{x['st']['standing_margin']['fore_aft']:.1f} / "
        f"{x['st']['standing_margin']['lateral']:.1f} mm", "≥ 10 mm")
    row("Total mass (phase-1 estimate)", lambda x: f"{x['st']['mass']:.0f} g", "≤ 700 g")

    def passes(x):
        r = x["r"]
        return bool(r.get("ok") and r.get("torque_ok") and x["reg"] is not None and x["st"]["standing_in_range"]
                    and abs(r["lean_deg"]) <= LEAN_MAX_DEG
                    and min(x["st"]["standing_margin"]["fore_aft"], x["st"]["standing_margin"]["lateral"]) >= MARGIN_MIN)
    row("**Phase-1 pass**", lambda x: "**yes**" if passes(x) else "**no**")
    w("")
    w("## 2. Battery: max achievable ZMP margin m* [mm] (min with lateral) per Δy (rows) and battery mass (cad/v6: pack not chosen, 20-100 g)\n")
    w("| Δy | " + " | ".join(f"{v} {f:.0f} g" for v in VARS for f in FACTORS) + " |")
    w("|---|" + "---|" * (len(VARS) * len(FACTORS)))
    for dy in DYS:
        cells = []
        for v in VARS:
            for f in FACTORS:
                mm = rows[v]["m"].get((f, dy))
                cells.append("—" if mm is None else (f"{mm:.1f}" if mm > -100 else "✘"))
        w(f"| {dy:+.0f} | " + " | ".join(cells) + " |")
    w("\n(✘ = some pose unreachable. m* = the largest ZMP margin a CoM path can keep at the selected hip height; the plan keeps min(m*, M_SMOOTH 10.5 mm). Region: m* ≥ 10 mm at every mass.)\n")
    w("## 3. Standing (reset pose, static) per battery mass (cad/v6)\n")
    w("| | " + " | ".join(f"{f:.0f} g" for f in FACTORS) + " | Criterion |\n|---" + "|---" * (len(FACTORS) + 1) + "|")
    for v in VARS:
        sts = [standing(v, f) for f in FACTORS]
        w(f"| {v} margin fore-aft / lateral [mm] | " + " | ".join(
            f"{x['standing_margin']['fore_aft']:.1f} / {x['standing_margin']['lateral']:.1f}" for x in sts) + " | ≥ 10 |")
        w(f"| {v} CoM height [mm] | " + " | ".join(f"{x['standing_com_z']:.1f}" for x in sts) + " | — |")
        w(f"| {v} total mass [g] | " + " | ".join(f"{x['mass']:.1f}" for x in sts) + " | ≤ 700 |")
    w("")
    w(f"Runtime {time.time() - t0:.0f} s.\n")
    FIG.mkdir(parents=True, exist_ok=True)
    (FIG / "phase1.json").write_text(json.dumps(ph1, indent=1, default=float))
    (OUT / "phase1b_report.md").write_text("\n".join(L))
    print("\n".join(L))
    for v in ph1:
        print(v, "H", ph1[v]["H"], "keyframe pelvis_y", [round(x, 1) for x in ph1[v]["keyframe_pelvis_y"]],
              "standing", ph1[v]["foot_state"], round(ph1[v]["standing_H"], 1), round(ph1[v]["standing_pelvis_y"], 1))


if __name__ == "__main__":
    main()
