"""v2 phase 1, step A: compare the foot concepts (cad/CLAUDE.md "Foot design") -> out/concept_report.md.

    conda run -n cad python cad/v2/analysis/concepts.py

Concepts (geometry.foot.concepts in config/robot.yaml):
  fwheel  F: one-way wheels under the ball, gripping toe-pad wedge at the tip
  fpad    F: low-friction pad under the ball, toe-pad wedge at the tip
  sole    S: the whole flat sole slides (heel to the forefoot), toe-pad wedge at the tip
Same method as sizing_report.py (quasi-static 4-s gait, both halves, hip height for a 27° back-of-slide knee,
pelvis keyframes optimised for the worst static margin, worst-case torque split). For every concept a grid of
foot geometries is evaluated and the best one (passing first, then the largest worst margin) is reported with:
  - the phase-1 criteria (margins, torques, reachability, knee at the back of the slide)
  - where the flat foot slides: the sliding contact's fore-aft extent and its position along the foot
  - heel load: the smallest share of the body weight the sliding foot's heel / rear contacts must carry during
    the slide (LP over every statically admissible load split); 0 = it can slide on the forefoot alone
  - switch-over robustness: lever d from the first pivot to the pad rear edge, recess, switch-angle change for a
    0.3 mm print error, and the edge lift of a 1° lateral tilt compared with the recess
  - slider clearance when toe-raised (the slider must lift clear or it rolls the pivot away)
"""
from __future__ import annotations

import itertools
import os
import sys
import time

import numpy as np
from scipy.optimize import linprog

sys.path.insert(0, os.path.dirname(__file__))
from gait import GaitModel                                            # noqa: E402
from kinematics import D2R, foot_geom, foot_pose                      # noqa: E402
from model import VDIR, load, variant as make_variant                 # noqa: E402
from sizing_report import evaluate, figures                           # noqa: E402

OUT = VDIR / "out"
C = "robot.geometry.foot.concepts."
VARS = ("fwheel", "fpad", "sole")
NAME = {"fwheel": "F — wheels under the ball", "fpad": "F — PTFE pad under the ball", "sole": "S — whole flat sole"}
PRINT_ERR, TILT = 0.3, 1.0          # mm, deg
# Buildability of the switch-over (v2 design requirements, so the switch angle stays within 8–12° on the real
# robot): ≤ 1° change for a 0.3 mm print error, recess ≥ 2 x the edge lift of a 1° lateral tilt, and the slider
# ≥ 2 mm off the ground when toe-raised (otherwise it rolls / slides the pivot away).
DTHETA_MAX, RECESS_TILT_RATIO, SLIDER_CLEAR_MIN = 1.0, 2.0, 2.0


def grid(var):
    """Foot geometries evaluated for a concept (dotted overrides)."""
    toes, pads = (44.0, 50.0, 56.0, 62.0), (12.0, 18.0)
    out = []
    if var == "fwheel":
        for toe, pad, y, hc in itertools.product(toes, pads, (4.0, 9.0, 14.0, 19.0, 24.0), (0.0, 1.5)):
            out.append({C + "common.toe_length": toe, C + "common.toe_pad.length": pad, C + "fwheel.axle_y": y,
                        C + "common.heel_clearance": hc})
    elif var == "fpad":
        for toe, pad, f, hc in itertools.product(toes, pads, (14.0, 19.0, 24.0, 29.0, 34.0), (0.0, 1.5)):
            out.append({C + "common.toe_length": toe, C + "common.toe_pad.length": pad, C + "fpad.front": f,
                        C + "common.heel_clearance": hc})
    else:
        for toe, pad, f in itertools.product(toes, pads, (14.0, 19.0, 24.0, 29.0, 34.0)):
            out.append({C + "common.toe_length": toe, C + "common.toe_pad.length": pad, C + "sole.front": f})
    return out


def geom_ok(robot, var):
    """The slider must end ≥ 2 mm behind the pad's rear edge; a pad slider must have positive length."""
    fg = foot_geom(robot, var)
    front = fg.wheel_y + fg.wheel_r if fg.slider == "wheel" else fg.sole_front
    return front <= fg.toe - fg.pad_len - 2.0 and fg.slide_extent()[0] > -fg.heel - 1e-9


def heel_clear_label(ov, var):
    if var == "sole":
        return "on (sole)"
    return "touching" if ov.get(C + "common.heel_clearance", 1.5) == 0.0 else f"{ov.get(C + 'common.heel_clearance', 1.5):.1f} mm"


def geometry_metrics(robot, var):
    fg = foot_geom(robot, var)
    y0, y1 = fg.slide_extent()
    L = fg.toe + fg.heel
    piv = fg.pivot1
    d = float(np.hypot(fg.pad_rear[0] - piv[0], fg.pad_rear[1] - piv[1]))
    e = fg.pad_rear_recess
    an, p = foot_pose(fg, 0.0, fg.face)                    # toe-raised support state
    R = np.array([[np.cos(p), -np.sin(p)], [np.sin(p), np.cos(p)]])
    if fg.slider == "wheel":
        c = an + R @ np.array([fg.wheel_y, -fg.h + fg.wheel_r])
        clear = c[1] - fg.wheel_r
    else:
        clear = min((an + R @ np.array([y, -fg.h]))[1] for y in (fg.patch_rear, fg.sole_front))
    return dict(slide=(y0, y1), slide_pos=((0.5 * (y0 + y1) + fg.heel) / L), foot_len=L, lever=d, recess=e,
                dtheta=PRINT_ERR / d / D2R, tilt_lift=fg.width * np.tan(TILT * D2R), slider_clear_toe=clear)


def heel_load(robot, gait, var, H, pel):
    """Smallest heel-side load (share of body weight) the sliding foot must carry, worst sample of the slide.
    Heel side = the sliding foot's contacts behind its ankle axis. Also returns the sliding foot's load share
    in that split."""
    gm = GaitModel(robot, gait, var)
    gm.H = H
    worst, share = 0.0, 0.0
    for s in gm.sample(np.array(pel), 60):
        if not s.legs or not s.legs[1].sliding or not s.margin or s.margin["fore_aft"] < 0:
            continue
        cps = [(i, x, y) for i, lg in enumerate(s.legs) for (x, y, _k) in lg.contacts]
        n = len(cps)
        heel = np.array([1.0 if i == 1 and y < s.legs[1].ankle[0] - 1e-6 else 0.0 for i, x, y in cps])
        A_eq = np.vstack([np.ones(n), [x for _i, x, _y in cps], [y for _i, _x, y in cps]])
        b_eq = np.array([1.0, s.com[0], s.com[1]])
        r = linprog(heel, A_eq=A_eq, b_eq=b_eq, bounds=[(0, None)] * n, method="highs")
        if r.success and r.fun > worst:
            worst = float(r.fun)
            share = float(sum(w for w, (i, _x, _y) in zip(r.x, cps) if i == 1))
    return worst, share


def _eval(args):
    if len(args) == 3:                      # relaxation sweep: (overrides, var, knee target)
        ov, var, knee = args
        r = evaluate(ov, var, knee_target=knee)
        r["knee_target"] = knee
        return r
    ov, var = args
    robot, gait = load()
    robot, gait = make_variant(robot, gait, **ov)
    if not geom_ok(robot, var):
        return {"overrides": ov, "variant": var, "skip": True}
    r = evaluate(ov, var)
    r["geo"] = geometry_metrics(robot, var)
    if r.get("feasible") and r.get("fa", -1) > 0 and r.get("lat", -1) > 0:
        r["heel_load"], r["slide_share"] = heel_load(robot, gait, var, r["H"], r["pelvis"])
    g = r["geo"]
    r["buildable"] = bool(g["dtheta"] <= DTHETA_MAX and g["recess"] >= RECESS_TILT_RATIO * g["tilt_lift"]
                          and g["slider_clear_toe"] >= SLIDER_CLEAR_MIN)
    r["slide_centre"] = 0.5 * (g["slide"][0] + g["slide"][1])      # mm ahead of the ankle axis
    r["pass"] = bool(r.get("ok") and r["buildable"])
    return r


def margin_of(r):
    return min(r["fa"], r["lat"]) if "H" in r else -1e9


def score(r):
    """Selection: phase-1 criteria and buildability first, then the most forward sliding contact (the goal),
    then the larger worst margin."""
    if r.get("skip") or "H" not in r:
        return (-1, -1e9, -1e9)
    if r["pass"]:
        return (2, r["slide_centre"], margin_of(r))
    return (1 if r["ok"] else 0, margin_of(r) if r["feasible"] else -1e3 + margin_of(r), 0.0)


def main():
    t0 = time.time()
    from multiprocessing import Pool
    jobs = [(ov, var) for var in VARS for ov in [{}] + grid(var)]
    relax = [({C + "fwheel.axle_y": ay, "gait.step_length": st, "robot.joints.ankle_pitch.range": [-35.0, am],
               C + "common.toe_length": 62.0, C + "common.toe_pad.length": 18.0, C + "common.heel_clearance": hc},
              "fwheel", kn)
             for ay, st, am, hc, kn in itertools.product((9.0, 14.0, 19.0), (40.0, 32.0, 24.0), (30.0, 35.0),
                                                        (0.0, 1.5), (20.0, 27.0))]
    with Pool(os.cpu_count() or 4) as pool:
        res = pool.map(_eval, jobs)
        res_relax = pool.map(_eval, relax)
    by = {v: [r for (ov, var), r in zip(jobs, res) if var == v] for v in VARS}
    base = {v: by[v][0] for v in VARS}
    best = {v: max(by[v][1:], key=score) for v in VARS}

    robot0, gait0 = load()
    lines = []
    w = lines.append
    w("# cad/v2 phase 1 — foot concept comparison\n")
    w(f"Generated by `analysis/concepts.py` on {time.strftime('%Y-%m-%d %H:%M')}. Do not edit by hand.\n")
    w("Goal (user, 2026-10-25): the flat sliding foot slides mainly on its forefoot, as in a real moonwalk. "
      "Method as `sizing_report.py`: quasi-static 4-s gait (both halves, 60 samples per half), hip height for a "
      "27° knee at the back of the slide, pelvis keyframes optimised for the worst static margin, worst-case "
      f"torque split with slide friction μ = {robot0['friction']['slide_design_value']}. Leg, stance width "
      "(56 mm), foot width (44 mm), step (40 mm), toe-pad face angle (18°) and switch-over angle (10°) are v1's. "
      "Mass model: the v1 links with the estimated v2 feet (`mass_estimate.foot_*`).\n")
    w("Gait keyframes: F concepts use v1's wheel sequence (support foot toe → switch → flat, sliding foot flat → "
      "switch → toe), S uses v1's PTFE sequence (both flat during the weight transfer).\n")

    # ---------------------------------------------------------------- comparison at the best geometry
    w("## 1. Best geometry of each concept\n")
    w("Pass = the phase-1 criteria (reachable with joints in range and knee ≥ 5°, margins ≥ 10 mm, knee at the "
      "back of the slide 15–30°, worst-case static torque p99 ≤ 0.216 N·m) **and** a buildable switch-over "
      f"(≤ {DTHETA_MAX:.0f}° change for a {PRINT_ERR} mm print error, recess ≥ {RECESS_TILT_RATIO:.0f} × the edge lift of a "
      f"{TILT:.0f}° lateral tilt, slider ≥ {SLIDER_CLEAR_MIN:.0f} mm off the ground when toe-raised). "
      "Best = among the passing geometries, the one whose sliding contact is furthest forward (the goal), then "
      "the larger worst margin; if none passes, the largest worst margin. Grid: toe length {44, 50, 56, 62} mm × "
      "toe-pad length {12, 18} mm × slider position (5 values) × heel (touching / 1.5 mm clear, F only).\n")
    hdr = "| | " + " | ".join(f"**{v}** ({NAME[v]})" for v in VARS) + " | Criterion |"
    w(hdr)
    w("|---" * (len(VARS) + 2) + "|")

    def row(label, f, crit=""):
        cells = []
        for v in VARS:
            try:
                cells.append(f(best[v]))
            except Exception:
                cells.append("—")
        w(f"| {label} | " + " | ".join(cells) + f" | {crit} |")

    ov = lambda r, k, d=None: r["overrides"].get(C + k, d)
    row("Toe length / toe-pad length", lambda r: f"{ov(r, 'common.toe_length'):.0f} / {ov(r, 'common.toe_pad.length'):.0f} mm")
    row("Slider position", lambda r: (f"axle y = {ov(r, 'fwheel.axle_y'):+.0f} mm" if r["variant"] == "fwheel"
                                      else f"front edge y = {ov(r, r['variant'] + '.front'):+.0f} mm"))
    row("Heel (flat foot)", lambda r: heel_clear_label(r["overrides"], r["variant"]))
    row("Foot length (heel 26 mm)", lambda r: f"{r['geo']['foot_len']:.0f} mm")
    row("Sliding contact, fore-aft (foot frame, ankle = 0)",
        lambda r: (f"{r['geo']['slide'][0]:+.0f} mm (wheel line)" if r["variant"] == "fwheel"
                   else f"{r['geo']['slide'][0]:+.0f} … {r['geo']['slide'][1]:+.0f} mm")
        + (" + heel" if r["variant"] != "sole" and ov(r, "common.heel_clearance") == 0.0 else ""))
    row("Sliding contact centre along the foot (0 = heel, 1 = toe tip)", lambda r: f"{r['geo']['slide_pos']:.2f}", "→ forefoot")
    row("Heel-side load the sliding foot must carry (worst sample, LP)", lambda r: f"{100 * r['heel_load']:.0f} % of body weight", "0 = slides on the forefoot")
    row("Reachable, joints in range, knee ≥ 5°", lambda r: "yes" if r["feasible"] else f"NO: {r['why']}", "yes")
    row("Hip height", lambda r: f"{r['H']:.1f} mm")
    row("Knee at back of slide", lambda r: f"{r['knee_back']:.1f}°", "15–30°")
    row("Min fore-aft / lateral margin", lambda r: f"{r['fa']:.1f} / {r['lat']:.1f} mm", "≥ 10 mm")
    row("Static τ p99 worst-case hip / knee / ankle",
        lambda r: " / ".join(f"{x:.3f}" for x in r["tau_worst_p99"]) + " N·m", "≤ 0.216")
    row("Ankle range used", lambda r: f"{r['q_min'][2]:.1f} … {r['q_max'][2]:.1f}°", "−35 … 30")
    row("Pivot → pad-rear lever d / recess", lambda r: f"{r['geo']['lever']:.1f} / {r['geo']['recess']:.2f} mm")
    row(f"Switch-angle change for a {PRINT_ERR} mm print error", lambda r: f"±{r['geo']['dtheta']:.1f}°", "small")
    row(f"Edge lift of a {TILT:.0f}° lateral tilt vs recess", lambda r: f"{r['geo']['tilt_lift']:.2f} vs {r['geo']['recess']:.2f} mm")
    row("Slider height when toe-raised (18°)", lambda r: f"{r['geo']['slider_clear_toe']:.1f} mm", "> 0")
    row("Total mass (estimate)", lambda r: f"{r['mass']:.0f} g", "≤ 700 g")
    row("Phase-1 criteria / buildable switch-over", lambda r: f"{'yes' if r['ok'] else 'no'} / {'yes' if r['buildable'] else 'no'}")
    row("**Passes**", lambda r: "**yes**" if r["pass"] else "**no**")
    w("")
    w("Starting geometry (robot.yaml as committed): " + "; ".join(
        f"{v}: " + ("reachable" if base[v].get("feasible") else f"not reachable ({base[v].get('why')})")
        + f", margins {base[v].get('fa', float('nan')):.1f} / {base[v].get('lat', float('nan')):.1f} mm" for v in VARS) + ".\n")

    # ---------------------------------------------------------------- trade-off
    w("## 2. Trade-off: how far forward the sliding contact can go\n")
    w("For each concept and slider position, the best worst-margin over the other grid parameters, among "
      "geometries that pass (✔) and among all reachable ones. Slider position = mm ahead of the ankle axis "
      "(wheel axle, or the patch centre).\n")
    for v in VARS:
        rs = [r for r in by[v][1:] if not r.get("skip") and "H" in r]
        pos = sorted({round(r["slide_centre"], 1) for r in rs})
        w(f"**{v}** — {NAME[v]}\n")
        w("| sliding contact centre [mm] | " + " | ".join(f"{p:+.0f}" for p in pos) + " |")
        w("|---" * (len(pos) + 1) + "|")
        cells_p, cells_r, cells_h = [], [], []
        for p in pos:
            at = [r for r in rs if abs(r["slide_centre"] - p) < 0.05]
            ps = [r for r in at if r["pass"]]
            fe = [r for r in at if r["feasible"]]
            cells_p.append(f"**{max(margin_of(r) for r in ps):.1f}**" if ps else "—")
            mr = max(margin_of(r) for r in fe) if fe else None
            cells_r.append("unreachable" if mr is None else ("CoM outside" if mr < -100 else f"{mr:.1f}"))
            hl = [r["heel_load"] for r in ps if "heel_load" in r]
            cells_h.append(f"{100 * min(hl):.0f} %" if hl else "—")
        w("| best margin, passing ✔ [mm] | " + " | ".join(cells_p) + " |")
        w("| best margin, any reachable [mm] | " + " | ".join(cells_r) + " |")
        w("| least heel load among passing | " + " | ".join(cells_h) + " |")
        w("")

    # ---------------------------------------------------------------- relaxations for wheels at the ball
    w("## 3. Wheels at the ball: what has to give\n")
    w("`fwheel` with toe 62 mm, toe pad 18 mm (the longest support patch of the grid); per axle position, step "
      "length and ankle dorsiflexion limit, the reachable geometry with the largest worst margin over heel "
      "(touching / 1.5 mm) and the back-of-slide knee target (20° / 27°). v1's limits are step 40 mm, ankle "
      "+30°, knee at the back of the slide 15–30°.\n")
    w("| axle y | step | ankle max | worst margin | knee@back | ankle max used | τ hip / knee / ankle | heel | phase-1 criteria |")
    w("|---|---|---|---|---|---|---|---|---|")
    grp = {}
    for (ov, _v, kn), r in zip(relax, res_relax):
        k = (ov[C + "fwheel.axle_y"], ov["gait.step_length"], ov["robot.joints.ankle_pitch.range"][1])
        if r.get("feasible") and (k not in grp or margin_of(r) > margin_of(grp[k])):
            grp[k] = r
    for ay, st, am in itertools.product((9.0, 14.0, 19.0), (40.0, 32.0, 24.0), (30.0, 35.0)):
        r = grp.get((ay, st, am))
        if r is None:
            w(f"| {ay:+.0f} | {st:.0f} | {am:.0f}° | unreachable | — | — | — | — | ✘ |")
            continue
        m = margin_of(r)
        tau = " / ".join(f"{x:.3f}" for x in r["tau_worst_p99"]) if "tau_worst_p99" in r else "—"
        w(f"| {ay:+.0f} | {st:.0f} | {am:.0f}° | {'CoM outside' if m < -100 else f'{m:.1f} mm'} | {r['knee_back']:.1f}° | "
          f"{r['q_max'][2]:.1f}° | {tau} | {heel_clear_label(r['overrides'], 'fwheel')} | {'✔' if r['ok'] else '✘'} |")
    w("")

    # ---------------------------------------------------------------- grid summaries
    w("## 4. Grid results per concept\n")
    for v in VARS:
        rs = [r for r in by[v][1:] if not r.get("skip")]
        npass = sum(1 for r in rs if r.get("pass"))
        nfeas = sum(1 for r in rs if r.get("feasible"))
        w(f"### {v} — {NAME[v]}\n")
        w(f"{len(rs)} valid geometries ({len(by[v]) - 1 - len(rs)} skipped: slider overlapping the toe pad), "
          f"{nfeas} reachable, {sum(1 for r in rs if r.get('ok'))} meet the phase-1 criteria, **{npass} also have a buildable "
          f"switch-over**. Best 10 by the selection order:\n")
        w("| toe | pad | slider | heel | H | knee@back | fa | lat | τ hip / knee / ankle | heel load | Δθ / recess / clear | ✔ |")
        w("|---|---|---|---|---|---|---|---|---|---|---|---|")
        for r in sorted(rs, key=score, reverse=True)[:10]:
            o = r["overrides"]
            pos = o.get(C + "fwheel.axle_y", o.get(C + v + ".front"))
            tau = " / ".join(f"{x:.3f}" for x in r["tau_worst_p99"]) if "tau_worst_p99" in r else "—"
            hl = f"{100 * r['heel_load']:.0f} %" if "heel_load" in r else "—"
            feas = "" if r.get("feasible") else f" ({r.get('why')})"
            w(f"| {o[C + 'common.toe_length']:.0f} | {o[C + 'common.toe_pad.length']:.0f} | {pos:+.0f} | "
              f"{heel_clear_label(o, v)} | {r['H']:.0f} | {r['knee_back']:.1f} | {r['fa']:.1f} | {r['lat']:.1f}{feas} | "
              f"{tau} | {hl} | {r['geo']['dtheta']:.1f}° / {r['geo']['recess']:.1f} / {r['geo']['slider_clear_toe']:.1f} | "
              f"{'✔' if r['pass'] else ('phase 1 only' if r['ok'] else '✘')} |")
        w("")
    w(f"Runtime {time.time() - t0:.0f} s ({len(jobs)} evaluations).\n")

    # ---------------------------------------------------------------- figures of the best geometries
    for v in VARS:
        r = best[v]
        if "H" not in r or not r.get("feasible"):
            continue
        robot, gait = make_variant(*load(), **r["overrides"])
        figures(robot, gait, v, r["pelvis"], r["H"])
        w(f"![keyframes {v}](analysis/keyframes_{v}.png)\n![polygons {v}](analysis/polygons_{v}.png)\n"
          f"![cycle {v}](analysis/cycle_{v}.png)\n")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "concept_report.md").write_text("\n".join(lines))
    print("\n".join(lines[:60]))
    print(f"... written {OUT / 'concept_report.md'} in {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
