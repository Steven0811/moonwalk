"""Acceptance table from a run_gait trace (train/CLAUDE.md "Acceptance criteria"). Pure numpy, no simulator.

    ~/Desktop/IsaacLab/_isaac_sim/python.sh ~/Desktop/moonwalk/train/v1/tools/validate.py <runs/gait/... folder>

Sign conventions: backward distance = -(Δy) > 0 when moving toward -Y. Support-foot slip is reported forward (+Y)
and backward (-Y) separately. Steady state = half cycles after the first two.
Static margin uses the collision-primitive bottoms geometrically touching the ground (within 0.5 mm, any load) and
the CoM projection, measured along the Y / X lines through the CoM like phase 1. The share of time one foot carries
< 0.3 N is reported separately: the light foot is the sliding (or about-to-slide) one, and the closed leg chain
carries the resulting roll moment through lateral foot friction, so load-gated polygons would be misleading.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

VDIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VDIR))
from lib.contact import FootContacts, hull, margins, quat_to_R  # noqa: E402
from lib.snapshot import robot as load_robot  # noqa: E402

D = 180 / math.pi
JOINTS = ["L_hip_pitch", "L_knee_pitch", "L_ankle_pitch", "R_hip_pitch", "R_knee_pitch", "R_ankle_pitch"]
TOL, FMIN, F_UNLOAD = 0.0005, -1.0, 0.3     # polygon = geometric contact (any load); unloading reported separately


def sizing_margins(variant):
    """Phase-1 minimum margins (mm) for comparison, from the snapshot's copy of cad/v3 phase1.json (per structure).
    v9: cad/v3's criterion is the planned ZMP margin of the fast gait (zmp_fa / zmp_lat), not a static margin."""
    from lib.snapshot import SNAP, structure
    p = SNAP / "phase1.json"
    if p.exists():
        d = json.loads(p.read_text()).get(structure(), {})
        return d.get("zmp_fa"), d.get("zmp_lat")
    return None, None


def fc_clear(robot) -> float:
    return float(robot["geometry"]["foot"]["wheel"].get("sole_clearance", float("nan")))


def main(folder):
    folder = Path(folder)
    z = np.load(folder / "trace.npz", allow_pickle=True)
    meta = json.loads((folder / "summary.json").read_text())
    robot = load_robot()
    variant = meta["variant"]
    t, T2 = z["t"], float(z["cycle"]) / 2
    s_mm = float(z["step"])
    t0 = float(z["t_startup"])
    gi = t >= t0
    fc = FootContacts(robot, variant)
    feet, fq, com = z["feet"], z["foot_quat"], z["com"]          # all world frame
    wheels = z["wheels"] if variant == "wheel" else None
    f_feet = z["f_feet"]
    f_wheels = z["f_wheels"] if variant == "wheel" else None
    supp, phase = z["support"], z["phase"]
    thA, thB = z["theta_A"], z["theta_B"]
    face = robot["geometry"]["foot"]["toe_pad"]["face_angle"] / D
    rows = []
    # --- survival
    rows.append(("Standing time (no harness, no viewer)", f"{meta['survived_s']:.1f} s of {meta['gait_seconds_requested']:.0f} s"
                 f"{', fell' if meta['fell'] else ', no fall'}", "60 s without falling", not meta["fell"] and meta["survived_s"] >= 59.9))
    # --- per-half-cycle slide distance and support slip
    # cycle clock: logged by v2 run_gait (start-up ramp included); v1-style traces: start-up ends at slide_mid
    tg = np.nan_to_num(z['tc'], nan=-1.0) if 'tc' in z.files else t - t0 + 0.25 * T2
    halves = np.floor(tg / T2).astype(int)
    # v3: keyframe timing and slide lead are logged in the trace (v2-style traces: slide_end at 0.5, no lead)
    kfn = list(z['kf_names']) if 'kf_t' in z.files else []
    ss_frac = 0.05
    if 'slide_end' in kfn:
        se_frac = float(z['kf_t'][kfn.index('slide_end')])
    elif 'lower' in kfn:            # v18 slow gait: kf_t are stage starts (rise, slide, lower, flat)
        se_frac = float(z['kf_t'][kfn.index('lower')])
        ss_frac = float(z['kf_t'][kfn.index('slide')])
    else:
        se_frac = 0.5
    lead = float(z['slide_lead']) if 'slide_lead' in z.files else 0.0
    from lib.kinematics import Foot
    _ft = Foot.from_robot(robot, variant)
    _th = np.clip(-2 * np.arctan2(fq[..., 0], fq[..., 3]), 0.0, None)        # foot_quat xyzw; plantarflexion > 0
    roll_y = feet[..., 1] - np.vectorize(lambda a: _ft.pose(0.0, a)[0][0])(_th) / 1000
    slides = {"L": [], "R": []}
    slip_f, slip_b, roll = [], [], {"L": [], "R": []}
    for h in range(2, halves.max() if gi.any() else 0):
        idx = np.where((halves == h) & gi)[0]
        if len(idx) < 10:
            continue
        tin = tg[idx] - h * T2
        a_ = idx[0]
        if lead > 0:                                               # the slide starts `lead` s before the half
            a_ = max(0, a_ - int(round(lead / 0.01)))
        b_ = idx[np.searchsorted(tin, se_frac * T2) - 1]            # end of the slide (slide_end keyframe)
        sl = "R" if h % 2 == 0 else "L"
        if 'lower' in kfn:              # v18: the slider is the foot that is not the toe support
            sl = "L" if str(supp[idx[len(idx) // 2]]) == "R" else "R"
        sp = "L" if sl == "R" else "R"
        k_sl, k_sp = (0 if sl == "L" else 1), (0 if sp == "L" else 1)
        slides[sl].append(-(feet[b_, k_sl, 1] - feet[a_, k_sl, 1]) * 1000)
        # support-foot slip during the slide only (spec metric). v14: measured on the rolling-free point (ankle y minus
        # the foot's own rolling offset Foot.pose(0, θ_measured)): with the split heel lift the support foot rotates
        # lift -> toe during the slide and the ankle moves 13.1 mm forward by geometry alone, with no slip
        d = (roll_y[a_:b_ + 1, k_sp] - roll_y[a_, k_sp]) * 1000
        slip_f.append(max(0.0, d.max()))
        slip_b.append(max(0.0, -d.min()))
        # weight transfer + role swap (second part of the half): how far each foot rolls (step 6 risk)
        c_ = idx[-1]
        for k, side in ((k_sl, sl), (k_sp, sp)):
            dd = (feet[b_:c_ + 1, k, 1] - feet[b_, k, 1]) * 1000
            roll[side].append((float(dd.min()), float(dd.max())))
    all_sl = slides["L"] + slides["R"]
    mean_sl = float(np.mean(all_sl)) if all_sl else float("nan")
    rows.append(("Distance per slide (steady state)", f"{mean_sl:.1f} mm mean over {len(all_sl)} slides "
                 f"(min {min(all_sl):.1f}, max {max(all_sl):.1f}); target {s_mm:.0f} mm" if all_sl else "n/a",
                 "> 90 % of target", bool(all_sl) and mean_sl > 0.9 * s_mm))
    if slides["L"] and slides["R"]:
        mL, mR = np.mean(slides["L"]), np.mean(slides["R"])
        asym = abs(mL - mR) / max(mL, mR) * 100
        rows.append(("Left-right symmetry", f"slide L {mL:.1f} / R {mR:.1f} mm → {asym:.1f} %; cycle time identical "
                     f"by construction (open-loop timing) → 0 %", "< 10 % both", asym < 10))
    rb = [-m for v in roll.values() for m, _ in v]
    rf = [M for v in roll.values() for _, M in v]
    rows.append(("Weight transfer: foot roll-back (step 6 risk)", f"during transfer + role swap each foot moves at most "
                 f"{max(rb):.2f} mm backward (mean worst {np.mean(rb):.2f}) and {max(rf):.2f} mm forward"
                 if rb else "n/a", "reported (no spec threshold); compare with slip limit 4 mm", True))
    rows.append(("Support foot slip (per slide)", f"forward max {max(slip_f):.2f} mm, backward max {max(slip_b):.2f} mm"
                 f" (mean {np.mean(slip_f):.2f} / {np.mean(slip_b):.2f})" if slip_f else "n/a",
                 f"< 10 % of step ({0.1 * s_mm:.0f} mm)", bool(slip_f) and max(max(slip_f), max(slip_b)) < 0.1 * s_mm))
    # --- static margin and zone switching
    fa_all, lat_all, wrong, rel, unloaded = [], [], 0, 0, 0
    ph_all = []
    heel_touch, heel_gap = 0, []                      # v9: the heel must never touch (cad/v3, user 2026-10-31)
    sole_touch, sole_gap = 0, []                      # v10: the sole plate never touches (cad/v4, user 2026-11-01)
    flat_pitch, both_axles, n_flat = [], 0, 0         # v10: the sliding foot's whole sole parallel to the floor
    for i in np.where(gi)[0]:
        pts = []
        for k, side in enumerate(("L", "R")):
            P = fc.points(feet[i, k], fq[i, k], wheels[i, k] if wheels is not None else None)
            if "heel" in P:
                hz = float(P["heel"][:, 2].min())
                heel_gap.append(hz)
                heel_touch += hz < TOL
            if "sole" in P and wheels is not None:
                sz = float(P["sole"][:, 2].min())
                sole_gap.append(sz)
                sole_touch += sz < TOL
            th_ = thA[i] if supp[i] == side else thB[i]
            if wheels is not None and wheels.ndim == 4 and supp[i] != side and th_ < 1.0 / D \
                    and ss_frac * T2 < tg[i] % T2 < se_frac * T2 and tg[i] > T2:   # in the slide (cycle clock)
                R_ = quat_to_R(fq[i, k])
                flat_pitch.append(np.degrees(np.arctan2(R_[2, 1], R_[1, 1])))
                wz = P["wheel"][:, 2].reshape(-1, 2).min(1)          # per axle
                n_flat += 1
                both_axles += bool((wz < TOL).all())
            for zone, Q in P.items():
                force = f_wheels[i, k] if zone == "wheel" else f_feet[i, k]
                touch = Q[Q[:, 2] < TOL] if force > FMIN else Q[:0]
                pts += [q[:2] for q in touch]
            # zone switching: toe state -> wheels/sole lifted; flat state -> pad lifted
            th = thA[i] if supp[i] == side else thB[i]
            if th > face - 1.0 / D:
                rel += 1
                low = P["wheel"][:, 2].min() if "wheel" in P else P["sole"][:, 2].min()
                wrong += low < TOL
            elif th < 1.0 / D:
                rel += 1
                wrong += P["toe_pad"][:, 2].min() < TOL
        load = [f_feet[i, k] + (f_wheels[i, k] if f_wheels is not None else 0.0) for k in range(2)]
        unloaded += min(load) < F_UNLOAD
        if len(pts) >= 3:
            fa, la = margins(hull(np.array(pts)), com[i, :2])
            fa_all.append(fa * 1000)
            lat_all.append(la * 1000)
            ph_all.append((str(phase[i]), float(tg[i] % T2)))
    fa_ph1, la_ph1 = sizing_margins(variant)
    if fa_all:
        fa_a, la_a = np.array(fa_all), np.array(lat_all)
        rows.append(("Static stability margin (CoM; v9/v10: reported only, the criterion is the ZMP margin, zmp_margin.py)", f"min fore-aft {fa_a.min():.1f} mm, min lateral "
                     f"{la_a.min():.1f} mm (p1 {np.percentile(fa_a, 1):.1f} / {np.percentile(la_a, 1):.1f}, p5 "
                     f"{np.percentile(fa_a, 5):.1f} / {np.percentile(la_a, 5):.1f}; -1000 = CoM line misses the "
                     f"polygon); one foot carrying < {F_UNLOAD} N for {100 * unloaded / max(gi.sum(), 1):.1f} % of the "
                     f"time; "
                     + (f"cad/v4 phase 1B planned ZMP margin {fa_ph1:.1f} / {la_ph1:.1f} mm (fast gait)" if fa_ph1 else
                        "phase 1 values not found"),
                     "≥ 10 mm both", min(fa_all) >= 10 and min(lat_all) >= 10))
    if fa_all and tg.max() > 2 * T2:
        # v18: where in the half cycle the margin is smallest (steady halves only, tc >= 2 half cycles)
        fa_a, la_a = np.array(fa_all), np.array(lat_all)
        tgs = np.array([x[1] for x in ph_all]); phs = np.array([x[0] for x in ph_all])
        st = np.array([tg[i] >= 2 * T2 for i in np.where(gi)[0]])[:len(fa_a)] if len(fa_a) == gi.sum() else None
        parts = []
        for nm in dict.fromkeys(phs):
            m = (phs == nm) if st is None else (phs == nm) & st
            if m.any():
                mm = np.minimum(fa_a[m], la_a[m])
                parts.append(f"{nm}: min {mm.min():.1f}, p5 {np.percentile(mm, 5):.1f} mm at {tgs[m][mm.argmin()]:.2f} s")
        rows.append(("Static margin by stage (v18, steady halves)", "; ".join(parts), "≥ 10 mm", all(
            float(p.split('min ')[1].split(',')[0]) >= 10 for p in parts)))
    if heel_gap:
        hg = np.array(heel_gap) * 1000
        n_ft = max(len(hg), 1)
        rows.append(("Heel contact (v9: never)", f"heel within {TOL * 1000:.1f} mm of the floor in {100 * heel_touch / n_ft:.2f} % "
                     f"of foot-steps; lowest heel {hg.min():.2f} mm, p1 {np.percentile(hg, 1):.2f} mm",
                     "0 %", heel_touch == 0))
    if sole_gap:
        sg = np.array(sole_gap) * 1000
        rows.append(("Sole plate contact (v10: never; rolling elements only)", f"sole plate within {TOL * 1000:.1f} mm "
                     f"of the floor in {100 * sole_touch / len(sg):.2f} % of foot-steps; lowest {sg.min():.2f} mm, p1 "
                     f"{np.percentile(sg, 1):.2f} mm (design {fc_clear(robot):.2f} mm with the foot flat)", "0 %",
                     sole_touch == 0))
    if flat_pitch:
        fp = np.abs(np.array(flat_pitch))
        rows.append(("Sliding foot: whole sole parallel to the floor (v10)", f"|foot pitch| while sliding mean "
                     f"{fp.mean():.2f}°, p99 {np.percentile(fp, 99):.2f}°, max {fp.max():.2f}°; front and rear wheels "
                     f"both on the floor {100 * both_axles / n_flat:.1f} % of the slide", "p99 < 1.5°, both axles > 95 %",
                     np.percentile(fp, 99) < 1.5 and both_axles / n_flat > 0.95))
    base = z["base"][gi]
    lean = (base[:, 1] - feet[gi, :, 1].mean(1)) * 1000
    lean_deg = np.degrees(np.arctan2(lean.mean(), base[:, 2].mean() * 1000))
    pp = np.degrees(z["pitch"][gi])
    rows.append(("Body lean: pelvis ahead of the ankles' midpoint (v10)", f"mean {lean.mean():+.1f} mm = "
                 f"{lean_deg:+.1f}°, range {lean.min():+.1f} … {lean.max():+.1f} mm; pelvis pitch mean {pp.mean():+.2f}°, "
                 f"range {pp.min():+.2f} … {pp.max():+.2f}° (nose up > 0)", "|mean lean| ≤ 4°, |pelvis pitch| < 3°",
                 abs(lean_deg) <= 4 and np.abs(pp).max() < 3))
    rows.append(("Foot zone switching", f"wrong contact {100 * wrong / max(rel, 1):.1f} % of {rel} foot-steps in a "
                 f"toe or flat state", "< 5 %", wrong / max(rel, 1) < 0.05))
    # --- tracking, torque, speed
    q, qt = z["q"][gi], (z["q_plan"] if "q_plan" in z.files else z["q_tgt"])[gi]   # v5: tracking vs the plan
    if "q_ik" in z.files and np.isfinite(z["q_ik"]).all():
        qt = z["q_ik"][gi]                     # v18: vs the pure kinematic plan (q_plan = command incl. integrators)
    err = np.abs(q - qt) * D
    rows.append(("Joint tracking error", f"max {err.max():.2f}°, p99 {np.percentile(err, 99):.2f}° (worst joint "
                 f"{JOINTS[int(err.max(0).argmax())]})", "< 5°", err.max() < 5))
    nphys = int(round(0.01 / 0.001))
    tau, vel, avail = z["tau"], z["vel"], z["avail"]
    skip = int(t0 / 0.001)
    tau, vel, avail = tau[skip:], vel[skip:], avail[skip:]
    rms = np.sqrt((tau ** 2).mean(0))
    p99 = np.percentile(np.abs(tau), 99, axis=0)
    sat = (np.abs(tau) >= 0.95 * avail).mean(0) * 100
    ok_t = (rms <= 0.216).all() and (p99 <= 0.62).all() and (sat < 2).all()
    rows.append(("Torque (per joint, per physics step)", "; ".join(f"{j} rms {r_:.3f} p99 {p_:.3f} sat {s_:.2f}%"
                 for j, r_, p_, s_ in zip(JOINTS, rms, p99, sat)), "rms ≤ 0.216, p99 ≤ 0.62 N·m, sat < 2 %", ok_t))
    vp99 = np.percentile(np.abs(vel), 99, axis=0) * D
    rows.append(("Joint speed", f"p99 max {vp99.max():.0f}°/s ({JOINTS[int(vp99.argmax())]})", "p99 < 307°/s",
                 vp99.max() < 307))
    lines = [f"# Acceptance — {folder.name}", "",
             f"Conditions: {meta['conditions']}; ankle mode {meta.get('ankle_mode')}; cycle {meta['cycle_s']} s, step "
             f"{meta['step_mm']} mm; {len(t)} control steps; backward distance {meta['backward_distance_mm']:.0f} mm "
             f"(positive = moved toward -Y). Not measured here: robustness (randomized multi-env runs) and the visual "
             f"heel-toe comparison (video).", "",
             "| Metric | Measured | Criterion | Pass |", "|---|---|---|---|"]
    for name, val, crit, ok in rows:
        lines.append(f"| {name} | {val} | {crit} | {'✔' if ok else '✘'} |")
    (folder / "acceptance.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1])
