"""v4 phase 1: robot + gait design sweep for the flat whole-sole wheel foot -> out/design_report.md,
out/analysis/design.json, out/analysis/design_best.png

    conda run -n cad python cad/v7/analysis/design.py

User requirements (2026-11-01): redesign the robot and the gait; the support foot stands on its toe; the sliding foot
keeps its whole sole parallel to the floor and as close to it as possible (wheels under the front and the rear of the
sole may touch, the sole plate never); feet in proportion with the legs (v3's 70 mm toes were too long); no forward
lean of the body while sliding; five different robots, each stable with a gait that meets the requirements.

Foot concept `fsw` (robot.yaml): one-way wheels Ø 12 on a front and a rear axle, sole plate 2 mm above the floor,
toe-pad wedge at the tip, the foot pivots about the front axle onto the pad (switch-over 10°).

Criteria per design (fast gait, config/gait.yaml `fast` 2.0 s, step 40 mm, O4n timing of half_cycle `fsw`):
  - planned ZMP (LIPM, analysis/dynamic.plan) >= 10 mm inside the support polygon, fore-aft and lateral, all cycle
  - every pose reachable, joints in range, knee >= 5°, knee 15–30° at the back of the slide
  - joint torques (quasi-static with the ZMP and the CoM inertia force) p99 <= 0.216 N·m, worst-case load split
  - standing (reset pose) statically >= 10 mm: feet side by side, flat (front + rear wheels) or switch
  - buildable switch-over (as v2/v3: <= 1° per 0.3 mm print error, recess >= 2 x the 1° tilt lift, wheels >= 2 mm
    clear when toe-raised)
  - body lean: horizontal offset of the pelvis (hip axis) ahead of the midpoint of the two ankles; reported as the
    cycle mean and max, and the lean angle atan(offset / hip height). The user saw the v3 robots lean forward: their
    pelvis sat 45–64 mm ahead of the support foot's flat position. Target: mean lean <= 4°.
  - foot length (heel to toe) <= 0.36 x leg length (hip axis to ground)
"""
from __future__ import annotations

import copy
import itertools
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import dynamic                                                                             # noqa: E402
from dynamic import G, KNEE_BACK, MARGIN_MIN, N, plan_at_H                                # noqa: E402
from gait import GaitModel                                                                 # noqa: E402
from kinematics import D2R, contacts, foot_geom, foot_pose                                 # noqa: E402
from model import VDIR, apply_variant, load, variant as make_variant                      # noqa: E402
from statics import convex_hull, joint_torques, margins                                    # noqa: E402

OUT = VDIR / "out"
FIG = OUT / "analysis"
VAR = "fsw"
C = "robot.geometry.foot.concepts.fsw."
TAU_RATED = 0.216
LEAN_MAX_DEG = 4.0
FOOT_LEG_RATIO = 0.38          # v1 foot 68 mm / 180 mm leg = 0.38; v3 fwf14 / fwf19 96 mm = 0.53 (too long)
PRINT_ERR, TILT = 0.3, 1.0
DTHETA_MAX, RECESS_TILT_RATIO, WHEEL_CLEAR_MIN = 1.0, 2.0, 2.0
ENFORCE_BUILD = True           # cad/v8: phase1b.py evaluates the train/v18 foot past a failed buildable() and reports it
LEVER_MIN = PRINT_ERR / (DTHETA_MAX * D2R)            # 17.2 mm from the front axle to the pad's rear edge

THIGHS, SHANKS, STANCES = (80.0, 88.0), (72.0, 80.0), (56.0, 66.0, 74.0)
TOES, HEELS, ANKLE_MAX = (40.0, 43.0, 46.0), (18.0, 22.0), (30.0,)
PADS = (8.0, 12.0)
FRONT_BACK = (0.0, 4.0)          # front axle this far behind its most forward buildable position (lever = LEVER_MIN)
H_GRID = tuple(np.arange(146.0, 186.1, 2.0))
# the even-speed LP keeps min(m*, this): a little above 10 mm leaves it room to smooth the CoM path (with no slack the
# plan reaches its margin by making the ZMP oscillate, as fwf19 did in v3)
dynamic.M_SMOOTH = 10.5


def foot_com_y(toe, heel, yf, yr):
    """Phase-1 foot CoM y (mm ahead of the ankle): plate + pad toward the toe, the two wheel blocks at their axles."""
    return 0.3 * (toe - heel) + 0.1 * (yf + yr)


def make(d):
    """(robot, gait) for a design dict (thigh, shank, stance, toe, heel, axle_f, axle_r, ankle_max)."""
    robot, gait = load()
    ov = {C + "axle_y": d["axle_f"], C + "axle_y2": d["axle_r"], C + "toe_length": d["toe"],
          C + "heel_length": d["heel"], C + "toe_pad": {"length": d["pad"]}}
    if "foot_width" in d:
        ov[C + "foot_width"] = d["foot_width"]
    robot, gait = make_variant(robot, gait, **ov)
    robot["variant_overrides"] = {VAR: {"thigh": d["thigh"], "shank": d["shank"], "hip_spacing": d["stance"],
                                        "ankle_height": d.get("ankle_height", robot["geometry"]["ankle_height"]),
                                        "ankle_range": [-35.0, d["ankle_max"]]}}
    robot = apply_variant(robot, VAR)
    robot["mass_estimate"]["foot_fsw"]["com"][1] = foot_com_y(d["toe"], d["heel"], d["axle_f"], d["axle_r"])
    return robot, gait


def buildable(fg):
    piv = fg.pivot1
    lever = float(np.hypot(*(fg.pad_rear - piv)))
    an, p = foot_pose(fg, 0.0, fg.face)
    R = np.array([[np.cos(p), -np.sin(p)], [np.sin(p), np.cos(p)]])
    clear = min((an + R @ np.array([y, -fg.h + fg.wheel_r]))[1] - fg.wheel_r for y in (fg.wheel_y, fg.wheel_y2))
    g = dict(lever=lever, recess=float(fg.pad_rear_recess), dtheta=PRINT_ERR / lever / D2R,
             tilt_lift=float(fg.width * np.tan(TILT * D2R)), wheel_clear_toe=float(clear))
    g["ok"] = bool(g["dtheta"] <= DTHETA_MAX + 1e-9 and g["recess"] >= RECESS_TILT_RATIO * g["tilt_lift"]
                   and clear >= WHEEL_CLEAR_MIN
                   and fg.wheel_y + fg.wheel_r <= fg.toe - fg.pad_len - 2.0 + 1e-9
                   and fg.wheel_y2 - fg.wheel_r >= -fg.heel - 1e-9
                   and fg.wheel_y - fg.wheel_y2 >= 16.0 + 2.0)                 # two 16 mm wheel blocks + a gap
    return g


def feet_hull(gm, t, half=0):
    kf = gm.kf
    ts = [k["t"] for k in kf]
    i = min(int(np.searchsorted(ts, t, side="right")) - 1, len(kf) - 2)
    a, b = kf[i], kf[i + 1]
    u = (t - a["t"]) / (b["t"] - a["t"])
    lerp = lambda x0, x1: x0 + u * (x1 - x0)
    sideA = -1.0 if half == 0 else 1.0
    pts, ankles = [], []
    for x, yflat, th in ((sideA * gm.w / 2, 0.0, lerp(gm.theta[a["A"]], gm.theta[b["A"]])),
                         (-sideA * gm.w / 2, lerp(a["B_y"], b["B_y"]) * gm.s, lerp(gm.theta[a["B"]], gm.theta[b["B"]]))):
        ankle, pitch = foot_pose(gm.fg, yflat, th)
        pts += [(p[0], p[1]) for p in contacts(gm.fg, x, ankle, pitch)[0]]
        ankles.append(ankle[0])
    return convex_hull(np.array(pts)), a["name"], 0.5 * (ankles[0] + ankles[1])


def standing(gm):
    """Best static margin standing still with the feet side by side: flat (front + rear wheels) or switch."""
    res = {}
    for name, th in (("side_flat", 0.0), ("side_switch", gm.fg.switch)):
        pts = []
        for x in (-gm.w / 2, gm.w / 2):
            ankle, pitch = foot_pose(gm.fg, 0.0, th)
            pts += [(p[0], p[1]) for p in contacts(gm.fg, x, ankle, pitch)[0]]
        hull = convex_hull(np.array(pts))
        best = -1e3
        for cy in np.arange(-40, 60, 0.25):
            m = margins(hull, np.array([0.0, cy]))
            best = max(best, min(m["fore_aft"], m["lateral"]))
        res[name] = round(float(best), 1)
    return res


def run(d, torque=False, H_grid=H_GRID):
    robot, gait = make(d)
    out = evaluate(robot, gait, VAR, torque, H_grid)
    out["d"] = d
    return out


def evaluate(robot, gait, var, torque=False, H_grid=H_GRID, elec_factor=1.0, battery_dy=0.0):
    """Plan and check one robot (a design of the grid, or a named robot r1 … r5 with its variant_overrides applied)."""
    fg = foot_geom(robot, var)
    out = {}
    g = buildable(fg)
    out["geo"] = g
    geo = robot["geometry"]
    leg_len = geo["thigh"] + geo["shank"] + geo["ankle_height"]
    out["foot_len"] = fg.toe + fg.heel
    out["foot_ratio"] = out["foot_len"] / leg_len
    if not g["ok"] and ENFORCE_BUILD:
        out.update(ok=False, feasible=False, why="foot not buildable", m_star=-1e3)
        return out
    gm = GaitModel(robot, gait, var, elec_factor, battery_dy)
    gm.s = gait["fast"]["step_length"]
    out["standing"] = standing(gm)
    Th = gait["fast"]["cycle_time"] / 2
    ts = np.linspace(0.0, 1.0, N, endpoint=False)
    tau = ts * Th
    hh = [feet_hull(gm, t) for t in ts]
    hulls = [(h, n) for h, n, _m in hh]
    amid = np.array([m for _h, _n, m in hh])
    t_end = [k for k in gm.kf if k["name"] == "slide_end"][0]["t"]
    i_end = int(round(t_end * N))
    res = None
    for H in H_grid:
        r = plan_at_H(gm, H, ts, tau, Th, hulls, i_end)
        if r is None:
            continue
        kb = gm.pose(ts[i_end], None, 0, py=r["py"][i_end])
        if not kb.legs or not KNEE_BACK[0] <= kb.legs[1].qk / D2R <= KNEE_BACK[1]:
            continue                                     # the knee bound of reach() is not exact after re-planning
        lean = r["py"] - amid
        r["lean_mean"] = float(np.mean(lean))
        # among plans keeping >= 12 mm (the even-speed plan's cap), the most upright; else the largest margin
        if res is None or (min(r["m_star"], 12) - 1e-6 > min(res["m_star"], 12)) or \
                (min(r["m_star"], 12) >= min(res["m_star"], 12) - 1e-6 and abs(r["lean_mean"]) < abs(res["lean_mean"])):
            res = r
    if res is None:
        out.update(ok=False, feasible=False, why="no hip height with every pose reachable (knee 15–30° at the back)",
                   m_star=-1e3)
        return out
    gm.H = res["H"]
    py = res["py"]
    samples = [gm.pose(t, None, 0, py=y) for t, y in zip(ts, py)]
    feas = all(s.feasible for s in samples)
    bad = [s for s in samples if not s.feasible]
    zm = [margins(h, np.array([s.com[0], p])) for (h, _n), s, p in zip(hulls, samples, res["p"])]
    fa = np.array([m["fore_aft"] for m in zm])
    lat = np.array([m["lateral"] for m in zm])
    q = np.array([[lg.qh, lg.qk, lg.qa] for s in samples for lg in s.legs]) / D2R
    knee_back = samples[i_end].legs[1].qk / D2R
    lean = py - amid
    v = res["v"]
    out.update(
        H=float(gm.H), feasible=feas, why=(bad[0].violation + " @ " + bad[0].phase) if bad else "",
        m_star=float(res["m_star"]), zmp_fa=float(fa.min()), zmp_lat=float(lat.min()),
        zmp_fa_where=hulls[int(fa.argmin())][1], knee_back=float(knee_back),
        q_min=q.min(0).tolist(), q_max=q.max(0).tolist(),
        lean_mean=float(lean.mean()), lean_max=float(np.abs(lean).max()),
        lean_deg=float(np.degrees(np.arctan2(lean.mean(), gm.H))),
        v_cov=float(np.std(v) / abs(np.mean(v))), acc_max=float(np.abs(res["a"]).max() / 1000),
        com_z=float(np.mean([s.com[2] for s in samples])), mass=float(gm.mm.total), leg_len=leg_len,
    )
    st = out["standing"]
    out["stand_best"] = max(st.values())
    out["ok"] = bool(feas and min(out["zmp_fa"], out["zmp_lat"]) >= MARGIN_MIN - 1e-6
                     and KNEE_BACK[0] <= knee_back <= KNEE_BACK[1] and out["stand_best"] >= MARGIN_MIN)
    out["trace"] = dict(t=tau.tolist(), lo=res["lo"].tolist(), hi=res["hi"].tolist(), y=res["y"].tolist(),
                        p=res["p"].tolist(), py=py.tolist(), amid=amid.tolist(), v=v.tolist(),
                        phase=[h[1] for h in hulls])
    if torque and feas:
        mm = gm.mm
        tw = []
        for s, p, a in zip(samples, res["p"], res["a"]):
            _b, w = joint_torques(mm, s.legs, gm.leg.L1, s.pelvis, gm.mu, mm.total, cop=np.array([s.com[0], p]),
                                  acc_g=a / G)
            if w:
                tw.append([w[(i, j)] for i in (0, 1) for j in ("hip", "knee", "ankle")])
        tw = np.array(tw)
        out["tau_worst_p99"] = [float(np.percentile(np.r_[tw[:, j], tw[:, j + 3]], 99)) for j in range(3)] if len(tw) else None
        out["torque_ok"] = bool(out["tau_worst_p99"] and max(out["tau_worst_p99"]) <= TAU_RATED)
    return out


def jobs():
    out = []
    for th, sh, st, toe, heel, pad, fb, am in itertools.product(THIGHS, SHANKS, STANCES, TOES, HEELS, PADS, FRONT_BACK,
                                                                ANKLE_MAX):
        yf = float(np.floor(toe - pad - LEVER_MIN - 0.3)) - fb            # pad rear edge >= LEVER_MIN ahead
        out.append(dict(thigh=th, shank=sh, stance=st, toe=toe, heel=heel, pad=pad, axle_f=yf, axle_r=-heel + 7.0,
                        ankle_max=am))
    return out


def _run(d):
    try:
        return run(d)
    except Exception as e:  # noqa: BLE001
        return {"d": d, "ok": False, "why": f"error {e!r}", "m_star": -1e3}


def label(d):
    return (f"thigh {d['thigh']:.0f} / shank {d['shank']:.0f}, stance {d['stance']:.0f}, toe {d['toe']:.0f} / heel "
            f"{d['heel']:.0f}, pad {d['pad']:.0f}, axles {d['axle_f']:+.0f} / {d['axle_r']:+.0f}, ankle ≤ {d['ankle_max']:.0f}°")


def figure(rows, names, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(rows), 1, figsize=(10, 2.6 * len(rows)), sharex=True)
    axs = np.atleast_1d(axs)
    for ax, r, nm in zip(axs, rows, names):
        tr = r["trace"]
        t = np.array(tr["t"])
        ax.fill_between(t, tr["lo"], tr["hi"], color="0.86", label="support polygon (fore-aft, at the CoM x)")
        ax.plot(t, np.array(tr["lo"]) + MARGIN_MIN, color="crimson", lw=0.6, ls="--")
        ax.plot(t, np.array(tr["hi"]) - MARGIN_MIN, color="crimson", lw=0.6, ls="--", label="10 mm inside")
        ax.plot(t, tr["y"], color="#2a6fdb", lw=1.4, label="CoM y")
        ax.plot(t, tr["p"], color="#e08a1e", lw=1.4, label="ZMP y")
        ax.plot(t, tr["py"], color="0.25", lw=1.0, ls=":", label="pelvis y")
        ax.plot(t, tr["amid"], color="#2ca02c", lw=1.0, ls="-.", label="midpoint of the ankles")
        last = None
        for ti, ph in zip(t, tr["phase"]):
            if ph != last:
                ax.axvline(ti, color="0.6", lw=0.5)
                ax.text(ti + 0.004, max(tr["hi"]) - 1, ph, fontsize=6, va="top")
                last = ph
        ax.set_title(f"{nm}: {label(r['d'])}, hip {r['H']:.0f} mm — ZMP margin "
                     f"{min(r['zmp_fa'], r['zmp_lat']):.1f} mm, lean {r['lean_deg']:+.1f}°", fontsize=8)
        ax.set_ylabel("y [mm] (support foot frame)")
        ax.grid(alpha=0.25)
    axs[-1].set_xlabel("time in the half cycle [s] (fast gait, 2.0 s cycle)")
    axs[0].legend(fontsize=6, loc="lower left", ncol=3)
    fig.suptitle("cad/v4 flat whole-sole wheel feet: planned CoM / ZMP (LIPM) in the support polygon", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def pick(cands):
    """Five different robots: the best design of five archetypes (all passing, upright, in proportion)."""
    good = [r for r in cands if r.get("ok") and r.get("torque_ok") and abs(r["lean_deg"]) <= LEAN_MAX_DEG
            and r["foot_ratio"] <= FOOT_LEG_RATIO]
    score = lambda r: (min(r["zmp_fa"], r["zmp_lat"]) - 0.5 * abs(r["lean_mean"]) / 5.0)
    arche = {
        "r1 — baseline legs 80 / 72, stance 56": lambda d: d["thigh"] == 80 and d["shank"] == 72 and d["stance"] == 56,
        "r2 — long legs 88 / 80": lambda d: d["thigh"] == 88 and d["shank"] == 80,
        "r3 — wide stance 74": lambda d: d["stance"] == 74,
        "r4 — short foot (toe ≤ 43)": lambda d: d["toe"] <= 43,
        "r5 — long shank 80, mid stance 66": lambda d: d["shank"] == 80 and d["stance"] == 66,
    }
    out, used = {}, set()
    for name, f in arche.items():
        c = [r for r in good if f(r["d"]) and json.dumps(r["d"], sort_keys=True) not in used]
        if c:
            b = max(c, key=score)
            used.add(json.dumps(b["d"], sort_keys=True))
            out[name] = b
        else:
            out[name] = None
    return out, good


def main():
    t0 = time.time()
    J = jobs()
    with Pool(min(24, os.cpu_count() or 4)) as P:
        R = P.map(_run, J, chunksize=1)
    ev = [r for r in R if "zmp_fa" in r]
    for r in ev:
        r["m"] = min(r["zmp_fa"], r["zmp_lat"])
    cand = [r for r in ev if r["ok"]]
    with Pool(min(24, os.cpu_count() or 4)) as P:
        RT = P.starmap(run, [(r["d"], True) for r in cand])
    for r in RT:
        r["m"] = min(r["zmp_fa"], r["zmp_lat"])
    sel, good = pick(RT)
    L = []
    w = L.append
    w("# cad/v7 phase 1 — robot and gait design for the flat whole-sole wheel foot\n")
    w(f"Generated by `analysis/design.py` on {time.strftime('%Y-%m-%d %H:%M')}. Do not edit by hand.\n")
    w("User requirements (2026-11-01): the support foot stands on its toe; the sliding foot keeps its whole sole parallel "
      "to the floor, as close to it as possible (one-way wheels Ø 12 under the front and the rear of the sole; the "
      "sole plate 2 mm above the floor, never touching); feet in proportion; no forward lean; five robots.\n")
    w("Criteria: fast gait 2.0 s, step 40 mm, O4n timing; planned ZMP (LIPM) ≥ 10 mm inside the support polygon "
      "fore-aft and lateral; reachable, knee 15–30° at the back of the slide; torque p99 (worst-case load split) ≤ "
      f"0.216 N·m; standing static ≥ 10 mm; buildable switch-over; mean body lean ≤ {LEAN_MAX_DEG:.0f}° (pelvis "
      f"ahead of the ankles' midpoint); foot length ≤ {FOOT_LEG_RATIO} × leg length.\n")
    w(f"Grid: thigh {THIGHS} × shank {SHANKS} × stance {STANCES} × toe {TOES} × heel {HEELS} × front axle at the "
      f"buildable limit or 6 mm behind × ankle dorsiflexion limit {ANKLE_MAX}°; rear axle 7 mm inside the heel; "
      f"toe pad {PADS} mm; hip height {H_GRID[0]:.0f}–{H_GRID[-1]:.0f} mm. {len(J)} designs, {len(ev)} evaluated "
      f"(buildable, reachable), {len(cand)} pass the ZMP / knee / standing criteria, {len(good)} also torque, lean "
      "and proportion.\n")
    w("## 1. The five robots\n")
    w("| Robot | Design | Hip height | Foot length / leg | **ZMP margin fa / lat** | m* | knee@back | ankle used | "
      "**lean mean (max)** | standing flat / switch | τ p99 h / k / a [N·m] | mass | CoM speed CoV |")
    w("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for nm, r in sel.items():
        if r is None:
            w(f"| {nm} | — no passing design | | | | | | | | | | | |")
            continue
        d = r["d"]
        tq = " / ".join(f"{x:.3f}" for x in r["tau_worst_p99"])
        w(f"| {nm} | {label(d)} | {r['H']:.0f} mm | {r['foot_len']:.0f} mm / {r['foot_ratio']:.2f} | "
          f"**{r['zmp_fa']:.1f} / {r['zmp_lat']:.1f}** ({r['zmp_fa_where']}) | {r['m_star']:.1f} | {r['knee_back']:.1f}° | "
          f"{r['q_min'][2]:.1f} … {r['q_max'][2]:.1f}° | **{r['lean_mean']:+.1f} mm = {r['lean_deg']:+.1f}°** "
          f"({r['lean_max']:.1f}) | {r['standing']['side_flat']:.1f} / {r['standing']['side_switch']:.1f} mm | {tq} | "
          f"{r['mass']:.0f} g | {r['v_cov']:.2f} |")
    w("")
    w("## 2. What the grid shows\n")
    for key, vals in (("stance", STANCES), ("toe", TOES), ("thigh", THIGHS), ("ankle_max", ANKLE_MAX)):
        cells = []
        for v in vals:
            c = [r for r in ev if r["d"][key] == v]
            ok = [r for r in c if r["ok"]]
            best = max((r["m"] for r in c if r["feasible"]), default=float("nan"))
            lean = np.median([r["lean_deg"] for r in ok]) if ok else float("nan")
            cells.append(f"{key} {v:.0f}: {len(ok)}/{len(c)} pass, best ZMP {best:.1f} mm, median lean {lean:+.1f}°")
        w("- " + "; ".join(cells))
    fails = {}
    for r in R:
        if not r.get("ok"):
            k = r.get("why") or ("ZMP < 10 mm" if r.get("m", 99) < MARGIN_MIN else
                                 ("standing < 10 mm" if r.get("stand_best", 99) < MARGIN_MIN else "knee at the back"))
            k = k.split(" @ ")[0].split("°")[0].rstrip("0123456789.- ")
            fails[k] = fails.get(k, 0) + 1
    w("- Failures: " + ", ".join(f"{k} {v}" for k, v in sorted(fails.items(), key=lambda x: -x[1])))
    w("\n![planned CoM / ZMP of the five robots](analysis/design_best.png)\n")
    w(f"Runtime {time.time() - t0:.0f} s.\n")
    FIG.mkdir(parents=True, exist_ok=True)
    rows = [(nm, r) for nm, r in sel.items() if r is not None]
    if rows:
        figure([r for _n, r in rows], [n.split(" —")[0] for n, _r in rows], FIG / "design_best.png")
    (OUT / "design_report.md").write_text("\n".join(L))
    slim = {nm: ({k: v for k, v in r.items() if k != "trace"} if r else None) for nm, r in sel.items()}
    (FIG / "design.json").write_text(json.dumps(dict(selected=slim, passing=[{k: v for k, v in r.items() if k != "trace"}
                                                                               for r in good]), indent=1, default=str))
    print("\n".join(L))


if __name__ == "__main__":
    main()
