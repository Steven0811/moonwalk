"""v3 phase 1: dynamic stability of the fast gait for forefoot wheels with the heel always clear
-> out/dynamic_report.md, out/analysis/dynamic.json, out/analysis/dyn_*.png

    conda run -n cad python cad/v3/analysis/dynamic.py

User decisions (2026-10-31): wheels only; the heel never touches (both feet on the forefoot / toes: the sliding foot
rolls on its wheels with the foot flat, the support foot stands on its toe pad); the slow-gait static criterion is
replaced by dynamic stability of the fast gait.

Criterion (this file): over the whole fast cycle (config/gait.yaml `fast`: 2.0 s, step 40 mm, keyframe timing of the
`fwf` half cycle), the planned ZMP of the linear inverted pendulum stays >= 10 mm inside the support polygon,
fore-aft and lateral, with the gait reachable (joints in range, knee >= 5°, knee 15–30° at the back of the slide).

Method, per foot geometry:
  - the support polygon at every instant follows from the feet alone (foot states and slide position), not from
    the pelvis; 200 samples per half cycle, the second half is the mirror image (same fore-aft numbers)
  - CoM y(t) = y0 - (s/2)(t/T_half) + sum_k (a_k cos + b_k sin)(2 pi k t / T_half), k <= 12: continuous, periodic
    with the step drift; ZMP p = y - (z_c/g) y'' with the model's CoM height z_c per sample (linear in a, b)
  - LP 1: the largest margin m* such that the ZMP stays m* inside the polygon's fore-aft extent (along the Y line
    through the CoM x); LP 2: at margin min(m*, 12 mm), the CoM path closest to constant speed (L1 of the speed
    deviation): a moonwalk glides
  - pelvis y = CoM y - (CoM - pelvis offset of the model pose), hip height for the knee target at the back of the
    slide; iterate until the pose and the plan agree
  - joint torques quasi-static per sample, with the ZMP as the centre of pressure and the CoM's horizontal inertia
    force carried by the support foot (statics.joint_torques, worst-case load split)
Standing (reset pose) must still be static: best static margin of the feet side by side (switch or toe state) and
of the staggered start pose (slide_start).
"""
from __future__ import annotations

import itertools
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np
from scipy.optimize import linprog

sys.path.insert(0, os.path.dirname(__file__))
from concepts import C, DTHETA_MAX, RECESS_TILT_RATIO, SLIDER_CLEAR_MIN, geom_ok, geometry_metrics  # noqa: E402
from gait import GaitModel                                                                    # noqa: E402
from kinematics import D2R, contacts, foot_pose                                               # noqa: E402
from model import VDIR, apply_variant, load, variant as make_variant                                         # noqa: E402
from statics import _ray_extent, com, convex_hull, joint_torques, link_points, margins       # noqa: E402

OUT = VDIR / "out"
FIG = OUT / "analysis"
VAR = "fwf"
G = 9810.0                      # mm/s²
N, K = 100, 12
MARGIN_MIN = 10.0
KNEE_BACK = (15.0, 30.0)
M_SMOOTH = 12.0                 # LP 2 keeps at least min(m*, this) while making the CoM speed as even as possible
AXLES = (9.0, 14.0, 19.0, 24.0, 29.0)
TOES, PADS, STEPS = (62.0, 70.0), (18.0, 24.0), (32.0, 40.0)
ANKLES = (30.0, 35.0, 40.0, 45.0)        # ankle dorsiflexion limit (v1/v2: 30°); relaxations to show what it unlocks
SPACINGS = (56.0, 66.0)                  # stance width = hip_spacing (v1/v2: 56 mm)


def setup(ov, var=VAR, elec_factor=1.0, battery_dy=0.0):
    """(robot, gait, GaitModel) of a foot variant with dotted overrides (+ `step`); the grid concept `fwf` gets its
    foot CoM from the axle position, named variants (fwf9 / fwf14 / fwf19) their robot.yaml variant_overrides."""
    robot, gait = load()
    robot, gait = make_variant(robot, gait, **{k: v for k, v in ov.items() if k != "step"})
    robot = apply_variant(robot, var)
    if var == VAR:
        ay = robot["geometry"]["foot"]["concepts"][VAR]["axle_y"]
        robot["mass_estimate"]["foot_fwf"]["com"][1] = 6.9 + 0.18 * ay
    gm = GaitModel(robot, gait, var, elec_factor, battery_dy)
    gm.s = ov.get("step", gait["fast"]["step_length"])
    return robot, gait, gm


def feet_hull(gm, t, half=0):
    kf = gm.kf
    ts = [k["t"] for k in kf]
    i = min(int(np.searchsorted(ts, t, side="right")) - 1, len(kf) - 2)
    a, b = kf[i], kf[i + 1]
    u = (t - a["t"]) / (b["t"] - a["t"])
    lerp = lambda x0, x1: x0 + u * (x1 - x0)
    sideA = -1.0 if half == 0 else 1.0
    pts = []
    for x, yflat, th in ((sideA * gm.w / 2, 0.0, lerp(gm.theta[a["A"]], gm.theta[b["A"]])),
                         (-sideA * gm.w / 2, lerp(a["B_y"], b["B_y"]) * gm.s, lerp(gm.theta[a["B"]], gm.theta[b["B"]]))):
        ankle, pitch = foot_pose(gm.fg, yflat, th)
        pts += [(p[0], p[1]) for p in contacts(gm.fg, x, ankle, pitch)[0]]
    return convex_hull(np.array(pts)), a["name"]


def basis(tau, Th, s):
    """CoM y = drift + B @ c, y'' = Bdd @ c; c = [y0, a1, b1, ...]."""
    w = 2 * np.pi * np.arange(1, K + 1) / Th
    B = np.hstack([np.ones((len(tau), 1)), np.cos(np.outer(tau, w)), np.sin(np.outer(tau, w))])
    Bd = np.hstack([np.zeros((len(tau), 1)), -w * np.sin(np.outer(tau, w)), w * np.cos(np.outer(tau, w))])
    Bdd = np.hstack([np.zeros((len(tau), 1)), -w**2 * np.cos(np.outer(tau, w)), -w**2 * np.sin(np.outer(tau, w))])
    drift = -s / 2 * tau / Th
    return drift, B, Bd, Bdd


def plan(tau, Th, s, zc, lo, hi, ylo, yhi):
    """LP plan of the CoM path; [ylo, yhi] = CoM y range per sample that keeps the pose reachable."""
    drift, B, Bd, Bdd = basis(tau, Th, s)
    P = B - (zc / G)[:, None] * Bdd                 # ZMP = drift + P @ c
    n, nc = P.shape
    # LP 1: max m  s.t.  lo + m <= p <= hi - m,  ylo <= y <= yhi
    A = np.vstack([np.hstack([-P, np.ones((n, 1))]), np.hstack([P, np.ones((n, 1))]),
                   np.hstack([B, np.zeros((n, 1))]), np.hstack([-B, np.zeros((n, 1))])])
    b = np.concatenate([drift - lo, hi - drift, yhi - drift, drift - ylo])
    r = linprog(np.r_[np.zeros(nc), -1.0], A_ub=A, b_ub=b, bounds=[(None, None)] * nc + [(None, None)], method="highs")
    if not r.success:
        return None
    m_star = -r.fun
    mreq = min(m_star, M_SMOOTH) - 1e-3
    # LP 2: min sum |v - v0|  s.t. margins >= mreq ; variables c, e (e >= |Bd c|, v0 = -s/2/Th is the drift speed)
    A2 = np.vstack([np.hstack([-P, np.zeros((n, n))]), np.hstack([P, np.zeros((n, n))]),
                    np.hstack([B, np.zeros((n, n))]), np.hstack([-B, np.zeros((n, n))]),
                    np.hstack([Bd, -np.eye(n)]), np.hstack([-Bd, -np.eye(n)])])
    b2 = np.concatenate([drift - lo - mreq, hi - drift - mreq, yhi - drift, drift - ylo, np.zeros(n), np.zeros(n)])
    r2 = linprog(np.r_[np.zeros(nc), np.ones(n)], A_ub=A2, b_ub=b2, bounds=[(None, None)] * nc + [(0, None)] * n,
                 method="highs")
    c = r2.x[:nc] if r2.success else r.x[:nc]
    y = drift + B @ c
    return dict(m_star=m_star, y=y, v=-s / 2 / Th + Bd @ c, a=Bdd @ c, p=drift + P @ c)


def reach(gm, ts, i_end, pys):
    """Per sample: the pelvis y range with the pose reachable (joints in range, knee >= 5°) and, at the back of the
    slide, the knee 15–30°; also the CoM - pelvis offset there. None if some sample has no reachable pelvis."""
    lo, hi, off = [], [], []
    for i, t in enumerate(ts):
        ok = []
        for y in pys:
            smp = gm.pose(t, None, 0, py=y)
            good = smp.feasible and (i != i_end or KNEE_BACK[0] <= smp.legs[1].qk / D2R <= KNEE_BACK[1])
            ok.append(good)
        ok = np.array(ok)
        if not ok.any():
            return None
        idx = np.flatnonzero(ok)
        lo.append(pys[idx[0]] + 0.75)
        hi.append(pys[idx[-1]] - 0.75)
        mid = gm.pose(t, None, 0, py=0.5 * (lo[-1] + hi[-1]))
        off.append(mid.com[1] - mid.pelvis[0])
    return np.array(lo), np.array(hi), np.array(off)


def plan_at_H(gm, H, ts, tau, Th, hulls, i_end):
    gm.H = H
    rc = reach(gm, ts, i_end, np.arange(-60.0, 100.01, 1.0))
    if rc is None:
        return None
    plo, phi, off = rc
    py = 0.5 * (plo + phi)
    res = None
    for _it in range(8):
        samples = [gm.pose(t, None, 0, py=y) for t, y in zip(ts, py)]
        if any(not s.legs for s in samples):
            return None
        cz = np.array([s.com[2] for s in samples])
        cx = np.array([s.com[0] for s in samples])
        off = np.array([s.com[1] for s in samples]) - py
        ext = [_ray_extent(h, np.array([x, 0.0]), 1) for (h, _n), x in zip(hulls, cx)]
        if any(e is None for e in ext):
            return None
        lo, hi = np.array([e[0] for e in ext]), np.array([e[1] for e in ext])
        res = plan(tau, Th, gm.s, cz, lo, hi, plo + off, phi + off)
        if res is None:
            return None
        py_new = res["y"] - off
        d = np.max(np.abs(py_new - py))
        py = py_new
        if d < 0.02:
            break
    res.update(py=py, lo=lo, hi=hi, H=H)
    return res


def run(ov, torque=False, H_grid=tuple(np.arange(140.0, 178.1, 2.0)), var=VAR, elec_factor=1.0, battery_dy=0.0):
    robot, gait, gm = setup(ov, var, elec_factor, battery_dy)
    out = {"ov": ov, "var": var}
    if not geom_ok(robot, var):
        return None
    g = geometry_metrics(robot, var)
    out["build"] = bool(g["dtheta"] <= DTHETA_MAX and g["recess"] >= RECESS_TILT_RATIO * g["tilt_lift"]
                        and g["slider_clear_toe"] >= SLIDER_CLEAR_MIN)
    out["geo"] = {k: (v if not isinstance(v, tuple) else list(v)) for k, v in g.items()}
    Th = gait["fast"]["cycle_time"] / 2
    ts = np.linspace(0.0, 1.0, N, endpoint=False)
    tau = ts * Th
    hulls = [feet_hull(gm, t) for t in ts]
    t_end = [k for k in gm.kf if k["name"] == "slide_end"][0]["t"]
    i_end = int(round(t_end * N))
    L1 = gm.leg.L1
    res = None
    for H in H_grid:
        r = plan_at_H(gm, H, ts, tau, Th, hulls, i_end)
        if r is not None and (res is None or r["m_star"] > res["m_star"] + 1e-6):
            res = r
    out["standing"] = standing(gm)
    if res is None:
        out.update(ok=False, feasible=False, why="no hip height with every pose reachable (and knee 15–30° at the back)",
                   m_star=-1e3)
        return out
    gm.H = res["H"]
    py, lo, hi = res["py"], res["lo"], res["hi"]
    samples = [gm.pose(t, None, 0, py=y) for t, y in zip(ts, py)]
    feas = all(s.feasible for s in samples)
    bad = [s for s in samples if not s.feasible]
    zm = [margins(h, np.array([s.com[0], p])) for (h, _n), s, p in zip(hulls, samples, res["p"])]
    stat = [margins(h, s.com[:2]) for (h, _n), s in zip(hulls, samples)]
    fa = np.array([m["fore_aft"] for m in zm])
    lat = np.array([m["lateral"] for m in zm])
    q = np.array([[lg.qh, lg.qk, lg.qa] for s in samples for lg in s.legs]) / D2R
    knee_back = samples[i_end].legs[1].qk / D2R
    v = res["v"]
    out.update(
        H=float(gm.H), feasible=feas, why=(bad[0].violation + " @ " + bad[0].phase) if bad else "",
        m_star=float(res["m_star"]), zmp_fa=float(fa.min()), zmp_lat=float(lat.min()),
        zmp_fa_where=hulls[int(fa.argmin())][1],
        static_outside_pct=float(100 * np.mean([min(m["fore_aft"], m["lateral"]) < 0 for m in stat])),
        knee_back=float(knee_back), q_min=q.min(0).tolist(), q_max=q.max(0).tolist(),
        v_mean=float(np.mean(v)), v_cov=float(np.std(v) / abs(np.mean(v))), v_min=float(v.max() * -1),
        acc_max=float(np.abs(res["a"]).max() / 1000), com_z=float(np.mean([s.com[2] for s in samples])),
        com_swing=float(np.ptp(res["y"] + gm.s / 2 * ts)),
    )
    out["ok"] = bool(feas and min(out["zmp_fa"], out["zmp_lat"]) >= MARGIN_MIN - 1e-6
                     and KNEE_BACK[0] <= knee_back <= KNEE_BACK[1])
    out["trace"] = dict(t=tau.tolist(), lo=lo.tolist(), hi=hi.tolist(), y=res["y"].tolist(), p=res["p"].tolist(),
                        py=py.tolist(), v=v.tolist(), phase=[h[1] for h in hulls])
    if torque and feas:
        mm = gm.mm
        tw = []
        for s, p, a in zip(samples, res["p"], res["a"]):
            _b, w = joint_torques(mm, s.legs, L1, s.pelvis, gm.mu, mm.total, cop=np.array([s.com[0], p]), acc_g=a / G)
            if w:
                tw.append([w[(i, j)] for i in (0, 1) for j in ("hip", "knee", "ankle")])
        tw = np.array(tw)
        out["tau_worst_p99"] = [float(np.percentile(np.r_[tw[:, j], tw[:, j + 3]], 99)) for j in range(3)] if len(tw) else None
        out["tau_n"] = int(len(tw))
    return out


def standing(gm):
    """Best static margin standing still: feet side by side (switch / toe), or staggered like slide_start."""
    res = {}
    for name, (thA, thB, By) in {"side_switch": (gm.fg.switch, gm.fg.switch, 0.0),
                                 "side_toe": (gm.fg.face, gm.fg.face, 0.0),
                                 "staggered": (gm.fg.face, 0.0, 0.5 * gm.s)}.items():
        pts = []
        for x, yflat, th in ((-gm.w / 2, 0.0, thA), (gm.w / 2, By, thB)):
            ankle, pitch = foot_pose(gm.fg, yflat, th)
            pts += [(p[0], p[1]) for p in contacts(gm.fg, x, ankle, pitch)[0]]
        hull = convex_hull(np.array(pts))
        best = -1e3
        for cy in np.arange(-30, 80, 0.25):
            m = margins(hull, np.array([0.0, cy]))
            best = max(best, min(m["fore_aft"], m["lateral"]))
        res[name] = round(float(best), 1)
    return res


def jobs():
    out = []
    for ay, toe, pad, st, am, sp in itertools.product(AXLES, TOES, PADS, STEPS, ANKLES, SPACINGS):
        out.append({C + "fwf.axle_y": ay, C + "fwf.toe_length": toe, C + "fwf.toe_pad": {"length": pad},
                    "step": st, "robot.joints.ankle_pitch.range": [-35.0, am], "robot.geometry.hip_spacing": sp})
    return out


def _run(ov):
    try:
        r = run(ov)
    except Exception as e:  # noqa: BLE001
        return {"ov": ov, "ok": False, "why": f"error {e}", "m_star": -1e3}
    return r


def key(r):
    o = r["ov"]
    return dict(axle=o[C + "fwf.axle_y"], toe=o[C + "fwf.toe_length"], pad=o[C + "fwf.toe_pad"]["length"],
                step=o["step"], ankle_max=o["robot.joints.ankle_pitch.range"][1], spacing=o["robot.geometry.hip_spacing"])


def figure(rows, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 3, figsize=(13, 6.5), sharex=True)
    for ax, r in zip(axs.flat, rows):
        tr, k = r["trace"], key(r)
        t = np.array(tr["t"])
        ax.fill_between(t, tr["lo"], tr["hi"], color="0.85", label="support polygon (fore-aft, at CoM x)")
        ax.plot(t, np.array(tr["lo"]) + MARGIN_MIN, color="crimson", lw=0.6, ls="--")
        ax.plot(t, np.array(tr["hi"]) - MARGIN_MIN, color="crimson", lw=0.6, ls="--", label="10 mm inside")
        ax.plot(t, tr["y"], color="#2a6fdb", lw=1.4, label="CoM y")
        ax.plot(t, tr["p"], color="#e08a1e", lw=1.4, label="ZMP y")
        last = None
        for ti, ph in zip(t, tr["phase"]):
            if ph != last:
                ax.axvline(ti, color="0.6", lw=0.5)
                ax.text(ti + 0.005, ax.get_ylim()[1] if False else max(tr["hi"]) + 2, ph, fontsize=6, rotation=90, va="top")
                last = ph
        ax.set_title(f"axle +{k['axle']:.0f} mm, toe {k['toe']:.0f}, pad {k['pad']:.0f}, step {k['step']:.0f}, "
                     f"ankle ≤ {k['ankle_max']:.0f}°, stance {k['spacing']:.0f}\nZMP margin {min(r['zmp_fa'], r['zmp_lat']):.1f} mm, "
                     f"knee@back {r['knee_back']:.1f}°", fontsize=8)
        ax.set_ylabel("y [mm] (support toe frame)")
        ax.grid(alpha=0.25)
    for ax in axs[-1]:
        ax.set_xlabel("time in half cycle [s] (fast gait, 2.0 s cycle)")
    axs.flat[0].legend(fontsize=6, loc="lower left")
    fig.suptitle("v3 forefoot wheels, heel clear: planned CoM and ZMP (LIPM) inside the support polygon", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main():
    t0 = time.time()
    J = jobs()
    with Pool(min(24, os.cpu_count() or 4)) as P:
        R = [r for r in P.map(_run, J, chunksize=2) if r]
    good = [r for r in R if "zmp_fa" in r]
    for r in good:
        r["m"] = min(r["zmp_fa"], r["zmp_lat"])
        r["strict"] = bool(r["ok"] and r["build"] and key(r)["ankle_max"] == 30.0 and key(r)["toe"] == 62.0)

    def best(cands):
        cands = [r for r in cands if r["feasible"] and r["build"]]
        if not cands:
            return None
        ok = [r for r in cands if r["ok"]]
        return max(ok or cands, key=lambda r: (bool(ok), r["m"]))

    sel = {}
    for ay in AXLES:
        at = [r for r in good if key(r)["axle"] == ay]
        s40 = [r for r in at if key(r)["step"] == 40.0]
        sel[ay] = {f"ankle≤{a:.0f}°, stance 56": best([r for r in s40 if key(r)["ankle_max"] <= a and key(r)["spacing"] == 56.0])
                   for a in ANKLES}
        sel[ay]["any, stance 66"] = best([r for r in s40 if key(r)["spacing"] == 66.0])
    final = {}
    jobs2 = []
    for ay, d in sel.items():
        for tag, r in d.items():
            if r is not None:
                jobs2.append((ay, tag, r))
    with Pool(min(24, os.cpu_count() or 4)) as P:
        rr = P.starmap(run, [(r["ov"], True) for _a, _t, r in jobs2])
    for (ay, tag, _r), r in zip(jobs2, rr):
        r["m"] = min(r["zmp_fa"], r["zmp_lat"])
        final.setdefault(ay, {})[tag] = r

    L = []
    w = L.append
    w("# cad/v3 phase 1 — forefoot wheels, heel always clear: dynamic stability of the fast gait\n")
    w(f"Generated by `analysis/dynamic.py` on {time.strftime('%Y-%m-%d %H:%M')}. Do not edit by hand.\n")
    w("User decisions (2026-10-31): wheels only; the heel never touches (heel 2 mm above the ground with the foot "
      "flat, so the sliding foot rolls on its wheels only and the support foot stands on its toe pad); the stability "
      "criterion is **dynamic stability of the fast gait** instead of a statically stable slow gait.\n")
    w("Criterion: fast gait 2.0 s cycle (O4n timing), the planned ZMP (linear inverted pendulum, CoM height from the "
      "model) ≥ 10 mm inside the support polygon fore-aft and lateral over the whole cycle; reachable with joints in "
      "range, knee ≥ 5°, knee 15–30° at the back of the slide; buildable switch-over (as v2). CoM path: continuous, "
      "periodic with the step drift, the most even speed that keeps min(m*, 12 mm). Torques: quasi-static with the "
      "ZMP as centre of pressure and the CoM inertia force on the support foot, worst-case load split.\n")
    w(f"Grid: axle {', '.join(f'+{a:.0f}' for a in AXLES)} mm × toe 62 / 70 mm × toe pad 18 / 24 mm × step 32 / 40 mm "
      "× ankle dorsiflexion limit 30° (v1/v2) / 35 / 40 / 45° × stance width 56 (v1/v2) / 66 mm, hip height 140–178 mm (best): "
      f"{len(J)} geometries, {len(good)} evaluated.\n")
    w("## 1. Best geometry per wheel position\n")
    w("All at step 40 mm (train/v8's fast gait). Rows: the best geometry with the ankle dorsiflexion limit at most the "
      "given value and the stance width of v1/v2 (56 mm); last row: stance 66 mm, any ankle limit.\n")
    w("| axle (ahead of ankle) | contact along foot (0 heel, 1 toe) | set | toe / pad / step / ankle max / stance / hip height | "
      "**ZMP margin fa / lat** | max achievable m* | knee@back | ankle max used | CoM speed CoV / swing | CoM outside static polygon | τ p99 worst h / k / a [N·m] | standing best (side switch / side toe / staggered) | pass |")
    w("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for ay in AXLES:
        for tag in list(sel[ay]):
            r = final.get(ay, {}).get(tag)
            if r is None:
                w(f"| +{ay:.0f} | | {tag} | — | no feasible buildable geometry | | | | | | | | ✘ |")
                continue
            k = key(r)
            frac = (26.0 + ay) / (26.0 + k["toe"])
            tq = " / ".join(f"{x:.3f}" for x in r["tau_worst_p99"]) if r.get("tau_worst_p99") else "—"
            st = r["standing"]
            w(f"| +{ay:.0f} | {frac:.2f} | {tag} | {k['toe']:.0f} / {k['pad']:.0f} / {k['step']:.0f} / {k['ankle_max']:.0f}° / "
              f"{k['spacing']:.0f} / {r['H']:.0f} | **{r['zmp_fa']:.1f} / {r['zmp_lat']:.1f}** ({r['zmp_fa_where']}) | {r['m_star']:.1f} | "
              f"{r['knee_back']:.1f}° | {r['q_max'][2]:.1f}° | {r['v_cov']:.2f} / {r['com_swing']:.1f} mm | "
              f"{r['static_outside_pct']:.0f} % | {tq} | {st['side_switch']:.1f} / {st['side_toe']:.1f} / {st['staggered']:.1f} | "
              f"{'✔' if r['ok'] and r['build'] else '✘ ' + (r['why'] or ('ZMP < 10' if r['m'] < 10 else 'knee@back'))} |")
    w("")
    w("## 2. Planned ZMP margin over the grid (best over toe, toe pad, hip height; the even-speed plan keeps at most 12 mm, so 12.0 = at least 12)\n")
    for st in STEPS:
        w(f"Step {st:.0f} mm:\n")
        w("| axle | " + " | ".join(f"ankle ≤ {a:.0f}°, stance {sp:.0f}" for sp in SPACINGS for a in ANKLES) + " |")
        w("|---|" + "---|" * (len(ANKLES) * len(SPACINGS)))
        for ay in AXLES:
            cells = []
            for sp in SPACINGS:
                for a in ANKLES:
                    c = [r for r in good if key(r)["axle"] == ay and key(r)["step"] == st and key(r)["ankle_max"] == a
                         and key(r)["spacing"] == sp and r["feasible"] and r["build"]
                         and KNEE_BACK[0] <= r["knee_back"] <= KNEE_BACK[1]]
                    cells.append(f"{max(r['m'] for r in c):.1f}" if c else "—")
            w(f"| +{ay:.0f} | " + " | ".join(cells) + " |")
        w("")
    w("\n(— = no reachable, buildable geometry with the knee 15–30° at the back of the slide.)\n")
    w("![planned CoM and ZMP](analysis/dyn_best.png)\n")
    w(f"Runtime {time.time() - t0:.0f} s.\n")
    FIG.mkdir(parents=True, exist_ok=True)
    rows = []
    for ay in AXLES:
        cand = [r for r in final.get(ay, {}).values() if r is not None]
        ok = [r for r in cand if r["ok"] and r["build"]]
        r = min(ok, key=lambda r: (key(r)["ankle_max"], key(r)["spacing"])) if ok else (max(cand, key=lambda r: r["m"]) if cand else None)
        if r is not None:
            rows.append(r)
    figure(rows, FIG / "dyn_best.png")
    (OUT / "dynamic_report.md").write_text("\n".join(L))
    slim = {f"{ay:+.0f}": {t: {k: v for k, v in r.items() if k != "trace"} for t, r in d.items()} for ay, d in final.items()}
    (FIG / "dynamic.json").write_text(json.dumps(slim, indent=1, default=str))
    print("\n".join(L))


if __name__ == "__main__":
    main()
