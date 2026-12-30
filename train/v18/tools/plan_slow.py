"""v18 stage 2: plan the 8.0 s static moonwalk (pure numpy; no Isaac). Writes plan/<name>.json and a report.

    python3 tools/plan_slow.py --name slow8 [--H 174 --toe 11 --rise 0.7 --slide 2.6 --lower 0.7]

Half cycle (4.0 s), starting with both feet flat (A at y = 0 in front, B at y = -D behind, D = 32.5 mm):
    rise   B rocks forward onto its toe (rear axle lifts)                       -> the smallest support
    slide  A, flat, rolls back from 0 to -2D past B (B's pad grips)
    lower  B (now in front, on its toe) lowers to flat ("flat-first": both flat before the next rise)
The next half swaps L / R and shifts everything by -D, so the pelvis satisfies p(t + T/2) = p(t) - D.
Foot motion inside each stage follows a quintic (minimum-jerk) time law; the pelvis is planned on the same stage
parameter, so it also comes to rest at the stage boundaries (quasi-static).

Pelvis y: per sample the margin over a 0.5 mm grid (lib/slow_plan.py: worse of toe pad / front axle, body lean
-3.4 deg nominal), then a smooth path is found by alternating smoothing and projection into the per-sample
interval where the margin is >= the bottleneck target. Reported: margin along the path at the nominal lean and at
-3.4 +- 1.5 deg (HANDBACK §3.6 lean-centre repeatability), joint ranges, speeds and static torques.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

VD = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VD))
os.environ.setdefault("MOONWALK_STRUCTURE", "r1")
from lib.slow_plan import Planner  # noqa: E402
from lib.slow_gait import soft_u  # noqa: E402
from lib.snapshot import robot as load_robot  # noqa: E402

D2R = math.pi / 180


def minjerk(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10 - 15 * u + 6 * u * u)


def stage_feet(stage, u, D, th):
    """Feet {L: (y_flat, theta)} of the FIRST half (A = L in front at 0, B = R at -D) at stage parameter u."""
    if stage == "rise":
        return {"L": (0.0, 0.0), "R": (-D, th * u * D2R)}
    if stage == "slide":
        return {"L": (-2 * D * u, 0.0), "R": (-D, th * D2R)}
    if stage == "lower":
        return {"L": (-2 * D, 0.0), "R": (-D, th * (1 - u) * D2R)}
    return {"L": (-2 * D, 0.0), "R": (-D, 0.0)}                          # flat: both feet flat, pelvis moves


def smooth_path(lo, hi, D, yc, eps=1e-4):
    """Pelvis path p (N samples of one half cycle, periodic with p[k + N] = p[k] - D) minimising the squared second
    difference (acceleration) + eps * |p - yc|^2 subject to lo <= p <= hi. Active-set method on the dense normal
    equations (N ~ 200)."""
    N = len(lo)
    A = np.zeros((N, N)); b = np.zeros(N)
    for k in range(N):                                   # d_k = p[k-1] - 2 p[k] + p[k+1] with the wrap offsets
        for off, c in ((-1, 1.0), (0, -2.0), (1, 1.0)):
            j = k + off
            if j < 0:
                A[k, j + N] += c; b[k] += c * D           # p[-1] = p[N-1] + D
            elif j >= N:
                A[k, j - N] += c; b[k] -= c * D           # p[N] = p[0] - D
            else:
                A[k, j] += c
    Hm = A.T @ A + eps * np.eye(N)
    g = -A.T @ b + eps * yc                              # minimise |A p + b|^2 + eps |p - yc|^2
    # primal-dual active set (box-constrained QP): grad mu = H p - g; lower active where p < lo or (active and
    # mu > 0), upper where p > hi or (active and mu < 0)
    AL, AU = np.zeros(N, bool), np.zeros(N, bool)
    p = np.linalg.solve(Hm, g)
    for it in range(500):
        mu = Hm @ p - g
        nAL = (p < lo - 1e-9) | (AL & (mu > 1e-12))
        nAU = (p > hi + 1e-9) | (AU & (mu < -1e-12))
        nAU &= ~nAL
        if it > 0 and (nAL == AL).all() and (nAU == AU).all():
            break
        AL, AU = nAL, nAU
        fx = AL | AU
        p = np.where(AL, lo, np.where(AU, hi, 0.0))
        fr = ~fx
        rhs = g[fr] - Hm[np.ix_(fr, fx)] @ p[fx]
        p[fr] = np.linalg.solve(Hm[np.ix_(fr, fr)], rhs)
    smooth_path.iterations = it
    return np.clip(p, lo, hi)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="slow8")
    ap.add_argument("--D", type=float, default=32.5)
    ap.add_argument("--H", type=float, default=174.0)
    ap.add_argument("--toe", type=float, default=11.0)
    ap.add_argument("--rise", type=float, default=0.6)
    ap.add_argument("--slide", type=float, default=2.5)
    ap.add_argument("--lower", type=float, default=0.5)
    ap.add_argument("--flat", type=float, default=0.4, help="dwell with both feet flat after 'lower'")
    ap.add_argument("--lean", type=float, default=-3.4)
    ap.add_argument("--dt", type=float, default=0.02, help="planning sample time (s)")
    ap.add_argument("--headroom", type=float, default=2.0)
    ap.add_argument("--robust", action="store_true", help="margin = worst of lean and lean +- 1.5 deg")
    ap.add_argument("--bias", type=float, default=0.5, help="v18 bearing drag: in the slide, path target at lo + bias*(hi-lo) "
                    "of the allowed pelvis interval (0.5 = middle; 1 = forward edge, more load on the toe-raised support)")
    ap.add_argument("--bias-rise", type=float, default=0.5, help="v18 toe-gait search: in the rise, path target at lo + bias_rise*(hi-lo) (> 0.5 = pelvis forward); 0.5 = as before")
    ap.add_argument("--soft-switch", type=float, nargs=2, default=None, metavar=("SW", "DELTA"),
                    help="v18 optimisation: rise / lower as two min-jerk segments meeting at rest DELTA deg before the "
                         "switch-over angle SW (soft toe-pad / front-wheel touchdown); default off")
    ap.add_argument("--soft-stages", nargs="+", default=["rise", "lower"], choices=["rise", "lower"],
                    help="stages that use --soft-switch")
    ap.add_argument("--slack", type=float, default=0.5, help="path target = bottleneck - slack (mm)")
    a = ap.parse_args()
    t0 = time.time()
    P = Planner(load_robot(), headroom_deg=a.headroom)
    stages = [("rise", a.rise), ("slide", a.slide), ("lower", a.lower), ("flat", a.flat)]
    Th = sum(d for _, d in stages)
    # v18: samples uniform in TIME over the half cycle (the stage parameter follows the minimum-jerk law)
    tq = np.arange(0.0, Th - 1e-9, a.dt)
    samp = []
    for t in tq:
        acc = 0.0
        for st, d in stages:
            if t < acc + d - 1e-12:
                sw = (a.soft_switch[0], a.soft_switch[1], a.toe, tuple(a.soft_stages)) if a.soft_switch else None
                samp.append((st, float(soft_u(st, (t - acc) / d, sw))))
                break
            acc += d
    ys = np.arange(-90.0, 30.0 + 1e-9, 0.5)
    M = np.full((len(samp), len(ys)), -99.0)
    for k, (st, u) in enumerate(samp):
        feet = stage_feet(st, u, a.D, a.toe)
        for i, y in enumerate(ys):
            ms = [P.margin(feet, y, a.H, a.lean + dl) for dl in ((0.0, -1.5, 1.5) if a.robust else (0.0,))]
            if all(m is not None for m in ms):
                M[k, i] = min(ms)
    best = M.max(1)
    bottleneck = float(best.min())
    need = bottleneck - a.slack
    lo = np.array([ys[M[k] >= need].min() if (M[k] >= need).any() else ys[M[k].argmax()] for k in range(len(samp))])
    hi = np.array([ys[M[k] >= need].max() if (M[k] >= need).any() else ys[M[k].argmax()] for k in range(len(samp))])
    fb = np.array([a.bias if st == "slide" else (a.bias_rise if st == "rise" else 0.5) for st, _ in samp])
    p = smooth_path(lo, hi, a.D, lo + fb * (hi - lo))
    mp = np.array([P.margin(stage_feet(st, u, a.D, a.toe), y, a.H, a.lean) or -99 for (st, u), y in zip(samp, p)])
    mlo = np.array([P.margin(stage_feet(st, u, a.D, a.toe), y, a.H, a.lean - 1.5) or -99 for (st, u), y in zip(samp, p)])
    mhi = np.array([P.margin(stage_feet(st, u, a.D, a.toe), y, a.H, a.lean + 1.5) or -99 for (st, u), y in zip(samp, p)])
    # joints and static torques along the path
    q = [P.legs(stage_feet(st, u, a.D, a.toe), y, a.H) for (st, u), y in zip(samp, p)]
    Q = np.array([[q_[s][j] for s in "LR" for j in range(3)] for q_ in q]) / D2R
    out_dir = VD / "plan"
    (out_dir / a.name).parent.mkdir(parents=True, exist_ok=True)
    from lib.foot_variant import active as foot_active
    plan = {"name": a.name, "created": time.strftime("%Y-%m-%d %H:%M"), "tool": "tools/plan_slow.py",
            "foot": (foot_active() or {}).get("name"),
            "D_mm": a.D, "cycle_s": 2 * Th, "H_mm": a.H, "toe_deg": a.toe,
            "stages": [[s, d] for s, d in stages], "lean_deg": a.lean, "headroom_deg": a.headroom,
            "sample_dt_s": a.dt, "samples": [[s, u] for s, u in samp], "pelvis_y": p.tolist(),
            "margin_nominal_mm": mp.tolist(), "margin_lean_minus_1p5_mm": mlo.tolist(),
            "margin_lean_plus_1p5_mm": mhi.tolist(), "joints_deg": Q.tolist(),
            "bottleneck_best_mm": bottleneck, "bias": a.bias, "bias_rise": a.bias_rise, "soft_switch": a.soft_switch, "soft_stages": a.soft_stages, "need_mm": need, "robust": a.robust,
            "notes": "first half: A = L (front, y 0), B = R (y -D); second half mirrored L<->R and shifted by -D"}
    (out_dir / f"{a.name}.json").write_text(json.dumps(plan, indent=1))
    lines = [f"# {a.name}: 8 s static moonwalk plan (tools/plan_slow.py, {plan['created']})", "",
             f"D {a.D} mm per half (65 mm per cycle), H {a.H} mm, toe {a.toe} deg, stages {stages} s per half, "
             f"body lean {a.lean} deg, joint headroom {a.headroom} deg inside the soft limits, worse of toe pad / front "
             f"axle support, slide bias {a.bias}, rise bias {a.bias_rise}, soft switch {a.soft_switch} on {a.soft_stages}, slack {a.slack} mm. Samples every {a.dt} s. Wall {time.time() - t0:.0f} s.", "",
             f"- best achievable margin, smallest over the samples (bottleneck, {'worst of 3 leans' if a.robust else 'nominal lean'}): {bottleneck:.1f} mm; path target {need:.1f} mm",
             f"- planned path: margin min {mp.min():.1f} mm (nominal lean), {mlo.min():.1f} mm (lean {a.lean - 1.5}), "
             f"{mhi.min():.1f} mm (lean {a.lean + 1.5})"]
    for st, _ in stages:
        idx = [k for k, (s, _) in enumerate(samp) if s == st]
        lines.append(f"- {st}: margin min {mp[idx].min():.1f} / {mlo[idx].min():.1f} / {mhi[idx].min():.1f} mm "
                     f"(nominal / lean -1.5 / +1.5), pelvis y {p[idx].min():.1f} … {p[idx].max():.1f} mm")
    names = ["L_hip", "L_knee", "L_ankle", "R_hip", "R_knee", "R_ankle"]
    lines.append("- joint ranges (deg, first half): " + ", ".join(f"{n} {Q[:, j].min():.1f}…{Q[:, j].max():.1f}"
                                                              for j, n in enumerate(names)))
    (out_dir / f"{a.name}_report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
