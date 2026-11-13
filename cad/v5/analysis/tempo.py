"""cad/v5 (2026-11-12): r1 only, 35° toe pad, plans keep min(m*, 12 mm). `python tempo.py` (no flag) now runs the v5
sweep (V5_*: steps 70–100, cycles 1.8–2.0, timings S2T, S2TL, S3TL, H1TL) for train/v14; the v4 modes below are kept.
v4 phase 1, tempo sweep for train/v11 (user 2026-11-02): longer step, faster cadence, larger dynamic margin on r1 / r3.
2026-11-11, train/v13 (user: r1 only, look like the human moonwalk video): `--v13` adds r1 plans with longer slides /
shorter swaps (S1, H1, H2) at steps 60–70 and cycles 1.8–2.0 s, merged into tempo.json.
2026-11-08, train/v12 (user: longer step again): steps 50–80 mm at the v11 cadence (1.8 s), flat-first timings only,
replanned on the current model (electronics chosen, fastener fixes: r1 419.5 g, r3 426.5 g). The v11 sweep (steps 40–65,
cycles 2.0–1.4, toe-first timings too, old masses) is in git at 0d615a5 and in train/v11/snapshot/tempo.json.
    conda run -n cad python cad/v4/analysis/tempo.py
-> out/tempo_report.md, out/analysis/tempo.json (plans per robot / step / cycle / timing, read by train/v11's snapshot)

Robot geometry is unchanged (r1, r3 as built); only the gait varies: step length, cycle time and the keyframe times of
the half cycle (the foot states and their order stay the `fsw` flat-first swap). Each case is planned exactly as
analysis/design.py `evaluate` (LIPM CoM path with the ZMP >= 10 mm inside the support polygon, every pose reachable,
knee 15–30° at the back of the slide, hip height on a 1 mm grid), and reports in addition:
  - the support polygon's fore-aft span through the role swap (train/v10: 30 mm at `raise`, where the measured ZMP
    margin fell to 1–3 mm while the CoM was still decelerating)
  - peak joint speed of the planned poses (quasi-static; train/v10 measured p99 213–236°/s at step 40 / 2.0 s against
    a planned peak given in the report, so the ratio calibrates the limit 307°/s)
  - torque p99 (quasi-static + LIPM inertia force), body lean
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
from design import LEAN_MAX_DEG, TAU_RATED, evaluate                                 # noqa: E402
from dynamic import MARGIN_MIN, N                                                    # noqa: E402
from gait import GaitModel                                                           # noqa: E402
from kinematics import D2R, contacts, foot_pose                                      # noqa: E402
from model import VDIR, apply_variant, load                                          # noqa: E402
from statics import convex_hull                                                      # noqa: E402

OUT = VDIR / "out"
ROBOTS = ("r1",)                      # cad/v5: r1 only
STEPS = (50.0, 55.0, 60.0, 65.0, 70.0, 75.0, 80.0)    # v12 (v11: 40–65)
CYCLES = (1.8,)                                       # v12 (v11: 2.0, 1.8, 1.6, 1.4)
SWEEP_TIMINGS = ("O4n", "L1", "L2")                   # v12: flat-first only (toe-first failed every v11 case)
# keyframe times (fractions of the half cycle): slide_mid, slide_end, then the two swap keyframes; swap_end = 1.
# 'ff' = flat-first swap (v4 / train/v10): transfer (A flat, B flat), raise (A flat, B switch), swap_end (A flat, B toe)
# 'tf' = toe-first swap (v11 candidate): raise (A toe, B toe: both feet on their toe pads, no wheel on the floor, so
#        nothing can roll back), transfer (A switch, B toe), swap_end (A flat, B toe)
TIMINGS = {
    "O4n": ((0.36, 0.72, 0.83, 0.915), "ff"),   # v10
    "L1": ((0.34, 0.68, 0.84, 0.92), "ff"),     # longer transfer (both flat) before the raise
    "L2": ((0.32, 0.64, 0.82, 0.92), "ff"),     # longer still
    "S1": ((0.38, 0.76, 0.86, 0.93), "ff"),     # longer slide, shorter swap
    # train/v13 (user 2026-11-11: look like the human moonwalk of example-video.mp4, where one foot slides ~90-100 %
    # of each half cycle and the swap is a ~0.1-0.15 s hand-over): longer slides, shorter flat-first swaps
    "S2": ((0.39, 0.78, 0.87, 0.935), "ff"),
    "S3": ((0.40, 0.80, 0.88, 0.94), "ff"),
    # train/v13: S2 with a trapezoidal slide: the slider reaches its cruise speed within the first `acc` of the slide
    # and keeps it to the last `acc` (human video: fast within ~10 % of the slide, even, then a short stop), instead of
    # the bell-shaped speed of three slide keyframes (zero at slide_start and slide_end, peak at slide_mid)
    "S2T": ((0.39, 0.78, 0.87, 0.935), "ff", 0.15),
    "S2T1": ((0.39, 0.78, 0.87, 0.935), "ff", 0.10),
    "H1": ((0.42, 0.84, 0.91, 0.955), "ff"),
    "H2": ((0.44, 0.88, 0.93, 0.965), "ff"),
    # cad/v5 (human video: heel lift ≈ 35°): the support foot's heel lift is split. The swap only rotates the feet
    # between flat and "lift" (switch-over + 4°); the new support foot rises from "lift" to the full face angle during
    # the slide's acceleration (slide_start -> slide_acc) and the old one comes down to "lift" during the deceleration
    # (slide_dec -> slide_end), so a larger face angle does not speed up the swap
    "S2TL": ((0.39, 0.78, 0.87, 0.935), "ff", 0.15, "lift"),
    "S3TL": ((0.40, 0.80, 0.88, 0.94), "ff", 0.15, "lift"),
    "H1TL": ((0.42, 0.84, 0.91, 0.955), "ff", 0.15, "lift"),
    "H2TL": ((0.44, 0.88, 0.93, 0.965), "ff", 0.15, "lift"),
    "TF1": ((0.36, 0.72, 0.83, 0.915), "tf"),
    "TF2": ((0.38, 0.76, 0.86, 0.93), "tf"),
}


def half_cycle(times, seq, acc=0.0, lift=None):
    m, e, k1, k2 = times
    if seq == "ff":
        rows = [("transfer", k1, "flat", "flat"), ("raise", k2, "flat", "switch")]
    else:
        rows = [("raise", k1, "toe", "toe"), ("transfer", k2, "switch", "toe")]
    kf = [dict(name="slide_start", t=0.0, A="toe", B="flat", B_y=0.5),
          dict(name="slide_mid", t=m, A="toe", B="flat", B_y=0.0),
          dict(name="slide_end", t=e, A="toe", B="flat", B_y=-0.5)]
    if acc:
        # trapezoid over the slide (0 .. e): cruise speed 1 / (1 - acc) of the mean; position at the end of the
        # acceleration = acc / (2 (1 - acc)) of the travel (B_y runs +0.5 -> -0.5)
        d = acc / (2 * (1 - acc))
        kf[1:1] = [dict(name="slide_acc", t=acc * e, A="toe", B="flat", B_y=0.5 - d)]
        kf[3:3] = [dict(name="slide_dec", t=(1 - acc) * e, A="toe", B="flat", B_y=-0.5 + d)]
    kf += [dict(name=n, t=t, A=a, B=b, B_y=-0.5) for n, t, a, b in rows]
    kf.append(dict(name="swap_end", t=1.0, A="flat", B="toe", B_y=-0.5))
    if lift:
        assert acc and seq == "ff", "the split heel lift needs the trapezoid's slide_acc / slide_dec keyframes"
        for k in kf:
            if k["name"] in ("slide_start", "slide_end"):
                k["A"] = "lift"
            if k["name"] == "swap_end":
                k["B"] = "lift"
    for k in kf[:-1]:
        k["pelvis_y"] = 0.0                    # replaced by the planned path (evaluate plans py itself)
    return kf
H_FINE = tuple(np.arange(140.0, 186.1, 1.0))
QD_LIMIT = 307.0                          # train/CLAUDE.md acceptance: joint speed p99 < 70 % x 438°/s


def setup(var, step, cycle, timing):
    timing = timing.rsplit("h", 1)[0] if timing[-1].isdigit() and "h" in timing else timing
    robot, gait = load()
    robot = apply_variant(robot, var)
    gait = copy.deepcopy(gait)
    gait["fast"]["step_length"] = step
    gait["fast"]["cycle_time"] = cycle
    gait["half_cycle"][var] = half_cycle(*TIMINGS[timing])            # (times, seq[, acc])
    return robot, gait


def swap_span(gm, ts):
    """Fore-aft span (mm) of the support polygon from slide_end to swap_end, per sample; and its value at `raise`."""
    kf = gm.kf
    ts_k = [k["t"] for k in kf]
    t_end = [k for k in kf if k["name"] == "slide_end"][0]["t"]
    spans = []
    for t in ts:
        if t < t_end:
            continue
        i = min(int(np.searchsorted(ts_k, t, side="right")) - 1, len(kf) - 2)
        a, b = kf[i], kf[i + 1]
        u = (t - a["t"]) / (b["t"] - a["t"])
        pts = []
        sideA = -1.0
        for x, yflat, th in ((sideA * gm.w / 2, 0.0, gm.theta[a["A"]] + u * (gm.theta[b["A"]] - gm.theta[a["A"]])),
                             (-sideA * gm.w / 2, (a["B_y"] + u * (b["B_y"] - a["B_y"])) * gm.s,
                              gm.theta[a["B"]] + u * (gm.theta[b["B"]] - gm.theta[a["B"]]))):
            ankle, pitch = foot_pose(gm.fg, yflat, th)
            pts += [(p[0], p[1]) for p in contacts(gm.fg, x, ankle, pitch)[0]]
        P = np.array(pts)
        spans.append((t, float(P[:, 1].max() - P[:, 1].min())))
    t_raise = [k for k in kf if k["name"] == "raise"][0]["t"]
    at_raise = min(spans, key=lambda s: abs(s[0] - t_raise))[1]
    return min(s[1] for s in spans), at_raise


def case(args):
    var, step, cycle, timing = args[:4]
    low = args[4] if len(args) > 4 else 0              # hip height this far below the most upright plan (mm)
    try:
        robot, gait = setup(var, step, cycle, timing)
        grid = H_FINE
        if low:
            up = next(r for r in json.loads((OUT / "analysis" / "tempo.json").read_text())
                      if r["var"] == var and r["step"] == step and r["cycle"] == cycle and r["timing"] == timing)
            grid = tuple(h for h in H_FINE if h <= up["H"] - low)
        r = evaluate(robot, gait, var, True, grid)
    except Exception as e:  # noqa: BLE001
        return dict(var=var, step=step, cycle=cycle, timing=timing, ok=False, why=f"error {e!r}")
    out = dict(var=var, step=step, cycle=cycle, timing=timing + (f"h{low}" if low else ""))
    if "trace" not in r:
        out.update(ok=False, why=r.get("why", "no plan"))
        return out
    gm = GaitModel(robot, gait, var)
    gm.s, gm.H = step, r["H"]
    ts = np.linspace(0.0, 1.0, N, endpoint=False)
    Th = cycle / 2
    py = np.array(r["trace"]["py"])
    samples = [gm.pose(t, None, 0, py=y) for t, y in zip(ts, py)]
    q = np.array([[lg.qh, lg.qk, lg.qa] for s in samples for lg in s.legs]).reshape(len(ts), 2, 3) / D2R
    # the second half mirrors the first with the legs swapped: close the loop leg A -> leg B
    qc = np.concatenate([q[:, 0, :], q[:, 1, :]], 0)
    qd = np.abs(np.diff(np.concatenate([qc, qc[:1]], 0), axis=0)) / (Th / len(ts))
    span_min, span_raise = swap_span(gm, ts)
    out.update(
        H=r["H"], feasible=r["feasible"], why=r.get("why", ""), zmp_fa=r["zmp_fa"], zmp_lat=r["zmp_lat"],
        zmp_where=r["zmp_fa_where"], m_star=r["m_star"], knee_back=r["knee_back"], lean_deg=r["lean_deg"],
        tau=r.get("tau_worst_p99"), qd_peak=qd.max(0).tolist(), span_min=span_min, span_raise=span_raise,
        acc_max=r["acc_max"], v_cov=r["v_cov"], speed=step / cycle,
        plan={k: r["trace"][k] for k in ("t", "py")},
        kf_t=[k["t"] for k in gm.kf], kf_names=[k["name"] for k in gm.kf], half_cycle=gm.kf,
        keyframe_pelvis_y=[float(np.interp(k["t"] * Th, r["trace"]["t"], r["trace"]["py"])) for k in gm.kf[:-1]],
    )
    out["ok"] = bool(r.get("ok") and r.get("torque_ok") and abs(r["lean_deg"]) <= LEAN_MAX_DEG)
    return out


LOW_H = (4, 8)                    # v11: lower-hip plans of the flat-first timings (room to move the pelvis forward)
LOW_STEPS, LOW_CYCLES = STEPS, CYCLES          # v12 (v11: 50–60, 1.8 / 1.6)
V13_STEPS, V13_CYCLES, V13_TIMINGS = (60.0, 65.0, 70.0), (1.8, 1.9, 2.0), ("L1", "S1", "S2", "S3", "H1", "H2", "S2T", "S2T1")
V5_STEPS, V5_CYCLES, V5_TIMINGS = (70.0, 80.0, 90.0, 100.0), (1.8, 1.9, 2.0), ("S2T", "S2TL", "S3TL", "H1TL")
V13_ONLY = os.environ.get("TEMPO_V13_ONLY")      # e.g. "S2T,S2T1:2.0:70" to replan a subset   # train/v13, r1 only


def main():
    t0 = time.time()
    if "--v13" in sys.argv:
        # train/v13: human-like timings for r1, merged into the existing tempo.json (other rows unchanged)
        res = json.loads((OUT / "analysis" / "tempo.json").read_text())
        steps, cycles, tims, lows = V13_STEPS, V13_CYCLES, V13_TIMINGS, (2, 4, 6)
        if V13_ONLY:
            a, b, c = V13_ONLY.split(":")
            tims, cycles, steps = tuple(a.split(",")), tuple(float(x) for x in b.split(",")), tuple(float(x) for x in c.split(","))
        jobs = list(itertools.product(("r1",), steps, cycles, tims))
        keys = {(v, s, c, t) for v, s, c, t in jobs}
        res = [r for r in res if (r["var"], r["step"], r["cycle"], r["timing"]) not in keys]
        with Pool(min(24, os.cpu_count() or 4)) as P:
            res += P.map(case, jobs)
        # lower-hip variants of the long-slide timings (room to move the pelvis forward, as L1h4 in v11 / v12)
        (OUT / "analysis" / "tempo.json").write_text(json.dumps(res))
        low_t = tims if V13_ONLY else ("S1", "S2", "S2T", "S2T1")
        low = list(itertools.product(("r1",), steps, cycles, low_t, lows))
        lk = {(v, s, c, f"{t}h{lo}") for v, s, c, t, lo in low}
        res = [r for r in res if (r["var"], r["step"], r["cycle"], r["timing"]) not in lk]
        with Pool(min(24, os.cpu_count() or 4)) as P:
            res += P.map(case, low)
    elif "--low" in sys.argv:
        # v11: after the main sweep, add lower-hip plans (timing name + "h<mm>") to tempo.json and the report
        res = json.loads((OUT / "analysis" / "tempo.json").read_text())
        res = [r for r in res if not r["timing"][-2:-1] == "h" and not r["timing"][-3:-2] == "h"]
        jobs = [(v, s, c, t, lo) for v, s, c, t, lo in itertools.product(ROBOTS, LOW_STEPS, LOW_CYCLES,
                                                                        ("O4n", "L1", "L2"), LOW_H)]
        with Pool(int(os.environ.get("TEMPO_PROCS", "12"))) as P:
            res += P.map(case, jobs)
    else:
        jobs = list(itertools.product(ROBOTS, V5_STEPS, V5_CYCLES, V5_TIMINGS))      # cad/v5
        with Pool(min(24, os.cpu_count() or 4)) as P:
            res = P.map(case, jobs)
    (OUT / "analysis").mkdir(parents=True, exist_ok=True)
    (OUT / "analysis" / "tempo.json").write_text(json.dumps(res))
    base = {r["var"]: r for r in res if r["step"] == 80.0 and r["cycle"] == 2.0 and r["timing"] == "S3TL"}   # cad/v5 nominal
    L = []
    w = L.append
    w("# cad/v5 phase 1 — tempo sweep for train/v14 (r1, 35° toe pad, split heel lift)\n")
    w(f"Generated by `analysis/tempo.py` on {time.strftime('%Y-%m-%d %H:%M')}. Do not edit by hand.\n")
    w("Robot geometry as built (r1, r3); the gait varies: step, cycle time, keyframe times (slide_mid / slide_end / "
      "two swap keyframes as fractions of the half cycle) and the swap order (ff = flat-first: transfer both flat, "
      "then raise; tf = toe-first: raise both on their toe pads, then transfer): " +
      ", ".join(f"{k} {v[0]} {v[1]}" for k, v in TIMINGS.items()) + ". Planning as `design.py` (LIPM CoM path, ZMP ≥ 10 mm, "
      "reachable, knee 15–30° at the back of the slide, torque p99 ≤ 0.216 N·m, mean lean ≤ 4°). "
      "Joint speed = peak of the planned quasi-static poses; the simulation adds the servo and the policy, so compare "
      "with the step 40 / 2.0 s / O4n row, which train/v10 measured at p99 230 (r1) / 233 (r3) °/s. "
      "Swap span = fore-aft extent of the support polygon at `raise` (train/v10: 30 mm measured).\n")
    for v in ROBOTS:
        b = base.get(v)
        w(f"## {v}\n")
        if b and "qd_peak" in b:
            w(f"Reference (cad/v5 nominal: step 80, 2.0 s, S3TL): planned peak joint speed hip / knee / ankle "
              f"{' / '.join(f'{x:.0f}' for x in b['qd_peak'])} °/s; swap span {b['span_raise']:.1f} mm.\n")
        w("| step | cycle | timing | speed | pass | H | ZMP fa / lat | m* | knee back | lean | τ p99 max | "
          "peak q̇ h / k / a | swap span at raise / min |")
        w("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
        for r in sorted((r for r in res if r["var"] == v), key=lambda r: (r["step"], -r["cycle"], r["timing"])):
            if "H" not in r:
                w(f"| {r['step']:.0f} | {r['cycle']:.1f} | {r['timing']} | {r['step'] / r['cycle']:.1f} | ✘ | — | "
                  f"{r.get('why', '')} | | | | | | |")
                continue
            w(f"| {r['step']:.0f} | {r['cycle']:.1f} | {r['timing']} | {r['speed']:.1f} | {'✔' if r['ok'] else '✘'} | "
              f"{r['H']:.0f} | {r['zmp_fa']:.1f} / {r['zmp_lat']:.1f} | {r['m_star']:.1f} | {r['knee_back']:.1f}° | "
              f"{r['lean_deg']:+.1f}° | {max(r['tau']) if r['tau'] else float('nan'):.3f} | "
              f"{' / '.join(f'{x:.0f}' for x in r['qd_peak'])} | {r['span_raise']:.1f} / {r['span_min']:.1f} |")
        w("")
    w(f"Runtime {time.time() - t0:.0f} s.")
    (OUT / "tempo_report.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    sys.exit(main())
