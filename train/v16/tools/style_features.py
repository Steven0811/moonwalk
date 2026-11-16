"""v13: moonwalk style features of the human reference (video keypoints) and of a robot run, on a common phase axis.

    python3 tools/style_features.py human <angles.json> [--out human_style.json]
    python3 tools/style_features.py robot <runs/gait/<run>> [--out robot_style.json]

Phase phi in [0, 1) of one half cycle (one slide): phi = 0 when the sliding foot starts to move back (its backward
speed rises through 30 % of its peak), phi = 1 when the other foot starts its slide. Per phi bin (20 bins), median over
the half cycles:
  rel      (sliding foot - support foot) fore-aft position / leg length (thigh + shank); + = sliding foot ahead
  v_slide  sliding foot backward speed / its mean over the half cycle
  v_pelvis pelvis backward speed / its mean over the half cycle
  knee_slide, knee_sup, hip_slide, hip_sup   joint angles (deg), robot.yaml conventions (hip + = leg forward,
           knee + = flexion); human hip = thigh relative to the trunk line (shoulder centre - hip centre)
  lean     trunk / pelvis forward lean (deg); robot: pelvis ahead of the ankles' midpoint / hip height (atan)
Summary: slide duty (fraction of the half cycle the sliding foot moves back faster than 30 % of its peak), half-cycle
time, slide length / leg, pelvis speed CoV, knee ranges.
Sign check (general rule 2): in the human video the dancer faces screen-left and moves screen-right; forward = -x image,
so a backward-moving foot has a negative forward speed (checked: the pelvis forward speed is negative in every
steady frame, i.e. the dancer moves backward).
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

NB = 20
LEG_R1 = 0.152   # m, r1 thigh 80 + shank 72 mm (snapshot/robot_r1.yaml)


def smooth(x, w):
    if w <= 1:
        return x
    return np.convolve(np.pad(x, (w // 2, w // 2), mode="edge"), np.ones(w) / w, "valid")


def halves(t, vL, vR):
    """Slide segments: (start time, side) where a foot's backward speed rises through 30 % of its peak."""
    ev = []
    for side, v in (("L", vL), ("R", vR)):
        b = -v                                    # backward speed
        thr = 0.3 * np.percentile(b, 98)
        on = b > thr
        for i in range(1, len(t)):
            if on[i] and not on[i - 1]:
                ev.append((t[i], side))
    ev.sort()
    return ev, None


def binned(phi, x):
    out = []
    for k in range(NB):
        m = (phi >= k / NB) & (phi < (k + 1) / NB)
        out.append(float(np.median(x[m])) if m.any() else float("nan"))
    return out


def features(t, yL, yR, yP, ang, lean, leg, dt_smooth, events=None):
    """t (s); yL, yR, yP fore-aft positions (forward +); ang: dict side -> (hip, knee) deg arrays.
    events: [(t_start, sliding side), ...] half-cycle starts; None = detect from the foot speeds (human video)."""
    w = max(1, int(round(dt_smooth / np.median(np.diff(t)))))
    yL, yR, yP = smooth(yL, w), smooth(yR, w), smooth(yP, w)
    vL, vR, vP = np.gradient(yL, t), np.gradient(yR, t), np.gradient(yP, t)
    if events is None:
        ev, _ = halves(t, vL, vR)
    else:
        ev = events
    # keep alternating events only (L, R, L, ...)
    keep = []
    for e in ev:
        if not keep or keep[-1][1] != e[1]:
            keep.append(e)
    rows = {k: [] for k in ("phi", "rel", "v_slide", "v_pelvis", "knee_slide", "knee_sup", "hip_slide", "hip_sup", "lean")}
    summ = {"half_s": [], "duty": [], "slide_leg": [], "pelvis_cov": []}
    for (t0, s), (t1, _) in zip(keep[:-1], keep[1:]):
        m = (t >= t0) & (t < t1)
        if m.sum() < 8:
            continue
        o = "R" if s == "L" else "L"
        ys, yo, vs = (yL, yR, vL) if s == "L" else (yR, yL, vR)
        phi = (t[m] - t0) / (t1 - t0)
        rows["phi"].append(phi)
        rows["rel"].append((ys[m] - yo[m]) / leg)
        rows["v_slide"].append(-vs[m] / max(1e-9, np.mean(-vs[m])))
        rows["v_pelvis"].append(-vP[m] / max(1e-9, np.mean(-vP[m])))
        rows["hip_slide"].append(ang[s][0][m]); rows["knee_slide"].append(ang[s][1][m])
        rows["hip_sup"].append(ang[o][0][m]); rows["knee_sup"].append(ang[o][1][m])
        rows["lean"].append(lean[m])
        b = -vs[m]
        summ["half_s"].append(t1 - t0)
        summ["duty"].append(float(np.mean(b > 0.3 * b.max())))
        summ["slide_leg"].append(float((ys[m].max() - ys[m].min()) / leg))
        vp = -vP[m]
        summ["pelvis_cov"].append(float(np.std(vp) / np.mean(vp)))
    phi = np.concatenate(rows.pop("phi"))
    prof = {k: binned(phi, np.concatenate(v)) for k, v in rows.items()}
    s = {k: [float(np.median(v)), float(np.min(v)), float(np.max(v)), len(v)] for k, v in summ.items()}
    return {"phi": [(k + 0.5) / NB for k in range(NB)], "profile": prof, "summary": s}


def human(path):
    o = json.load(open(path))
    t = np.array(o["t"])
    leg = float(np.median(np.r_[o["L_leg_px"], o["R_leg_px"]]))
    ang = {s: (np.array(o[f"{s}_hip"]), np.array(o[f"{s}_knee"])) for s in "LR"}
    # steady part only: the dancer stops after ~3.6 s
    m = t < 3.6
    ang = {s: (a[m], b[m]) for s, (a, b) in ang.items()}
    f = features(t[m], np.array(o["L_ankle_fwd"])[m], np.array(o["R_ankle_fwd"])[m], np.array(o["hip_fwd"])[m],
                 ang, np.array(o["lean"])[m], leg, 5 / 23.976)
    f["leg_units"] = f"px ({leg:.0f} px thigh + shank)"
    return f


def quat_pitch(q):
    """Rotation about +X (x, y, z, w quaternion, as the trace stores it); + = toe up."""
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    return np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))


def robot(run):
    z = np.load(Path(run) / "trace.npz")
    t = z["t"]; g = z["phase"] == "gait"; g &= t > t[g][0] + 2 * float(z["cycle"])      # steady state
    q = np.degrees(z["q"][g])
    ang = {"L": (q[:, 0], q[:, 1]), "R": (q[:, 3], q[:, 4])}
    feet = z["feet"][g]; base = z["base"][g]
    lean = np.degrees(np.arctan2(base[:, 1] - feet[:, :, 1].mean(1), base[:, 2]))
    # half-cycle starts from the gait clock (slide_start of each half), slider = the foot that is not the support
    th = float(z["cycle"]) / 2; tc = z["tc"][g]; sup = z["support"][g]; tt = t[g]
    k = np.floor(tc / th); idx = np.nonzero(np.diff(k) > 0)[0] + 1
    events = []
    for a, b in zip(idx[:-1], idx[1:]):
        s = sup[(a + b) // 2]
        events.append((float(tt[a]), "R" if s == "L" else "L"))
    f = features(tt, feet[:, 0, 1], feet[:, 1, 1], base[:, 1], ang, lean, LEG_R1, 0.03, events)
    # support-foot pitch (heel lift + = heel up), per phi, from the trace support label
    sup = z["support"][g]; fp = quat_pitch(z["foot_quat"][g])
    heel = np.where(sup == "L", -fp[:, 0], -fp[:, 1])
    f["summary"]["support_heel_lift_deg"] = [float(np.percentile(heel, 50)), float(np.percentile(heel, 5)),
                                             float(np.percentile(heel, 95)), int(len(heel))]
    f["leg_units"] = f"m ({LEG_R1 * 1000:.0f} mm thigh + shank)"
    return f


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=("human", "robot"))
    ap.add_argument("src")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    f = human(a.src) if a.kind == "human" else robot(a.src)
    if a.out:
        json.dump(f, open(a.out, "w"), indent=1)
    s = f["summary"]
    print(f"{a.kind}: " + ", ".join(f"{k} {v[0]:.3g} [{v[1]:.3g}, {v[2]:.3g}] n={v[3]}" for k, v in s.items()))
    p = f["profile"]
    print(" phi   rel  v_sl v_pel knee_sl knee_sup hip_sl hip_sup lean")
    for k in range(0, NB, 2):
        print(f"{f['phi'][k]:.2f} " + " ".join(f"{p[c][k]:6.2f}" for c in ("rel", "v_slide", "v_pelvis", "knee_slide",
                                                                           "knee_sup", "hip_slide", "hip_sup", "lean")))
