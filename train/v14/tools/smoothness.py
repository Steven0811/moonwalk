"""Smoothness metrics of a run_gait trace (v2's goal: less slide pause, less rocking at the role swap, less jitter).

    ~/Desktop/IsaacLab/_isaac_sim/python.sh ~/Desktop/moonwalk/train/v2/tools/smoothness.py <run folder> [<run folder> ...]

Pure numpy. Steady state only (half cycles >= 2). Several runs side by side for a comparison table.
  Slide pause      slider foot world velocity along Y during the slide (slide_start -> slide_end of each half):
                   pause ratio = min |v| over the middle 50 % of the slide (slide_mid in its centre) / mean |v| over the slide (1 = uniform,
                   0 = full stop), median over the halves; and the coefficient of variation of v.
  Rocking          foot roll (rotation about Y, both feet): RMS and mean per-half peak-to-peak (deg); pelvis roll
                   and pitch rate RMS (deg/s, from the 100 Hz root quaternion); static margin min / p5 and the time
                   with fore-aft or lateral margin < 10 mm (validate.py polygon rule); share of control steps with
                   fewer than 4 touching contact points.
  Jitter           tracking-error ripple: RMS of (q - q_target) minus its 0.1 s moving average (deg, per joint type,
                   max over sides); torque ripple: RMS of the 1 kHz servo torque minus its 20 ms moving average
                   (N·m); planned-target jerk RMS (deg/s^3, third difference of the 100 Hz targets).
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
TOL = 0.0005


def movavg(x, w):
    k = np.ones(w) / w
    return np.array([np.convolve(x[:, j], k, "same") for j in range(x.shape[1])]).T


def roll_pitch(qs):
    out = []
    for q in qs:
        R = quat_to_R(q)
        out.append((math.atan2(-R[2, 0], R[2, 2]), math.atan2(R[2, 1], R[1, 1])))
    return np.array(out)


def metrics(folder: Path):
    z = np.load(folder / "trace.npz", allow_pickle=True)
    meta = json.loads((folder / "summary.json").read_text())
    robot = load_robot()
    t = z["t"]
    T = float(z["cycle"])
    T2 = T / 2
    t0 = float(z["t_startup"])
    tg = np.nan_to_num(z["tc"], nan=-1.0) if "tc" in z.files else t - t0 + 0.25 * T2
    half = np.floor(tg / T2).astype(int)
    st = (t >= t0) & (half >= 2)
    out = {"run": folder.name, "conditions": meta.get("conditions"), "survived_s": meta.get("survived_s")}

    se_frac = float(z['kf_t'][list(z['kf_names']).index('slide_end')]) if 'kf_t' in z.files else 0.5
    lead = float(z['slide_lead']) if 'slide_lead' in z.files else 0.0
    out["timing"] = meta.get("timing", "v2") + " / " + meta.get("pelvis", "keyframes")
    # --- continuity of the whole body (v3): pelvis backward speed over the steady state (0.1 s moving average)
    by = z["base"][:, 1] * 1000
    vb = np.gradient(by, 0.01)
    vbs = np.convolve(vb, np.ones(10) / 10, "same")[st]
    out["pelvis_speed_mean_mm_s"] = float(-vbs.mean())
    out["pelvis_speed_cov"] = float(vbs.std() / abs(vbs.mean()))
    out["pelvis_forward_time_pct"] = float(100 * np.mean(vbs > 2.0))
    # v4: never-stopping pelvis: time the pelvis is not moving backward at >= 2 mm/s (stalled or forward), and the
    # 1st-percentile backward speed (> 0 = it kept moving backward)
    out["pelvis_stall_time_pct"] = float(100 * np.mean(vbs > -2.0))
    out["pelvis_backward_speed_p1_mm_s"] = float(np.percentile(-vbs, 1))
    fv = np.abs(np.convolve(np.gradient(z["feet"][:, 0, 1] * 1000, 0.01), np.ones(5) / 5, "same")), \
        np.abs(np.convolve(np.gradient(z["feet"][:, 1, 1] * 1000, 0.01), np.ones(5) / 5, "same"))
    out["slide_duty_pct"] = float(100 * np.mean((np.maximum(fv[0], fv[1]) > 10.0)[st]))
    # --- slide pause
    feet = z["feet"]
    vy = np.gradient(feet[:, :, 1], 0.01, axis=0) * 1000
    ratios, covs = [], []
    for h in range(2, half.max()):
        idx = np.where(st & (half >= h - 1) & (half <= h))[0]
        if len(idx) < 10:
            continue
        th = tg[idx] - h * T2
        sl = 1 if h % 2 == 0 else 0                     # slider = R when L is the support (even halves)
        m = (th >= -lead) & (th <= se_frac * T2)
        v = np.abs(vy[idx[m], sl])
        if len(v) < 10:
            continue
        n = len(v)
        mid = v[int(0.25 * n): int(0.75 * n)]               # middle half of the slide (slide_mid at its centre)
        ratios.append(mid.min() / v.mean())
        covs.append(v[int(0.1 * n): int(0.9 * n)].std() / v.mean())
    out["slide_pause_ratio"] = float(np.median(ratios)) if ratios else None
    out["slide_speed_cov"] = float(np.median(covs)) if covs else None

    # --- rocking
    fq = z["foot_quat"]
    rp = np.stack([roll_pitch(fq[st, k]) for k in range(2)], axis=1)      # (n, 2 feet, roll/pitch)
    roll = rp[:, :, 0] * D
    out["foot_roll_rms_deg"] = float(np.sqrt((roll ** 2).mean()))
    p2p = []
    for h in range(2, half.max()):
        m = half[st] == h
        if m.sum() > 10:
            p2p.append(float(roll[m].max() - roll[m].min()))
    out["foot_roll_p2p_per_half_deg"] = float(np.mean(p2p)) if p2p else None
    if "root_quat" in z.files:
        rq = roll_pitch(z["root_quat"][st])
        out["pelvis_roll_rate_rms_deg_s"] = float(np.sqrt((np.gradient(rq[:, 0], 0.01) ** 2).mean()) * D)
        out["pelvis_pitch_rate_rms_deg_s"] = float(np.sqrt((np.gradient(rq[:, 1], 0.01) ** 2).mean()) * D)
        # shake: pelvis roll / pitch minus their 0.2 s moving average (components above ~5 Hz), RMS
        hp = rq - movavg(rq, 20)
        out["pelvis_shake_rms_deg"] = [float(np.sqrt((hp[20:-20, 0] ** 2).mean()) * D),
                                       float(np.sqrt((hp[20:-20, 1] ** 2).mean()) * D)]
    else:
        out["pelvis_pitch_rate_rms_deg_s"] = float(np.sqrt((np.gradient(z["pitch"][st], 0.01) ** 2).mean()) * D)
    fc = FootContacts(robot, meta["variant"])
    wheels = z["wheels"] if meta["variant"] == "wheel" else None
    fa, la, few = [], [], 0
    for i in np.where(st)[0]:
        pts = []
        for k in range(2):
            P = fc.points(feet[i, k], fq[i, k], wheels[i, k] if wheels is not None else None)
            for Q in P.values():
                pts += [q[:2] for q in Q[Q[:, 2] < TOL]]
        few += len(pts) < 4
        if len(pts) >= 3:
            f_, l_ = margins(hull(np.array(pts)), z["com"][i, :2])
            fa.append(f_ * 1000)
            la.append(l_ * 1000)
    fa, la = np.array(fa), np.array(la)
    out["margin_min_mm"] = [float(fa.min()), float(la.min())]
    out["margin_p5_mm"] = [float(np.percentile(fa, 5)), float(np.percentile(la, 5))]
    out["margin_below_10mm_pct"] = float(100 * np.mean(np.minimum(fa, la) < 10))
    out["fewer_than_4_contacts_pct"] = float(100 * few / max(st.sum(), 1))

    # --- jitter
    e = (z["q"][st] - (z["q_plan"] if "q_plan" in z.files else z["q_tgt"])[st]) * D   # v5: vs the plan (ILC offsets the sent target)
    rip = e - movavg(e, 10)
    rr = np.sqrt((rip[10:-10] ** 2).mean(0))
    out["track_ripple_rms_deg"] = {k: float(max(rr[i], rr[i + 3])) for i, k in enumerate(("hip", "knee", "ankle"))}
    tau = z["tau"][int(round(t0 / 0.001)):]
    i0 = int(np.searchsorted(t, t0 - 1e-9))
    hp = np.repeat(half[i0:], 10)[: len(tau)]
    tau = tau[: len(hp)][hp >= 2]
    tr = np.sqrt(((tau - movavg(tau, 20))[100:-100] ** 2).mean(0))
    out["torque_ripple_rms_Nm"] = {k: float(max(tr[i], tr[i + 3])) for i, k in enumerate(("hip", "knee", "ankle"))}
    qt = z["q_tgt"][st] * D
    jerk = np.diff(qt, 3, axis=0) / 0.01 ** 3
    jr = np.sqrt((jerk ** 2).mean(0))
    out["target_jerk_rms_deg_s3"] = {k: float(max(jr[i], jr[i + 3])) for i, k in enumerate(("hip", "knee", "ankle"))}
    return out


def main(folders):
    res = [metrics(Path(f)) for f in folders]
    for r in res:
        (Path([f for f in folders if Path(f).name == r["run"]][0]) / "smoothness.json").write_text(json.dumps(r, indent=1))
    keys = [("timing", "timing preset"), ("survived_s", "survived [s]"),
            ("pelvis_speed_mean_mm_s", "pelvis backward speed mean [mm/s]"),
            ("pelvis_speed_cov", "pelvis speed CoV (lower = steadier)"),
            ("pelvis_forward_time_pct", "time pelvis moves forward [%]"),
            ("pelvis_stall_time_pct", "time pelvis not moving back >= 2 mm/s [%]"),
            ("pelvis_backward_speed_p1_mm_s", "pelvis backward speed p1 [mm/s]"),
            ("slide_duty_pct", "time a foot slides > 10 mm/s [%]"), ("slide_pause_ratio", "slide pause ratio (1 = no pause)"),
            ("slide_speed_cov", "slide speed CoV"), ("foot_roll_rms_deg", "foot roll RMS [deg]"),
            ("foot_roll_p2p_per_half_deg", "foot roll p2p per half [deg]"),
            ("pelvis_roll_rate_rms_deg_s", "pelvis roll rate RMS [deg/s]"),
            ("pelvis_pitch_rate_rms_deg_s", "pelvis pitch rate RMS [deg/s]"),
            ("pelvis_shake_rms_deg", "pelvis shake RMS roll/pitch [deg] (>5 Hz)"),
            ("margin_min_mm", "margin min fa/lat [mm]"), ("margin_p5_mm", "margin p5 fa/lat [mm]"),
            ("margin_below_10mm_pct", "time margin < 10 mm [%]"), ("fewer_than_4_contacts_pct", "< 4 contacts [%]"),
            ("track_ripple_rms_deg", "tracking ripple RMS [deg] h/k/a"),
            ("torque_ripple_rms_Nm", "torque ripple RMS [N·m] h/k/a"),
            ("target_jerk_rms_deg_s3", "target jerk RMS [deg/s³] h/k/a")]

    def fmt(v):
        if v is None:
            return "—"
        if isinstance(v, dict):
            return " / ".join(f"{x:.3g}" for x in v.values())
        if isinstance(v, str):
            return v
        if isinstance(v, list):
            return " / ".join(f"{x:.1f}" for x in v)
        return f"{v:.3g}"
    print("| metric | " + " | ".join(r["run"] for r in res) + " |")
    print("|---|" + "---|" * len(res))
    for k, lab in keys:
        print(f"| {lab} | " + " | ".join(fmt(r.get(k)) for r in res) + " |")


if __name__ == "__main__":
    main(sys.argv[1:])
