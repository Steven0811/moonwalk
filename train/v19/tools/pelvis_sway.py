"""v17: pelvis sway of a run (user 2026-11-17: "骨盆的晃動變小").

    python3 tools/pelvis_sway.py <runs/gait/<run>> [--t0 8] [--json out.json]

From trace.npz (100 Hz control samples): root position `base` (m, world; +Y forward, X lateral, Z up) and
`root_quat` (x, y, z, w: Isaac Lab 3.0 order, as lib/controller.pelvis_pitch; checked below against the trace's own
`pitch` column, which is in RAD (measured: 0.039 = 2.24 deg); a first draft assumed (w, x, y, z) and the check caught it: 3.9 deg off).
Steady part only (t >= t0, default 8 s: start-up + ramp + 2 cycles).

Reported (all on the steady part):
  roll / pitch / yaw     std (deg) and per-cycle peak-to-peak (median over cycles); yaw after removing a linear trend
  roll / pitch / yaw rate RMS (deg/s), from central differences of the unwrapped angles, 50 ms moving average
  z bob                  per-cycle peak-to-peak of the pelvis height (mm), median over cycles
  lateral sway           per-cycle peak-to-peak of X after removing a linear trend (mm) (drift is reported elsewhere)
  speed CoV              std / mean of the backward speed (-dY/dt, 50 ms moving average); + mean = moving backward
  acc RMS                fore-aft, lateral, vertical acceleration RMS (m/s^2), 50 ms moving averages
  sway index             the single number v17 minimises: pitch rate RMS / 10 + roll rate RMS / 10 + z bob / 2 mm
                         + lateral sway / 5 mm  (each term ~1 for the v13 policy on cad/v7; see README)
Sign check (general rule 2): `pitch` from root_quat must equal the trace's `pitch` column (nose up > 0) to 0.05 deg,
otherwise the script stops.
"""
import argparse
import json
from pathlib import Path

import numpy as np


def ma(x, w):
    if w <= 1:
        return x
    k = np.ones(w) / w
    return np.convolve(np.pad(x, (w // 2, w - 1 - w // 2), mode="edge"), k, "valid")


def euler_zyx(q):
    """(x, y, z, w) -> roll (about Y, the forward axis), pitch (about X, the lateral axis), yaw (about Z), rad.
    The robot's forward axis is +Y, so 'pitch' (nose up/down) is a rotation about X and 'roll' (side tilt) about Y."""
    x, y, z, w = q.T
    # rotation matrix entries
    r00 = 1 - 2 * (y * y + z * z); r01 = 2 * (x * y - w * z); r02 = 2 * (x * z + w * y)
    r10 = 2 * (x * y + w * z); r11 = 1 - 2 * (x * x + z * z); r12 = 2 * (y * z - w * x)
    r20 = 2 * (x * z - w * y); r21 = 2 * (y * z + w * x); r22 = 1 - 2 * (x * x + y * y)
    # forward axis (body +Y) in the world, and the body up axis
    fwd = np.stack([r01, r11, r21], 1)
    up = np.stack([r02, r12, r22], 1)
    yaw = np.arctan2(-fwd[:, 0], fwd[:, 1])                    # + = turning left (forward axis toward -X)
    pitch = np.arctan2(fwd[:, 2], np.hypot(fwd[:, 0], fwd[:, 1]))  # + = nose up
    # roll: tilt of the up axis sideways, measured in the plane normal to the forward axis
    side = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
    side /= np.linalg.norm(side, axis=1, keepdims=True)
    roll = np.arcsin(np.clip(np.sum(up * side, 1), -1, 1))       # + = up axis toward the right side (-X x ... )
    return roll, pitch, yaw


def per_cycle_p2p(t, x, cycle):
    out = []
    k = np.floor((t - t[0]) / cycle).astype(int)
    for c in np.unique(k):
        m = k == c
        if (t[m][-1] - t[m][0]) > 0.95 * cycle - 0.02:
            out.append(np.ptp(x[m]))
    return float(np.median(out)) if out else float("nan"), len(out)


def analyse(run: Path, t0: float = 8.0) -> dict:
    d = np.load(run / "trace.npz", allow_pickle=True)
    t = d["t"]; m = t >= t0
    if d["fallen"][m].any():
        m &= np.cumsum(d["fallen"]) == 0
    t = t[m]; base = d["base"][m]; q = d["root_quat"][m]
    cycle = float(d["cycle"])
    dt = float(np.median(np.diff(t)))
    roll, pitch, yaw = euler_zyx(q)
    err = float(np.max(np.abs(np.degrees(pitch) - np.degrees(d["pitch"][m]))))   # trace `pitch` is in rad (measured)
    if err > 0.05:
        raise SystemExit(f"pitch sign / convention check failed: max |quat pitch - trace pitch| = {err:.3f} deg")
    yaw = np.unwrap(yaw)
    yaw_dt = yaw - np.polyval(np.polyfit(t, yaw, 1), t)
    w = max(1, int(round(0.05 / dt)))
    res = {"run": run.name, "t0": t0, "seconds": float(t[-1] - t[0]), "cycle_s": cycle, "pitch_check_deg": float(err)}
    for nm, a in (("roll", roll), ("pitch", pitch), ("yaw", yaw_dt)):
        a = np.degrees(a)
        rate = ma(np.gradient(a, dt), w)
        p2p, nc = per_cycle_p2p(t, a, cycle)
        res[nm] = {"mean": float(np.mean(a)), "std": float(np.std(a)), "p2p_cycle": p2p, "min": float(a.min()),
                   "max": float(a.max()), "rate_rms": float(np.sqrt(np.mean(rate ** 2)))}
    res["n_cycles"] = nc
    x, y, z = (base[:, i] * 1000 for i in range(3))
    x_dt = x - np.polyval(np.polyfit(t, x, 1), t)
    res["z_bob_mm"] = per_cycle_p2p(t, z, cycle)[0]
    res["lateral_sway_mm"] = per_cycle_p2p(t, x_dt, cycle)[0]
    vb = -ma(np.gradient(y, dt), w)                      # backward speed, mm/s (+ = moving backward)
    res["speed_mean_mm_s"] = float(vb.mean())
    res["speed_cov"] = float(vb.std() / vb.mean()) if vb.mean() > 1 else float("nan")
    acc = {}
    for nm, s in (("fore_aft", y), ("lateral", x), ("vertical", z)):
        v = ma(np.gradient(s / 1000, dt), w)
        acc[nm] = float(np.sqrt(np.mean(ma(np.gradient(v, dt), w) ** 2)))
    res["acc_rms_m_s2"] = acc
    res["sway_index"] = float(res["pitch"]["rate_rms"] / 10 + res["roll"]["rate_rms"] / 10 + res["z_bob_mm"] / 2
                              + res["lateral_sway_mm"] / 5)
    return res


def line(r):
    return (f"{r['run']:<44} pitch std {r['pitch']['std']:.2f}° p2p {r['pitch']['p2p_cycle']:.2f}° rate {r['pitch']['rate_rms']:.1f}°/s | "
            f"roll std {r['roll']['std']:.2f}° p2p {r['roll']['p2p_cycle']:.2f}° rate {r['roll']['rate_rms']:.1f}°/s | "
            f"yaw p2p {r['yaw']['p2p_cycle']:.2f}° | z bob {r['z_bob_mm']:.2f} mm | lat sway {r['lateral_sway_mm']:.2f} mm | "
            f"speed {r['speed_mean_mm_s']:.1f} mm/s CoV {r['speed_cov']:.2f} | acc y/x/z {r['acc_rms_m_s2']['fore_aft']:.2f}/"
            f"{r['acc_rms_m_s2']['lateral']:.2f}/{r['acc_rms_m_s2']['vertical']:.2f} | SWAY {r['sway_index']:.2f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--t0", type=float, default=8.0)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    out = []
    for r in a.runs:
        res = analyse(Path(r), a.t0)
        out.append(res)
        print(line(res))
    if a.json:
        Path(a.json).write_text(json.dumps(out if len(out) > 1 else out[0], indent=1))
