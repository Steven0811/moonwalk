"""v20 step 1b/2: score a floor replay (tools/replay_floor.py) against the real log, per stage and per env.

    ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/replay_score.py runs/replay/<name> [--env K] [--plot]

Per stage segment (holds are context only):
  - joints: sim encoder - real encoder, RMS and p99 per joint (deg)
  - lean (forward > 0): sim -(pelvis pitch) vs real `lean_deg`; RMS of the difference and of the CHANGE since the
    stage start (the real lean has an IMU / play offset)
  - foot world pitch (toe up > 0, from the encoders like the real `*_foot_world_pitch_deg`:
    -lean + hip - knee + ankle) vs real; also the true sim foot pitch
  - fall: |lean change since the stage start| > 8 deg (the host guard's abort level), real outcome vs sim
  - brief §2 failure 1 (2 L up, s >= 0.5): flat R foot heel up >= 2 deg (foot pitch <= start - 2) ; failure 2
    (3 L slide, last 10 %): lean rises >= 2 deg
Writes <run>/score.md (+ score.json); --plot writes <run>/replay_env<K>.png.
"""
import argparse
import json
from pathlib import Path

import numpy as np

J = ["L_hip", "L_knee", "L_ankle", "R_hip", "R_knee", "R_ankle"]


def foot_pitch_enc(lean, q):
    """(T,) lean fwd+, (T, 6) joints deg -> (T, 2) foot world pitch toe up +, as the firmware log computes it."""
    return np.stack([-lean + q[:, 0] - q[:, 1] + q[:, 2], -lean + q[:, 3] - q[:, 4] + q[:, 5]], 1)


def quat_pitch(qt):
    x, y, z, w = [qt[..., i] for i in range(4)]
    return np.degrees(np.arctan2(2 * (y * z + x * w), 1 - 2 * (x * x + z * z)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--plot", action="store_true")
    ap.add_argument("--env", type=int, default=None)
    a = ap.parse_args()
    run = Path(a.run)
    R = np.load(run / "real.npz", allow_pickle=True)
    S = np.load(run / "replay.npz", allow_pickle=True)
    grid = json.loads((run / "grid.json").read_text())
    segs = [json.loads(s) for s in R["segments"]]
    ts = S["t"]
    n_env = S["enc"].shape[1]
    # real series on the sim clock (zero-order hold, as replayed)
    jr = np.clip(np.searchsorted(R["t"], ts, side="right") - 1, 0, len(R["t"]) - 1)
    r_meas, r_lean, r_fp, r_seg, r_gyr = R["meas"][jr], R["lean"][jr], R["foot_pitch"][jr], R["seg"][jr], R["gyro"][jr]
    covered = ts <= R["t"][-1]
    lines = [f"# Floor replay score: {run.name}", "",
             f"Session {segs[0][0]} ({len(segs)} segments, {ts[-1]:.1f} s replayed), {n_env} env(s). Isaac Sim PhysX "
             f"dt 1 ms, 100 Hz, robot on the floor, logged commands; settle {float(S['settle']):.1f} s before t = 0.", ""]
    out = {"run": run.name, "envs": []}
    envs = range(n_env) if a.env is None else [a.env]
    for k in envs:
        lean_s = -S["pitch"][:, k]
        enc = S["enc"][:, k]
        fp_s = foot_pitch_enc(lean_s, enc)
        fp_true = quat_pitch(S["foot_quat"][:, k])
        rate_x = S["rate"][:, k, 0]
        g = grid[k] if k < len(grid) else {}
        lines += [f"## env {k}: {json.dumps(g)}", "",
                  "| stage | real outcome | sim fell (|Δlean| > 8°) | Δlean max real / sim (°) | joint RMS (°) L hip..R ankle | "
                  "lean RMS abs / Δ (°) | foot pitch RMS L / R (°) | fail-1 real / sim | fail-2 real / sim |",
                  "|---|---|---|---|---|---|---|---|---|"]
        er = {"env": k, "grid": g, "stages": []}
        for si, (folder, step, outcome, hold, t0) in enumerate(segs):
            if hold:
                continue
            m = (r_seg == si) & covered
            if m.sum() < 5:
                continue
            i = np.where(m)[0]
            i0 = i[0]
            dj = enc[i] - r_meas[i]
            j_rms = np.sqrt((dj ** 2).mean(0))
            dl_r = r_lean[i] - r_lean[i0]
            dl_s = lean_s[i] - lean_s[i0]
            fell_s = bool(np.abs(dl_s).max() > 8.0)
            fell_s_t = float(ts[i[np.argmax(np.abs(dl_s) > 8.0)]] - ts[i0]) if fell_s else None
            lean_rms = float(np.sqrt(((lean_s[i] - r_lean[i]) ** 2).mean()))
            dlean_rms = float(np.sqrt(((dl_s - dl_r) ** 2).mean()))
            fp_rms = np.sqrt(((fp_s[i] - r_fp[i]) ** 2).mean(0))
            nI = len(i)
            f1 = f2 = ("", "")
            if step == "2 L up":
                h = i[nI // 2:]
                f1r = bool((r_fp[h, 1] - r_fp[i0, 1]).min() <= -2.0)
                f1s = bool((fp_s[h, 1] - fp_s[i0, 1]).min() <= -2.0)
                f1 = ("yes" if f1r else "no", "yes" if f1s else "no")
            if step == "3 L slide":
                h = i[int(nI * 0.9):]
                f2r = bool(r_lean[h].max() - r_lean[h[0]] >= 2.0)
                f2s = bool(lean_s[h].max() - lean_s[h[0]] >= 2.0)
                f2 = ("yes" if f2r else "no", "yes" if f2s else "no")
            lines.append(f"| {step} | {outcome[:40]} | {'**yes** at %.1f s' % fell_s_t if fell_s else 'no'} | "
                         f"{dl_r[np.argmax(np.abs(dl_r))]:+.1f} / {dl_s[np.argmax(np.abs(dl_s))]:+.1f} | "
                         f"{' '.join(f'{x:.2f}' for x in j_rms)} | {lean_rms:.2f} / {dlean_rms:.2f} | "
                         f"{fp_rms[0]:.2f} / {fp_rms[1]:.2f} | {' / '.join(f1)} | {' / '.join(f2)} |")
            er["stages"].append({"step": step, "folder": folder, "real": outcome, "sim_fell": fell_s,
                                 "sim_fell_t": fell_s_t, "dlean_max_real": float(dl_r[np.argmax(np.abs(dl_r))]),
                                 "dlean_max_sim": float(dl_s[np.argmax(np.abs(dl_s))]),
                                 "joint_rms": j_rms.round(3).tolist(),
                                 "joint_p99": np.percentile(np.abs(dj), 99, 0).round(3).tolist(),
                                 "lean_rms": lean_rms, "dlean_rms": dlean_rms, "foot_pitch_rms": fp_rms.round(3).tolist(),
                                 "fail1": f1, "fail2": f2})
        lines.append("")
        out["envs"].append(er)
        if a.plot:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(5, 1, figsize=(14, 13), sharex=True)
            ax[0].plot(ts, r_lean, color="#1f77b4", label="real lean_deg")
            ax[0].plot(ts, lean_s, color="#d62728", label="sim lean")
            ax[0].set_ylabel("lean (°, fwd +)")
            for c, (lab, col) in enumerate((("L", "#2ca02c"), ("R", "#9467bd"))):
                ax[1].plot(ts, r_fp[:, c], color=col, label=f"{lab} real")
                ax[1].plot(ts, fp_s[:, c], color=col, ls="--", label=f"{lab} sim (encoders)")
            ax[1].set_ylabel("foot world pitch (°)")
            for jj, col in zip((2, 5), ("#2ca02c", "#9467bd")):
                ax[2].plot(ts, r_meas[:, jj], color=col, label=f"{J[jj]} real")
                ax[2].plot(ts, enc[:, jj], color=col, ls="--", label=f"{J[jj]} sim")
            ax[2].set_ylabel("ankle encoder (°)")
            ax[3].plot(ts, r_gyr[:, 0], color="#1f77b4", label="real imu_gyr_x")
            ax[3].plot(ts, rate_x, color="#d62728", label="sim pelvis rate x")
            ax[3].set_ylabel("°/s")
            ax[4].plot(ts, S["f_feet"][:, k, 0], color="#2ca02c", label="L foot link (toe pad)")
            ax[4].plot(ts, S["f_feet"][:, k, 1], color="#9467bd", label="R foot link (toe pad)")
            ax[4].plot(ts, S["f_wheels"][:, k, 0].sum(-1), color="#2ca02c", ls=":", label="L wheels")
            ax[4].plot(ts, S["f_wheels"][:, k, 1].sum(-1), color="#9467bd", ls=":", label="R wheels")
            ax[4].set_ylabel("sim normal force (N)")
            ax[4].set_xlabel("session time (s)")
            for x in ax:
                for (folder, step, outcome, hold, t0) in segs:
                    if not hold:
                        x.axvline(t0, color="0.8", lw=0.8)
                x.legend(loc="upper left", fontsize=7, ncol=3)
                x.grid(alpha=0.3)
            for (folder, step, outcome, hold, t0) in segs:
                if not hold:
                    ax[0].text(t0, ax[0].get_ylim()[1], step, fontsize=7, va="top")
            fig.suptitle(f"{run.name} env {k}: real vs sim floor replay")
            fig.tight_layout()
            fig.savefig(run / f"replay_env{k}.png", dpi=110)
            plt.close(fig)
    (run / "score.md").write_text("\n".join(lines) + "\n")
    (run / "score.json").write_text(json.dumps(out, indent=1))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
