"""v21: fit the sim to logged epoch C stages by CEM (lib/batch_replay.py). Isaac Sim PhysX, one process, many envs.

    isaaclab.sh -p tools/fit_stages.py --steps "2 R up,2 L up" --sets 48 --gens 8 --out runs/fit/<name>
Writes <out>/gen<k>.npz per generation, <out>/best.json, <out>/log.txt. Every 3rd stage is held out (not in the cost).
"""
import json
from pathlib import Path

from _boot import finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--steps", default="2 R up,2 L up")
p.add_argument("--epoch", default="C_L_ankle_free")
p.add_argument("--sets", type=int, default=48)
p.add_argument("--gens", type=int, default=8)
p.add_argument("--t-max", type=float, default=30.0)
p.add_argument("--seed", type=int, default=0)
p.add_argument("--init", default=None, help="best.json of an earlier fit as the start mean")
p.add_argument("--out", required=True)
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import numpy as np  # noqa: E402

from lib.batch_replay import BatchReplay, make_cfg, score  # noqa: E402
from lib.stage_data import load, load_v21  # noqa: E402

#          name        mean   sd    lo    hi
SPACE = [("lean_zero", -1.0, 1.0, -3.5, 1.5), ("off_L", 1.0, 1.0, -2.0, 4.0), ("off_R", 1.0, 1.0, -2.0, 4.0),
         ("play_L", 1.5, 1.0, 0.0, 4.0), ("play_R", 1.5, 1.0, 0.0, 4.0), ("h_L", 0.8, 0.4, 0.1, 2.0),
         ("h_R", 0.8, 0.4, 0.1, 2.0), ("kp_ankle", 7.0, 3.0, 1.5, 14.0), ("kp_leg", 6.0, 2.0, 2.0, 12.0),
         ("batt_y", 0.0, 15.0, -40.0, 40.0), ("crr", 0.05, 0.05, 0.005, 0.25),
         ("off_kL", 0.0, 1.5, -5.0, 5.0), ("off_kR", 0.0, 1.5, -5.0, 5.0), ("roll_zero", -1.0, 0.5, -3.0, 1.0)]


def to_set(x):
    v = dict(zip((s[0] for s in SPACE), map(float, x)))
    return {"lat_ms": 10, "kd": 0.12, "armature": 0.001, "crr": v["crr"], "batt_y": v["batt_y"], "lean_zero": v["lean_zero"],
            "off_L": v["off_L"], "off_R": v["off_R"], "off_kL": v["off_kL"], "off_kR": v["off_kR"], "roll_zero": v["roll_zero"],
            "kp": {"hip_pitch": v["kp_leg"], "knee_pitch": v["kp_leg"], "ankle_pitch": v["kp_ankle"]},
            "h_deg": {"hip_pitch": 0.5, "L_knee_pitch": 1.2, "R_knee_pitch": 0.7, "L_ankle_pitch": v["h_L"], "R_ankle_pitch": v["h_R"]},
            "play_deg": {"L_ankle_pitch": v["play_L"], "R_ankle_pitch": v["play_R"]}}


def main():
    stages = load_v21(a.steps.split(","), a.t_max) if a.epoch == "v21" else load(a.epoch, a.steps.split(","), t_max=a.t_max)
    train = np.array([i % 3 != 2 for i in range(len(stages))])
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    mu, sd, lo, hi = (np.array([s[k] for s in SPACE]) for k in (1, 2, 3, 4))
    sd0 = sd.copy()
    if a.init:
        d = json.loads(Path(a.init).read_text())["x"]
        mu, sd = np.array([d.get(s[0], s[1]) for s in SPACE]), sd * np.array([0.5 if s[0] in d else 1.0 for s in SPACE])
    best = (1e9, None)
    cfg = make_cfg(len(stages) * a.sets)
    with launch_simulation(cfg.sim, a):
        B = BatchReplay(cfg, stages, a.sets)
        for g in range(a.gens):
            X = np.clip(mu + sd * rng.standard_normal((a.sets, len(mu))), lo, hi)
            if g:
                X[0], X[1] = best[1], np.clip(mu, lo, hi)
            o = B.run([to_set(x) for x in X])
            R = score(stages, o)
            J = R["cost"][train].mean(0)
            k = np.argsort(J)
            if J[k[0]] < best[0]:
                best = (float(J[k[0]]), X[k[0]].copy())
            el = X[k[:max(6, a.sets // 6)]]
            mu, sd = 0.2 * mu + 0.8 * el.mean(0), np.maximum(0.3 * sd + 0.7 * el.std(0), 0.05 * sd0)
            np.savez(out / f"gen{g}.npz", X=X, J=J, **R)
            b = k[0]
            val = ~train
            msg = (f"gen {g} {o['wall']:.0f}s J {J[b]:.2f} (held out {R['cost'][val][:, b].mean():.2f}, median {np.median(J):.2f}) | dlean "
                   f"{R['dlean'][:, b].mean():.2f} fp {R['fp'][:, b].mean():.2f} end {R['end'][:, b].mean():.2f} side {R['side'][:, b].mean():.2f} rate rms sim/real {R['rough'][:, b].mean():.1f}/{R['real_rough'][:, b].mean():.1f} | false falls "
                   f"{int((R['fell'] & ~R['real_fell'])[:, b].sum())}/{int((~R['real_fell'])[:, b].sum())} falls caught "
                   f"{int((R['fell'] & R['real_fell'])[:, b].sum())}/{int(R['real_fell'][:, b].sum())} | snap sim/real "
                   f"{R['snap'][:, b].mean():.1f}/{R['real_snap'][:, b].mean():.1f} @s {np.median(R['snap_s'][:, b]):.2f}/"
                   f"{np.median(R['real_snap_s'][:, b]):.2f} | " + " ".join(f"{s[0]} {x:.2f}" for s, x in zip(SPACE, X[b])))
            print("[fit]", msg, flush=True)
            with open(out / "log.txt", "a") as f:
                f.write(msg + "\n")
            (out / "best.json").write_text(json.dumps({"J": best[0], "x": dict(zip((s[0] for s in SPACE), map(float, best[1]))),
                                                       "set": to_set(best[1]), "steps": a.steps, "epoch": a.epoch,
                                                       "pad": __import__("os").environ.get("MOONWALK_PAD", "nominal")}, indent=1))


if __name__ == "__main__":
    main()
