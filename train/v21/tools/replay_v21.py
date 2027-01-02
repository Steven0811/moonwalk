"""v21: replay the real v21-controller stages with the robots of given fits; saves traces. Isaac Sim PhysX, open loop
(the commands really sent), floor, no harness.   ./run.sh tools/replay_v21.py --fits runs/fit/up_nom,runs/fit/all_nom --out runs/replay/a"""
from pathlib import Path

from _boot import finish_args, parser
p = parser(__doc__.splitlines()[0])
p.add_argument("--steps", default="2 R up,3 L slide,2 L up,3 R slide")
p.add_argument("--fits", default="runs/fit/up_nom,runs/fit/all_nom")
p.add_argument("--top", type=int, default=8)
p.add_argument("--out", required=True)
a = finish_args(p)
from isaaclab.app import launch_simulation  # noqa: E402
import numpy as np  # noqa: E402
from lib.batch_replay import BatchReplay, make_cfg, score  # noqa: E402
from lib.stage_data import load_v21  # noqa: E402

KEYS = ["lean_zero", "off_L", "off_R", "play_L", "play_R", "h_L", "h_R", "kp_ankle", "kp_leg", "batt_y", "crr"]
X = []
for f in a.fits.split(","):
    g = max(Path(f).glob("gen*.npz"), key=lambda q: int(q.stem[3:]))
    d = np.load(g)
    X += list(d["X"][np.argsort(d["J"])[:a.top]])
sets = []
for x in X:
    v = dict(zip(KEYS, map(float, x)))
    sets.append({"lat_ms": 10, "kd": 0.12, "armature": 0.001, **{k: v[k] for k in ("crr", "batt_y", "lean_zero", "off_L", "off_R")},
                 "kp": {"hip_pitch": v["kp_leg"], "knee_pitch": v["kp_leg"], "ankle_pitch": v["kp_ankle"]},
                 "h_deg": {"hip_pitch": 0.5, "L_knee_pitch": 1.2, "R_knee_pitch": 0.7, "L_ankle_pitch": v["h_L"], "R_ankle_pitch": v["h_R"]},
                 "play_deg": {"L_ankle_pitch": v["play_L"], "R_ankle_pitch": v["play_R"]}})
S = load_v21(a.steps.split(","), 15.0)
cfg = make_cfg(len(S) * len(sets))
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
with launch_simulation(cfg.sim, a):
    o = BatchReplay(cfg, S, len(sets)).run(sets, forces=True)
    R = score(S, o)
    np.savez(out / "replay.npz", X=np.array(X), lean=o["lean"], enc=o["enc"], force=o["force"], **R)
    for i, s in enumerate(S):
        print("[replay]", s["folder"][9:], s["step"], s["outcome"], f"| fell {R['fell'][i].sum()}/{len(sets)} | lean rms {np.median(R['dlean'][i]):.2f} fp "
              f"{np.median(R['fp'][i]):.2f} | snap sim {np.median(R['snap'][i]):.1f}@{np.median(R['snap_s'][i]):.2f} real {R['real_snap'][i][0]:.1f}@{R['real_snap_s'][i][0]:.2f}", flush=True)
