"""v18 stage 1: servo-model fit and validation against the real robot, hung (fixed base, gravity on).

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV ~/Desktop/IsaacLab/isaaclab.sh -p \
        tools/servo_fit.py --headless --mode step --grid grid.json --out runs/servo_fit/step_A

Every environment carries one parameter set (grid entries: kp, kd, armature, tau_e_ms, lat_ms, h_deg {joint: half
band}, play_deg {joint: full}); the same parameters go to all six joints unless given per joint.

  --mode step      the bench step test (firmware/bench/step_response): robot hung in the standing pose, one joint
                   at a time +17.578° and back (control step boundary = goal write), the servo encoder logged at
                   every physics step for 0.5 s after each command.
  --mode playback  the bench hung playback (firmware/bench/playback_hung/<run>/gait.csv): the targets written on
                   the robot, row by row at 100 Hz; the encoder angle at the start of each tick is logged (the
                   real robot reads at the start of a loop and writes the new target at its end).

Outputs <out>/result.npz and <out>/grid.json. Scoring is done offline (tools/servo_score.py).
"""
import json
import time
from pathlib import Path

from _boot import VDIR, finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--mode", choices=["step", "playback"], required=True)
p.add_argument("--grid", required=True, help="json list of parameter dicts (one per environment)")
p.add_argument("--run", default="20261225_233622_1.0x", help="playback: firmware/bench/playback_hung/<run>")
p.add_argument("--t-max", type=float, default=None, help="playback: stop after this many seconds of the log")
p.add_argument("--out", required=True)
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import csv  # noqa: E402
import math  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from lib.env import MoonwalkEnv  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402
from lib.servo_grid import apply_grid  # noqa: E402

D = math.pi / 180
FW = VDIR.parents[1] / "firmware"


def main():
    grid = json.loads(Path(a.grid).read_text())
    cfg = MoonwalkEnvCfg()
    cfg.variant = a.variant
    cfg.fix_root = True
    cfg.latency_ms = (0, 30)                         # history long enough; per-env latency set from the grid
    cfg.scene.num_envs = len(grid)
    cfg.scene.env_spacing = 0.6
    cfg.episode_length_s = 1e6
    cfg.finalize()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "grid.json").write_text(json.dumps(grid, indent=1))
    t0 = time.time()
    with launch_simulation(cfg.sim, a):
        env = MoonwalkEnv(cfg)
        env.reset()
        apply_grid(env, grid)
        servo = env.servo
        order = [servo.joint_names.index(j) for j in ACTIVE_JOINTS]   # actuator order -> ACTIVE_JOINTS order
        N = env.num_envs
        res = {}
        if a.mode == "step":
            q0 = env.q_stand.clone()
            act = q0.repeat(N, 1)
            for _ in range(150):                     # settle 1.5 s
                env.step(act)
            amp = 200 * 360 / 4096 * D
            for j, jn in enumerate(ACTIVE_JOINTS):
                for dr, val in (("out", q0[j] + amp), ("back", q0[j])):
                    act = act.clone()
                    act[:, j] = val
                    servo.log, servo.log_enc = True, []
                    for _ in range(50):              # 0.5 s logged
                        env.step(act)
                    servo.log = False
                    enc = torch.stack(servo.log_enc)[:, :, order[j]].cpu().numpy()     # (500, N)
                    start = enc[0].copy()
                    sgn = 1.0 if dr == "out" else -1.0
                    res[f"{jn}_{dr}"] = ((enc - start[None]) * sgn / D).T            # (N, 500) deg, + = toward goal
                    for _ in range(30):              # dwell 0.3 s
                        env.step(act)
        else:
            rows = list(csv.DictReader(open(FW / "bench" / "playback_hung" / a.run / "gait.csv")))
            if a.t_max is not None:
                rows = [r for r in rows if float(r["t_s"]) <= a.t_max]
            T = np.array([[float(r[f"{j}_target_deg"]) for j in ACTIVE_JOINTS] for r in rows]) * D
            act = torch.tensor(T[0], dtype=torch.float32, device=env.device).repeat(N, 1)
            for _ in range(200):                     # 2 s at row 0 (the robot moved to row 0 and held)
                env.step(act)
            enc = np.zeros((len(rows), N, 6), dtype=np.float32)
            for k in range(len(rows)):
                enc[k] = servo.encoder_pos[:, order].cpu().numpy()   # read at the start of tick k
                act = torch.tensor(T[k], dtype=torch.float32, device=env.device).repeat(N, 1)
                env.step(act)
                if k % 2000 == 0:
                    print(f"[servo_fit] tick {k}/{len(rows)} {time.time() - t0:.0f} s", flush=True)
            res["enc_deg"] = enc / D
            res["target_deg"] = T / D
            res["gait_t_s"] = np.array([float(r["gait_t_s"]) for r in rows])
            res["meas_deg"] = np.array([[float(r[f"{j}_meas_deg"]) for j in ACTIVE_JOINTS] for r in rows])
        np.savez_compressed(out / "result.npz", **res)
        msg = (f"servo_fit {a.mode} {time.strftime('%Y-%m-%d %H:%M:%S')}: {N} envs, hung (fixed base, gravity), "
               f"Isaac Sim PhysX dt 1 ms, control 100 Hz, servo model {servo.__class__.__name__}, "
               f"run {a.run if a.mode == 'playback' else '-'}, wall {time.time() - t0:.0f} s")
        (out / "info.txt").write_text(msg + "\n")
        print(msg, flush=True)


if __name__ == "__main__":
    main()
