"""v18 stage 1: standing lean of the robot on the floor (HANDBACK §3.3 / §3.6: IMU lean -3.1 / -3.7 deg in the
stand pose, +0.65 deg mean in the zero pose), one servo parameter set per environment (lib/servo_grid.py).

    env -u CONDA_PREFIX ... isaaclab.sh -p tools/lean_test.py --grid <json> --out runs/lean/<name> [--pose stand_v7]

Procedure like the bench: reset in the zero pose (feet flat), hold 2 s, move every joint at <= 30 deg/s to the pose,
hold 5 s; lean = -(pelvis pitch, nose up > 0) averaged over the last 2 s (back < 0, the IMU sign of HANDBACK).
Also: the encoder-read joints vs the target, and the true joints."""
import json, math, time
from pathlib import Path
from _boot import VDIR, finish_args, parser
p = parser(__doc__.splitlines()[0])
p.add_argument("--grid", required=True)
p.add_argument("--out", required=True)
p.add_argument("--pose", default="stand_v7", choices=["stand_v7", "stand_v18", "zero"])
a = finish_args(p)
from isaaclab.app import launch_simulation  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from lib.controller import pelvis_pitch  # noqa: E402
from lib.env import MoonwalkEnv, standing_pose  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402
from lib.servo_grid import apply_grid  # noqa: E402
D = math.pi / 180


def main():
    grid = json.loads(Path(a.grid).read_text())
    cfg = MoonwalkEnvCfg(); cfg.scene.num_envs = len(grid); cfg.scene.env_spacing = 0.6; cfg.latency_ms = (0, 30)
    cfg.episode_length_s = 1e6; cfg.finalize()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    with launch_simulation(cfg.sim, a):
        env = MoonwalkEnv(cfg); env.reset()
        apply_grid(env, grid)
        N = env.num_envs
        g = dict(env.gait_yaml)
        if a.pose == "stand_v7":
            g["standing"] = g["standing_cad_v7"]
        q_goal = torch.zeros(6, device=env.device)
        if a.pose != "zero":
            qs, _ = standing_pose(env.robot_yaml, g, "wheel")
            q_goal = torch.tensor([qs[j] for j in ACTIVE_JOINTS], device=env.device)
        env.set_pose({j: 0.0 for j in ACTIVE_JOINTS}, (0.0, 0.0, 0.180 + 0.0005))
        act = torch.zeros(N, 6, device=env.device)
        for _ in range(200):
            env.step(act)
        q = torch.zeros(6, device=env.device)
        while (q - q_goal).abs().max() > 1e-6:
            q = q + torch.clamp(q_goal - q, -0.3 * D, 0.3 * D)     # 30 deg/s at 100 Hz
            env.step(q.repeat(N, 1))
        pit, enc, jq = [], [], []
        order = torch.tensor([env.servo.joint_names.index(j) for j in ACTIVE_JOINTS], device=env.device)
        for i in range(500):
            env.step(q_goal.repeat(N, 1))
            if i >= 300:
                pit.append(pelvis_pitch(env.robot.data.root_link_quat_w.torch).cpu().numpy())
                enc.append(env.servo.encoder_pos[:, order].cpu().numpy())
                jq.append(env.robot.data.joint_pos.torch[:, env.active_ids].cpu().numpy())
        lean = -np.mean(pit, 0) / D
        enc_e = (np.mean(enc, 0) - q_goal.cpu().numpy()) / D
        jq_e = (np.mean(jq, 0) - q_goal.cpu().numpy()) / D
        lines = [f"lean test {time.strftime('%Y-%m-%d %H:%M')}: pose {a.pose}, {N} envs, floor, Isaac Sim PhysX dt 1 ms, "
                 f"zero pose -> pose at 30 deg/s, hold 5 s, mean of the last 2 s; lean back < 0"]
        for i, gg in enumerate(grid):
            lines.append(f"{i:3d} lean {lean[i]:+5.2f} deg | encoder - target {np.round(enc_e[i], 2).tolist()} | joint - target "
                         f"{np.round(jq_e[i], 2).tolist()} | " + json.dumps({k: v for k, v in gg.items() if k not in ('h_deg', 'play_deg')}))
        (out / f"lean_{a.pose}.txt").write_text("\n".join(lines) + "\n")
        np.savez(out / f"lean_{a.pose}.npz", lean=lean, enc_e=enc_e, jq_e=jq_e)
        print("\n".join(lines), flush=True)


if __name__ == "__main__":
    main()
