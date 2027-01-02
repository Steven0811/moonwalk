"""v21 (from v20 step 1b): floor replay of a real slow-gait session (firmware/bench/slow_gait), commands as actually sent.

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV ~/Desktop/IsaacLab/isaaclab.sh -p \
        tools/replay_floor.py --session slow_gait/20261231_000155_enter --out runs/replay/<name> [--grid grid.json]

Session = the given `enter` run folder and every later run folder of `firmware/bench/dataset_index.csv` up to the next
`enter` (stages and the `hold_*` folders between them), on one clock: segment start = the index `start` (summary
`date`, 1 s resolution), rows at `wall_s` (stages; it keeps running while the guard pauses) or `t_s` (holds). Between
segments the last command is held (the servos hold their last goal).

Commands replayed (firmware/RESIDUAL_POLICY_BRIEF.md §3.3), zero-order hold onto the 100 Hz control steps:
  hip  = `_hip_pitch_target_deg + _hip_pitch_hip_comp_deg`, knee = `_knee_pitch_target_deg`,
  ankle = `_ankle_pitch_goal_sent_deg` (all assist offsets, after the caps); holds: `_goal_deg`.
Start: the first row's MEASURED joints, pelvis level, robot lowered until its lowest wheel touches; then --settle s
holding the first command (not logged), so the ankle play and the dead band settle the lean as on the real robot.

One environment per grid entry (servo keys of lib/servo_grid.py, plus wheel keys: crr, drag_f / drag_r (N·m),
lock_nm (torque limit of the locked clutch); v21: batt_x / batt_y / batt_z = battery centre in base_link (mm), ankle_off_L_deg /
ankle_off_R_deg = encoder offset per foot, default ankle_off_deg; play_deg takes L_ankle_pitch / R_ankle_pitch); all envs replay the same commands. Logs at 100 Hz:
encoder joints, true joints, pelvis pitch / roll, body rates, base, CoM, feet / wheel positions, foot quats, contact
forces. Lean = -(pelvis pitch, nose up > 0), forward > 0 like `lean_deg`. Writes <out>/replay.npz (+ real.npz with
the logged series on the same clock, and grid.json). Scoring: tools/replay_score.py (pure Python).
Backend Isaac Sim PhysX, dt 1 ms, 100 Hz control, no viewer.
"""
import csv
import json
import time
from datetime import datetime
from pathlib import Path

from _boot import VDIR, finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--session", required=True, help="enter run folder, relative to firmware/bench (e.g. slow_gait/2026..._enter)")
p.add_argument("--grid", default=None, help="json list of parameter dicts (one env each); default: one nominal env")
p.add_argument("--out", required=True)
p.add_argument("--settle", type=float, default=3.0)
p.add_argument("--init", choices=["logged", "level"], default="logged",
               help="logged: pelvis at the logged lean, flat feet, servo outputs at the encoder readings (v20); "
                    "level: pelvis level, joints = encoder readings")
p.add_argument("--t-max", type=float, default=None, help="stop after this many seconds of the session")
p.add_argument("--crr", type=float, default=0.02, help="default wheel Coulomb rolling coefficient")
p.add_argument("--latency-max", type=int, default=20)
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import math  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from lib.controller import pelvis_pitch  # noqa: E402
from lib.env import MoonwalkEnv  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402
from lib.servo_grid import apply_grid  # noqa: E402

D = math.pi / 180
BENCH = VDIR.parents[1] / "firmware" / "bench"


def load_session(enter: str):
    idx = list(csv.DictReader(open(BENCH / "dataset_index.csv")))
    idx = [r for r in idx if r["kind"] == "slow_gait"]
    idx.sort(key=lambda r: r["start"])
    i0 = [i for i, r in enumerate(idx) if r["folder"] == enter]
    assert i0, f"{enter} not in dataset_index.csv"
    i0 = i0[0]
    segs = [idx[i0]]
    for r in idx[i0 + 1:]:
        if r["step"] == "enter" and r["is_hold"] == "0":
            break
        segs.append(r)
    t_start = datetime.fromisoformat(segs[0]["start"])
    T, C, M, L, FP, G, SEG = [], [], [], [], [], [], []
    names = []
    for k, sgm in enumerate(segs):
        hold = sgm["is_hold"] == "1"
        f = BENCH / sgm["folder"] / ("hold.csv" if hold else "move.csv")
        if not f.exists():
            raise SystemExit(f"raw log missing: {f} (raw CSVs are not in git; the user transfers them)")
        t0 = (datetime.fromisoformat(sgm["start"]) - t_start).total_seconds()
        if T and t0 < T[-1]:
            t0 = T[-1] + 0.02                       # 1 s resolution of the start stamps: never go back in time
        names.append((sgm["folder"], sgm["step"], sgm["outcome"], hold, t0))
        for row in csv.DictReader(open(f)):
            tt = float(row["t_s"] if hold else row["wall_s"])
            if hold:
                cmd = [float(row[f"{j}_goal_deg"]) for j in ACTIVE_JOINTS]
            else:
                cmd = []
                for j in ACTIVE_JOINTS:
                    if j.endswith("hip_pitch"):
                        cmd.append(float(row[f"{j}_target_deg"]) + float(row.get(f"{j}_hip_comp_deg") or 0.0))
                    elif j.endswith("knee_pitch"):
                        cmd.append(float(row[f"{j}_target_deg"]))
                    else:
                        cmd.append(float(row[f"{j}_goal_sent_deg"]))
            T.append(t0 + max(tt, 0.0))
            C.append(cmd)
            M.append([float(row[f"{j}_meas_deg"]) for j in ACTIVE_JOINTS])
            L.append(float(row["lean_deg"]))
            FP.append([float(row["L_foot_world_pitch_deg"]), float(row["R_foot_world_pitch_deg"])])
            G.append([float(row[f"imu_gyr_{x}_dps"]) for x in "xyz"])
            SEG.append(len(names) - 1)
    T = np.maximum.accumulate(np.array(T))
    return names, T, np.array(C), np.array(M), np.array(L), np.array(FP), np.array(G), np.array(SEG)


def move_battery(env, grid):
    """v21: per-env battery position -> CoM shift of base_link (the battery is a fixed 15.99 g part of it). The change of
    the rotational inertia is neglected (16 g moved by 2 cm: 6e-6 kg m^2, 4 % of base_link)."""
    import warp as wp
    b = env.robot_yaml["electronics"]["battery"]
    view = env.robot.root_view
    n = env.num_envs
    ib = env.robot.body_names.index("base_link")
    coms = wp.to_torch(view.get_coms()).clone()
    m = wp.to_torch(view.get_masses())[:, ib]
    want = torch.tensor([[float(g.get(f"batt_{k}", b["position"][i])) for i, k in enumerate("xyz")] for g in grid])
    shift = (want - torch.tensor(b["position"])) * 1e-3 * (b["mass"] * 1e-3)
    before = coms[:, ib, :3].clone()
    coms[:, ib, :3] += (shift.to(m.device) / m[:, None]).to(coms.device)
    view.set_coms(wp.from_torch(coms.contiguous(), dtype=wp.float32), wp.from_torch(torch.arange(n, dtype=torch.int32), dtype=wp.int32))
    back = wp.to_torch(view.get_coms())[:, ib, :3]
    assert torch.allclose(back, coms[:, ib, :3], atol=1e-7), "set_coms had no effect"
    for i, g in enumerate(grid):
        print(f"[replay_floor] env {i}: battery {want[i].tolist()} mm, base_link CoM shift "
              f"{[round(float(x) * 1e3, 3) for x in back[i] - before[i]]} mm", flush=True)


def main():
    names, T, C, M, L, FP, G, SEG = load_session(a.session)
    grid = json.loads(Path(a.grid).read_text()) if a.grid else [{"name": "nominal"}]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "grid.json").write_text(json.dumps(grid, indent=1))
    np.savez(out / "real.npz", t=T, cmd=C, meas=M, lean=L, foot_pitch=FP, gyro=G, seg=SEG,
             segments=np.array([json.dumps(n) for n in names]))
    t_end = T[-1] if a.t_max is None else min(T[-1], a.t_max)

    cfg = MoonwalkEnvCfg()
    cfg.scene.num_envs = len(grid)
    cfg.scene.env_spacing = 1.0
    cfg.latency_ms = (0, a.latency_max)
    cfg.episode_length_s = 1e6
    cfg.wheel_crr = a.crr
    cfg.fall_tilt_deg = 1000.0                     # never auto-reset: a fall must stay a fall (score detects it)
    cfg.fall_height = -1.0
    cfg.finalize()
    with launch_simulation(cfg.sim, a):
        env = MoonwalkEnv(cfg)
        env.reset()
        apply_grid(env, grid)
        N, dev = env.num_envs, env.device
        if any("crr" in g for g in grid):
            env.crr_env = torch.tensor([float(g.get("crr", a.crr)) for g in grid], device=dev)
        if any(k in g for g in grid for k in ("drag_f", "drag_r")):
            df = torch.tensor([float(g.get("drag_f", 0.0)) for g in grid], device=dev)
            drr = torch.tensor([float(g.get("drag_r", 0.0)) for g in grid], device=dev)
            env.drag_env = torch.where(env._rear[None, :], drr[:, None], df[:, None])
        # v20 hypothesis: fixed ankle encoder offset (deg): real encoder = joint + off, so the sim gets commands - off
        # and reports encoder + off
        off = torch.zeros(N, 6, device=dev)
        for ii, gg in enumerate(grid):
            off[ii, 2] = float(gg.get('ankle_off_L_deg', gg.get('ankle_off_deg', 0.0))) * D
            off[ii, 5] = float(gg.get('ankle_off_R_deg', gg.get('ankle_off_deg', 0.0))) * D
        if any(k in g for g in grid for k in ("batt_x", "batt_y", "batt_z")):
            move_battery(env, grid)
        lock_nm = torch.tensor([float(g.get("lock_nm", 1.0)) for g in grid], device=dev)
        if any("lock_nm" in g for g in grid):
            env.lock_nm_env = lock_nm                  # read by lib/env.py _apply_action (v20)
        if any("floor_mu" in g for g in grid):
            raise SystemExit("floor_mu per env is not implemented (use --floor-mu via the cfg)")
        r = env.robot
        bi = {n: i for i, n in enumerate(r.body_names)}
        order = torch.tensor([env.servo.joint_names.index(j) for j in ACTIVE_JOINTS], device=dev)
        fs_ids = [env.feet.find_sensors(f"{s}_foot")[0][0] for s in ("L", "R")]
        axles = ("wheel", "rear_wheel")
        ws_ids = [[env.wheels.find_sensors(f"{s}_{k}")[0][0] for k in axles] for s in ("L", "R")]
        wr = env.robot_yaml["geometry"]["foot"]["wheel"]["diameter"] / 2000.0

        # start pose: measured joints of row 0, pelvis level; lower until the lowest wheel touches
        q0 = {j: float(M[0, i]) * D for i, j in enumerate(ACTIVE_JOINTS)}
        pitch0 = 0.0
        if a.init == "logged":
            # v20: the real robot starts sitting on its ankle play (lean from the IMU, flat feet whose encoder pitch
            # reads +2..4 deg). Pelvis pitch = -lean; hip / knee true = encoder; ankle true such that the foot is flat
            # (foot pitch = pelvis + hip - knee + ankle = 0); servo output theta_m = encoder, clamped into the play.
            lean0 = float(np.mean(L[:5]))
            pitch0 = -lean0 * D
            for s, (ih, ik, ia) in (("L", (0, 1, 2)), ("R", (3, 4, 5))):
                if abs(FP[0, 0 if s == "L" else 1]) < 6.0:            # only a flat foot is set flat
                    q0[f"{s}_ankle_pitch"] = -pitch0 - (M[0, ih] - M[0, ik]) * D
        qw, qx = math.cos(pitch0 / 2), math.sin(pitch0 / 2)

        def place(z):
            env.set_pose(q0, (0.0, 0.0, z))
            pose = r.data.default_root_pose.torch.clone()
            pose[:, :3] = torch.tensor((0.0, 0.0, z), device=dev) + env.scene.env_origins
            pose[:, 3:7] = torch.tensor((qx, 0.0, 0.0, qw), device=dev)          # (x, y, z, w), pitch about +X
            r.write_root_pose_to_sim_index(root_pose=pose, env_ids=torch.arange(N, device=dev))

        z_guess = 0.30
        place(z_guess)
        env.sim.step(render=False)
        env.scene.update(dt=env.physics_dt)
        wz = min(float(r.data.body_link_pos_w.torch[0, bi[f"{s}_{k}"], 2] - env.scene.env_origins[0, 2])
                 for s in ("L", "R") for k in axles)
        z0 = z_guess - (wz - wr) + 0.0003
        place(z0)
        if a.init == "logged":
            sv = env.servo
            enc0 = torch.tensor(M[0] * D, device=dev, dtype=torch.float32)
            qt = torch.tensor([q0[j] for j in ACTIVE_JOINTS], device=dev, dtype=torch.float32)
            for ii, jn in enumerate(ACTIVE_JOINTS):
                c = sv.joint_names.index(jn)
                ph = sv.play_half[:, c]
                th = torch.maximum(torch.minimum(enc0[ii] - off[:, ii], qt[ii] + ph), qt[ii] - ph)
                sv.theta_m[:, c] = th
                sv._theta_prev[:, c] = th
            sv._state_ok[:] = True
        cmd0 = torch.tensor(C[0] * D, device=dev, dtype=torch.float32).repeat(N, 1) - off
        for _ in range(int(round(a.settle / 0.01))):
            env.step(cmd0)

        keys = ["t", "enc", "q", "cmd", "pitch", "roll", "rate", "base", "com", "feet", "wheels", "foot_quat",
                "f_feet", "f_wheels", "locked"]
        log = {k: [] for k in keys}
        n_steps = int(math.floor(t_end / 0.01)) + 1
        j = 0
        wall0 = time.time()
        for i in range(n_steps):
            t = i * 0.01
            while j + 1 < len(T) and T[j + 1] <= t:
                j += 1
            cmd = torch.tensor(C[j] * D, device=dev, dtype=torch.float32).repeat(N, 1) - off
            env.step(cmd)
            d = r.data
            quat = d.root_link_quat_w.torch
            x, y, z, w = quat.unbind(-1)
            roll_ = torch.atan2(2 * (w * y - z * x), 1 - 2 * (x * x + y * y))     # about +Y (lateral tilt)
            log["t"].append(t)
            log["enc"].append(((env.servo.encoder_pos[:, order] + off) / D).cpu().numpy())
            log["q"].append((d.joint_pos.torch[:, env.active_ids] / D).cpu().numpy())
            log["cmd"].append(C[j])
            log["pitch"].append((pelvis_pitch(quat) / D).cpu().numpy())
            log["roll"].append((roll_ / D).cpu().numpy())
            log["rate"].append((d.root_ang_vel_b.torch / D).cpu().numpy())
            log["base"].append((d.root_link_pos_w.torch - env.scene.env_origins).cpu().numpy())
            log["com"].append(env.com_w().cpu().numpy())
            log["feet"].append(torch.stack([d.body_link_pos_w.torch[:, bi[f"{s}_foot"]] for s in ("L", "R")], 1)
                               .sub(env.scene.env_origins[:, None]).cpu().numpy())
            log["wheels"].append(torch.stack([torch.stack([d.body_link_pos_w.torch[:, bi[f"{s}_{k}"]] for k in axles], 1)
                                              for s in ("L", "R")], 1).sub(env.scene.env_origins[:, None, None]).cpu().numpy())
            log["foot_quat"].append(torch.stack([d.body_link_quat_w.torch[:, bi[f"{s}_foot"]] for s in ("L", "R")], 1)
                                    .cpu().numpy())
            fn = env.feet.data.net_normal_forces_w.torch
            log["f_feet"].append(torch.stack([fn[:, k].norm(dim=-1) for k in fs_ids], 1).cpu().numpy())
            wn = env.wheels.data.net_normal_forces_w.torch
            log["f_wheels"].append(torch.stack([torch.stack([wn[:, k].norm(dim=-1) for k in ids], 1) for ids in ws_ids], 1)
                                   .cpu().numpy())
            log["locked"].append(env.clutch.locked.cpu().numpy())
            if i % 1000 == 0:
                print(f"[replay_floor] t {t:.1f} / {t_end:.1f} s, {time.time() - wall0:.0f} s wall", flush=True)
        arr = {k: np.array(v) for k, v in log.items()}
        np.savez(out / "replay.npz", **arr, settle=a.settle, z0=z0)
        msg = (f"[replay_floor] {a.session}: {len(names)} segments, {t_end:.1f} s, {N} envs, "
               f"{time.time() - wall0:.0f} s wall -> {out}")
        (out / "replay.txt").write_text(msg + "\n" + "\n".join(json.dumps(n) for n in names) + "\n")
        print(msg, flush=True)


if __name__ == "__main__":
    main()
