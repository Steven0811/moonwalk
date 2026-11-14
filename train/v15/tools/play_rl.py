"""Run the v5 RL policy (or the zero policy = the v5 rule-based gait) in the RL environment, without a viewer.

  1 env  (default): 60 s, writes runs/gait/<variant>_<stamp>_<tag>/trace.npz + summary.json in the run_gait.py
                    format, so validate.py, measure_torque.py, smoothness.py, cycle_profile.py work unchanged.
  --envs N        : vectorized evaluation (robustness): standing rate, fall directions, backward distance.

  --checkpoint PATH   rsl_rl model_*.pt (default: newest in runs/rl/)      --zero-policy   action = 0
  --random            robustness randomization (friction ±30 %, mass ±15 %, electronics ±40 g (battery 20-100 g)/±1 cm, latency 0-15 ms,
                      backlash 0-1°, rolling resistance ±50 %)              --latency-ms X  fixed servo latency
  --gif               side-view GIF (1 env)
"""
import json
import math
import time
from pathlib import Path

from _boot import VDIR, finish_args, parser

p = parser("v5 RL policy playback / evaluation")
p.add_argument("--checkpoint", default=None)
p.add_argument("--zero-policy", action="store_true")
p.add_argument("--envs", type=int, default=1)
p.add_argument("--seconds", type=float, default=60.0, help="gait duration after the 2 s start-up")
p.add_argument("--random", action="store_true")
p.add_argument("--seed", type=int, default=0)
p.add_argument("--latency-ms", type=float, default=None)
p.add_argument("--gif", action="store_true")
p.add_argument("--mp4", action="store_true", help="v11: side-view H.264 MP4 instead of the GIF (1 env; --video is taken by Isaac Lab)")
p.add_argument("--res", type=int, nargs=2, default=(1920, 1080), metavar=("W", "H"), help="v11: --mp4 resolution")
p.add_argument("--log-dyn", action="store_true",
               help="v11: also log every body's CoM pose, linear / angular acceleration, angular velocity and the "
                    "ground contacts (normal force, mean contact point) for the full multibody ZMP and the CoP")
p.add_argument("--fps", type=int, default=50, help="v11: --mp4 frame rate (a divisor of the 100 Hz control rate)")
p.add_argument("--cam-dist", type=float, default=0.62, help="v7: GIF camera distance to the robot's side (m)")
p.add_argument("--cam-z", type=float, default=0.13, help="v7: GIF camera height (m)")
p.add_argument("--cam-target-z", type=float, default=0.115, help="v7: GIF camera aim height (m); 0.04 = feet close-up")
p.add_argument("--tag", default="")
p.add_argument("--cycle", type=float, default=None,
               help="v6: gait cycle time (s); default: the checkpoint's run config.json, else gait.yaml (4 s)")
p.add_argument("--ramp-s", type=float, default=None,
               help="v6: cycle-clock ease-in (s); default: the checkpoint run's ramp_s, else 1.0 (v5)")
p.add_argument("--step-mm", type=float, default=None, help="v7: step length (mm); default: the checkpoint run's, else 40")
p.add_argument("--timing", default=None, help="v7: timing preset; default: the checkpoint run's, else O4n")
p.add_argument("--preview-ms", type=float, default=None,
               help="v6: rule-based reference lead (ms); default: the checkpoint run's preview_ms, else 0")
p.add_argument("--gate", type=float, nargs=2, default=None, metavar=("T0", "T1"),
               help="residual gate ramp (s); default: the value in the checkpoint's run config.json")
p.add_argument("--pelvis-shift", type=float, default=None,
               help="v10: pelvis line forward of the cad/v4 plan (mm); default: the checkpoint run's, else 0")
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from lib.agents.rsl_rl_ppo_cfg import MoonwalkPPORunnerCfg  # noqa: E402
from lib.controller import pelvis_pitch  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS  # noqa: E402
from lib.rl_env import MoonwalkRLEnv, MoonwalkRLEnvCfg  # noqa: E402


def newest_checkpoint():
    cps = sorted((VDIR / "runs" / "rl").glob("*/model_*.pt"), key=lambda f: (f.stat().st_mtime))
    if not cps:
        raise SystemExit("no checkpoint in runs/rl/; pass --checkpoint or --zero-policy")
    return cps[-1]


def make_policy(env, ckpt):
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from isaaclab.utils.dict import class_to_dict
    from rsl_rl.runners import OnPolicyRunner
    agent = MoonwalkPPORunnerCfg()
    wenv = RslRlVecEnvWrapper(env, clip_actions=agent.clip_actions)
    import importlib.metadata as md
    from isaaclab_rl.rsl_rl.utils import handle_deprecated_rsl_rl_cfg
    agent = handle_deprecated_rsl_rl_cfg(agent, md.version("rsl-rl-lib"))
    runner = OnPolicyRunner(wenv, class_to_dict(agent), log_dir=None, device=agent.device)
    runner.load(str(ckpt))
    pol = runner.get_inference_policy(device=env.device)
    return wenv, pol


def main():
    cfg = MoonwalkRLEnvCfg()
    cfg.variant = a.variant
    cfg.scene.num_envs = a.envs
    cfg.scene.env_spacing = 1.0
    cfg.hold_max_s = 0.0
    cfg.obs_noise = False if a.envs == 1 else True
    cfg.episode_length_s = a.seconds + 10
    cfg.table_s = a.seconds + 5
    if a.random:
        cfg.latency_ms = (0.0, 15.0)
        cfg.randomize_electronics = True
    if a.latency_ms is not None:
        cfg.latency_ms = (a.latency_ms, a.latency_ms)
    if a.mp4:
        a.gif = True                                               # same camera and capture path, other encoder
        cfg.side_camera_res = tuple(a.res)
    cfg.side_camera = a.gif
    ckpt = None if a.zero_policy else (a.checkpoint or newest_checkpoint())
    run_cfg = {}
    if ckpt is not None and (Path(ckpt).parent / "config.json").exists():
        run_cfg = json.loads((Path(ckpt).parent / "config.json").read_text())["env_cfg"]
    run_cycle = run_cfg.get("cycle_s") or 4.0                     # v5 runs have no cycle_s: 4 s
    cfg.cycle_s = a.cycle if a.cycle is not None else run_cfg.get("cycle_s")
    cfg.ramp_s = a.ramp_s if a.ramp_s is not None else (run_cfg.get("ramp_s") or 1.0)
    run_ramp = run_cfg.get("ramp_s") or 1.0
    cfg.preview_ms = a.preview_ms if a.preview_ms is not None else (run_cfg.get("preview_ms") or 0.0)
    cfg.step_mm = a.step_mm if a.step_mm is not None else (run_cfg.get("step_mm") or 40.0)
    cfg.timing = a.timing if a.timing is not None else (run_cfg.get("timing") or "O4n")
    cfg.pelvis_shift_mm = a.pelvis_shift if a.pelvis_shift is not None else (run_cfg.get("pelvis_shift_mm") or 0.0)
    same = (abs(cfg.step_mm - (run_cfg.get("step_mm") or 40.0)) < 1e-9 and cfg.timing == (run_cfg.get("timing") or "O4n"))
    if a.gate is not None:
        cfg.gate_s = tuple(a.gate)
    elif run_cfg.get("gate_s") and abs((cfg.cycle_s or 4.0) - run_cycle) < 1e-9 and abs(cfg.ramp_s - run_ramp) < 1e-9 and same:
        cfg.gate_s = tuple(run_cfg["gate_s"])                     # else: derived from the cycle (lib/rl_env.py)
    cfg.finalize()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    pol_name = "zero policy (= v5 rule-based)" if ckpt is None else f"PPO policy {ckpt}"
    with launch_simulation(cfg, a):
        env = MoonwalkRLEnv(cfg)
        sampled = None
        if a.random:
            sampled = env.randomize_robustness(torch.Generator().manual_seed(a.seed))
        if ckpt is not None:
            wenv, pol = make_policy(env, ckpt)
            obs = wenv.get_observations()
        else:
            env.reset()
        r = env.robot
        n_steps = int((env.table.t_startup + a.seconds) / env.step_dt)
        if a.envs > 1:
            return evaluate_many(env, wenv if ckpt else None, pol if ckpt else None, n_steps, pol_name, sampled, stamp)
        out = VDIR / "runs" / "gait" / f"{a.variant}_{stamp}{'_' + a.tag if a.tag else ''}"
        out.mkdir(parents=True, exist_ok=True)
        servo = env.servo
        servo.log, servo.log_tau, servo.log_vel, servo.log_avail = True, [], [], []
        bi = {b: i for i, b in enumerate(r.body_names)}
        keys = ("t", "base", "pitch", "q", "q_tgt", "q_plan", "feet", "wheels", "support", "phase", "fallen", "locked",
                "com", "foot_quat", "f_feet", "f_wheels", "theta_A", "theta_B", "tc", "theta_L", "theta_R", "I_flat",
                "w_flat", "J_toe", "root_quat", "action", "m_vec", "mz_vec", "rew")
        if a.log_dyn:
            keys += ("dyn_pos", "dyn_quat", "dyn_acc", "dyn_w", "dyn_alpha", "cp")
        log = {k: [] for k in keys}
        tab = env.table
        frames, t_fall = [], None
        writer, n_video = None, 0                                   # v11: --mp4 encoder
        rew_sum = {}
        for i in range(n_steps):
            k = int(tab.idx(env.tick())[0])
            if ckpt is not None:
                with torch.inference_mode():
                    act = pol(obs)
                obs, _, dones, _ = wenv.step(act)
                term = env.reset_terminated
            else:
                act = torch.zeros(1, 6, device=env.device)
                _, _, term, _, _ = env.step(act)
            if a.gif:
                b = r.data.root_link_pos_w.torch[0]
                eye = torch.tensor([[float(b[0]) + a.cam_dist, float(b[1]), a.cam_z]], device=env.device)
                tg = torch.tensor([[float(b[0]), float(b[1]), a.cam_target_z]], device=env.device)
                env.scene["camera"].set_world_poses_from_view(eye, tg)
                if i % (round(1 / (env.step_dt * a.fps)) if a.mp4 else 5) == 0:
                    rgb = env.scene["camera"].data.output["rgb"][0]
                    img = rgb.torch[..., :3].cpu().numpy() if hasattr(rgb, "torch") else rgb[..., :3].cpu().numpy()
                    if a.mp4:                                    # v11: streamed to the encoder (1080p frames are big)
                        if writer is None:
                            import imageio_ffmpeg
                            writer = imageio_ffmpeg.write_frames(
                                str(out / f"walk_{a.variant}.mp4"), (img.shape[1], img.shape[0]), fps=a.fps,
                                codec="libx264", pix_fmt_out="yuv420p", quality=9, macro_block_size=1)
                            writer.send(None)
                        writer.send(np.ascontiguousarray(img.astype("uint8")))
                        n_video += 1
                    else:
                        frames.append(img)
            # the logged state is the one reached after this step's physics; the targets are this step's
            # (run_gait.py logs the state measured before the step: the time base differs by one control step,
            # the targets and the clock are aligned)
            th = tab.theta[k].tolist()
            supp = "L" if int(tab.support[k]) == 0 else "R"
            log["t"].append(i * env.step_dt)
            log["base"].append((r.data.root_link_pos_w.torch[0] - env.scene.env_origins[0]).tolist())
            log["pitch"].append(float(pelvis_pitch(r.data.root_link_quat_w.torch)[0]))
            log["q"].append(r.data.joint_pos.torch[0, env.active_ids].tolist())
            log["q_tgt"].append(env.targets[0].tolist())
            log["q_plan"].append(env.ctrl_info["tgt_now"][0].tolist())   # v6: plan at the current tick (no preview)
            log["action"].append(env.act[0].tolist())
            log["feet"].append([r.data.body_link_pos_w.torch[0, bi[f"{s}_foot"]].tolist() for s in ("L", "R")])
            log["wheels"].append([[r.data.body_link_pos_w.torch[0, bi[f"{s}_{k}"]].tolist() for k in env.axles]
                                  for s in ("L", "R")])
            log["locked"].append(env.clutch.locked[0].tolist())
            log["com"].append((env.com_w()[0] + env.scene.env_origins[0]).tolist())
            log["foot_quat"].append([r.data.body_link_quat_w.torch[0, bi[f"{s}_foot"]].tolist() for s in ("L", "R")])
            fn = env.feet.data.net_normal_forces_w.torch[0]
            log["f_feet"].append([float(fn[j].norm()) for j in env.fs_ids])
            wn = env.wheels.data.net_normal_forces_w.torch[0]
            log["f_wheels"].append([sum(float(wn[j].norm()) for j in ids) for ids in env.ws_ids])
            log["theta_L"].append(th[0])
            log["theta_R"].append(th[1])
            log["theta_A"].append(th[0] if supp == "L" else th[1])
            log["theta_B"].append(th[1] if supp == "L" else th[0])
            log["tc"].append(float("nan") if bool(tab.startup[k]) else float(tab.tc[k]))
            log["support"].append(supp)
            log["phase"].append("startup" if bool(tab.startup[k]) else "gait")
            log["I_flat"].append(env.ctrl.I[0].tolist())
            log["w_flat"].append(env.ctrl_info["w"][0].tolist())
            log["J_toe"].append([0.0, 0.0])
            log["root_quat"].append(r.data.root_link_quat_w.torch[0].tolist())
            log["m_vec"].append([float(env.m[x][0]) for x in ("back", "front", "left", "right")])
            log["mz_vec"].append([float(env.mz[x][0]) for x in ("back", "front", "left", "right")])   # v11: ZMP
            log["rew"].append({kk: float(v[0]) for kk, v in env.term_parts.items()})
            if a.log_dyn:                                          # v11: full-dynamics ZMP / CoP check
                d = r.data
                log["dyn_pos"].append((d.body_com_pos_w.torch[0] - env.scene.env_origins[0]).tolist())
                log["dyn_quat"].append(d.body_com_quat_w.torch[0].tolist())
                log["dyn_acc"].append(d.body_com_lin_acc_w.torch[0].tolist())
                log["dyn_w"].append(d.body_com_ang_vel_w.torch[0].tolist())
                log["dyn_alpha"].append(d.body_com_ang_acc_w.torch[0].tolist())
                cs = []
                for sens, ids in ((env.feet, env.fs_ids), (env.wheels, [j for ids_ in env.ws_ids for j in ids_])):
                    fz = sens.data.normal_force_matrix_w.torch[0, :, 0]
                    cp = sens.data.contact_pos_w.torch[0, :, 0]
                    cs += [fz[j].tolist() + (cp[j] - env.scene.env_origins[0]).tolist() for j in ids]
                log["cp"].append(cs)
            log["fallen"].append(bool(term[0]))
            if bool(term[0]):
                t_fall = i * env.step_dt
                break
        order = [servo.joint_names.index(j) for j in ACTIVE_JOINTS]
        tau = torch.stack(servo.log_tau)[:, 0].cpu().numpy()[:, order]
        vel = torch.stack(servo.log_vel)[:, 0].cpu().numpy()[:, order]
        avail = torch.stack(servo.log_avail)[:, 0].cpu().numpy()[:, order]
        fsm = env.fsm
        rew = {kk: np.array([x[kk] for x in log["rew"]]) for kk in (log["rew"][0] if log["rew"] else {})}
        arr = {kk: np.array(v) for kk, v in log.items() if kk != "rew"}
        np.savez_compressed(out / "trace.npz", **arr, tau=tau, vel=vel, avail=avail,
                            **{f"rew_{kk}": v for kk, v in rew.items()},
                            kf_names=np.array([kf.name for kf in fsm.half]),
                            kf_t=np.array([kf.t / (fsm.T / 2) for kf in fsm.half]), slide_lead=fsm.slide_lead,
                            t_startup=fsm.t_startup, cycle=fsm.T, step=fsm.s,
                            origin=env.scene.env_origins[0].cpu().numpy(),
                            **({"dyn_mass": r.data.body_mass.torch[0].cpu().numpy(),
                                "dyn_inertia": r.data.body_inertia.torch[0].cpu().numpy(),
                                "dyn_names": np.array(r.body_names),
                                "cp_names": np.array([f"{s}_foot" for s in "LR"]
                                                     + [f"{s}_{k}" for s in "LR" for k in env.axles])}
                               if a.log_dyn else {}))
        base = arr["base"]
        gi = arr["t"] >= fsm.t_startup
        back = -(base[-1, 1] - base[gi][0, 1]) * 1000 if gi.any() else 0.0
        meta = {"variant": a.variant, "timing": cfg.timing, "pelvis": f"constant {fsm.pelvis_start:g}", "step_mm": fsm.s,
                "ankle_mode": "flat_ground (v10)" if cfg.flat_ground else "flatloop", "interp": "pchip", "cycle_s": fsm.T, "policy": pol_name,
                "gait_seconds_requested": a.seconds,
                "survived_s": float((arr["t"][-1] if t_fall is None else t_fall) - fsm.t_startup),
                "fell": t_fall is not None, "backward_distance_mm": float(back),
                "conditions": f"1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, v5 RL env "
                              f"({pol_name}; residual on the v5 rule-based controller: timing {cfg.timing}, step "
                              f"{cfg.step_mm:g} mm, sag ff {cfg.sag_ff_deg:g} deg; action scale "
                              f"{cfg.action_scale_deg[0]:g} deg, residual gate {cfg.gate_s[0]:g}-{cfg.gate_s[1]:g} s; v6: cycle {fsm.T:g} s, clock ease-in {cfg.ramp_s:g} s, preview {cfg.preview_ms:g} ms), servo latency "
                              f"{'%g ms fixed' % a.latency_ms if a.latency_ms is not None else ('0-15 ms random' if a.random else '5-10 ms random per reset')}, "
                              f"servo model (backlash per robot.yaml, 0.088° quantisation), zoned friction, "
                              f"{'robustness randomization' if a.random else 'no randomization'}, no observation noise"}
        (out / "summary.json").write_text(json.dumps(meta, indent=1))
        print(f"[play_rl] {json.dumps(meta)}\n[play_rl] trace -> {out}", flush=True)
        if writer is not None:
            writer.close()
            print(f"[play_rl] MP4 ({n_video} frames, {a.res[0]}x{a.res[1]}, {a.fps} fps, real time) -> "
                  f"{out / f'walk_{a.variant}.mp4'}", flush=True)
        if a.gif and frames:
            from PIL import Image
            imgs = [Image.fromarray(f.astype("uint8")) for f in frames]
            gif = out / f"walk_{a.variant}.gif"
            imgs[0].save(gif, save_all=True, append_images=imgs[1:], duration=50, loop=0, optimize=True)
            print(f"[play_rl] GIF ({len(imgs)} frames, real time) -> {gif}", flush=True)
        env.close()


def evaluate_many(env, wenv, pol, n_steps, pol_name, sampled, stamp):
    n, dev = env.num_envs, env.device
    alive = torch.ones(n, dtype=torch.bool, device=dev)
    fell_at = torch.full((n,), float("nan"))
    fall_dir = [""] * n
    y0 = None
    stall = torch.zeros(n, device=dev)
    fwd = torch.zeros(n, device=dev)
    cnt = torch.zeros(n, device=dev)
    mmin = torch.full((n,), 1e9, device=dev)
    mmin1 = torch.full((n,), 1e9, device=dev)                     # first gait cycle (start-up transient)
    obs = wenv.get_observations() if wenv is not None else None
    for i in range(n_steps):
        if pol is not None:
            with torch.inference_mode():
                act = pol(obs)
            obs, _, _, _ = wenv.step(act)
        else:
            env.step(torch.zeros(n, 6, device=dev))
        term = env.reset_terminated & alive
        if term.any():
            for e in torch.where(term)[0].tolist():
                fell_at[e] = i * env.step_dt
                g = env.robot.data.projected_gravity_b.torch[e]
                fall_dir[e] = ("forward" if g[1] > 0 else "backward") if abs(g[1]) > abs(g[0]) else \
                    ("right" if g[0] < 0 else "left")
            alive &= ~term
        if env.table.t_startup <= i * env.step_dt < env.table.t_startup + env.table.T:
            mm1 = torch.minimum(env.m["fore_aft"], env.m["lateral"]) * 1000.0
            mmin1 = torch.where(alive, torch.minimum(mmin1, mm1), mmin1)
        if i * env.step_dt >= env.table.t_startup + env.table.T:    # steady gait: after the first cycle
            v = env.v_f * 1000.0                                    # backward speed, EMA 0.05 s, mm/s
            a_ = alive.float()
            stall += (v < 2.0).float() * a_
            fwd += (v < -2.0).float() * a_
            cnt += a_
            mm = torch.minimum(env.m["fore_aft"], env.m["lateral"]) * 1000.0
            mmin = torch.where(alive, torch.minimum(mmin, mm), mmin)
        if i * env.step_dt >= env.table.t_startup and y0 is None:
            y0 = (env.robot.data.root_link_pos_w.torch[:, 1]).clone()
    yb = -(env.robot.data.root_link_pos_w.torch[:, 1] - y0) * 1000
    al = alive.cpu()
    back = yb.cpu()
    dirs = {d: fall_dir.count(d) for d in ("forward", "backward", "left", "right")}
    res = {"policy": pol_name, "envs": n, "seconds": a.seconds, "mode": "random" if a.random else "nominal",
           "standing_rate": float(al.float().mean()), "falls_by_direction": dirs,
           "fall_times_s": [round(float(x) - env.table.t_startup, 2) for x in fell_at[~al]],
           "backward_mm_alive_min_max": [float(back[al].min()), float(back[al].max())] if al.any() else None,
           "backward_mm_alive_mean": float(back[al].mean()) if al.any() else None,
           "pelvis_stall_pct_mean_max": [float(100 * (stall / cnt.clamp(min=1))[alive].mean()),
                                         float(100 * (stall / cnt.clamp(min=1))[alive].max())] if al.any() else None,
           "pelvis_forward_pct_mean_max": [float(100 * (fwd / cnt.clamp(min=1))[alive].mean()),
                                           float(100 * (fwd / cnt.clamp(min=1))[alive].max())] if al.any() else None,
           "margin_min_mm_median_worst": [float(mmin[alive].median()), float(mmin[alive].min())] if al.any() else None,
           "margin_min_mm_first_cycle_median_worst": [float(mmin1[alive].median()), float(mmin1[alive].min())]
           if al.any() else None,
           "speed_note": "pelvis speed = EMA 0.05 s of the root-link backward velocity, steady gait (after the first "
                         "cycle); stall = < 2 mm/s, forward = < -2 mm/s",
           "conditions": f"{n} envs, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, v5 RL env, "
                         + ("randomized: friction ±30 %, mass ±15 %, electronics ±40 g (battery 20-100 g)/±1 cm, latency 0–15 ms, "
                            "backlash 0–1°, rolling resistance ±50 %" if a.random else "nominal parameters"),
           "pass": float(al.float().mean()) >= 0.9 if a.random else None, "sampled": sampled}
    out = VDIR / "runs" / "robustness" / f"rl_{'random' if a.random else 'nominal'}_{n}env_{stamp}{'_' + a.tag if a.tag else ''}"
    out.mkdir(parents=True, exist_ok=True)
    (out / "result.json").write_text(json.dumps(res, indent=1))
    print("[play_rl] " + json.dumps({k: v for k, v in res.items() if k != "sampled"}), flush=True)
    env.close()


if __name__ == "__main__":
    main()
