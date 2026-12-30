"""Export everything the real robot needs to run the v17 Q1 gait without Isaac (user 2026-12-15: hand-off to the
computer that drives the servos). Runs the policy once in the RL environment (1 env, nominal, fixed latency, no noise)
and writes to <out> (default: <repo>/firmware/handoff/data):

  ref_table.npz   the rule-based reference per control tick (100 Hz): hk_plan, phi, theta, tc, phase, support,
                  startup (lib/ref_table.py), for the whole run + margin
  params.json     controller and policy constants: dt, start-up, cycle, preview ticks, residual gate, action scale,
                  joint limits, sag feedforward, flat_ground, standing pose, observation layout, normalizer eps
  actor.npz       actor weights (obs normalizer mean / std, 4 linear layers, ELU) from the rsl-rl checkpoint
  reference_log.npz  per control step of the simulated run: tick, obs (35, the exact policy input), act_raw (policy
                  output), act (clipped), base (rule-based targets), gate, targets (sent to the servos), q (measured
                  joints at the step), projected gravity, body angular velocity, pelvis pitch, root height, backward
                  distance: the test vectors a port must reproduce
  targets_100hz.csv  t, L/R hip, knee, ankle targets in degrees (joint convention of cad/v7 robot.yaml): the
                  open-loop playback trajectory, starting from the standing pose

Joint order everywhere: L_hip_pitch, L_knee_pitch, L_ankle_pitch, R_hip_pitch, R_knee_pitch, R_ankle_pitch (rad,
unless a column says deg).
"""
import json
import math
import time
from pathlib import Path

from _boot import VDIR, finish_args, parser

p = parser("export the Q1 controller, policy and a reference log for the real robot")
p.add_argument("--checkpoint", default=str(VDIR / "runs/rl/20261117-152552_Q1/model_14675.pt"))
p.add_argument("--seconds", type=float, default=68.0, help="gait duration after the 2 s start-up")
p.add_argument("--latency-ms", type=float, default=7.0)
p.add_argument("--out", default=str(VDIR.parents[1] / "firmware" / "handoff" / "data"))
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from lib.controller import pelvis_pitch  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS  # noqa: E402
from lib.rl_env import MoonwalkRLEnv, MoonwalkRLEnvCfg  # noqa: E402

D2R = math.pi / 180.0


def make_policy(env, ckpt):
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from isaaclab.utils.dict import class_to_dict
    from rsl_rl.runners import OnPolicyRunner
    from lib.agents.rsl_rl_ppo_cfg import MoonwalkPPORunnerCfg
    import importlib.metadata as md
    from isaaclab_rl.rsl_rl.utils import handle_deprecated_rsl_rl_cfg
    agent = MoonwalkPPORunnerCfg()
    wenv = RslRlVecEnvWrapper(env, clip_actions=agent.clip_actions)
    agent = handle_deprecated_rsl_rl_cfg(agent, md.version("rsl-rl-lib"))
    runner = OnPolicyRunner(wenv, class_to_dict(agent), log_dir=None, device=agent.device)
    runner.load(str(ckpt))
    return wenv, runner.get_inference_policy(device=env.device)


def main():
    ckpt = Path(a.checkpoint)
    run_cfg = json.loads((ckpt.parent / "config.json").read_text())["env_cfg"]
    cfg = MoonwalkRLEnvCfg()                                   # same settings as tools/play_rl.py with this checkpoint
    cfg.scene.num_envs = 1
    cfg.scene.env_spacing = 1.0
    cfg.hold_max_s = 0.0
    cfg.obs_noise = False
    cfg.episode_length_s = a.seconds + 10
    cfg.table_s = a.seconds + 5
    cfg.latency_ms = (a.latency_ms, a.latency_ms)
    cfg.cycle_s = run_cfg.get("cycle_s")
    cfg.ramp_s = run_cfg.get("ramp_s") or 1.0
    cfg.preview_ms = run_cfg.get("preview_ms") or 0.0
    cfg.step_mm = run_cfg.get("step_mm") or 40.0
    cfg.timing = run_cfg.get("timing") or "O4n"
    cfg.pelvis_shift_mm = run_cfg.get("pelvis_shift_mm") or 0.0
    if run_cfg.get("gate_s"):
        cfg.gate_s = tuple(run_cfg["gate_s"])
    cfg.finalize()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    with launch_simulation(cfg, a):
        env = MoonwalkRLEnv(cfg)
        wenv, pol = make_policy(env, ckpt)
        obs = wenv.get_observations()
        tab, ctrl, r = env.table, env.ctrl, env.robot
        n_steps = int((tab.t_startup + a.seconds) / env.step_dt)
        keys = ("tick", "obs", "act_raw", "act", "base", "gate", "targets", "q", "qd", "grav", "angvel", "pitch",
                "root_z", "backward_mm", "fallen")
        log = {k: [] for k in keys}
        y0 = float(r.data.root_link_pos_w.torch[0, 1])
        for _ in range(n_steps):
            ob = obs["policy"] if hasattr(obs, "keys") else obs
            d = r.data
            q = d.joint_pos.torch[0, env.active_ids]
            log["tick"].append(int(env.tick()[0]))
            log["obs"].append(ob[0].tolist())
            log["q"].append(q.tolist())
            log["qd"].append(d.joint_vel.torch[0, env.active_ids].tolist())
            log["grav"].append(d.projected_gravity_b.torch[0].tolist())
            log["angvel"].append(d.root_link_ang_vel_b.torch[0].tolist())
            log["pitch"].append(float(pelvis_pitch(d.root_link_quat_w.torch)[0]))
            with torch.inference_mode():
                act = pol(obs)
            log["act_raw"].append(act[0].tolist())
            obs, _, dones, _ = wenv.step(act)
            g0, g1 = cfg.gate_s
            log["gate"].append(float(np.clip((float(env.gait_time()[0]) - env.step_dt - g0) / (g1 - g0), 0.0, 1.0)))
            log["act"].append(env.act[0].tolist())
            log["base"].append(env.base[0].tolist())
            log["targets"].append(env.targets[0].tolist())
            log["root_z"].append(float(r.data.root_link_pos_w.torch[0, 2]))
            log["backward_mm"].append(-(float(r.data.root_link_pos_w.torch[0, 1]) - y0) * 1000.0)
            fell = bool(env.reset_terminated[0])
            log["fallen"].append(fell)
            if fell:
                break
        arr = {k: np.array(v) for k, v in log.items()}
        # the gate actually applied: recover it from targets = clip(base + gate * scale * act)
        np.savez_compressed(out / "reference_log.npz", **arr)
        np.savez_compressed(out / "ref_table.npz", hk_plan=tab.hk_plan.cpu().numpy(), phi=tab.phi.cpu().numpy(),
                            theta=tab.theta.cpu().numpy(), tc=tab.tc.cpu().numpy(), phase=tab.phase.cpu().numpy(),
                            support=tab.support.cpu().numpy(), startup=tab.startup.cpu().numpy(),
                            clock_speed=tab.clock_speed.cpu().numpy())
        sd = torch.load(ckpt, map_location="cpu", weights_only=False)["actor_state_dict"]
        np.savez(out / "actor.npz", obs_mean=sd["obs_normalizer._mean"][0].numpy(),
                 obs_std=sd["obs_normalizer._std"][0].numpy(),
                 **{f"W{i}": sd[f"mlp.{2 * i}.weight"].numpy() for i in range(4)},
                 **{f"b{i}": sd[f"mlp.{2 * i}.bias"].numpy() for i in range(4)})
        params = {
            "source": {"train_version": "v17", "cad_version": "v7 (r1)", "checkpoint": str(ckpt.relative_to(VDIR)),
                       "exported": time.strftime("%Y-%m-%d %H:%M"), "tool": "train/v17/tools/export_handoff.py",
                       "sim_conditions": f"1 env, nominal, servo latency {a.latency_ms} ms fixed, no observation "
                                         "noise, Isaac Sim 6.1 PhysX dt 1 ms, control 100 Hz"},
            "joint_order": ACTIVE_JOINTS,
            "dt": env.step_dt, "t_startup": tab.t_startup, "cycle_s": tab.T, "table_ticks": tab.K,
            "preview_ticks": ctrl.preview, "gate_s": list(cfg.gate_s), "action_scale_rad": env.scale.tolist(),
            "q_lo_rad": env.q_lo.tolist(), "q_hi_rad": env.q_hi.tolist(),
            "q_stand_rad": env.q_stand.tolist(),
            "flat_ground": cfg.flat_ground, "ki": ctrl.ki, "psi_w": ctrl.psi_w,
            "flat_on_rad": ctrl.on, "flat_off_rad": ctrl.off, "i_limit_rad": ctrl.ilim,
            "sag_ff_rad": ctrl.sag, "load_on_rad": ctrl.lon, "load_full_rad": ctrl.lfull,
            "obs_layout": [["sin_phase", 1], ["cos_phase", 1], ["startup_progress", 1], ["q", 6], ["0.1*qd", 6],
                           ["base", 6], ["act_prev_clipped", 6], ["projected_gravity_body", 3],
                           ["angvel_body", 3], ["I_over_3deg", 2]],
            "normalizer": "(obs - obs_mean) / (obs_std + 0.01)", "activation": "elu", "action_clip": 1.0,
            "steps_logged": len(log["tick"]), "fell": bool(arr["fallen"].any()),
            "backward_mm_end": float(arr["backward_mm"][-1]),
        }
        (out / "params.json").write_text(json.dumps(params, indent=1))
        t = np.arange(len(arr["targets"])) * env.step_dt
        hdr = "t_s," + ",".join(f"{j}_deg" for j in ACTIVE_JOINTS)
        np.savetxt(out / "targets_100hz.csv", np.c_[t, arr["targets"] / D2R], delimiter=",", header=hdr,
                   comments="", fmt="%.4f")
        print(f"[export_handoff] {len(t)} steps, fell {params['fell']}, backward {params['backward_mm_end']:.0f} mm "
              f"-> {out}", flush=True)


if __name__ == "__main__":
    main()
