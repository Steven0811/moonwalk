"""Train the v5 residual moonwalk policy with rsl_rl PPO (Isaac Lab 3.0, Isaac Sim PhysX, no viewer).

  --envs 4096 --iterations 1500           training run -> runs/rl/<stamp>_<tag>/ (model_*.pt, TensorBoard, config)
  --reward-check                          hard rule 10: per-term reward means for the zero policy and for a random
                                          policy (same envs, 6 s each), no training
  --no-random                             nominal parameters (default: robustness randomization, see play_rl.py)
  --resume PATH                           continue from a checkpoint
"""
import json
import time

from _boot import VDIR, finish_args, parser

p = parser("v5 RL training (rsl_rl PPO)")
p.add_argument("--envs", type=int, default=4096)
p.add_argument("--iterations", type=int, default=None)
p.add_argument("--no-random", action="store_true")
p.add_argument("--reward-check", action="store_true")
p.add_argument("--resume", default=None)
p.add_argument("--seed", type=int, default=42)
p.add_argument("--tag", default="")
p.add_argument("--cycle", type=float, default=None, help="v6: gait cycle time (s); default gait.yaml (4 s)")
p.add_argument("--ramp-s", type=float, default=None, help="v6: cycle-clock ease-in after the start-up (s); default 1.0 (v5)")
p.add_argument("--step-mm", type=float, default=None, help="v7: step length per cycle (mm); default 40 (v5/v6)")
p.add_argument("--timing", default=None, help="v7: keyframe timing preset (lib/timing.py); default O4n (v5/v6)")
p.add_argument("--preview-ms", type=float, default=None, help="v6: rule-based reference lead (ms); default 0 (v5)")
p.add_argument("--hold-max", type=float, default=None, help="v6: max random standing hold (s); default one cycle")
p.add_argument("--gate", type=float, nargs=2, default=None, metavar=("T0", "T1"),
               help="residual gate ramp (s of gait time; default MoonwalkRLEnvCfg.gate_s)")
p.add_argument("--w-jspeed", type=float, default=None, help="v7: joint-speed penalty weight (RewardCfg.w_jspeed)")
p.add_argument("--w-sym", type=float, default=None, help="v11: slide symmetry penalty weight (RewardCfg.w_sym)")
p.add_argument("--margin-kind", default=None, choices=("zmp", "zmp_c", "static"),
               help="v11b: margin used by the reward (RewardCfg.margin_kind); zmp_c = tools/zmp_margin.py's, 80 ms late")
p.add_argument("--w-lean", type=float, default=None, help="v12: body-lean penalty weight (RewardCfg.w_lean)")
p.add_argument("--lean-free", type=float, default=None, help="v12: lean free band (mm, RewardCfg.lean_free_mm)")
p.add_argument("--w-pitch", type=float, default=None, help="v12: pelvis pitch penalty weight (RewardCfg.w_pitch)")
p.add_argument("--w-bob", type=float, default=None, help="v17: pelvis height bob penalty weight (RewardCfg.w_bob)")
p.add_argument("--w-posc", type=float, default=None, help="v17: pelvis pitch oscillation penalty weight (RewardCfg.w_posc)")
p.add_argument("--w-vjit", type=float, default=None, help="v17: pelvis speed jitter penalty weight (RewardCfg.w_vjit)")
p.add_argument("--w-vslide", type=float, default=None, help="v14: slider speed vs plan penalty weight (RewardCfg.w_vslide)")
p.add_argument("--w-lateral", type=float, default=None, help="v13: lateral offset / yaw penalty weight (RewardCfg.w_lateral)")
p.add_argument("--margin-min", type=float, default=None, help="v17: margin below this (mm) is penalised (RewardCfg.margin_min_mm, default 12)")
p.add_argument("--w-margin", type=float, default=None, help="override RewardCfg.w_margin (fine-tuning)")
p.add_argument("--reset-std", type=float, default=None, help="after --resume: set the action std to this (re-open exploration)")
p.add_argument("--lateral-huber", action="store_true", help="v14: Huber lateral / yaw term, no cap")
p.add_argument("--pelvis-shift", type=float, default=None, help="v10: pelvis line forward of the cad/v4 plan (mm)")
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import torch  # noqa: E402

from lib.agents.rsl_rl_ppo_cfg import MoonwalkPPORunnerCfg  # noqa: E402
from lib.rl_env import MoonwalkRLEnv, MoonwalkRLEnvCfg  # noqa: E402


def main():
    cfg = MoonwalkRLEnvCfg()
    cfg.variant = a.variant
    cfg.scene.num_envs = a.envs
    cfg.scene.env_spacing = 1.0
    if not a.no_random:
        cfg.latency_ms = (0.0, 15.0)
        cfg.randomize_electronics = True
    cfg.seed = a.seed
    cfg.cycle_s = a.cycle
    if a.ramp_s is not None:
        cfg.ramp_s = a.ramp_s
    if a.preview_ms is not None:
        cfg.preview_ms = a.preview_ms
    if a.step_mm is not None:
        cfg.step_mm = a.step_mm
    if a.timing is not None:
        cfg.timing = a.timing
    if a.lateral_huber:
        cfg.reward.lateral_huber = True
    if a.pelvis_shift is not None:
        cfg.pelvis_shift_mm = a.pelvis_shift
    if a.hold_max is not None:
        cfg.hold_max_s = a.hold_max
    if a.gate is not None:
        cfg.gate_s = tuple(a.gate)
    if a.w_margin is not None:
        cfg.reward.w_margin = a.w_margin
    if a.margin_min is not None:
        cfg.reward.margin_min_mm = a.margin_min
    if a.margin_kind is not None:
        cfg.reward.margin_kind = a.margin_kind
    if a.w_sym is not None:
        cfg.reward.w_sym = a.w_sym
    if a.w_lean is not None:
        cfg.reward.w_lean = a.w_lean
    if a.lean_free is not None:
        cfg.reward.lean_free_mm = a.lean_free
    if a.w_pitch is not None:
        cfg.reward.w_pitch = a.w_pitch
    for k_ in ("w_bob", "w_posc", "w_vjit"):
        if getattr(a, k_) is not None:
            setattr(cfg.reward, k_, getattr(a, k_))
    if a.w_vslide is not None:
        cfg.reward.w_vslide = a.w_vslide
    if a.w_lateral is not None:
        cfg.reward.w_lateral = a.w_lateral
    if a.w_jspeed is not None:
        cfg.reward.w_jspeed = a.w_jspeed
    cfg.finalize()
    agent = MoonwalkPPORunnerCfg()
    agent.seed = a.seed
    if a.iterations:
        agent.max_iterations = a.iterations
    with launch_simulation(cfg, a):
        from isaaclab.utils.dict import class_to_dict
        from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
        from rsl_rl.runners import OnPolicyRunner
        import importlib.metadata as md
        env = MoonwalkRLEnv(cfg)
        sampled = env.randomize_robustness(torch.Generator().manual_seed(a.seed)) if not a.no_random else None
        if a.reward_check:
            return reward_check(env)
        wenv = RslRlVecEnvWrapper(env, clip_actions=agent.clip_actions)
        stamp = time.strftime("%Y%m%d-%H%M%S")
        log_dir = VDIR / "runs" / "rl" / f"{stamp}{'_' + a.tag if a.tag else ''}"
        log_dir.mkdir(parents=True, exist_ok=True)
        from isaaclab_rl.rsl_rl.utils import handle_deprecated_rsl_rl_cfg
        agent = handle_deprecated_rsl_rl_cfg(agent, md.version("rsl-rl-lib"))
        runner = OnPolicyRunner(wenv, class_to_dict(agent), log_dir=str(log_dir), device=agent.device)
        if a.resume:
            runner.load(a.resume)
            if a.reset_std is not None:
                with torch.no_grad():
                    runner.alg.get_policy().distribution.std_param.fill_(a.reset_std)
        else:                                  # zero output layer: iteration 0 = the rule-based gait
            last = [m for m in runner.alg.get_policy().mlp.modules() if isinstance(m, torch.nn.Linear)][-1]
            torch.nn.init.zeros_(last.weight)
            torch.nn.init.zeros_(last.bias)
        meta = {"env_cfg": {k: v for k, v in class_to_dict(cfg).items() if k in (
                    "episode_length_s", "cycle_s", "ramp_s", "preview_ms", "action_scale_deg", "gate_s", "hold_max_s", "timing", "step_mm",
                    "sag_ff_deg", "flat_ground", "pelvis_shift_mm", "obs_noise", "reward", "latency_ms", "randomize_electronics", "variant")},
                "agent_cfg": class_to_dict(agent), "num_envs": a.envs,
                "randomization": "robustness ranges (friction ±30 %, mass ±15 %, electronics ±50 %/±1 cm, latency "
                                 "0-15 ms, backlash 0-1°, rolling resistance ±50 %)" if not a.no_random else "none",
                "rsl_rl": md.version("rsl-rl-lib"), "reset_std": a.reset_std, "physics": "isaacsim_physx dt 1 ms, control 100 Hz",
                "resume": a.resume, "structure": __import__("lib.snapshot", fromlist=["structure"]).structure()}
        (log_dir / "config.json").write_text(json.dumps(meta, indent=1, default=str))
        print(f"[train_rl] log dir {log_dir}", flush=True)
        t0 = time.time()
        runner.learn(num_learning_iterations=agent.max_iterations, init_at_random_ep_len=False)
        runner.save(str(log_dir / f"model_{runner.current_learning_iteration}.pt"))
        print(f"[train_rl] done in {(time.time() - t0) / 60:.1f} min -> {log_dir}", flush=True)
        env.close()


def reward_check(env):
    """Hard rule 10: every term must differ between conditions that should differ."""
    n = env.num_envs
    res = {}
    for name, fn in (("zero", lambda: torch.zeros(n, 6, device=env.device)),
                     ("random", lambda: torch.rand(n, 6, device=env.device) * 2 - 1)):
        env.reset()
        sums, cnt = {}, 0
        for i in range(int(14.0 / env.step_dt)):                  # hold (<= 4 s) + start-up (2 s) + gait
            env.step(fn())
            if i * env.step_dt < 8.0:
                continue
            for k, v in env.term_parts.items():
                sums[k] = sums.get(k, 0.0) + float(v.mean())
            for k, v in env.extras["log"].items():
                if k.startswith("metric/"):
                    sums[k] = sums.get(k, 0.0) + float(v)
            cnt += 1
        res[name] = {k: round(v / cnt, 4) for k, v in sums.items()}
    print("[train_rl] reward check (per-step means, steps 8-14 s of the episode):", flush=True)
    keys = list(res["zero"])
    print(f"{'term':28s} {'zero':>10s} {'random':>10s}")
    for k in keys:
        print(f"{k:28s} {res['zero'][k]:10.4f} {res['random'].get(k, float('nan')):10.4f}", flush=True)
    env.close()


if __name__ == "__main__":
    main()
