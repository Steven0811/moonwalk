"""Robustness acceptance (and the vectorized-vs-single cross-check of hard rule 3).

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV \
        ~/Desktop/IsaacLab/isaaclab.sh -p ~/Desktop/moonwalk/train/v1/tools/robustness.py --variant wheel --envs 64

Each env runs the same rule-based gait clock; the ankle correction (hard rule 12, hip/knee mode) uses that env's
measured joints. With randomization (default): friction ×U(0.7,1.3) per robot shape, all body masses ×U(0.85,1.15),
electronics mass ±50 % / position ±1 cm (base CoM), servo latency 0–15 ms (per reset), backlash 0–1° per joint,
wheel rolling resistance ×U(0.5,1.5). Pass: ≥ 90 % of envs stand for 60 s. Falls are tallied by direction
(forward / backward / left / right from the base tilt at the fall).
--no-random: identical nominal envs; their survival and backward distance must match a single-env run (hard rule 3).
Floor check (hard rule 6): envs × spacing + travel must fit the 400 m ground plane.

v18 (default --gait slow8z): the 8 s SlowGait plan, encoder feedback, the shankloop controller, and the v18 servo
model randomised per env and joint around the bench fit (snapshot/servo_measured.yaml): Kp × U(kp-scale), stop-short
dead band × U(deadband-scale), ankle play U(play-deg) full width, torque / speed derating × U(derate), latency
U(latency) ms per reset. The v17 'backlash 0-1°' draw is not used (it would replace the measured dead band).
"""
import os
import json
import math
import time

from _boot import VDIR, finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--envs", type=int, default=64)
p.add_argument("--seconds", type=float, default=60.0)
p.add_argument("--cycle", type=float, default=None)
p.add_argument("--no-random", action="store_true")
p.add_argument("--seed", type=int, default=0)
p.add_argument("--ankle-mode", default="shankloop", choices=["flatloop", "full", "hipknee", "planned", "shankloop"])
p.add_argument("--gait", default="slow8z", help="v18: plan name in plan/ (lib/slow_gait.py); 'fsm' = the v17 GaitFSM")
p.add_argument("--meas", default="encoder", choices=["encoder", "joint"])
p.add_argument("--k-enc", type=float, default=3.0)
p.add_argument("--k-shank", type=float, default=1.0)
p.add_argument("--shank-limit", type=float, default=2.0)
p.add_argument("--ankle-enc", action="store_true")
p.add_argument("--enc-limit", type=float, default=2.5, help="v18: hip/knee encoder integrator limit (deg)")
p.add_argument("--wheel-crr", type=float, default=None, help="v18: Coulomb rolling coefficient (total); default viscous")
p.add_argument("--wheel-drag", type=float, nargs=2, default=None, metavar=("FRONT", "REAR"), help="v18: bearing drag per axle, mN·m")
p.add_argument("--rear-free", action="store_true", help="v18: rear axles without one-way clutch")
p.add_argument("--wheel-mu", type=float, default=None, help="v18: tyre friction (set before the ±30 % randomization)")
p.add_argument("--floor-mu", type=float, default=None, help="v18: floor friction")
p.add_argument("--latency", type=float, nargs=2, default=(9.0, 20.0), help="v18: servo latency range (ms)")
p.add_argument("--kp-scale", type=float, nargs=2, default=(0.4, 1.2))
p.add_argument("--deadband-scale", type=float, nargs=2, default=(0.5, 1.5))
p.add_argument("--play-deg", type=float, nargs=2, default=(1.5, 2.5))
p.add_argument("--derate", type=float, nargs=2, default=(0.8, 1.0))
p.add_argument("--interp", default="pchip", choices=["pchip", "smooth", "linear"])
p.add_argument("--filt-s", type=float, default=0.0)
p.add_argument("--timing", default="O4n", help="keyframe timing preset (lib/timing.py): O4n (v5 default = O4 without the slide lead), O4 (v3/v4), v2p, O3, v2, T1, T2, O1, O2")
p.add_argument("--pelvis", default="constant", choices=["constant", "keyframes"],
               help="v4 default: constant-speed pelvis; keyframes = gait.yaml phase-1 pelvis (v3 behaviour)")
p.add_argument("--pelvis-start", type=float, default=None, help="constant pelvis: y (mm) rel. the support foot at slide_start; default per step (lib/stepping.py)")
p.add_argument("--step-mm", type=float, default=40.0, help="v5: step length per cycle, mm (gait.yaml 40 = v5 default; 50 tested, margin < 10 mm)")
p.add_argument("--preview-ms", type=float, default=0.0, help="v5: command the plan this far ahead (latency/lag compensation)")
p.add_argument("--ilc-gain", type=float, default=0.0, help="v5: iterative learning compensation gain per sample (0 = off)")
p.add_argument("--sag-ff-deg", type=float, default=-0.6, help="v5: offset on the toe-support ankle target (deg, negative = plantarflex); v5 default -0.6, 0 = v4")
p.add_argument("--load-deg", type=float, nargs=2, default=(10.0, 14.0), metavar=("ON", "FULL"),
               help="v5: plantarflexion window (deg) over which the sag ff / pitch kd weight ramps 0 -> 1")
p.add_argument("--pitch-kd", type=float, default=0.0, help="v5: toe-support ankle += kd * pelvis pitch rate (s); 0 = off")
p.add_argument("--toe-loop", action="store_true", help="enable the toe-stance pelvis-pitch loop (failed test, see controller.py)")
p.add_argument("--slow-ramp", type=float, default=0.0, help="v18 toe-gait search: plan-gait cycle-clock ease-in (s); 0 = off")
p.add_argument("--hip-psi-k", type=float, default=0.0, help="v18 toe-gait search: both hips += k * pelvis pitch (shankloop)")
p.add_argument("--hip-psi-lim", type=float, default=2.0)
p.add_argument("--flat-ramp", type=float, nargs=3, default=None, metavar=("V0", "N", "R0"), help="v18 optimisation: plan-gait clock rate V0 (eased in over R0 s), raised to 1 only inside the flat stages over N of them; replaces --slow-ramp")
p.add_argument("--toe-boost", type=float, nargs="+", default=None, metavar="DEG FADE_TC [H0]", help="v18: extra support toe angle at start-up, fading to 0 at cycle time FADE_TC s; with H0 constant per half from half H0")
p.add_argument("--hip-psi-kd", type=float, default=0.0, help="v18 optimisation: hip pelvis-pitch feedback + kd * pitch rate (s); 0 = off")
p.add_argument("--v1-baseline", action="store_true", help="shorthand for --ankle-mode hipknee --interp smooth")
a = finish_args(p)
if a.v1_baseline:
    a.ankle_mode, a.interp = "hipknee", "smooth"

from isaaclab.app import launch_simulation  # noqa: E402

import torch  # noqa: E402

from lib.controller import MoonwalkController  # noqa: E402
from lib.env import MoonwalkEnv  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402
from lib.gait_fsm import GaitFSM  # noqa: E402
from lib.timing import preset  # noqa: E402
from lib.stepping import resolve  # noqa: E402
from lib.snapshot import gait as load_gait, robot as load_robot  # noqa: E402


def main():
    robot, gait = load_robot(), load_gait()
    cfg = MoonwalkEnvCfg()
    cfg.variant = a.variant
    cfg.episode_length_s = a.seconds + 10
    cfg.scene.num_envs = a.envs
    cfg.scene.env_spacing = 1.0
    if not a.no_random:
        cfg.randomize_electronics = True
        cfg.latency_ms = tuple(a.latency) if a.gait != "fsm" else (0, 15)
    cfg.wheel_crr = a.wheel_crr
    cfg.wheel_drag_nm = tuple(x / 1000 for x in a.wheel_drag) if a.wheel_drag else None
    cfg.rear_free = a.rear_free
    cfg.floor_mu = a.floor_mu
    cfg.finalize()
    side = math.ceil(math.sqrt(a.envs)) * cfg.scene.env_spacing
    assert side + 2.0 < 400.0, "floor too small (hard rule 6)"
    tim, lead, plan_t, p0 = resolve(a.timing, a.step_mm, a.cycle or gait["cycle_time"]) \
        if (not a.v1_baseline and a.gait == "fsm") else ({}, 0.0, None, None)
    if a.gait != "fsm":
        from lib.slow_gait import SlowGait
        fsm = SlowGait(robot, gait, a.gait)
        fsm.ramp = a.slow_ramp
        fsm.flat_ramp = tuple(a.flat_ramp) if a.flat_ramp else None
        fsm.toe_boost = tuple(a.toe_boost) if a.toe_boost else None
        a.timing, a.pelvis = a.gait, "plan"
        fsm.pelvis_start = float("nan")
    else:
        fsm = GaitFSM(robot, gait, a.variant, a.cycle, interp=a.interp, timing=tim, slide_lead_s=lead,
                      pelvis_start=(a.pelvis_start if a.pelvis_start is not None else p0)
                      if (a.pelvis == "constant" and not a.v1_baseline) else None,
                      step_mm=a.step_mm if not a.v1_baseline else None, plan_timing=plan_t)
    tag = "nominal" if a.no_random else "random"
    out = VDIR / "runs" / "robustness" / f"{a.variant}_{tag}_{a.envs}env_{time.strftime('%Y%m%d-%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    with launch_simulation(cfg.sim, a):
        env = MoonwalkEnv(cfg)
        gen = torch.Generator().manual_seed(a.seed)
        sv = env.servo
        hb0 = sv.half_backlash.clone()
        if a.wheel_mu is not None:
            print("tyre friction set:", env.set_wheel_friction(a.wheel_mu), flush=True)
        sampled = {} if a.no_random else env.randomize_robustness(gen)   # bearing drag scaled ×U(0.5,1.5) with rolling
        if not a.no_random and a.gait != "fsm":
            sv.half_backlash = hb0                                # keep the measured dead band, scaled below
            u = lambda lo, hi, *sh: (lo + (hi - lo) * torch.rand(*sh, generator=gen)).to(env.device)
            nj = sv.num_joints
            ks, ds, dr = u(*a.kp_scale, a.envs, nj), u(*a.deadband_scale, a.envs, nj), u(*a.derate, a.envs, nj)
            sv.kp = sv.kp * ks
            sv.half_backlash = sv.half_backlash * ds
            sv.tau_scale, sv.omega_scale = dr.clone(), dr.clone()
            ank = torch.tensor(["ankle" in j for j in sv.joint_names], device=env.device)
            pl = u(*a.play_deg, a.envs, nj) * math.pi / 180 / 2
            sv.play_half = torch.where(ank[None, :], pl, sv.play_half)
            sampled.pop("backlash_deg_mean", None)
            sampled.update(kp_scale_mean=ks.mean(1).tolist(), deadband_scale_mean=ds.mean(1).tolist(),
                           derate_mean=dr.mean(1).tolist(),
                           ankle_play_deg=(pl[:, ank] * 2 * 180 / math.pi).tolist())
        env.reset()
        r = env.robot
        jn = r.joint_names
        ids = {j: jn.index(j) for j in ACTIVE_JOINTS}
        n = int((fsm.t_startup + a.seconds) / 0.01)
        ctrl = MoonwalkController(fsm, a.envs, env.device, ankle_mode=a.ankle_mode, toe_loop=a.toe_loop,
                                 filt_s=0.0 if a.v1_baseline else a.filt_s,
                                 preview_s=0.0 if a.v1_baseline else a.preview_ms / 1000.0,
                                 ilc_gain=0.0 if a.v1_baseline else a.ilc_gain,
                                 sag_ff_deg=0.0 if a.v1_baseline else a.sag_ff_deg,
                                 pitch_kd=0.0 if a.v1_baseline else a.pitch_kd,
                                 load_on_deg=a.load_deg[0], load_full_deg=a.load_deg[1],
                                 k_enc=a.k_enc, enc_limit_deg=a.enc_limit, k_shank=a.k_shank, shank_limit_deg=a.shank_limit, ankle_enc=a.ankle_enc,
                                 hip_psi_k=a.hip_psi_k, hip_psi_lim_deg=a.hip_psi_lim, hip_psi_kd=a.hip_psi_kd)
        enc_order = torch.tensor([env.servo.joint_names.index(j) for j in ACTIVE_JOINTS], device=env.device)
        ctrl_ids = torch.tensor([ids[j] for j in ACTIVE_JOINTS], device=env.device)
        fell_at = torch.full((a.envs,), float("nan"))
        fall_dir = [""] * a.envs
        y0 = None
        for i in range(n):
            t = i * 0.01
            q = env.servo.encoder_pos[:, enc_order] if (a.meas == "encoder" and env.servo.calls > 0) \
                else r.data.joint_pos.torch[:, ctrl_ids]
            act, _ = ctrl.step(t, q, r.data.root_link_quat_w.torch)   # same controller as run_gait.py, per env
            fallen_now = env.fallen().cpu()
            g = r.data.projected_gravity_b.torch.cpu()
            for e in torch.nonzero(fallen_now & torch.isnan(fell_at)).flatten().tolist():
                fell_at[e] = t
                # gravity in the body frame: tipping forward (top toward +Y) gives g_b = (0, +sin, -cos); tipping
                # right (top toward +X) gives g_b.x = +sin. Derived; checked against a known fall in the README.
                gx, gy = float(g[e, 0]), float(g[e, 1])
                fall_dir[e] = ("forward" if gy > 0 else "backward") if abs(gy) >= abs(gx) else ("right" if gx > 0 else "left")
            env.step(act)
            if i == int(fsm.t_startup / 0.01):
                y0 = (r.data.root_link_pos_w.torch[:, 1] - env.scene.env_origins[:, 1]).cpu()
        y1 = (r.data.root_link_pos_w.torch[:, 1] - env.scene.env_origins[:, 1]).cpu()
        alive = torch.isnan(fell_at)
        back = -(y1 - y0) * 1000
        dirs = {d: fall_dir.count(d) for d in ("forward", "backward", "left", "right")}
        rate = float(alive.float().mean())
        res = {"variant": a.variant, "mode": tag, "ankle_mode": a.ankle_mode, "interp": a.interp, "timing": a.timing, "pelvis": a.pelvis, "pelvis_start": fsm.pelvis_start, "step_mm": fsm.s, "envs": a.envs, "cycle_s": fsm.T, "seconds": a.seconds,
               "standing_rate": rate, "falls_by_direction": dirs,
               "fall_times_s": [round(float(x) - fsm.t_startup, 2) for x in fell_at[~alive]],
               "backward_mm_alive_mean": float(back[alive].mean()) if alive.any() else None,
               "backward_mm_alive_min_max": [float(back[alive].min()), float(back[alive].max())] if alive.any() else None,
               "per_env": {"backward_mm": [round(float(x), 1) for x in back], "alive": [bool(x) for x in alive],
                           "latency_ms": [int(x) for x in env.servo._lag.cpu()]},   # v18 toe-gait search
               "conditions": f"{a.envs} envs, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, v5 controller "
                             f"(ankle {a.ankle_mode}, interp {a.interp}, timing {a.timing}, pelvis {a.pelvis}"
                             f"{' %g mm' % fsm.pelvis_start if a.pelvis == 'constant' else ''}, step {fsm.s:g} mm, "
                             f"preview {a.preview_ms:g} ms, ILC gain {a.ilc_gain:g}, sag ff {a.sag_ff_deg:g} deg, "
                             f"pitch kd {a.pitch_kd:g} s, load window {a.load_deg[0]:g}-{a.load_deg[1]:g} deg, gait {a.gait}, "
                             f"feedback {a.meas}, k_enc {a.k_enc:g}/s, k_shank {a.k_shank:g}/s (limit {a.shank_limit:g} deg), "
                             f"toe-ankle encoder integrator {a.ankle_enc}, enc limit {a.enc_limit:g} deg, plan-gait clock ramp {a.slow_ramp:g} s, flat-stage clock ramp {a.flat_ramp}, start-up toe boost {a.toe_boost}, hip pelvis-pitch gain {a.hip_psi_k:g}, rate gain {a.hip_psi_kd:g} s (limit {a.hip_psi_lim:g} deg)), foot {os.environ.get('MOONWALK_FOOT', 'r1 snapshot')}, wheels: crr {a.wheel_crr}, bearing drag "
                             f"{a.wheel_drag} mN·m, rear free {a.rear_free}, tyre mu {a.wheel_mu}, floor mu {a.floor_mu}; " + ("nominal parameters" if a.no_random else
                             f"randomized: friction ±30 %, mass ±15 %, electronics ±50 %/±1 cm, latency {a.latency[0]:g}–{a.latency[1]:g} ms, "
                             f"Kp ×{a.kp_scale[0]:g}–{a.kp_scale[1]:g}, dead band ×{a.deadband_scale[0]:g}–{a.deadband_scale[1]:g}, "
                             f"ankle play {a.play_deg[0]:g}–{a.play_deg[1]:g}°, derating ×{a.derate[0]:g}–{a.derate[1]:g}, rolling resistance ±50 %"
                             if a.gait != "fsm" else
                             "randomized: friction ±30 %, mass ±15 %, electronics ±50 %/±1 cm, latency 0–15 ms, "
                             "backlash 0–1°, rolling resistance ±50 %"),
               "pass": rate >= 0.9 if not a.no_random else None, "sampled": sampled}
        (out / "result.json").write_text(json.dumps(res, indent=1))
        print("[robustness] " + json.dumps({k: v for k, v in res.items() if k != "sampled"}), flush=True)


if __name__ == "__main__":
    main()
