"""Run the rule-based moonwalk in the Isaac Lab env (no viewer by default) and log a full trace.

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV \
        ~/Desktop/IsaacLab/isaaclab.sh -p ~/Desktop/moonwalk/train/v1/tools/run_gait.py --variant wheel --seconds 60

Logged per control step (100 Hz): time, phase, support side, base pose, joint positions and targets, foot and
wheel body positions, clutch state; per physics step (1 kHz): servo torque, available torque, joint speed.
Writes runs/gait/<variant>_<stamp>/trace.npz and summary.txt (with the measurement conditions).
Sign convention: backward distance = -(Δy of the base) > 0 when the robot moves backward (toward -Y).
"""
import json
import math
import os
import time
from pathlib import Path

from _boot import VDIR, finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--seconds", type=float, default=60.0, help="gait duration after the 2 s start-up")
p.add_argument("--cycle", type=float, default=None, help="cycle time (s); default gait.yaml (4 s)")
p.add_argument("--gif", action="store_true", help="record a side-view animated GIF from a camera (headless)")
p.add_argument("--mp4", action="store_true", help="v18: side-view H.264 MP4 (train/CLAUDE.md rule 6; --video is taken by Isaac Lab)")
p.add_argument("--res", type=int, nargs=2, default=(1920, 1080), metavar=("W", "H"))
p.add_argument("--fps", type=int, default=50, help="--mp4 frame rate (a divisor of the 100 Hz control rate)")
p.add_argument("--realtime", action="store_true", help="pace the loop to wall-clock time (for watching with --viz kit)")
p.add_argument("--ankle-mode", default="flatloop", choices=["flatloop", "full", "hipknee", "planned", "shankloop"],
               help="v2 default flatloop; hipknee = v1 behaviour")
p.add_argument("--interp", default="pchip", choices=["pchip", "smooth", "linear"],
               help="v2 default pchip; smooth = v1 behaviour")
p.add_argument("--wheel-crr", type=float, default=None, help="v18: Coulomb wheel rolling resistance, TOTAL coefficient "
               "(rolling + axle, load from the wheel contact sensor); default: the v10-v17 viscous equivalent")
p.add_argument("--wheel-drag", type=float, nargs=2, default=None, metavar=("FRONT", "REAR"),
               help="v18: constant bearing drag per axle, mN·m (load independent)")
p.add_argument("--rear-free", action="store_true", help="v18: rear axles without one-way clutch (plain bearing)")
p.add_argument("--toe-mu", type=float, default=None, help="v18 sensitivity: toe pad friction (robot.yaml 0.75)")
p.add_argument("--floor-mu", type=float, default=None, help="v18 sensitivity: floor friction (robot.yaml 0.9; min combine)")
p.add_argument("--wheel-lock", action="store_true", help="v18 no-wheel test: axles locked both ways (wheels = fixed skids)")
p.add_argument("--wheel-mu", type=float, default=None, help="v18 no-wheel test: friction of the wheel shapes (e.g. 0.1 PTFE skid); default the tyre 0.4")
p.add_argument("--latency-ms", type=float, default=None, help="fix the servo latency (ms) instead of robot.yaml's random 5-10 ms per reset")
p.add_argument("--filt-s", type=float, default=0.0, help="low-pass time constant on the measured feedback (0 = off, v2 default)")
p.add_argument("--psi-filt-s", type=float, default=0.0, help="low-pass time constant on the pelvis pitch only")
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
p.add_argument("--v1-baseline", action="store_true", help="shorthand for --ankle-mode hipknee --interp smooth")
p.add_argument("--tag", default="")
p.add_argument("--k-enc", type=float, default=3.0, help="v18 shankloop: hip/knee encoder-error integrator gain (1/s)")
p.add_argument("--enc-limit", type=float, default=2.5, help="v18 shankloop: |Ie| limit of the hip/knee encoder integrator (deg)")
p.add_argument("--shank-limit", type=float, default=4.0, help="v18 shankloop: |S| limit (deg)")
p.add_argument("--ankle-enc", action="store_true", help="v18 shankloop: encoder-error integrator also on the toe / switch ankle")
p.add_argument("--export", default=None, help="v18: also write the real-robot hand-off files (v17 format) to this folder (shankloop only)")
p.add_argument("--shank-toe", type=float, default=0.0, help="v18 shankloop: shank-pitch loop also on the toe ankle, limit (deg); 0 = off")
p.add_argument("--k-shank", type=float, default=3.0, help="v18 shankloop: flat-foot shank-pitch integrator gain (1/s)")
p.add_argument("--gait", default="slow8", help="v18: plan name in plan/ (lib/slow_gait.py, 8 s static gait); 'fsm' = the v17 GaitFSM")
p.add_argument("--meas", default="encoder", choices=["encoder", "joint"],
               help="v18: joint feedback for the controller: the servo encoder (real robot; misses the after-encoder play) or the true joint angle")
p.add_argument("--ankle-play", type=float, default=None, help="v18 toe-gait search: ankle after-encoder play, full width (deg); servo_measured 2.0")
p.add_argument("--ankle-band", type=float, default=None, help="v18 toe-gait search: ankle stop-short half width (deg), both ankles; servo_measured L 1.5 / R 0.7")
p.add_argument("--slow-ramp", type=float, default=0.0, help="v18 toe-gait search: plan gait (SlowGait) cycle-clock ease-in (s); --ramp-s only acts on the fsm gait. Use 2 x half cycle (8 s) to keep the half grid; 0 = off")
p.add_argument("--hip-psi-k", type=float, default=0.0, help="v18 toe-gait search: shankloop, both hip targets += k * pelvis pitch (rad/rad), limit --hip-psi-lim; 0 = off")
p.add_argument("--hip-psi-lim", type=float, default=2.0)
p.add_argument("--flat-ramp", type=float, nargs=3, default=None, metavar=("V0", "N", "R0"), help="v18 optimisation: plan-gait clock rate V0 (eased in over R0 s), raised to 1 only inside the flat stages over N of them; replaces --slow-ramp")
p.add_argument("--toe-boost", type=float, nargs="+", default=None, metavar="DEG FADE_TC [H0]", help="v18: extra support toe angle at start-up, fading to 0 at cycle time FADE_TC s; with H0 constant per half from half H0")
p.add_argument("--hip-psi-kd", type=float, default=0.0, help="v18 optimisation: hip pelvis-pitch feedback + kd * pitch rate (s); 0 = off")
p.add_argument("--flat-meas", type=float, default=0.0, help="v18 toe-gait search: shankloop flat ankle uses this share (0-1) of the measured hip-knee instead of the planned one")
p.add_argument("--toe-press", type=float, default=0.0, help="v18 toe-gait search: support ankle in constant-current (torque) mode while its plan is on the toe: this torque (N·m) toward plantarflexion, ramped in over --press-ramp deg below the toe angle; 0 = off")
p.add_argument("--press-lim", type=float, default=0.0, help="toe press only while the ankle encoder is less than this many deg plantarflexed past its position target (else the servo PD holds); 0 = no limit (pure torque, runs away)")
p.add_argument("--press-ramp", type=float, nargs=2, default=(8.0, 10.5), metavar=("ON", "FULL"), help="plan plantarflexion (deg) where the press starts / is full")
p.add_argument("--ramp-s", type=float, default=1.0, help="cycle-clock ease-in after the start-up (s); 0 = clock starts at full speed")
a = finish_args(p)
if a.ankle_play is not None:
    os.environ["MOONWALK_ANKLE_PLAY_DEG"] = str(a.ankle_play)
if a.ankle_band is not None:
    os.environ["MOONWALK_ANKLE_BAND_HALF_DEG"] = str(a.ankle_band)
if a.v1_baseline:
    a.ankle_mode, a.interp = "hipknee", "smooth"

from isaaclab.app import launch_simulation  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from lib.env import MoonwalkEnv  # noqa: E402
from lib.controller import MoonwalkController  # noqa: E402
from lib.env_cfg import ACTIVE_JOINTS, MoonwalkEnvCfg  # noqa: E402
from lib.controller import pelvis_pitch  # noqa: E402
from lib.gait_fsm import GaitFSM  # noqa: E402
from lib.timing import preset  # noqa: E402
from lib.stepping import resolve  # noqa: E402
from lib.snapshot import gait as load_gait, robot as load_robot  # noqa: E402

D = math.pi / 180


def quat_pitch(q):
    qx, qy, qz, qw = q
    return 2 * math.atan2(qx, qw)


def export_handoff(dst: Path, fsm, ctrl, robot, log, meta, run_dir):
    """v18 hand-off (user 2026-12-25: same file format as v17 so the robot-side tools run unchanged). Rule-based
    controller only: actor.npz holds zero weights of the v17 shapes and the residual gate never opens."""
    assert a.ankle_mode == "shankloop", "--export is for the v18 shankloop controller"
    dst.mkdir(parents=True, exist_ok=True)
    n = len(log["x_q"])
    K = max(n, int(round(fsm.t_startup / 0.01)) + 2 * int(round(fsm.T / 0.01))) + int(round(fsm.T / 0.01))
    hk, phi, th, tc, ph, sup, st = [], [], [], [], [], [], []
    for k in range(K):
        ref, info = fsm.reference(k * 0.01)
        ik = fsm.ik(ref)
        hk.append([ik["L"][0], ik["L"][1], ik["R"][0], ik["R"][1]])
        phi.append([ref["L"][2], ref["R"][2]])
        th.append([info["theta_L"], info["theta_R"]])
        c = info["tc"] if info["tc"] is not None else 0.0
        tc.append(c)
        ph.append(0.0 if info["startup"] else (c % fsm.T) / fsm.T)
        sup.append(0 if info["support"] == "L" else 1)
        st.append(bool(info["startup"]))
    np.savez_compressed(dst / "ref_table.npz", hk_plan=np.array(hk), phi=np.array(phi), theta=np.array(th),
                        tc=np.array(tc), phase=np.array(ph), support=np.array(sup), startup=np.array(st),
                        clock_speed=np.ones(K))
    tgt = np.array(log["x_tgt"])
    base_y = np.array(log["base"])[:, 1]
    zeros = lambda *s_: np.zeros(s_, dtype=np.float32)
    np.savez(dst / "actor.npz", obs_mean=zeros(35), obs_std=np.ones(35, dtype=np.float32),
             W0=zeros(256, 35), b0=zeros(256), W1=zeros(128, 256), b1=zeros(128), W2=zeros(64, 128), b2=zeros(64),
             W3=zeros(6, 64), b3=zeros(6))
    np.savez_compressed(dst / "reference_log.npz", tick=np.arange(n), q=np.array(log["x_q"]),
                        qd=np.array(log["x_qd"]), grav=np.array(log["x_grav"]), angvel=np.array(log["x_angvel"]),
                        pitch=np.array(log["x_pitch"]), base=tgt, targets=tgt, act=np.zeros((n, 6)),
                        act_raw=np.zeros((n, 6)), gate=np.zeros(n), root_z=np.array(log["x_root_z"]),
                        backward_mm=-(base_y - base_y[0]) * 1000.0, fallen=np.array(log["fallen"]))
    jr = robot["joints"]
    lo = [math.radians(jr[j.split("_", 1)[1]]["range"][0]) for j in ACTIVE_JOINTS]
    hi = [math.radians(jr[j.split("_", 1)[1]]["range"][1]) for j in ACTIVE_JOINTS]
    params = {
        "source": {"train_version": "v18", "cad_version": "v7 (r1), measured mass 414.9 g (snapshot override)",
                   "controller": "rule-based shankloop (lib/controller.py), no policy", "plan": a.gait,
                   "run": run_dir.name, "exported": time.strftime("%Y-%m-%d %H:%M"),
                   "tool": "train/v18/tools/run_gait.py --export", "sim_conditions": meta["conditions"]},
        "joint_order": ACTIVE_JOINTS,
        "dt": 0.01, "t_startup": fsm.t_startup, "cycle_s": fsm.T, "table_ticks": K,
        "k_periodic": int(round(fsm.t_startup / 0.01)) + int(round(fsm.T / 0.01)),
        "preview_ticks": 0, "gate_s": [1.0e9, 1.0e9 + 1.0], "action_scale_rad": [0.0] * 6,
        "q_lo_rad": lo, "q_hi_rad": hi, "q_stand_rad": tgt[0].tolist(),
        "mode": "shankloop", "flat_ground": True, "ki": 0.0, "psi_w": 0.0,
        "flat_on_rad": ctrl.on, "flat_off_rad": ctrl.off, "i_limit_rad": ctrl.ilim,
        "sag_ff_rad": ctrl.sag_ff, "load_on_rad": ctrl.lon, "load_full_rad": ctrl.lfull,
        "k_enc": ctrl.k_enc, "enc_limit_rad": ctrl.enc_lim, "k_shank": ctrl.k_shank, "shank_limit_rad": ctrl.shank_lim,
        "ankle_enc": bool(ctrl.ankle_enc),
        "feedback": "q = servo ENCODER positions (rad, cad/v7 joint signs); pelvis_pitch = IMU pitch about +X, nose up > 0",
        "obs_layout": [["sin_phase", 1], ["cos_phase", 1], ["startup_progress", 1], ["q", 6], ["0.1*qd", 6],
                       ["base", 6], ["act_prev_clipped", 6], ["projected_gravity_body", 3],
                       ["angvel_body", 3], ["S_over_3deg", 2]],
        "normalizer": "(obs - obs_mean) / (obs_std + 0.01)", "activation": "elu", "action_clip": 1.0,
        "steps_logged": n, "fell": bool(meta["fell"]), "backward_mm_end": float(-(base_y[-1] - base_y[0]) * 1000.0),
    }
    (dst / "params.json").write_text(json.dumps(params, indent=1))
    t = np.arange(n) * 0.01
    hdr = "t_s," + ",".join(f"{j}_deg" for j in ACTIVE_JOINTS)
    np.savetxt(dst / "targets_100hz.csv", np.c_[t, tgt / D], delimiter=",", header=hdr, comments="", fmt="%.4f")
    print(f"[run_gait] hand-off export: {n} steps, table {K} ticks -> {dst}", flush=True)


def main():
    robot, gait = load_robot(), load_gait()
    cfg = MoonwalkEnvCfg()
    cfg.variant = a.variant
    cfg.episode_length_s = a.seconds + 10
    if a.latency_ms is not None:
        cfg.latency_ms = (a.latency_ms, a.latency_ms)
    cfg.wheel_crr = a.wheel_crr
    cfg.wheel_lock = a.wheel_lock
    cfg.wheel_drag_nm = tuple(x / 1000 for x in a.wheel_drag) if a.wheel_drag else None
    cfg.rear_free = a.rear_free
    cfg.floor_mu = a.floor_mu
    stamp = time.strftime("%Y%m%d-%H%M%S")
    out = VDIR / "runs" / "gait" / f"{a.variant}_{stamp}{'_' + a.tag if a.tag else ''}"
    out.mkdir(parents=True, exist_ok=True)
    if a.gait != "fsm":
        from lib.slow_gait import SlowGait
        fsm = SlowGait(robot, gait, a.gait)
        fsm.ramp = a.slow_ramp
        fsm.flat_ramp = tuple(a.flat_ramp) if a.flat_ramp else None
        fsm.toe_boost = tuple(a.toe_boost) if a.toe_boost else None
        a.timing, a.pelvis, a.step_mm = a.gait, "plan", fsm.s
    tim, lead, plan_t, p0 = ({}, 0.0, None, None) if a.gait != "fsm" else resolve(a.timing, a.step_mm, a.cycle or gait["cycle_time"]) if not a.v1_baseline \
        else ({}, 0.0, None, None)
    fsm = fsm if a.gait != "fsm" else GaitFSM(robot, gait, a.variant, a.cycle, interp=a.interp, timing=tim, slide_lead_s=lead,
                  pelvis_start=(a.pelvis_start if a.pelvis_start is not None else p0)
                  if (a.pelvis == "constant" and not a.v1_baseline) else None,
                  step_mm=a.step_mm if not a.v1_baseline else None, plan_timing=plan_t, ramp_s=a.ramp_s)
    if a.mp4:
        a.gif = True                                               # same camera and capture path, other encoder
        cfg.side_camera_res = tuple(a.res)
    cfg.side_camera = a.gif
    cfg.finalize()
    # the whole env cfg goes to the launcher so it sees the camera sensor and starts the renderer
    with launch_simulation(cfg, a):
        env = MoonwalkEnv(cfg)
        base_env = env
        env.reset()
        if a.toe_mu is not None:
            print("toe pad friction set (link, shape):", env.set_toe_friction(a.toe_mu), flush=True)
        if a.wheel_mu is not None:
            print("wheel-shape friction set (link, static mu read back, shapes):", env.set_wheel_friction(a.wheel_mu), flush=True)
        # live window: look at the robot from its right side (forward = right of the screen)
        if hasattr(env.sim, "set_camera_view"):
            o = env.scene.env_origins[0].tolist()
            env.sim.set_camera_view([o[0] + 0.7, o[1] - 0.2, 0.25], [o[0], o[1] - 0.2, 0.12])
        frames, wall0 = [], time.time()
        writer, n_video = None, 0
        r = base_env.robot
        bi = {n: i for i, n in enumerate(r.body_names)}
        servo = base_env.servo
        servo.log, servo.log_tau, servo.log_vel, servo.log_avail = True, [], [], []
        jn = r.joint_names
        log = {k: [] for k in ("t", "base", "pitch", "q", "q_tgt", "feet", "wheels", "support", "phase", "fallen",
                               "locked", "com", "foot_quat", "f_feet", "f_wheels", "theta_A", "theta_B",
                               "tc", "theta_L", "theta_R", "I_flat", "w_flat", "root_quat", "J_toe", "q_plan", "q_ik")}
        fs_ids = [base_env.feet.find_sensors(f"{s}_foot")[0][0] for s in ("L", "R")]
        axles = [k for k in ("wheel", "rear_wheel") if f"L_{k}" in bi]           # v10: front + rear axle
        ws_ids = [[base_env.wheels.find_sensors(f"{s}_{k}")[0][0] for k in axles] for s in ("L", "R")] \
            if base_env.wheels else []
        n = int((fsm.t_startup + a.seconds) / 0.01)
        ctrl = MoonwalkController(fsm, 1, base_env.device, ankle_mode=a.ankle_mode, toe_loop=a.toe_loop,
                                 filt_s=0.0 if a.v1_baseline else a.filt_s,
                                 psi_filt_s=0.0 if a.v1_baseline else a.psi_filt_s,
                                 preview_s=0.0 if a.v1_baseline else a.preview_ms / 1000.0,
                                 ilc_gain=0.0 if a.v1_baseline else a.ilc_gain,
                                 sag_ff_deg=0.0 if a.v1_baseline else a.sag_ff_deg,
                                 pitch_kd=0.0 if a.v1_baseline else a.pitch_kd,
                                 load_on_deg=a.load_deg[0], load_full_deg=a.load_deg[1],
                                 k_enc=a.k_enc, enc_limit_deg=a.enc_limit, k_shank=a.k_shank, shank_limit_deg=a.shank_limit, ankle_enc=a.ankle_enc, shank_toe=a.shank_toe > 0, toe_limit_deg=a.shank_toe or 1.5, flat_meas=a.flat_meas, hip_psi_k=a.hip_psi_k, hip_psi_lim_deg=a.hip_psi_lim, hip_psi_kd=a.hip_psi_kd)
        ctrl_ids = torch.tensor([jn.index(j) for j in ACTIVE_JOINTS], device=base_env.device)
        enc_order = torch.tensor([servo.joint_names.index(j) for j in ACTIVE_JOINTS], device=base_env.device)
        t_fall = None
        for i in range(n):
            t = i * 0.01
            qa_t = servo.encoder_pos[:, enc_order] if (a.meas == "encoder" and servo.calls > 0) else r.data.joint_pos.torch[:, ctrl_ids]
            quat = r.data.root_link_quat_w.torch
            act, info = ctrl.step(t, qa_t, quat)
            if a.toe_press:
                sv = servo
                if getattr(sv, "ff_mask", None) is None:
                    sv.ff_mask = torch.zeros(1, len(sv.joint_names), dtype=torch.bool, device=base_env.device)
                    sv.ff_tau = torch.zeros(1, len(sv.joint_names), device=base_env.device)
                for s_ in ("L", "R"):
                    j_ = sv.joint_names.index(f"{s_}_ankle_pitch")
                    th_ = float(info[f"theta_{s_}"]) / D
                    wp = min(1.0, max(0.0, (th_ - a.press_ramp[0]) / (a.press_ramp[1] - a.press_ramp[0])))
                    on_ = wp > 0 and t >= fsm.t_startup
                    if on_ and a.press_lim > 0:                   # guard: past target - lim -> back to angle mode
                        on_ = float(qa_t[0, ACTIVE_JOINTS.index(f"{s_}_ankle_pitch")] - act[0, ACTIVE_JOINTS.index(f"{s_}_ankle_pitch")]) / D > -a.press_lim
                    sv.ff_mask[0, j_] = on_
                    sv.ff_tau[0, j_] = -a.toe_press * wp          # ankle negative = plantarflexion (toe down)
            qm = {j: float(qa_t[0, k]) for k, j in enumerate(ACTIVE_JOINTS)}
            pp = float(pelvis_pitch(quat)[0])
            if a.export:                                       # state the controller saw (before env.step)
                pre = (r.data.joint_vel.torch[0, ctrl_ids].tolist(), r.data.projected_gravity_b.torch[0].tolist(),
                       r.data.root_link_ang_vel_b.torch[0].tolist())
            tgt = {j: float(act[0, k]) for k, j in enumerate(ACTIVE_JOINTS)}
            _, _, term, _, _ = env.step(act)
            if a.gif:                                           # camera follows the robot fore-aft
                b = r.data.root_link_pos_w.torch[0]
                eye = torch.tensor([[float(b[0]) + 0.62, float(b[1]), 0.13]], device=base_env.device)
                tgt_ = torch.tensor([[float(b[0]), float(b[1]), 0.115]], device=base_env.device)
                env.scene["camera"].set_world_poses_from_view(eye, tgt_)
            if a.gif and i % (round(1 / (0.01 * a.fps)) if a.mp4 else 5) == 0:   # GIF: 20 frames per simulated second
                rgb = env.scene["camera"].data.output["rgb"][0]
                img = rgb.torch[..., :3].cpu().numpy() if hasattr(rgb, "torch") else rgb[..., :3].cpu().numpy()
                if a.mp4:                                      # streamed to the bundled imageio-ffmpeg encoder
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
            if a.realtime:
                lag = (i + 1) * 0.01 - (time.time() - wall0)
                if lag > 0:
                    time.sleep(lag)
            base = (r.data.root_link_pos_w.torch[0] - base_env.scene.env_origins[0]).tolist()
            log["t"].append(t)
            log["base"].append(base)
            log["pitch"].append(pp)
            log["q"].append([qm[j] for j in ACTIVE_JOINTS])
            log["q_tgt"].append([tgt[j] for j in ACTIVE_JOINTS])
            log["feet"].append([r.data.body_link_pos_w.torch[0, bi[f"{s}_foot"]].tolist() for s in ("L", "R")])
            if a.variant == "wheel":
                log["wheels"].append([[r.data.body_link_pos_w.torch[0, bi[f"{s}_{k}"]].tolist() for k in axles]
                                      for s in ("L", "R")])
                log["locked"].append(base_env.clutch.locked[0].tolist())
            log["com"].append((base_env.com_w()[0] + base_env.scene.env_origins[0]).tolist())   # world frame, like the feet
            log["foot_quat"].append([r.data.body_link_quat_w.torch[0, bi[f"{s}_foot"]].tolist() for s in ("L", "R")])
            fn = base_env.feet.data.net_normal_forces_w.torch[0]
            log["f_feet"].append([float(fn[k].norm()) for k in fs_ids])
            if ws_ids:
                wn = base_env.wheels.data.net_normal_forces_w.torch[0]
                log["f_wheels"].append([sum(float(wn[k].norm()) for k in ids) for ids in ws_ids])
            log["theta_A"].append(info["theta_A"])
            log["theta_B"].append(info["theta_B"])
            log["tc"].append(np.nan if info["tc"] is None else info["tc"])
            log["theta_L"].append(info["theta_L"])
            log["theta_R"].append(info["theta_R"])
            log["I_flat"].append([float(info["I"][s][0]) if s in info["I"] else 0.0 for s in ("L", "R")])
            log["w_flat"].append([info["w"].get(s, 0.0) for s in ("L", "R")])
            log["J_toe"].append([float(info["J"][s][0]) if s in info.get("J", {}) else 0.0 for s in ("L", "R")])
            log["root_quat"].append(r.data.root_link_quat_w.torch[0].tolist())
            log["q_plan"].append(info["tgt_plan"][0].tolist())
            log["q_ik"].append(info["tgt_ik"][0].tolist() if "tgt_ik" in info else [float("nan")] * 6)
            log["support"].append(info["support"])
            log["phase"].append(info["phase"] if not info["startup"] else "startup")
            log["fallen"].append(bool(term[0]))
            if a.export:
                log.setdefault("x_q", []).append(qa_t[0].tolist())
                log.setdefault("x_qd", []).append(pre[0])
                log.setdefault("x_grav", []).append(pre[1])
                log.setdefault("x_angvel", []).append(pre[2])
                log.setdefault("x_pitch", []).append(pp)                # psi the controller used (quat is a live view)
                log.setdefault("x_tgt", []).append(act[0].tolist())
                log.setdefault("x_root_z", []).append(base[2])
            if bool(term[0]) and t_fall is None:
                t_fall = t
                break
        tau = torch.stack(servo.log_tau)[:, 0].cpu().numpy()
        vel = torch.stack(servo.log_vel)[:, 0].cpu().numpy()
        avail = torch.stack(servo.log_avail)[:, 0].cpu().numpy()
        order = [servo.joint_names.index(j) for j in ACTIVE_JOINTS]
        np.savez_compressed(out / "trace.npz", t=np.array(log["t"]), base=np.array(log["base"]),
                            pitch=np.array(log["pitch"]), q=np.array(log["q"]), q_tgt=np.array(log["q_tgt"]),
                            feet=np.array(log["feet"]), wheels=np.array(log["wheels"]) if log["wheels"] else np.zeros(0),
                            locked=np.array(log["locked"]) if log["locked"] else np.zeros(0),
                            support=np.array(log["support"]), phase=np.array(log["phase"]),
                            com=np.array(log["com"]), foot_quat=np.array(log["foot_quat"]),
                            f_feet=np.array(log["f_feet"]),
                            f_wheels=np.array(log["f_wheels"]) if log["f_wheels"] else np.zeros(0),
                            theta_A=np.array(log["theta_A"]), theta_B=np.array(log["theta_B"]),
                            tc=np.array(log["tc"]), theta_L=np.array(log["theta_L"]), theta_R=np.array(log["theta_R"]),
                            I_flat=np.array(log["I_flat"]), w_flat=np.array(log["w_flat"]), J_toe=np.array(log["J_toe"]),
                            root_quat=np.array(log["root_quat"]), q_plan=np.array(log["q_plan"]), q_ik=np.array(log["q_ik"]),
                            tau=tau[:, order], vel=vel[:, order], avail=avail[:, order],
                            kf_names=np.array([k.name for k in fsm.half]), kf_t=np.array([k.t / (fsm.T / 2) for k in fsm.half]),
                            slide_lead=fsm.slide_lead,
                            t_startup=fsm.t_startup, cycle=fsm.T, step=fsm.s,
                            origin=base_env.scene.env_origins[0].cpu().numpy())
        base = np.array(log["base"])
        t_arr = np.array(log["t"])
        gi = t_arr >= fsm.t_startup
        back = -(base[-1, 1] - base[gi][0, 1]) * 1000 if gi.any() else 0.0
        dur = t_arr[-1] - fsm.t_startup
        meta = {"variant": a.variant, "timing": a.timing if not a.v1_baseline else "v2", "pelvis": a.pelvis if a.gait != "fsm" else ("keyframes" if (a.v1_baseline or a.pelvis == "keyframes") else f"constant {fsm.pelvis_start:g}"), "gait": a.gait, "meas": a.meas, "step_mm": fsm.s, "ankle_mode": a.ankle_mode, "interp": a.interp, "cycle_s": fsm.T, "step_mm": fsm.s, "gait_seconds_requested": a.seconds,
                "survived_s": float(dur if t_fall is None else t_fall - fsm.t_startup),
                "fell": t_fall is not None, "backward_distance_mm": float(back),
                "conditions": f"1 env, no harness, no viewer, Isaac Sim PhysX dt 1 ms, control 100 Hz, v5 controller (ankle {a.ankle_mode}, interp {a.interp}, feedback filter {a.filt_s if not a.v1_baseline else 0} s, pelvis-pitch filter {a.psi_filt_s if not a.v1_baseline else 0} s, toe loop {a.toe_loop}), timing {a.timing if not a.v1_baseline else 'v2'}, pelvis {a.pelvis + (' %g mm' % fsm.pelvis_start if a.pelvis == 'constant' else '') if not a.v1_baseline else 'keyframes'}, gait {a.gait}, joint feedback {a.meas}, step {fsm.s:g} mm, preview {a.preview_ms:g} ms, ILC gain {a.ilc_gain:g}, sag ff {a.sag_ff_deg:g} deg, k_enc {a.k_enc:g}/s (limit {a.enc_limit:g} deg), k_shank {a.k_shank:g}/s (limit {a.shank_limit:g} deg), toe-ankle encoder integrator {a.ankle_enc}, toe shank loop {a.shank_toe:g} deg, pitch kd {a.pitch_kd:g} s, load window {a.load_deg[0]:g}-{a.load_deg[1]:g} deg, clock ramp {a.ramp_s:g} s (fsm gait only), plan-gait clock ramp {a.slow_ramp:g} s, flat-stage clock ramp {a.flat_ramp}, start-up toe boost {a.toe_boost}, servo latency {'%g ms fixed' % a.latency_ms if a.latency_ms is not None else 'robot.yaml / servo_measured range, random per reset'}, servo model {a.servo_model}, wheel rolling resistance {'Coulomb crr %g (total)' % a.wheel_crr if a.wheel_crr is not None else 'viscous equivalent (0.02 + axle at 40 mm/s)'}, bearing drag {'front %g / rear %g mN·m per axle' % tuple(a.wheel_drag) if a.wheel_drag else 'none'}, wheels {'LOCKED both ways (no-wheel test)' if a.wheel_lock else ('one-way clutch front only, rear plain bearing' if a.rear_free else 'one-way clutch')}, wheel-shape friction {a.wheel_mu if a.wheel_mu is not None else 'robot.yaml tyre'}, toe pad friction {a.toe_mu if a.toe_mu is not None else 'robot.yaml'}, floor friction {a.floor_mu if a.floor_mu is not None else 'robot.yaml'}, ankle play {a.ankle_play if a.ankle_play is not None else 'servo_measured'} deg, ankle dead band half {a.ankle_band if a.ankle_band is not None else 'servo_measured'} deg, foot {os.environ.get('MOONWALK_FOOT', 'r1 snapshot')}, flat-ankle measured hip-knee share {a.flat_meas:g}, hip pelvis-pitch gain {a.hip_psi_k:g}, rate gain {a.hip_psi_kd:g} s (limit {a.hip_psi_lim:g} deg), toe press {a.toe_press:g} N·m (guard {a.press_lim:g} deg, ramp {a.press_ramp[0]:g}-{a.press_ramp[1]:g} deg) "
                              "(0.088° quantisation), "
                              "zoned friction materials from robot.yaml, no randomization, rule-based controller v5"}
        (out / "summary.json").write_text(json.dumps(meta, indent=1))
        if a.export:
            export_handoff(Path(a.export), fsm, ctrl, robot, log, meta, out)
        print(f"[run_gait] {json.dumps(meta)}\n[run_gait] trace -> {out}", flush=True)
        if writer is not None:
            writer.close()
            print(f"[run_gait] MP4 ({n_video} frames, {a.res[0]}x{a.res[1]}, {a.fps} fps, real time) -> "
                  f"{out / f'walk_{a.variant}.mp4'}", flush=True)
        if a.gif and frames:
            from PIL import Image
            imgs = [Image.fromarray(f.astype("uint8")) for f in frames]
            gif = out / f"walk_{a.variant}.gif"
            imgs[0].save(gif, save_all=True, append_images=imgs[1:], duration=50, loop=0, optimize=True)
            print(f"[run_gait] GIF ({len(imgs)} frames, real time) -> {gif}", flush=True)
        env.close()


if __name__ == "__main__":
    main()
