"""v21: optimise the slow-gait controller (lib/gait_ctrl.py) by CEM on a family of fitted robots (Isaac Sim PhysX, 1 kHz,
50 Hz host loop with measurement delay and random Wi-Fi gaps, robot on the floor, no harness, no guard).

    ./run.sh tools/opt_gait.py --T 8 --cands 64 --robots 16 --gens 10 --out runs/opt/<name> [--init best.json] [--eval]
Each candidate walks --cycles full cycles from the ready pose on the same robots. --eval: only the --init controller (and the
zero-offset plan), on --robots fresh robots. Measures are the robot's own signals (brief §7.3).
"""
import json
import time
from pathlib import Path

from _boot import finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--T", type=float, default=8.0, help="seconds per stage")
p.add_argument("--T-stages", default=None, help="six comma-separated stage times instead of --T")
p.add_argument("--cands", type=int, default=64)
p.add_argument("--robots", type=int, default=16)
p.add_argument("--gens", type=int, default=10)
p.add_argument("--cycles", type=int, default=1)
p.add_argument("--init", default=None)
p.add_argument("--sd", type=float, default=1.0, help="scale of the initial spread")
p.add_argument("--seed", type=int, default=0)
p.add_argument("--eval", action="store_true")
p.add_argument("--jit", type=float, default=1.0, help="scale of the robot-family jitter")
p.add_argument("--push", type=float, default=0.0, help="random fore-aft pelvis velocity kicks up to this (m/s), one per ~3 s")
p.add_argument("--strict", action="store_true", help="cost aimed at the §7.3 gaps: sway above 1.5 deg, pre-check, smoothness")
p.add_argument("--learn", type=float, default=0.0, help="--eval only: cycle-to-cycle learning gain; the second column is then the "
               "same controller without learning, on the same robots")
p.add_argument("--wback", default=None, help="--eval only: comma-separated w_back values, the same controller with each, on the same robots")
p.add_argument("--lead", type=float, default=0.3, help="s, lean error is taken this much later than the ankle offset it corrects")
p.add_argument("--imu", choices=["true", "acc", "comp"], default="true",
               help="lean the controller sees: true pitch; acc = accelerometer angle incl. linear acceleration, 0.1 s low-pass "
                    "(the robot's lean_deg); comp = complementary filter of gyro and accelerometer (handoff/slow_ctrl.py LeanFilter)")
p.add_argument("--fits", default="runs/fit/up_nom,runs/fit/all_nom")
p.add_argument("--out", required=True)
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

from lib.batch_replay import D, BatchReplay, make_cfg, side_tilt  # noqa: E402
from lib.controller import pelvis_pitch  # noqa: E402
from lib.gait_ctrl import EXTRA, NAMES, STAGES, GaitCtrl  # noqa: E402

FIT = ["lean_zero", "off_L", "off_R", "play_L", "play_R", "h_L", "h_R", "kp_ankle", "kp_leg", "batt_y", "crr", "off_kL", "off_kR", "roll_zero"]
JIT = np.array([0.3, 0.3, 0.3, 0.3, 0.3, 0.15, 0.15, 1.0, 0.8, 5.0, 0.03, 0.5, 0.5, 0.2])
LO = np.array([-3.5, -3, -3, 0, 0, 0.1, 0.1, 3, 3, -40, 0.005, -5, -5, -3])
HI = np.array([1.5, 4, 4, 4, 4, 2, 2, 14, 12, 45, 0.25, 5, 5, 1])
SD0 = np.array([4.0] * 18 + [0.8] * 12 + [0.3, 0.05, 0.3, 0.8] + [0.4] + [0.7] * 4 + [0.4])
PLO = np.array([-25.0] * 18 + [-4.0] * 12 + [0.0, 0.0, 0.0, -5.0] + [v[1] for v in EXTRA.values()])
PHI = np.array([25.0] * 18 + [4.0] * 12 + [2.0, 0.3, 2.0, 2.0] + [v[2] for v in EXTRA.values()])
MU0 = np.array([0.0] * 30 + [0.4, 0.05, 0.2, -1.5] + [v[0] for v in EXTRA.values()])


def robots(rng, n):
    """Fitted sets: a random elite (best 8 of the last 3 generations of each fit) + jitter."""
    pool = []
    for f in a.fits.split(","):
        for g in sorted(Path(f).glob("gen*.npz"), key=lambda q: int(q.stem[3:]))[-3:]:
            d = np.load(g)
            e = d["X"][np.argsort(d["J"])[:8]]
            pool += list(np.pad(e, ((0, 0), (0, len(FIT) - e.shape[1]))))
    X = np.clip(np.array(pool)[rng.integers(len(pool), size=n)] + a.jit * JIT * rng.standard_normal((n, len(FIT))), LO, HI)
    out = []
    for x in X:
        v = dict(zip(FIT, map(float, x)))
        out.append({"lat_ms": int(rng.integers(8, 16)), "kd": 0.12, "armature": 0.001, "crr": v["crr"], "batt_y": v["batt_y"],
                    "lean_zero": v["lean_zero"], "off_L": v["off_L"], "off_R": v["off_R"], "off_kL": v["off_kL"], "off_kR": v["off_kR"],
                    "kp": {"hip_pitch": v["kp_leg"], "knee_pitch": v["kp_leg"], "ankle_pitch": v["kp_ankle"]},
                    "h_deg": {"hip_pitch": 0.5, "L_knee_pitch": 1.2, "R_knee_pitch": 0.7, "L_ankle_pitch": v["h_L"], "R_ankle_pitch": v["h_R"]},
                    "play_deg": {"L_ankle_pitch": v["play_L"], "R_ankle_pitch": v["play_R"]}})
    return out


def rollout(B, params, rob, T_stage, cycles, rng, trace=False):
    """params (C, P), rob list of R -> measures (C, R, n_stages). Environments: candidate-major."""
    env, dev = B.env, B.env.device
    C, R = len(params), len(rob)
    N = C * R
    ctl = GaitCtrl(np.repeat(params, R, 0), T_stage, dev, lead=a.lead,
                   learn=np.repeat([a.learn, 0.0], R) if a.learn > 0 and a.eval else None)
    z = torch.zeros(N, device=dev)
    h, k, phi = ctl.plan(0, 0.0)
    q0 = torch.stack([h[:, 0], k[:, 0], phi[0] - h[:, 0] + k[:, 0], h[:, 1], k[:, 1], phi[1] - h[:, 1] + k[:, 1]], 1).cpu().numpy()
    # one pseudo-stage per environment set: reuse BatchReplay.start with per-env start poses
    B.stages = [{"lean0": 0.0, "meas0": q0[i], "fp": np.array([[-18.0, 0.0]])} for i in range(N)]
    B.n_sets = 1
    g = [dict(rob[i % R]) for i in range(N)]
    B.start_each(g)
    lz = B.lean_zero
    dt, sub = 0.02, 2
    S = 6 * cycles
    Tt = ctl.duration() * cycles
    lag_lean, lag_rate, lag_enc = None, None, None
    shp = (S, N)
    mn, mx = torch.full(shp, 1e3, device=dev), torch.full(shp, -1e3, device=dev)
    roll0, roll_mx = None, torch.zeros(shp, device=dev)
    st0, dev_max = torch.zeros(shp, device=dev), torch.zeros(shp, device=dev)
    fell_at = torch.full((N,), float(S), device=dev)
    jerk, cnt = torch.zeros(shp, device=dev), torch.zeros(S, device=dev)
    tau2, tmax = torch.zeros(N, 6, device=dev), torch.zeros(N, device=dev)
    gap = torch.zeros(N, dtype=torch.long, device=dev)
    gen = torch.Generator(device=dev).manual_seed(int(rng.integers(1 << 31)))
    cmd = torch.tensor(q0, dtype=torch.float32, device=dev)
    settle = 150
    steps = int(round(Tt / dt))
    TR = []
    y0 = None
    vprev = None
    vimu, est = None, None
    for i in range(-settle, steps):
        d = env.robot.data
        lean = -pelvis_pitch(d.root_link_quat_w.torch) / D + lz
        rate = -d.root_ang_vel_b.torch[:, 0] / D
        enc = (env.servo.encoder_pos[:, B.order] + B.off) / D
        if a.imu != "true":
            vi = d.root_lin_vel_w.torch[:, 1] + 0.045 * rate * D          # IMU ~45 mm above the hip axes; forward lean rate > 0
            ay = torch.zeros_like(vi) if vimu is None else (vi - vimu) / dt
            vimu = vi.clone()
            la = lean - torch.atan(ay / 9.81) / D + 0.1 * torch.randn(N, generator=gen, device=dev)
            if est is None:
                est = la.clone()
            elif a.imu == "acc":
                est = est + (la - est) * min(1.0, dt / 0.1)
            else:
                est = est + rate * dt
                est = est + (la - est) * dt / 1.0
            seen = est
        else:
            seen = lean
        if lag_lean is None:
            lag_lean, lag_rate, lag_enc = seen, rate, enc
        t = max(i, 0) * dt
        new, kk, s = ctl.command(t, lag_enc, lag_lean + 0.05 * torch.randn(N, generator=gen, device=dev), lag_rate, active=i > -settle + 25)
        # Wi-Fi gaps: 0.5 % of the loops start a hold of 2-5 loops (40-100 ms)
        st = (gap == 0) & (torch.rand(N, generator=gen, device=dev) < 0.005)
        gap = torch.where(st, torch.randint(2, 6, (N,), generator=gen, device=dev), (gap - 1).clamp(min=0))
        cmd = torch.where((gap > 0)[:, None], cmd, new)
        lag_lean, lag_rate, lag_enc = seen, rate, enc
        if i == 0:
            y0 = d.root_link_pos_w.torch[:, 1].clone()
        if i >= 0:
            si = min(int(t // ctl.duration()) * 6 + kk, S - 1)
            if cnt[si] == 0:
                st0[si] = lean
            cnt[si] += 1
            alive = fell_at >= S
            mn[si], mx[si] = torch.minimum(mn[si], lean), torch.maximum(mx[si], lean)
            ro = side_tilt(d.root_link_quat_w.torch)
            rlp = ro.clone() if i == 0 else rlp + (ro - rlp) * dt / 0.15
            roll0 = ro.clone() if roll0 is None else roll0
            roll_mx[si] = torch.maximum(roll_mx[si], (rlp - roll0).abs())
            dv = (lean - st0[si]).abs()
            dev_max[si] = torch.maximum(dev_max[si], dv)
            fell_at = torch.where(alive & ((dv > 8.0) | (lean.abs() > 15.0)), torch.full_like(fell_at, si + s), fell_at)
            v = d.root_lin_vel_b.torch[:, 1]
            if vprev is not None:
                jerk[si] += ((v - vprev) / dt) ** 2
            vprev = v.clone()
            tq = env.servo.applied_effort[:, B.order].abs()
            tau2 += tq ** 2 / steps
            tmax = torch.maximum(tmax, tq.max(1).values)
            if trace:
                TR.append(torch.cat([lean[:, None], enc, cmd, d.root_link_pos_w.torch[:, 1:2], ctl.u[:, None], v[:, None]], 1).cpu().numpy())
        if a.push > 0 and i >= 0:
            hit = torch.rand(N, generator=gen, device=dev) < dt / 3.0
            if hit.any():
                vel = d.root_link_vel_w.torch.clone()
                vel[:, 1] += hit * a.push * (2 * torch.rand(N, generator=gen, device=dev) - 1)
                env.robot.write_root_velocity_to_sim_index(root_velocity=vel, env_ids=torch.arange(N, device=dev))
        c = cmd * D - B.off
        for _ in range(sub):
            env.step(c)
    dist = (env.robot.data.root_link_pos_w.torch[:, 1] - y0) * 1e3
    f = lambda x: x.cpu().numpy().reshape(*x.shape[:-1], C, R)
    out = {"p2p": f(mx - mn), "roll": f(roll_mx), "dev": f(dev_max), "start": f(st0), "fell_at": f(fell_at), "dist": f(dist),
           "acc": f(torch.sqrt(jerk / cnt[:, None].clamp(min=1)) / 9.81), "trms": f(torch.sqrt(tau2).max(1).values), "tmax": f(tmax)}
    if trace:
        out["trace"] = np.stack(TR)
    return out


def cost(o, cycles):
    S = o["p2p"].shape[0]
    lost = (S - o["fell_at"]) / S                                    # 0 = finished
    ok = np.arange(S)[:, None, None] < np.floor(o["fell_at"])[None]   # stages finished before the fall
    m = lambda x: (x * ok).sum(0) / np.maximum(ok.sum(0), 1)
    pre = np.zeros_like(lost)                                        # slide pre-check: |lean - lean at the up stage's start|
    for k in range(S):
        if k % 3 == 2:
            pre += np.clip(np.abs(o["start"][k] - o["start"][k - 1]) - 1.0, 0, 5) * ok[k] / (S // 3)
    if a.strict:
        sw = np.clip(o["p2p"] - 1.5, 0, 8)
        J = (4.0 * (lost > 0) + 8.0 * lost + 0.5 * m(o["p2p"]) + 2.0 * m(sw) + 2.0 * (sw * ok).max(0) / 2 + 2.0 * m(np.clip(o["dev"] - 2.5, 0, 6))
             + 2.0 * pre + 1.0 * np.clip(np.abs(o["dist"] + 80.0 * cycles) / (80.0 * cycles) - 0.1, 0, 2) * (lost == 0)
             + 1.0 * m(np.clip(o["roll"] - 0.7, 0, 6)) + 40.0 * m(o["acc"]))
        return J.mean(1) + 0.5 * np.sort(J, 1)[:, -max(1, J.shape[1] // 4):].mean(1)
    J = (4.0 * (lost > 0) + 8.0 * lost + m(np.clip(o["p2p"] - 1.0, 0, 8)) + 2.0 * m(np.clip(o["dev"] - 2.5, 0, 6)) + pre
         + 1.0 * np.clip(np.abs(o["dist"] + 80.0 * cycles) / (80.0 * cycles) - 0.1, 0, 2) * (lost == 0) + 10.0 * m(o["acc"]))
    return J.mean(1) + 0.5 * np.sort(J, 1)[:, -max(1, J.shape[1] // 4):].mean(1)


def line(o, b, cycles):
    S = o["p2p"].shape[0]
    f = o["fell_at"][b]
    ok = np.floor(f) >= S
    st = [f"{STAGES[k % 6].split(' ', 1)[1]} {np.median(o['p2p'][k][b]):.1f}/{np.median(o['dev'][k][b]):.1f}" for k in range(min(S, 6))]
    fs = [STAGES[int(x) % 6].split(" ", 1)[1] for x in f if x < S]
    guard = (o["dev"][:, b] < 3.0).all(0) & ok
    return (f"walked {ok.sum()}/{len(f)}, no guard {guard.sum()}/{len(f)} | falls " + ",".join(sorted(f"{x}:{fs.count(x)}" for x in set(fs)))
            + f" | dist {np.median(o['dist'][b]):.0f} mm acc {o['acc'][:, b].mean():.3f} g tau rms {o['trms'][b].mean():.3f} max "
            f"{o['tmax'][b].max():.2f} | lean p2p/dev: " + ", ".join(st)
            + " | roll " + "/".join(f"{np.median(o['roll'][k][b]):.1f}" for k in range(min(S, 6))) + " acc " + "/".join(f"{1e3 * np.median(o['acc'][k][b]):.0f}" for k in range(min(S, 6))) + " mg")


def main():
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(a.seed)
    Ts = [float(x) for x in a.T_stages.split(",")] if a.T_stages else [a.T] * 6
    mu, sd = MU0.copy(), SD0 * a.sd
    if a.init:
        d = json.loads(Path(a.init).read_text())["x"]
        mu = np.array([d.get(n, EXTRA.get(n, (None,))[0]) for n in NAMES], float)
    zero = np.where(np.arange(len(NAMES)) < 30, 0.0, 0.0)
    wb = [float(x) for x in a.wback.split(",")] if a.eval and a.wback else None
    cands = (len(wb) if wb else 2) if a.eval else a.cands
    cfg = make_cfg(cands * a.robots)
    log = lambda m: (print("[opt]", m, flush=True), open(out / "log.txt", "a").write(m + "\n"))
    with launch_simulation(cfg.sim, a):
        fake = [{"n": 1, "cmd": np.zeros((1, 6))} for _ in range(cfg.scene.num_envs)]
        B = BatchReplay(cfg, fake, 1)
        if a.eval:
            if wb:
                X = np.repeat(mu[None], len(wb), 0)
                X[:, NAMES.index("w_back")] = X[:, NAMES.index("w_backR")] = wb
                o = rollout(B, X, robots(rng, a.robots), Ts, a.cycles, rng, trace=True)
                np.savez(out / "eval.npz", **o)
                for c, (w, j) in enumerate(zip(wb, cost(o, a.cycles))):
                    log(f"EVAL w_back {w:+.2f} imu {a.imu} jitter x{a.jit} push {a.push} fits {a.fits} cycles {a.cycles} J {j:.2f} | {line(o, c, a.cycles)}")
                return
            o = rollout(B, np.stack([mu, mu if a.learn > 0 else zero]), robots(rng, a.robots), Ts, a.cycles, rng, trace=True)
            np.savez(out / "eval.npz", **o)
            v = o["trace"][:, :a.robots, 15]                            # the robot's stick-slip measure (brief §5.6), ~acc_y
            acc = np.gradient(v, 0.02, axis=0) / 9.81 + np.sin(np.radians(o["trace"][:, :a.robots, 0]))
            ker = np.ones(25) / 25
            hp = acc - np.apply_along_axis(lambda x: np.convolve(x, ker, "same"), 0, acc)
            log(f"  imu {a.imu} jitter x{a.jit} push {a.push} m/s; acc-y high-pass std median {np.median(hp[25:-25].std(0)):.4f} g, p90 "
                f"{np.percentile(hp[25:-25].std(0), 90):.4f} g")
            J = cost(o, a.cycles)
            log(f"EVAL T {Ts} cycles {a.cycles} seed {a.seed} J {J[0]:.2f} | {line(o, 0, a.cycles)}")
            log(f"  {'same controller, no learning' if a.learn > 0 else 'plan without offsets or feedback'} J {J[1]:.2f} | {line(o, 1, a.cycles)}")
            return
        best = (1e9, mu)
        for g in range(a.gens):
            t0 = time.time()
            X = np.clip(mu + sd * rng.standard_normal((a.cands, len(mu))), PLO, PHI)
            X[0] = np.clip(mu, PLO, PHI)
            if g == 0:
                X[1] = zero
            else:
                X[1] = best[1]
            o = rollout(B, X, robots(rng, a.robots), Ts, a.cycles, rng)          # fresh robots every generation
            J = cost(o, a.cycles)
            k = np.argsort(J)
            n_el = min(a.cands, max(8, a.cands // 6))
            w = np.log(n_el + 0.5) - np.log(np.arange(1, n_el + 1))
            w /= w.sum()
            el = X[k[:n_el]]
            m2 = w @ el
            s2 = np.sqrt(w @ (el - mu) ** 2)
            mu, sd = 0.2 * mu + 0.8 * m2, np.maximum(0.5 * sd + 0.5 * s2, 0.05 * SD0)
            best = (float(J[k[0]]), X[k[0]].copy())
            log(f"gen {g} {time.time() - t0:.0f}s J best {J[k[0]]:.2f} mean-cand {J[0]:.2f} {'zero' if g == 0 else 'prev best'} {J[1]:.2f} "
                f"med {np.median(J):.2f} | {line(o, k[0], a.cycles)}")
            (out / "best.json").write_text(json.dumps({"T": Ts, "J": best[0], "gen": g, "x": dict(zip(NAMES, map(float, mu))),
                                                       "x_best_sample": dict(zip(NAMES, map(float, best[1])))}, indent=1))
            np.savez(out / f"gen{g}.npz", X=X, J=J, mu=mu, sd=sd)


if __name__ == "__main__":
    main()
