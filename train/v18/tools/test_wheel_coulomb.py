"""v18: check the Coulomb rolling-resistance mode (MoonwalkEnvCfg.wheel_crr) on a backward incline.

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV \
        ~/Desktop/IsaacLab/isaaclab.sh -p ~/Desktop/moonwalk/train/v18/tools/test_wheel_coulomb.py --crr 0.06

Same staggered four-wheel 'cart' stance as test_wheel_incline.py, gravity tilted backward. With a Coulomb resistance
proportional to the wheel load the cart must stay put when tan(slope) < crr and otherwise accelerate at
a = g (sin s - crr cos s) (rolling inertia neglected: armature 2e-6 kg·m² per axle ≈ +15 % effective mass).
"""
import math
import time

from _boot import VDIR, finish_args, parser

p = parser(__doc__.splitlines()[0])
p.add_argument("--crr", type=float, default=0.06)
p.add_argument("--viscous", action="store_true", help="diagnostic: old viscous model (wheel_crr None)")
p.add_argument("--slopes", type=float, nargs="+", default=None, help="deg; default 0.5x and 1.6x the slip angle")
a = finish_args(p)

from isaaclab.app import launch_simulation  # noqa: E402

from lib.env import MoonwalkEnv  # noqa: E402
from tools_wheel_cart import centred_cart, make_cfg  # noqa: E402
from lib.snapshot import robot as load_robot  # noqa: E402

D, G = math.pi / 180, 9.81


def main():
    robot = load_robot()
    th = math.atan(a.crr) / D
    slopes = a.slopes or [round(0.5 * th, 2), round(1.6 * th, 2)]
    out = VDIR / "runs" / "wheel_coulomb"
    out.mkdir(parents=True, exist_ok=True)
    lines = [f"wheel Coulomb test {time.strftime('%Y-%m-%d %H:%M:%S')}: crr {a.crr} (slip angle {th:.2f}°), cart stance, "
             f"backward incline, Isaac Sim PhysX dt 1 ms, 1 env, no harness, 3 s per slope"]
    cfg0 = make_cfg(slopes[0], -1, None if a.viscous else a.crr)
    with launch_simulation(cfg0.sim, a):
        for s in slopes:
            env = MoonwalkEnv(make_cfg(s, -1, None if a.viscous else a.crr))
            env.reset()
            w_ = robot["geometry"]["foot"]["wheel"]; axle_mid = 0.5 * (w_["axle_y"] + w_["axle_y2"])     # midpoint of the four axles
            act, _ = centred_cart(env, robot, axle_mid)
            for _ in range(30):
                env.step(act)
            r = env.robot
            wb = [r.body_names.index(n) for n in ("L_wheel", "R_wheel")]
            ym = lambda: sum(float(r.data.body_link_pos_w.torch[0, b, 1]) for b in wb) / 2
            ys, tc = [], []
            def diag(tag):
                fw = env.wheels.data.net_normal_forces_w.torch[0].norm(dim=-1).tolist()
                ff = env.feet.data.net_normal_forces_w.torch[0].norm(dim=-1).tolist()
                fb = [r.body_names.index(n) for n in ("L_foot", "R_foot")]
                fp = [2 * math.atan2(*[r.data.body_link_quat_w.torch[0, b].tolist()[i] for i in (0, 3)]) / D for b in fb]
                print(f"T {tag}: wheels {[round(x, 2) for x in fw]} feet {[round(x, 2) for x in ff]} foot pitch "
                      f"{[round(x, 2) for x in fp]} locked {env.clutch.locked[0].tolist()}", flush=True)
            diag("settled")
            for i in range(300):
                env.step(act)
                if i in (0, 5, 50, 150):
                    diag(f"{(i + 1) * 0.01:.2f}s")
                ys.append(ym())
                tc.append(float(env.wheel_tau_c[0].sum()) if hasattr(env, 'wheel_tau_c') else 0.0)
            dy = (ys[-1] - ys[0]) * 1000
            fw = env.wheels.data.net_normal_forces_w.torch[0].norm(dim=-1).tolist()
            ff = env.feet.data.net_normal_forces_w.torch[0].norm(dim=-1).tolist()
            print(f"DIAG wheels {env.wheels.body_names} {[round(x, 3) for x in fw]} feet {env.feet.body_names} "
                  f"{[round(x, 3) for x in ff]} base z {float(r.data.root_link_pos_w.torch[0, 2]):.4f} "
                  f"locked {env.clutch.locked[0].tolist()} ", flush=True)
            # body sway skews a quadratic fit; use the 3 s displacement
            import numpy as np
            t = np.arange(len(ys)) * 0.01
            acc = 2 * dy / 3.0 ** 2                                   # mean acceleration from rest (mm/s²)
            pred = G * 1000 * (math.sin(s * D) - a.crr * math.cos(s * D))
            hold = s < th
            ok = abs(dy) < 1.0 if hold else (dy < -2.0 and abs(abs(acc) - pred) / pred < 0.25)
            lines.append(f"[{'PASS' if ok else 'FAIL'}] slope {s:.2f}° ({'hold' if hold else 'roll'} expected): moved "
                         f"{dy:+.2f} mm in 3 s (negative = backward), acceleration {acc:+.1f} mm/s² vs "
                         f"{'0' if hold else f'-{pred:.1f}'} predicted; mean summed Coulomb torque {np.mean(tc) * 1000:.3f} mN·m, "
                         f"fallen {bool(env.fallen()[0])}")
            print(lines[-1], flush=True)
            env.close()
        (out / f"result_crr{a.crr:g}.txt").write_text("\n".join(lines) + "\n")
        print("\n".join(lines), flush=True)


if __name__ == "__main__":
    main()
