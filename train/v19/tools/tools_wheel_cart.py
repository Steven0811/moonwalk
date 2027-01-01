"""v18: cart-stance helpers shared by the wheel tests (copied from test_wheel_incline.py, which runs on import)."""
import math

from lib.env_cfg import MoonwalkEnvCfg
from lib.kinematics import Foot, Leg

D, G, STAGGER, H = math.pi / 180, 9.81, 20.0, 174.0     # v18 r1: legs 80 + 72 mm (H 140 puts the ankle past its limit)


def cart_pose(robot, py_mm):
    g = robot["geometry"]
    foot, leg = Foot.from_robot(robot, "wheel"), Leg(g["thigh"], g["shank"])
    q = {}
    for s, yf in (("L", STAGGER), ("R", -STAGGER)):
        (ay, az), pitch = foot.pose(yf, 0.0)
        qh, qk = leg.ik(ay - py_mm, az - H)
        q.update({f"{s}_hip_pitch": qh, f"{s}_knee_pitch": qk, f"{s}_ankle_pitch": pitch - (qh - qk)})
    return q, (0.0, py_mm / 1000, H / 1000)


def centred_cart(env, robot, axle_mid_mm):
    py = axle_mid_mm
    for _ in range(6):
        q, base = cart_pose(robot, py)
        err = (py + env.measured_com_offset(q, base) * 1000) - axle_mid_mm
        if abs(err) < 0.2:
            break
        py -= err / 0.6
    q, base = cart_pose(robot, py)
    return env.set_pose(q, base), py


def make_cfg(slope_deg, direction, crr=None):
    cfg = MoonwalkEnvCfg()
    cfg.variant = "wheel"
    s = math.sin(slope_deg * D) * direction
    cfg.sim.gravity = (0.0, G * s, -G * math.cos(slope_deg * D))
    cfg.episode_length_s = 30.0
    cfg.wheel_crr = crr
    cfg.finalize()
    return cfg
