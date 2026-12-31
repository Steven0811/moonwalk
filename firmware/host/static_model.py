"""Static model of cad/v7 r1 read from its URDF, pure Python (no numpy). Units mm, g, deg.

Pelvis (hip joint axis, sagittal) at the origin and level unless a pitch is given. Joint signs of robot.yaml:
hip + = leg forward, knee + = flexion (heel back), ankle + = dorsiflexion (toe up). Contacts are the wheel bottoms
(Ø12 wheels on the front / rear axle, at +-20 mm across the foot) and the edges of the toe pad's collision box, the
same shapes the simulation used. Checked: the standing pose gives hip height 176.1 mm (cad/v7 gait.yaml r1: 176.1).
"""
import math
import pathlib
import xml.etree.ElementTree as ET

U = pathlib.Path(__file__).resolve().parents[2] / "cad" / "v7" / "out" / "urdf" / "moonwalk_mini_r1.urdf"
r = ET.parse(U).getroot()
L = {l.get("name"): l for l in r.findall("link")}
J = {j.get("name"): j for j in r.findall("joint")}
def v3(s): return [float(x) * 1000 for x in s.split()]
def inert_urdf(n):
    i = L[n].find("inertial"); return float(i.find("mass").get("value")) * 1000, v3(i.find("origin").get("xyz"))

# Real electronics (firmware/measurements.yaml) replace the cad/v7 placeholders in base_link (frame: origin between
# the hip axes, x right, y forward, z up). cad/v7 robot.yaml: battery 37 g at (0, 0, 43.2), controller 30 g at
# (0, 0, 61.0), controller mount 6 g at (0, 0, 47.7), tray top z 35.2.
MEAS = pathlib.Path(__file__).resolve().parents[1] / "measurements.yaml"
TRAY_TOP_Z = 35.2
ELECTRONICS = None   # list of (label, mass g, (x, y, z)) used, or None = cad/v7 placeholders


def _electronics():
    try:
        import yaml
        m = yaml.safe_load(MEAS.read_text()) or {}
    except (OSError, ImportError):
        return None
    ma, po = m.get("mass") or {}, m.get("position_mm") or {}
    need = ("buck_module_g", "imu_g", "controller_g", "controller_mount_g")
    if any(ma.get(k) is None for k in need) or po.get("buck_module") is None or po.get("imu") is None:
        return None
    b, i = po["buck_module"], po["imu"]
    return [("battery (cad, not fitted)", -37.0, (0.0, 0.0, 43.2)), ("controller (cad)", -30.0, (0.0, 0.0, 61.0)),
            ("controller mount (cad)", -6.0, (0.0, 0.0, 47.7)),
            ("controller", ma["controller_g"], (0.0, 0.0, 61.0)), ("controller mount", ma["controller_mount_g"], (0.0, 0.0, 47.7)),
            ("buck module", ma["buck_module_g"], (b[0], b[1], TRAY_TOP_Z + po.get("buck_module_z_above_tray", 7.0))),
            ("IMU", ma["imu_g"], (i[0], i[1], TRAY_TOP_Z + po.get("imu_z_above_tray", 5.0)))]


def use_measured(on=True):
    """Switch base_link between the measured electronics and the cad/v7 placeholders. Returns the item list or None."""
    global ELECTRONICS
    ELECTRONICS = _electronics() if on else None
    return ELECTRONICS


def inert(n):
    m, c = inert_urdf(n)
    if n != "base_link" or not ELECTRONICS:
        return m, c
    mx, my, mz = m * c[0], m * c[1], m * c[2]
    for _, dm, (x, y, z) in ELECTRONICS:
        m += dm; mx += dm * x; my += dm * y; mz += dm * z
    return m, [mx / m, my / m, mz / m]
def org(n): return v3(J[n].find("origin").get("xyz"))
use_measured(True)
def R(a, y, z):
    c, s = math.cos(a), math.sin(a); return y * c - z * s, y * s + z * c
THIGH = -org("L_knee_pitch")[2]; SHANK = -org("L_ankle_pitch")[2]
FA, RA = org("L_wheel_axle"), org("L_rear_wheel_axle")          # (x, y, z) in foot frame
WR = 6.0
# toe pad: first collision box of the foot (front strip)
_c = L["L_foot"].findall("collision")[0]
_o = v3(_c.find("origin").get("xyz")); _s = v3(_c.find("geometry")[0].get("size"))
# 2026-12-30: the pad box is rolled about x in the URDF (rpy 0.314 = the 18 deg wedge face, level with the floor at
# 18 deg plantarflexion). Before this date the roll was ignored (bottom face parallel to the sole): the pad FRONT edge
# touched first (9.69 deg) and stayed the only pad contact, ~8 mm ahead of the real REAR edge contact (10.0 deg).
_rpy = [float(v) for v in (_c.find("origin").get("rpy") or "0 0 0").split()]
PAD_ROLL_DEG = math.degrees(_rpy[0])
def _pad_pt(ly, lz):
    y, z = R(math.radians(PAD_ROLL_DEG), ly, lz)
    return (_o[1] + y, _o[2] + z)
PAD = [_pad_pt(-_s[1] / 2, -_s[2] / 2), _pad_pt(_s[1] / 2, -_s[2] / 2)]   # (y, z) bottom rear / front edge
HIPX = {"L": org("L_hip_pitch")[0], "R": org("R_hip_pitch")[0]}
FOOT_HALF_W = 20.0      # wheels at +-20 mm across the foot (URDF wheel spheres)

def leg_fk(h, k, a, pelvis=(0.0, 0.0), pitch=0.0):
    """deg -> dict of world (y, z) points and link angles; pelvis = hip joint (y, z)."""
    h, k, a, p = map(math.radians, (h, k, a, pitch))
    at, as_, af = p + h, p + h - k, p + h - k + a
    hip = pelvis
    kn = (hip[0] + R(at, 0, -THIGH)[0], hip[1] + R(at, 0, -THIGH)[1])
    an = (kn[0] + R(as_, 0, -SHANK)[0], kn[1] + R(as_, 0, -SHANK)[1])
    def F(y, z): q = R(af, y, z); return (an[0] + q[0], an[1] + q[1])
    fa, ra = F(FA[1], FA[2]), F(RA[1], RA[2])
    pts = {"front_wheel": (fa[0], fa[1] - WR), "rear_wheel": (ra[0], ra[1] - WR),
           "pad_rear": F(*PAD[0]), "pad_front": F(*PAD[1])}
    return {"hip": hip, "knee": kn, "ankle": an, "at": at, "as": as_, "af": af, "pts": pts, "fa": fa, "ra": ra}

def body(q, pelvis_pitch=0.0):
    """q = {L: (h,k,a), R: (h,k,a)} deg. Pelvis at (0,0). Returns legs, CoM (x, y, z), mass."""
    m_tot, mx, my, mz = 0.0, 0.0, 0.0, 0.0
    p = math.radians(pelvis_pitch)
    m, c = inert("base_link"); yy, zz = R(p, c[1], c[2]); m_tot += m; mx += m * c[0]; my += m * yy; mz += m * zz
    legs = {}
    for s in "LR":
        lg = leg_fk(*q[s], pitch=pelvis_pitch); legs[s] = lg
        for seg, o, a in (("thigh", lg["hip"], lg["at"]), ("shank", lg["knee"], lg["as"]), ("foot", lg["ankle"], lg["af"])):
            m, c = inert(f"{s}_{seg}"); yy, zz = R(a, c[1], c[2])
            m_tot += m; mx += m * (HIPX[s] + c[0]); my += m * (o[0] + yy); mz += m * (o[1] + zz)
        for w in ("fa", "ra"):
            m, _ = inert(f"{s}_wheel"); m_tot += m; mx += m * HIPX[s]; my += m * lg[w][0]; mz += m * lg[w][1]
    return legs, (mx / m_tot, my / m_tot, mz / m_tot), m_tot

def contacts(legs, tol=0.5):
    """Lowest point over both feet = floor. Returns floor z and contact points [(x, y, name)]."""
    zmin = min(z for lg in legs.values() for (y, z) in lg["pts"].values())
    out = []
    for s, lg in legs.items():
        for n, (y, z) in lg["pts"].items():
            if z - zmin <= tol:
                hw = FOOT_HALF_W if "wheel" in n else _s[0] / 2
                out += [(HIPX[s] - hw, y, f"{s}_{n}"), (HIPX[s] + hw, y, f"{s}_{n}")]
    return zmin, out

def hull(pts):
    P = sorted(set((round(x, 6), round(y, 6)) for x, y in pts))
    if len(P) < 3: return P
    def cr(o, a, b): return (a[0]-o[0])*(b[1]-o[1]) - (a[1]-o[1])*(b[0]-o[0])
    lo, up = [], []
    for p in P:
        while len(lo) >= 2 and cr(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(P):
        while len(up) >= 2 and cr(up[-2], up[-1], p) <= 0: up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]

def margin(H, p):
    """Signed distance from p to the hull boundary (positive inside)."""
    if len(H) < 3: return -1e9
    d = 1e9
    for i in range(len(H)):
        a, b = H[i], H[(i + 1) % len(H)]
        ex, ey = b[0] - a[0], b[1] - a[1]; n = math.hypot(ex, ey)
        d = min(d, ((p[0] - a[0]) * ey - (p[1] - a[1]) * ex) / n * -1)
    return d

def static(q, pelvis_pitch=0.0, tol=0.5, toe_on_axle=False):
    """toe_on_axle: a foot standing on its toe pad is assumed to bear only under its front axle (conservative: the
    real robot fell in the slow-gait slide as if the toe foot stood on its front wheel, 2026-12-22)."""
    if toe_on_axle == "both":            # robust: the worse of 'pad bears' and 'front axle bears'
        a, b = static(q, pelvis_pitch, tol, False), static(q, pelvis_pitch, tol, True)
        return a if a["margin"] <= b["margin"] else b
    if toe_on_axle == "all":             # robust: worst of pad (+ wheels in tol), front axle only, pad only
        rs = [static(q, pelvis_pitch, tol, v) for v in (False, True, "pad_only")]
        return min(rs, key=lambda r: r["margin"])
    legs, com, m = body(q, pelvis_pitch)
    z0, cs = contacts(legs, tol)
    if toe_on_axle == "pad_only":
        # 2026-12-30: with the toe press the support foot sits at -11.5..-12.5 deg, past the 9.69 deg switch-over:
        # it stands on its toe pad alone, its front wheel lifted. The support edge then runs diagonally from the
        # pad to the other foot's rear wheel (R slide 14:07 fell back over it at 2.9 mm, measured joints + IMU lean)
        for s in "LR":
            if any(n.startswith(f"{s}_pad") for _, _, n in cs):
                cs = [c for c in cs if not (c[2].startswith(f"{s}_") and "wheel" in c[2])]
    elif toe_on_axle:
        for s in "LR":
            if any(n.startswith(f"{s}_pad") for _, _, n in cs):
                cs = [c for c in cs if not c[2].startswith(f"{s}_pad")]
                y = legs[s]["pts"]["front_wheel"][0]
                if not any(n == f"{s}_front_wheel" for _, _, n in cs):
                    cs += [(HIPX[s] - FOOT_HALF_W, y, f"{s}_front_wheel"), (HIPX[s] + FOOT_HALF_W, y, f"{s}_front_wheel")]
    H = hull([(x, y) for x, y, _ in cs])
    names = sorted(set(n.split("_", 1)[0] + ":" + n.split("_", 1)[1] for _, _, n in cs))
    return {"com": com, "mass": m, "floor_z": z0, "contacts": names, "hull": H, "margin": margin(H, (com[0], com[1])),
            "legs": legs, "z_gap": {s: min(z for y, z in legs[s]["pts"].values()) - z0 for s in "LR"}}


# --- robustness to the ankle play seen on the real robot (2026-12-26) ---
# Standing, the real body sits ~2-3 deg back of what the joint readings say while the soles stay flat on the floor:
# the play is after the ankle encoders (both feet stay down, the closed chain takes up the rest). Modelled as the CoM
# moved back by (CoM height above the floor) * tan(d), contacts unchanged (1 deg ~ 2.2 mm at the 128 mm CoM height).
# PLAY_DEG = the d values checked (+ = body back); the robust margin is the smallest margin over them.
# (0.0,) = the nominal model (old behaviour).
PLAY_DEG = (0.0,)


def static_robust(q, tol=0.5, toe_on_axle=False, play=None):
    """static() at the nominal pose, with 'margin' replaced by the worst margin over the play cases (and
    'margin_nominal' / 'margin_by_play' added)."""
    ds = PLAY_DEG if play is None else play
    if toe_on_axle in ("both", "all"):    # worst of the toe models, each with its own play cases
        vs = (False, True) if toe_on_axle == "both" else (False, True, "pad_only")
        return min((static_robust(q, tol, v, ds) for v in vs), key=lambda r: r["margin"])
    nom = static(q, 0.0, tol, toe_on_axle)
    h = nom["com"][2] - nom["floor_z"]
    by = {d: (nom["margin"] if d == 0.0 else
              margin(nom["hull"], (nom["com"][0], nom["com"][1] - h * math.tan(math.radians(d))))) for d in ds}
    out = dict(nom)
    out.update(margin_nominal=nom["margin"], margin_by_play=by, margin=min(by.values()))
    return out
