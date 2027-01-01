"""v19: build snapshot/ from cad/v8 (r1 with the train/v18 toe-gait foot), with the measured electronics of the robot as
built and the print-mass calibration of cad/v7 (user 2026-12-30: new cad version for the foot, train/v19 for its gait).

v19 changes to the v18 procedure below: CAD = cad/v8 and its USD; the non-electronics scale is no longer the measured
rest / the model rest of the SAME cad version (the cad/v8 feet are not built), but cad/v7's calibration (the weighed
cad/v7 robot's non-electronics mass / cad/v7's model value, 343.72 / 342.40 = 1.00386, read from cad/v7/out), applied
to every cad/v8 non-electronics mass. cad/v8's own out/analysis/tempo.json does not exist (tempo.py not run): skipped.
Total = cad/v8 non-electronics x 1.00386 + weighed electronics.

v18 docstring:
v18: build snapshot/ from cad/v7 (r1) with the MEASURED mass of the robot as built (user 2026-12-25 / 12-26).

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u CONDA_SHLVL -u VIRTUAL_ENV \
        ~/Desktop/IsaacLab/_isaac_sim/python.sh ~/Desktop/moonwalk/train/v18/tools/make_snapshot.py

(Isaac Sim's Python: it has pxr, numpy and yaml; no Isaac app is started.)

1. As v17: copies cad/v7/config/{robot,gait}.yaml, out/analysis/{phase1,tempo}.json unchanged (provenance) and writes
   robot_r1.yaml / gait_r1.yaml in the layout lib/ reads (foot variant named "wheel").
2. Copies firmware/measurements.yaml to snapshot/measurements.yaml (provenance of the override).
3. **Mass override (user decision 2026-12-26: snapshot override instead of a new cad version).** An exception to the
   rule that part masses belong to cad/; to be written back by the next cad version. The robot as built is cad/v7
   r1 geometry, powered from a bench PSU through a 4.8 V buck module, no battery (firmware/HANDBACK.md §0, §3.3):
     - remove the cad/v7 electronics placeholders from base_link, exactly as cad/v7 modelled them
       (parts/base.py electronics(): uniform-density boxes; the mount as 4 standoff cylinders):
       battery 37 g box 16x61x15 at (0, 0, 43.2), controller 30 g box 90x61x1.6 at (0, 0, 61.0),
       controller_mount 6 g = 4 cylinders d 5.5 x 25 at (+-40, +-26.5, 47.7)
     - add the weighed parts (measurements.yaml): controller 35.17 g (same box), controller mount 11.08 g (same
       cylinders), buck module 22.52 g box 36x66x14 at (18, 0, 35.2 + 7), IMU (GY-521) 2.38 g small box at
       (-12.8, 0, 35.2 + 5) (position of the old BMI270; the GY-521 mount is not fixed yet). Heights are estimates
       (measurements.yaml: not measured)
     - scale every non-electronics mass (all links, base_link structure) by 343.72 / 342.40 = 1.00386: the weighed
       "rest of the robot" (420.53 g total - 76.81 g weighed electronics incl. the old BMI270) against the model's
       342.4 g. CoM positions unchanged, inertias scaled with the mass. Total 343.72 + 71.15 = 414.87 g
   The new base_link mass, CoM and inertia tensor (principal axes) are written into the snapshot copy of the USD
   (payloads/Physics/physics.usda); the base_link_battery collision box is disabled (no battery fitted).
   Checks (assert): the USD base_link before the override equals the URDF inertial (frame calibration), the
   inertia stays positive definite, total = 414.87 g.
This is the only place v18 reads outside its folder; lib/ reads only snapshot/.
"""
import copy
import re
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from pxr import Gf, Sdf, Usd, UsdPhysics

V = Path(__file__).resolve().parents[1]
ROOT = V.parents[1]
CAD = ROOT / "cad" / "v8"
CAD_CAL = ROOT / "cad" / "v7"                    # v19: print-mass calibration source (the robot as weighed)
BUILD = ROOT / "train" / "assets" / "build"
MEAS = ROOT / "firmware" / "measurements.yaml"
SNAP = V / "snapshot"
STRUCTURES = ("r1",)
USD_BUILD = "20261230-104105_r1_430.8g"        # cad/v8 (430.8 g), imported 2026-12-30, check_model ALL PASS


def clean(x):
    """numpy scalars -> plain Python for yaml."""
    if isinstance(x, dict):
        return {k: clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [clean(v) for v in x]
    return x.item() if isinstance(x, np.generic) else x


def link_masses(report: str, s: str) -> dict:
    sec = report.split(f"### {s} foot — total **")[1].split("Whole-robot")[0]
    return {m.group(1): float(m.group(2)) for m in re.finditer(r"^\| ([A-Za-z_]+) \| ([0-9.]+) \|", sec, re.M)}


# ---------------------------------------------------------------- rigid-body bookkeeping (SI: kg, m, kg m^2)
def box_I(m, sx, sy, sz):
    return m / 12.0 * np.diag([sy * sy + sz * sz, sx * sx + sz * sz, sx * sx + sy * sy])


def cyl_z_I(m, r, h):
    return np.diag([m * (3 * r * r + h * h) / 12.0, m * (3 * r * r + h * h) / 12.0, m * r * r / 2.0])


def shift(I_c, m, c):
    """Inertia about the CoM -> about the frame origin (parallel axis)."""
    c = np.asarray(c, float)
    return I_c + m * (c @ c * np.eye(3) - np.outer(c, c))


def bodies_cad(el, floor_z):
    """cad/v7 electronics as parts/base.py electronics() builds them: [(mass kg, com m, I_c)]."""
    out = []
    for name in ("battery", "controller"):
        e = el[name]
        out.append((e["mass"] / 1e3, np.array(e["position"]) / 1e3, box_I(e["mass"] / 1e3, *(np.array(e["size"]) / 1e3))))
    so = el["controller_mount"]["standoffs"]
    out += standoffs(el["controller_mount"]["mass"], so, floor_z)
    return out


def standoffs(mass_g, so, floor_z):
    m = mass_g / 4 / 1e3
    z = (floor_z + so["length"] / 2) / 1e3
    return [(m, np.array([sx * so["xy"][0] / 1e3, sy * so["xy"][1] / 1e3, z]), cyl_z_I(m, so["d"] / 2e3, so["length"] / 1e3))
            for sx in (-1, 1) for sy in (-1, 1)]


def bodies_measured(el, meas, floor_z):
    ma, po = meas["mass"], meas["position_mm"]
    c = el["controller"]
    out = [(ma["controller_g"] / 1e3, np.array(c["position"]) / 1e3, box_I(ma["controller_g"] / 1e3, *(np.array(c["size"]) / 1e3)))]
    out += standoffs(ma["controller_mount_g"], el["controller_mount"]["standoffs"], floor_z)
    zb = floor_z + po["buck_module_z_above_tray"]
    out.append((ma["buck_module_g"] / 1e3, np.array([*po["buck_module"], zb]) / 1e3,
                box_I(ma["buck_module_g"] / 1e3, 0.036, 0.066, 2 * po["buck_module_z_above_tray"] / 1e3)))
    zi = floor_z + po["imu_z_above_tray"]
    out.append((ma["imu_g"] / 1e3, np.array([*po["imu"], zi]) / 1e3, box_I(ma["imu_g"] / 1e3, 0.002, 0.002, 0.002)))
    return out


def combine(parts):
    """[(m, c, I_c)] -> (m, c, I_c) of the sum; negative masses remove a part."""
    M = sum(p[0] for p in parts)
    C = sum(p[0] * p[1] for p in parts) / M
    I_o = sum(np.sign(p[0]) * shift(p[2], abs(p[0]), p[1]) for p in parts)   # removed parts: I_c is the part's own
    return M, C, I_o - M * (C @ C * np.eye(3) - np.outer(C, C))


def principal(I):
    w, R = np.linalg.eigh(I)
    if np.linalg.det(R) < 0:
        R[:, 0] *= -1
    q = Gf.Matrix3d(*R.T.flatten().tolist()).ExtractRotation().GetQuat()   # rows of Gf = columns of R
    return w, R, q


def urdf_base(urdf: Path):
    b = [l for l in ET.parse(urdf).getroot().findall("link") if l.get("name") == "base_link"][0].find("inertial")
    m = float(b.find("mass").get("value"))
    c = np.array([float(x) for x in b.find("origin").get("xyz").split()])
    i = {k: float(v) for k, v in b.find("inertia").attrib.items()}
    I = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
    return m, c, I


def mass_override(usd_dir: Path, robot: dict, meas: dict, scale: float) -> dict:
    floor_z = robot["structure"]["tray"]["floor_z"][1]
    el = robot["electronics"]
    m0, c0, I0 = urdf_base(CAD / "out" / "urdf" / "moonwalk_mini_r1.urdf")
    cad_parts = bodies_cad(el, floor_z)
    struct = combine([(m0, c0, I0)] + [(-m, c, I) for m, c, I in cad_parts])
    assert np.all(np.linalg.eigvalsh(struct[2]) > 0), "base_link structure inertia not positive definite"
    new = combine([(struct[0] * scale, struct[1], struct[2] * scale)] + bodies_measured(el, meas, floor_z))
    w, R, q = principal(new[2])
    assert np.all(w > 0)

    layer_path = usd_dir / "moonwalk_mini_r1" / "payloads" / "Physics" / "physics.usda"
    stage = Usd.Stage.Open(str(layer_path))        # the physics payload layer alone: its prims are 'over's
    layer = stage.GetRootLayer()
    allp = lambda: Usd.PrimRange(stage.GetPseudoRoot(), Usd.PrimAllPrimsPredicate)
    total0 = total1 = 0.0
    found = {}
    for prim in allp():
        if prim.HasAPI(UsdPhysics.MassAPI):
            api = UsdPhysics.MassAPI(prim)
            m = api.GetMassAttr().Get()
            total0 += m
            found[prim.GetName()] = prim
            if prim.GetName() == "base_link":
                # frame calibration: the imported base_link must be the URDF inertial before we touch it
                assert abs(m - m0) < 1e-6, (m, m0)
                assert np.allclose(np.array(api.GetCenterOfMassAttr().Get()), c0, atol=1e-7), api.GetCenterOfMassAttr().Get()
                assert np.allclose(sorted(api.GetDiagonalInertiaAttr().Get()), sorted(np.linalg.eigvalsh(I0)), rtol=1e-3)
                api.GetMassAttr().Set(float(new[0]))
                api.GetCenterOfMassAttr().Set(Gf.Vec3f(*map(float, new[1])))
                api.GetDiagonalInertiaAttr().Set(Gf.Vec3f(*map(float, w)))
                api.GetPrincipalAxesAttr().Set(Gf.Quatf(q))
                total1 += new[0]
            else:
                api.GetMassAttr().Set(float(m * scale))
                api.GetDiagonalInertiaAttr().Set(Gf.Vec3f(*[float(x * scale) for x in api.GetDiagonalInertiaAttr().Get()]))
                total1 += m * scale
    assert "base_link" in found, found.keys()
    bat = [p for p in allp() if p.GetName() == "base_link_battery"]
    assert len(bat) == 1
    UsdPhysics.CollisionAPI.Apply(bat[0]).CreateCollisionEnabledAttr().Set(False)
    layer.Save()
    # read back through the composed robot stage
    root = Usd.Stage.Open(str(usd_dir / "moonwalk_mini_r1" / "moonwalk_mini_r1.usda"))
    comp = {p.GetName(): UsdPhysics.MassAPI(p) for p in root.Traverse() if p.HasAPI(UsdPhysics.MassAPI)}
    assert comp.keys() == found.keys(), (comp.keys(), found.keys())
    tot = sum(a.GetMassAttr().Get() for a in comp.values())
    assert abs(tot - total1) < 1e-6, (tot, total1)
    assert abs(comp["base_link"].GetMassAttr().Get() - new[0]) < 1e-7
    assert np.allclose(np.array(comp["base_link"].GetCenterOfMassAttr().Get()), new[1], atol=1e-7)
    b = [p for p in root.Traverse() if p.GetName() == "base_link_battery"][0]
    assert UsdPhysics.CollisionAPI(b).GetCollisionEnabledAttr().Get() is False
    rep = {"usd_total_g_before": round(total0 * 1e3, 3), "usd_total_g_after": round(total1 * 1e3, 3),
           "scale_non_electronics": scale,
           "base_link_cad": {"mass_g": round(m0 * 1e3, 3), "com_mm": [round(x * 1e3, 3) for x in c0]},
           "base_link_structure": {"mass_g": round(struct[0] * 1e3, 3), "com_mm": [round(x * 1e3, 3) for x in struct[1]]},
           "base_link_new": {"mass_g": round(new[0] * 1e3, 3), "com_mm": [round(x * 1e3, 3) for x in new[1]],
                             "principal_inertia_kgm2": [float(f"{x:.6e}") for x in w]},
           "battery_collision": "disabled"}
    return rep, new, struct


def main():
    SNAP.mkdir(exist_ok=True)
    (SNAP / "usd").mkdir(exist_ok=True)
    robot = yaml.safe_load((CAD / "config" / "robot.yaml").read_text())
    gait = yaml.safe_load((CAD / "config" / "gait.yaml").read_text())
    meas = yaml.safe_load(MEAS.read_text())
    shutil.copy(CAD / "config" / "robot.yaml", SNAP / "robot.yaml")
    shutil.copy(CAD / "config" / "gait.yaml", SNAP / "gait.yaml")
    shutil.copy(CAD / "out" / "analysis" / "phase1.json", SNAP / "phase1.json")
    if (CAD / "out" / "analysis" / "tempo.json").exists():
        shutil.copy(CAD / "out" / "analysis" / "tempo.json", SNAP / "tempo.json")
    elif (SNAP / "tempo.json").exists():
        (SNAP / "tempo.json").unlink()                              # v19: the copied v18 file is cad/v7's
    shutil.copy(MEAS, SNAP / "measurements.yaml")
    report = (CAD / "out" / "model_report.md").read_text()

    ma = meas["mass"]
    elec_meas_g = ma["controller_g"] + ma["controller_mount_g"] + ma["buck_module_g"] + ma["imu_g"]
    rest_meas_g = ma["total_g"] - (ma["controller_g"] + ma["controller_mount_g"] + ma["buck_module_g"] + 8.04)  # weighed with the 8.04 g BMI270
    el_cad_g = sum(robot["electronics"][k]["mass"] for k in ("battery", "controller", "controller_mount"))

    report_cal = (CAD_CAL / "out" / "model_report.md").read_text()
    robot_cal = yaml.safe_load((CAD_CAL / "config" / "robot.yaml").read_text())
    el_cal_g = sum(robot_cal["electronics"][k]["mass"] for k in ("battery", "controller", "controller_mount"))
    for s in STRUCTURES:
        m = link_masses(report, s)
        rest_model_g = sum(m.values()) - el_cad_g
        rest_cal_g = sum(link_masses(report_cal, s).values()) - el_cal_g
        scale = rest_meas_g / rest_cal_g                           # v19: cad/v7's calibration
        rest_meas_g = rest_model_g * scale                         # v19: cad/v8 rest, calibrated (not weighed)

        src = BUILD / USD_BUILD
        assert (src / f"CHECK_MODEL_{s}.txt").read_text().splitlines()[0].endswith("PASS"), "check_model did not pass"
        assert (src / "CAD_VERSION.txt").read_text().strip() == CAD.name
        dst = SNAP / "usd" / f"{USD_BUILD.rsplit('_', 1)[0]}_cal_{rest_meas_g + elec_meas_g:.1f}g"
        if dst.exists():
            shutil.rmtree(dst)
        shutil.copytree(src, dst)
        rep, new, struct = mass_override(dst, robot, meas, scale)
        (dst / "MASS_OVERRIDE.yaml").write_text(
            "# train/v19 tools/make_snapshot.py: cad/v8 r1, electronics as weighed (firmware/measurements.yaml), structure x cad/v7 calibration\n"
            + yaml.safe_dump(clean(rep), sort_keys=False))
        assert abs(rep["usd_total_g_after"] - (rest_meas_g + elec_meas_g)) < 0.05, rep

        r = copy.deepcopy(robot)
        ft = r["geometry"]["foot"]
        c, cm = ft["concepts"][s], copy.deepcopy(ft["concepts"]["common"])
        ov = r["variant_overrides"][s]
        for k in ("thigh", "shank", "ankle_height", "hip_spacing"):
            r["geometry"][k] = ov[k]
        r["joints"]["ankle_pitch"]["range"] = list(ov["ankle_range"])
        for k in ("toe_length", "heel_length"):
            cm[k] = c.get(k, cm[k])
        cm["toe_pad"].update(c.get("toe_pad", {}))
        ft2 = dict(toe_length=cm["toe_length"], heel_length=cm["heel_length"], width=c.get("foot_width", cm["width"]),
                   toe_pad=cm["toe_pad"],
                   wheel=dict(ft["wheel"], diameter=c["diameter"], axle_y=c["axle_y"], axle_y2=c["axle_y2"],
                              width=c["width"], heel_clearance=c["sole_clearance"], sole_clearance=c["sole_clearance"]),
                   ptfe=ft["ptfe"], structure_name=s, outboard=float(c.get("outboard", 0.0)))
        r["geometry"]["foot"] = ft2
        r["foot_variant"] = "wheel"
        po = meas["position_mm"]
        fz = robot["structure"]["tray"]["floor_z"][1]
        r["electronics"] = {
            "controller": dict(robot["electronics"]["controller"], mass=ma["controller_g"],
                               note="MANGO X4-RP2350B, weighed 35.17 g (cad 30.0)"),
            "controller_mount": dict(robot["electronics"]["controller_mount"], mass=ma["controller_mount_g"],
                                     note="4 standoffs + 8 screws, weighed 11.08 g (cad 6.0)"),
            "buck_module": {"size": [36.0, 66.0, 2 * po["buck_module_z_above_tray"]], "mass": ma["buck_module_g"],
                            "position": [*po["buck_module"], fz + po["buck_module_z_above_tray"]],
                            "note": "bench PSU -> buck module 4.8 V (user 2026-12-25, provisional); height estimated"},
            "imu": {"size": [2.0, 2.0, 2.0], "mass": ma["imu_g"], "position": [*po["imu"], fz + po["imu_z_above_tray"]],
                    "note": "GY-521 (MPU-6500 / clone) with leads; position of the old BMI270, mount not fixed"},
            "mass_uncertainty": robot["electronics"]["mass_uncertainty"],
            "position_uncertainty": robot["electronics"]["position_uncertainty"],
        }
        me = r["mass_estimate"]
        me["base_link"]["mass"] = round(struct[0] * 1e3 * scale, 2)      # mass_estimate excludes the electronics
        me["thigh"]["mass"] = round(m["L_thigh"] * scale, 2)
        me["shank"]["mass"] = round(m["L_shank"] * scale, 2)
        me["foot_wheel"]["mass"] = round((m["L_foot"] + m["L_wheel"] + m["L_rear_wheel"]) * scale, 2)
        r["mass_override"] = {"source": "firmware/measurements.yaml (copied to snapshot/measurements.yaml); structure: cad/v8 x cad/v7 calibration",
                              "decision": "v18: user 2026-12-26 snapshot override; v19: same electronics, cad/v8 structure scaled by cad/v7's weighed / model ratio",
                              "total_g": round(rest_meas_g + elec_meas_g, 2), "battery": "none (bench PSU)",
                              "scale_non_electronics": round(scale, 6), "usd": dst.name}
        (SNAP / f"robot_{s}.yaml").write_text(
            f"# v19 snapshot of cad/v8 for robot {s} (tools/make_snapshot.py); foot variant named 'wheel';\n"
            "# masses: weighed electronics + cad/v8 structure x cad/v7 calibration (mass_override)\n" + yaml.safe_dump(clean(r), sort_keys=False))

        g = copy.deepcopy(gait)
        g["step_length"] = gait["fast"]["step_length"]
        g["cycle_time"] = gait["fast"]["cycle_time"]
        g["hip_height"] = {"wheel": gait["hip_height"][s]}
        g["half_cycle"] = {"wheel": gait["half_cycle"][s]}
        st = gait["standing"]
        g["standing"] = {"hip_height": {"wheel": st["hip_height"][s]}, "pelvis_y": {"wheel": st["pelvis_y"][s]},
                         "foot_state": {"wheel": st["foot_state"][s]}, "note": "cad/v7 phase 1B standing"}
        g.pop("step_length_by_variant", None)
        # v18 stage 2 (train-side gait change, plan/slow8.json): standing pose at the 8 s gait's hip height with
        # the pelvis 5 mm behind the feet, so the standing margin with the measured lean (-3.4 deg) is >= 10 mm
        # (lib/static_model.py: 11.9 mm; cad/v7 standing H 176.1 / pelvis -9.2 gives 8.3 mm)
        g["standing_cad_v7"] = g["standing"]
        g["standing"] = {"hip_height": {"wheel": 174.0}, "pelvis_y": {"wheel": -5.0},
                         "foot_state": {"wheel": "flat"},
                         "note": "v18: 8 s gait standing pose (tools/plan_slow.py / README stage 2); cad/v7 value in standing_cad_v7"}
        g["v18_gait"] = {"plan": "plan/slow8.json", "cycle_time": 8.0, "step_length_per_cycle_mm": 65.0}
        (SNAP / f"gait_{s}.yaml").write_text(
            f"# v19 snapshot of cad/v8 gait (= cad/v7's gait.yaml) for robot {s} (tools/make_snapshot.py); the 8 s gait is planned in train/\n"
            + yaml.safe_dump(g, sort_keys=False))
        print(s, "->", dst.name, yaml.safe_dump(clean(rep), sort_keys=False))


if __name__ == "__main__":
    main()
