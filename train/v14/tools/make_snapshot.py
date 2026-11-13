"""v14: build snapshot/ from cad/v5 (r1 only: 35° toe pad, ankle +35°, split heel lift, tempo plans with a 12 mm margin).

    python3 train/v14/tools/make_snapshot.py

Copies cad/v5/config/{robot,gait}.yaml, out/analysis/phase1.json and out/analysis/tempo.json (v11: the phase-1 plans
per step / cycle / swap timing, analysis/tempo.py) unchanged (provenance) and, per robot (r1, r3 in v11),
writes robot_<s>.yaml / gait_<s>.yaml in the layout the v1-v9 code reads, foot variant "wheel":
  geometry             = cad/v5 variant_overrides (thigh, shank, ankle height, stance, ankle range)
  geometry.foot        = the cad/v5 concept merged with concepts.common: wheels Ø 12 on the front axle (axle_y) and
                         the rear axle (axle_y2), sole plate `sole_clearance` above the ground
  mass_estimate        = the link masses of cad/v5/out/model_report.md for that robot (foot_wheel = foot + both wheel
                         links)
  gait: the cad/v5 phase-1B fast-gait hip height, half cycle (pelvis keyframes of the planned LIPM path) and standing
        pose under the key "wheel"; step_length = the fast step (40 mm), cycle_time = 2.0 s
and copies the post-processed USD build folders (train/assets/build/*_<s>_*g, check_model ALL PASS) to snapshot/usd/.
This is the only place v14 reads outside its folder; lib/ reads only snapshot/.
"""
import copy
import re
import shutil
from pathlib import Path

import yaml

V = Path(__file__).resolve().parents[1]
ROOT = V.parents[1]
CAD = ROOT / "cad" / "v5"
BUILD = ROOT / "train" / "assets" / "build"
SNAP = V / "snapshot"
STRUCTURES = ("r1",)


def link_masses(report: str, s: str) -> dict:
    sec = report.split(f"### {s} foot — total **")[1].split("Whole-robot")[0]
    return {m.group(1): float(m.group(2)) for m in re.finditer(r"^\| ([A-Za-z_]+) \| ([0-9.]+) \|", sec, re.M)}


def main():
    SNAP.mkdir(exist_ok=True)
    (SNAP / "usd").mkdir(exist_ok=True)
    robot = yaml.safe_load((CAD / "config" / "robot.yaml").read_text())
    gait = yaml.safe_load((CAD / "config" / "gait.yaml").read_text())
    shutil.copy(CAD / "config" / "robot.yaml", SNAP / "robot.yaml")
    shutil.copy(CAD / "config" / "gait.yaml", SNAP / "gait.yaml")
    shutil.copy(CAD / "out" / "analysis" / "phase1.json", SNAP / "phase1.json")      # phase-1B reference values
    shutil.copy(CAD / "out" / "analysis" / "tempo.json", SNAP / "tempo.json")        # v11: plans per step / cycle / timing
    report = (CAD / "out" / "model_report.md").read_text()
    for s in STRUCTURES:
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
                   ptfe=ft["ptfe"], structure_name=s)
        r["geometry"]["foot"] = ft2
        r["foot_variant"] = "wheel"
        m = link_masses(report, s)
        me = r["mass_estimate"]
        el = sum(e["mass"] for e in r["electronics"].values() if isinstance(e, dict) and "mass" in e and e.get("enabled", True))
        me["base_link"]["mass"] = round(m["base_link"] - el, 2)          # mass_estimate excludes the electronics
        me["thigh"]["mass"], me["shank"]["mass"] = m["L_thigh"], m["L_shank"]
        me["foot_wheel"]["mass"] = round(m["L_foot"] + m["L_wheel"] + m["L_rear_wheel"], 2)
        (SNAP / f"robot_{s}.yaml").write_text(
            f"# v14 snapshot of cad/v5 for robot {s} (tools/make_snapshot.py); foot variant named 'wheel'\n"
            + yaml.safe_dump(r, sort_keys=False))
        g = copy.deepcopy(gait)
        g["step_length"] = gait["fast"]["step_length"]
        g["cycle_time"] = gait["fast"]["cycle_time"]
        g["hip_height"] = {"wheel": gait["hip_height"][s]}
        g["half_cycle"] = {"wheel": gait["half_cycle"][s]}
        st = gait["standing"]
        g["standing"] = {"hip_height": {"wheel": st["hip_height"][s]}, "pelvis_y": {"wheel": st["pelvis_y"][s]},
                         "foot_state": {"wheel": st["foot_state"][s]}, "note": "cad/v5 phase 1B standing"}
        g.pop("step_length_by_variant", None)
        (SNAP / f"gait_{s}.yaml").write_text(
            f"# v14 snapshot of cad/v5 gait for robot {s} (tools/make_snapshot.py)\n" + yaml.safe_dump(g, sort_keys=False))
        src = sorted(p for p in BUILD.glob(f"*_{s}_*g") if (p / f"CHECK_MODEL_{s}.txt").exists()
                     and (p / "CAD_VERSION.txt").read_text().strip() == CAD.name)[-1]      # v14: only cad/v5 builds
        dst = SNAP / "usd" / src.name
        if not dst.exists():
            shutil.copytree(src, dst)
        print(s, "->", dst.name, "foot_wheel", me["foot_wheel"]["mass"], "g, step", g["step_length"])


if __name__ == "__main__":
    main()
