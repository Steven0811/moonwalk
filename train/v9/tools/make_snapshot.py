"""v9: build snapshot/ from cad/v3 (run once when v9 was created, 2026-10-31; plain Python, no simulator).

    python3 train/v9/tools/make_snapshot.py

Copies cad/v3/config/{robot,gait}.yaml and out/analysis/phase1.json unchanged (provenance) and, per structure
(fwf9, fwf14, fwf19), writes robot_<s>.yaml / gait_<s>.yaml in the layout the v1-v8 code reads, foot variant "wheel":
  geometry.foot        = the cad/v3 concept merged with concepts.common (wheel Ø 12 at axle_y, heel 2 mm clear)
  joints / hip_spacing = cad/v3 variant_overrides (ankle dorsiflexion limit 35 / 40 / 45°, fwf19 stance 66 mm)
  structure.foot.heel_block = the heel collision box (2 mm above the ground with the foot flat: never touches)
  mass_estimate        = the link masses of cad/v3/out/model_report.md for that structure (foot_wheel = foot + wheel)
  gait: the cad/v3 phase-1B fast-gait hip height, half cycle (pelvis keyframes of the planned LIPM path) and switch
        standing pose under the key "wheel"; step_length = the fast step (40 mm), cycle_time = 2.0 s
and copies the post-processed USD build folders (train/assets/build/*_<s>_*g, check_model ALL PASS) to snapshot/usd/.
This is the only place v9 reads outside its folder; lib/ reads only snapshot/.
"""
import copy
import re
import shutil
from pathlib import Path

import yaml

V8 = Path(__file__).resolve().parents[1]
ROOT = V8.parents[1]
CAD = ROOT / "cad" / "v3"
BUILD = ROOT / "train" / "assets" / "build"
SNAP = V8 / "snapshot"
STRUCTURES = ("fwf9", "fwf14", "fwf19")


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
    report = (CAD / "out" / "model_report.md").read_text()
    for s in STRUCTURES:
        r = copy.deepcopy(robot)
        ft = r["geometry"]["foot"]
        c, cm = ft["concepts"][s], copy.deepcopy(ft["concepts"]["common"])
        ov = r.get("variant_overrides", {}).get(s, {})
        if "hip_spacing" in ov:
            r["geometry"]["hip_spacing"] = ov["hip_spacing"]
        if "ankle_range" in ov:
            r["joints"]["ankle_pitch"]["range"] = list(ov["ankle_range"])
        for k in ("toe_length", "heel_length", "heel_clearance"):
            cm[k] = c.get(k, cm[k])
        cm["toe_pad"].update(c.get("toe_pad", {}))
        ft2 = dict(toe_length=cm["toe_length"], heel_length=cm["heel_length"], width=cm["width"], toe_pad=cm["toe_pad"],
                   wheel=dict(ft["wheel"], diameter=c["diameter"], axle_y=c["axle_y"], width=c["width"],
                              heel_clearance=cm["heel_clearance"]),
                   ptfe=ft["ptfe"], structure_name=s)
        r["geometry"]["foot"] = ft2
        r["foot_variant"] = "wheel"
        m = link_masses(report, s)
        me = r["mass_estimate"]
        el = sum(e["mass"] for e in r["electronics"].values() if isinstance(e, dict) and "mass" in e and e.get("enabled", True))
        me["base_link"]["mass"] = round(m["base_link"] - el, 2)          # mass_estimate excludes the electronics
        me["thigh"]["mass"], me["shank"]["mass"] = m["L_thigh"], m["L_shank"]
        me["foot_wheel"]["mass"] = round(m["L_foot"] + m["L_wheel"], 2)
        br = r["electronics"]["battery_rail"]
        br["travel"] = br.get("travel_by_variant", {}).get(s, br["travel"])
        (SNAP / f"robot_{s}.yaml").write_text(
            f"# v8 snapshot of cad/v2 for structure {s} (tools/make_snapshot.py); foot variant named 'wheel'\n"
            + yaml.safe_dump(r, sort_keys=False))
        g = copy.deepcopy(gait)
        g["step_length"] = gait["fast"]["step_length"]
        g["cycle_time"] = gait["fast"]["cycle_time"]
        g["hip_height"] = {"wheel": gait["hip_height"][s]}
        g["half_cycle"] = {"wheel": gait["half_cycle"][s]}
        st = gait["standing"]
        g["standing"] = {"hip_height": {"wheel": st["hip_height"][s]}, "pelvis_y": {"wheel": st["pelvis_y"][s]},
                         "foot_state": {"wheel": st["foot_state"][s]}, "note": "cad/v3 phase 1B switch standing"}
        g.pop("step_length_by_variant", None)
        (SNAP / f"gait_{s}.yaml").write_text(
            f"# v8 snapshot of cad/v2 gait for structure {s} (tools/make_snapshot.py)\n" + yaml.safe_dump(g, sort_keys=False))
        src = sorted(p for p in BUILD.glob(f"*_{s}_*g") if (p / f"CHECK_MODEL_{s}.txt").exists())[-1]
        dst = SNAP / "usd" / src.name
        if not dst.exists():
            shutil.copytree(src, dst)
        print(s, "->", dst.name, "foot_wheel", me["foot_wheel"]["mass"], "g, step", g["step_length"])


if __name__ == "__main__":
    main()
