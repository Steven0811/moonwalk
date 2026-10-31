"""v8: build snapshot/ from cad/v2 (run once when v8 was created, 2026-10-30; plain Python, no simulator).

    python3 train/v8/tools/make_snapshot.py

Copies cad/v2/config/{robot,gait}.yaml unchanged (provenance) and, per structure (fw4, fw9, fw14), writes
robot_<s>.yaml / gait_<s>.yaml in the layout the v1-v7 code reads, with the foot variant named "wheel":
  geometry.foot        = the cad/v2 concept merged with concepts.common (toe 62, heel 26, width 44, toe pad 18 mm,
                         wheel Ø 12 at axle_y, heel_clearance 0)
  structure.foot.heel_block = the PTFE heel skid footprint (contact zone "heel": touches with the wheels)
  mass_estimate        = the link masses of cad/v2/out/model_report.md for that structure (foot_wheel = foot + wheel)
  electronics.battery_rail.travel = cad/v2's travel_by_variant for that structure
  gait: hip_height / half_cycle / standing of that structure under the key "wheel", step_length = its static step
and copies the post-processed USD build folders (train/assets/build/*_<s>_*g, check_model ALL PASS) to snapshot/usd/.
This is the only place v8 reads outside its folder; lib/ reads only snapshot/.
"""
import copy
import re
import shutil
from pathlib import Path

import yaml

V8 = Path(__file__).resolve().parents[1]
ROOT = V8.parents[1]
CAD = ROOT / "cad" / "v2"
BUILD = ROOT / "train" / "assets" / "build"
SNAP = V8 / "snapshot"
STRUCTURES = ("fw4", "fw9", "fw14")
# v8 (train-side gait change, root CLAUDE.md hand-off rule): stand in the 'switch' state (wheels + toe-pad rear edge,
# heel skid lifted) as the v1 wheel foot did, not flat as cad/v2 phase 1B. Standing flat, the start-up to the first
# keyframe rolls the rising foot through 0-10° on its wheels only, and the rule-based gait fell in the start-up (fw4
# even with a two-stage start-up). Knees 25°, CoM centred fore-aft, computed with cad/v2 analysis (read-only):
SWITCH_STAND = {"fw4": (174.5, 29.9), "fw9": (174.6, 33.9), "fw14": (174.6, 38.0)}   # hip height, pelvis y (mm)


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
        for k in ("toe_length", "heel_length", "heel_clearance"):
            cm[k] = c.get(k, cm[k])
        cm["toe_pad"].update(c.get("toe_pad", {}))
        ft2 = dict(toe_length=cm["toe_length"], heel_length=cm["heel_length"], width=cm["width"], toe_pad=cm["toe_pad"],
                   wheel=dict(ft["wheel"], diameter=c["diameter"], axle_y=c["axle_y"], width=c["width"],
                              heel_clearance=cm["heel_clearance"]),
                   ptfe=ft["ptfe"], structure_name=s)
        r["geometry"]["foot"] = ft2
        sk = r["structure"]["foot"]["heel_skid"]
        r["structure"]["foot"]["heel_block"] = {"y": [-cm["heel_length"], -cm["heel_length"] + sk["length"]],
                                                "half_width": cm["width"] / 2 - 1.0}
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
        g["step_length"] = gait["step_length_by_variant"][s]
        g["hip_height"] = {"wheel": gait["hip_height"][s]}
        g["half_cycle"] = {"wheel": gait["half_cycle"][s]}
        st = gait["standing"]
        H, py = SWITCH_STAND[s]
        g["standing"] = {"hip_height": {"wheel": H}, "pelvis_y": {"wheel": py}, "foot_state": {"wheel": "switch"},
                         "note": f"v8: switch standing (tools/make_snapshot.py); cad/v2 phase 1B flat standing was "
                                 f"H {st['hip_height'][s]}, pelvis y {st['pelvis_y'][s]}"}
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
