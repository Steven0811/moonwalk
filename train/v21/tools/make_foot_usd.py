"""v18 foot sweep: write the USD of a hypothetical foot variant (lib/foot_variant.py).

Copies the snapshot USD folder to runs/footsweep/usd/<name>/ and moves the foot collision primitives (toe pad, sole,
foot body boxes; wheel spheres and their radius), the wheel link frames and the wheel axle joint anchors to the
variant's geometry (cad/v7 urdf.py formulas, lib/foot_variant.prims). Wheel link mass scales with diameter². Pure pxr
(Isaac Sim's bundled Python), no Isaac Lab:

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV ~/Desktop/IsaacLab/_isaac_sim/python.sh tools/make_foot_usd.py \
        --foot runs/footsweep/variants/<name>.yaml

Also writes runs/footsweep/usd/<name>/FOOT.md (the derived geometry) and prints it.
"""
from __future__ import annotations

import argparse
import math
import os
import shutil
import sys
from pathlib import Path

VD = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VD))
os.environ.setdefault("MOONWALK_STRUCTURE", "r1")

ap = argparse.ArgumentParser()
ap.add_argument("--foot", required=True)
a = ap.parse_args()
os.environ["MOONWALK_FOOT"] = str(Path(a.foot).resolve())

from pxr import Gf, Sdf  # noqa: E402

from lib import foot_variant as fv  # noqa: E402
from lib.snapshot import SNAP, robot  # noqa: E402

var = fv.active()
rb = robot()
P = fv.prims(rb)
src = next((SNAP / "usd").glob("*_r1_*g"))
dst = fv.SWEEP / "usd" / var["name"]
if dst.exists():
    shutil.rmtree(dst)
shutil.copytree(src, dst)
pay = dst / "moonwalk_mini_r1" / "payloads"
M = 1e-3


def prim_paths(layer, name):
    out = []

    def visit(path):
        if path.name == name:
            out.append(path)
    layer.Traverse(Sdf.Path.absoluteRootPath, visit)
    return out


def one(layer, name):
    ps = [p for p in prim_paths(layer, name) if p.IsPrimPath()]
    assert len(ps) == 1, (name, ps)
    return ps[0]


def setattr_(layer, prim, attr, val):
    sp = layer.GetPrimAtPath(prim)
    at = sp.attributes.get(attr)
    assert at is not None, (prim, attr)
    at.default = val


base = Sdf.Layer.FindOrOpen(str(pay / "base.usda"))
phys = Sdf.Layer.FindOrOpen(str(pay / "Physics" / "physics.usda"))
old_r = None
for sd, sx in (("L", 1.0), ("R", -1.0)):
    tp = P["toe_pad"]
    pp = one(base, f"{sd}_foot_toe_pad")
    c = tp["center"]
    setattr_(base, pp, "xformOp:translate", Gf.Vec3d((sx * c[0] - sx * P['outboard']) * M, c[1] * M, c[2] * M))
    setattr_(base, pp, "xformOp:scale", Gf.Vec3f(*(v * M for v in tp["size"])))
    h = tp["angle"] / 2
    setattr_(base, pp, "xformOp:orient", Gf.Quatf(math.cos(h), math.sin(h), 0.0, 0.0))
    for key, nm in (("sole", f"{sd}_foot_sole"), ("body", f"{sd}_foot_body")):
        pp = one(base, nm)
        c = P[key]["center"]
        setattr_(base, pp, "xformOp:translate", Gf.Vec3d((sx * c[0] - sx * P['outboard']) * M, c[1] * M, c[2] * M))
        setattr_(base, pp, "xformOp:scale", Gf.Vec3f(*(v * M for v in P[key]["size"])))
    for link, key, joint in ((f"{sd}_wheel", "axle_front", f"{sd}_wheel_axle"),
                             (f"{sd}_rear_wheel", "axle_rear", f"{sd}_rear_wheel_axle")):
        ax = P[key]
        lp = [p for p in prim_paths(base, link) if p.IsPrimPath() and p.GetParentPath().name == f"{sd}_foot"]
        assert len(lp) == 1, (link, lp)
        lp = lp[0]
        x0 = base.GetPrimAtPath(lp).attributes["xformOp:translate"].default[0]
        setattr_(base, lp, "xformOp:translate", Gf.Vec3d(x0, ax[1] * M, ax[2] * M))
        r = P["wheel_r"] * M
        for lr, sg in (("out", -1.0), ("in", 1.0)):
            sp = lp.AppendChild(f"{link}_{lr}")
            x_old = base.GetPrimAtPath(sp).attributes["xformOp:translate"].default[0]
            old_r = base.GetPrimAtPath(sp).attributes["radius"].default
            setattr_(base, sp, "xformOp:translate", Gf.Vec3d(math.copysign(P["wheel_x"] * M, x_old) - sx * P["outboard"] * M, 0, 0))
            setattr_(base, sp, "radius", r)
            setattr_(base, sp, "extent", [Gf.Vec3f(-r, -r, -r), Gf.Vec3f(r, r, r)])
        jp = one(phys, joint)
        lp0 = phys.GetPrimAtPath(jp).attributes["physics:localPos0"].default
        setattr_(phys, jp, "physics:localPos0", Gf.Vec3f(lp0[0], ax[1] * M, ax[2] * M))
        # wheel mass ∝ d² (same tyre width, solid PETG)
        mp = [p for p in prim_paths(phys, link) if p.IsPrimPath() and p.GetParentPath().name == f"{sd}_foot"]
        assert len(mp) == 1, (link, mp)
        mat = phys.GetPrimAtPath(mp[0]).attributes.get("physics:mass")
        if mat is not None:
            mat.default = float(mat.default) * (P["wheel_r"] * M / old_r) ** 2
base.Save()
phys.Save()

lines = [f"# foot variant {var['name']}", "", var.get("desc", ""), "",
         f"source USD: {src.relative_to(VD)}", "", "| item | value |", "|---|---|"]
for k in ("axle_front", "axle_rear", "wheel_r", "wheel_x", "pad_rear", "pad_tip", "switch_deg", "pad_recess",
          "sole_clearance", "outboard"):
    v = P[k]
    lines.append(f"| {k} | {tuple(round(x, 2) for x in v) if isinstance(v, tuple) else round(v, 3)} |")
ft = rb["geometry"]["foot"]
lines.append(f"| toe / heel / width | {ft['toe_length']} / {ft['heel_length']} / {ft['width']} |")
lines.append(f"| pad length / face | {ft['toe_pad']['length']} / {ft['toe_pad']['face_angle']} |")
(dst / "FOOT.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines))
print("wrote", dst)
