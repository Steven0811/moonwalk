"""v18 stage 2: dump per-link mass / CoM and joint frames of the snapshot USD (after the mass override) for the
pure-numpy static model (lib/static_model.py). Plain pxr: run with ~/Desktop/IsaacLab/_isaac_sim/python.sh."""
import json, sys
from pathlib import Path
from pxr import Usd, UsdPhysics
VD = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VD))
import os; os.environ.setdefault("MOONWALK_STRUCTURE", "r1")
from lib.snapshot import usd_path
st = Usd.Stage.Open(usd_path("wheel"))
links, joints = {}, {}
for p in Usd.PrimRange(st.GetPseudoRoot(), Usd.PrimAllPrimsPredicate):
    if p.HasAPI(UsdPhysics.MassAPI) and p.HasAPI(UsdPhysics.RigidBodyAPI):
        m = UsdPhysics.MassAPI(p)
        links[p.GetName()] = {"mass": m.GetMassAttr().Get(), "com": list(m.GetCenterOfMassAttr().Get())}
    if p.IsA(UsdPhysics.RevoluteJoint):
        j = UsdPhysics.RevoluteJoint(p)
        joints[p.GetName()] = {"body0": str(j.GetBody0Rel().GetTargets()[0]).split("/")[-1],
                               "body1": str(j.GetBody1Rel().GetTargets()[0]).split("/")[-1],
                               "pos0": list(j.GetLocalPos0Attr().Get()), "pos1": list(j.GetLocalPos1Attr().Get()),
                               "rot0": list(j.GetLocalRot0Attr().Get().imaginary) + [j.GetLocalRot0Attr().Get().real],
                               "axis": j.GetAxisAttr().Get()}
out = VD / "runs" / "static_model" / "links.json"
json.dump({"usd": usd_path("wheel"), "links": links, "joints": joints}, open(out, "w"), indent=1)
print(json.dumps(links, indent=0)); print(json.dumps(joints, indent=0)[:3000])
