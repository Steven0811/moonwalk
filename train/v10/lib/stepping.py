"""v10 step length -> hip height and constant-speed pelvis start, per cad/v4 robot.

Read from the snapshot's cad/v4 phase-1B plan (snapshot/phase1.json; analysis/phase1b.py, 2.0 s cycle, step 40 mm,
O4n timing, LIPM CoM path with the ZMP >= 10 mm inside the support polygon and every pose reachable):
  H   = the plan's hip height
  p0  = the mean of the planned pelvis path minus its constant-speed drift (mm, relative to the support foot's flat
        position at slide_start); the controller's constant-speed pelvis follows this line
v9 typed these numbers in a table; v10 computes them from the snapshot so the five robots cannot drift from it.
"""
import json
from functools import lru_cache

import numpy as np

from .snapshot import SNAP, structure


@lru_cache(maxsize=None)
def _row(s: str) -> dict:
    d = json.loads((SNAP / "phase1.json").read_text())[s]
    pl = d["plan"]
    t, py = np.array(pl["t"]), np.array(pl["py"])
    th = d["cycle_time"] / 2
    return {"step": float(d["step"]), "H": float(d["H"]), "p0": float(np.mean(py + d["step"] / 2 * t / th))}


def _check(step_mm: float) -> dict:
    r = _row(structure())
    if abs(float(step_mm) - r["step"]) > 1e-6:
        raise KeyError(f"{structure()}: the cad/v4 plan is for step {r['step']} mm, not {step_mm}")
    return r


def pelvis_start_for(step_mm: float) -> float:
    return _check(step_mm)["p0"]


def hip_height_for(step_mm: float) -> float:
    return _check(step_mm)["H"]
