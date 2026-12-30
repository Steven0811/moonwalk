"""v11 gait plan per (step, cycle, swap timing): hip height, constant-speed pelvis start and the half-cycle keyframes.

Read from the snapshot's cad/v4 tempo sweep (snapshot/tempo.json; cad/v4 analysis/tempo.py: LIPM CoM path with the
ZMP >= 10 mm inside the support polygon, every pose reachable, knee 15–30° at the back of the slide), one plan per
robot, step length, cycle time and timing:
  H           = the plan's hip height
  p0          = the mean of the planned pelvis path minus its constant-speed drift (mm, relative to the support foot's
                flat position at slide_start); the controller's constant-speed pelvis follows this line
  half_cycle  = the keyframes (name, t, foot states A / B, B_y) of the timing: ff = flat-first swap (v10), tf =
                toe-first swap (v11: both feet on their toe pads at `raise`, then the old support goes flat)
v10 read one plan (step 40, 2.0 s, O4n) from phase1.json; v11 reads any planned combination and refuses others.
"""
import json
from functools import lru_cache

import numpy as np

from .snapshot import SNAP, structure

DEFAULT_CYCLE, DEFAULT_TIMING = 2.0, "O4n"


@lru_cache(maxsize=None)
def _plans(s: str) -> dict:
    out = {}
    for r in json.loads((SNAP / "tempo.json").read_text()):
        if r["var"] == s and "plan" in r:
            out[(float(r["step"]), float(r["cycle"]), r["timing"])] = r
    return out


def plan(step_mm: float, cycle_s: float = DEFAULT_CYCLE, timing: str = DEFAULT_TIMING) -> dict:
    key = (float(step_mm), round(float(cycle_s), 3), timing)
    P = _plans(structure())
    if key not in P:
        raise KeyError(f"{structure()}: no cad/v4 tempo plan for step {step_mm} mm, cycle {cycle_s} s, timing "
                       f"{timing!r}; planned: {sorted(P)}")
    r = P[key]
    t, py = np.array(r["plan"]["t"]), np.array(r["plan"]["py"])
    th = r["cycle"] / 2
    return {"step": r["step"], "cycle": r["cycle"], "H": float(r["H"]),
            "p0": float(np.mean(py + r["step"] / 2 * t / th)), "half_cycle": r["half_cycle"],
            "zmp_fa": r["zmp_fa"], "zmp_lat": r["zmp_lat"], "ok": r["ok"]}


def is_planned(timing: str) -> bool:
    """A timing name of the tempo sweep (its keyframes come from the plan, not from timing.py presets)."""
    return any(k[2] == timing for k in _plans(structure()))


def pelvis_start_for(step_mm: float, cycle_s: float = DEFAULT_CYCLE, timing: str = DEFAULT_TIMING) -> float:
    return plan(step_mm, cycle_s, timing)["p0"]


def hip_height_for(step_mm: float, cycle_s: float = DEFAULT_CYCLE, timing: str = DEFAULT_TIMING) -> float:
    return plan(step_mm, cycle_s, timing)["H"]


def resolve(timing: str, step_mm: float, cycle_s: float | None):
    """(timing override dict, slide lead s, plan_timing, pelvis start p0) for GaitFSM: a planned timing brings its own
    keyframes from the tempo plan; any other name is a timing.py preset applied to the gait.yaml keyframes, with the
    hip height and pelvis start of the O4n plan at this step and cycle."""
    from .timing import preset
    T = cycle_s or DEFAULT_CYCLE
    if is_planned(timing):
        return {}, 0.0, timing, pelvis_start_for(step_mm, T, timing)
    tim, lead = preset(timing)
    return tim, lead, None, pelvis_start_for(step_mm, T, DEFAULT_TIMING)
