"""v9 step length -> hip height and constant-speed pelvis start, per cad/v3 structure.

From the cad/v3 phase-1B fast-gait plan (snapshot/phase1.json; analysis/phase1b.py, 2.0 s cycle, step 40 mm, O4n,
LIPM CoM path with the ZMP >= 10 mm inside the support polygon and every pose reachable):
  H   = the plan's hip height
  p0  = the mean of the planned pelvis path minus its constant-speed drift (mm, relative to the support foot's flat
        position at slide_start); the plan stays within the given band of that line, so the controller's
        constant-speed pelvis is a close approximation of it

  struct  step   H [mm]  p0 [mm]  planned pelvis - drift [mm]  planned ZMP margin fa / lat [mm]
  fwf9      40   169.0    44.35   42.1 … 46.7                  12.0 / 13.4
  fwf14     40   165.0    52.42   50.1 … 55.7                  12.0 / 12.6
  fwf19     40   159.0    64.25   60.3 … 67.2                  11.7 / 11.8
"""
from .snapshot import structure

TABLE = {"fwf9": {"40.0": {"H": 169.0, "p0": 44.35}},
         "fwf14": {"40.0": {"H": 165.0, "p0": 52.42}},
         "fwf19": {"40.0": {"H": 159.0, "p0": 64.25}}}


def _row(step_mm: float) -> dict:
    tab = TABLE[structure()]
    key = str(float(step_mm))
    if key not in tab:
        raise KeyError(f"no planned hip height / pelvis start for {structure()} step {step_mm} mm; have {sorted(tab)}")
    return tab[key]


def pelvis_start_for(step_mm: float) -> float:
    return _row(step_mm)["p0"]


def hip_height_for(step_mm: float) -> float:
    return _row(step_mm)["H"]
