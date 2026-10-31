"""v8 step length -> hip height and constant-speed pelvis start, per cad/v2 structure.

For each structure and step: the hip height H (1 mm grid, 160-175) and pelvis start (mm, relative to the support
foot's flat position at slide_start) that maximise the worst static margin for the O4n keyframe times and a
constant-speed pelvis, with the knee >= 15° everywhere (the controller's IK reaches at most 99.5 % of the leg, i.e. knee >= ~11.5°; a
first table at the snapshot's hip height left the knee at 6-7° and the slider out of reach).
cad/v2 analysis GaitModel (read-only), 4-s cycle, 120 samples per half cycle, run 2026-10-30:

  struct  step   H [mm]  pelvis start  worst margin [mm]  smallest knee   worst static torque p99 h/k/a [N·m]
  fw4      16   171.0   +35.00       14.1         27.2       0.047 / 0.059 / 0.115
  fw4      24   172.0   +40.00       13.9         16.8       0.046 / 0.055 / 0.120
  fw4      32   171.0   +43.00       13.6         15.3       0.045 / 0.055 / 0.124
  fw4      40   171.0   +42.00       10.7         15.2       0.042 / 0.059 / 0.121
  fw4      50   171.0   +40.50        6.9         15.4       0.046 / 0.064 / 0.116
  fw9      16   172.0   +40.00       12.3         18.4       0.043 / 0.049 / 0.121
  fw9      24   171.0   +44.00       12.5         15.5       0.042 / 0.050 / 0.126
  fw9      32   171.0   +43.00        9.7         15.3       0.039 / 0.053 / 0.124
  fw9      40   171.0   +42.00        6.8         15.2       0.040 / 0.058 / 0.121
  fw9      50   171.0   +41.00        3.2         14.5       0.056 / 0.064 / 0.117
  fw14     16   171.0   +43.75       10.7         17.7       0.039 / 0.045 / 0.127
  fw14     24   171.0   +44.00        8.6         15.5       0.037 / 0.047 / 0.126
  fw14     32   171.0   +43.00        5.7         15.3       0.044 / 0.052 / 0.124
  fw14     40   171.0   +42.00        2.8         15.2       0.060 / 0.057 / 0.121
  fw14     50   171.0   +41.00       CoM outside         14.5       0.072 / 0.061 / 0.117
"""
from .snapshot import structure

TABLE = {"fw4": {"16.0": {"H": 171.0, "p0": 35.0}, "24.0": {"H": 172.0, "p0": 40.0}, "32.0": {"H": 171.0, "p0": 43.0}, "40.0": {"H": 171.0, "p0": 42.0}, "50.0": {"H": 171.0, "p0": 40.5}}, "fw9": {"16.0": {"H": 172.0, "p0": 40.0}, "24.0": {"H": 171.0, "p0": 44.0}, "32.0": {"H": 171.0, "p0": 43.0}, "40.0": {"H": 171.0, "p0": 42.0}, "50.0": {"H": 171.0, "p0": 41.0}}, "fw14": {"16.0": {"H": 171.0, "p0": 43.75}, "24.0": {"H": 171.0, "p0": 44.0}, "32.0": {"H": 171.0, "p0": 43.0}, "40.0": {"H": 171.0, "p0": 42.0}, "50.0": {"H": 171.0, "p0": 41.0}}}


def _row(step_mm: float) -> dict:
    tab = TABLE[structure()]
    key = str(float(step_mm))
    if key not in tab:
        raise KeyError(f"no checked hip height / pelvis start for {structure()} step {step_mm} mm; have {sorted(tab)}")
    return tab[key]


def pelvis_start_for(step_mm: float) -> float:
    return _row(step_mm)["p0"]


def hip_height_for(step_mm: float) -> float:
    return _row(step_mm)["H"]
