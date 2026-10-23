"""v5 step length and the constant-speed pelvis start that goes with it.

pelvis start (mm, relative to the support foot's flat position at slide_start) that maximises the worst static
margin for the O4 keyframe times and a constant-speed pelvis — cad/analysis GaitModel (read-only), 0.5 mm grid,
120 samples per cycle, hip height 174.3 mm, run 2026-10-09:

  step mm   pelvis start   min margin fore-aft / lateral   smallest knee   worst static torque p99 h/k/a
    40         16.0              14.1 / 13.8 mm               16.4 deg       0.050 / 0.065 / 0.061 N·m
    50         20.0              13.3 / 13.2 mm               12.8 deg       0.051 / 0.062 / 0.070 N·m
    60         23.5              11.9 / 12.9 mm                6.9 deg       0.052 / 0.059 / 0.075 N·m
    70          —                infeasible (knee 4.7 deg < 5 deg)
"""

PELVIS_START = {40.0: 16.0, 50.0: 20.0, 60.0: 23.5}


def pelvis_start_for(step_mm: float) -> float:
    if float(step_mm) not in PELVIS_START:
        raise KeyError(f"no checked pelvis start for step {step_mm} mm; have {sorted(PELVIS_START)} "
                       f"(or pass --pelvis-start)")
    return PELVIS_START[float(step_mm)]
