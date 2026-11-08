"""Keyframe timing presets for v3 (fractions of the half cycle; positions stay the gait.yaml / phase-1 values).

Half cycle in gait.yaml (= v2): slide_start 0, slide_mid .25, slide_end .5, transfer .7, raise .85, swap_end 1.0:
half of every half cycle is spent on the role swap (slide_end -> swap_end), 1.0 s at a 4 s cycle.

  T1, T2    longer slide, shorter swap, same keyframe sequence (user item 2).
  O1, O2    as T but 'raise' dropped: after 'transfer' (both feet at the switch angle, the new support's pad already
            gripping) the old support goes flat while the new one rises to its toe at the same time, and the next
            slide starts `lead` s early while the old support finishes going flat (user item 1: overlap). These
            visit foot-state combinations (one foot between switch and flat, the other between switch and toe)
            that the phase-1 static analysis never checked; the simulated margin is their only check.
  O3        as O1 but the new support first rises to its full toe ('raise' kept at .93 for the foot states) before
            the old support drops below the switch angle, so a full pad is always down; the pelvis is not taken to
            the 'raise' value (+3.3 mm, the forward bump that rocked T1 / T2) but interpolates transfer -> swap_end.
Swap time at a 4 s cycle: v2 1.0 s, T1 0.6 s, T2 0.4 s, O1 0.5 s, O2 0.4 s, O3 0.5 s, O4 0.56 s (O3 with gentler transitions).
"""

PRESETS = {
    "v2": ({}, 0.0),
    "T1": ({"slide_mid": 0.35, "slide_end": 0.70, "transfer": 0.82, "raise": 0.91}, 0.0),
    "T2": ({"slide_mid": 0.40, "slide_end": 0.80, "transfer": 0.89, "raise": 0.945}, 0.0),
    "O1": ({"slide_mid": 0.375, "slide_end": 0.75, "transfer": 0.87, "raise": None}, 0.10),
    "O2": ({"slide_mid": 0.40, "slide_end": 0.80, "transfer": 0.90, "raise": None}, 0.10),
    "O3": ({"slide_mid": 0.375, "slide_end": 0.75, "transfer": 0.85, "raise": (0.93, "no_pelvis")}, 0.08),
    "O4": ({"slide_mid": 0.36, "slide_end": 0.72, "transfer": 0.83, "raise": (0.915, "no_pelvis")}, 0.08),
    "O4n": ({"slide_mid": 0.36, "slide_end": 0.72, "transfer": 0.83, "raise": (0.915, "no_pelvis")}, 0.0),  # v5: no lead
    "v2p": ({"raise": (0.85, "no_pelvis")}, 0.0),   # v5: v2 times (slow 1.0 s swap), pelvis free of the raise value
    # v7: longer slide, shorter (crisper) swap; same keyframe sequence, foot states and transition proportions as O4n
    # (transfer at 40 % and raise at 70 % of the swap), no slide lead
    "S80": ({"slide_mid": 0.40, "slide_end": 0.80, "transfer": 0.88, "raise": (0.94, "no_pelvis")}, 0.0),
    "S85": ({"slide_mid": 0.425, "slide_end": 0.85, "transfer": 0.91, "raise": (0.955, "no_pelvis")}, 0.0),
}


def preset(name: str):
    """(timing dict, slide lead s)"""
    if name not in PRESETS:
        raise KeyError(f"unknown timing preset {name!r}; choose from {list(PRESETS)}")
    return PRESETS[name]
