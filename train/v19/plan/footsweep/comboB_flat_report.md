# footsweep/comboB_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:08)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 70 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 16.5 mm; path target 16.0 mm
- planned path: margin min 19.1 mm (nominal lean), 16.6 mm (lean -1.5), 16.5 mm (lean 1.5)
- rise: margin min 25.4 / 25.1 / 23.1 mm (nominal / lean -1.5 / +1.5), pelvis y -26.0 … -25.5 mm
- slide: margin min 19.1 / 16.6 / 16.5 mm (nominal / lean -1.5 / +1.5), pelvis y -57.6 … -26.0 mm
- lower: margin min 26.0 / 24.6 / 23.8 mm (nominal / lean -1.5 / +1.5), pelvis y -57.6 … -57.6 mm
- flat: margin min 26.0 / 24.5 / 23.8 mm (nominal / lean -1.5 / +1.5), pelvis y -57.9 … -57.6 mm
- joint ranges (deg, first half): L_hip 12.1…22.1, L_knee 25.2…32.4, L_ankle 3.1…19.7, R_hip 12.3…22.1, R_knee 25.7…32.4, R_ankle 3.7…19.6
