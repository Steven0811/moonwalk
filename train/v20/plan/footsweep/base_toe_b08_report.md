# footsweep/base_toe_b08: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 15:31)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.8, slack 0.5 mm. Samples every 0.02 s. Wall 30 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.0 mm; path target 8.5 mm
- planned path: margin min 11.0 mm (nominal lean), 8.5 mm (lean -1.5), 8.8 mm (lean 1.5)
- rise: margin min 11.0 / 8.5 / 8.8 mm (nominal / lean -1.5 / +1.5), pelvis y -12.9 … -6.2 mm
- slide: margin min 11.0 / 8.7 / 8.8 mm (nominal / lean -1.5 / +1.5), pelvis y -47.2 … -6.2 mm
- lower: margin min 16.5 / 14.8 / 14.3 mm (nominal / lean -1.5 / +1.5), pelvis y -52.6 … -47.6 mm
- flat: margin min 16.6 / 18.8 / 14.4 mm (nominal / lean -1.5 / +1.5), pelvis y -52.6 … -46.0 mm
- joint ranges (deg, first half): L_hip 5.1…19.6, L_knee 28.0…32.3, L_ankle 11.2…22.9, R_hip 4.1…24.7, R_knee 27.6…38.7, R_ankle -0.6…22.9
