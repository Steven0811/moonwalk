# footsweep/fa8_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 115 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 8.9 mm; path target 8.4 mm
- planned path: margin min 11.6 mm (nominal lean), 9.0 mm (lean -1.5), 9.1 mm (lean 1.5)
- rise: margin min 17.3 / 19.5 / 15.1 mm (nominal / lean -1.5 / +1.5), pelvis y -26.9 … -26.4 mm
- slide: margin min 11.6 / 9.0 / 9.1 mm (nominal / lean -1.5 / +1.5), pelvis y -58.8 … -26.9 mm
- lower: margin min 18.0 / 19.7 / 15.7 mm (nominal / lean -1.5 / +1.5), pelvis y -58.7 … -58.5 mm
- flat: margin min 18.0 / 19.5 / 15.7 mm (nominal / lean -1.5 / +1.5), pelvis y -58.9 … -58.5 mm
- joint ranges (deg, first half): L_hip 12.6…22.2, L_knee 24.3…32.4, L_ankle 2.0…19.4, R_hip 12.8…22.1, R_knee 25.1…32.4, R_ankle 3.0…19.2
