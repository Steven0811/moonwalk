# footsweep/comboG_toe15: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 18:34)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 15.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 19 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.7 mm; path target 10.2 mm
- planned path: margin min 12.6 mm (nominal lean), 10.3 mm (lean -1.5), 10.4 mm (lean 1.5)
- rise: margin min 12.9 / 10.3 / 10.6 mm (nominal / lean -1.5 / +1.5), pelvis y -10.8 … -3.8 mm
- slide: margin min 12.6 / 10.6 / 10.4 mm (nominal / lean -1.5 / +1.5), pelvis y -48.7 … -4.0 mm
- lower: margin min 16.5 / 15.0 / 17.9 mm (nominal / lean -1.5 / +1.5), pelvis y -50.2 … -48.8 mm
- flat: margin min 19.0 / 21.2 / 16.8 mm (nominal / lean -1.5 / +1.5), pelvis y -50.1 … -43.8 mm
- joint ranges (deg, first half): L_hip 5.0…19.0, L_knee 27.9…32.4, L_ankle 12.3…23.0, R_hip 3.2…28.3, R_knee 26.9…44.5, R_ankle -2.6…23.2
