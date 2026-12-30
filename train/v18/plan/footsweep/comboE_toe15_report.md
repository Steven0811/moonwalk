# footsweep/comboE_toe15: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 18:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 15.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 30 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.2 mm; path target 10.7 mm
- planned path: margin min 13.3 mm (nominal lean), 11.0 mm (lean -1.5), 10.8 mm (lean 1.5)
- rise: margin min 13.3 / 11.0 / 11.1 mm (nominal / lean -1.5 / +1.5), pelvis y -9.9 … -3.3 mm
- slide: margin min 13.3 / 11.1 / 10.8 mm (nominal / lean -1.5 / +1.5), pelvis y -49.6 … -3.6 mm
- lower: margin min 18.0 / 16.5 / 19.6 mm (nominal / lean -1.5 / +1.5), pelvis y -50.6 … -49.7 mm
- flat: margin min 19.4 / 21.7 / 17.1 mm (nominal / lean -1.5 / +1.5), pelvis y -50.2 … -43.0 mm
- joint ranges (deg, first half): L_hip 4.4…18.7, L_knee 27.5…32.4, L_ankle 12.7…23.1, R_hip 2.5…28.6, R_knee 26.3…44.5, R_ankle -3.1…23.3
