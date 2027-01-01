# footsweep/comboH5_toe15: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 19:38)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 15.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 28 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.8 mm; path target 9.3 mm
- planned path: margin min 12.0 mm (nominal lean), 9.5 mm (lean -1.5), 9.5 mm (lean 1.5)
- rise: margin min 12.1 / 9.5 / 9.8 mm (nominal / lean -1.5 / +1.5), pelvis y -11.7 … -4.4 mm
- slide: margin min 12.0 / 9.8 / 9.5 mm (nominal / lean -1.5 / +1.5), pelvis y -48.2 … -4.4 mm
- lower: margin min 15.6 / 14.0 / 17.1 mm (nominal / lean -1.5 / +1.5), pelvis y -50.4 … -48.3 mm
- flat: margin min 18.5 / 20.8 / 16.2 mm (nominal / lean -1.5 / +1.5), pelvis y -50.4 … -44.7 mm
- joint ranges (deg, first half): L_hip 5.5…19.3, L_knee 28.3…32.4, L_ankle 11.8…22.8, R_hip 3.8…28.2, R_knee 27.4…44.5, R_ankle -2.4…23.1
