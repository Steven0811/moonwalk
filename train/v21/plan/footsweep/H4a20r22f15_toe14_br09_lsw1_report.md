# footsweep/H4a20r22f15_toe14_br09_lsw1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 17:00)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.9, soft switch [10.0, 1.0] on ['lower'], slack 0.5 mm. Samples every 0.02 s. Wall 31 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.5 mm; path target 11.0 mm
- planned path: margin min 13.5 mm (nominal lean), 11.5 mm (lean -1.5), 11.2 mm (lean 1.5)
- rise: margin min 13.5 / 11.6 / 11.2 mm (nominal / lean -1.5 / +1.5), pelvis y -10.1 … -3.0 mm
- slide: margin min 13.5 / 11.5 / 11.2 mm (nominal / lean -1.5 / +1.5), pelvis y -47.5 … -3.2 mm
- lower: margin min 17.2 / 15.6 / 18.6 mm (nominal / lean -1.5 / +1.5), pelvis y -49.6 … -47.6 mm
- flat: margin min 19.7 / 22.0 / 17.4 mm (nominal / lean -1.5 / +1.5), pelvis y -49.5 … -43.2 mm
- joint ranges (deg, first half): L_hip 4.6…18.8, L_knee 27.6…32.4, L_ankle 12.6…23.0, R_hip 2.8…27.8, R_knee 26.5…44.2, R_ankle -0.7…23.3
