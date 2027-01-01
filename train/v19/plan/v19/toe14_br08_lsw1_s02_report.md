# v19/toe14_br08_lsw1_s02: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-30 14:14)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, soft switch [10.0, 1.0] on ['lower'], slack 0.2 mm. Samples every 0.02 s. Wall 18 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.6 mm; path target 11.4 mm
- planned path: margin min 13.6 mm (nominal lean), 11.5 mm (lean -1.5), 11.4 mm (lean 1.5)
- rise: margin min 13.6 / 11.5 / 11.4 mm (nominal / lean -1.5 / +1.5), pelvis y -9.8 … -2.5 mm
- slide: margin min 13.6 / 11.6 / 11.5 mm (nominal / lean -1.5 / +1.5), pelvis y -47.0 … -2.7 mm
- lower: margin min 17.2 / 15.7 / 18.7 mm (nominal / lean -1.5 / +1.5), pelvis y -49.3 … -47.1 mm
- flat: margin min 19.8 / 22.0 / 17.6 mm (nominal / lean -1.5 / +1.5), pelvis y -49.2 … -42.9 mm
- joint ranges (deg, first half): L_hip 4.4…18.7, L_knee 27.5…32.4, L_ankle 12.7…23.1, R_hip 2.5…27.7, R_knee 26.3…44.2, R_ankle -0.5…23.3
