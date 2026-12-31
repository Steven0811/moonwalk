# footsweep/H4a22r22p13_toe14_br08_lsw1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 11:10)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, soft switch [10.0, 1.0] on ['lower'], slack 0.5 mm. Samples every 0.02 s. Wall 34 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.5 mm; path target 12.0 mm
- planned path: margin min 14.5 mm (nominal lean), 12.2 mm (lean -1.5), 12.2 mm (lean 1.5)
- rise: margin min 14.5 / 12.2 / 12.2 mm (nominal / lean -1.5 / +1.5), pelvis y -8.3 … -1.5 mm
- slide: margin min 14.6 / 12.5 / 12.2 mm (nominal / lean -1.5 / +1.5), pelvis y -45.5 … -1.8 mm
- lower: margin min 18.2 / 16.6 / 19.3 mm (nominal / lean -1.5 / +1.5), pelvis y -47.9 … -45.6 mm
- flat: margin min 20.6 / 22.9 / 18.3 mm (nominal / lean -1.5 / +1.5), pelvis y -47.9 … -41.4 mm
- joint ranges (deg, first half): L_hip 3.5…18.3, L_knee 26.8…32.4, L_ankle 13.4…23.3, R_hip 1.6…27.6, R_knee 25.5…44.8, R_ankle 0.6…23.4
