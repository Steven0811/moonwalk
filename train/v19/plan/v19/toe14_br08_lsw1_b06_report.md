# v19/toe14_br08_lsw1_b06: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-30 14:13)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.6, rise bias 0.8, soft switch [10.0, 1.0] on ['lower'], slack 0.5 mm. Samples every 0.02 s. Wall 18 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.6 mm; path target 11.1 mm
- planned path: margin min 13.4 mm (nominal lean), 11.2 mm (lean -1.5), 11.2 mm (lean 1.5)
- rise: margin min 13.4 / 11.2 / 11.3 mm (nominal / lean -1.5 / +1.5), pelvis y -10.3 … -2.1 mm
- slide: margin min 13.5 / 11.6 / 11.2 mm (nominal / lean -1.5 / +1.5), pelvis y -45.5 … -2.2 mm
- lower: margin min 17.6 / 16.1 / 17.9 mm (nominal / lean -1.5 / +1.5), pelvis y -49.3 … -45.7 mm
- flat: margin min 20.0 / 22.2 / 17.8 mm (nominal / lean -1.5 / +1.5), pelvis y -49.3 … -43.3 mm
- joint ranges (deg, first half): L_hip 4.7…18.9, L_knee 27.7…32.4, L_ankle 12.5…23.0, R_hip 2.8…27.3, R_knee 26.6…44.2, R_ankle 0.3…23.2
