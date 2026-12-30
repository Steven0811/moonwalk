# footsweep/H4a20_toe14_br08_lsw1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 11:10)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, soft switch [10.0, 1.0] on ['lower'], slack 0.5 mm. Samples every 0.02 s. Wall 34 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.9 mm; path target 10.4 mm
- planned path: margin min 12.8 mm (nominal lean), 10.5 mm (lean -1.5), 10.5 mm (lean 1.5)
- rise: margin min 12.8 / 10.5 / 10.5 mm (nominal / lean -1.5 / +1.5), pelvis y -9.3 … -1.6 mm
- slide: margin min 12.8 / 10.8 / 10.5 mm (nominal / lean -1.5 / +1.5), pelvis y -46.6 … -1.8 mm
- lower: margin min 16.8 / 15.2 / 18.2 mm (nominal / lean -1.5 / +1.5), pelvis y -48.8 … -46.7 mm
- flat: margin min 19.3 / 21.6 / 17.0 mm (nominal / lean -1.5 / +1.5), pelvis y -48.8 … -42.4 mm
- joint ranges (deg, first half): L_hip 4.1…18.6, L_knee 27.2…32.4, L_ankle 13.0…23.1, R_hip 2.1…27.6, R_knee 26.1…44.2, R_ankle -0.2…23.3
