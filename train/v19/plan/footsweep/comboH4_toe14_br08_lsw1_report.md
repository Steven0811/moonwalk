# footsweep/comboH4_toe14_br08_lsw1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 11:10)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, soft switch [10.0, 1.0] on ['lower'], slack 0.5 mm. Samples every 0.02 s. Wall 33 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 9.5 mm
- planned path: margin min 12.0 mm (nominal lean), 9.7 mm (lean -1.5), 9.6 mm (lean 1.5)
- rise: margin min 12.0 / 9.7 / 9.7 mm (nominal / lean -1.5 / +1.5), pelvis y -11.4 … -3.5 mm
- slide: margin min 12.0 / 9.9 / 9.6 mm (nominal / lean -1.5 / +1.5), pelvis y -48.5 … -3.6 mm
- lower: margin min 15.9 / 14.3 / 17.5 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -48.6 mm
- flat: margin min 18.6 / 20.9 / 16.3 mm (nominal / lean -1.5 / +1.5), pelvis y -50.4 … -44.5 mm
- joint ranges (deg, first half): L_hip 5.3…19.2, L_knee 28.2…32.4, L_ankle 11.9…22.9, R_hip 3.6…27.7, R_knee 27.2…43.5, R_ankle -1.7…23.1
