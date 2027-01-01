# footsweep/H4t48_toe14_br08: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 00:41)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, slack 0.5 mm. Samples every 0.02 s. Wall 34 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.7 mm; path target 9.2 mm
- planned path: margin min 11.7 mm (nominal lean), 9.7 mm (lean -1.5), 9.3 mm (lean 1.5)
- rise: margin min 11.7 / 9.9 / 9.5 mm (nominal / lean -1.5 / +1.5), pelvis y -11.1 … -3.1 mm
- slide: margin min 11.8 / 9.7 / 9.3 mm (nominal / lean -1.5 / +1.5), pelvis y -47.9 … -3.2 mm
- lower: margin min 15.5 / 13.9 / 17.0 mm (nominal / lean -1.5 / +1.5), pelvis y -50.2 … -48.0 mm
- flat: margin min 18.4 / 20.7 / 16.1 mm (nominal / lean -1.5 / +1.5), pelvis y -50.1 … -44.2 mm
- joint ranges (deg, first half): L_hip 5.1…19.1, L_knee 28.1…32.4, L_ankle 12.1…22.9, R_hip 3.3…27.7, R_knee 27.1…43.8, R_ankle -1.2…23.1
