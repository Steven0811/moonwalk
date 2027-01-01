# flat8_b1.0: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 21:21)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 1.0, slack 0.5 mm. Samples every 0.02 s. Wall 15 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.0 mm; path target 11.5 mm
- planned path: margin min 13.9 mm (nominal lean), 12.5 mm (lean -1.5), 11.6 mm (lean 1.5)
- rise: margin min 17.5 / 19.7 / 15.3 mm (nominal / lean -1.5 / +1.5), pelvis y -25.1 … -17.1 mm
- slide: margin min 13.9 / 12.5 / 11.6 mm (nominal / lean -1.5 / +1.5), pelvis y -48.1 … -11.9 mm
- lower: margin min 17.9 / 20.2 / 15.7 mm (nominal / lean -1.5 / +1.5), pelvis y -56.9 … -48.6 mm
- flat: margin min 22.3 / 20.3 / 20.1 mm (nominal / lean -1.5 / +1.5), pelvis y -57.7 … -57.1 mm
- joint ranges (deg, first half): L_hip 4.3…22.0, L_knee 25.9…32.3, L_ankle 3.9…23.1, R_hip 5.3…22.0, R_knee 25.9…32.4, R_ankle 3.8…22.9
