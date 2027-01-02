# slow8z_b1.0_s3.0: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 19:14)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 1.0, slack 3.0 mm. Samples every 0.02 s. Wall 20 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.0 mm; path target 6.0 mm
- planned path: margin min 8.4 mm (nominal lean), 6.8 mm (lean -1.5), 6.1 mm (lean 1.5)
- rise: margin min 9.4 / 6.8 / 7.5 mm (nominal / lean -1.5 / +1.5), pelvis y -15.0 … -3.6 mm
- slide: margin min 8.4 / 10.7 / 6.1 mm (nominal / lean -1.5 / +1.5), pelvis y -40.5 … -1.8 mm
- lower: margin min 13.4 / 15.5 / 11.2 mm (nominal / lean -1.5 / +1.5), pelvis y -51.2 … -41.2 mm
- flat: margin min 17.6 / 19.8 / 15.3 mm (nominal / lean -1.5 / +1.5), pelvis y -51.3 … -47.9 mm
- joint ranges (deg, first half): L_hip -2.2…20.2, L_knee 21.2…32.4, L_ankle 10.0…23.6, R_hip 5.3…23.5, R_knee 28.9…38.7, R_ankle 1.9…22.5
