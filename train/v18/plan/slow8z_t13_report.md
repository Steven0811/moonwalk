# slow8z_t13: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 03:31)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 13.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support. Samples every 0.02 s. Wall 23 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 7.3 mm; path target 6.8 mm
- planned path: margin min 9.3 mm (nominal lean), 6.8 mm (lean -1.5), 7.0 mm (lean 1.5)
- rise: margin min 9.3 / 6.8 / 7.5 mm (nominal / lean -1.5 / +1.5), pelvis y -15.1 … -4.2 mm
- slide: margin min 9.3 / 7.1 / 7.0 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -3.9 mm
- lower: margin min 14.4 / 12.9 / 15.7 mm (nominal / lean -1.5 / +1.5), pelvis y -51.6 … -50.6 mm
- flat: margin min 17.6 / 19.8 / 15.3 mm (nominal / lean -1.5 / +1.5), pelvis y -51.6 … -48.0 mm
- joint ranges (deg, first half): L_hip 7.3…20.2, L_knee 29.5…32.3, L_ankle 10.0…22.2, R_hip 5.8…26.6, R_knee 28.8…40.7, R_ankle -3.4…22.5
