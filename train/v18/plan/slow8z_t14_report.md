# slow8z_t14: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 03:31)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support. Samples every 0.02 s. Wall 23 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 7.4 mm; path target 6.9 mm
- planned path: margin min 9.3 mm (nominal lean), 7.0 mm (lean -1.5), 7.0 mm (lean 1.5)
- rise: margin min 9.3 / 7.0 / 7.1 mm (nominal / lean -1.5 / +1.5), pelvis y -14.7 … -3.5 mm
- slide: margin min 9.3 / 7.1 / 7.0 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -3.5 mm
- lower: margin min 14.4 / 12.9 / 15.7 mm (nominal / lean -1.5 / +1.5), pelvis y -51.6 … -50.6 mm
- flat: margin min 17.4 / 19.7 / 15.2 mm (nominal / lean -1.5 / +1.5), pelvis y -51.6 … -47.7 mm
- joint ranges (deg, first half): L_hip 7.2…20.1, L_knee 29.4…32.4, L_ankle 10.2…22.3, R_hip 5.4…27.2, R_knee 28.7…41.7, R_ankle -4.2…22.6
