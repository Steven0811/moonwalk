# slow8_nom: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 01:56)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.7), ('slide', 2.6), ('lower', 0.7)] s per half, body lean -3.4 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support. 40 samples per stage. Wall 3 s.

- best achievable margin, smallest over the samples (bottleneck, nominal lean): 11.5 mm; path target 11.0 mm
- planned path: margin min 11.0 mm (nominal lean), 8.5 mm (lean -4.9), 8.5 mm (lean -1.9)
- rise: margin min 11.1 / 8.5 / 9.5 mm (nominal / lean -1.5 / +1.5), pelvis y -8.3 … 5.4 mm
- slide: margin min 11.0 / 8.5 / 8.5 mm (nominal / lean -1.5 / +1.5), pelvis y -39.8 … 0.8 mm
- lower: margin min 16.5 / 14.8 / 15.6 mm (nominal / lean -1.5 / +1.5), pelvis y -42.9 … -38.9 mm
- joint ranges (deg, first half): L_hip 1.8…18.3, L_knee 25.3…32.3, L_ankle 13.4…23.5, R_hip -6.2…22.6, R_knee 17.2…38.7, R_ankle 3.9…23.4
