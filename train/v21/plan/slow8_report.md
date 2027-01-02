# slow8: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 02:03)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean -3.4 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support. Samples every 0.02 s. Wall 18 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 8.9 mm; path target 8.4 mm
- planned path: margin min 10.9 mm (nominal lean), 8.5 mm (lean -4.9), 8.6 mm (lean -1.9)
- rise: margin min 10.9 / 8.5 / 8.7 mm (nominal / lean -1.5 / +1.5), pelvis y -3.0 … 4.9 mm
- slide: margin min 11.1 / 8.6 / 8.6 mm (nominal / lean -1.5 / +1.5), pelvis y -42.8 … 4.1 mm
- lower: margin min 15.6 / 13.9 / 17.0 mm (nominal / lean -1.5 / +1.5), pelvis y -45.1 … -42.9 mm
- flat: margin min 17.0 / 19.3 / 14.8 mm (nominal / lean -1.5 / +1.5), pelvis y -45.0 … -36.3 mm
- joint ranges (deg, first half): L_hip 0.1…16.5, L_knee 23.6…32.4, L_ankle 15.8…23.6, R_hip -4.0…23.4, R_knee 19.8…38.7, R_ankle 2.5…23.6
