# slow12z: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 22:19)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.9), ('slide', 3.75), ('lower', 0.75), ('flat', 0.6)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 27 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.0 mm; path target 8.5 mm
- planned path: margin min 11.1 mm (nominal lean), 8.5 mm (lean -1.5), 8.5 mm (lean 1.5)
- rise: margin min 11.1 / 8.5 / 9.4 mm (nominal / lean -1.5 / +1.5), pelvis y -14.6 … -6.7 mm
- slide: margin min 11.1 / 8.7 / 8.5 mm (nominal / lean -1.5 / +1.5), pelvis y -52.1 … -8.1 mm
- lower: margin min 16.5 / 14.8 / 16.6 mm (nominal / lean -1.5 / +1.5), pelvis y -53.2 … -51.9 mm
- flat: margin min 17.4 / 19.7 / 15.2 mm (nominal / lean -1.5 / +1.5), pelvis y -53.4 … -47.7 mm
- joint ranges (deg, first half): L_hip 7.2…20.1, L_knee 29.4…32.4, L_ankle 10.3…22.3, R_hip 3.8…25.6, R_knee 27.6…38.7, R_ankle -2.8…22.9
