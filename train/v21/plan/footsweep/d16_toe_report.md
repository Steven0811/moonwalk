# footsweep/d16_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:04)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 85 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.0 mm; path target 8.5 mm
- planned path: margin min 11.1 mm (nominal lean), 8.7 mm (lean -1.5), 8.5 mm (lean 1.5)
- rise: margin min 11.2 / 8.8 / 9.0 mm (nominal / lean -1.5 / +1.5), pelvis y -12.4 … -6.3 mm
- slide: margin min 11.1 / 8.7 / 8.5 mm (nominal / lean -1.5 / +1.5), pelvis y -52.3 … -6.7 mm
- lower: margin min 16.5 / 14.8 / 16.8 mm (nominal / lean -1.5 / +1.5), pelvis y -52.7 … -52.3 mm
- flat: margin min 16.3 / 18.6 / 14.1 mm (nominal / lean -1.5 / +1.5), pelvis y -52.3 … -45.4 mm
- joint ranges (deg, first half): L_hip 5.9…19.5, L_knee 28.6…32.3, L_ankle 11.4…22.7, R_hip 3.8…25.6, R_knee 27.4…38.8, R_ankle -2.6…23.0
