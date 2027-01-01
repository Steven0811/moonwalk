# footsweep/pad14_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:06)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 230 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.0 mm; path target 8.5 mm
- planned path: margin min 11.1 mm (nominal lean), 8.5 mm (lean -1.5), 8.8 mm (lean 1.5)
- rise: margin min 11.1 / 8.5 / 9.1 mm (nominal / lean -1.5 / +1.5), pelvis y -12.8 … -6.7 mm
- slide: margin min 11.2 / 8.6 / 8.8 mm (nominal / lean -1.5 / +1.5), pelvis y -52.4 … -7.0 mm
- lower: margin min 16.5 / 14.8 / 16.8 mm (nominal / lean -1.5 / +1.5), pelvis y -52.7 … -52.4 mm
- flat: margin min 16.5 / 18.8 / 14.3 mm (nominal / lean -1.5 / +1.5), pelvis y -52.4 … -45.8 mm
- joint ranges (deg, first half): L_hip 6.1…19.6, L_knee 28.8…32.4, L_ankle 11.2…22.6, R_hip 4.1…25.5, R_knee 27.6…38.5, R_ankle -3.1…22.9
