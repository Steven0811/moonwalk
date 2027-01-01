# footsweep/wide54_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:04)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 83 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.2 mm; path target 9.7 mm
- planned path: margin min 12.3 mm (nominal lean), 9.8 mm (lean -1.5), 9.7 mm (lean 1.5)
- rise: margin min 12.5 / 9.9 / 10.5 mm (nominal / lean -1.5 / +1.5), pelvis y -11.0 … -4.4 mm
- slide: margin min 12.3 / 9.8 / 9.7 mm (nominal / lean -1.5 / +1.5), pelvis y -53.6 … -4.7 mm
- lower: margin min 20.2 / 18.5 / 19.9 mm (nominal / lean -1.5 / +1.5), pelvis y -53.6 … -52.0 mm
- flat: margin min 18.2 / 20.4 / 15.9 mm (nominal / lean -1.5 / +1.5), pelvis y -51.8 … -44.1 mm
- joint ranges (deg, first half): L_hip 5.1…19.1, L_knee 28.0…32.3, L_ankle 12.2…22.9, R_hip 2.8…25.8, R_knee 26.6…38.7, R_ankle -3.7…23.2
