# footsweep/fa20_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:17)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 857 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.2 mm; path target 10.7 mm
- planned path: margin min 13.1 mm (nominal lean), 10.8 mm (lean -1.5), 10.9 mm (lean 1.5)
- rise: margin min 13.1 / 10.8 / 10.9 mm (nominal / lean -1.5 / +1.5), pelvis y -3.0 … 1.8 mm
- slide: margin min 13.3 / 10.9 / 10.9 mm (nominal / lean -1.5 / +1.5), pelvis y -45.9 … -1.7 mm
- lower: margin min 17.2 / 15.6 / 18.4 mm (nominal / lean -1.5 / +1.5), pelvis y -47.2 … -46.0 mm
- flat: margin min 17.1 / 19.3 / 14.8 mm (nominal / lean -1.5 / +1.5), pelvis y -46.8 … -36.3 mm
- joint ranges (deg, first half): L_hip 0.1…16.4, L_knee 23.6…32.4, L_ankle 15.8…23.6, R_hip -3.0…25.4, R_knee 20.7…41.0, R_ankle 2.0…23.5
