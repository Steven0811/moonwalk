# footsweep/ra22_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:06)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 225 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.4 mm; path target 10.9 mm
- planned path: margin min 13.3 mm (nominal lean), 10.9 mm (lean -1.5), 11.0 mm (lean 1.5)
- rise: margin min 13.3 / 10.9 / 11.1 mm (nominal / lean -1.5 / +1.5), pelvis y -14.1 … -9.8 mm
- slide: margin min 13.5 / 11.4 / 11.0 mm (nominal / lean -1.5 / +1.5), pelvis y -55.7 … -11.2 mm
- lower: margin min 18.1 / 16.5 / 18.6 mm (nominal / lean -1.5 / +1.5), pelvis y -55.8 … -55.0 mm
- flat: margin min 17.3 / 19.5 / 15.0 mm (nominal / lean -1.5 / +1.5), pelvis y -54.9 … -47.2 mm
- joint ranges (deg, first half): L_hip 6.9…19.9, L_knee 29.3…32.4, L_ankle 10.5…22.4, R_hip 5.1…26.1, R_knee 27.2…38.7, R_ankle -5.1…22.7
