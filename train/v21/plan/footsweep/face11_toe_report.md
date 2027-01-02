# footsweep/face11_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 237 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 7.4 mm; path target 6.9 mm
- planned path: margin min 9.2 mm (nominal lean), 6.9 mm (lean -1.5), 7.0 mm (lean 1.5)
- rise: margin min 9.2 / 6.9 / 7.0 mm (nominal / lean -1.5 / +1.5), pelvis y -14.2 … -3.0 mm
- slide: margin min 9.2 / 7.1 / 7.0 mm (nominal / lean -1.5 / +1.5), pelvis y -50.1 … -3.0 mm
- lower: margin min 14.2 / 12.7 / 15.7 mm (nominal / lean -1.5 / +1.5), pelvis y -51.5 … -50.1 mm
- flat: margin min 17.2 / 19.4 / 14.9 mm (nominal / lean -1.5 / +1.5), pelvis y -51.5 … -47.2 mm
- joint ranges (deg, first half): L_hip 6.9…19.9, L_knee 29.3…32.4, L_ankle 10.5…22.4, R_hip 4.4…26.7, R_knee 28.2…41.4, R_ankle -0.4…22.7
