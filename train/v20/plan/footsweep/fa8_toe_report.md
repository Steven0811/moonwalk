# footsweep/fa8_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:05)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 160 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 4.6 mm; path target 4.1 mm
- planned path: margin min 6.6 mm (nominal lean), 4.1 mm (lean -1.5), 4.3 mm (lean 1.5)
- rise: margin min 6.6 / 4.1 / 5.0 mm (nominal / lean -1.5 / +1.5), pelvis y -19.9 … -8.7 mm
- slide: margin min 6.6 / 4.3 / 4.3 mm (nominal / lean -1.5 / +1.5), pelvis y -55.0 … -7.9 mm
- lower: margin min 12.7 / 11.2 / 13.2 mm (nominal / lean -1.5 / +1.5), pelvis y -55.0 … -54.7 mm
- flat: margin min 14.9 / 17.1 / 12.6 mm (nominal / lean -1.5 / +1.5), pelvis y -54.6 … -52.7 mm
- joint ranges (deg, first half): L_hip 9.8…21.2, L_knee 28.4…32.4, L_ankle 7.2…21.1, R_hip 7.5…24.6, R_knee 27.5…36.3, R_ankle -5.9…21.3
