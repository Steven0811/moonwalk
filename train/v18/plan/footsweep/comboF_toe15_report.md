# footsweep/comboF_toe15: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 18:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 15.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 22 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.7 mm; path target 11.2 mm
- planned path: margin min 13.7 mm (nominal lean), 11.3 mm (lean -1.5), 11.4 mm (lean 1.5)
- rise: margin min 13.8 / 11.3 / 11.5 mm (nominal / lean -1.5 / +1.5), pelvis y -9.5 … -2.9 mm
- slide: margin min 13.7 / 11.5 / 11.4 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -3.3 mm
- lower: margin min 19.4 / 17.8 / 20.8 mm (nominal / lean -1.5 / +1.5), pelvis y -51.1 … -50.6 mm
- flat: margin min 19.9 / 22.2 / 17.5 mm (nominal / lean -1.5 / +1.5), pelvis y -50.4 … -42.6 mm
- joint ranges (deg, first half): L_hip 4.2…18.6, L_knee 27.3…32.4, L_ankle 12.9…23.1, R_hip 2.2…28.7, R_knee 26.0…44.5, R_ankle -3.7…23.3
