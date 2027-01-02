# footsweep/comboA_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:06)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 230 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 7.4 mm; path target 6.9 mm
- planned path: margin min 9.3 mm (nominal lean), 7.1 mm (lean -1.5), 7.1 mm (lean 1.5)
- rise: margin min 9.3 / 7.1 / 7.1 mm (nominal / lean -1.5 / +1.5), pelvis y -14.0 … -3.0 mm
- slide: margin min 9.3 / 7.2 / 7.1 mm (nominal / lean -1.5 / +1.5), pelvis y -50.0 … -3.1 mm
- lower: margin min 14.3 / 12.7 / 15.8 mm (nominal / lean -1.5 / +1.5), pelvis y -51.6 … -50.0 mm
- flat: margin min 17.1 / 19.3 / 14.9 mm (nominal / lean -1.5 / +1.5), pelvis y -51.6 … -47.0 mm
- joint ranges (deg, first half): L_hip 6.8…19.9, L_knee 29.2…32.3, L_ankle 10.6…22.4, R_hip 4.0…26.7, R_knee 28.0…41.4, R_ankle -0.2…22.8
