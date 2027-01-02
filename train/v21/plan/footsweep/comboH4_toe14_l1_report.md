# footsweep/comboH4_toe14_l1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:05)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 1.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.0 mm. Samples every 0.02 s. Wall 19 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 10.0 mm
- planned path: margin min 12.0 mm (nominal lean), 10.0 mm (lean -0.5), 10.0 mm (lean 2.5)
- rise: margin min 12.5 / 10.1 / 10.2 mm (nominal / lean -1.5 / +1.5), pelvis y -13.6 … -7.5 mm
- slide: margin min 12.0 / 10.0 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -51.2 … -7.6 mm
- lower: margin min 15.9 / 14.3 / 17.3 mm (nominal / lean -1.5 / +1.5), pelvis y -52.9 … -51.3 mm
- flat: margin min 18.1 / 20.4 / 15.8 mm (nominal / lean -1.5 / +1.5), pelvis y -52.8 … -46.6 mm
- joint ranges (deg, first half): L_hip 6.6…19.8, L_knee 29.1…32.4, L_ankle 10.8…22.5, R_hip 5.0…28.3, R_knee 28.3…43.5, R_ankle -3.3…22.8
