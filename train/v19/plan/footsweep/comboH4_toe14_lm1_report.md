# footsweep/comboH4_toe14_lm1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean -1.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.0 mm. Samples every 0.02 s. Wall 71 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 10.0 mm
- planned path: margin min 12.0 mm (nominal lean), 10.0 mm (lean -2.5), 10.1 mm (lean 0.5)
- rise: margin min 12.5 / 10.0 / 10.6 mm (nominal / lean -1.5 / +1.5), pelvis y -8.0 … -2.0 mm
- slide: margin min 12.0 / 10.0 / 10.1 mm (nominal / lean -1.5 / +1.5), pelvis y -45.3 … -2.4 mm
- lower: margin min 15.8 / 14.2 / 17.3 mm (nominal / lean -1.5 / +1.5), pelvis y -48.3 … -45.4 mm
- flat: margin min 18.4 / 20.7 / 16.1 mm (nominal / lean -1.5 / +1.5), pelvis y -48.2 … -41.1 mm
- joint ranges (deg, first half): L_hip 3.3…18.2, L_knee 26.6…32.4, L_ankle 13.6…23.3, R_hip 1.1…26.9, R_knee 25.1…43.5, R_ankle 0.1…23.4
