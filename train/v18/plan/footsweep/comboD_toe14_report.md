# footsweep/comboD_toe14: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 17:43)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 17 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.5 mm; path target 12.0 mm
- planned path: margin min 14.4 mm (nominal lean), 12.2 mm (lean -1.5), 12.3 mm (lean 1.5)
- rise: margin min 14.6 / 12.2 / 12.4 mm (nominal / lean -1.5 / +1.5), pelvis y -8.5 … -2.0 mm
- slide: margin min 14.4 / 12.4 / 12.3 mm (nominal / lean -1.5 / +1.5), pelvis y -50.8 … -2.5 mm
- lower: margin min 20.1 / 18.6 / 21.5 mm (nominal / lean -1.5 / +1.5), pelvis y -51.2 … -50.2 mm
- flat: margin min 20.5 / 22.7 / 18.2 mm (nominal / lean -1.5 / +1.5), pelvis y -50.0 … -41.7 mm
- joint ranges (deg, first half): L_hip 3.6…18.3, L_knee 26.9…32.3, L_ankle 13.3…23.2, R_hip 1.4…28.2, R_knee 25.4…43.5, R_ankle -3.0…23.4
