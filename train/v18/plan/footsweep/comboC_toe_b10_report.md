# footsweep/comboC_toe_b10: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 15:33)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 1.0, slack 0.5 mm. Samples every 0.02 s. Wall 27 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.2 mm; path target 11.7 mm
- planned path: margin min 14.1 mm (nominal lean), 11.7 mm (lean -1.5), 11.9 mm (lean 1.5)
- rise: margin min 14.1 / 11.7 / 11.9 mm (nominal / lean -1.5 / +1.5), pelvis y -9.2 … -4.2 mm
- slide: margin min 14.1 / 11.8 / 11.9 mm (nominal / lean -1.5 / +1.5), pelvis y -42.4 … -5.5 mm
- lower: margin min 17.7 / 16.5 / 15.5 mm (nominal / lean -1.5 / +1.5), pelvis y -51.1 … -43.0 mm
- flat: margin min 18.3 / 20.6 / 16.1 mm (nominal / lean -1.5 / +1.5), pelvis y -51.0 … -42.4 mm
- joint ranges (deg, first half): L_hip 0.9…18.5, L_knee 24.4…32.3, L_ankle 13.0…23.5, R_hip 1.6…24.5, R_knee 25.6…40.5, R_ankle 2.7…23.4
