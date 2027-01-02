# footsweep/comboC_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 11:17)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 27 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.2 mm; path target 11.7 mm
- planned path: margin min 14.1 mm (nominal lean), 11.7 mm (lean -1.5), 11.8 mm (lean 1.5)
- rise: margin min 14.1 / 11.7 / 11.8 mm (nominal / lean -1.5 / +1.5), pelvis y -9.1 … -4.2 mm
- slide: margin min 14.3 / 12.0 / 11.9 mm (nominal / lean -1.5 / +1.5), pelvis y -50.3 … -5.9 mm
- lower: margin min 18.0 / 16.4 / 19.2 mm (nominal / lean -1.5 / +1.5), pelvis y -51.2 … -50.4 mm
- flat: margin min 18.3 / 20.5 / 16.0 mm (nominal / lean -1.5 / +1.5), pelvis y -50.8 … -42.3 mm
- joint ranges (deg, first half): L_hip 4.0…18.5, L_knee 27.2…32.3, L_ankle 13.1…23.2, R_hip 1.6…26.0, R_knee 25.5…40.5, R_ankle -0.4…23.4
