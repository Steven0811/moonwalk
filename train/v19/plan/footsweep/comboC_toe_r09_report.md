# footsweep/comboC_toe_r09: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 16:21)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.9), ('slide', 2.2), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 20 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.1 mm; path target 11.6 mm
- planned path: margin min 14.0 mm (nominal lean), 11.7 mm (lean -1.5), 11.7 mm (lean 1.5)
- rise: margin min 14.0 / 11.7 / 11.8 mm (nominal / lean -1.5 / +1.5), pelvis y -10.7 … -3.8 mm
- slide: margin min 14.2 / 11.9 / 11.7 mm (nominal / lean -1.5 / +1.5), pelvis y -50.3 … -6.0 mm
- lower: margin min 17.9 / 16.3 / 19.2 mm (nominal / lean -1.5 / +1.5), pelvis y -51.5 … -50.3 mm
- flat: margin min 19.1 / 21.3 / 16.8 mm (nominal / lean -1.5 / +1.5), pelvis y -51.3 … -43.9 mm
- joint ranges (deg, first half): L_hip 5.0…19.0, L_knee 28.0…32.3, L_ankle 12.3…22.9, R_hip 1.2…26.0, R_knee 25.3…40.5, R_ankle -0.3…23.4
