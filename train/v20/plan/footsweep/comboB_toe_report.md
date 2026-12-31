# footsweep/comboB_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:06)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 231 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.5 mm; path target 10.0 mm
- planned path: margin min 12.6 mm (nominal lean), 10.1 mm (lean -1.5), 10.1 mm (lean 1.5)
- rise: margin min 12.6 / 10.1 / 10.6 mm (nominal / lean -1.5 / +1.5), pelvis y -11.8 … -3.3 mm
- slide: margin min 12.6 / 10.5 / 10.1 mm (nominal / lean -1.5 / +1.5), pelvis y -48.1 … -3.3 mm
- lower: margin min 16.3 / 14.8 / 17.7 mm (nominal / lean -1.5 / +1.5), pelvis y -50.2 … -48.1 mm
- flat: margin min 19.5 / 21.8 / 17.3 mm (nominal / lean -1.5 / +1.5), pelvis y -50.2 … -44.9 mm
- joint ranges (deg, first half): L_hip 5.6…19.3, L_knee 28.4…32.4, L_ankle 11.7…22.8, R_hip 3.5…26.9, R_knee 27.3…42.6, R_ankle 1.5…23.1
