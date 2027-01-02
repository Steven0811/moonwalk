# footsweep/comboH4_toe15_h1: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:01)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 15.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 1.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.0 mm. Samples every 0.02 s. Wall 27 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 10.0 mm
- planned path: margin min 12.0 mm (nominal lean), 10.0 mm (lean -1.5), 10.1 mm (lean 1.5)
- rise: margin min 12.4 / 10.1 / 10.1 mm (nominal / lean -1.5 / +1.5), pelvis y -10.8 … -4.5 mm
- slide: margin min 12.0 / 10.0 / 10.1 mm (nominal / lean -1.5 / +1.5), pelvis y -48.3 … -4.6 mm
- lower: margin min 15.8 / 14.2 / 17.4 mm (nominal / lean -1.5 / +1.5), pelvis y -50.6 … -48.4 mm
- flat: margin min 18.3 / 20.6 / 16.0 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -43.9 mm
- joint ranges (deg, first half): L_hip 5.0…19.0, L_knee 28.0…32.4, L_ankle 12.2…22.9, R_hip 3.2…28.3, R_knee 26.9…44.5, R_ankle -2.4…23.2
