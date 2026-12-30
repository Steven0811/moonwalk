# footsweep/fa20_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:17)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 16 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 15.0 mm; path target 14.5 mm
- planned path: margin min 17.6 mm (nominal lean), 15.2 mm (lean -1.5), 15.0 mm (lean 1.5)
- rise: margin min 24.3 / 23.4 / 22.1 mm (nominal / lean -1.5 / +1.5), pelvis y -21.1 … -20.4 mm
- slide: margin min 17.6 / 15.2 / 15.0 mm (nominal / lean -1.5 / +1.5), pelvis y -52.1 … -21.1 mm
- lower: margin min 24.8 / 23.3 / 22.5 mm (nominal / lean -1.5 / +1.5), pelvis y -52.1 … -52.0 mm
- flat: margin min 24.8 / 22.9 / 22.6 mm (nominal / lean -1.5 / +1.5), pelvis y -52.8 … -52.1 mm
- joint ranges (deg, first half): L_hip 9.5…21.5, L_knee 27.9…32.4, L_ankle 6.4…21.3, R_hip 9.9…21.3, R_knee 28.3…32.3, R_ankle 7.0…21.1
