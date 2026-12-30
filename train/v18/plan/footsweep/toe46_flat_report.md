# footsweep/toe46_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 79 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 14.1 mm; path target 13.6 mm
- planned path: margin min 16.6 mm (nominal lean), 14.1 mm (lean -1.5), 14.0 mm (lean 1.5)
- rise: margin min 23.4 / 22.6 / 21.1 mm (nominal / lean -1.5 / +1.5), pelvis y -22.6 … -21.9 mm
- slide: margin min 16.6 / 14.1 / 14.0 mm (nominal / lean -1.5 / +1.5), pelvis y -53.6 … -22.6 mm
- lower: margin min 23.9 / 22.5 / 21.6 mm (nominal / lean -1.5 / +1.5), pelvis y -53.6 … -53.5 mm
- flat: margin min 23.9 / 22.1 / 21.6 mm (nominal / lean -1.5 / +1.5), pelvis y -54.3 … -53.6 mm
- joint ranges (deg, first half): L_hip 10.2…21.7, L_knee 27.2…32.4, L_ankle 5.5…20.9, R_hip 10.6…21.6, R_knee 27.6…32.4, R_ankle 6.0…20.6
