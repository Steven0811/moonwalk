# footsweep/wide54_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 172 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.0 mm; path target 11.5 mm
- planned path: margin min 14.7 mm (nominal lean), 12.1 mm (lean -1.5), 12.1 mm (lean 1.5)
- rise: margin min 22.4 / 24.6 / 20.1 mm (nominal / lean -1.5 / +1.5), pelvis y -22.2 … -21.7 mm
- slide: margin min 14.7 / 12.1 / 12.1 mm (nominal / lean -1.5 / +1.5), pelvis y -54.1 … -22.2 mm
- lower: margin min 23.1 / 24.8 / 20.8 mm (nominal / lean -1.5 / +1.5), pelvis y -53.9 … -53.7 mm
- flat: margin min 23.1 / 24.7 / 20.8 mm (nominal / lean -1.5 / +1.5), pelvis y -54.2 … -53.8 mm
- joint ranges (deg, first half): L_hip 10.3…21.8, L_knee 27.0…32.4, L_ankle 5.2…20.8, R_hip 10.5…21.5, R_knee 27.7…32.4, R_ankle 6.1…20.7
