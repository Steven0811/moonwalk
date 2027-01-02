# footsweep/H4a22p13_toe14_br08: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 00:43)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, slack 0.5 mm. Samples every 0.02 s. Wall 39 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.9 mm; path target 11.4 mm
- planned path: margin min 13.9 mm (nominal lean), 11.5 mm (lean -1.5), 11.6 mm (lean 1.5)
- rise: margin min 13.9 / 11.5 / 11.6 mm (nominal / lean -1.5 / +1.5), pelvis y -7.0 … -0.3 mm
- slide: margin min 14.0 / 11.9 / 11.6 mm (nominal / lean -1.5 / +1.5), pelvis y -44.5 … -0.8 mm
- lower: margin min 17.7 / 16.1 / 18.8 mm (nominal / lean -1.5 / +1.5), pelvis y -47.0 … -44.6 mm
- flat: margin min 19.9 / 22.2 / 17.6 mm (nominal / lean -1.5 / +1.5), pelvis y -47.0 … -40.1 mm
- joint ranges (deg, first half): L_hip 2.7…17.8, L_knee 26.0…32.4, L_ankle 14.1…23.4, R_hip 0.5…27.3, R_knee 24.5…44.8, R_ankle 1.1…23.5
