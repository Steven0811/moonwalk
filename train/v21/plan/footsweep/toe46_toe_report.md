# footsweep/toe46_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:06)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 210 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.4 mm; path target 9.9 mm
- planned path: margin min 12.3 mm (nominal lean), 10.1 mm (lean -1.5), 10.0 mm (lean 1.5)
- rise: margin min 12.3 / 10.1 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -4.8 … -0.2 mm
- slide: margin min 12.5 / 10.2 / 10.2 mm (nominal / lean -1.5 / +1.5), pelvis y -48.2 … -2.6 mm
- lower: margin min 17.0 / 15.4 / 17.9 mm (nominal / lean -1.5 / +1.5), pelvis y -49.0 … -48.2 mm
- flat: margin min 16.2 / 18.4 / 14.0 mm (nominal / lean -1.5 / +1.5), pelvis y -48.4 … -38.1 mm
- joint ranges (deg, first half): L_hip 1.3…17.1, L_knee 24.8…32.4, L_ankle 15.0…23.5, R_hip -1.5…25.6, R_knee 22.4…40.3, R_ankle 0.4…23.6
