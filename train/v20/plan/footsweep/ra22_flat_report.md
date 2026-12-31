# footsweep/ra22_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:08)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 77 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 15.5 mm; path target 15.0 mm
- planned path: margin min 18.2 mm (nominal lean), 15.6 mm (lean -1.5), 15.6 mm (lean 1.5)
- rise: margin min 23.2 / 25.5 / 21.0 mm (nominal / lean -1.5 / +1.5), pelvis y -28.2 … -27.8 mm
- slide: margin min 18.2 / 15.6 / 15.6 mm (nominal / lean -1.5 / +1.5), pelvis y -60.2 … -28.2 mm
- lower: margin min 24.0 / 24.9 / 21.7 mm (nominal / lean -1.5 / +1.5), pelvis y -60.2 … -60.0 mm
- flat: margin min 24.0 / 24.8 / 21.7 mm (nominal / lean -1.5 / +1.5), pelvis y -60.3 … -60.0 mm
- joint ranges (deg, first half): L_hip 13.2…22.3, L_knee 23.4…32.4, L_ankle 1.1…18.9, R_hip 13.4…22.2, R_knee 24.2…32.4, R_ankle 2.0…18.8
