# footsweep/comboI_toe14: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:05)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.0 mm. Samples every 0.02 s. Wall 18 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.9 mm; path target 9.9 mm
- planned path: margin min 11.9 mm (nominal lean), 9.9 mm (lean -1.5), 10.0 mm (lean 1.5)
- rise: margin min 12.3 / 10.1 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -14.1 … -7.5 mm
- slide: margin min 11.9 / 9.9 / 10.1 mm (nominal / lean -1.5 / +1.5), pelvis y -51.3 … -7.5 mm
- lower: margin min 15.9 / 14.3 / 17.3 mm (nominal / lean -1.5 / +1.5), pelvis y -53.2 … -51.4 mm
- flat: margin min 18.2 / 20.5 / 15.9 mm (nominal / lean -1.5 / +1.5), pelvis y -53.1 … -47.1 mm
- joint ranges (deg, first half): L_hip 6.8…19.9, L_knee 29.2…32.4, L_ankle 10.5…22.4, R_hip 5.2…27.7, R_knee 28.2…42.5, R_ankle -3.8…22.7
