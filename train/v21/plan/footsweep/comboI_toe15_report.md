# footsweep/comboI_toe15: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:05)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 15.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.0 mm. Samples every 0.02 s. Wall 20 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 10.0 mm
- planned path: margin min 12.1 mm (nominal lean), 10.0 mm (lean -1.5), 10.1 mm (lean 1.5)
- rise: margin min 12.5 / 10.1 / 10.2 mm (nominal / lean -1.5 / +1.5), pelvis y -14.1 … -8.0 mm
- slide: margin min 12.1 / 10.0 / 10.1 mm (nominal / lean -1.5 / +1.5), pelvis y -51.4 … -8.2 mm
- lower: margin min 15.9 / 14.3 / 17.3 mm (nominal / lean -1.5 / +1.5), pelvis y -53.1 … -51.5 mm
- flat: margin min 18.2 / 20.5 / 15.9 mm (nominal / lean -1.5 / +1.5), pelvis y -53.0 … -47.1 mm
- joint ranges (deg, first half): L_hip 6.8…19.9, L_knee 29.2…32.4, L_ankle 10.5…22.4, R_hip 5.3…28.4, R_knee 28.2…43.4, R_ankle -4.7…22.7
