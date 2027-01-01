# footsweep/comboH4_toe14_lm2: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:07)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean -2.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.0 mm. Samples every 0.02 s. Wall 18 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 10.0 mm
- planned path: margin min 12.0 mm (nominal lean), 10.0 mm (lean -3.5), 10.0 mm (lean -0.5)
- rise: margin min 12.5 / 10.2 / 10.2 mm (nominal / lean -1.5 / +1.5), pelvis y -4.9 … 1.9 mm
- slide: margin min 12.0 / 10.0 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -42.2 … 1.4 mm
- lower: margin min 15.7 / 14.2 / 17.3 mm (nominal / lean -1.5 / +1.5), pelvis y -46.0 … -42.3 mm
- flat: margin min 18.5 / 20.8 / 16.2 mm (nominal / lean -1.5 / +1.5), pelvis y -46.0 … -38.1 mm
- joint ranges (deg, first half): L_hip 1.3…17.1, L_knee 24.9…32.4, L_ankle 15.0…23.5, R_hip -1.5…26.0, R_knee 22.6…43.5, R_ankle 1.7…23.6
