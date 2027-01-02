# footsweep/comboH4_toe14_lm05_lo7: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:45)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.7), ('flat', 0.2)] s per half, body lean -0.5 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 21 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 9.9 mm; path target 9.4 mm
- planned path: margin min 12.1 mm (nominal lean), 9.5 mm (lean -2.0), 9.6 mm (lean 1.0)
- rise: margin min 12.1 / 9.5 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -10.1 … -2.6 mm
- slide: margin min 12.1 / 9.9 / 9.6 mm (nominal / lean -1.5 / +1.5), pelvis y -46.6 … -2.7 mm
- lower: margin min 15.9 / 14.3 / 17.2 mm (nominal / lean -1.5 / +1.5), pelvis y -48.3 … -46.7 mm
- flat: margin min 18.7 / 21.0 / 16.4 mm (nominal / lean -1.5 / +1.5), pelvis y -46.8 … -43.2 mm
- joint ranges (deg, first half): L_hip 4.5…18.8, L_knee 27.6…32.4, L_ankle 12.6…23.0, R_hip 2.8…27.2, R_knee 26.6…43.5, R_ankle -0.6…23.2
