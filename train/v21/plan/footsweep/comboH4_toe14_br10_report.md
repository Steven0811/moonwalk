# footsweep/comboH4_toe14_br10: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:29)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 1.0, slack 0.5 mm. Samples every 0.02 s. Wall 18 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 9.5 mm
- planned path: margin min 12.0 mm (nominal lean), 9.9 mm (lean -1.5), 9.6 mm (lean 1.5)
- rise: margin min 12.0 / 10.7 / 9.7 mm (nominal / lean -1.5 / +1.5), pelvis y -9.6 … -3.3 mm
- slide: margin min 12.1 / 9.9 / 9.6 mm (nominal / lean -1.5 / +1.5), pelvis y -48.3 … -3.8 mm
- lower: margin min 15.8 / 14.3 / 17.4 mm (nominal / lean -1.5 / +1.5), pelvis y -50.2 … -48.4 mm
- flat: margin min 17.7 / 20.0 / 15.4 mm (nominal / lean -1.5 / +1.5), pelvis y -50.0 … -42.7 mm
- joint ranges (deg, first half): L_hip 4.3…18.6, L_knee 27.4…32.4, L_ankle 12.8…23.1, R_hip 2.4…27.6, R_knee 26.2…43.5, R_ankle -1.6…23.3
