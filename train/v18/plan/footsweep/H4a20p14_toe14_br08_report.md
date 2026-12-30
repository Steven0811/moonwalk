# footsweep/H4a20p14_toe14_br08: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 00:43)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, slack 0.5 mm. Samples every 0.02 s. Wall 38 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 11.1 mm; path target 10.6 mm
- planned path: margin min 13.0 mm (nominal lean), 10.8 mm (lean -1.5), 10.7 mm (lean 1.5)
- rise: margin min 13.0 / 10.8 / 10.7 mm (nominal / lean -1.5 / +1.5), pelvis y -8.9 … -2.0 mm
- slide: margin min 13.1 / 11.1 / 10.8 mm (nominal / lean -1.5 / +1.5), pelvis y -46.6 … -2.3 mm
- lower: margin min 17.1 / 15.5 / 18.2 mm (nominal / lean -1.5 / +1.5), pelvis y -48.7 … -46.7 mm
- flat: margin min 19.1 / 21.4 / 16.8 mm (nominal / lean -1.5 / +1.5), pelvis y -48.7 … -42.0 mm
- joint ranges (deg, first half): L_hip 3.8…18.4, L_knee 27.0…32.4, L_ankle 13.2…23.2, R_hip 1.8…27.4, R_knee 25.8…43.9, R_ankle -0.4…23.4
