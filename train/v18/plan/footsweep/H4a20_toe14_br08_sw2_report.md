# footsweep/H4a20_toe14_br08_sw2: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 01:41)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, soft switch [10.0, 2.0], slack 0.5 mm. Samples every 0.02 s. Wall 45 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.9 mm; path target 10.4 mm
- planned path: margin min 12.8 mm (nominal lean), 10.6 mm (lean -1.5), 10.5 mm (lean 1.5)
- rise: margin min 12.8 / 10.6 / 10.5 mm (nominal / lean -1.5 / +1.5), pelvis y -8.8 … -1.6 mm
- slide: margin min 12.8 / 10.8 / 10.5 mm (nominal / lean -1.5 / +1.5), pelvis y -46.4 … -1.8 mm
- lower: margin min 16.7 / 15.1 / 18.1 mm (nominal / lean -1.5 / +1.5), pelvis y -48.6 … -46.5 mm
- flat: margin min 19.0 / 21.3 / 16.7 mm (nominal / lean -1.5 / +1.5), pelvis y -48.5 … -41.9 mm
- joint ranges (deg, first half): L_hip 3.8…18.4, L_knee 27.0…32.4, L_ankle 13.2…23.2, R_hip 2.4…27.5, R_knee 26.1…44.2, R_ankle -0.1…23.3
