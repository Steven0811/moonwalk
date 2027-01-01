# footsweep/H4p14_toe14_br08: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-29 00:41)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.8, slack 0.5 mm. Samples every 0.02 s. Wall 35 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.3 mm; path target 9.8 mm
- planned path: margin min 12.2 mm (nominal lean), 9.8 mm (lean -1.5), 9.9 mm (lean 1.5)
- rise: margin min 12.2 / 9.8 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -11.2 … -4.0 mm
- slide: margin min 12.3 / 10.1 / 9.9 mm (nominal / lean -1.5 / +1.5), pelvis y -48.6 … -4.1 mm
- lower: margin min 16.3 / 14.7 / 17.5 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -48.7 mm
- flat: margin min 18.4 / 20.7 / 16.1 mm (nominal / lean -1.5 / +1.5), pelvis y -50.5 … -44.2 mm
- joint ranges (deg, first half): L_hip 5.2…19.1, L_knee 28.1…32.4, L_ankle 12.0…22.9, R_hip 3.4…27.5, R_knee 27.1…43.2, R_ankle -1.9…23.1
