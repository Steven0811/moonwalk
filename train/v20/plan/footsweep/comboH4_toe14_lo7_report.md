# footsweep/comboH4_toe14_lo7: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 20:46)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 14.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.7), ('flat', 0.2)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, rise bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 22 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 10.0 mm; path target 9.5 mm
- planned path: margin min 12.1 mm (nominal lean), 9.6 mm (lean -1.5), 9.6 mm (lean 1.5)
- rise: margin min 12.1 / 9.6 / 10.0 mm (nominal / lean -1.5 / +1.5), pelvis y -11.5 … -4.2 mm
- slide: margin min 12.1 / 9.9 / 9.6 mm (nominal / lean -1.5 / +1.5), pelvis y -48.0 … -4.2 mm
- lower: margin min 15.9 / 14.4 / 17.2 mm (nominal / lean -1.5 / +1.5), pelvis y -49.6 … -48.1 mm
- flat: margin min 18.6 / 20.9 / 16.3 mm (nominal / lean -1.5 / +1.5), pelvis y -48.1 … -44.5 mm
- joint ranges (deg, first half): L_hip 5.4…19.2, L_knee 28.2…32.4, L_ankle 11.9…22.8, R_hip 3.8…27.6, R_knee 27.3…43.5, R_ankle -1.4…23.1
