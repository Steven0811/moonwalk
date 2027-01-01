# footsweep/sw3_toe: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:17)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 11.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 857 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 7.4 mm; path target 6.9 mm
- planned path: margin min 9.3 mm (nominal lean), 6.9 mm (lean -1.5), 6.9 mm (lean 1.5)
- rise: margin min 9.3 / 6.9 / 7.1 mm (nominal / lean -1.5 / +1.5), pelvis y -11.6 … -2.7 mm
- slide: margin min 9.4 / 6.9 / 6.9 mm (nominal / lean -1.5 / +1.5), pelvis y -50.0 … -4.5 mm
- lower: margin min 14.0 / 12.5 / 15.5 mm (nominal / lean -1.5 / +1.5), pelvis y -51.2 … -50.1 mm
- flat: margin min 16.0 / 18.2 / 13.7 mm (nominal / lean -1.5 / +1.5), pelvis y -51.1 … -44.7 mm
- joint ranges (deg, first half): L_hip 5.5…19.2, L_knee 28.3…32.4, L_ankle 11.9…22.8, R_hip 2.2…27.8, R_knee 26.5…43.3, R_ankle 0.4…23.1
