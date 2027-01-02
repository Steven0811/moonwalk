# flat12: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-26 22:20)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.9), ('slide', 3.75), ('lower', 0.75), ('flat', 0.6)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 22 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.0 mm; path target 11.5 mm
- planned path: margin min 14.5 mm (nominal lean), 12.0 mm (lean -1.5), 11.9 mm (lean 1.5)
- rise: margin min 21.3 / 21.4 / 19.1 mm (nominal / lean -1.5 / +1.5), pelvis y -24.7 … -24.4 mm
- slide: margin min 14.5 / 12.0 / 11.9 mm (nominal / lean -1.5 / +1.5), pelvis y -56.6 … -24.8 mm
- lower: margin min 22.0 / 20.9 / 19.7 mm (nominal / lean -1.5 / +1.5), pelvis y -56.6 … -56.5 mm
- flat: margin min 22.0 / 20.7 / 19.7 mm (nominal / lean -1.5 / +1.5), pelvis y -56.9 … -56.5 mm
- joint ranges (deg, first half): L_hip 11.6…22.0, L_knee 25.9…32.4, L_ankle 3.9…20.0, R_hip 11.8…21.9, R_knee 26.3…32.4, R_ankle 4.4…19.9
