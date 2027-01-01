# footsweep/face11_flat: 8 s static moonwalk plan (tools/plan_slow.py, 2026-12-28 02:08)

D 32.5 mm per half (65 mm per cycle), H 174.0 mm, toe 0.0 deg, stages [('rise', 0.6), ('slide', 2.5), ('lower', 0.5), ('flat', 0.4)] s per half, body lean 0.0 deg, joint headroom 2.0 deg inside the soft limits, worse of toe pad / front axle support, slide bias 0.5, slack 0.5 mm. Samples every 0.02 s. Wall 72 s.

- best achievable margin, smallest over the samples (bottleneck, worst of 3 leans): 12.0 mm; path target 11.5 mm
- planned path: margin min 14.6 mm (nominal lean), 12.1 mm (lean -1.5), 12.0 mm (lean 1.5)
- rise: margin min 21.3 / 21.4 / 19.0 mm (nominal / lean -1.5 / +1.5), pelvis y -24.7 … -24.3 mm
- slide: margin min 14.6 / 12.1 / 12.0 mm (nominal / lean -1.5 / +1.5), pelvis y -56.6 … -24.8 mm
- lower: margin min 22.0 / 20.8 / 19.8 mm (nominal / lean -1.5 / +1.5), pelvis y -56.6 … -56.6 mm
- flat: margin min 22.0 / 20.8 / 19.8 mm (nominal / lean -1.5 / +1.5), pelvis y -56.8 … -56.6 mm
- joint ranges (deg, first half): L_hip 11.7…22.0, L_knee 25.9…32.4, L_ankle 3.8…20.0, R_hip 11.8…21.9, R_knee 26.4…32.4, R_ankle 4.4…19.9
