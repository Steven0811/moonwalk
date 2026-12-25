# Slow (quasi-static) moonwalk — offline feasibility

Model: cad/v7 r1 URDF static model (firmware/host/static_model.py; standing hip height 176.1 mm = cad).
Pelvis level, one hip height per cycle, pelvis fore-aft chosen for the deepest CoM at every sample.
Margin = distance of the CoM projection inside the support polygon (wheel lines +-20 mm, toe pad edge +-22 mm).
Toe pad first touches at 9.69 deg plantarflexion (pivot about the front axle, URDF collision box).
Torques: weight split between the feet by the fore-aft lever rule, link weights below each joint ignored (rough; rated load 0.216 N*m).

Not modelled: backlash and compliance (the real ready pose lifted the back heel at theta 14 deg), added masses (IMU, LDO, wiring), wheel rolling resistance, toe-pad slip, dynamics.

## Sweep

| step D (mm) | toe theta (deg) | hip H (mm) | feasible | min margin (mm) | weakest stage | max |torque| (N*m) | knee range | ankle range | max pelvis step / sample (mm) |
|---|---|---|---|---|---|---|---|---|---|
| 20 | 12 | 166 | yes | 8.0 | 2 R up | 0.115 | 48…56 | 7…28 | 2.9 |
| 20 | 12 | 168 | yes | 9.3 | 2 R up | 0.107 | 44…52 | 8…28 | 2.9 |
| 20 | 12 | 170 | yes | 9.3 | 2 R up | 0.099 | 39…49 | 7…28 | 2.9 |
| 20 | 12 | 172 | yes | 9.3 | 2 R up | 0.090 | 30…45 | 5…27 | 4.8 |
| 20 | 12 | 174 | yes | 9.3 | 2 L up | 0.080 | 23…41 | 3…24 | 4.9 |
| 20 | 12 | 176 | yes | 9.4 | 2 R up | 0.069 | 10…36 | 1…19 | 5.0 |
| 25 | 12 | 166 | yes | 5.3 | 2 R up | 0.108 | 47…56 | 4…28 | 2.6 |
| 25 | 12 | 168 | yes | 7.3 | 2 R up | 0.101 | 44…52 | 6…28 | 3.4 |
| 25 | 12 | 170 | yes | 8.6 | 2 R up | 0.094 | 39…49 | 6…28 | 3.4 |
| 25 | 12 | 172 | yes | 8.7 | 2 R up | 0.086 | 28…45 | 4…27 | 4.9 |
| 25 | 12 | 174 | yes | 8.6 | 2 R up | 0.077 | 20…41 | 2…24 | 4.9 |
| 25 | 12 | 176 | yes | 8.6 | 2 R up | 0.073 | 8…36 | 0…19 | 4.4 |
| 30 | 12 | 166 | yes | 3.0 | 2 L up | 0.113 | 45…56 | 1…28 | 2.2 |
| 30 | 12 | 168 | yes | 5.4 | 2 R up | 0.107 | 43…52 | 3…28 | 3.2 |
| 30 | 12 | 170 | yes | 8.0 | 2 L up | 0.099 | 39…49 | 5…28 | 3.8 |
| 30 | 12 | 172 | yes | 8.4 | 2 R up | 0.091 | 26…45 | 3…27 | 4.8 |
| 30 | 12 | 174 | yes | 8.5 | 2 L up | 0.081 | 17…41 | 1…24 | 4.9 |
| 30 | 12 | 176 | yes | 8.5 | 2 L up | 0.076 | 8…36 | -1…19 | 3.9 |
| 35 | 12 | 166 | yes | 3.5 | 2 L up | 0.106 | 43…56 | -2…28 | 2.4 |
| 35 | 12 | 168 | no: pelvis jumps 48 mm between samples (optimum switches branch) | | | | | | |
| 35 | 12 | 170 | no: pelvis jumps 33 mm between samples (optimum switches branch) | | | | | | |
| 35 | 12 | 172 | yes | 9.9 | 2 R up | 0.085 | 23…45 | 2…27 | 4.8 |
| 35 | 12 | 174 | yes | 10.0 | 2 R up | 0.084 | 11…41 | 0…24 | 4.9 |
| 35 | 12 | 176 | yes | 10.0 | 2 R up | 0.077 | 9…36 | -2…19 | 3.8 |
| 40 | 12 | 166 | yes | 3.6 | 2 L up | 0.105 | 40…56 | -6…28 | 3.1 |
| 40 | 12 | 168 | no: pelvis track leaves the joint limits in stage '3 L slide' | | | | | | |
| 40 | 12 | 170 | no: pelvis jumps 33 mm between samples (optimum switches branch) | | | | | | |
| 40 | 12 | 172 | yes | 9.9 | 2 R up | 0.086 | 20…45 | 1…27 | 4.8 |
| 40 | 12 | 174 | yes | 9.9 | 2 R up | 0.088 | 9…41 | -1…24 | 4.3 |
| 40 | 12 | 176 | yes | 9.9 | 2 R up | 0.079 | 9…36 | -3…19 | 3.6 |

## Detail of three candidates (30 samples per stage)

### step 30 mm, toe 12 deg, hip 174 mm

min margin 7.5 mm, max |torque| 0.082 N*m (rated 0.216), pelvis y -68…-8 mm, knee 17…41 deg, ankle 1…24 deg, joint travel 144 deg per cycle, robot moves 60 mm back per cycle

| stage | min margin (mm) | where (front-axle y, theta) | contacts there | largest torque |
|---|---|---|---|---|
| 1 L down | 14.6 | L y 0 th 8.8, R y -30 th 0.0 | L:front_wheel, R:front_wheel, R:rear_wheel | R_hip 0.077 |
| 2 R up | 7.5 | L y 0 th 0.0, R y -30 th 0.8 | L:front_wheel, L:rear_wheel, R:front_wheel | L_knee 0.082 |
| 3 L slide | 11.6 | L y -5 th 0.0, R y -30 th 12.0 | L:front_wheel, L:rear_wheel, R:pad_front | L_hip 0.077 |
| 1 R down | 14.6 | R y -30 th 8.8, L y -60 th 0.0 | L:front_wheel, L:rear_wheel, R:front_wheel | L_hip 0.077 |
| 2 L up | 7.5 | R y -30 th 0.0, L y -60 th 0.8 | L:front_wheel, R:front_wheel, R:rear_wheel | R_knee 0.082 |
| 3 R slide | 11.6 | R y -35 th 0.0, L y -60 th 12.0 | L:pad_front, R:front_wheel, R:rear_wheel | R_hip 0.076 |

### step 35 mm, toe 12 deg, hip 174 mm

min margin 9.0 mm, max |torque| 0.084 N*m (rated 0.216), pelvis y -80…-9 mm, knee 11…41 deg, ankle -0…24 deg, joint travel 175 deg per cycle, robot moves 70 mm back per cycle

| stage | min margin (mm) | where (front-axle y, theta) | contacts there | largest torque |
|---|---|---|---|---|
| 1 L down | 15.4 | L y 0 th 8.8, R y -35 th 0.0 | L:front_wheel, R:front_wheel, R:rear_wheel | R_hip 0.084 |
| 2 R up | 9.0 | L y 0 th 0.0, R y -35 th 0.8 | L:front_wheel, L:rear_wheel, R:front_wheel | R_ankle 0.071 |
| 3 L slide | 11.6 | L y -9 th 0.0, R y -35 th 12.0 | L:front_wheel, L:rear_wheel, R:pad_front | L_hip 0.084 |
| 1 R down | 15.4 | R y -35 th 8.8, L y -70 th 0.0 | L:front_wheel, L:rear_wheel, R:front_wheel | L_hip 0.084 |
| 2 L up | 9.0 | R y -35 th 0.0, L y -70 th 0.8 | L:front_wheel, R:front_wheel, R:rear_wheel | L_ankle 0.071 |
| 3 R slide | 11.6 | R y -44 th 0.0, L y -70 th 12.0 | L:pad_front, R:front_wheel, R:rear_wheel | R_hip 0.083 |

### step 35 mm, toe 12 deg, hip 172 mm

min margin 9.0 mm, max |torque| 0.084 N*m (rated 0.216), pelvis y -82…-11 mm, knee 23…45 deg, ankle 2…27 deg, joint travel 149 deg per cycle, robot moves 70 mm back per cycle

| stage | min margin (mm) | where (front-axle y, theta) | contacts there | largest torque |
|---|---|---|---|---|
| 1 L down | 15.4 | L y 0 th 8.8, R y -35 th 0.0 | L:front_wheel, R:front_wheel, R:rear_wheel | R_hip 0.080 |
| 2 R up | 9.0 | L y 0 th 0.0, R y -35 th 0.8 | L:front_wheel, L:rear_wheel, R:front_wheel | L_knee 0.075 |
| 3 L slide | 11.7 | L y -9 th 0.0, R y -35 th 12.0 | L:front_wheel, L:rear_wheel, R:pad_front | L_knee 0.084 |
| 1 R down | 15.4 | R y -35 th 8.8, L y -70 th 0.0 | L:front_wheel, L:rear_wheel, R:front_wheel | L_hip 0.080 |
| 2 L up | 9.0 | R y -35 th 0.0, L y -70 th 0.8 | L:front_wheel, R:front_wheel, R:rear_wheel | R_knee 0.075 |
| 3 R slide | 11.7 | R y -44 th 0.0, L y -70 th 12.0 | L:pad_front, R:front_wheel, R:rear_wheel | R_knee 0.084 |

