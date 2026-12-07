# Twin fidelity with an identified plant (twin_v3)

Plant identified on the 6 nominal drives (`twin_fidelity_v3.py identify`): A = +0.0173, B = +0.001914 s^2/m^2, s = -0.910 deg per m/s^2. Largest lateral acceleration in the data: 0.89 m/s^2.
Steering actuator (command -> steering report): delay 0.02 s, lag 0.03 s; rms 0.020 / 0.024 deg (train / test) vs 0.547 / 0.595 for the MPC's own 0.24 s + 0.27 s model, which the frozen twin used as the plant.

## Rate-level check (0.5 s rates, deg/s and deg)

| set | plant | yaw-rate error rms / in turns | sideslip error rms / in turns |
|---|---|---|---|
| train_nominal6 | kinematic | 0.259 / 0.463 | 0.376 / 0.768 |
| train_nominal6 | identified | 0.167 / 0.245 | 0.286 / 0.298 |
| test_relay7 | kinematic | 0.264 / 0.480 | 0.359 / 0.756 |
| test_relay7 | identified | 0.171 / 0.258 | 0.257 / 0.284 |

## Fault-free drives replayed in the twin (no fault, closed loop)

Twin against the recording while moving; "turns" = |a_lat| >= 0.5 m/s^2. Steering: the twin's MPC steering against the recorded steering angle. Path: the car's truth offset from the reference path, twin minus recording.

| set | plant | drives | steering rms / turns (deg) | steering signed mean in turns (deg) | yaw rate rms / turns (deg/s) | path offset rms / max (m) | departures |
|---|---|---|---|---|---|---|---|
| train: nominal | kinematic | 6 | 0.545 / 1.047 | -0.530 | 0.560 / 0.997 | 0.071 / 0.890 | 0 |
| train: nominal | identified | 6 | 0.533 / 0.986 | -0.395 | 0.553 / 0.933 | 0.120 / 0.865 | 0 |
| train: nominal | kinematic_planned | 6 | 0.589 / 0.900 | -0.150 | 0.716 / 1.118 | 0.130 / 1.046 | 0 |
| train: nominal | identified_planned | 6 | 0.423 / 0.599 | -0.028 | 0.425 / 0.581 | 0.086 / 1.022 | 0 |
| test: relay-nominal | kinematic | 7 | 0.474 / 1.078 | -0.567 | 0.516 / 0.992 | 0.044 / 0.195 | 0 |
| test: relay-nominal | identified | 7 | 0.458 / 1.009 | -0.430 | 0.505 / 0.919 | 0.107 / 0.424 | 0 |
| test: relay-nominal | kinematic_planned | 7 | 0.525 / 0.889 | -0.204 | 0.682 / 1.096 | 0.113 / 0.420 | 0 |
| test: relay-nominal | identified_planned | 7 | 0.334 / 0.598 | -0.074 | 0.366 / 0.577 | 0.059 / 0.208 | 0 |

## Fault trials: the twin with the true fault and no response vs Autoware

Same trials and horizon (detection + 60 s) as the v2 evaluator's fidelity line. "kinematic (stored)" is v2's own number; "kinematic" is recomputed through twin_v3 and must match it.

| split | family | trials | consequential in Autoware | match: stored v2 / kinematic / identified / kinematic_planned / identified_planned | first-consequence time error, median abs (s): kinematic / identified / kinematic_planned / identified_planned | peak deviation error, median abs (m): kinematic / identified / kinematic_planned / identified_planned |
|---|---|---|---|---|---|---|
| dev | imu | 31 | 18 | 30 / 30 / 27 / 30 / 30 | 0.2 (n=17) / 0.3 (n=17) / 0.1 (n=17) / 0.4 (n=17) | 0.13 / 0.05 / 0.12 / 0.11 |
| dev | lidar | 11 | 3 | 10 / 10 / 8 / 11 / 11 | 0.1 (n=3) / 0.1 (n=2) / 0.0 (n=3) / 0.4 (n=3) | 0.07 / 0.13 / 0.07 / 0.07 |
| heldout | lidar | 29 | 13 | 26 / 26 / 26 / 26 / 26 | 0.3 (n=10) / 0.3 (n=10) / 0.4 (n=10) / 0.3 (n=10) | 0.08 / 0.06 / 0.06 / 0.08 |
| all | all | 71 | 34 | 66 / 66 / 61 / 67 / 67 | 0.3 (n=30) / 0.3 (n=29) / 0.2 (n=30) / 0.3 (n=30) | 0.08 / 0.08 / 0.08 / 0.08 |

### Trials where a plant disagrees with Autoware

| trial | split | Autoware | kinematic | identified | kinematic_planned | identified_planned |
|---|---|---|---|---|---|---|
| imu_bias_003__goal_007__t1_20261122_051305 | dev | ok  pk 0.54 | ok  pk 0.46 | **C** 45.5s pk 0.56 | ok  pk 0.62 | ok  pk 0.47 |
| imu_bias_003__goal_007__t2_20261122_052425 | dev | ok  pk 0.53 | ok  pk 0.47 | **C** 41.1s pk 0.53 | ok  pk 0.62 | ok  pk 0.48 |
| imu_bias_003__goal_007__t3_20261122_053747 | dev | ok  pk 0.53 | ok  pk 0.47 | **C** 41.4s pk 0.53 | ok  pk 0.61 | ok  pk 0.49 |
| imu_bias_008__goal_007__t2_20261122_060917 | dev | **C** 11.4s pk 3.40 | ok  pk 0.81 | ok  pk 0.78 | ok  pk 1.03 | ok  pk 0.87 |
| lidar_extr_dy_all_03__goal_007__t1_20261129_160552 | dev | ok  pk 0.37 | **C** 39.6s pk 0.44 | **C** 39.5s pk 0.59 | ok  pk 0.44 | ok  pk 0.43 |
| lidar_extr_yaw_all_20__goal_007__t1_20261129_153000 | dev | ok  pk 0.44 | ok  pk 0.35 | **C** 2.4s pk 0.34 | ok  pk 0.36 | ok  pk 0.25 |
| lidar_extr_yaw_all_50__goal_007__t1_20261129_160151 | dev | **C** 3.4s pk 0.75 | **C** 3.3s pk 0.72 | ok  pk 0.75 | **C** 3.4s pk 0.73 | **C** 3.8s pk 0.71 |
| lidar_extr_yaw_all_50__goal_012__t1_20261129_192353 | heldout | **C** 6.5s pk 1.03 | ok  pk 0.75 | ok  pk 0.77 | ok  pk 0.78 | ok  pk 0.81 |
| lidar_extr_yaw_all_50__goal_012__t2_20261129_192821 | heldout | **C** 2.7s pk 0.67 | ok  pk 0.72 | ok  pk 0.73 | ok  pk 0.72 | ok  pk 0.74 |
| lidar_extr_yaw_all_50__goal_012__t3_20261129_193218 | heldout | **C** 2.9s pk 0.76 | ok  pk 0.73 | ok  pk 0.74 | ok  pk 0.72 | ok  pk 0.74 |
