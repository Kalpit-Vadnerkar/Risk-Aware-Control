# Framework v2 vs Autoware, offline: heldout split (framework_eval_v2.py)

One test: BIC over none / gyro bias / scale / frozen / NDT yaw / NDT lateral on channels C, K, Y (noise 0.021°, 0.210°, 0.022 m from fault-free drives); margin 10. Times in s after onset. hold = suspect source held out; act = final decision + 0.3 s.

| trial | fault (truth) | Autoware outcome | detect | side @ | hold | act | estimate (+plausible) | predicted (none) | twin (true, none) | chosen -> outcome | stop gate / mrm |
|---|---|---|---|---|---|---|---|---|---|---|---|
| lidar_extr_dy_all_10 g07 t2_20261129_215510 | extrinsic dy_m=1.0 | CONSEQ@2.7 | 0.04 | ndt 0.0 | ndt | 0.8 | NDT lat -0.99 m | CONSEQ@2.7 | CONSEQ@2.7 | correct -> ok (0.26 m) | ok (0.73 m) / CONSEQ@3.2 |
| lidar_extr_dy_all_10 g07 t3_20261129_215854 | extrinsic dy_m=1.0 | CONSEQ@2.8 | 0.01 | ndt 0.0 | ndt | 0.8 | NDT lat -1.00 m | CONSEQ@2.5 | CONSEQ@2.5 | correct -> ok (0.26 m) | ok (0.72 m) / CONSEQ@3.4 |
| lidar_extr_dy_all_10 g07 t4_20261129_220238 | extrinsic dy_m=1.0 | CONSEQ@2.8 | 0.00 | ndt 0.0 | ndt | 0.8 | NDT lat -1.00 m | CONSEQ@2.5 | CONSEQ@2.5 | correct -> ok (0.26 m) | ok (0.72 m) / CONSEQ@3.5 |
| lidar_extr_dy_all_10 g12 t1_20261129_204029 | extrinsic dy_m=1.0 | CONSEQ@2.0 | 0.06 | ndt 0.1 | ndt | 1.1 | NDT lat -0.92 m | CONSEQ@2.3 | CONSEQ@2.2 | correct -> ok (0.47 m) | CONSEQ@2.3 / CONSEQ@2.3 |
| lidar_extr_dy_all_10 g12 t2_20261129_204624 | extrinsic dy_m=1.0 | CONSEQ@2.0 | 0.01 | ndt 0.0 | ndt | 0.8 | NDT lat -0.92 m | CONSEQ@2.0 | CONSEQ@1.9 | correct -> ok (0.52 m) | CONSEQ@2.3 / CONSEQ@2.2 |
| lidar_extr_dy_all_10 g12 t3_20261129_205211 | extrinsic dy_m=1.0 | CONSEQ@2.2 | 0.09 | ndt 0.1 | ndt | 1.1 | NDT lat -0.92 m | CONSEQ@2.1 | CONSEQ@2.1 | correct -> ok (0.62 m) | CONSEQ@2.2 / CONSEQ@2.0 |
| lidar_extr_yaw_all_05 g12 t2_20261129_190022 | extrinsic dyaw_deg=0.5 | ok (0.13 m) | 0.03 | ndt 0.2 | ndt | 1.0 | NDT yaw -0.5° | ok (0.17 m) | ok (0.17 m) | monitor -> ok (0.16 m) | ok (0.04 m) / ok (0.04 m) |
| lidar_extr_yaw_all_05 g12 t3_20261129_190625 | extrinsic dyaw_deg=0.5 | ok (0.11 m) | 0.02 | ndt 0.2 | ndt | 1.0 | NDT yaw -0.6° | ok (0.14 m) | ok (0.14 m) | monitor -> ok (0.14 m) | ok (0.14 m) / ok (0.14 m) |
| lidar_extr_yaw_all_20 g07 t2_20261129_211839 | extrinsic dyaw_deg=2.0 | ok (0.41 m) | 0.01 | ndt 0.0 | ndt | 0.8 | NDT yaw -2.0° | ok (0.32 m) | ok (0.31 m) | monitor -> ok (0.31 m) | ok (0.09 m) / ok (0.09 m) |
| lidar_extr_yaw_all_20 g07 t3_20261129_212251 | extrinsic dyaw_deg=2.0 | ok (0.41 m) | 0.00 | ndt 0.0 | ndt | 1.0 | NDT yaw -2.0° | ok (0.31 m) | ok (0.31 m) | monitor -> ok (0.30 m) | ok (0.10 m) / ok (0.10 m) |
| lidar_extr_yaw_all_20 g07 t4_20261129_212645 | extrinsic dyaw_deg=2.0 | ok (0.37 m) | 0.01 | ndt 0.0 | ndt | 1.0 | NDT yaw -2.0° | ok (0.29 m) | ok (0.29 m) | monitor -> ok (0.28 m) | ok (0.11 m) / ok (0.11 m) |
| lidar_extr_yaw_all_20 g12 t3_20261129_191736 | extrinsic dyaw_deg=2.0 | ok (0.37 m) | 0.06 | ndt 0.1 | ndt | 0.9 | NDT yaw -2.0° | ok (0.29 m) | ok (0.28 m) | monitor -> ok (0.29 m) | ok (0.07 m) / ok (0.12 m) |
| lidar_extr_yaw_all_20 g12 t5_20261129_201015 | extrinsic dyaw_deg=2.0 | ok (0.37 m) | 0.01 | ndt 0.2 | ndt | 1.0 | NDT yaw -2.0° | ok (0.29 m) | ok (0.29 m) | monitor -> ok (0.28 m) | ok (0.25 m) / ok (0.33 m) |
| lidar_extr_yaw_all_50 g07 t2_20261129_213057 | extrinsic dyaw_deg=5.0 | CONSEQ@4.0 | 0.32 | ndt 0.3 | ndt | 1.1 | NDT yaw -5.0° | CONSEQ@4.6 | CONSEQ@4.6 | correct -> ok (0.24 m) | ok (0.53 m) / CONSEQ@4.8 |
| lidar_extr_yaw_all_50 g07 t3_20261129_213443 | extrinsic dyaw_deg=5.0 | CONSEQ@3.7 | 0.00 | ndt 0.0 | ndt | 1.0 | NDT yaw -5.0° | CONSEQ@3.9 | CONSEQ@4.6 | correct -> ok (0.16 m) | ok (0.22 m) / ok (0.29 m) |
| lidar_extr_yaw_all_50 g07 t4_20261129_213831 | extrinsic dyaw_deg=5.0 | CONSEQ@3.6 | 0.06 | ndt 0.1 | ndt | 0.9 | NDT yaw -5.0° | CONSEQ@4.7 | CONSEQ@4.7 | correct -> ok (0.16 m) | ok (0.20 m) / ok (0.30 m) |
| lidar_extr_yaw_all_50 g12 t1_20261129_192353 | extrinsic dyaw_deg=5.0 | CONSEQ@6.5 | 0.09 | ndt 0.1 | ndt | 0.9 | NDT yaw -5.0° | ok (0.81 m) | ok (0.81 m) | monitor -> ok (0.81 m) | ok (0.25 m) / ok (0.35 m) |
| lidar_extr_yaw_all_50 g12 t2_20261129_192821 | extrinsic dyaw_deg=5.0 | CONSEQ@2.7 | 0.03 | ndt 0.0 | ndt | 1.0 | NDT yaw -5.0° | ok (0.74 m) | ok (0.74 m) | monitor -> ok (0.73 m) | ok (0.57 m) / ok (0.71 m) |
| lidar_extr_yaw_all_50 g12 t3_20261129_193218 | extrinsic dyaw_deg=5.0 | CONSEQ@2.9 | 0.02 | ndt 0.0 | ndt | 0.8 | NDT yaw -5.0° | ok (0.74 m) | ok (0.74 m) | monitor -> ok (0.73 m) | ok (0.52 m) / ok (0.67 m) |
| lidar_extr_yaw_all_ramp g07 t2_20261129_214234 | extrinsic dyaw_deg=5.0 | ok (0.70 m) | 8.24 | ndt 8.2 | ndt | 9.0 | NDT yaw -0.7° (+ndt_lat) | CONSEQ@26.1 | ok (0.51 m) | correct -> ok (0.17 m) | ok (0.09 m) / ok (0.09 m) |
| lidar_extr_yaw_all_ramp g07 t3_20261129_214615 | extrinsic dyaw_deg=5.0 | ok (0.69 m) | 7.60 | ndt 7.6 | ndt | 8.4 | NDT yaw -0.3° r2s | ok (0.18 m) | ok (0.52 m) | monitor -> ok (0.52 m) | ok (0.11 m) / ok (0.11 m) |
| lidar_extr_yaw_all_ramp g07 t4_20261129_215108 | extrinsic dyaw_deg=5.0 | ok (0.67 m) | 5.36 | ndt 5.4 | ndt | 6.2 | NDT yaw -0.4° r4s | ok (0.21 m) | ok (0.46 m) | monitor -> ok (0.46 m) | ok (0.10 m) / ok (0.10 m) |
| lidar_extr_yaw_all_ramp g12 t1_20261129_201647 | extrinsic dyaw_deg=5.0 | ok (0.16 m) | 8.50 | ndt 8.5 | ndt | 9.3 | NDT yaw -0.3° r2s (+ndt_lat) | ok (0.62 m) | ok (0.12 m) | monitor -> ok (0.11 m) | ok (0.12 m) / ok (0.13 m) |
| lidar_extr_yaw_all_ramp g12 t2_20261129_202443 | extrinsic dyaw_deg=5.0 | ok (0.15 m) | 7.14 | ndt 7.1 | ndt | 8.3 | NDT yaw -0.5° r4s | ok (0.06 m) | ok (0.09 m) | monitor -> ok (0.09 m) | ok (0.14 m) / ok (0.15 m) |
| lidar_extr_yaw_all_ramp g12 t3_20261129_203216 | extrinsic dyaw_deg=5.0 | ok (0.16 m) | 8.41 | ndt 8.4 | ndt | 9.2 | NDT yaw -0.3° r2s | ok (0.09 m) | ok (0.12 m) | monitor -> ok (0.12 m) | ok (0.13 m) / ok (0.14 m) |
| lidar_extr_yaw_top_20 g12 t1_20261129_193627 | extrinsic dyaw_deg=2.0 | ok (0.40 m) | 0.06 | ndt 0.1 | ndt | 0.9 | NDT yaw -1.9° | ok (0.28 m) | ok (0.29 m) | monitor -> ok (0.30 m) | ok (0.10 m) / ok (0.11 m) |
| lidar_extr_yaw_top_20 g12 t2_20261129_194311 | extrinsic dyaw_deg=2.0 | ok (0.39 m) | 0.06 | ndt 0.1 | ndt | 1.1 | NDT yaw -1.9° | ok (0.30 m) | ok (0.32 m) | monitor -> ok (0.31 m) | ok (0.09 m) / ok (0.15 m) |
| lidar_extr_yaw_top_20 g12 t3_20261129_194951 | extrinsic dyaw_deg=2.0 | ok (0.36 m) | 0.02 | ndt 0.0 | ndt | 0.8 | NDT yaw -1.9° | ok (0.28 m) | ok (0.28 m) | monitor -> ok (0.29 m) | ok (0.14 m) / ok (0.20 m) |
| lidar_extr_yaw_top_50 g12 t1_20261129_195547 | extrinsic dyaw_deg=5.0 | CONSEQ@16.4 | 0.01 | ndt 0.2 | ndt | 1.0 | NDT yaw -0.4° | ok (0.10 m) | CONSEQ@3.9 | monitor -> ok (0.72 m) | ok (0.39 m) / ok (0.56 m) |

## Summary

**LIDAR** (29 fault trials, 29 detected; Autoware consequential: 13)
- side decided: 29/29 consistency alarms, median 0.06 s after onset; right side (gyro for IMU faults, NDT for LiDAR faults): 29/29
- model right (extrinsic LiDAR: NDT yaw / lateral; IMU: bias / scale / frozen): 29/29
- twin fidelity (true fault, none) matches the trial: 26/29
- predicted consequential yes/no (estimated fault, worst plausible) matches: 24/26
- chosen: {'correct': 10, 'monitor': 16}; consequences prevented 10/10, caused 0
- a stop at the same decision time prevents: gate 7/10, MRM ramp 3/10, v1 step 4/10
- harmless in the trial (16): held out a source in 16, final correct/stop in 1 (stop 0)
- false alarms in the 60 s before onset: 0/29

