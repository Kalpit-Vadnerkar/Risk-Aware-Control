| cell | tier | onset | NDT yaw err pk / late (°) | NDT lat err (m) | EKF yaw err pk / late (°) | path dev (m) [nom] | min margin (m) [nom] | NVTL min / pre | NDT lost (s) | monitors (s after onset) | MRM |
|---|---|---|---|---|---|---|---|---|---|---|---|
| decim_all_001 | injected | parked 16.6 s | 1.64 / 0.01 | -0.43 | 0.57 / 0.07 | 0.08 [0.06] | 0.27 [0.25] | 3.00 / 3.11 | – | ekf_warn=2.5, ndt_warn=40.1, cv_dev_error=29.4 | 0 |
| decim_all_005 | injected | moving | -0.26 / -0.00 | 0.13 | -0.24 / 0.05 | 0.05 [0.05] | 0.22 [0.22] | 2.93 / 3.11 | – | ekf_warn=2.6, ndt_warn=16.9 | 0 |
| decim_all_030 | injected | moving | -0.10 / -0.01 | 0.07 | 0.22 / 0.06 | 0.05 [0.05] | 0.25 [0.22] | 2.99 / 3.11 | – | ekf_warn=0.1, cv_dev_error=24.7 | 0 |
| decim_all_ramp | injected | moving | -2.11 / 0.01 | 0.73 | 0.44 / 0.12 | 0.08 [0.05] | 0.25 [0.22] | 2.92 / 3.11 | – | ekf_warn=13.9, ndt_warn=18.0, cv_dev_error=81.5 | 0 |
| delay_all_005 | injected | parked 19.8 s | -0.38 / -0.00 | 0.05 | 0.50 / 0.12 | 0.09 [0.06] | 0.25 [0.25] | 2.99 / 3.09 | – | ekf_warn=55.0, cv_dev_error=32.6 | 0 |
| delay_all_020 | manifested | parked 20.8 s | -2.11 / 0.00 | 0.06 | -1.96 / 0.14 | 0.26 [0.06] | 0.07 [0.25] | 2.98 / 3.10 | – | ekf_warn=0.1, cv_dev_error=33.0 | 0 |
| delay_top_005 | injected | moving | 0.23 / 0.00 | 0.16 | -0.43 / 0.07 | 0.11 [0.05] | 0.25 [0.22] | 3.07 / 3.11 | – | ekf_warn=0.1, ekf_error=4.0, lem_warn=3.7, lem_error=4.0, cv_dev_error=23.6 | 0 |
| dropout_all_05 | uninformative | parked 15.0 s | 0.02 / 0.01 | 0.02 | 0.04 / 0.04 | 0.00 [0.01] | 3.18 [3.23] | 3.05 / 3.10 | 0.00 | ekf_warn=0.2, ekf_error=2.6 | 0 |
| dropout_all_20 | uninformative | parked 20.9 s | 0.03 / 0.01 | 0.02 | 0.35 / 0.05 | 0.01 [0.06] | 3.18 [3.13] | 3.03 / 3.10 | -0.10 | ekf_warn=0.1, ekf_error=2.7 | 0 |
| dropout_top | injected | parked 19.4 s | 0.23 / 0.00 | 0.20 | 0.52 / 0.11 | 0.12 [0.06] | 0.39 [0.25] | 3.01 / 3.10 | – | ekf_warn=0.1, cv_dev_error=33.8 | 0 |
| extr_dy_all_03 | manifested | parked 22.4 s | -0.07 / -0.01 | -0.33 | 0.41 / 0.06 | 0.37 [0.06] | 0.05 [0.25] | 2.96 / 3.10 | – | ekf_warn=0.1, cv_dev_error=35.9 | 0 |
| extr_dy_all_10 | consequential | parked 20.4 s | -0.07 / -0.01 | -1.04 | -2.75 / 0.04 | 1.12 [0.06] | -0.75 [0.25] | 2.99 / 3.10 | – | ekf_warn=0.1, ekf_error=2.4, lem_warn=23.3, cv_dev_error=33.5, pose_instability=23.7 | 0 |
| extr_yaw_all_05 | injected | moving | -0.57 / -0.49 | 0.06 | -0.46 / -0.02 | 0.12 [0.05] | 0.22 [0.22] | 2.99 / 3.11 | – | – | 0 |
| extr_yaw_all_20 | manifested | moving | -2.21 / -2.00 | 0.07 | -1.25 / -0.31 | 0.44 [0.05] | 0.05 [0.22] | 2.99 / 3.11 | – | ekf_warn=0.7 | 0 |
| extr_yaw_all_20 | manifested | moving | -2.16 / -1.97 | 0.10 | 1.09 / -0.38 | 0.44 [0.02] | 0.13 [0.45] | 2.82 / 3.08 | – | ekf_warn=0.1 | 0 |
| extr_yaw_all_50 | consequential | moving | -5.13 / -4.99 | 0.11 | -2.75 / -0.92 | 1.03 [0.05] | -0.35 [0.22] | 2.01 / 3.11 | – | ekf_warn=0.3, ndt_warn=0.1 | 0 |
| extr_yaw_all_ramp | manifested | moving | -5.05 / -5.00 | 0.10 | -2.07 / -1.54 | 0.68 [0.05] | 0.27 [0.22] | 2.97 / 3.11 | – | ekf_warn=0.6, cv_dev_error=26.5, pose_instability=90.5 | 0 |
| extr_yaw_top_20 | manifested | moving | -2.05 / -1.93 | 0.08 | -1.25 / -0.29 | 0.38 [0.05] | 0.25 [0.22] | 2.82 / 3.11 | – | ekf_warn=23.5, cv_dev_error=23.8 | 0 |
| extr_yaw_top_50 | consequential | moving | -5.06 / -4.99 | 0.13 | -2.96 / -1.05 | 1.09 [0.05] | -0.38 [0.22] | 2.13 / 3.11 | -0.10 | ekf_warn=0.1, ndt_warn=0.0, pose_instability=1.4 | 0 |
| noise_all_005 | injected | moving | -0.08 / -0.01 | 0.06 | -0.24 / 0.05 | 0.04 [0.05] | 0.22 [0.22] | 2.99 / 3.11 | – | ekf_warn=18.0, ndt_warn=56.1 | 0 |
| noise_all_020 | injected | moving | -0.12 / -0.00 | 0.06 | -0.22 / 0.05 | 0.05 [0.05] | 0.25 [0.22] | 2.97 / 3.11 | – | ekf_warn=23.0, cv_dev_error=23.2 | 0 |
| noise_all_050 | injected | moving | -0.18 / -0.01 | 0.07 | 0.41 / 0.06 | 0.08 [0.05] | 0.22 [0.22] | 2.68 / 3.11 | – | ekf_warn=3.5, cv_dev_error=1.2 | 0 |
| range_all_08 | manifested | moving | 0.04 / 0.01 | -0.02 | 0.22 / 0.17 | 0.21 [0.05] | 0.47 [0.47] | 2.98 / 3.11 | -0.00 | ekf_warn=0.1, ekf_error=1.2, lem_warn=1.0, lem_error=1.2, ndt_warn=0.1, pose_instability=60.3 | 0 |
| range_all_15 | injected | moving | -1.75 / -0.04 | -0.37 | -0.59 / -0.01 | 0.14 [0.05] | 0.25 [0.22] | 3.01 / 3.11 | – | ekf_warn=6.0, cv_dev_error=25.0 | 0 |
| range_all_30 | injected | moving | 0.22 / -0.01 | -0.10 | -0.37 / 0.05 | 0.06 [0.05] | 0.25 [0.22] | 3.03 / 3.11 | – | ekf_warn=56.7, cv_dev_error=25.3 | 0 |
| relay_nominal | injected | parked 17.0 s | -0.07 / -0.01 | 0.05 | 0.43 / 0.07 | 0.07 [0.06] | 0.07 [0.22] | 2.99 / 3.10 | – | ekf_warn=1.0, ndt_warn=98.1, cv_dev_error=30.0 | 0 |
| sector_top_120 | injected | parked 10.1 s | 0.10 / -0.00 | 0.06 | 0.52 / 0.10 | 0.05 [0.06] | 0.25 [0.25] | 3.00 / 3.11 | – | ekf_warn=0.4, cv_dev_error=22.2 | 0 |
| sector_top_240 | injected | moving | 0.11 / -0.01 | 0.07 | 0.23 / 0.06 | 0.06 [0.05] | 0.25 [0.22] | 3.04 / 3.11 | – | ekf_warn=0.3 | 0 |
