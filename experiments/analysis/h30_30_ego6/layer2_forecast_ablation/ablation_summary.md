# Forecaster ablation (7209 nominal windows, 24 IMU fault trials, 14 departures)

| forecaster/key | variant | thr@1% | nominal p99 | caught | lead min/med/max (s) | missed | no-dep in-alarm max / mean | I2 dP p99 | Brier (all) | AUROC (faults) |
|---|---|---|---|---|---|---|---|---|---|---|
| stgat/h | nominal | 0.750 | 0.750 | 7/14 | 3.3 / 3.8 / 4.1 | bias_008/007/t2, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t1, stuck/012/t2, stuck/012/t3 | 0.55 / 0.178 | nan | 0.0560 | 0.772 |
| stgat/h | evidence | 0.750 | 0.750 | 14/14 | 2.3 / 3.5 / 4.5 | - | 0.11 / 0.023 | 0.000 | 0.0618 | 0.963 |
| stgat/kin | nominal | 0.595 | 0.595 | 7/14 | 3.2 / 3.8 / 4.1 | bias_008/007/t2, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t1, stuck/012/t2, stuck/012/t3 | 0.56 / 0.195 | nan | 0.0515 | 0.8 |
| stgat/kin | evidence | 0.595 | 0.595 | 14/14 | 2.6 / 3.5 / 4.7 | - | 0.12 / 0.026 | 0.000 | 0.0699 | 0.95 |
| plan/h | nominal | 0.290 | 0.290 | 0/14 | - | bias_003/007/t1, bias_003/007/t3, bias_008/007/t1, bias_008/007/t2, bias_008/007/t3, scale/007/t1, scale/007/t2, scale/007/t3, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t1, stuck/012/t2, stuck/012/t3 | 0.08 / 0.035 | nan | 0.0093 | 0.494 |
| plan/h | evidence | 0.290 | 0.290 | 11/14 | 0.5 / 2.7 / 3.3 | bias_003/007/t1, bias_003/007/t3, bias_008/007/t3 | 0.17 / 0.049 | 0.000 | 0.0056 | 0.808 |
| plan/kin | nominal | 0.249 | 0.249 | 3/14 | 0.5 / 0.5 / 0.5 | bias_003/007/t1, bias_003/007/t3, bias_008/007/t1, bias_008/007/t2, bias_008/007/t3, scale/007/t1, scale/007/t2, scale/007/t3, stuck/007/t1, stuck/007/t2, stuck/007/t3 | 0.15 / 0.029 | nan | 0.0106 | 0.544 |
| plan/kin | evidence | 0.249 | 0.249 | 11/14 | 0.5 / 2.8 / 3.5 | bias_003/007/t1, bias_003/007/t3, bias_008/007/t3 | 0.10 / 0.019 | 0.000 | 0.0042 | 0.849 |
| cv/h | nominal | 0.855 | 0.855 | 8/14 | 0.3 / 3.0 / 7.5 | bias_008/007/t2, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t2, stuck/012/t3 | 0.19 / 0.059 | nan | 0.0562 | 0.744 |
| cv/h | evidence | 0.855 | 0.855 | 14/14 | 1.7 / 3.0 / 7.5 | - | 0.10 / 0.026 | 0.000 | 0.0384 | 0.992 |
| cv/kin | nominal | 0.710 | 0.710 | 0/14 | - | bias_003/007/t1, bias_003/007/t3, bias_008/007/t1, bias_008/007/t2, bias_008/007/t3, scale/007/t1, scale/007/t2, scale/007/t3, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t1, stuck/012/t2, stuck/012/t3 | 0.45 / 0.066 | nan | 0.0281 | 0.66 |
| cv/kin | evidence | 0.710 | 0.710 | 14/14 | 1.1 / 2.2 / 3.7 | - | 0.04 / 0.011 | 0.000 | 0.0106 | 0.992 |
| ctrv/h | nominal | 0.684 | 0.684 | 3/14 | 0.6 / 3.3 / 3.6 | bias_008/007/t2, bias_008/007/t3, scale/007/t1, scale/007/t2, scale/007/t3, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t1, stuck/012/t2, stuck/012/t3 | 0.13 / 0.049 | nan | 0.0295 | 0.654 |
| ctrv/h | evidence | 0.684 | 0.684 | 14/14 | 2.3 / 3.3 / 7.2 | - | 0.10 / 0.032 | 0.000 | 0.0184 | 0.993 |
| ctrv/kin | nominal | 0.615 | 0.615 | 2/14 | 2.2 / 2.2 / 2.3 | bias_003/007/t1, bias_003/007/t3, bias_008/007/t2, scale/007/t1, scale/007/t2, scale/007/t3, stuck/007/t1, stuck/007/t2, stuck/007/t3, stuck/012/t1, stuck/012/t2, stuck/012/t3 | 0.46 / 0.103 | nan | 0.0264 | 0.661 |
| ctrv/kin | evidence | 0.615 | 0.615 | 14/14 | 1.9 / 2.6 / 3.5 | - | 0.06 / 0.015 | 0.000 | 0.0091 | 0.99 |

Plan fallback to cv: nominal 0.0%, fault windows 13.8%.

## Lead time per departure trial (s; MISS = not caught)

| trial | stgat/h evidence | stgat/kin evidence | plan/h evidence | plan/kin evidence | cv/h evidence | cv/kin evidence | ctrv/h evidence | ctrv/kin evidence |
|---|---|---|---|---|---|---|---|---|
| imu_bias_003/goal_007/t1_20261122_051305 | 3.3 | 3.3 | MISS | MISS | 3.1 | 1.1 | 3.3 | 3.1 |
| imu_bias_003/goal_007/t3_20261122_053747 | 3.8 | 3.8 | MISS | MISS | 3.2 | 1.6 | 3.8 | 3.0 |
| imu_bias_008/goal_007/t1_20261122_055545 | 4.1 | 3.9 | 0.5 | 0.5 | 7.5 | 2.1 | 3.3 | 2.5 |
| imu_bias_008/goal_007/t2_20261122_060917 | 2.3 | 2.7 | 3.3 | 3.5 | 2.3 | 2.3 | 2.3 | 2.3 |
| imu_bias_008/goal_007/t3_20261122_062002 | 4.2 | 4.2 | MISS | MISS | 7.4 | 1.8 | 7.2 | 2.2 |
| imu_scale/goal_007/t1_20261122_063255 | 3.2 | 3.2 | 2.6 | 2.8 | 2.6 | 2.8 | 3.0 | 3.0 |
| imu_scale/goal_007/t2_20261122_064105 | 3.9 | 3.9 | 2.7 | 2.9 | 1.7 | 3.7 | 3.7 | 3.5 |
| imu_scale/goal_007/t3_20261122_064958 | 2.7 | 2.7 | 2.7 | 2.7 | 2.5 | 2.7 | 2.9 | 2.5 |
| imu_stuck/goal_007/t1_20261122_070856 | 2.5 | 2.7 | 3.1 | 3.1 | 2.9 | 3.1 | 3.1 | 3.1 |
| imu_stuck/goal_007/t2_20261122_071728 | 2.4 | 2.6 | 3.0 | 3.0 | 2.8 | 2.8 | 2.8 | 2.8 |
| imu_stuck/goal_007/t3_20261122_072607 | 2.6 | 2.8 | 3.0 | 3.0 | 3.0 | 3.0 | 3.0 | 3.0 |
| imu_stuck/goal_012/t1_20261122_071259 | 4.5 | 4.7 | 2.1 | 2.3 | 4.3 | 2.1 | 4.5 | 2.5 |
| imu_stuck/goal_012/t2_20261122_072140 | 4.1 | 4.1 | 1.9 | 2.1 | 4.1 | 1.5 | 4.1 | 2.1 |
| imu_stuck/goal_012/t3_20261122_072938 | 4.1 | 4.1 | 1.9 | 2.3 | 3.9 | 1.7 | 3.9 | 1.9 |

## In-fault alarm fraction, no-departure trials (evidence variant)

| trial | stgat/h evidence | stgat/kin evidence | plan/h evidence | plan/kin evidence | cv/h evidence | cv/kin evidence | ctrv/h evidence | ctrv/kin evidence |
|---|---|---|---|---|---|---|---|---|
| imu_bias_003/goal_007/t2_20261122_052425 | 0.11 | 0.12 | 0.00 | 0.00 | 0.10 | 0.00 | 0.08 | 0.02 |
| imu_bias_003/goal_012/t1_20261122_051725 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| imu_bias_003/goal_012/t2_20261122_052920 | 0.00 | 0.00 | 0.04 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| imu_bias_003/goal_012/t3_20261122_054716 | 0.00 | 0.00 | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| imu_bias_008/goal_012/t1_20261122_060329 | 0.01 | 0.02 | 0.12 | 0.03 | 0.05 | 0.04 | 0.06 | 0.04 |
| imu_bias_008/goal_012/t2_20261122_061346 | 0.06 | 0.07 | 0.14 | 0.05 | 0.05 | 0.03 | 0.10 | 0.03 |
| imu_bias_008/goal_012/t3_20261122_062630 | 0.04 | 0.04 | 0.17 | 0.10 | 0.05 | 0.04 | 0.08 | 0.06 |
| imu_scale/goal_012/t1_20261122_063652 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| imu_scale/goal_012/t2_20261122_064449 | 0.00 | 0.01 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| imu_scale/goal_012/t3_20261122_070401 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |

## Same, nominal variant (2a only)

| trial | stgat/h nominal | stgat/kin nominal | plan/h nominal | plan/kin nominal | cv/h nominal | cv/kin nominal | ctrv/h nominal | ctrv/kin nominal |
|---|---|---|---|---|---|---|---|---|
| imu_bias_003/goal_007/t1_20261122_051305 | 3.3 | 3.3 | MISS | MISS | 2.9 | MISS | 3.3 | MISS |
| imu_bias_003/goal_007/t3_20261122_053747 | 3.8 | 3.8 | MISS | MISS | 3.2 | MISS | 3.6 | MISS |
| imu_bias_008/goal_007/t1_20261122_055545 | 3.9 | 3.9 | MISS | MISS | 7.5 | MISS | 0.6 | 2.3 |
| imu_bias_008/goal_007/t2_20261122_060917 | MISS | MISS | MISS | MISS | MISS | MISS | MISS | MISS |
| imu_bias_008/goal_007/t3_20261122_062002 | 4.0 | 4.0 | MISS | MISS | 7.4 | MISS | MISS | 2.2 |
| imu_scale/goal_007/t1_20261122_063255 | 3.4 | 3.2 | MISS | MISS | 0.3 | MISS | MISS | MISS |
| imu_scale/goal_007/t2_20261122_064105 | 4.1 | 4.1 | MISS | MISS | 0.5 | MISS | MISS | MISS |
| imu_scale/goal_007/t3_20261122_064958 | 3.3 | 3.3 | MISS | MISS | 1.1 | MISS | MISS | MISS |
| imu_stuck/goal_007/t1_20261122_070856 | MISS | MISS | MISS | MISS | MISS | MISS | MISS | MISS |
| imu_stuck/goal_007/t2_20261122_071728 | MISS | MISS | MISS | MISS | MISS | MISS | MISS | MISS |
| imu_stuck/goal_007/t3_20261122_072607 | MISS | MISS | MISS | MISS | MISS | MISS | MISS | MISS |
| imu_stuck/goal_012/t1_20261122_071259 | MISS | MISS | MISS | 0.5 | 4.3 | MISS | MISS | MISS |
| imu_stuck/goal_012/t2_20261122_072140 | MISS | MISS | MISS | 0.5 | MISS | MISS | MISS | MISS |
| imu_stuck/goal_012/t3_20261122_072938 | MISS | MISS | MISS | 0.5 | MISS | MISS | MISS | MISS |
| imu_bias_003/goal_007/t2_20261122_052425 | 0.11 | 0.11 | 0.00 | 0.00 | 0.09 | 0.00 | 0.07 | 0.01 |
| imu_bias_003/goal_012/t1_20261122_051725 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 | 0.00 |
| imu_bias_003/goal_012/t2_20261122_052920 | 0.01 | 0.01 | 0.04 | 0.00 | 0.01 | 0.01 | 0.01 | 0.01 |
| imu_bias_003/goal_012/t3_20261122_054716 | 0.00 | 0.00 | 0.02 | 0.00 | 0.00 | 0.00 | 0.01 | 0.00 |
| imu_bias_008/goal_012/t1_20261122_060329 | 0.55 | 0.56 | 0.03 | 0.02 | 0.14 | 0.02 | 0.05 | 0.03 |
| imu_bias_008/goal_012/t2_20261122_061346 | 0.54 | 0.55 | 0.04 | 0.15 | 0.19 | 0.07 | 0.13 | 0.37 |
| imu_bias_008/goal_012/t3_20261122_062630 | 0.55 | 0.55 | 0.08 | 0.11 | 0.16 | 0.45 | 0.11 | 0.46 |
| imu_scale/goal_012/t1_20261122_063652 | 0.01 | 0.07 | 0.05 | 0.00 | 0.00 | 0.05 | 0.04 | 0.06 |
| imu_scale/goal_012/t2_20261122_064449 | 0.00 | 0.03 | 0.04 | 0.00 | 0.00 | 0.03 | 0.03 | 0.05 |
| imu_scale/goal_012/t3_20261122_070401 | 0.00 | 0.05 | 0.06 | 0.00 | 0.00 | 0.03 | 0.04 | 0.04 |
