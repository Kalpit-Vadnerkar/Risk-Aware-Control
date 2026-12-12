# Detection -> consequence -> response, per fault

Harmful = recorded road-edge departure or lane exit within onset + 60 s (stock: no response; live: with the supervisor). Twin on stock = offline v3 on the stock recording, prediction for "carry on" vs the recorded outcome. Predicted harmful = ANY hypothesis consequential under monitor (with the 0.08 m release guard), the prediction the decision rests on (first decision).

| fault | detected (episodes) | delay s (med) | harmful, stock | twin on stock TP/FN/FP/TN | predicted harmful, live | action (trials) | correction necessary | harmful, live | peak dev m stock -> live | release s after fault end (med) | premature releases | held to end | alarm >2 s late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_bias_003 | 21/21 | 0.21 | 0/6 | 0/0/6/0 | 6/6 | correct 6 | no | 0/6 | 0.46 -> 0.07 | 2.73 | 0 | 0 | 0 |
| imu_bias_008 | 21/21 | 0.11 | 2/6 | 2/0/4/0 | 6/6 | correct 6 | 2/6 | 0/6 | 1.00 -> 0.10 | 2.91 | 0 | 0 | 0 |
| imu_scale | 12/18 | 2.09 | 6/6 | 6/0/0/0 | 6/6 | correct 6 | yes | 0/6 | 2.94 -> 0.04 | 2.91 | 0 | 3 | 0 |
| imu_stuck | 18/18 | 2.94 | 6/6 | 6/0/0/0 | 6/6 | correct 6 | yes | 0/6 | 2.12 -> 0.06 | 2.91 | 0 | 0 | 0 |
| lidar_extr_dy_all_10 | 6/6 | 0.02 | 7/7 | 7/0/0/0 | 6/6 | correct 6 | yes | 1/6 | 0.84 -> 0.43 | 2.94 | 0 | 0 | 0 |
| lidar_extr_yaw_all_20 | 6/6 | 0.01 | 0/7 | 0/0/0/7 | 6/6 | correct 6 | no | 0/6 | 0.41 -> 0.18 | 2.91 | 0 | 0 | 0 |
| lidar_extr_yaw_all_50 | 6/6 | 0.04 | 7/7 | 7/0/0/0 | 6/6 | correct 6 | yes | 0/6 | 0.78 -> 0.29 | 2.93 | 0 | 0 | 0 |
| lidar_extr_yaw_top_50 | 6/6 | 0.32 | 2/2 | 0/2/0/0 | 6/6 | correct 4 stop 2 | yes | 3/6 | 0.71 -> 0.82 | 2.94 | 1 | 0 | 0 |
| lidar_range_all_08 | 6/6 | 0.42 | 0/1 | 0/0/1/0 | 3/6 | monitor 3 stop 3 | no | 0/6 | 0.20 -> 0.20 | 4.04 | 0 | 3 | 6 |

Nominal: 6 live drives, actions {'none': 6}, harmful 0/6.
