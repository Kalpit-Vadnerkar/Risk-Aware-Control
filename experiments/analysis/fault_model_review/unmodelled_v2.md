# Faults outside the library: explain step v2 (open-loop injection)

1206 injections: 13 fault-free drives x onsets every 20 s (moving > 2 m/s; 'turn' = truth yaw rate > 0.1 rad/s within 8 s) x 18 faults. Side = the best model's side at the final decision. Side right = the faulty sensor's side (v2 has no steering side). Ahead = the fault's total effect on C, K, Y at decision + 10 s, model vs truth, 1/sigma weighted; good = relative error <= 0.3.

| fault | library | n | detected | detect s (median) | side right | side wrong | undecided | best model (top) | ahead scored | point good | rel. error median | band covers truth | band width median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gyro_bias | yes | 67 | 67 | 0.22 | 63 | 4 | 0 | bias 35, frozen 24, scale 4 | 67 | 55 | 0.05 | 61 | 0.03 |
| gyro_scale | yes | 67 | 48 | 0.77 | 47 | 1 | 0 | scale 34, bias 10, frozen 3 | 46 | 28 | 0.19 | 44 | 0.00 |
| gyro_frozen | yes | 67 | 53 | 1.55 | 52 | 1 | 0 | frozen 43, scale 8, bias 1 | 52 | 41 | 0.08 | 43 | 0.00 |
| ndt_yaw_step | yes | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_yaw 67 | 67 | 67 | 0.01 | 67 | 0.00 |
| ndt_lat_step | yes | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_lat 67 | 67 | 67 | 0.03 | 67 | 0.00 |
| gyro_sine | no | 67 | 67 | 0.52 | 59 | 8 | 0 | bias 32, frozen 21, ndt_yaw 8 | 58 | 0 | 52.20 | 6 | 0.00 |
| gyro_intermit | no | 67 | 67 | 0.15 | 59 | 8 | 0 | bias 28, frozen 27, ndt_yaw 8 | 67 | 1 | 0.84 | 14 | 0.04 |
| gyro_drift | no | 67 | 67 | 1.05 | 67 | 0 | 0 | bias 32, frozen 21, scale 14 | 67 | 0 | 0.75 | 0 | 0.00 |
| gyro_bias_scale | no | 67 | 67 | 0.30 | 64 | 3 | 0 | bias 34, frozen 22, scale 8 | 67 | 40 | 0.17 | 56 | 0.08 |
| gyro_delay | no | 67 | 47 | 3.35 | 43 | 4 | 0 | bias 37, scale 5, ndt_yaw 4 | 42 | 3 | 7.98 | 7 | 0.00 |
| ndt_yaw_drift | no | 67 | 67 | 1.05 | 54 | 13 | 0 | ndt_yaw 54, bias 10, scale 3 | 67 | 0 | 0.61 | 12 | 0.00 |
| ndt_yaw_sine | no | 67 | 67 | 0.12 | 2 | 65 | 0 | frozen 33, bias 16, scale 16 | 67 | 1 | 3.18 | 3 | 0.00 |
| ndt_yaw_lat | no | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_yaw 67 | 67 | 64 | 0.21 | 66 | 0.00 |
| ndt_lat_drift | no | 67 | 67 | 0.70 | 66 | 1 | 0 | ndt_lat 66, bias 1 | 67 | 0 | 0.82 | 0 | 0.00 |
| ndt_lon_step | no | 67 | 32 | 4.47 | 31 | 1 | 0 | ndt_lat 31, bias 1 | 32 | 1 | 0.67 | 1 | 0.00 |
| ndt_latency | no | 67 | 47 | 0.12 | 45 | 2 | 0 | ndt_yaw 45, frozen 1, bias 1 | 27 | 0 | 17.64 | 1 | 0.00 |
| steer_offset | no | 67 | 0 | nan | 0 | 0 | 0 |  | 0 | 0 | nan | 0 | nan |
| steer_scale | no | 67 | 0 | nan | 0 | 0 | 0 |  | 0 | 0 | nan | 0 | nan |

By onset place (unmodelled faults only):

| where | detected | side right | point good / scored | band covers / scored |
|---|---|---|---|---|
| straight | 475/650 | 414/475 | 95/452 | 128/452 |
| turn | 187/221 | 143/187 | 15/176 | 38/176 |
