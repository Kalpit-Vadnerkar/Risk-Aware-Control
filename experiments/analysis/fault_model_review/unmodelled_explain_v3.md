# Faults outside the library: explain step explain_v3 (open-loop injection)

1206 injections: 13 fault-free drives x onsets every 20 s (moving > 2 m/s; 'turn' = truth yaw rate > 0.1 rad/s within 8 s) x 18 faults. Side = the best model's side at the final decision. Side right = the faulty sensor's side (v2 has no steering side). Ahead = the fault's total effect on C, K, Y at decision + 10 s, model vs truth, 1/sigma weighted; good = relative error <= 0.3.

| fault | library | n | detected | detect s (median) | side right | side wrong | undecided | best model (top) | ahead scored | point good | rel. error median | band covers truth | band width median |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| gyro_bias | yes | 67 | 67 | 0.22 | 62 | 5 | 0 | gyro:b 37, gyro:b+d+c 9, gyro:b+c 9 | 67 | 47 | 0.04 | 67 | 2.56 |
| gyro_scale | yes | 67 | 48 | 0.77 | 47 | 1 | 0 | gyro:c 29, gyro:b 9, gyro:b+c 6 | 46 | 30 | 0.18 | 45 | 15.76 |
| gyro_frozen | yes | 67 | 53 | 1.55 | 47 | 6 | 0 | gyro:b+c 29, gyro:b+d+c 9, ndt_both:spline 5 | 53 | 32 | 0.19 | 48 | 2.56 |
| ndt_yaw_step | yes | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_both:a 49, ndt_yaw:a 18 | 67 | 67 | 0.01 | 67 | 1.74 |
| ndt_lat_step | yes | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_lat:a 44, ndt_both:a 23 | 67 | 67 | 0.03 | 67 | 0.19 |
| gyro_sine | no | 67 | 67 | 0.52 | 61 | 6 | 0 | gyro:b+d+c 38, gyro:spline 15, gyro:b+c 4 | 59 | 0 | 72.08 | 59 | 168.72 |
| gyro_intermit | no | 67 | 67 | 0.15 | 63 | 4 | 0 | gyro:b 26, gyro:b+d+c 21, gyro:spline 8 | 67 | 2 | 0.98 | 67 | 7.12 |
| gyro_drift | no | 67 | 67 | 1.05 | 58 | 9 | 0 | gyro:b+d 44, ndt_both:spline 8, gyro:b+c 6 | 67 | 45 | 0.06 | 58 | 1.25 |
| gyro_bias_scale | no | 67 | 67 | 0.30 | 65 | 2 | 0 | gyro:b 39, gyro:b+c 11, gyro:c 8 | 67 | 42 | 0.13 | 67 | 3.54 |
| gyro_delay | no | 67 | 47 | 3.35 | 34 | 13 | 0 | ndt_both:spline 11, gyro:spline 10, gyro:b+c 8 | 42 | 1 | 8.53 | 42 | 44.99 |
| ndt_yaw_drift | no | 67 | 67 | 1.05 | 60 | 7 | 0 | ndt_yaw:d 38, ndt_both:spline 16, gyro:b 6 | 67 | 56 | 0.06 | 66 | 1.66 |
| ndt_yaw_sine | no | 67 | 67 | 0.12 | 12 | 55 | 0 | gyro:b+d 25, gyro:b+d+c 18, gyro:b+c 12 | 67 | 0 | 230.38 | 66 | 282.79 |
| ndt_yaw_lat | no | 67 | 67 | 0.02 | 67 | 0 | 0 | ndt_both:a 67 | 67 | 67 | 0.02 | 67 | 0.00 |
| ndt_lat_drift | no | 67 | 67 | 0.70 | 66 | 1 | 0 | ndt_lat:d 53, ndt_both:spline 11, ndt_lat:spline 2 | 67 | 55 | 0.07 | 66 | 1.85 |
| ndt_lon_step | no | 67 | 32 | 4.47 | 31 | 1 | 0 | ndt_lat:d 25, ndt_both:spline 3, ndt_yaw:a+d 1 | 32 | 19 | 0.28 | 29 | 1.42 |
| ndt_latency | no | 67 | 47 | 0.12 | 47 | 0 | 0 | ndt_both:spline 19, ndt_yaw:a+d 12, ndt_both:a 9 | 28 | 0 | 17.36 | 21 | 22.84 |
| steer_offset | no | 67 | 67 | 0.32 | 67 | 0 | 0 | steer:c 44, steer:b+c 11, steer:b 9 | 67 | 53 | 0.06 | 67 | 1.93 |
| steer_scale | no | 67 | 32 | 3.92 | 31 | 1 | 0 | steer:c 24, steer:spline 5, steer:b+c 2 | 32 | 7 | 0.34 | 31 | 1.35 |

By onset place (unmodelled faults only):

| where | detected | side right | point good / scored | band covers / scored |
|---|---|---|---|---|
| straight | 540/650 | 491/540 | 280/515 | 509/515 |
| turn | 221/221 | 171/221 | 67/214 | 197/214 |
