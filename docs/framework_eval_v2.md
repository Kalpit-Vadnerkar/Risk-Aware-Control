# Framework evaluator v2 (2026-12-03)

`experiments/scripts/framework_eval_v2.py`. Detection is v1's, unchanged (same floors).
Everything after the alarm is new.

## What changed from v1

1. **One test replaces the attribution rules.**
   - Every fault model is fitted to the same evidence window and scored by BIC.
   - The models: none, gyro bias, gyro scale, gyro frozen, NDT yaw offset (step or ramp),
     NDT lateral offset.
   - The evidence is three residual channels:
     - C, NDT heading minus the gyro;
     - K, the steering-derived yaw rate minus the gyro;
     - Y, NDT sideways motion.
   - Each model is a short equation predicting all three channels.
   - Channel noise comes from fault-free drives only
     (`experiments/configs/framework_eval_v2_noise.json`).
   - One margin, ΔBIC = 10 (Kass & Raftery's "very strong"), decides which side is at
     fault and which models stay plausible.
   - The response must be safe under every plausible model.
2. **Hold-out at the alarm.** Once the side is decided, the suspect source leaves the EKF
   0.3 s later. This needs no size:
   - gyro side: the gyro is substituted;
   - NDT side: NDT is switched off and the EKF dead-reckons.

   The final choice (monitor / correct / stop) comes once the estimate settles (it moves
   less than 10 % over 0.5 s).
3. **Real stop interfaces.**
   - Gate external emergency (the framework's stop): 0.2 s delay, then −2.4 m/s².
   - MRM: 0.2 s delay, then a 1.5 m/s³ ramp to −2.5 m/s².
   - v1's instant step is kept as a comparison row.
4. **Twin change.** A frozen-gyro window can carry its fitted level (`value`).

## Constants (set before scoring)

- ΔBIC 10, evidence window from 3 s before the alarm, test re-run every 0.1 s.
- Settled: < 10 % change over 0.5 s, at most 6 s.
- Change-time grid: every NDT sample gap. This was fixed while probing dev trials: a 0.2 s
  grid misplaced steps by one sample.

## Results

| | v1 dev | v2 dev | v1 held-out LiDAR | v2 held-out LiDAR |
|---|---|---|---|---|
| Right source (side) | – | IMU 31/31, LiDAR 11/14 | – | 29/29, median 0.06 s after onset |
| Consequence predicted yes/no | 30/30, 10/10 | 29/30, 10/10 | 23/26 | 24/26 |
| Consequences prevented | 17/17, 3/3 | 16/17, 3/3 | 1/10 | **8/10** |
| Caused | 0 | 0 | 0 | 0 |

- **Stop alone at v2's decision time** (held-out LiDAR): gate 4/10, MRM ramp 2/10, v1 step
  4/10. At speed, braking cannot beat a 2–3 s deadline. Pulling the faulty source out
  early is what prevents the consequences.
- **Misses:**
  - **Dev `imu_scale` goal_012 t2:** read as a small bias at a low yaw rate, predicted
    harmless. v1 got this one right.
  - **Held-out `extr_dy_all_10` goal_012 t3:** the correction came too late.
  - **Held-out `extr_yaw_top_50` goal_012 t1:** the top-LiDAR-only offset was sized at
    −0.4° against 5° injected, so it was predicted harmless.
- **Cost:**
  - Every harmless IMU trial (13/13) had its gyro substituted for about 1 s before release.
  - 16/16 harmless held-out LiDAR trials had NDT held out briefly.
  - No harmless drive was stopped.

## Status of the held-out claim

The LiDAR replication was scored by v1 first, and v1's failure there (prevention 1/10)
motivated acting at the alarm. No v2 rule or constant was tuned on held-out rows, but the
design was informed by their aggregate. So v2's 8/10 is **semi-held-out**. The clean test is
the IMU sweep, which is not collected yet; score it with `--split heldout` and freeze v2
first.
