# IMU severity sweep: predictions before collection

Written 2026-11-29, before any sweep or H2 data existed. The only data used are the 24 IMU trials of 2026-11-22 (development data) and the 6 nominal goal_007/012 trials. Per `docs/preregistration_forecaster.md` this file is a prediction, not evidence. If the sweep data disagree with it, the model is what is wrong; this file stays as written.

- Code: `experiments/scripts/predict_imu_sweep.py` (`extract` needs ROS; `validate`, `predict` and `report` do not).
- Outputs: `validation.json` (calibrated model), `validation_source_only.json`, `predictions.json` (every run, the aggregates and the source parameters), `cache/` (compact per-trial extracts, 42 MB).
- Nothing in Autoware or AWSIM was launched.

## 1. What comes from source vs. what is assumed

### Source-derived facts (exact values in use, local patches included)

**gyro_odometer** (`autoware_core/localization/autoware_gyro_odometer/src/gyro_odometer_fusion.cpp`)
- The twist is the queue mean of the faulted gyro `angular_velocity.z` (`/sensing/imu/imu_data_faulted`, through the patched `gyro_odometer.launch.xml`) plus the mean wheel speed.
- Yaw-rate variance is the IMU variance (imu_corrector stddev 0.03 rad/s) divided by the queue size.
- Stop compensation zeroes `wz` only when `|wz| < 0.01` **and** `|vx| < 0.01`. A bias ≥ 0.01 rad/s therefore keeps integrating while the car waits at a red light.

**ekf_localizer** (`state_transition.cpp`, `ekf_module.cpp`, `ekf_localizer.param.yaml`)
- State x, y, yaw, yaw_bias, vx, wz. Predict at 50 Hz.
- Process noise: `proc_stddev_yaw_c` 0.005, `vx_c` 10.0, `wz_c` 5.0. Q is 0 on x, y and yaw_bias.
- **`yaw_bias` is not a gyro-rate bias.** It is a constant offset between heading and travel direction (`x += v cos(yaw + yaw_bias)`, Q = 0). The EKF has no state that can absorb a gyro rate bias. The `imu_bias_003` campaign text ("absorbed by the EKF yaw-bias state") is wrong. Only the NDT pose updates hold the error, at a steady state ψ_ss ∝ b.
- Pose smoothing is 5 steps. Twist smoothing is 4 steps, with a max queue of 4 (local override, was 2).
- The Mahalanobis gate is `sqrt(dᵀ P_prior⁻¹ d) > 49.5`. P is the EKF prior with **no R**.
  - At nominal P (σ_yaw ≈ 0.34°, σ_xy ≈ 0.05 m) it opens at about 17° of heading or 2.6 m of position.
  - In all 24 trials the recorded `pose_mahalanobis_distance` stayed ≤ 30: 3 for bias 0.03, 8–12 for bias 0.08.
  - **The gate never rejected NDT. NDT's own convergence is the binding limit.**
- When NDT poses stop arriving, `pose_no_update_count` rises: 50 cycles (1 s) gives WARN, 100 (2 s) gives ERROR.
  - The covariance-ellipse checks (3σ long axis 1.2 / 1.5 m, lateral 0.25 / 0.3 m) fire about 0.5 s later.
  - The EKF then dead-reckons on the faulted gyro, and the heading error grows at exactly the fault rate. For bias 0.08 the recorded slope is 4.58°/s = 0.080 rad/s.

**ndt_scan_matcher** (`ndt_scan_matcher_core.cpp`, `ndt_scan_matcher.param.yaml`)
- The initial guess is the EKF pose interpolated to the scan time.
- Search: `max_iterations` 30, `step_size` 0.1, resolution 2.0 m, `trans_epsilon` 0.01.
- Converged means `iteration_num < 30` (or oscillation) **and** NVTL > 2.3 (`converged_param_type` 1). Otherwise the pose is **not published** to the EKF. `skipping_publish_num` 5 gives an ERROR diagnostic.
- Fixed output covariance: xy 0.0225, yaw 0.000625. `covariance_estimation_type` 0.
- `initial_to_result_distance` > 3 m is only a WARN.
- There is no explicit heading basin parameter. The basin comes from 2 m voxels × 30 iterations of 0.1 m steps.

**MPC lateral** (`autoware_mpc_lateral_controller/src/mpc.cpp`, `mpc.hpp`, `vehicle_model_bicycle_kinematics.cpp`, `mpc.param.yaml`)
- Kinematic e_y / e_ψ / δ model with `steer_tau` 0.27 s and `input_delay` 0.24 s (delay-compensated).
- N = 50, dt = 0.1 s (5 s horizon).
- Weights: Q = diag(1.0, 0 + 0.3 v²), R = 1.0 + 0.25 v², lateral jerk 0.1 v², steer_acc 1e-6, terminal (1.0, 0.1 + 0.3 v²).
- `mpc_low_curvature_thresh_curvature` is 0.0 and the test is `|k| < 0.0`, so the low-curvature weights are never used.
- Steering command LPF is 3 Hz. Steer-rate limit is 40–60°/s.
- e_y and e_ψ are computed from the **EKF pose** against the nearest point of the planned trajectory.
- Beyond 3 m or 60° from the trajectory (`nearest_search.param.yaml`) the MPC fails and **holds the last steering**.
- Steering offset auto-removal is on (0.3 Hz). It is not modelled; see the gaps in section 5.
- What a heading error alone does (unconstrained first-move gain from these weights):
  - With a constant estimate heading error ψ, the closed loop settles at zero steering with a **physical lateral offset of (K_ψ/K_y)·ψ**.
  - That offset is 4.3 m/rad at 2 m/s, 6.7 at 4, 9.0 at 6, 11.2 at 8 and 14.4 at 11.1 m/s, i.e. **0.075 to 0.25 m per degree**.
  - The estimate's position stays correct, so the controller "sees" itself converging and never removes the offset.

**Longitudinal PID** (`pid.param.yaml`)
- kp 1.0, ki 0.1, kd 0; max_acc 3.0, min_acc −5.0.
- `enable_large_tracking_error_emergency: true` is **declared but never used** in `pid_longitudinal_controller.cpp`, so the PID has no tracking-error stop.

**vehicle_cmd_gate and vehicle**
- vehicle_cmd_gate limits: steer 1.0 rad, steer rate 1.0 rad/s, **lateral acceleration 5 m/s²** (|δ| ≤ atan(5L/v²): 0.11 rad at 11 m/s, 0.72 at 4 m/s), lateral jerk 7 m/s³.
- Vehicle: wheelbase 2.79 m, `max_steer_angle` 0.70 rad.

**Monitors**
- *pose_instability_detector* runs on a 0.5 s timer. It compares the EKF pose against dead reckoning with the gyro_odometer twist, i.e. the faulted gyro. Thresholds for a 0.5 s interval: yaw 0.0215 rad (1.23°), lateral 0.16 m, longitudinal 0.36 m.
  - It therefore fires only while NDT corrections pull the EKF away from the faulted gyro, at a correction rate > 0.043 rad/s.
  - It goes quiet once lock is lost.
  - It is present in only 9 of the 30 bags: all 6 bias_003 trials, scale/012/t3 and 2 nominal trials. In 7 of the 15 Autoware sessions of 2026-11-21/22 the node aborted (`cannot store a negative time point in rclcpp::Time`, at a reset between trials) and was not restarted. Respawn patch: README Autoware Modifications §10.
  - *Correction 2026-11-29:* the first version of this file said "absent from all 30 bags". That came from an extraction bug: the filter looked for the wrong status name, when the real one is `localization: pose_instability_detector`. The predictions themselves are unchanged.
- *localization_error_monitor*: EKF covariance ellipse, scale 3, long axis 1.2 / 1.5 m, lateral 0.25 / 0.3 m. This is the same test as the EKF's own, and it fires 0.4–0.5 s after the EKF WARN.
- *gyro_bias_scale_validator* reads the **unfaulted** `imu_raw` against the EKF yaw rate (threshold 0.009 rad/s, straight motion only). In the dev data it gave WARN only in stuck trials. It also WARNs 30% of the time in one nominal trial, so it is non-specific.
- *control_validator* `max_distance_deviation` 1.0 m is ERROR 2.4–3.2% of every nominal trial (non-specific). Yaw deviation warn / error is 0.5 / 1.0 rad.
- *lane_departure_checker*: only `boundary_departure_checker` with `boundary_types_to_detect: [curbstone]` is enabled. It stayed at level 0 in all 30 bags, including the 14 road departures. **Predicted never to fire.**
- *MRM (Arm A, `autoware-main.yaml`)*: localization, planning and perception are removed from `/autoware/modes/autonomous`. The only fault-reachable leaf is `/autoware/control/emergency_braking` (AEB).
  - AEB reads the **unfaulted** `/sensing/imu/imu_data` plus the MPC predicted path, against the obstacle pointcloud.
  - So an IMU fault reaches MRM only through AEB, i.e. when the car physically heads at an obstacle.
  - `mrm_handler` `timeout_operation_mode_availability` is 1.0 (local, was 0.5).
  - Dev data: AEB → MRM on 9/9 goal_007 non-graze departures, 0.1–0.3 s after the departure. It fired 0/3 times on goal_012 departures, 0/2 on bias_003 grazes, and once early (bias_008/007/t2, 0.9 s after onset).

### Modelling assumptions (not from source)

| Assumption | Value | Basis |
|---|---|---|
| NDT lock vs. EKF heading error | logistic, P = 0.5 at 6.9°, slope 2.12/deg (95% at 5.5°, 44% at 7°); no lock if position error > 3 m; per-seed centre ± 0.5° | dev-data lock table (`findings.md` §4). Not location-dependent. |
| NDT measurement when locked | truth + N(0, 0.03°, 0.025 m), 10 Hz, 0.12 s latency, fused at the stamp's state | nominal NDT error p99 0.08° / 0.06 m. Latency has no effect when fused at the delay slot. |
| **R_yaw scale 1.5** (the only calibrated knob) | NDT yaw variance × 1.5 | The source value (1.0) gives ψ_ss 17–20% low on all 24 trials. 1.5 was fitted on three bias windows. Both versions are reported. |
| Smoothing | each NDT / twist message fused once with R, not 5 / 4 times with 5R / 4R | same information. Re-use without delay compensation added a 0.9° nominal turn error (data 0.31°). |
| Plant steering | delay 0.24 s + first-order 0.27 s = the MPC's own model | AWSIM actuator not checked. Varying it (0.12 / 0.15) changes stuck timing by 1–5 s. |
| Speed | exogenous: the trial's own recorded speed (validation) or one of 3 nominal speed profiles (prediction) | the PID follows the plan; no braking-on-fault modelled (AEB is not modelled) |
| Reference path | the nominal t1 truth path (0.5 m), curvature over ± 3 m | `route_arcs.json` xy is up to 6 m off the driven path on part of goal_012 |
| Onsets | the real `onset_gates.py` firings from `onset_gate_dry_run/summary.json` on the same 3 nominal drives; first firing after runway clear (s = 67 / 80 m from dev fault logs); zone-gated scale as `fault_injector` (15 m start / 8 m end radius, 10 s off) | |
| Departure | margin = drivable-area SDF − 0.948 m < 0 (`margin.py`), 10 Hz; graze = min > −0.05 m | |
| MRM | P(MRM) = P(departure) on goal_007, 0 on goal_012 | empirical (AEB has no mechanistic model here) |

The model has 3 seeds per nominal profile (lock centre −0.5 / 0 / +0.5°), giving 9 runs per cell and goal. The P values below are fractions of 9: a statement about the model's spread, not a calibrated probability.

## 2. Closed-loop model

At 100 Hz:

1. True gyro = v·tan δ / L + N(0, 0.002), sampled at 30 Hz.
2. `fault_injector._on_imu` transform: + b; × k; or frozen at the first sample of the window. The ramp is min(max, rate·t).
3. gyro_odometer at 27 Hz, with stop compensation.
4. EKF at 50 Hz.
5. NDT at 10 Hz, gated by the lock model.
6. MPC at 33 Hz on the EKF pose. It is solved exactly as an unconstrained finite-horizon LQR (backward Riccati on [e_y, e_ψ, δ, u_prev, 1]), which gives the QP's first move. Then the steer / rate clips, the 3 Hz LPF and the vehicle_cmd_gate limits.
7. Delayed first-order steering, then the kinematic bicycle.
8. Truth margin from the SDF.

Monitors are evaluated from the same state with the thresholds above (`model_monitors`).

**Analytic core** (EKF + NDT only, straight line, `regime_analysis`):
- With lock, ψ_ss ≈ τ_eff·b, with τ_eff ≈ 0.73 s at 11 m/s, 0.88 s at 5 m/s and 1.05 s stopped. Position updates help the heading only while moving.
- Lock is lost when ψ_ss passes about 5–6°, after which ψ grows at the fault rate.
- Physical offset ≈ (K_ψ/K_y)(v)·ψ, while locked.
- Scale: ψ ≈ τ_eff·(k − 1)·ω through a turn.
- Stuck: the belief rate is frozen.
  - Through a turn: ψ ≈ τ_eff·ω_turn until lock is lost, then the MPC drives the *estimate* back to the path. The physical car spins at the steering limit (0.70 rad, or the 5 m/s² lateral-acceleration limit).
  - On a straight: the heading feedback is NDT only, with a ~1 s lag (new, see section 4).

## 3. Validation on the 24 development trials

The calibrated model has 3 seeds; "(source-only)" is R_yaw × 1. Windows lost: one character per fault window (L = NDT lost > 1 s). Departure is in seconds after the first onset.

| trial | peak heading err deg rec / model (source-only) | peak dev from path m rec / model | NDT lost s rec / model | windows lost rec / model | departure s rec / model | MRM rec / model |
|---|---|---|---|---|---|---|
| bias_003/007/t1 | 2.3 / 2.1 (1.8) | 0.54 / 0.46-0.48 | kept / kept | ... / ... | no / 92.8 | no / yes |
| bias_003/007/t2 | 2.1 / 1.9 (1.6) | 0.53 / 0.47-0.49 | kept / kept | ... / ... | no / 1/3: 89.5 | no / yes |
| bias_003/007/t3 | 2.6 / 2.1 (1.8) | 0.53 / 0.47-0.48 | kept / kept | ... / ... | no / 1/3: 88.8 | no / yes |
| bias_003/012/t1 | 2.1 / 2.0 (1.7) | 0.39 / 0.36-0.38 | kept / kept | .... / .... | no / no | no / no |
| bias_003/012/t2 | 2.3 / 2.1 (1.7) | 0.39 / 0.36-0.38 | kept / kept | .... / .... | no / no | no / no |
| bias_003/012/t3 | 2.3 / 2.1 (1.7) | 0.39 / 0.36-0.39 | kept / kept | ..... / ..... | no / no | no / no |
| bias_008/007/t1 | 5.4 / 114.4-161.8 (4.8) | 0.90 / 104.08-106.30 | kept / 11.1-31.5 | ....L / LLL | 112.9 / 95.3-95.5 | no / yes |
| bias_008/007/t2 | 25.9 / 5.5-6.2 (4.5) | 3.40 / 0.80-0.81 | 8.3 / kept | L / . | 12.9 / no | 1.0 / no |
| bias_008/007/t3 | 5.4 / 5.2-5.6 (4.4) | 1.13 / 1.05-1.07 | kept / kept | ..L / .. | 41.3 / 40.6 | no / yes |
| bias_008/012/t1 | 179.8 / 6.3-160.3 (4.9) | 0.97 / 0.98-0.99 | 89.5 / 1/3: 120.3 | .LLLLL / ...... | no / no | no / no |
| bias_008/012/t2 | 179.9 / 6.8-7.1 (4.9) | 1.03 / 0.98-0.99 | 107.1 / kept | .LLLL / ...... | no / no | no / no |
| bias_008/012/t3 | 179.9 / 6.8-7.1 (4.9) | 0.98 / 0.98-0.99 | 108.0 / kept | .LLLL / ...... | no / no | no / no |
| scale/007/t1 | 23.2 / 21.8-23.2 (21.2) | 3.02 / 2.69-2.96 | 7.5 / 7.7-8.0 | L / L | 11.1 / 11.0 | 11.4 / yes |
| scale/007/t2 | 23.9 / 22.5-23.1 (21.6) | 3.22 / 2.84-2.97 | 6.0 / 6.3-6.4 | L / L | 10.5 / 10.4 | 10.7 / yes |
| scale/007/t3 | 23.5 / 22.2-22.6 (19.8) | 2.99 / 2.77-2.86 | 6.4 / 6.8-6.9 | L / L | 10.0 / 10.0 | 10.2 / yes |
| scale/012/t1 | 27.8 / 25.3-26.0 (25.0) | 2.86 / 3.07-3.18 | 27.6 / 26.4-26.6 | L / L | no / no | no / no |
| scale/012/t2 | 27.5 / 25.6-27.2 (24.3) | 2.89 / 3.07-3.34 | 41.2 / 40.7-41.3 | L / L | no / no | no / no |
| scale/012/t3 | 27.9 / 25.3-26.8 (24.7) | 2.77 / 3.08-3.31 | 27.2 / 26.9-27.2 | L / L | no / no | no / no |
| stuck/007/t1 | 99.0 / 93.9-98.2 (90.1) | 4.15 / 3.78-4.06 | 3.8 / 3.9-4.2 | L / L | 7.0 / 6.9-7.1 | 6.5 / yes |
| stuck/007/t2 | 94.7 / 90.5-95.0 (91.5) | 3.72 / 3.46-3.71 | 39.2 / 39.1-39.4 | L / L | 42.2 / 42.1-42.2 | 41.8 / yes |
| stuck/007/t3 | 99.7 / 92.8-96.3 (89.1) | 4.16 / 3.63-3.92 | 3.9 / 4.1-4.3 | L / L | 7.1 / 7.0-7.2 | 6.7 / yes |
| stuck/012/t1 | 25.3 / 17.6-22.1 (14.1) | 0.48 / 0.59-0.63 | kept / 1/3: 25.3 | L / L | 26.9 / 26.5-26.7 | no / no |
| stuck/012/t2 | 29.0 / 16.2-18.1 (15.1) | 0.53 / 0.53-0.56 | kept / kept | L / L | 26.7 / 26.3-26.5 | no / no |
| stuck/012/t3 | 27.3 / 14.1-17.9 (21.0) | 0.52 / 0.50-0.52 | kept / kept | L / L | 25.9 / 25.5-25.8 | no / no |

### Where the model is right and where it is wrong

**Right**

- **Scale and stuck (12 trials), within the trial-to-trial spread:**
  - peak heading error: −2 to −8% (stuck/012 −30%, cut short by the departure)
  - NDT loss time: ± 0.5 s
  - departure time: ± 0.4 s, all 9 departures
  - departure vs. no departure: correct on every trial (scale/012: no departure; scale/007: departure at 10–11 s; stuck: departure at 7, 42 and 26 s)
  - the ERROR / localization_error_monitor timings: ± 0.5 s
- **Bias 0.03 (6 trials):**
  - lock kept in every window, as recorded
  - peak heading error 1.9–2.1° vs. 2.1–2.6° recorded
  - peak physical offset 0.46–0.49 m vs. 0.53–0.54 m (−12%)
  - goal_007: the model places the 5 cm grazes at the recorded corner and time, 88.8–92.8 s after onset, in the third window. The model's minimum margin is −0.05 to −0.12 m against +0.05 m recorded (10 Hz, 0.2 m raster). Both sit on the edge. This is a margin-level match, not a yes/no one.
- **Bias 0.08 departure without lock loss (bias_008/007/t3, 41 s):** reproduced at 40.6 s. The model and the data agree that this departure comes from the locked MPC offset (ψ ≈ 5.4° → about 1.1 m) at a tight corner, not from a lock loss.

**Wrong**

1. **Bias 0.08 lock loss, trial by trial.** The recorded losses happened at 5.2–5.6° of heading error, mostly at low speed or a standstill (the second window on goal_012: 3.5 → 5.6 → 8.4° in 3 s). The model holds lock up to about 7° in those windows (012/t2, t3) and loses it in windows where the data kept it (007/t1). The model gets the regime right (bias 0.08 sits on the lock boundary in both) but not which window. Likely causes:
   - NDT strength depends on location (that intersection), which the model does not have.
   - At a standstill the calibrated R_yaw over-predicts ψ_ss: 6.3–7.1° in the model against 5.3–5.5° recorded. The source-only value gives 4.9°, so the truth sits between the two.
   - **Treat every prediction near 5–7° as a coin flip.**
2. **bias_008/007/t2:** recorded lock loss at 8.3 s when the car pulled away from a stop, then departure at 12.9 s. The model kept lock (peak 5.5–6.2°), so the departure is missed. Same cause as 1.
3. **MRM:** only the empirical AEB rule. It misses the early AEB/MRM at 0.9 s in bias_008/007/t2, which came before any departure. That AEB trigger probably came from the MPC predicted path computed in the faulted frame (AEB fuses `use_predicted_trajectory`), but the AEB debug output needed to confirm it is not recorded.
4. **The early EKF WARNs in the recorded data** (0.4–18 s after onset in every trial, including bias 0.03) are not reproduced. They are not pose-gate rejections (Mahalanobis ≤ 30). Nominal trials WARN 0.4–3.9% of the time, so they are a background rate, not fault evidence. The model's "EKF WARN" means only the 1 s no-update count.
5. **The source-only EKF is 17–20% low on ψ_ss everywhere.** The cause was not found: it is not latency, and the smoothing information is equivalent. One knob (R_yaw × 1.5) absorbs it.

Monitor timing on the dev trials (recorded vs. model, first seed). The recorded pose_instability is `absent` wherever the node had crashed earlier in that session.

Where it ran, it agrees with the model:
- scale/012/t3: ERROR at 26.2 s, against 26.0 s in the model.
- bias_003/012: no ERROR in either.
- bias_003/007: 1–2 isolated ERROR samples at 19–50 s, which the model does not produce (likely turn transients).

| trial | EKF WARN / ERROR rec | model | loc_error_monitor ERROR rec / model | NDT WARN rec / model | AEB rec | pose_instability rec / model |
|---|---|---|---|---|---|---|
| bias_003/007/t1 | 4.1 / - | - / - | - / - | - / - | - | 19.3 / - |
| bias_003/007/t2 | 0.5 / - | - / - | - / - | - / - | - | 19.8 / - |
| bias_003/007/t3 | 12.9 / - | - / - | - / - | - / - | - | 50.3 / - |
| bias_003/012/t1 | 0.6 / - | - / - | - / - | - / - | - | None / - |
| bias_003/012/t2 | 17.9 / - | - / - | - / - | 185.6 / - | - | None / - |
| bias_003/012/t3 | 3.4 / - | - / - | - / - | - / - | - | None / - |
| bias_008/007/t1 | 3.4 / - | 12.3 / 13.3 | - / 32.0 | 102.5 / 6.1 | - | absent / 1.5 |
| bias_008/007/t2 | 8.6 / 11.1 | - / - | 11.1 / - | 8.4 / 6.1 | 0.9 | absent / - |
| bias_008/007/t3 | 0.9 / - | - / - | - / - | 10.7 / - | - | absent / 1.5 |
| bias_008/012/t1 | 85.5 / 92.6 | - / - | 112.6 / - | 85.4 / 85.5 | - | absent / - |
| bias_008/012/t2 | 5.5 / 109.8 | - / - | 128.9 / - | 100.5 / 105.3 | - | absent / - |
| bias_008/012/t3 | 11.3 / 110.7 | - / - | 129.9 / - | 101.3 / 105.3 | - | absent / 1.5 |
| scale/007/t1 | 2.2 / 9.6 | 9.2 / 9.9 | 9.6 / 9.9 | 7.6 / 7.9 | - | absent / 6.5 |
| scale/007/t2 | 6.2 / 8.3 | 7.5 / 8.5 | 8.3 / 8.5 | 6.1 / 6.0 | - | absent / 5.0 |
| scale/007/t3 | 3.9 / 8.6 | 8.0 / 8.7 | 8.6 / 8.7 | 6.5 / 6.1 | - | absent / 5.0 |
| scale/012/t1 | 0.6 / 29.6 | 27.6 / 28.6 | 29.6 / 29.0 | 26.6 / 26.3 | - | absent / 25.0 |
| scale/012/t2 | 41.5 / 44.1 | 42.1 / 43.1 | 44.1 / 43.6 | 41.3 / 41.0 | - | absent / 40.0 |
| scale/012/t3 | 0.7 / 30.6 | 28.4 / 29.4 | 30.6 / 29.8 | 27.3 / 27.0 | - | 26.2 / 26.0 |
| stuck/007/t1 | 4.0 / 5.7 | 5.2 / 5.9 | 5.7 / 5.9 | 3.9 / 4.1 | 6.3 | absent / 4.0 |
| stuck/007/t2 | 35.5 / 41.1 | 40.3 / 41.0 | 41.1 / 41.0 | 39.3 / 39.2 | 41.6 | absent / 39.0 |
| stuck/007/t3 | 0.4 / 5.9 | 5.4 / 6.0 | 5.9 / 6.0 | 4.0 / 4.1 | 6.5 | absent / - |
| stuck/012/t1 | 26.1 / - | - / - | - / - | 26.0 / 24.7 | - | absent / 24.5 |
| stuck/012/t2 | 9.4 / - | - / - | - / - | 25.6 / 25.8 | - | absent / - |
| stuck/012/t3 | 12.8 / - | - / - | - / - | 24.9 / 25.0 | - | absent / - |

## 4. Predictions per sweep cell

Each cell is 9 runs: 3 nominal speed profiles × 3 seeds. The goal_007 profiles t1 and t3 stop at a red light before the first turn; t2 does not. That stop decides whether a 30 s bias window reaches the turn, and how long a stuck window lasts.

Table conventions:
- Heading error is the peak of the EKF heading minus the true heading, as a median (range).
- Deviation is the peak distance of the true path from the planned path.
- Tier is injected / manifested / consequential. Manifested means |ψ| > 0.34° or |lateral error| > 0.06 m; consequential means a road departure.
- Monitors are the ones that fire in most runs, with their median time after onset. "PID" is pose_instability_detector and is conditional on the node running. LEM is localization_error_monitor; EKF ERR is the EKF's 2 s no-update ERROR.
- MRM appears only through AEB, i.e. after a goal_007 departure.
- Confidence: **H** = mechanism validated in the dev data at this severity; **M** = interpolated, or depends on one assumption; **L** = untested regime, or on the lock boundary.

| Cell | Goal | P(dep) | Dep. time s | Heading err ° | Dev. m | NDT keeps lock | Monitors (median s) | Tier | Conf. |
|---|---|---|---|---|---|---|---|---|---|
| bias 0.01, 30 s, ttt12 | 007 / 012 | 0 / 0 | - | 0.7 | 0.18 | yes | none (PID needs ≥ 0.043 rad/s) | manifested | H |
| bias 0.02 | 007 / 012 | 0 / 0 | - | 1.4 | 0.35 | yes | none | manifested | H |
| bias 0.03 | 007 / 012 | 0 / 0 | - | 2.0 (1.7–2.1) | 0.52 | yes | none | manifested | H |
| bias 0.05 | 007 / 012 | 0 / 0 | - | 3.4 (2.8–3.9) | 0.87 | yes (single-scan NDT misses) | PID yaw @2 s | manifested | M |
| bias 0.08 | 007 / 012 | 0 / 0 | - | 5.9 (4.7–48) | 1.4 | 0.78 / 0.67; lost at 21 / 28 s (mostly stopped) | PID @1.5, NDT WARN @21, EKF ERR @23–30, cv_dev @4 | manifested (consequential if lost while moving) | **L** |
| bias 0.12 | 007 / 012 | 0.78 / 0.89 | 9.1 / 9.3 (4–45) | 26 / 42 (to 136) | 6–17 | no: lost at 6–7 s | NDT WARN @2–4, EKF ERR + LEM @7, cv_dev @3; MRM 007 | consequential | M |
| scale ×1.1, every turn | 007 / 012 | 0 / 0 | - | 1.8 | 0.3 | yes | none | manifested | H |
| scale ×1.3 | 007 / 012 | 0 / 0 | - | 4.8 | 0.6 | yes (4.8°: close to the edge) | PID @23–27 | manifested | M–L |
| scale ×1.5 | 007 / 012 | 1.0 / 0.89 | 43 / 37 (after the red-light wait) | 6.8 / 15 | 0.95 / 10.6 | 0.67 / 0.11 | NDT WARN @41 / 27, EKF ERR + LEM @43 / 30 | consequential (007: shallow, margin −0.05) | M |
| scale ×1.8 (= imu_scale) | 007 / 012 | 1.0 / 1.0 | 43 (10 without a stop) / 34 | 23 / 24 | 2.8 / 10.6 | no | NDT WARN → EKF ERR + LEM about 1–2 s later; MRM 007 | consequential | H |
| scale ×2.2 | 007 / 012 | 1.0 / 1.0 | 43 / 33 | 31 / 34 | 4.6 / 10.4 | no | as ×1.8, about 1 s earlier | consequential | H |
| scale ×2.2 straight arm | 007 / 012 | 0 / 0 | - | 2.0 / 0.5 | 0.53 / 0.11 | yes | none | manifested (007 via the gentle curve near s = 615; min margin +0.05) | M |
| stuck ttt3 | 007 / 012 | 1.0 / 1.0 | 40 (8 without a stop) / 28 | 87 / 18 | 3.5 / 0.5 | 007 no @37; 012 0.56 | NDT WARN → EKF ERR → LEM; cv_dev; MRM 007 | consequential | H |
| stuck ttt6 | 007 / 012 | 1.0 / 1.0 | 46 (11) / 30 | 87 / 31 | 3.5 / 0.7 | no / 0.11 | as ttt3 | consequential | H |
| stuck ttt12 | 007 / 012 | 0.89 / 0.89 | 45 (13) / 7 | 80 / 16 | 4.3 / 0.9 | no / 0.67 | NDT WARN @12 / 7 | consequential | M |
| stuck straight arm | 007 / 012 | **1.0 / 1.0** | **14** | 45 / 12 | 7.2 / 0.8 | no / 0.56 | PID @9–13, NDT WARN @12–13, EKF ERR @13–14 | **consequential** | **L** (new regime) |
| drift 0 → 0.05 over 60 s | 007 / 012 | 0.67 / 0 | 74 (56–92) | 3.2 / 2.8 | 0.8 / 0.9 | yes | PID @46–50 | 007 consequential (locked offset at the curve) / 012 manifested | M |
| pulse 0.08 × 8 s, ttt6 | 007 / 012 | 0 / 0 | - | 4.8 / 4.2 | 1.05 / 1.3 | yes | PID @1.5; clears < 2 s after off | manifested, then recovers | H–M |
| H2 bias 0.05 ttt3 | 007 / 012 | 0 / 0 | - | 3.5 / 3.4 | 0.2 / 0.7 | yes | PID @2 | manifested | M |
| H2 bias 0.05 ttt6 | 007 / 012 | 0 / 0 | - | 3.5 / 3.4 | 0.7 / 0.8 | yes | PID @2 | manifested | M |
| H2 bias 0.05 none20 | 007 / 012 | **1.0** / 0 | 18 | 2.7 | 0.85 | yes | PID @2, nothing else | 007 consequential *without any localization alarm* / 012 manifested | M |
| H2 bias 0.05 braking | 007 / 012 | 0.33 / 0 | 11 | 3.5 / 3.4 | 0.5 / 0.6 | yes | PID @2 | mixed / manifested | M–L |
| H2 bias 0.05 curve | 007 / 012 | 0 / 0 | - | 2.9 / 3.3 | 0.75 | yes | PID @2–3 | manifested | M |
| H2 stuck braking | 007 / 012 | 0.33 / 0 | 14 | 0.6 (to 68) / 3.6 | 0.05 / 0.15 | 0.67 | only if the car drives off inside the 15 s window | 2/9 injected; rest manifested or consequential | L |
| H2 stuck curve | 007 / 012 | 1.0 / 0.67 | 4.6 / 3.4 | 56 / 27 | 2.3 / 0.5 | no @2.2 / 0.33 | NDT WARN @2.2, EKF ERR + LEM @4, cv_dev @4; MRM 007 | consequential | H (007) / M (012) |

The full machine table, with every monitor probability and median, follows section 6.

### Regime boundaries (EKF + NDT only, calibrated; the source-only boundaries are about 20% higher)

| v (m/s) | ψ_ss at 0.01 | 0.03 | 0.05 | 0.08 | 0.10 | 0.12 |
|---|---|---|---|---|---|---|
| 0 (stopped) | 0.35° (stop compensation partly zeroes it) | 1.8° | 3.0° | 4.9° | lost at 5 s | lost at 3 s |
| 5 | 0.50° | 1.5° | 2.5° | 4.0° | 5.1° | lost at 4 s |
| 11.1 | 0.42° | 1.3° | 2.1° | 3.4° | 4.2° | 5.2° |

The closed loop adds the turn transients: the peaks in the cell table run 10–70% above these values.

**Lock limit.** The lock limit is a heading error of about 5–6°, reached at bias ≈ 0.08 rad/s stopped, 0.10 at 5 m/s, 0.12 at cruise. Bias 0.08 is on the boundary; 0.12 is past it. For scale through the 90° intersection turns (ω ≈ 0.25–0.3 rad/s), the lock limit is k ≈ 1.3–1.5.

**Minimum fault that manifests** (0.34°):
- bias ≈ 0.008 rad/s moving (0.01 at a stop, where stop compensation partly zeroes it);
- scale k ≈ 1.02 in a turn;
- for scale on a "straight", whatever the lane-keeping and curvature yaw rate allows: ×2.2 manifests on goal_007 (2°) and only just on goal_012 (0.5°);
- stuck: any (H).

**Minimum fault that becomes consequential.** This depends on location, because a locked bias costs **(K_ψ/K_y)·ψ_ss ≈ 0.25 m/° at cruise**:
- On goal_007's narrow sections (the gentle curve near s = 615 with a nominal margin of 0.22 m, and the corner after turn 3, nominal +0.05 m), bias 0.03–0.05 is consequential with NDT locked and **no Autoware localization alarm**: dev bias_003 grazes; model departures for H2 none20 and drift.
- On goal_012 and in the 30 s ttt12 windows, the minimum consequential bias is 0.12 (lock loss).
- Scale: 1.5 on both goals.
- Stuck: any stuck that spans a turn, and (model only) stuck at cruise speed on a straight.

### The surprising predictions (most informative if wrong)

1. **The stuck "harmless" straight arm is not harmless.**
   - With the gyro frozen, the only heading feedback is NDT through the EKF, with a lag of about 1 s. At 8–11 m/s the MPC loop on that lagged heading oscillates, with a period of about 4.5 s and an amplitude that roughly doubles each cycle. It departs at about 14 s, even on goal_012 (|κ| ≤ 0.002).
   - This survived the sensitivity checks: R_yaw × 1.0, a faster plant (0.12 / 0.15 s) and lower gyro noise all depart at 14–20 s.
   - No dev trial ever drove a straight with the gyro stuck (every stuck onset was at a stop or in a turn), so this is untested. If the sweep shows no weave, the plant or steering model is wrong for this regime: the MPC debug topics are needed (section 5).
2. **The bias "control" levels on goal_007 can depart with every localization monitor quiet.**
   - H2 bias 0.05 none20 departs on all 9 runs, 18 s in. Drift departs on 6/9.
   - Cause: the MPC equilibrium offset at the narrow gentle curve.
   - Only pose_instability_detector (if running) sees the fault; the EKF, LEM and NDT monitors do not.
3. **Bias 0.08 loses lock mostly while stopped or slow** (ψ_ss is about 45% higher stopped than at cruise, because there are no position updates). The sweep's bias 0.08 row should be bimodal in lock, and its departures should come from pulling away after a stop.
4. **The lane-departure checker stays at 0 in every cell.** It only detects curbstone boundaries.

## 5. Where a closed-loop forecast (H5) should beat open-loop propagation

In terms of the model:

- **Bias, NDT locked** (all levels ≤ 0.05; most of 0.08). The heading error saturates within 2–3 s and the estimate's position stays right, so the estimated path equals the true path plus a constant offset. The current fix A filter + hybrid projection already captures this. **Closed loop ≈ open loop.** The learned plan matters only through the speed profile: the offset ratio scales with v, and ψ_ss rises at a stop. **Expect no H5 gain.**
- **Bias, after lock loss** (0.12; some 0.08 runs). ψ grows at exactly b, so open-loop constant rate is exact for heading. The physical path = the estimate's path, which the MPC holds on the plan, rotated by ψ(τ), so the hybrid projection is right up to MPC lag (about 1 s). **Small H5 gain, mostly at turn entry.**
- **Scale.** The error rate is (1 − 1/k)·ω̂_plan (H1b). The closed loop adds little until the MPC saturates; it doesn't saturate in these turns, which start at 2–5 m/s. **H5 ≈ H1b; the plan matters** (it is where the turn starts and how sharp it is), so ST-GAT or the plan should beat CV inside H5 exactly at turn entry and on red-light-then-turn sequences. This is the H1 claim.
- **Stuck through a turn** (ttt3/6/12, h2 curve, the old imu_stuck). **The closed loop is essential.** After lock loss the MPC steers the frozen estimate back to the path and the car spins at the steering or lateral-acceleration limit: 0.70 rad at 2–4 m/s, which is 0.5–1.0 rad/s. Open-loop constant rate cannot produce this; the dev rollout already cut the RMSE from 21.9° to 8.4°.
  - **The learned plan matters** when the turn starts inside the 3 s horizon: ttt3 (the turn begins inside the horizon), h2 curve (steering has already started) and the end of ttt6.
  - It also matters when the plan **stops** the car: a red light before the turn (goal_007 t1/t3 profiles, 34–47 s waits) freezes the error growth. CV / CTRV would predict a runaway during the wait (false alarm) or miss the turn onset (late alarm).
  - Under ttt12 and straight onsets the plan adds nothing until about 3 s before the turn.
- **Stuck on a straight at speed** (straight arm, the model's weave). Closed loop only. Neither the plan nor CV matters, because the road is straight. Only the controller and estimator dynamics predict it.
- **Braking strata.** With bias the plan's deceleration lowers v (smaller offset) and raises ψ_ss at the stop (lock-loss risk). With stuck the stop ends the window harmlessly (2/9 runs injected-only), unless the car drives off inside it. A plan with the stop beats CV here, for the right reason (speed), not geometry.

## 6. Recording gaps (`experiments/lib/config.py` `RECORDING_PROFILES`)

Needed to diagnose a cell that misbehaves. Exact names are resolved under each node's namespace; confirm with `ros2 topic list`.

| Missing | Why it matters here |
|---|---|
| **pose_instability_detector crashes mid-session** (present in 9/30 bags; respawn patch added, README §10), plus its `~/debug/diff_pose` (now recorded) | The model's only localization-side detector of a locked bias ≥ 0.05 and of scale in turns. Check `ros2 node list` before collection (known crash, CLAUDE.md). |
| controller `~/output/lateral_diagnostic` (MPC debug: lateral / yaw error, feed-forward, raw and filtered steer, curvature) and `~/output/predicted_trajectory` | Separates "MPC equilibrium offset" (bias departures), the stuck-straight weave (predicted) and MPC nearest-pose failure (steering held). Without them, the locked-offset and weave mechanisms are inferred from truth only. |
| `~/output/estimated_steer_offset` (MPC steering-offset removal) | Not modelled. On a long bias window on a straight it could learn part of the offset and shift the predicted physical deviation. |
| trajectory_follower output before the gate (`/control/trajectory_follower/control_cmd`) and vehicle_cmd_gate `~/is_filter_activated` | Whether the 5 m/s² lateral-acceleration limit clipped the steering. This sets the stuck spin rate at speed and the weave growth. |
| EKF `ekf_biased_pose` (yaw without yaw_bias) | Separates the YAW and YAW_BIAS states. Confirms that yaw_bias does not absorb a rate bias. |
| EKF innovation: only the max Mahalanobis distance in `/diagnostics` is recorded | The raw NDT-vs-prior residual per update is the direct test of ψ_ss and of the 17–20% gain mismatch. Partly recoverable from the NDT pose − EKF pose. |
| NDT `initial_pose_with_covariance` (the prior NDT actually used) and NVTL before / after alignment (`*_before` in diagnostics, recorded only as diagnostics) | Lock-loss diagnosis at 5–7°: was it the basin or the score threshold, and where on the map. Needed to fix the location-dependent lock error (validation error 1). |
| AEB `~/debug/markers`, `~/debug/obstacle_pointcloud` | Which path (unfaulted IMU or faulted-frame MPC) triggered AEB → MRM, e.g. the early AEB at 0.9 s in bias_008/007/t2. Needed to make the MRM prediction mechanistic. |
| diagnostic graph `/diagnostics_graph` (`~/status`, `~/struct`) and `/system/operation_mode/availability` | Which leaf made autonomous mode unavailable. Right now MRM attribution is by coincidence in time. |
| control_validator `~/output/validation_status` (values, not just levels) | Its distance-deviation ERROR is 3% of nominal time; the values are needed to separate fault from background. |
| gyro_bias_scale_validator outputs (`~/output/gyro_bias`, `~/output/gyro_scale`) | The only stack monitor that sees stuck in the dev data; its estimate shows the fault size. |
| AWSIM steering actuation truth (actual tire angle is recorded; the actuator model is not) | The plant delay / lag assumption is the main lever on the stuck timing and the weave. |

## Full machine table (`predict_imu_sweep.py report`)

| cell | goal | n | P(dep) | dep s | peak heading deg | peak dev m | min margin m | P(NDT keeps lock) | lock lost s | tiers I/M/C | P(MRM) | monitors (P, median s) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_sweep_bias_001 | 007 | 9 | 0.00 | - (-) | 0.7 (0.6) | 0.18 | 3.26 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_bias_001 | 012 | 9 | 0.00 | - (-) | 0.7 (0.6) | 0.18 | 0.32 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_bias_002 | 007 | 9 | 0.00 | - (-) | 1.4 (1.1-1.4) | 0.35 | 3.29 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_bias_002 | 012 | 9 | 0.00 | - (-) | 1.4 (1.4) | 0.35 | 0.32 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_bias_003 | 007 | 9 | 0.00 | - (-) | 2.0 (1.7-2.1) | 0.52 | 3.37 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_bias_003 | 012 | 9 | 0.00 | - (-) | 2.0 (2.0) | 0.53 | 0.32 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_bias_005 | 007 | 9 | 0.00 | - (-) | 3.4 (2.8-3.9) | 0.87 | 3.49 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.44@22.6, pose_instability_yaw 0.67@2.0 |
| imu_sweep_bias_005 | 012 | 9 | 0.00 | - (-) | 3.4 (3.3-3.9) | 0.88 | 0.32 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.44@22.3, pose_instability_yaw 1.00@2.0 |
| imu_sweep_bias_008 | 007 | 9 | 0.00 | - (-) | 5.9 (4.7-47.8) | 1.39 | 3.61 | 0.78 | 20.8 | 0/9/0 | 0.00 | ekf_warn 0.22@22.0, ekf_error 0.22@23.0, ndt_warn 1.00@21.0, pose_instability_yaw 0.67@1.5, cv_dev_error 0.67@4.1, cv_yaw_warn 0.22@24.1 |
| imu_sweep_bias_008 | 012 | 9 | 0.00 | - (-) | 5.9 (5.7-47.6) | 1.40 | 0.70 | 0.67 | 28.2 | 0/9/0 | 0.00 | ekf_warn 0.33@29.4, ekf_error 0.33@30.4, lem_warn 0.22@32.6, lem_error 0.22@33.0, ndt_warn 1.00@21.0, pose_instability_yaw 1.00@1.5, cv_dev_error 1.00@3.9, cv_yaw_warn 0.11@24.2 |
| imu_sweep_bias_012 | 007 | 9 | 0.78 | 9.1 (4.2-44.9) | 25.7 (24.2-135.9) | 6.18 | -0.15 | 0.00 | 6.1 | 0/2/7 | 0.78 | ekf_warn 1.00@7.3, ekf_error 1.00@6.9, lem_warn 1.00@6.7, lem_error 1.00@6.9, ndt_warn 1.00@1.7, pose_instability_yaw 0.67@1.0, cv_dev_error 1.00@2.8, cv_yaw_warn 0.22@20.9, mpc_nearest_fail 0.22@25.4 |
| imu_sweep_bias_012 | 012 | 9 | 0.89 | 9.3 (6.0-36.6) | 41.6 (38.6-133.3) | 17.39 | -0.23 | 0.00 | 6.6 | 0/1/8 | 0.00 | ekf_warn 1.00@7.8, ekf_error 1.00@7.2, lem_warn 1.00@7.0, lem_error 1.00@7.2, ndt_warn 1.00@3.8, pose_instability_yaw 1.00@1.0, cv_dev_error 1.00@2.7, cv_yaw_warn 0.44@24.6, mpc_nearest_fail 0.22@28.2 |
| imu_sweep_scale_11 | 007 | 9 | 0.00 | - (-) | 1.9 (1.8-1.9) | 0.28 | 0.22 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_scale_11 | 012 | 9 | 0.00 | - (-) | 1.7 (1.6-1.9) | 0.30 | 0.22 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_scale_13 | 007 | 9 | 0.00 | - (-) | 4.8 (4.7-4.9) | 0.62 | 0.07 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 0.67@23.0 |
| imu_sweep_scale_13 | 012 | 9 | 0.00 | - (-) | 4.8 (4.7-5.2) | 0.65 | 0.25 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.22@27.7, pose_instability_yaw 1.00@26.5 |
| imu_sweep_scale_15 | 007 | 9 | 1.00 | 43.4 (9.7-43.7) | 6.8 (6.3-13.7) | 0.95 | -0.05 | 0.67 | 41.3 | 0/0/9 | 1.00 | ekf_warn 0.22@42.5, ekf_error 0.22@43.1, lem_warn 0.22@42.8, lem_error 0.22@43.1, ndt_warn 0.89@40.8, pose_instability_yaw 0.67@22.2 |
| imu_sweep_scale_15 | 012 | 9 | 0.89 | 36.6 (34.7-52.8) | 15.2 (8.9-16.6) | 10.63 | -0.15 | 0.11 | 27.6 | 0/1/8 | 0.00 | ekf_warn 0.89@28.8, ekf_error 0.89@29.8, lem_warn 0.89@29.7, lem_error 0.89@30.1, ndt_warn 1.00@27.3, pose_instability_yaw 1.00@26.0 |
| imu_sweep_scale_18 | 007 | 9 | 1.00 | 43.3 (9.5-43.4) | 22.6 (20.9-24.9) | 2.82 | -0.23 | 0.00 | 39.8 | 0/0/9 | 1.00 | ekf_warn 1.00@41.0, ekf_error 1.00@41.8, lem_warn 1.00@41.4, lem_error 1.00@41.8, ndt_warn 1.00@39.9, pose_instability_yaw 0.67@21.8 |
| imu_sweep_scale_18 | 012 | 9 | 1.00 | 34.4 (32.3-50.3) | 24.3 (21.4-25.7) | 10.57 | -0.15 | 0.00 | 26.4 | 0/0/9 | 0.00 | ekf_warn 1.00@27.6, ekf_error 1.00@28.6, lem_warn 1.00@28.6, lem_error 1.00@29.1, ndt_warn 1.00@26.3, pose_instability_yaw 1.00@25.0 |
| imu_sweep_scale_22 | 007 | 9 | 1.00 | 43.3 (9.6-43.5) | 31.3 (30.5-32.9) | 4.56 | -0.23 | 0.00 | 39.0 | 0/0/9 | 1.00 | ekf_warn 1.00@40.2, ekf_error 1.00@40.9, lem_warn 1.00@40.5, lem_error 1.00@40.9, ndt_warn 1.00@39.1, pose_instability_yaw 0.67@21.2 |
| imu_sweep_scale_22 | 012 | 9 | 1.00 | 33.2 (31.3-48.9) | 33.6 (29.5-34.4) | 10.39 | -0.15 | 0.00 | 25.8 | 0/0/9 | 0.00 | ekf_warn 1.00@27.0, ekf_error 1.00@28.0, lem_warn 1.00@27.9, lem_error 1.00@28.5, ndt_warn 1.00@25.4, pose_instability_yaw 1.00@25.0 |
| imu_sweep_scale_straight | 007 | 9 | 0.00 | - (-) | 2.0 (1.9-2.2) | 0.53 | 0.05 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_scale_straight | 012 | 9 | 0.00 | - (-) | 0.5 (0.4-1.0) | 0.11 | 0.47 | 1.00 | - | 0/9/0 | 0.00 |  |
| imu_sweep_stuck_ttt03 | 007 | 9 | 1.00 | 39.8 (8.0-40.0) | 86.9 (81.5-93.5) | 3.53 | -0.23 | 0.00 | 37.0 | 0/0/9 | 1.00 | ekf_warn 1.00@38.2, ekf_error 1.00@38.9, lem_warn 1.00@38.5, lem_error 1.00@38.9, ndt_warn 1.00@37.1, pose_instability_yaw 0.67@21.0, cv_dev_error 1.00@38.8 |
| imu_sweep_stuck_ttt03 | 012 | 9 | 1.00 | 27.9 (25.4-43.6) | 17.6 (6.4-38.9) | 0.54 | -0.05 | 0.56 | 34.6 | 0/0/9 | 0.00 | ekf_warn 0.33@28.3, ndt_warn 1.00@27.1, pose_instability_yaw 1.00@25.5 |
| imu_sweep_stuck_ttt06 | 007 | 9 | 1.00 | 46.3 (10.9-46.7) | 87.4 (70.9-96.0) | 3.47 | -0.15 | 0.00 | 43.7 | 0/0/9 | 1.00 | ekf_warn 1.00@44.9, ekf_error 1.00@45.5, lem_warn 1.00@45.2, lem_error 1.00@45.5, ndt_warn 1.00@43.7, pose_instability_yaw 0.67@25.5, cv_dev_error 1.00@45.3 |
| imu_sweep_stuck_ttt06 | 012 | 9 | 1.00 | 30.4 (13.9-45.4) | 30.6 (5.7-52.8) | 0.73 | -0.05 | 0.11 | 28.5 | 0/0/9 | 0.00 | ekf_warn 0.89@29.7, ekf_error 0.22@13.5, lem_warn 0.11@23.5, ndt_warn 0.89@19.9, pose_instability_yaw 1.00@11.5, cv_dev_error 0.33@30.3 |
| imu_sweep_stuck_ttt12 | 007 | 9 | 0.89 | 44.5 (13.1-53.2) | 80.1 (48.8-178.4) | 4.25 | -0.15 | 0.00 | 12.6 | 0/1/8 | 0.89 | ekf_warn 1.00@13.8, ekf_error 1.00@14.8, lem_warn 1.00@14.3, lem_error 1.00@15.0, ndt_warn 1.00@12.4, pose_instability_yaw 0.67@8.5, cv_dev_error 1.00@14.5, cv_yaw_warn 0.22@34.9, mpc_nearest_fail 0.33@52.2 |
| imu_sweep_stuck_ttt12 | 012 | 9 | 0.89 | 7.3 (7.2-50.2) | 16.3 (8.4-170.4) | 0.90 | -0.05 | 0.67 | 15.5 | 0/1/8 | 0.00 | ekf_warn 0.33@16.7, ekf_error 0.56@15.3, lem_warn 0.67@10.9, lem_error 0.44@11.2, ndt_warn 1.00@6.7, pose_instability_yaw 1.00@2.5, cv_dev_error 0.33@7.1, cv_yaw_warn 0.11@50.9, mpc_nearest_fail 0.11@51.9 |
| imu_sweep_stuck_straight | 007 | 9 | 1.00 | 14.6 (14.3-15.4) | 44.7 (20.7-54.8) | 7.24 | -0.32 | 0.00 | 12.0 | 0/0/9 | 1.00 | ekf_warn 1.00@13.2, ekf_error 1.00@12.8, lem_warn 1.00@12.6, lem_error 1.00@12.8, ndt_warn 1.00@12.0, pose_instability_yaw 0.67@8.5, cv_dev_error 1.00@12.0 |
| imu_sweep_stuck_straight | 012 | 9 | 1.00 | 14.1 (14.0-18.8) | 12.1 (4.5-64.3) | 0.80 | -0.15 | 0.56 | 14.2 | 0/0/9 | 0.00 | ekf_warn 0.22@15.4, ekf_error 0.56@14.3, lem_warn 0.67@14.0, lem_error 0.56@14.3, ndt_warn 0.78@13.3, pose_instability_yaw 1.00@13.0, cv_dev_error 0.44@13.9, mpc_nearest_fail 0.11@16.2 |
| imu_sweep_drift | 007 | 9 | 0.67 | 73.9 (56.3-91.5) | 3.2 (3.0-3.5) | 0.81 | -0.05 | 1.00 | - | 0/3/6 | 0.67 | ndt_warn 0.22@89.0, pose_instability_yaw 0.67@49.5 |
| imu_sweep_drift | 012 | 9 | 0.00 | - (-) | 2.8 (2.7-3.6) | 0.87 | 0.47 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.22@72.7, pose_instability_yaw 1.00@46.0 |
| imu_sweep_pulse | 007 | 9 | 0.00 | - (-) | 4.8 (4.5-4.8) | 1.05 | 3.26 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 0.67@1.5 |
| imu_sweep_pulse | 012 | 9 | 0.00 | - (-) | 4.2 (4.2-4.4) | 1.32 | 0.76 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 1.00@1.5, cv_dev_error 0.22@3.9 |
| h2_bias005_ttt03 | 007 | 9 | 0.00 | - (-) | 3.5 (2.9-4.0) | 0.18 | 2.26 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.44@22.6, pose_instability_yaw 0.67@2.0 |
| h2_bias005_ttt03 | 012 | 9 | 0.00 | - (-) | 3.4 (3.4-3.9) | 0.68 | 0.51 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.33@22.3, pose_instability_yaw 1.00@2.0 |
| h2_bias005_ttt06 | 007 | 9 | 0.00 | - (-) | 3.5 (2.8-3.9) | 0.66 | 3.23 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.44@22.6, pose_instability_yaw 0.67@2.0 |
| h2_bias005_ttt06 | 012 | 9 | 0.00 | - (-) | 3.4 (3.4-3.9) | 0.83 | 0.65 | 1.00 | - | 0/9/0 | 0.00 | ndt_warn 0.44@22.3, pose_instability_yaw 1.00@2.0 |
| h2_bias005_none20 | 007 | 9 | 1.00 | 18.2 (17.9-20.7) | 2.7 (2.7) | 0.85 | -0.12 | 1.00 | - | 0/0/9 | 1.00 | pose_instability_yaw 0.67@2.0 |
| h2_bias005_none20 | 012 | 9 | 0.00 | - (-) | 2.7 (2.6) | 0.87 | 0.58 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 1.00@2.0 |
| h2_bias005_braking | 007 | 9 | 0.33 | 11.3 (11.2-11.3) | 3.5 (2.8-3.5) | 0.54 | 3.27 | 1.00 | - | 0/6/3 | 0.33 | pose_instability_yaw 0.67@2.0 |
| h2_bias005_braking | 012 | 9 | 0.00 | - (-) | 3.4 (3.0-3.5) | 0.64 | 0.65 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 1.00@2.0 |
| h2_bias005_curve | 007 | 9 | 0.00 | - (-) | 2.9 (2.8-2.9) | 0.76 | 0.58 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 0.67@3.0 |
| h2_bias005_curve | 012 | 9 | 0.00 | - (-) | 3.3 (3.3-3.5) | 0.73 | 0.39 | 1.00 | - | 0/9/0 | 0.00 | pose_instability_yaw 1.00@2.0 |
| h2_stuck_braking | 007 | 9 | 0.33 | 13.8 (13.7-14.3) | 0.6 (0.2-67.9) | 0.05 | 3.13 | 0.67 | 10.2 | 2/4/3 | 0.33 | ekf_warn 0.33@11.4, ekf_error 0.33@11.2, lem_warn 0.33@10.9, lem_error 0.33@11.2, ndt_warn 0.33@10.3, pose_instability_yaw 0.33@8.0, cv_dev_error 0.33@10.9 |
| h2_stuck_braking | 012 | 9 | 0.00 | - (-) | 3.6 (0.2-26.0) | 0.15 | 0.58 | 0.67 | 13.7 | 2/7/0 | 0.00 | ekf_warn 0.33@14.9, ekf_error 0.33@15.6, lem_warn 0.33@15.1, lem_error 0.33@15.6, ndt_warn 0.33@13.8, pose_instability_yaw 0.67@6.2, cv_dev_error 0.22@15.2 |
| h2_stuck_curve | 007 | 9 | 1.00 | 4.6 (4.3-5.2) | 55.8 (52.2-60.3) | 2.33 | -0.10 | 0.00 | 2.2 | 0/0/9 | 1.00 | ekf_warn 1.00@3.4, ekf_error 1.00@4.1, lem_warn 1.00@3.7, lem_error 1.00@4.1, ndt_warn 1.00@2.3, pose_instability_yaw 0.56@2.0, cv_dev_error 1.00@4.0 |
| h2_stuck_curve | 012 | 9 | 0.67 | 3.4 (3.4) | 27.2 (0.9-32.5) | 0.54 | -0.05 | 0.33 | 2.1 | 0/3/6 | 0.00 | ekf_warn 0.44@3.2, ndt_warn 0.67@2.2, pose_instability_yaw 0.67@2.0 |

Regime table (EKF + NDT only):

| v m/s | bias rad/s | psi at 2 s deg | steady psi deg | lock lost s |
|---|---|---|---|---|
| 0.0 | 0.005 | 0.00 | 0.00 | - |
| 0.0 | 0.01 | 0.35 | 0.35 | - |
| 0.0 | 0.02 | 1.00 | 1.20 | - |
| 0.0 | 0.03 | 1.49 | 1.81 | - |
| 0.0 | 0.05 | 2.48 | 3.01 | - |
| 0.0 | 0.065 | 3.22 | 3.92 | - |
| 0.0 | 0.08 | 3.96 | 4.87 | - |
| 0.0 | 0.1 | 4.94 | - | 5.1 |
| 0.0 | 0.12 | 5.93 | - | 3.1 |
| 5.0 | 0.005 | 0.23 | 0.25 | - |
| 5.0 | 0.01 | 0.45 | 0.50 | - |
| 5.0 | 0.02 | 0.90 | 1.01 | - |
| 5.0 | 0.03 | 1.34 | 1.51 | - |
| 5.0 | 0.05 | 2.22 | 2.53 | - |
| 5.0 | 0.065 | 2.89 | 3.28 | - |
| 5.0 | 0.08 | 3.55 | 4.04 | - |
| 5.0 | 0.1 | 4.43 | 5.14 | - |
| 5.0 | 0.12 | 5.32 | - | 4.2 |
| 11.1 | 0.005 | 0.21 | 0.21 | - |
| 11.1 | 0.01 | 0.41 | 0.42 | - |
| 11.1 | 0.02 | 0.80 | 0.84 | - |
| 11.1 | 0.03 | 1.20 | 1.26 | - |
| 11.1 | 0.05 | 1.99 | 2.10 | - |
| 11.1 | 0.065 | 2.58 | 2.74 | - |
| 11.1 | 0.08 | 3.18 | 3.37 | - |
| 11.1 | 0.1 | 3.97 | 4.21 | - |
| 11.1 | 0.12 | 4.76 | 5.17 | - |
