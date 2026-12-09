# Live supervisor runs: plan and runbook (2026-12-05)

Framework v3 in the loop: the per-sensor error model decides, the twin with the identified plant
predicts, and the response is applied to the running Autoware. This is the closed-loop step of
`experiment_plan.md` (gate 5), done with v3.

## What runs

```
AWSIM ─ imu_data ─▶ fault_injector ─ imu_data_faulted ─▶ response_relay ─ imu_data_supervised ─▶ gyro_odometer
AWSIM ─ clouds ─▶ lidar_fault_injector ─▶ … NDT ─ pose_with_covariance ─▶ response_relay ─ …_supervised ─▶ EKF
                                                     │                           ▲
                               live_supervisor ◀─────┘ (raw NDT, faulted IMU,    │ /rac/supervisor/command
                               (supervisor_core)        EKF, steering)  ─────────┘
                                     └── stop ──▶ vehicle_cmd_gate external_emergency_stop (-2.4 m/s²)
```

| Piece | File | Notes |
|---|---|---|
| Decision core | `experiments/scripts/supervisor_core.py` | framework_eval_v3's own functions, streamed; no ROS |
| ROS node | `experiments/lib/live_supervisor.py` | `--mode shadow` (log only) or `active`; rollouts in a spawn pool |
| Actuation | `experiments/lib/response_relay.py` | gyro pass/substitute; NDT pass/drop/correct; self-check of the wiring |
| Twin | `experiments/scripts/twin_v3.py` | identified plant + planned-path reference + numba MPC |
| Launch switch | `Run_Autoware_Headless.sh --supervisor` | sets `RAC_IMU_INPUT_TOPIC`, `RAC_NDT_POSE_TOPIC` |
| Runner | `run_experiments.py` | starts relay + supervisor for campaigns with `supervisor:`; merges logs |
| Checks | `experiments/scripts/live_preflight.py`, `live_shadow_replay.py` | before and after |

The supervisor never reads ground truth or the fault configuration. It reads the raw NDT pose
(before the relay), the faulted IMU, the EKF estimate and the steering report.

## Autoware patch (2026-12-05)

Two launch files read an environment variable whose default is the old topic. With the default,
nothing changes for any other campaign. Both are symlinked into `install/`, so no rebuild is needed.

| File (under `autoware/src`) | Change |
|---|---|
| `core/autoware_core/localization/autoware_gyro_odometer/launch/gyro_odometer.launch.xml` | `input_imu_topic` default `$(env RAC_IMU_INPUT_TOPIC /sensing/imu/imu_data_faulted)` |
| `launcher/autoware_launch/tier4_universe_launch/tier4_localization_launch/launch/pose_twist_fusion_filter/pose_twist_fusion_filter.launch.xml` | `input_pose_with_cov_name` `$(env RAC_NDT_POSE_TOPIC /localization/pose_estimator/pose_with_covariance)` |

## NDT correction on the point clouds (the method since 2026-12-08)

`live_supervisor.py --ndt-fix cloud`, the default (`supervisor.ndt_fix: pose` restores the old pose
correction; not compared live: the cloud correction is the conceptually right one and a small change).
A LiDAR mount error reaches NDT AND perception, so correcting NDT's pose (the default, `pose`)
leaves every perceived object displaced by the full error. In `cloud` mode the supervisor sends the
same correction table to the LiDAR relay (`{"lidar": "correct", ...}`, NDT passes), which applies the
estimated NDT error E = (e_yaw, e_lat) to every point in base_link (`lidar_faults.correction_affine`).
NDT and perception then both read corrected clouds. The supervisor adds the commanded error back
onto the NDT pose it reads, so detection, explain and tracking see what NDT would report
uncorrected, unchanged. Every active launch is therefore `--supervisor --lidar-relay`; without the LiDAR relay subscribed to the command
topic the supervisor logs `supervisor_cloud_unavailable` and falls back to pose correction.

- Sign check on recorded trials: a 5 deg mount yaw gives an NDT error of -5.00 deg / +0.07 m
  (predicted -5.00 / +0.08); a 1 m shift gives -0.99 m (predicted -1.00).
- Fault then correction returns the points to within 6 cm out to 40 m (the longitudinal part of E,
  not estimated by v3).
- `test_lidar_cloud_correction_ros.py`: the real relay on an isolated domain, passthrough, correction
  per sensor following the table in time, release: all pass. Not yet run with AWSIM.

## Order of work

0. **Offline, done before any session.**
   - `live_preflight.py`: all checks pass.
   - `live_shadow_replay.py`: the core reproduces the offline v3 decisions on the recorded trials,
     and its latency is known.
1. **Phase 0, shadow mode** (normal launch; add `--lidar-relay` for LiDAR campaigns).
   - Campaigns: `live_shadow_nominal` (2 per goal) and `live_shadow_imu_bias_008` (1 per goal).
   - Check: no alarm on the fault-free drives.
   - Check: the logged decisions on the bias trials match an offline run of the same bags.
   - Check: the supervisor keeps up (decision wall time, no `supervisor_error`).
2. **Phase 1, active, library faults.** Launch `./Run_Autoware_Headless.sh --supervisor --lidar-relay`.
   - Campaigns, 3 trials per goal each: `live_nominal`, `live_imu_bias_008`, `live_imu_scale`,
     `live_imu_stuck`, `live_lidar_extr_yaw_all_50`, `live_lidar_extr_dy_all_10`,
     `live_lidar_extr_yaw_all_20`, `live_lidar_dropout_all_20`.
   - The control arm is the existing campaign of the same name, already recorded with stock Autoware.
3. **Phase 2, active, error shapes outside v2's six models.**
   - Campaigns: `live_imu_sweep_drift` (gyro drift), `live_lidar_extr_yaw_all_ramp` (NDT drift),
     `live_imu_sweep_pulse`, `live_h2_bias005_curve`.
   - A steering-report fault injector is still to be written (v3 detects steering faults; nothing
     injects them yet).
4. **Fresh test set.** Freeze v3 (hashes, like `framework_eval_v2_freeze.json`) before the phase 2
   recordings. Score them once.

Budget: phases 1 and 2 are 12 campaigns × 6 trials = 72 trials, about 6–7 h of AWSIM with
restarts every 12 trials.

## Session checklist

```bash
# Terminal 1
./Run_AWSIM.sh
# Terminal 2 (phase 1/2; phase 0: without --supervisor)
./Run_Autoware_Headless.sh --supervisor --lidar-relay
# Terminal 3
source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
python3 experiments/scripts/live_preflight.py --ros --expect active      # or: --expect shadow
./collect.sh live_nominal live_imu_bias_008 --max-trials 12
```

- **Wiring.** `live_preflight --ros` reports `active launch`: gyro_odometer and ekf_localizer read
  the `_supervised` topics. In an active launch the relay must run for every campaign, or Autoware
  has no IMU and no NDT. `collect.sh` starts it automatically.
- **Per trial.** The runner sets the supervisor's goal and clears the gate's external emergency
  before each trial. It marks a trial invalid on `relay_wiring_error`, `supervisor_error`, or a
  supervisor that never armed.
- **After a session:**
  - `analyse_experiments.py --campaign live_…`;
  - the trial's `fault_log.jsonl` carries `supervisor_*` and `relay_*` events;
  - the bag carries `/rac/supervisor/command` and both `_supervised` topics (record profile
    `supervisor`).

## What is measured

- **Per trial:**
  - the consequence (road-edge departure or lane exit, same definitions as offline), against the
    control arm;
  - detection time, side, choice;
  - decision latency (sim time from the data the decision used to the command);
  - whether the car stopped.
- **Fault-free drives:** any alarm, correction or stop.
- **Twin check:** each live trial is re-predicted offline from its own recording. Did the twin
  predict this response's outcome?

## Known limits going in

- **Decision latency.**
  - A twin decision takes 2.2–4.2 s after onset on the fastest faults: about 12 rollouts of 1.3 s
    each, 6 workers, queued together, with early exit (`analysis/latency_profile/after.md`).
  - **Act first, verify after** (default, `supervisor.hold: correct`). At the side decision
    (onset + 0.3–0.6 s on the LiDAR faults) the suspected sensor is already corrected: gyro
    substituted, NDT corrected by the current estimate and re-fitted every 0.5 s. The twin only
    confirms, releases or stops.
  - Releasing a correction needs the twin's own error as margin (`supervisor.guard_release:
    0.08`).
  - Shadow replay, all fault trials: 28/29 prevented at live timing, equal to offline timing,
    with 0 caused (`analysis/live_shadow/identified_planned_all_hc_gr8_v2sched.md`). With the old
    drop hold-out it was 18/29 live.
  - Still exposed: a fault that needs a stop waits for the twin (about 3 s).
- **Speed after the decision.** The supervisor predicts with a speed prior (median nominal speed by
  route position), not the trial's future speed.
- **CPU.** AWSIM and Autoware share the machine. `live_preflight --ros` measures rollout time under
  that load.
- **Trial structure.** The runner's stuck timeout ends a trial after a supervisor stop. A stopped
  car is a valid outcome in supervised campaigns.
