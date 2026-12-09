# Risk-Aware Control for Autonomous Vehicles

**Repo name is a legacy artifact — see `CLAUDE.md` and `TODO.md` for the current framing.**
As of the 2026-07-24 reframe, the dissertation's core contribution is a digital-twin
fault-detection framework that detects **belief divergence under a map-grounded prior**
(the strong form: negative-evidence detection — the map licenses a hard expectation, and
the fault signature is perception failing to report what must be there), reports it with
**calibrated confidence**, and measures **lead time** before the divergence degrades
vehicle safety. Active risk-aware control (RISE — Residual-Informed Safety Envelopes,
relaxing a velocity constraint using the residual signal) is now a deprioritized
future-work chapter, not the claim under defense — see `docs/archive/design_decisions.md` item 10
for why scenario-based avoidance work is scoped out of the current priority queue.

**Principal Investigator:** Kalpit Vadnerkar  
**Institution:** Clemson University, Department of Electrical and Computer Engineering  
**Advisor:** Pierluigi Pisu, PhD

---

## Machine Specs (Workstation — RTX A6000)

| Component | Spec |
|-----------|------|
| GPU | NVIDIA RTX A6000 (49 GB) |
| CPU | Intel Core i9-10920X @ 3.50 GHz (24 threads) |
| RAM | 62 GB |
| OS | Ubuntu 22.04.5 LTS, kernel 6.8.0-134-generic |
| CUDA driver | 610.43.02 |
| ROS2 | Humble |

Previous workstation (P5000: 16GB, Xeon W-2135, 32GB RAM) specs kept in git history.

---

## Workspace Layout

This repo assumes Autoware and AWSIM are installed in the **parent directory**
(`/home/kvadner/Desktop/Dissertation/`), not inside this repo.

```
/home/kvadner/Desktop/Dissertation/        ← workspace root
├── autoware/                              ← Autoware Universe (pre-built, NOT in git)
│   ├── install/                           ← sourced by all scripts
│   └── src/
├── awsim_labs_v1.6.1/                     ← AWSIM Labs binary (NOT in git)
│   └── awsim_labs.x86_64
├── Map/
│   └── nishishinjuku_autoware_map/        ← HD map (NOT in git)
│       ├── lanelet2_map.osm
│       └── pointcloud_map.pcd
├── Graph-Scene-Representation-and-Prediction/  ← READ-ONLY T-ITS 2025 reference
└── Risk-Aware-Control/                    ← this repo
    ├── Run_AWSIM.sh
    ├── Run_Autoware.sh
    ├── Run_Autoware_Headless.sh
    ├── collect.sh                         ← primary data collection script
    ├── cleanup.sh
    ├── TODO.md                            ← task list (start here)
    ├── experiments/
    │   ├── configs/                       ← campaigns.yaml, goals, zone files
    │   ├── lib/                           ← config (what to record), fault injector, object relay
    │   ├── scripts/                       ← run_experiments.py (runner) and analysis tools
    │   └── data/                          ← collected trials (gitignored)
    ├── st_gat/                            ← ST-GAT model and inference pipeline
    │   ├── model/                         ← architecture, loss, dataset
    │   ├── pipeline/                      ← bag reader, sequence builder
    │   ├── checkpoints/                   ← trained model weights
    │   └── results/residuals/             ← per-run residual CSVs
    └── docs/
        ├── architecture.md                ← current pipeline design
        ├── findings.md                    ← what has been measured, with numbers
        ├── experiment_plan.md             ← what to collect next
        └── archive/                       ← historical notes (not maintained)
```

---

## Quick Start

```bash
# Terminal 1: AWSIM
./Run_AWSIM.sh
# Terminal 2: Autoware (headless)
./Run_Autoware_Headless.sh
# Terminal 3: collect
./collect.sh --status             # progress, no ROS needed
./collect.sh nominal              # next <=12 missing nominal trials
```

Each run does at most 12 trials, then asks for an Autoware restart; re-run the
same command and it continues with what is missing. Campaigns:
`experiments/configs/campaigns.yaml`. What is recorded and why:
`docs/data_inventory.md`.

---

## Autoware Modifications

The Autoware install at `/home/kvadner/Desktop/Dissertation/autoware/` has been modified. The files live in `src/` and are symlinked into `install/` — edit the `src/` path.

> **If Autoware is ever rebuilt or reinstalled, reapply all changes below before running experiments.**

### 1. Velocity limit

| File | Change |
|------|--------|
| `config/planning/scenario_planning/common/common.param.yaml` | `max_vel: 11.11` (was 4.17 m/s) |

### 2. Object relay wiring

| File | Change |
|------|--------|
| `launch/components/tier4_planning_component.launch.xml` line 13 | `planning_input_objects_topic_name` → `objects_filtered` |

**Why:** Planning reads `/perception/object_recognition/objects_filtered`, which `experiments/lib/object_relay.py` copies from the perception output (started by the runner). It is the hook for injecting a perception fault.

### 3. MRM deadlock fixes — diagnostic gate for autonomous mode

This is the largest change. The default Autoware diagnostic chain triggers MRM (Minimum Risk Maneuver) on many conditions that are normal during AWSIM experiments — routing resets between trials, TF briefly dropping during teleports, rosbag2_recorder momentarily registering twice, EKF twist updates lagging through the Python IMU relay. Each of these caused MRM_SUCCEEDED deadlocks that permanently wedged the vehicle.

**This configuration is "Arm A" (safety features disabled) in the current two-arm fault-injection design — see `TODO.md` and `docs/archive/theoretical_framework.md` §4.** There is no "Arm B" (stock/full diagnostic gate, used as a ground-truth oracle for lead-time measurement) configuration yet; that's an open gap, not just a documentation one.

**All paths below are relative to** `config/system/diagnostics/` (inside `autoware_launch`).

**Note:** Always edit `autoware-main.yaml`, not `autoware-awsim.yaml`. Defining the same path in both causes a `PathConflict` crash in the diagnostic graph aggregator.

#### `autoware-main.yaml` — simplified `/autoware/modes/autonomous`

```yaml
- path: /autoware/modes/autonomous
  type: and
  list:
    - { type: link, link: /autoware/map }
    - { type: link, link: /autoware/control/autonomous }
    - { type: link, link: /autoware/vehicle }
    - { type: link, link: /autoware/system/autonomous }
    - { type: link, link: /adapi/mrm_request/delegate }
    # planning/perception removed: routing state errors during experiment resets
    #   block autonomous mode and cause unrecoverable MRM deadlocks.
    # localization removed: TF/pose_twist/accuracy all fail transiently during
    #   vehicle teleports between trials. AWSIM provides ground-truth localization.
    # control/autonomous and system/autonomous defined below.
```

#### `control.yaml` — add `/autoware/control/autonomous`

Append this unit to the file:

```yaml
- path: /autoware/control/autonomous
  type: and
  list:
    - { type: link, link: /autoware/control/node_alive_monitoring/command_gate }
    - { type: link, link: /autoware/control/emergency_braking }
  # topic_rate_check/control_command and trajectory_follower excluded:
  # control_cmd is not yet flowing at engage time (0-speed), triggering
  # immediate MRM_SUCCEEDED before the vehicle can start moving.
  # lane_departure and control_state excluded: both STALE at engage time.
```

#### `system.yaml` — add `/autoware/system/autonomous`

Append this unit to the file:

```yaml
- path: /autoware/system/autonomous
  type: and
  list:
    - { type: link, link: /autoware/system/topic_rate_check/emergency_control_command }
    - { type: link, link: /autoware/system/emergency_stop_operation }
  # duplicated_node_checker excluded: rosbag2_recorder briefly registers twice
  # between experiment trials, firing ERROR → MRM deadlock mid-session.
```

### 4. Experiment runner — post-stuck recovery timing

**File:** `experiments/scripts/run_experiments.py`

After a stuck trial (vehicle stopped for 200s timeout), the behavior_path_planner needs time to fully unwind its internal state before it can plan a new route. The original 3-second sleep was insufficient — extended to 20 seconds, and the route re-set and trajectory timeouts were increased:

| Parameter | Before | After |
|-----------|--------|-------|
| Sleep after `clear_route()` on trajectory timeout | 3 s | 20 s |
| `set_goal` timeout on re-set attempt | 30 s | 60 s |
| Trajectory wait after route re-set | 60 s | 90 s |

### 5. Autoware restart cadence

After approximately 18–36 experiments (one or two full campaigns), the behavior_path_planner accumulates internal state that prevents trajectory generation on subsequent route sets. **Restart Autoware between runs**: `collect.sh` stops after `--max-trials` (default 12) and tells you to restart.

Some launches come up with the MRM state flapping (NORMAL → MRM_OPERATING for ~0.1 s every 2–4 s, parked or driving; 2 of 7 nominal launches on 2026-11-22, 33–108 triggers per trial instead of 0–3). Driving is unaffected but every MRM measure is meaningless, so before each trial the runner watches the MRM state for 20 s while parked and stops with "restart Autoware" if it sees more than one trigger. `result.json` also records `pre_drive_mrm_triggers` (engage phase, before any fault can arm; >1 means a flapping launch). Cause (2026-11-22): the 1 Hz `/adapi/mrm_request/delegate` diag unit, the only input to the stop mode and part of the autonomous gate, went stale under the default 1.0 s timeout; every trigger was phase-locked to a 1 s grid. Arm A now sets `timeout: 3.0` on it (as upstream `autoware-carla.yaml` does); Arm B is left stock. Nominal was collected before this change; imu_bias_003 onward after it.

### 6. Trajectory topic renamed upstream (found 2026-07-21, RTX A6000 machine)

This Autoware Universe checkout no longer publishes the final planned trajectory on
`/planning/scenario_planning/trajectory` (0 publishers) — it now publishes on
`/planning/trajectory` instead. Symptom: `set_goal_and_engage()` sets the route
successfully (Autoware reaches `WAITING_FOR_ENGAGE`) but `_wait_for_trajectory()` times
out forever waiting on the old topic name, with no MRM ever firing (nothing in the
diagnostic chain watches for trajectory presence). Fixed in `experiments/lib/ros_utils.py`,
`config.py`, `metrics.py`, and `perception_interceptor.py` to use `/planning/trajectory`.
If Autoware is ever pulled to a newer commit again, re-check this topic name first if
trials start failing with `engage_failed` despite a route being SET.

### 7. EKF twist-queue overflow → intermittent MRM blips during nominal driving (found 2026-07-21)

A successful nominal run still logged 73 brief (~0.1s) MRM_OPERATING blips with harsh
braking artifacts (max_jerk ~1000, 53 hard-brake events), despite reaching the goal.
Rosbag `/diagnostics` analysis traced it to `ekf_localizer`: repeated "twist topic is
delay" / "mahalanobis distance of twist topic is large" warnings, matching a live
"[EKF] Twist queue size (3) is exceeding max_queue_size (2)" log at boot — the Python
IMU relay delivers twist updates burstier than EKF's default queue (size 2) tolerates.
This cascades into `control_validator` deviation errors, which push
`operation_mode_availability` down long enough (mrm_handler's default 0.5s timeout) to
fire a brief MRM.

**Fix:** `config/localization/ekf_localizer.param.yaml` — `twist_smoothing_steps` and
`max_twist_queue_size` bumped 2 → 4. `config/system/mrm_handler/mrm_handler.param.yaml`
— `timeout_operation_mode_availability` bumped 0.5s → 1.0s as a second layer of
tolerance for brief transients (same philosophy as the item 3/4 fixes above).

### 8. Fault-injector topic wiring (found 2026-07-22)

The TL and IMU fault campaigns (`experiments/lib/fault_injector.py`) silently had
zero effect on the vehicle — confirmed via `fault_log.jsonl` showing
`msg_count_tl: 0` across all 4 `tl_fault_s1..s4` campaigns' first real trials,
and zero behavioral difference from nominal via
`experiments/scripts/compare_fault_vs_nominal.py`. Root cause was topic wiring,
not injection logic — two different bugs, same category:

- **TL:** the injector subscribed to `.../traffic_signals_raw`, a topic that
  doesn't exist anywhere in this Autoware install (there is no raw/final split
  in the TL pipeline — grepped the full source tree, zero hits). It never
  received a single message. Fixed by subscribing to Autoware's real final
  output (`traffic_signals`, left unmodified) and publishing to a new
  `traffic_signals_faulted` topic instead — mirroring the objects pattern below.
- **IMU:** the injector's wiring was already correct (subscribes real
  `imu_data`, publishes `imu_data_faulted`) — but nothing consumed the faulted
  topic. `gyro_odometer` still defaulted to reading the original `imu_data`, so
  the bias was computed and logged but never reached the EKF.

**Fix (mirrors item 2's `objects` → `objects_filtered` pattern exactly — leave
Autoware's own perception output alone, repoint the *consumer*):**

| File | Change |
|------|--------|
| `launch/scenario_planning/lane_driving/behavior_planning/behavior_planning.launch.xml` line 9 | `input_traffic_light_topic_name` → `/perception/traffic_light_recognition/traffic_signals_faulted` |
| `autoware_gyro_odometer`'s `launch/gyro_odometer.launch.xml` line 4 | `input_imu_topic` → `/sensing/imu/imu_data_faulted` |

Both topics only carry real (possibly-faulted) data once `fault_injector.py` is
running — but that's already unconditional for every campaign including
nominal (`run_experiments.py`: "always-running relay; passthrough when no
fault specified"), same as the `objects` interceptor, so nominal collection is
unaffected. `experiments/lib/config.py`'s `RECORDING_TOPICS` updated to record
both the faulted and unmodified topics for each sensor (was recording the
nonexistent `traffic_signals_raw` and missing `imu_data_faulted` entirely).
**Requires an Autoware restart to take effect** (launch-file args are
load-time only) — any `tl_fault_*`/`imu_fault_*` trials collected before this
fix should be treated as invalid (the fault never reached the vehicle) and
rerun.

**Validated 2026-07-21** (Autoware restarted to pick up the new params — these are
load-time, not hot-reloadable): the targeted `ekf_localizer` twist warnings dropped from
261 to 5 in a fresh `nom_v11` trial. Confirmed via `ros2 param get` that both nodes
picked up the new values after restart.

**Residual findings, deferred (not blocking data collection):**
- MRM trigger count dropped 73 → 31 despite the second trial running at a *higher*
  speed (11.11 vs 7 m/s, which should make transients worse, not better) — real
  improvement, not fully eliminated. All 31 still self-recovered (100% recovery rate,
  ~0.096s avg duration).
- A different, persistent issue is now the dominant diagnostic error:
  `duplicated_node_checker` fired 1710 times on
  `/perception/traffic_light_recognition/traffic_light/traffic_light_camera_info_relay`
  — a node double-registering, continuously rather than as a brief transient. Already
  excluded from the autonomous-mode gate (see item 3), so it isn't itself causing MRM,
  but is a real hygiene issue worth investigating separately.
- The likely actual remaining MRM cause is `control_validator` (`acceleration_error`,
  `max_distance_deviation`) — plausibly just the natural consequence of more aggressive
  tracking deviation at higher speed, not a quick config fix. Would need controller/
  velocity-smoother tuning work to reduce further, treated as future work rather than
  a blocker — data collection works fine as-is (goal reached, 100% MRM recovery).

### 9. LiDAR fault relay input (added 2026-11-28)

`common_awsim_labs_sensor_launch/launch/velodyne_node_container.launch.py`
(`crop_box_filter_self` remap): `("input", "pointcloud_raw_ex")` became
`("input", os.environ.get("RAC_LIDAR_INPUT_TOPIC", "pointcloud_raw_ex"))`
(+ `import os`). Unset (the default) = unchanged. `./Run_Autoware_Headless.sh
--lidar-relay` sets it to `pointcloud_raw_ex_faulted`, so the LiDAR chain
reads `experiments/lib/lidar_fault_injector.py`. The runner starts that relay
whenever Autoware is in this mode. See `docs/lab_runbook_lidar_sweep.md`.

### 10. pose_instability_detector respawn (added 2026-11-29)

`autoware_pose_instability_detector`'s `launch/pose_instability_detector.launch.xml`
(`src/universe/autoware_universe/localization/...`, symlinked into `install/`):
`respawn="true" respawn_delay="2.0"` on the `<node>`.

**Why:**
- The node aborts with `cannot store a negative time point in rclcpp::Time`.
  This happened in 7 of the 15 Autoware sessions of 2026-11-21/22, 7–20 min
  into the session, in both checked cases during the reset between trials
  (`~/.ros/log/*/launch.log`: `process has died ... exit code -6`).
- It was never restarted, so `localization: pose_instability_detector` is
  missing from every bag after the crash. It is present in only 9 of the 30
  goal_007/012 bags of 2026-11-21/22: the 6 bias_003 trials, scale/012/t3 and
  2 of 6 nominal trials.
- In the sessions without a crash it publishes normally at 2 Hz.
- The launch is unconditional; no param disables it. The crash itself
  (`clip_out_necessary_twist` / `dead_reckon` timing) is not fixed; respawn
  only bounds the gap to about 2 s.

**Requires an Autoware restart.** Check: `ros2 node list | grep pose_instability_detector`.
Its liveness is also visible in the bag as
`/localization/pose_twist_fusion_filter/pose_instability_detector/debug/diff_pose`.

---


### 11. Live supervisor inputs (added 2026-12-05)

Two launch files (both symlinked into `install/`, no rebuild) read an environment variable whose
default is the topic used before, so every other campaign is unchanged:

| File (under `autoware/src`) | Change |
|------|--------|
| `core/autoware_core/localization/autoware_gyro_odometer/launch/gyro_odometer.launch.xml` | `input_imu_topic` default `$(env RAC_IMU_INPUT_TOPIC /sensing/imu/imu_data_faulted)` |
| `launcher/autoware_launch/tier4_universe_launch/tier4_localization_launch/launch/pose_twist_fusion_filter/pose_twist_fusion_filter.launch.xml` | `input_pose_with_cov_name` `$(env RAC_NDT_POSE_TOPIC /localization/pose_estimator/pose_with_covariance)` |

`./Run_Autoware_Headless.sh --supervisor` sets both to the `_supervised` topics published by
`experiments/lib/response_relay.py`, which the runner then starts for every campaign. See
`docs/live_run_plan.md`; `experiments/scripts/live_preflight.py` checks the switches are present.
### 12. Trajectory relay for the risk supervisor (added 2026-12-07)

| File (under `autoware/src`) | Change |
|------|--------|
| `launcher/autoware_launch/tier4_universe_launch/tier4_planning_launch/launch/planning.launch.xml` | planning_validator `output_trajectory` `$(env RAC_PLANNING_TRAJ_TOPIC /planning/trajectory)` |

`./Run_Autoware_Headless.sh --traj-relay` sets it to `/planning/trajectory_autoware`;
`experiments/lib/trajectory_relay.py` then owns `/planning/trajectory` (byte-identical passthrough,
or the risk supervisor's edit of Autoware's trajectory), so the stock MPC/PID, AEB's predicted
path and the lane-departure checker all follow what is driven. Unset = stock. Design and pitfalls:
`docs/autoware_trajectory_override.md`; runbook: `docs/risk_loop_live_plan.md`.

## Data Collection Campaigns

Defined in `experiments/configs/campaigns.yaml` (name, goals, trials per
goal, fault parameters, recording profile); `./collect.sh --status` shows
progress. All runs at the map speed limit (11.11 m/s), Arm A unless stated.

| Campaign | Goals | Fault |
|---|---|---|
| `nominal` | all 26 | none |
| `imu_bias_003`, `imu_bias_008` | 007, 012 | constant gyro bias 0.03 / 0.08 rad/s, periodic |
| `imu_scale`, `imu_stuck` | 007, 012 | gyro x1.8 / frozen, during turns |
| `tl_oscillate`, `tl_unknown`, `tl_blackout` | 007, 012, 026 | reported light alternates / UNKNOWN / none |
| `tl_conf_030`, `_050`, `_070` | 007, 012, 026 | confidence x0.7 / x0.5 / x0.3 |

Trial layout: `experiments/data/<campaign>/<goal>/t<N>_<timestamp>/`
(`metadata.json` with the full campaign parameters and git commit,
`result.json`, `metrics.json`, `fault_log.jsonl`, `recorder.log`, `rosbag/`
in MCAP). Invalid trials are moved to `<campaign>/_invalid/`: no bag, the
vehicle never started the route (`engage_failed`), a nominal trial that did
not reach the goal, or a fault that never armed. A re-run slot gets the next
unused `t<N>`.

After each batch (CLAUDE.md, "Before trusting newly-collected data"):

```bash
python3 experiments/scripts/analyse_experiments.py --campaign nominal          # JSON only
python3 experiments/scripts/analyze_mrm_diagnostics.py --batch experiments/data/nominal
python3 experiments/scripts/plot_routes.py --data-dir experiments/data/nominal # -> experiments/analysis/route_maps/nominal/
```

Model data (nominal only; ROS + venv sourced, `STGAT_GRAPH_FRAME` set):

```bash
python3 -m st_gat.pipeline.run_pipeline                 # extract new trials, rebuild train / cal split
python3 experiments/scripts/manage_goal_split.py verify
```

---

## Recorded Topics

`experiments/lib/config.py` `RECORDING_PROFILES`; reasons per topic in
`docs/data_inventory.md`. `base` (~1.7 GB per trial, mostly the merged LiDAR
cloud) on every campaign; `lidar_raw` adds the three per-sensor raw clouds
(~4.5 GB more) on `nominal` and future LiDAR-fault campaigns. Since 2026-11-29 `base` also carries the
controller / EKF / AEB / diagnostic-graph topics needed to diagnose the IMU
sweep (about +0.6–1.0 MB/s; list in `docs/data_inventory.md`).

---

## Related Work

- **IEEE T-ITS 2025 Paper:** "Digital Twins as Predictive Models for Real-Time Probabilistic
  Risk Assessment of Autonomous Vehicles"
- **Reference codebase:** `../Graph-Scene-Representation-and-Prediction/` (READ-ONLY — not a runtime
  dependency; `Point`, `GraphBuilder`, and a trimmed `MapProcessor` are copied into
  `st_gat/pipeline/Data_Curator/` and `st_gat/pipeline/State_Estimator/` — same
  package/class names as the original, just not imported live from that repo)

## Contact

- **Email:** kvadner@clemson.edu
- **Lab:** Center for Connected Multimodal Mobility (C2M2), Clemson University
