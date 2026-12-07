# Lab runbook: live LiDAR faults, IMU severity sweep, H2 strata

Written 2026-11-28, before any of this data exists. Campaigns are in
`experiments/configs/campaigns.yaml` under "NEW 2026-11-28, NOT YET
COLLECTED". Order: LiDAR first (gate 4 / H3), then the IMU sweep, then H2.

## What is new

| Piece | File |
|---|---|
| LiDAR fault relay (raw per-sensor clouds, passthrough when unarmed, wiring self-check) | `experiments/lib/lidar_fault_injector.py`, `experiments/lib/lidar_faults.py` |
| Autoware reads the relay only in relay mode | `velodyne_node_container.launch.py` (env `RAC_LIDAR_INPUT_TOPIC`), `./Run_Autoware_Headless.sh --lidar-relay` |
| Runner: starts the relay in relay mode, refuses a LiDAR campaign otherwise, merges its log into `fault_log.jsonl`, marks "never armed" / "wiring error" trials invalid | `experiments/scripts/run_experiments.py` |
| Delivery check from the bag | `experiments/scripts/verify_lidar_fault_delivery.py` |
| Onset gates (time to turn, straight, braking, curve entry) for IMU faults | `experiments/lib/onset_gates.py`, `fault_injector.py` (`onset_gate` in imu_params) |
| Route arc lengths the gates use | `experiments/configs/route_arcs.json` (`compute_route_arcs.py`) |

## Relay mode, in one paragraph

With `--lidar-relay`, Autoware's first LiDAR node (`crop_box_filter_self`)
reads `/sensing/lidar/{top,left,right}/pointcloud_raw_ex_faulted`. Those
topics exist only while `lidar_fault_injector.py` runs. `collect.sh` starts
it for every campaign while Autoware is in relay mode; it passes clouds
through untouched when there is no LiDAR fault. Without it Autoware has no
LiDAR. Relay mode is a launch-time setting: switching means restarting
Autoware. Run the IMU campaigns without `--lidar-relay`, so they stay
comparable with the 24 existing IMU trials.

## Before the session

1. Disk: `df -h ~/Desktop/Dissertation` needs about 1.6 GB per trial (base
   profile). The first session (about 80 trials) needs about 130 GB. Free on
   2026-11-28: 231 GB.
2. If goals changed: `compute_turn_zones.py`, `compute_tl_zones.py`, then
   `compute_route_arcs.py`. `python3 -m pytest -q experiments/scripts/test_onset_gates.py`
   fails if `route_arcs.json` is stale.
3. Offline tests (no AWSIM needed):
   ```bash
   source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
   python3 -m pytest -q experiments/scripts/test_lidar_faults.py experiments/scripts/test_onset_gates.py
   ```

## Session 1: LiDAR

### 1. Start (Terminal 1, Terminal 2)

```bash
./Run_AWSIM.sh
./Run_Autoware_Headless.sh --lidar-relay     # prints "LiDAR input: pointcloud_raw_ex_faulted (RELAY MODE ...)"
```

### 2. Preflight (Terminal 3)

```bash
source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
ros2 topic info -v /sensing/lidar/top/pointcloud_raw_ex_faulted | grep -E "Node name|Subscription count"
#   must list crop_box_filter_self as a subscriber (same for left, right)
ros2 topic info -v /sensing/lidar/top/pointcloud_raw_ex | grep "Node name"
#   must NOT list crop_box_filter_self (else Autoware still reads AWSIM directly)
ros2 node list | grep pose_instability_detector
cat ../autoware/src/launcher/autoware_launch/autoware_launch/config/system/diagnostics/.active_arm   # A
./collect.sh --status lidar_relay_nominal
```

Autoware is not localized yet at this point, because no relay runs. That is
expected: `collect.sh` starts the relay before its initial vehicle reset.

### 3. Smoke test: two trials, then stop and check

```bash
./collect.sh lidar_relay_nominal --goals goal_007 --trials 1
./collect.sh lidar_extr_yaw_all_20 --goals goal_007 --trials 1
```

Check these before going on:

```bash
T=$(ls -d experiments/data/lidar_extr_yaw_all_20/goal_007/t1_*)
grep -E '"lidar_(selfcheck|fault_on|fault_off|wiring_error)"' $T/fault_log.jsonl | cut -c1-200
#   selfcheck reason=fault_onset ok=true; lidar_fault_on; 3x lidar_fault_off; NO lidar_wiring_error
python3 experiments/scripts/verify_lidar_fault_delivery.py --trial $T
#   top/left/right (+ union): ICP vs map dyaw ~ +2.0 deg -> "DELIVERED"
grep lidar_shutdown experiments/data/lidar_extr_yaw_all_20/_meta/lidar_fault_log.jsonl | tail -1
#   proc_ms_p99 per sensor (bench: ~1.5 ms extrinsic; anything > 30 ms is a problem)
python3 experiments/scripts/analyse_experiments.py --campaign lidar_relay_nominal
#   the control trial reached the goal and drove like nominal
```

If the control trial did not localize or reach the goal, the relay is not
transparent. Stop, and look at `_meta/lidar_fault_injector.log` and
`ros2 topic hz /sensing/lidar/concatenated/pointcloud` (about 10 Hz).

### 4. Screen every LiDAR cell once (about 2.7 h, goal_007)

```bash
./collect.sh lidar_relay_nominal lidar_extr_yaw_all_05 lidar_extr_yaw_all_20 lidar_extr_yaw_all_50 \
  lidar_extr_dy_all_03 lidar_extr_dy_all_10 lidar_extr_yaw_top_20 lidar_extr_yaw_top_50 \
  lidar_dropout_top lidar_dropout_all_05 lidar_dropout_all_20 \
  lidar_decim_all_030 lidar_decim_all_005 lidar_decim_all_001 \
  lidar_range_all_30 lidar_range_all_15 lidar_range_all_08 \
  lidar_sector_top_120 lidar_sector_top_240 \
  lidar_noise_all_005 lidar_noise_all_020 lidar_noise_all_050 \
  lidar_delay_all_005 lidar_delay_all_020 lidar_delay_top_005 \
  lidar_extr_yaw_all_ramp lidar_decim_all_ramp \
  --goals goal_007 --trials 1
```

The runner does at most 12 trials per Autoware restart. Restart Terminal 2
with `--lidar-relay` again, then re-run the same command. An invalid trial
stops the run (moved to `_invalid/`). For a LiDAR fault, the expected
outcomes "MRM" and "stuck" are valid.

### 5. Replicate the decision-relevant cells (updated after the 2026-11-29 screen)

Screen result: `experiments/analysis/lidar_screen/screen.md`
(`lidar_screen_report.py`), delivery `verify_lidar_fault_delivery.py`
(26/26 DELIVERED). In the screen, 11 of 26 faults began with the car parked
at the s~224 red light: the onset was time-based (150 m runway, then
onset_delay_s). The two all-sensor dropouts ran entirely while parked. The
12 replicated cells therefore have a moving onset gate, `onset_gate:
{mode: none_within, none_s: 8, min_speed_mps: 6, clear_of: [turn, tl]}`.
In the dry run it fires at s~300-318 on goal_007 and s~201-205 on goal_012,
at 6 m/s. Their screen t1 on goal_007 is time-based: analyse the gated trials
(fault_log `lidar_fault_on` has a `gate` snapshot) and keep t1 as screen only.

```bash
CELLS="lidar_extr_yaw_all_05 lidar_extr_yaw_all_20 lidar_extr_yaw_all_50 lidar_extr_yaw_top_20 \
  lidar_extr_yaw_top_50 lidar_extr_yaw_all_ramp lidar_extr_dy_all_03 lidar_extr_dy_all_10 \
  lidar_delay_all_020 lidar_range_all_08 lidar_dropout_all_20 lidar_dropout_all_05 lidar_relay_nominal"
./collect.sh lidar_extr_yaw_all_20 --goals goal_012 --trials 1     # gated smoke test on the new goal: check it
./collect.sh $CELLS --goals goal_012 --trials 3                     # 38 trials, ~3.5 h
./collect.sh $CELLS --goals goal_007 --trials 4                     # t1 = screen; 39 gated trials, ~3 h
```

Restart Autoware with `--lidar-relay` every 12 trials, as before. That is
about 77 trials x 1.9 GB, roughly 146 GB of the ~195 GB free, so compress
the nominal set (nominal-bags skill) before the IMU sweep.

Screen only (absorbed: at nominal over the same arc): decim x4, noise x3,
range 15/30 m, sector x2, delay_all_005, delay_top_005 (acts as a top
dropout: the concatenator rejects the late cloud), dropout_top.
Run goal_026 nowhere for now (CLAUDE.md).

## Session 2: IMU sweep, then H2 (restart Autoware WITHOUT --lidar-relay)

**Since 2026-12-04, one wrapper runs the blocks in order** (it resumes, and refuses to
start before the evaluator is frozen or while the LiDAR relay runs):

```bash
experiments/scripts/collect_imu_sweep.sh --status     # per block: valid / extracted / dev
experiments/scripts/collect_imu_sweep.sh              # next block with missing trials
experiments/scripts/collect_imu_sweep.sh scale        # or one block: control stuck scale bias drift_pulse harmless h2
```

Blocks: `control` (new `imu_sweep_nominal`, fault-free, same launch) first, then
stuck, scale, bias, drift_pulse, harmless (`*_clear`, goal_012), h2. After the session
(sim stopped):

```bash
python3 experiments/scripts/imu_sweep_pipeline.py extract --jobs 3   # ROS + Autoware sourced
python3 experiments/scripts/imu_sweep_pipeline.py verify
python3 experiments/scripts/imu_sweep_pipeline.py score              # once, with the frozen v2
```

`score` refuses to run if any frozen file changed since
`experiments/configs/framework_eval_v2_freeze.json`. The dev/held-out split is now by
trial (`imu_dev_trials` in `framework_eval_heldout.json`): new `imu_sweep_stuck_ttt06`
trials are held out, the existing goal_012 t1 stays dev.

The manual commands below still work and show what each block does.

```bash
./Run_Autoware_Headless.sh                    # "LiDAR input: pointcloud_raw_ex (AWSIM direct)"
ros2 node list | grep pose_instability_detector   # must be listed (respawn patch, README Autoware Modifications 10)
./collect.sh imu_sweep_stuck_ttt06 --goals goal_012 --trials 1      # smoke test, then run check 8 below on it
T=$(ls -d experiments/data/imu_sweep_stuck_ttt06/goal_012/t1_*)
grep -E '"imu_bias_(on|off)"' $T/fault_log.jsonl | cut -c1-300
#   imu_bias_on zone_kind=gate_time_to_turn, gate.ttt_s ~6.0;
#   imu_bias_off end_reason=turn_end
python3 experiments/scripts/verify_imu_zone_arming.py --campaign imu_sweep_stuck_ttt06
```

**First, the two surprise cells on goal_007** (3 trials each, before
anything else). These are the cells where the pre-collection model
(`experiments/analysis/imu_sweep_predictions/predictions.md`) is least tested.
Neither regime occurs in the 24 dev trials.

```bash
./collect.sh imu_sweep_stuck_straight h2_bias005_none20 --goals goal_007 --trials 3
```

- `imu_sweep_stuck_straight`. Prediction: with the gyro frozen, the heading feedback is NDT-only (~1 s lag). The MPC weaves with a period of ~4.5 s and growing amplitude, then departs ~14 s after onset.
  - **Departs with a growing weave:** the closed-loop model holds in a new regime. The "harmless" straight arm is not harmless. Report it as consequential and keep it in H5 as a closed-loop-only case.
  - **No weave (steering stays small, lateral < 0.3 m):** the model's plant / steering-lag or NDT-gain assumption is wrong at cruise speed. Distrust its stuck-straight timing and the other high-speed stuck predictions. Diagnose from `lateral/diagnostic`, `predicted_trajectory` and `is_filter_activated`.
  - **Departs without a weave** (e.g. a slow drift off): a mechanism the model lacks. Look at `estimated_steer_offset` and `diagnostics_graph`.
- `h2_bias005_none20`. Prediction: NDT keeps lock and ψ ≈ 2.7°. The MPC's equilibrium offset (~0.85 m) meets the narrow gentle curve near s ≈ 615 (nominal margin 0.22 m), giving a departure ~18 s in. Only pose_instability_detector fires; the EKF, localization_error_monitor and NDT stay quiet.
  - **Departs this way:** the locked-offset mechanism is real. Bias 0.03–0.05 is consequential on goal_007 with every localization monitor quiet. This is the key Layer-2 case.
  - **No departure but a deviation of ~0.8 m:** the mechanism is right, but the margin or SDF is off. Check the nominal margin at that curve.
  - **Deviation < 0.3 m:** the MPC offset gain (K_ψ/K_y) or the steering-offset removal differs from the model. Distrust all bias consequence predictions until `lateral/diagnostic` explains it.

Then the rest: stuck rows (H1 / H2 time to turn), then scale rows, then bias
rows, then drift and pulse, then `h2_*`:

```bash
./collect.sh imu_sweep_stuck_ttt03 imu_sweep_stuck_ttt06 imu_sweep_stuck_ttt12 \
  imu_sweep_scale_11 imu_sweep_scale_13 imu_sweep_scale_15 imu_sweep_scale_18 imu_sweep_scale_22 \
  imu_sweep_bias_001 imu_sweep_bias_002 imu_sweep_bias_003 imu_sweep_bias_005 imu_sweep_bias_008 imu_sweep_bias_012 \
  imu_sweep_drift imu_sweep_pulse
./collect.sh imu_sweep_stuck_clear imu_sweep_scale_clear h2_bias005_clear      # goal_012 only (campaign goals)
./collect.sh h2_bias005_none20_long                                             # goal_007 only
./collect.sh h2_bias005_ttt03 h2_bias005_ttt06 h2_bias005_braking h2_bias005_curve \
  h2_stuck_braking h2_stuck_curve
```

Changed 2026-11-29 after the surprise cells (see the pre-registration change log):
- `imu_sweep_stuck_straight` and `h2_bias005_none20` are done (goal_007 ×3) and
  superseded. `imu_sweep_scale_straight` is retired.
- The `*_clear` cells are the harmless arms: clear of turns, curves and light
  approaches.
- A `stuck_ttt*` trial can end with `end_reason=max_on_seconds` when the car
  leaves the road in the turn and never reaches its end (smoke trial
  2026-11-29). That is a valid trial, not a gate failure.
- Check the "stops" field in the scoring: a red light inside the fault window
  changes the outcome.

The braking gate did not fire in 1 of 12 nominal dry-run trials. On
such a trial the fault never arms and the trial is invalid; the runner
re-runs the slot. Use `--on-invalid continue` for the `h2_*_braking`
campaigns so that one miss does not stop the batch.

## After collection (every campaign)

The standing checklist (`experiment_plan.md`), plus the new checks:

1. `python3 experiments/scripts/analyse_experiments.py --campaign X`
2. `python3 experiments/scripts/analyze_mrm_diagnostics.py --batch experiments/data/X`
3. `python3 experiments/scripts/plot_routes.py ...`
4. Fault campaigns: `compare_fault_vs_nominal.py`, and
   - IMU: `verify_imu_zone_arming.py --campaign X` (gated cycles are checked by route progress)
   - LiDAR: `verify_lidar_fault_delivery.py --campaign X`. Every trial must be
     DELIVERED; NOT DELIVERED trials are not faulted data. WEAK means visible
     but imprecise (side sensors, noise below sigma 0.1, mild decimation).
5. Delete leftover trial directories that `./collect.sh --status` lists.
6. Regenerate `turn_zones.json` / `tl_zones.json` / `route_arcs.json` when goals change.
7. Three-tier labels (injected / manifested / consequential) from AWSIM truth,
   reported for every campaign, including the ones where nothing happened.
8. **New diagnosis topics (since 2026-11-29): present, with non-zero counts.**
   Run on the first trial of a session, and again whenever a trial misbehaves:

   ```bash
   T=$(ls -d experiments/data/X/goal_*/t* | tail -1)
   python3 - "$T/rosbag/metadata.yaml" <<'EOF'
   import sys, yaml
   m = yaml.safe_load(open(sys.argv[1]))['rosbag2_bagfile_information']
   n = {t['topic_metadata']['name']: t['message_count'] for t in m['topics_with_message_count']}
   dur = m['duration']['nanoseconds'] / 1e9
   new = ['/control/trajectory_follower/lateral/predicted_trajectory',
          '/control/trajectory_follower/lateral/diagnostic',
          '/control/trajectory_follower/controller_node_exe/output/estimated_steer_offset',
          '/control/trajectory_follower/control_cmd',
          '/control/vehicle_cmd_gate/is_filter_activated',
          '/control/control_validator/validation_status',
          '/control/autonomous_emergency_braking/debug/markers',
          '/control/autonomous_emergency_braking/metrics',
          '/localization/pose_twist_fusion_filter/biased_pose_with_covariance',
          '/localization/pose_estimator/initial_pose_with_covariance',
          '/localization/pose_twist_fusion_filter/pose_instability_detector/debug/diff_pose',
          '/diagnostics_graph/status', '/diagnostics_graph/struct',
          '/system/operation_mode/availability',
          '/sensing/imu/gyro_bias', '/sensing/imu/gyro_scale']
   for t in new:
       c = n.get(t, 0)
       print(f'{t:85s} {c:7d} {c / dur:6.1f} Hz {"MISSING" if c == 0 else ""}')
   EOF
   du -sh $T/rosbag
   ```

   **Expected rates:**
   - predicted_trajectory, diagnostic, steer_offset and pre-gate control_cmd: about 33 Hz each.
   - is_filter_activated and validation_status: at the command rate.
   - AEB markers: 10 Hz.
   - biased_pose: about 50 Hz.
   - initial_pose: 10 Hz.
   - diff_pose: 2 Hz.
   - diagnostics_graph/status: 10 Hz.
   - operation_mode/availability: on change, so a few messages are fine.

   **Counts that can be small without a problem:**
   - `diagnostics_graph/struct`: latched, 1 message.
   - `gyro_bias` / `gyro_scale`: published only once the validator has an estimate, so sparse.

   **Investigate, not ignore:**
   - **`diff_pose` at 0, or stopping partway through:** pose_instability_detector is down. The respawn patch (README Autoware Modifications 10) should bring it back within ~2 s. Check `grep "pose_instability.*died" ~/.ros/log/latest/launch.log`.
   - **The bag grows by more than ~10% against an equal-length pre-change trial** (IMU trials were ~9 MB/s): look at AEB markers and `diagnostics_graph/status` first (estimated ~2–5% each). Drop the offender from `config.py` and note it here.

## Budget

Trial durations: 2026-11-21/22 campaigns, about 4.7 min per nominal trial on
goal_007/012 and about 5.8 min per IMU fault trial (stuck timeout 100 s),
plus about 0.4 min per trial for the Autoware restart every 12 trials.

| Block | Cells | Trials | Hours | Disk |
|---|---|---|---|---|
| LiDAR screen (1 trial, goal_007) | 27 | 27 | 2.7 | 43 GB |
| LiDAR complete (3 x goal_007, goal_012) | 27 | 162 total | 16 | 260 GB |
| IMU sweep (3 x 007, 012) | 18 | 108 | 11 | 173 GB |
| H2 strata (3 x 007, 012) | 7 | 42 | 4.3 | 67 GB |
| Extra goals 010 + 013, sweep scale/stuck rows (proposal) | 10 | 60 | 5 | 96 GB |

Everything together is about 37 h and about 600 GB: more than is free.

**Measured 2026-11-29:** about 2.0 GB and 3.5 min per trial with the new topics.

**Disk plan:** compress the nominal bags (426 GB → about 250 GB, saving
~170 GB) after the LiDAR block, with the collection stopped:
- Script: `experiments/scripts/compress_nominal_bags.py`.
- Safe-access workflow: `.claude/skills/nominal-bags/SKILL.md`.
- The bags stay directly readable; no analysis code changes.

## Proposed extra goals (not added; manifest unchanged)

Only calibration-split goals (`goal_split_manifest.json`) are eligible:
010, 013, 017, 020. Proposal: **goal_010** (881 m, one reachable turn, 485 m
straight, one curved road: good for none_within and braking) and **goal_013**
(435 m, one reachable turn after a 190 m straight, short trials). 017 and 020
duplicate 013's route. Caveat: 010, 017 and 020 lie 100 % on roads that
training goals also drive (013: 86 %, 007/012/026: 76–85 %). Only 007's 4th
turn, 012's 2nd and 3rd and 026's 2nd are turns the training data never
contains. "Unseen goal" therefore does not mean "unseen road".
