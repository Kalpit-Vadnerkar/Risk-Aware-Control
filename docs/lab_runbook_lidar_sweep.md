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

### 5. Complete to 3 trials x 2 goals, most decision-relevant first

```bash
./collect.sh lidar_extr_yaw_all_05 lidar_extr_yaw_all_20 lidar_extr_yaw_all_50 lidar_extr_yaw_top_20 \
  lidar_dropout_all_20 lidar_decim_all_001 lidar_range_all_08 lidar_noise_all_050 \
  lidar_extr_yaw_all_ramp lidar_relay_nominal
```

Then the rest of the LiDAR cells (same command, the full list from step 4,
without `--goals/--trials`). Run goal_026 nowhere for now (CLAUDE.md).

## Session 2: IMU sweep, then H2 (restart Autoware WITHOUT --lidar-relay)

```bash
./Run_Autoware_Headless.sh                    # "LiDAR input: pointcloud_raw_ex (AWSIM direct)"
./collect.sh imu_sweep_stuck_ttt06 --goals goal_012 --trials 1      # smoke test
T=$(ls -d experiments/data/imu_sweep_stuck_ttt06/goal_012/t1_*)
grep -E '"imu_bias_(on|off)"' $T/fault_log.jsonl | cut -c1-300
#   imu_bias_on zone_kind=gate_time_to_turn, gate.ttt_s ~6.0;
#   imu_bias_off end_reason=turn_end
python3 experiments/scripts/verify_imu_zone_arming.py --campaign imu_sweep_stuck_ttt06
```

Order: stuck rows (H1 / H2 time to turn), then scale rows, then bias rows,
then drift and pulse, then `h2_*`:

```bash
./collect.sh imu_sweep_stuck_ttt03 imu_sweep_stuck_ttt06 imu_sweep_stuck_ttt12 imu_sweep_stuck_straight \
  imu_sweep_scale_11 imu_sweep_scale_13 imu_sweep_scale_15 imu_sweep_scale_18 imu_sweep_scale_22 imu_sweep_scale_straight \
  imu_sweep_bias_001 imu_sweep_bias_002 imu_sweep_bias_003 imu_sweep_bias_005 imu_sweep_bias_008 imu_sweep_bias_012 \
  imu_sweep_drift imu_sweep_pulse
./collect.sh h2_bias005_ttt03 h2_bias005_ttt06 h2_bias005_none20 h2_bias005_braking h2_bias005_curve \
  h2_stuck_braking h2_stuck_curve
```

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
Archive or delete `nominal` `lidar_raw` bags (426 GB) or move data before
session 2.

## Proposed extra goals (not added; manifest unchanged)

Only calibration-split goals (`goal_split_manifest.json`) are eligible:
010, 013, 017, 020. Proposal: **goal_010** (881 m, one reachable turn, 485 m
straight, one curved road: good for none_within and braking) and **goal_013**
(435 m, one reachable turn after a 190 m straight, short trials). 017 and 020
duplicate 013's route. Caveat: 010, 017 and 020 lie 100 % on roads that
training goals also drive (013: 86 %, 007/012/026: 76–85 %). Only 007's 4th
turn, 012's 2nd and 3rd and 026's 2nd are turns the training data never
contains. "Unseen goal" therefore does not mean "unseen road".
