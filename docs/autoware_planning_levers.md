# Autoware planning: levers between "do nothing" and "stop" (2026-12-04)

Read-only source review of this install (`../autoware/src`), done by an agent and
recorded here. Paths: `AL` = `autoware_launch/autoware_launch`, `BPP` =
`planning/behavior_path_planner`, `MVP` = `planning/motion_velocity_planner`; line
numbers as read on 2026-12-04. Items marked *inferred* were reasoned, not read.

## What is launched

- `Run_Autoware_Headless.sh` → `e2e_simulator.launch.xml`, planning preset `default`
  (`AL/config/planning/preset/default_preset.yaml`), `rule_based` planner (no diffusion
  planner). Planning reads objects from `/perception/object_recognition/objects_filtered`
  (the project's PerceptionInterceptor).
- Every behavior-path module has `enable_rtc: false` (scene_module_manager.param.yaml
  28-92) = RTC auto mode: lateral manoeuvres run without approval. RTC endpoints still
  exist per module: `/planning/cooperate_status/<name>`,
  `/planning/cooperate_commands/<name>` (ACTIVATE=1 / DEACTIVATE=0),
  `/planning/enable_auto_mode/<name>`. Side shift has no RTC.

## Modules

| Module | Does | Enabled | Runtime control point | Localization fault | Step 2 |
|---|---|---|---|---|---|
| static_obstacle_avoidance | lateral shift around stopped objects (soft 0.5 m / hard 0.2 m for vehicles) | yes | RTC force-ACTIVATE; live margins | veto shifts; widen margins | **stalled car mid-lane**: "ambiguous vehicle", policy `manual` (yaml 155) → stock Autoware stops and waits for an operator; a supervisor can approve via RTC |
| avoidance_by_lane_change | lane change around a stopped object within 80 m | yes | RTC veto/approve | veto | stalled car, multi-lane roads |
| lane_change (normal) | route-driven lane change; blocked near crosswalks / intersections / lights; safety check ignores `unknown` | yes | `/planning/mission_planning/manual_lane_change_handler/set_preferred_lane` (LEFT 0, RIGHT 1, AUTO 2) | move away from a threatened edge; veto during a fault | bypass a blocked lane |
| external_request_lane_change | vestigial | **no** | – | – | – |
| side_shift | lateral path offset, clamped to the lane (≈ ±0.35 m in a 3.2 m lane, *inferred*); **no object check** | yes | `LateralOffset` on `/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner/input/lateral_offset` (≥ 1 s apart); params live | best lateral lever: offset away from the edge / by −bias | small nudge only |
| dynamic_obstacle_avoidance | lateral avoid of moving objects (≤ 0.5 m) | **no** (relaunch to enable) | – | – | would help cut-in / pedestrians |
| obstacle_cruise | ACC, cut-in follow, 5 m margin | yes | PID live; velocity limit | indirect | cut-in (longitudinal) |
| obstacle_stop / slow_down | stop 5 m behind obstacles (RSS); slow to 2-8 m/s within 1 m | yes | almost no live params | – | stall, cut-in |
| run_out / dynamic_obstacle_stop | stop for pedestrians / bikes, moving objects entering the path within 5 s | yes | live | – | pedestrian emergence |
| out_of_lane | slow/stop when ego overlaps a lane with a conflicting object | yes | live ego extra offsets | inflate offsets | indirect |
| boundary_departure_prevention | slow/stop near `road_border` | yes | live `abnormality.localization.footprint_envelop.lat_m` (0.25) | **widen by the bias estimate** | – |
| AEB | emergency brake | yes | live `use_imu_path` | **its ego path is built from the gyro**: a gyro fault can cause false or missed AEB (*inferred*); switch it off the gyro | last resort |
| surround_obstacle_checker | | no | | | |
| goal / start planner | pull over at goal only (3 road_shoulder lanelets in the map) | yes | goal pose | – | – |
| MRM | comfortable stop (−1.0 m/s²) and emergency stop; **pull-over off** | | MRM request | terminal | terminal |

Velocity limit: besides `/planning/scenario_planning/max_velocity_default`, the selector
takes per-sender limits on `/planning/scenario_planning/max_velocity_candidates` and
clears by sender on `/planning/scenario_planning/clear_velocity_limit` (hardest limit
wins), so the supervisor can own and clear its own limit.

**Bug (read from code):** the live update of the ambiguous-vehicle policy looks up
`avoidance.avoidance.lateral.avoidance_for_ambiguous_vehicle.*` but the parameter is
declared as `avoidance.target_filtering.avoidance_for_ambiguous_vehicle.policy`, so
`ros2 param set … policy auto` is accepted and does nothing. Change it in the yaml at
launch, or force-activate through RTC.

## Response ladder (least to most disruptive, all runtime, no relaunch)

0. Monitor `/planning/cooperate_status/*` (what Autoware is about to do).
1. Veto lateral manoeuvres: `/planning/enable_auto_mode/{lane_change,static_obstacle_avoidance,avoidance_by_lane_change}_{left,right}` `enable:false`.
2. Widen envelopes (live params): BDP localization envelope, out_of_lane ego offsets,
   avoidance lateral margins, side_shift margin; AEB `use_imu_path:=false` under a gyro fault.
3. Speed cap with comfort limits: `VelocityLimit` (sender `rac_supervisor`) on `max_velocity_candidates`.
4. Lateral offset in lane: `LateralOffset`, 0 to return.
5. Lane change: `set_preferred_lane`, where the map allows.
6. Approve avoidance of a stalled in-lane vehicle: RTC ACTIVATE with the candidate uuid.
7. Crawl: velocity limit 1-2 m/s.
8. MRM comfortable stop. 9. Emergency stop (gate external emergency or MRM).

## Takeaways

- No lateral evasion of **moving** hazards in this install (dynamic avoidance off):
  cut-ins and pedestrians are handled longitudinally only, unless it is enabled at launch.
- A stalled car mid-lane blocks stock Autoware (manual approval). Supervisor approval
  through RTC, after checking the manoeuvre with the twin + world model, is a clean
  "keeps it functional" contribution for step 2.
- For localization faults the live levers are side-shift counter-offset, the BDP
  localization envelope, a velocity limit, an RTC veto of lane changes, and AEB off the gyro.
