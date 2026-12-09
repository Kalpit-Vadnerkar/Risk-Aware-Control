# Replacing Autoware's planned trajectory from a supervisor (2026-12-07)

Read-only source investigation (an agent, this session) of what it takes for an external node to
replace Autoware's trajectory outright, and the pitfalls. Paths: `AW` = `autoware/src`,
`AL` = `AW/launcher/autoware_launch`, `CFG` = `AL/autoware_launch/config`,
`AU` = `AW/universe/autoware_universe`. Not yet tested live. Levers without a patch:
`docs/autoware_planning_levers.md`.

## Bottom line

- **One launch line, no rebuild.** The launch files are symlinked into `install/`.
  - The planning_validator writes `/planning/trajectory`
    (`AL/tier4_universe_launch/tier4_planning_launch/launch/planning.launch.xml:84`).
  - Point it at `$(env RAC_PLANNING_TRAJ_TOPIC /planning/trajectory)` and have a relay own
    `/planning/trajectory`.
  - Every downstream consumer then follows our trajectory: MPC/PID, the MPC predicted path that
    AEB checks, the lane-departure checker, the control validator, and the operation-mode manager.
- **Arm A:** nothing trajectory-related is in the MRM gate, so the swap itself cannot cause an
  MRM. **Arm B:** the planning diagnostics, including the trajectory rate and the lane departure
  (curbstone), are restored, and those can.
- **Three things need design work:**
  1. Velocity-smoother memory at handback.
  2. Silent staleness: the controller keeps the last message forever.
  3. The MRM comfortable stop acts through the velocity limit on Autoware's trajectory only, so
     the relay must yield to any MRM.
- **AWSIM needs no change.** It only reads `/control/command/control_cmd`.

## Pipeline and consumers (rule_based planner)

**Chain:**
1. The scenario selector outputs `/planning/scenario_planning/scenario_selector/trajectory`.
2. The velocity smoother reads it and outputs `/planning/scenario_planning/velocity_smoother/trajectory`.
   It takes the external limit from `/planning/scenario_planning/max_velocity`.
3. planning_validator writes `/planning/trajectory`.
4. controller_node_exe (MPC + PID; `tier4_control_launch/launch/control.launch.xml:164`) writes
   `/control/trajectory_follower/control_cmd`.
5. vehicle_cmd_gate (`use_control_command_gate=false`) publishes `/control/command/control_cmd`,
   which AWSIM reads.

**Other consumers of `/planning/trajectory`:**

| Consumer | Effect if the trajectory comes from us |
|---|---|
| operation_mode_transition_manager | checks only during mode transitions (3 s stamp timeout) |
| lane_departure_checker | curbstone check only; its ERROR is not in Arm A's gate, but is in Arm B's |
| control_validator | max deviation 1.0 m; in no diagnostic graph |
| AEB | follows the MPC prediction of our path; its diagnostic **is** in Arm A's gate |
| evaluators | metrics only |
| trajectory topic rate monitor | not in Arm A's gate |

**Why replace the validator's output, not the controller's input:** if only the controller input
were remapped, AEB, the lane-departure checker and the validators would check a different path
from the one being driven.

## Message and controller requirements

- **Trajectory content:**
  - ≥ 3 points (MPC) / ≥ 2 (PID), every field finite including wheel angles. Otherwise the
    message is silently ignored (`mpc_lateral_controller.cpp:391-399`, `pid_longitudinal_controller.cpp:249-262`).
  - `time_from_start` is not used: MPC rebuilds time from arc length and `vx`.
  - The pose orientation must match the path tangent (nearest search 3 m / 60°).
  - Spacing is free (MPC resamples to 0.1 m and takes curvature over a 1.5 m chord). Use
    0.5–1 m.
  - Cover ≥ 5.5 s ahead: the MPC horizon is 50 × 0.1 s plus 0.24 s input delay.
  - Include about 5 m behind the ego.
- **PID:** fill `acceleration_mps2` (`a = v·dv/ds`). It is the feedforward at the point 0.1 s
  ahead; with 0 you get feedback only (kp 1, ki 0.1), which lags.
- **Stops:**
  - `stop_dist` runs to the first zero-velocity point anywhere in the array. Never put v ≈ 0
    behind the ego, and never end a moving plan near it.
  - Below 0.49 m: smooth stop, then STOPPED.
  - Departure needs `stop_dist` > 0.5 m and converged steering.
  - Keep the plan's end point fixed while stopped: MPC `isTrajectoryShapeChanged` blocks departure
    otherwise.
- **Header and rate:** `frame_id: map`, sim-time stamps, monotonic. Republish at ≥ 10 Hz. The
  controller keeps the last message forever (`Latest` polling); staleness after 0.9 s only raises
  a diagnostic.
- **Validator** (applies only if injecting upstream of it):
  - Default handling: publish anyway.
  - `trajectory_shift`: if the ego is > 0.5 m off **and** the path jumped > 0.5 m laterally, it
    publishes the last valid trajectory with a soft stop (−1 m/s²).
  - Latency limit 1.0 s.
- **Gate filters** (always): steering rate 1 rad/s, lateral acceleration 5, lateral jerk 7,
  longitudinal jerk 5; emergency −2.4.

## Alternatives without the patch

| Lever | Can express | Cannot | Dynamics |
|---|---|---|---|
| Velocity limit (`max_velocity_candidates`, per sender; hardest wins; `clear_velocity_limit`) | speed cap | path shape, stopping at a point | ~100 ms plus the jerk-limited ramp: −1 m/s², ±1 m/s³ normal; with `use_constraints` down to −2.5. 11 → 5 m/s takes ~6–8 s / 50 m |
| RTC (`/planning/cooperate_commands/<module>`, `/planning/enable_auto_mode/<module>`) | approve or veto Autoware's own avoidance / lane-change candidates | any other path; dynamic avoidance is off | 1–3 s for the manoeuvre to start |
| Side shift (`…/behavior_path_planner/input/lateral_offset`) | in-lane offset ≈ ±0.35 m | large offsets, timing | over several metres; ≥ 1 s between requests |
| Gate external / REMOTE mode | full actuation (we become the 30 Hz controller) | AEB checks Autoware's path, not ours; **no handback to AUTONOMOUS while moving** (`enable_engage_on_driving: false`) | — |
| Built-in external trajectory input | — | wired only for the diffusion planner | — |

## Handover

- **Velocity smoother.** It starts from its *own previous output*. It replans from the ego only
  if `|v_ego − v_prev| > 5.53 m/s`. After the supervisor slows the car, Autoware's trajectory
  still holds the old speed, so the PID would accelerate hard. **Blend at handback:**
  `v = min(v_aw, v_ego + a_max·t)`.
- **Validator soft stop.** It triggers when the ego is off Autoware's path and that path just
  jumped. Check `/planning/planning_validator/validation_status` before passing through.
- **Planner state:**
  - path_optimizer replans after > 5 m of ego motion or a 2 m shape change.
  - `enable_outside_drivable_area_stop` puts a stop into Autoware's trajectory if we left the
    drivable area.
  - The stop-line state machine may re-insert a stop for a line passed under override
    (UNCONFIRMED).
  - Lane-change and avoidance modules may re-trigger (UNCONFIRMED).
- **MPC/PID** are one instance across both sources, so their state carries over. The jump comes
  from the reference. Hand back only when lateral error < 0.3 m and heading error < 0.1 rad, or
  splice onto Autoware's path over 2–3 s.
- **MRM:** the relay must watch `/system/fail_safe/mrm_state` and pass through on any MRM. The
  gate's emergency stop always wins.
- **Mode:** changing the trajectory source does not change the operation mode. Autoware stays
  AUTONOMOUS/DRIVING.

## Recommended patch

1. **Launch line:** `planning.launch.xml:84` →
   `value="$(env RAC_PLANNING_TRAJ_TOPIC /planning/trajectory)"`.
   `Run_Autoware_Headless.sh --traj-relay` exports `/planning/trajectory_autoware`.
2. **Relay `experiments/lib/trajectory_relay.py`:**
   - **PASS:** forward Autoware's serialized bytes unchanged.
   - **OVERRIDE:**
     - Republish the latest supervisor plan every 0.1 s.
     - If the plan is stale (> 1.0 s, two supervisor cycles; 0.5 s fired on every late cycle), fall back to a stop on that same plan.
     - Validate before publishing: finite; ≥ 5.5 s and ≥ 30 m ahead; points behind the ego; no
       v ≈ 0 behind the ego; yaw consistent; curvature and lateral-acceleration bounds;
       acceleration filled.
   - **HANDBACK:** splice with the speed ramp; switch when lateral error < 0.3 m, heading error
     < 0.1 rad, |Δv| < 1 m/s and the validator is valid; time out after 5 s.
   - **Any MRM:** in OVERRIDE, brake along the override path at 2.5 m/s² (held 1 s); PASS / HANDBACK unchanged (2026-12-08; stepping aside mid-pass steered back into the obstacle).
   - **Logging:** every mode change to `fault_log.jsonl`. A watchdog checks the relay is running.
3. **Tests against a silent no-op:**
   1. Exactly one publisher on `/planning/trajectory`, with the expected subscribers.
   2. Byte-identical passthrough, added latency < 5 ms.
   3. A +1 m offset plan moves the driven path ≥ 0.8 m.
   4. A 5 m/s plan brings the ego to 5 ± 0.3 m/s.
   5. Handback from an 11 → 6 m/s gap with acceleration ≤ 1.5 m/s².
   6. Killing the relay is caught.
   7. MRM during override → stop along the override path, no collision.
   8. Invalid plans are rejected and logged.

## Ranked

| Option | Effort | Expressiveness | Risk |
|---|---|---|---|
| Levers only | lowest | speed plus Autoware's own manoeuvres | low, but slow |
| **Trajectory relay patch** | moderate (one line + ~300-line relay + tests) | full path and speed, tracked by stock MPC/PID, AEB on our path | medium (handback, staleness, MRM yield) |
| Gate external control | moderate to high | full actuation | highest (AEB on the wrong path, no handback while moving) |
