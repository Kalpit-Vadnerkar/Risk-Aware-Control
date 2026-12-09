# Risk loop live runs: plan and runbook (2026-12-07)

**Risk-to-response in the loop.** Autoware drives. Every 0.5 s the risk supervisor predicts 8 s
ahead and, only when following Autoware is predicted unsafe (or Autoware is blocked behind a
stationary obstacle), hands Autoware's controller the least disruptive safe edit of Autoware's own
trajectory. Design and offline results: `docs/findings.md` §5 (risk loop) and the bench films in
`experiments/analysis/risk_bench/films/`.

## What runs

```
AWSIM ── sensors ──▶ Autoware ── planning_validator ──▶ /planning/trajectory_autoware
                                                              │
                         risk_supervisor ◀────────────────────┤  (plan, ego, objects, stop factors,
                         (risk_loop, 0.5 s)                    │   actor ground-truth future)
                              │ /rac/risk/trajectory + /rac/risk/command
                              ▼                               ▼
                         trajectory_relay ──▶ /planning/trajectory ──▶ MPC / PID, AEB, lane departure
hazard_director ── /rac/hazard/ground_truth, /rac/hazard/future (scripted actor + its future)
```

| Piece | File | Notes |
|---|---|---|
| Loop | `experiments/lib/risk_loop.py` | responses, deferral, commitment, proportionality, pass |
| Supervisor node | `experiments/lib/risk_supervisor.py` | `--mode shadow` (log only) / `active`; `--responses edits\|levers` |
| Relay | `experiments/lib/trajectory_relay.py` | PASS (byte-identical) / OVERRIDE / HANDBACK; brakes along its path on MRM |
| Trajectory helpers | `experiments/lib/risk_traj.py` | message build, validation, handback speed blend |
| Launch switch | `Run_Autoware_Headless.sh --traj-relay` | README Autoware Modifications 12 |
| Scene prediction | `hazard_director.py` publishes the actor's future, its manoeuvre only once started (`freeze_intent`) | other traffic: constant velocity (stand-in for a learned predictor); `scene_delay_s` emulates its latency |
| Runner | `run_experiments.py` | starts the relay for every campaign in a relay launch, and the supervisor for `risk_supervisor:` campaigns; refuses an active campaign without the relay |
| Checks | `risk_preflight.py`, `test_risk_live_ros.py` | before; the closed-loop ROS test without AWSIM |

## Order of work

0. **Offline, done** (2026-12-07):
   - `test_risk_loop.py`: 20 tests.
   - `risk_bench.py`: 156 closed-loop runs, onset scene oracle (2026-12-08). Collisions: stock 9,
     levers 9, edits 3 (cut-ins at TTC 2 s).
   - `risk_loop_offline.py`: 78 nominal drives, 6.0 override episodes per hour, mostly small shifts;
     `risk_episode_audit.py`: 2 needed, 13 pre-empted Autoware's own replanning, 4 precautionary.
   - `risk_sweep.py`: decision period, horizon and deferral margin swept.
   - `test_risk_live_ros.py`, isolated ROS domain, all passing:
     - byte-identical passthrough;
     - the edit reaches the controller through the relay;
     - the stalled car is passed (0.65 m clearance);
     - handback;
     - MRM → passthrough.
   - `risk_preflight.py`: all pass.
   - 2026-12-08: re-run after the loop fixes and the live timing fix (fixed-rate supervisor, relay
     stale guard 1.0 s): both ROS tests pass (pass + handback, 0.65 m clearance; MRM mid-pass).
1. **Pilot of the scripted actors**, stock launch: `hazard_pilot.py`, then `s2_pilot_*`
   (`docs/step2_perception_scenarios.md` §E).
2. **Control arms**, stock launch: `s2_h3_stalled_o03 s2_h3_stalled_c00 s2_h3_stalled_o12
   s2_h2_brake_d5 s2_h2_brake_d8 s2_h1_cutin s2_h4_crossing_walk s2_h4_crossing_run`, plus
   `rs_shadow_nominal` (the supervisor in shadow on fault-free drives).
3. **Relay launch, passthrough check**:
   - `./Run_Autoware_Headless.sh --traj-relay`;
   - `risk_preflight.py --ros --expect relay`;
   - one `nominal` trial: the relay passes everything through, and the trial must match a stock one.
4. **Active risk supervisor**, relay launch:
   - `rs_nominal` (false interventions);
   - the `rs_h*` campaigns;
   - the two `_levers` arms.

   Each is scored against its `s2_*` control arm with `label_hazard_trials.py`.

Budget: 8 control campaigns + 12 rs_* campaigns ≈ 20 × 6 trials = 120 trials, about 10 h of AWSIM.

## Session checklist

```bash
# Terminal 1
./Run_AWSIM.sh
# Terminal 2: stock launch for control arms / shadow; relay launch for active risk campaigns
./Run_Autoware_Headless.sh                 # or: ./Run_Autoware_Headless.sh --traj-relay
# Terminal 3
source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash
python3 experiments/scripts/risk_preflight.py --ros --expect stock      # or relay
./collect.sh s2_h3_stalled_o03 --max-trials 6                          # control arm
./collect.sh rs_h3_stalled_o03 --max-trials 6                          # active (relay launch)
python3 experiments/scripts/label_hazard_trials.py --campaign rs_h3_stalled_o03
```

- **Invalid trials:**
  - the relay wiring error (`traj_relay_wiring_error`);
  - `risk_error`;
  - no `risk_cycle`;
  - the hazard guards (actor never spawned or never tracked).
- **After a session:** the trial's `fault_log.jsonl` carries `risk_cycle` (every decision),
  `risk_override_start` / `_end`, `risk_pass_start` / `_end` and `traj_relay_mode`. The bag carries
  `/rac/risk/*`, `/planning/trajectory_autoware` and `/rac/hazard/future` (record profile `risk`).

## What is measured

- **Per scenario trial, against its control arm:** collision, minimum front gap and TTC, stops,
  time lost, peak deceleration, maximum lateral offset, AEB / MRM.
- **Fault-free:** override episodes per hour, their kind, and any near miss that justified one.
- **Per decision:** step time (must stay under the 0.5 s cycle), deferrals, rejected plans.

## Known limits going in

- **Scene prediction.** The scripted actor's future is known once its manoeuvre starts, never
  before (onset oracle); constant velocity for other traffic.
  In `rs_nominal` the constant-velocity predictor is what drives any false intervention, so report
  it as such.
- **The keep-going pass ignores Autoware's planned stops.** It is gated by the planning-factor stop
  factors (traffic light, stop line, crosswalk, intersection, ...). Check `stop_factor` in
  `risk_cycle` the first time a pass happens near a light.
- **Handback.** The relay blends speed at 1 m/s² and switches when |Δv| < 1 m/s and lateral error
  < 0.3 m, or after 5 s. Autoware's planner state after an override (stop-line state machine,
  avoidance module) is UNCONFIRMED; see `docs/autoware_trajectory_override.md`.
- **The deferral margin trades safety against false interventions:**

  `experiments/analysis/risk_sweep/margin.md` (onset oracle, current rules; the 2026-12-07 table
  used the clairvoyant oracle).

- **The bench's "stock" is a stand-in** built from the source reading. The control arms measure real
  Autoware.
