# Step 2: perception scenarios, what and how (2026-12-04)

Read-only analysis of this AWSIM build and Autoware install, done by an agent and recorded
here. (inf.) = inferred, not confirmed from source or data. Line numbers as read 2026-12-04.
Planning levers referred to below: `docs/autoware_planning_levers.md`.

## Bottom line

- **Scripted hazard actors need no Unity rebuild.** The running binary subscribes to
  `/simulation/dummy_perception_publisher/object_info` (`tier4_simulation_msgs/DummyObject`;
  subscriber `/AWSIM` in `experiments/analysis/topic_inventory/idle_2026-11-21.json:14576`).
  A ROS node can spawn a car / truck / pedestrian anywhere, move the last-spawned one frame
  by frame (MODIFY), and delete them (`Awsin-Source-code/.../RvizNPCSpawner/RVIZNPCSpawner.cs`).
- **Ground truth for other objects = our own commanded poses.** The ground-truth object
  publisher and the collision publisher are not in the built scene.
- **scenario_simulator_v2 / OpenSCENARIO: not before 2027.** Not built in this workspace,
  AWSIM calls it a prototype, and it would replace our launch and relay setup.
- **Stock Autoware keeps an object-independent backstop.** AEB reads the obstacle point
  cloud; planning reads the relayed `objects_filtered`, control reads the unrelayed
  `objects`. An object-level fault hits the planners and leaves AEB intact, so "stock ends in
  an AEB / MRM hard stop, the supervisor degrades gently" is the natural comparison.
- **Strongest "stock only stops" case:** a car stopped near the lane centre is
  "ambiguous"; stock Autoware builds an avoidance path and waits for operator approval
  (policy `manual`), so the ego stays blocked. A supervisor that approves only when the
  predicted consequence is safe shows "keeps the vehicle functional" directly.

## A. AWSIM NPC control

| Mechanism | Can do | Interface | In our binary? |
|---|---|---|---|
| RVIZNPCSpawner | spawn car (random of 3 models), truck (label 3), pedestrian (label 7); vehicles drive straight at the message speed, pedestrians walk 30 s and back; MODIFY teleports the **last-spawned** NPC; label 0 deletes all; every NPC despawns after 30 s | `/simulation/dummy_perception_publisher/object_info` | **yes** |
| Random traffic | lane following, lights, gaps, yields; **no lane changes** | density via `targetVehicleCount` (needs the rebuild) | yes |
| Ros2EntityController | several actors by ID, no auto-despawn | `awsim/entity_controller/{spawn,update_pose,despawn}` | sample scene only → rebuild |
| Ground-truth objects / on_collision | GT object list ≤ 200 m; collision events | – | **no** → rebuild |
| scenario_simulator_v2 | full scenario control over ZMQ | – | connector in binary, ss2 not built |

**Puppet pattern:** spawn at speed 0, send MODIFY at ≥ 30 Hz (moves ≥ 0.1 m apply). Any
trajectory is possible; the mesh gives real LiDAR returns, so the actor goes through
CenterPoint, clustering and tracking like any object. Limits: one movable actor (plus static
ones spawned before it); 30 s despawn censors blocked time; no UNKNOWN class (label 0 =
delete all); random car model; spawn ray-cast from a fixed height may fail on raised ground
(inf.); poses in MGRS map coordinates (use `MGRSProjector`). Random NPCs yield to the ego,
puppets do not, which is why puppets make real hazards.

**The rebuild** (fold into the planned `targetVehicleCount` rebuild, Unity 2022.3.62f1):
`PerceptionResult.prefab` on the ego (GT for all objects), `OnCollisionRos2Publisher`,
`Ros2EntityController` in `Shinjuku.unity`. Not needed for scenarios 1-4.

## Wiring and stock reactions

- Perception: LiDAR only; CenterPoint + Euclidean clustering merged → lanelet filter →
  `detection/objects` → `multi_object_tracker` → `map_based_prediction` → `objects`
  (lane-change detection: 1.0 m lateral, 5 s). Detection-by-tracker off.
- Recorded already: both detector outputs, tracking, objects, objects_filtered, AEB
  markers / metrics. **Not recorded:** obstacle point cloud, occupancy grid, merged
  `detection/objects`.

| Module | Trigger / limit | Input |
|---|---|---|
| obstacle_stop | 5 m before an in-trajectory object, 10 m for opposing | objects_filtered |
| obstacle_cruise | cut-in = outside object ≥ 1.5 m/s whose **top-1 predicted path** overlaps ≥ 0.2 s; min cruise decel −2.0 | objects_filtered + predicted paths |
| run_out | pedestrian / bicycle / motorcycle; ignores stopped or already-on-path | objects_filtered |
| road_user_stop | VRUs near the trajectory, −2.5 | objects_filtered |
| static_obstacle_avoidance | parked if ≥ 1.0 m off centre; else ambiguous → after 3 s, `manual` | objects_filtered |
| not launched | occlusion_spot, dynamic_obstacle_avoidance | – |
| limits | max 11.11 m/s; decel −1.0 normal, −2.5 hard | – |
| AEB | point cloud on IMU and MPC paths; in the MRM tree | obstacle point cloud |

## B1. Traffic hazards, correct perception

Common: puppet via a new `hazard_director.py`; GT = commanded poses republished on e.g.
`/rac/hazard/ground_truth` and recorded; triggers on route arc length (reuse
`onset_gates.py`, `route_arcs.json`). Consequences: collision (GT footprints overlap), min
distance, min TTC, PET, peak decel / hard brakes (> 3 m/s²), AEB / MRM, blocked time, time to
goal, lane departure.

| # | Scenario | Staging | Stock (expected; pilot) | Keep-functional response |
|---|---|---|---|---|
| H1 | cut-in: gap 5-20 m × TTC 1-4 s × lateral 0.5-1.5 m/s | puppet in adjacent lane, lateral move over 2-3 s; needs 2-lane straights | early cruise reaction only if prediction flags the lane change; else obstacle_stop → AEB | open the gap early (velocity limit) when observed drift raises P(overlap) |
| H2 | lead hard brake −3 to −8 m/s² | puppet ahead in lane, 15-25 m gap | cruise (5 m margin, −2.0) → stop −2.5 → AEB | pre-emptive gap; gentle stop instead of AEB |
| H3 | stalled vehicle seen late (after a turn / behind a truck) | v = 0 puppet 15-40 m past a junction, offset 0 / 0.5 / 1.2 m (straddles the 1.0 m threshold); spawn ≤ 10 s before arrival | late stop, maybe AEB; offset ≥ 1 m → auto avoidance; centred → **waits for approval, blocked** | slow before blind exits; **approve avoidance via RTC** only when the candidate is predicted safe |
| H4 | pedestrian from behind an occluder | truck spawned first, then a label-7 walker | run_out / road_user_stop / stop / AEB; no occlusion slow-down | speed cap near occluders |
| H5 | oncoming intrusion | puppet drifting across the centre line | stop, AEB | mostly slow / stop; stress row |
| H6 | red-light runner | puppet on the crossing lanelet, TTC sweep | intersection module + AEB (inf.) | slow before the junction; needs the red-light safe set |

## B2. Perception faults (like step 1)

Target the fault at the hazard actor (nearest track within ~3 m of its GT), with a harmless
arm (object off the ego corridor / clear road) and a dangerous arm (object in the path).

| Fault | Injection (new code) | Stock effect | Supervisor response |
|---|---|---|---|
| missed detection / dropout | `object_fault_injector.py` (grown from `object_relay.py`) removes the object from `objects_filtered`; optional tracker-input relay; raw: existing LiDAR sector / range faults | planners blind; AEB still sees points → late hard stop | insert a conservative obstacle from unexplained points |
| late detection / latency | hold back until d < d₀, or delay the list 100-1000 ms | later, harder braking | speed cap ∝ estimated latency |
| class flip | rewrite `classification` | wrong module applies (inf.) | class-agnostic footprint check |
| position / velocity bias | edit pose / twist, shift predicted paths | ignored actor; short gap → rear-end | point-cluster velocity cross-check; widen corridor |
| ghost object | add a synthetic object | phantom braking, AEB silent | suppress without point / occupancy support |
| prediction fault | rewrite `predicted_paths` | kills cruise's early cut-in reaction, run_out | own prediction residual |
| tracker ID switch | swap / regenerate `object_id` | resets histories (inf.) | history-preserving association |

A fault after the relay does not reach control (AEB, collision_detector): realistic for a
planning-input software fault, and AEB is the stock baseline. Raw-LiDAR faults hit
everything including localization (common mode with step 1).

## C. Runtime detection without ground truth

| Kind | Signal | Detects | Data |
|---|---|---|---|
| reference | point support per object; unexplained points in the corridor | ghost, miss, position bias | obstacle point cloud (add; can be regenerated from nominal `lidar_raw`) |
| reference | occupancy grid vs object footprints | ghost, miss, occlusion extent | add to recording |
| consistency | CenterPoint vs clustering | class flip, single-detector miss, size | recorded |
| consistency | tracker vs detection innovation (NIS analogue) | bias, ID switch, latency | add `detection/objects` |
| consistency | object velocity vs cluster displacement | velocity bias | point cloud |
| behavioural | prediction residual: predicted path vs the track seconds later | prediction faults, real cut-ins early | recorded |
| behavioural | ST-GAT ego residual; forecast with tracked vs point-derived objects | effect of a perception discrepancy on behaviour | existing |
| plausibility | class vs size / speed / acceleration; tracks vanishing with points remaining | class flip, dropout | recorded |

Consequence = P(object-overlap violation) under an evidence-weighted set of object
hypotheses (real supported object / inserted point-derived obstacle / suppressed ghost).
Nominal traffic is sparse (0.59 tracked objects per window), so calibrate on fault-free
hazard runs.

## D. Ranking and build order

| Rank | Scenario (+ fault arm) | Effort | Risk | Trials | Why |
|---|---|---|---|---|---|
| 1 | H3 stalled vehicle + missed / late detection | 3-4 d | 30 s despawn; spawn failures | ~70 | best "stock only stops" story; RTC approval is a clean least-disruptive response |
| 2 | H1 cut-in sweep + prediction fault | 4-5 d | needs 2-lane straights; natural lateral profile | ~100 | dose-response money plot |
| 3 | H2 lead hard brake + velocity bias / latency | 2-3 d | low | 60-90 | simplest dose-response |
| 4 | ghost object | 2 d | consequence = availability only | ~40 | anomaly ≠ consequence; keep-driving response |
| 5 | H4 jaywalker | 4-6 d | walker scripting | ~60 | extension |
| 6-7 | H6, H5 | 5+ d | intersection behaviour unread | – | later |

Infrastructure, in order:
1. **Pilot (~0.5 d, Kalpit):** `ros2 topic pub --once /simulation/dummy_perception_publisher/object_info tier4_simulation_msgs/msg/DummyObject` (label-1 car, v = 0, 30 m ahead); confirm it appears in `centerpoint/objects` and `tracking/objects`, MODIFY moves it, time the despawn, check labels 3 and 7, and watch obstacle_stop and avoidance cooperate_status for a centred stalled car.
2. `experiments/lib/hazard_director.py` (~4-5 d): spawn / move / delete in route and lanelet coordinates, causal triggers, GT publish + log, runner integration, `scenario:` block in campaigns.yaml, "hazard never spawned" = invalid trial.
3. Scenario-spot generator (~2 d): post-turn exits, 2-lane straights, crossings per goal; visual check.
4. Consequence labeller (~3 d): extend `metrics.py`; three-tier labels.
5. `object_fault_injector.py` (~3-4 d) with a self-check against silent no-ops.
6. Recording profile `perception` (~0.5 d): obstacle point cloud, occupancy grid, `detection/objects`, `/planning/cooperate_status/*`, hazard GT, DummyObject topic.
7. Offline residuals + nominal calibration (~5 d), leave-one-trial-out.
8. Closed-loop actuators (~3-5 d): velocity limit, RTC approval, object insertion / suppression.

Roughly 3-4 weeks for the infrastructure and the first scenario, then about a week per
further scenario. Fits after the step-1 validation gates and the IV / DSN 2028 target.
