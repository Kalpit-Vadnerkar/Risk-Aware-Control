# H4 feasibility: object-overlap safe set (development / feasibility only)

Written 2026-11-28 for `docs/preregistration_forecaster.md` H4 ("first look:
feasibility on existing nominal data, development only"). Nothing here is
evidence for or against H4. Numbers come from
`experiments/scripts/object_safe_set_feasibility.py` → `h4_summary.json`,
`nominal_object_P.npz` (7209 nominal windows, stride 5, the forecast
ablation's windows and random numbers; 2a bundles only).

## 1. How the object part of P works today

- **Source.** `objects_set` / `objects_mask` in every frame of a sequence come
  from `/perception/object_recognition/tracking/objects` (Autoware
  TrackedObjects, LiDAR-only perception). The 8 nearest objects within ±50 m
  are kept. Each has a relative position, a speed magnitude and a 4-way class.
  There is no heading, no velocity vector and no track ID
  (`sequence_builder.py`).
- **Others' futures.** `layer2_consequence_estimation.window_objects`
  extrapolates them at **constant velocity**. The direction comes from a
  nearest-neighbour match to the frame 0.5 s earlier, or from the lanelet
  direction if there is no match. The speed is the observed one.
- **They are not from ST-GAT.** ST-GAT has no output head for other agents
  (`st_gat/model/model.py`: "No output head for objects_set/objects_mask").
  Objects are input context only, so ST-GAT has nothing to compare with CV.
- **Violation.** `score()` builds disc footprints per class
  (`margin.object_clearance_v2`). A counterfactual is an object violation if
  its ego footprint overlaps any object footprint at any of the 30 steps.
  P = share of the 200 counterfactuals with a road or object violation. In
  2b, objects are moved by the mean pose correction.
- Reproduction: P recomputed here matches the ablation's nominal variant
  exactly (max |dP| = 0) for stgat/h, cv/h, cv/kin and plan/h.

## 2. What is recorded (labels that exist)

| Item | Present? | Notes |
|---|---|---|
| Perceived objects in the 30 *future* frames of every window | yes (sequence pkl) | the "recorded truth" used here; it is the tracker's view, not ground truth |
| AWSIM NPC ground truth | **no** | the only `/awsim/ground_truth/*` topic is the ego kinematic state |
| Track IDs / headings | in the bags only | TrackedObjects carry a UUID and a pose; the sequences drop both |
| Autoware's own forecast of others | **yes, in the bags** | `/perception/object_recognition/objects` (PredictedObjects from map_based_prediction, with `predicted_paths`); 405 messages in a ~1528-frame nominal trial, so a lower or irregular rate; not extracted |
| Traffic density | low | 0.59 tracked objects per window on average; ≥ 1 object in 46% of windows, within 20 m in 25%, a moving one in 27% |

## 3. Measured (nominal, 7209 windows)

- **CV object-forecast error** against the replayed future objects (nearest
  same-class object, 10 m gate). At +1.5 s: median 0.91 m, p90 4.0 m (3401
  matched). At +3 s: median 1.59 m, p90 6.1 m (2587 of 4241 matched).
- **Realized "overlap" label** (real ego future vs replayed objects, disc
  footprints): 32 windows in 6 trials (4 goals); 122 windows with clearance
  < 0.5 m. These are collision-free nominal drives. 28 of the 32 windows are
  at 2.7–6.7 m/s, with clearance down to −1.7 m. So the label measures
  footprint conservatism or perception artefacts, not real conflicts.
- **Object-only P vs that label** (rows: ego forecaster; CV = others at
  constant velocity as today; replay = others' recorded futures):

| ego / others | mean P_obj | Brier (overlap) | Brier (near < 0.5 m) | P_obj in top-1% combined-P windows | P_obj > 0.5: n / realized |
|---|---|---|---|---|---|
| stgat/h, CV | 0.0052 | 0.0067 | 0.0113 | 0.43 | 37 / 8 |
| stgat/h, replay | 0.0040 | 0.0006 | 0.0014 | 0.11 | 26 / 26 |
| cv/h, CV | 0.0050 | 0.0067 | 0.0111 | 0.43 | 36 / 8 |
| cv/h, replay | 0.0036 | 0.0006 | 0.0013 | 0.10 | 26 / 26 |
| cv/kin, CV | 0.0051 | 0.0067 | 0.0111 | 0.45 | 36 / 8 |
| cv/kin, replay | 0.0033 | 0.0009 | 0.0016 | 0.11 | 22 / 22 |
| plan/h, CV | 0.0067 | 0.0077 | 0.0113 | 0.59 | 44 / 7 |
| plan/h, replay | 0.0056 | 0.0012 | 0.0017 | 0.20 | 37 / 29 |

- With CV extrapolation of others, 54% of the P_obj > 0.5 windows (stgat/h)
  are at ego speed < 0.5 m/s (queued or stopped). Only 8 of 37 match a
  realized overlap. Replaying the true object futures cuts the top-1% mean
  P_obj from 0.43 to 0.11.

## 4. Interpretation (not measured)

- On nominal data the object-conflict half of the tail comes mostly from **CV
  extrapolation of the other agents**, not from the ego forecaster. The four
  ego forecasters give nearly the same object Brier (0.0067–0.0077 with CV
  others). The gap between CV others and replayed others (0.0067 → 0.0006)
  is the most any better other-agent forecaster could recover on this data.
  That is an upper bound, and an optimistic one: the replay shares its
  object futures with the label, so it is partly circular (only the ego
  spread is left).
- H4's contrast as written ("a forecaster that models interaction vs CV for
  the other agents") **cannot be run with the current model**. ST-GAT
  forecasts only the ego. A comparator that exists without training is
  Autoware's map_based_prediction (`predicted_paths`, already in every bag).
- The label is not usable as recorded. Overlaps on collision-free nominal
  drives mean either the disc footprints are too conservative or the tracked
  objects include artefacts. Either way, a calibration score against it
  measures footprint geometry, not prediction quality.

## 5. What would be needed (smallest path first)

1. **Label.** Validate the footprint model against the 32 "overlap"
   windows: plot them, then check the disc sizes and false tracks. Prefer
   AWSIM NPC ground truth: a ground-truth topic for the NPCs would need an
   AWSIM-side publisher, i.e. a Unity rebuild, the same blocker as
   `targetVehicleCount`.
2. **Others' futures, cheap.** Extract TrackedObjects with UUID, pose and
   twist, plus PredictedObjects `predicted_paths`, from the existing bags, at
   bag-reading cost only (no AWSIM). That gives three comparators for others:
   CV (today), map_based_prediction (lane-following, Autoware's own), and the
   UUID-associated replay as an oracle.
3. **A learned interaction forecaster for others** (the H4 hypothesis
   proper). It needs an ST-GAT head over agent nodes, or a separate model,
   plus training data with object tracks. That means re-extraction and
   training: GPU hours and a schema change, which invalidates checkpoints
   (CLAUDE.md gotcha).
4. **Traffic.** With 0.59 objects per window and conflicts only in queues,
   nominal data has few interaction situations. A denser NPC config needs
   the AWSIM rebuild (CLAUDE.md, `targetVehicleCount`).
5. Fault data. Under IMU faults the objects are moved by the same pose
   correction, so object P inherits the 2b result. A fault-side H4 test needs
   step 1 first.

Bottom line: a nominal calibration comparison of "others = CV vs
others = Autoware prediction vs replay" is feasible from existing bags
(step 2, CPU only). The pre-registered H4 contrast (interaction-aware
learned forecaster) is not feasible without new model work, and no
comparison is meaningful until the overlap label is validated (step 1).
