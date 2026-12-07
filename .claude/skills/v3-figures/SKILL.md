---
name: v3-figures
description: Regenerate the framework v3 figures (witness-channel signatures, fitted vs true sensor error, futures, twin predictions per action, decision timeline) for the lecture and the paper with experiments/scripts/plot_v3.py. Use whenever a v3 figure is needed, after any change to the error models, the vehicle model constants, the twin, or the decision rule, and before updating the lecture or paper figures.
---

# Framework v3 figures

All v3 figures come from one tool, `experiments/scripts/plot_v3.py`. It imports the same
functions the evaluator and the live supervisor use (`framework_eval_v3`, `explain_v3s`,
`twin_v3`), so a figure always shows what the current code does. Never redraw a v3 figure by
hand or from numbers copied out of a report.

## Commands

Run from the repo root. No ROS is needed: it reads only the extraction cache, never the bags.

```bash
python3 experiments/scripts/plot_v3.py all --hold-correct          # every figure, default trials
python3 experiments/scripts/plot_v3.py signatures                  # error models only (no trial)
python3 experiments/scripts/plot_v3.py fit --trials imu_bias_008__goal_007__t1,lidar_extr_dy_all_10__goal_007__t2
python3 experiments/scripts/plot_v3.py twin --trials lidar_extr_dy_all_10__goal_007__t2 --hold-correct
python3 experiments/scripts/plot_v3.py timeline --live-info
```

- `--trials`: comma-separated cache-key prefixes; the first matching trial is used.
- `--plant`: twin plant, default `identified_planned` (the method's twin).
- `--hold-correct`: the NDT hold-out corrects instead of dropping. This is the method's default since 2026-12-07, so pass it for current figures.
- `--live-info`: twin predictions from the live speed profile instead of the recording.
- `--out`: output directory, default `experiments/analysis/figures_v3/`.

Each figure is written as PNG (200 dpi) and PDF.

| figure | file | shows | revision note |
|---|---|---|---|
| signatures | `signatures` | C, K, Y after each sensor error starts, error models only, in units of fault-free σ | 3 |
| fit | `fit_vs_true` | best model's error (solid), extrapolated (dashed) vs the true error, per fault trial | 4 |
| futures | `futures_<campaign>` | best model up to the decision, its four futures, other plausible models | 9 |
| twin | `twin_<campaign>` | lateral offset and road-edge margin, every hypothesis × monitor / correct / stop | 9 |
| timeline | `timeline_<campaign>` | C, K, Y with onset, alarm, side + hold-out, settled, action | 9 |

Default trials: `FIT_TRIALS` (gyro bias / scale / stuck, NDT heading step, NDT lateral step, NDT heading
ramp) and `DECISION_TRIALS` (gyro bias, NDT lateral step) at the top of the script.

## Rules

- After changing the vehicle model constants (`experiments/configs/twin_plant_v3.json`), the error
  models (`explain_v3.py`) or the decision rule, regenerate **all** figures before the lecture or
  paper is updated.
- Be careful with interpretation:
  - **True error.** The true error of a LiDAR fault is the NDT pose error against ground truth, not
    the injected mounting offset.
  - **Gyro futures are rates.** "hold" means the heading error stops growing (rate 0).
  - **Twin colours.** In the twin figure, red marks a consequential prediction (lane exit beyond
    `LANE_EXIT_M`, or road edge crossed).
- **Lecture.** It ("Sensor Error Models, Step by Step") references the PNGs as published
  supporting files (`fig/<name>.png`, passed in the Artifact publish's `files` map). Republish
  them after regenerating; never edit an image by hand.
- **Paper.** It uses the PDFs.
- **CPU.** The twin figure runs about 20 rollouts per trial (~20 s). Do not run it alongside a live
  AWSIM session.
