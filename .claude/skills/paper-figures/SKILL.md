---
name: paper-figures
description: Make, restyle or add any paper or slide figure (results, live vs stock, twin accuracy, detection/release timing, case studies, v3 method figures) through experiments/scripts/figures.py and the one shared style experiments/lib/figstyle.py. Use before drawing any figure for the paper, the deck or an artifact, when a figure must change everywhere (colour, font, size, naming), after new trials or a changed analysis, and when adding a new figure.
---

# Paper and slide figures

Every figure comes from **one registry** (`experiments/scripts/figures.py`) and **one style**
(`experiments/lib/figstyle.py`). Never draw a figure in a one-off script, never style one locally,
never edit an image by hand. A change of colour, font or size is made once, in `figstyle.py`, and
every figure is regenerated.

## Pipeline (run in order after new data or a changed analysis)

```bash
python3 experiments/scripts/paper_results.py          # live logs -> per-episode results
python3 experiments/scripts/paper_table.py            # + stock offline v3 + live outcomes -> table.json
python3 experiments/scripts/figures.py make all --mode both
```

- `paper_table.py` reads the live outcomes from `experiments/analysis/live_eval/rows.json`
  (`live_eval.py`, needs the extraction caches; `extract_live_caches.py` makes them in parallel)
  and the stock arm from the frozen offline v3 JSONs in `experiments/analysis/framework_eval/`.
- `figures.py make` warns when trial data is newer than `table.json`.
- No ROS, no bags: figures read only `table.json` and the extraction caches.

## Commands

```bash
python3 experiments/scripts/figures.py list                       # registered figures
python3 experiments/scripts/figures.py make all                   # paper size (default)
python3 experiments/scripts/figures.py make peak_dev --mode slide
python3 experiments/scripts/figures.py make v3                    # method figures via plot_v3.py (not in 'all')
```

Output: `experiments/analysis/figures/<paper|slide>/<name>.png` (300 dpi) and `.pdf`, provenance
(inputs, git commit + dirty flag, time, note) in `experiments/analysis/figures/manifest.json`.
The paper uses the PDFs from `paper/`, the deck the PNGs from `slide/` (see the `deck` skill: its
pictures are linked to these files and refreshed in place).

## Style rules (figstyle.py)

- **One meaning per colour, everywhere:** live supervisor = blue `C['live']`, stock Autoware =
  orange `C['stock']`, twin = aqua `C['twin']` (the dataviz reference palette's first three
  slots, validated all-pairs). Harm = status critical red, and only with a text label or a marker
  shape (filled X), never colour alone. Never reuse a slot for another meaning.
- Event lines on time series only via `S.events(ax, {...})`: onset, alarm, decision, release,
  fault end, departure have fixed styles. Fault window via `S.fault_span`.
- Sizes: `single` 3.5 in, `double` 7.16 in (IEEE columns); `--mode slide` switches fonts to
  14 pt and sizes to 16:9. Title says what the figure shows, not the conclusion; caveats on the
  figure or in the `note`.
- Fault names and order come from `FAULTS` in `figures.py` (IMU then LiDAR, mild to severe).
  Every fault with live trials is plotted: never drop one (CLAUDE.md, report every campaign).
- "Harmful" is the recorded outcome within onset + 60 s (road-edge departure or lane exit), never
  goal reached or lateral RMSE (they hide harm: stock dy_all_10 reached the goal 7/7 and left the
  margin 7/7).

## Adding a figure

```python
@figure('name', 'what it shows')
def fig_name(T):                 # T: [(fault key, label, table row)] in FAULTS order
    fig, ax = S.figure('double')
    ...
    return S.save(fig, 'name', inputs=[TABLE], note='caveats')
```

Then `make name --mode both` and look at both PNGs (label collisions, legend over data, overflow)
before using it. If it needs per-trial time series (residual bands, twin rollouts), read the
extraction cache (`predict_imu_sweep.load_cache`) and the replay (`replay_core.py`), not the bags.

## Registered figures

| name | shows |
|---|---|
| `peak_dev` | peak lateral deviation per trial, stock vs live, per fault; harmful trials as filled X |
| `harm_rate` | share of trials harmful, stock -> live, per fault, with counts |
| `twin_confusion` | twin harm prediction vs recorded stock outcome (the prediction the decision rests on) |
| `delays` | detection delay after onset and release delay after the fault ended, every episode |
| `v3` | method figures from `plot_v3.py` (see the `v3-figures` skill) |

Planned (add here when built): case-study timelines (residual vs nominal band through fault on /
off with onset, alarm, decision, release; stock vs live path), twin rollouts per action vs what
happened, the yaw_top_50 failure case (10 s re-arm gap), uncertainty bands.

### Story figures (deck 2026-12-11)

- `fault_impact`: stock trials, |offset from planned path| after onset, 6 faults, harm marked.
- `time_to_harm`: stock harm times per fault vs the supervisor's alarm→correction and twin-decision medians.
- `witness`: `witness_lidar` / `witness_gyro`: heading change from NDT, gyro and steering, and the C/K/Y
  residuals with alarm bands around a fault.
- `residual_nominal`: the three alarm statistics in the 6 calibration drives vs the 6 live fault-free drives.

The stock series are cached in `experiments/analysis/figures/_cache/stock_series.json` (route projection is
slow); delete it after the stock evaluation changes.
