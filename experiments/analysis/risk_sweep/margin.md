# Risk loop sweep: margin

Bench: 52 hazard cases per arm (onset oracle), averaged over up to 5 phase offsets of the decision clock. Nominal: 78 fault-free drives (gt_edits). Confirmation held at ~0.5 s.

| value | edits collisions | edits near misses | edits time lost (sum s) | levers collisions | nominal episodes / h | nominal time overriding | step ms mean / p95 | CPU share of cycle |
|---|---|---|---|---|---|---|---|---|
| 0.0 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 0.7999999999999998 | 90.1 | 9.4 | 2.56 | 0.18 % | 16.1 / 28.3 | 0.032 |
| 0.25 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 82.0 | 9.4 | 5.97 | 0.47 % | 16.1 / 28.2 | 0.032 |
| 0.5 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 74.2 | 9.4 | 7.68 | 0.64 % | 16.1 / 28.2 | 0.032 |
