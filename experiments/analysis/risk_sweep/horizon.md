# Risk loop sweep: horizon

Bench: 52 hazard cases per arm (onset oracle), averaged over up to 5 phase offsets of the decision clock. Nominal: 78 fault-free drives (gt_edits). Confirmation held at ~0.5 s.

| value | edits collisions | edits near misses | edits time lost (sum s) | levers collisions | nominal episodes / h | nominal time overriding | step ms mean / p95 | CPU share of cycle |
|---|---|---|---|---|---|---|---|---|
| 1.0 | 3.0 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.4} | 0.6000000000000001 | 336.4 | 9.0 | 6.83 | 0.45 % | 12.6 / 24.8 | 0.025 |
| 2.0 | 3.0 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.4} | 1.0 | 327.4 | 9.0 | 6.54 | 0.46 % | 13.5 / 26.3 | 0.027 |
| 3.0 | 3.0 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.4} | 1.0 | 323.7 | 9.0 | 6.83 | 0.49 % | 14.3 / 27.5 | 0.029 |
| 4.0 | 3.0 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.4} | 1.0 | 74.6 | 9.2 | 5.4 | 0.38 % | 15.3 / 28.6 | 0.031 |
| 5.0 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 68.7 | 9.4 | 5.69 | 0.43 % | 16.0 / 29.6 | 0.032 |
| 6.0 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 68.7 | 9.4 | 5.69 | 0.45 % | 16.6 / 30.2 | 0.033 |
| 7.0 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 70.3 | 9.4 | 5.4 | 0.4 % | 16.0 / 28.4 | 0.032 |
| 8.0 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 82.0 | 9.4 | 5.97 | 0.47 % | 16.5 / 28.8 | 0.033 |
