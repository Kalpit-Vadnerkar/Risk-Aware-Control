# Risk loop sweep: cycle

Bench: 52 hazard cases per arm (onset oracle), averaged over up to 5 phase offsets of the decision clock. Nominal: 78 fault-free drives (gt_edits). Confirmation held at ~0.5 s.

| value | edits collisions | edits near misses | edits time lost (sum s) | levers collisions | nominal episodes / h | nominal time overriding | step ms mean / p95 | CPU share of cycle |
|---|---|---|---|---|---|---|---|---|
| 0.1 | 1.0 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 1.0, 'crossing': 0.0} | 2.0 | 85.1 | 5.0 | 6.83 | 0.47 % | 16.5 / 29.0 | 0.165 |
| 0.2 | 2.33 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.33, 'crossing': 0.0} | 0.6699999999999999 | 87.8 | 10.0 | 5.69 | 0.44 % | 17.2 / 30.5 | 0.086 |
| 0.3 | 2.67 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.33, 'crossing': 0.33} | 0.6600000000000001 | 87.0 | 9.67 | 5.69 | 0.43 % | 17.8 / 31.4 | 0.059 |
| 0.4 | 3.25 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.5, 'crossing': 0.75} | 0.5 | 78.4 | 9.5 | 7.39 | 0.47 % | 17.7 / 31.3 | 0.044 |
| 0.5 | 3.2 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.6} | 1.0 | 82.0 | 9.4 | 5.97 | 0.47 % | 17.7 / 31.2 | 0.035 |
| 0.6 | 3.6 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 1.0} | 1.4 | 82.5 | 9.2 | 5.4 | 0.41 % | 17.8 / 31.3 | 0.03 |
| 0.8 | 3.4 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 2.6, 'crossing': 0.8} | 1.1999999999999997 | 85.4 | 9.2 | 5.68 | 0.49 % | 17.7 / 31.4 | 0.022 |
| 1.0 | 4.6 {'stalled': 0.0, 'lead_brake': 0.0, 'cut_in': 3.0, 'crossing': 1.6} | 0.6000000000000005 | 92.3 | 9.2 | 5.11 | 0.51 % | 17.7 / 31.0 | 0.018 |
