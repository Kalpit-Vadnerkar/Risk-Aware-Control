# Risk loop sweep: cycle

Bench: 52 hazard cases per arm (onset oracle). Nominal: 78 fault-free drives (gt_edits). Confirmation held at ~0.5 s.

| value | edits collisions | edits near misses | edits time lost (sum s) | levers collisions | nominal episodes / h | nominal time overriding | step ms mean / p95 | CPU share of cycle |
|---|---|---|---|---|---|---|---|---|
| 0.1 | 1 {'stalled': 0, 'lead_brake': 0, 'cut_in': 1, 'crossing': 0} | 2 | 85.1 | 5 | 6.83 | 0.47 % | 17.3 / 30.8 | 0.173 |
| 0.2 | 3 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 0} | 0 | 86.1 | 10 | 5.69 | 0.44 % | 17.0 / 30.0 | 0.085 |
| 0.3 | 3 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 0} | 0 | 82.0 | 10 | 5.69 | 0.43 % | 17.0 / 29.9 | 0.057 |
| 0.4 | 4 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 1} | 0 | 74.9 | 9 | 7.39 | 0.47 % | 16.9 / 29.7 | 0.042 |
| 0.5 | 3 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 0} | 0 | 80.7 | 9 | 5.97 | 0.47 % | 17.1 / 30.1 | 0.034 |
| 0.6 | 5 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 2} | 1 | 78.6 | 9 | 5.4 | 0.41 % | 17.0 / 29.7 | 0.028 |
| 0.8 | 5 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 2} | 1 | 91.1 | 9 | 5.68 | 0.49 % | 16.8 / 29.6 | 0.021 |
| 1.0 | 3 {'stalled': 0, 'lead_brake': 0, 'cut_in': 3, 'crossing': 0} | 0 | 69.5 | 9 | 5.11 | 0.51 % | 16.8 / 29.2 | 0.017 |
