# Risk loop on nominal drives (offline, fault-free)

78 trials, cycle 0.5 s, horizon 8.0 s, gap_min 0.3 m, override after 2 unsafe cycles. Every override here is a false intervention unless the drive really had a near miss.

| config | hours | follow unsafe (cycles) | actionable | override episodes | per hour | time overriding | responses (cycles) | trigger hypotheses | median episode s |
|---|---|---|---|---|---|---|---|---|---|
| gt_levers | 3.52 | 263 (1.0 %) | 46 | 9 | 2.6 | 0.2 % | {'estop': 13, 'cap_d2': 9, 'follow': 8, 'stop': 8, 'cap_d4': 1} | {'gt': 263} | 1.5 |
| gt_edits | 3.52 | 263 (1.0 %) | 49 | 10 | 2.8 | 0.2 % | {'follow': 8, 'shift-1.0': 7, 'estop': 7, 'shift-2.5': 7, 'cap_d2': 3, 'swerve+1.0': 3} | {'gt': 263} | 2.0 |
| gt_cv_edits | 3.52 | 456 (1.8 %) | 93 | 13 | 3.7 | 0.2 % | {'follow': 11, 'swerve-3.0': 8, 'shift-1.0': 7, 'shift-2.5': 7, 'shift-0.5': 6, 'stop': 4} | {'gt': 234, 'cv': 222} | 2.0 |

## "Follow Autoware" ego prediction vs the real ego

| ahead | n | along-track error p50 / p90 / max abs (m) | cross-track p50 / p90 / max abs (m) | moving (v > 2) along p90 |
|---|---|---|---|---|
| 2 s | 25023 | 0.61 / 1.39 / 6.5 | 0.02 / 0.11 / 0.4 | 1.42 |
| 4 s | 24715 | 1.50 / 4.65 / 22.9 | 0.02 / 0.14 / 4.0 | 4.70 |
| 8 s | 24099 | 2.90 / 13.42 / 62.6 | 0.03 / 0.28 / 14.2 | 13.82 |
