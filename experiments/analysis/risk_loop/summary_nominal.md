# Risk loop on nominal drives (offline, fault-free)

78 trials, cycle 0.5 s, horizon 8.0 s, gap_min 0.3 m, override after 2 unsafe cycles. Every override here is a false intervention unless the drive really had a near miss.

| config | hours | follow unsafe (cycles) | actionable | override episodes | per hour | time overriding | responses (cycles) | trigger hypotheses | median episode s |
|---|---|---|---|---|---|---|---|---|---|
| gt_edits | 3.52 | 263 (1.0 %) | 126 | 21 | 6.0 | 0.5 % | {'shift-2.5': 30, 'shift-1.0': 14, 'cap_d2': 12, 'shift-0.5': 12, 'shift+0.5': 11, 'shift+1.0': 9} | {'gt': 263} | 2.5 |
| gt_levers | 3.52 | 262 (1.0 %) | 59 | 12 | 3.4 | 0.2 % | {'cap_d2': 29, 'estop': 14, 'stop': 11, 'cap_d4': 6} | {'gt': 262} | 1.75 |

## "Follow Autoware" ego prediction vs the real ego

| ahead | n | along-track error p50 / p90 / max abs (m) | cross-track p50 / p90 / max abs (m) | moving (v > 2) along p90 |
|---|---|---|---|---|
| 2 s | 25023 | 0.61 / 1.39 / 6.5 | 0.02 / 0.11 / 0.4 | 1.42 |
| 4 s | 24715 | 1.50 / 4.65 / 22.9 | 0.02 / 0.14 / 4.0 | 4.70 |
| 8 s | 24099 | 2.90 / 13.42 / 62.6 | 0.03 / 0.28 / 14.2 | 13.82 |
