# Risk loop on nominal drives (offline, fault-free)

78 trials, cycle 0.5 s, horizon 8.0 s, gap_min 0.3 m, override after 2 unsafe cycles. Every override here is a false intervention unless the drive really had a near miss.

| config | hours | follow unsafe (cycles) | actionable | override episodes | per hour | time overriding | responses (cycles) | trigger hypotheses | median episode s |
|---|---|---|---|---|---|---|---|---|---|
| gt_edits | 3.52 | 264 (1.0 %) | 125 | 20 | 5.7 | 0.4 % | {'shift-2.5': 31, 'shift-1.0': 14, 'shift-0.5': 12, 'shift+2.5': 9, 'shift+1.0': 8, 'shift+0.5': 7} | {'gt': 264} | 2.0 |

## "Follow Autoware" ego prediction vs the real ego

| ahead | n | along-track error p50 / p90 / max abs (m) | cross-track p50 / p90 / max abs (m) | moving (v > 2) along p90 |
|---|---|---|---|---|
| 2 s | 25023 | 0.61 / 1.39 / 6.5 | 0.02 / 0.11 / 0.4 | 1.42 |
| 4 s | 24715 | 1.50 / 4.65 / 22.9 | 0.02 / 0.14 / 4.0 | 4.70 |
| 8 s | 24099 | 2.90 / 13.42 / 62.6 | 0.03 / 0.28 / 14.2 | 13.82 |
