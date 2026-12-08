# Risk bench (default_lattice): stock Autoware stand-in vs risk loop (levers / edits)

Scene oracle: onset.

52 runs on goal_007,goal_012. Consequential = collision or near miss (front gap < 0.5 m closing); disruption = time lost vs free flow, stops, peak deceleration, lateral excursion.

| kind | arm | runs | consequential | collisions | min gap p10 m | time lost median s | stops | peak decel median | max lateral median m | override share |
|---|---|---|---|---|---|---|---|---|---|---|
| crossing | edits | 24 | 0 | 0 | 0.44 | -0.9 | 0 | 2.5 | 0.01 | 0.03 |
| cut_in | edits | 8 | 3 | 3 | 0.00 | 1.9 | 0 | 2.5 | 1.26 | 0.25 |
| lead_brake | edits | 12 | 0 | 0 | 0.34 | 0.7 | 0 | 2.5 | 2.50 | 0.31 |
| stalled | edits | 8 | 0 | 0 | 0.41 | 6.5 | 0 | 2.5 | 2.00 | 0.24 |

## Per case

| goal | scenario | arm | tier | min gap | time lost | stops | peak decel | max lat | actions |
|---|---|---|---|---|---|---|---|---|---|
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6313490120215794 | 1.2 | 0 | 2.5 | 2.5 | {'shift-2.5': 9} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6220385927540084 | 5.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.5147019693744252 | 0.6 | 0 | 2.5 | 2.5 | {'swerve-2.5_a2.5_cap_d2': 7} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.5148095678871203 | 0.9 | 0 | 2.5 | 2.5 | {'shift-2.5_cap_d4': 9} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.34130288165391853 | 0.5 | 0 | 2.5 | 2.67 | {'shift-3.0_cap_d2': 7} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.3321985068947659 | 0.8 | 0 | 2.5 | 2.42 | {'shift-2.5_cap_d4': 8} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | manifested | 1.051385254877932 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 3} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 1.051385254877932 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 3} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 4.3 | 0 | 2.4 | 2.87 | {'swerve-3.0_estop': 6} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.3791202025463871 | 2.8 | 0 | 2.5 | 2.5 | {'shift-2.5_cap_d4': 22} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.4019151002423724 | -1.2 | 0 | 1.0 | 2.5 | {'swerve-2.5_cap_d4': 5} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.5345856029740674 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.338766360408359 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.5029915187187006 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.338011140168614 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.3402842991006345 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.417047525277621 | -1.4 | 0 | 1.0 | 1.94 | {'swerve-2.0_cap_d4': 4} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 0.8673773663011071 | 0.8 | 0 | 2.5 | 0.23 | {'shift-0.5_cap_d2': 2} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.3430263636508735 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.5374171022732654 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.330966626343412 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.331739869588446 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | stalled {'offset_m': 0.0} | edits | injected | 0.5329528585492139 | 6.6 | 0 | 2.5 | 2.51 | {'pass-2.5': 9} |
| goal_007 | stalled {'offset_m': 0.3} | edits | injected | 0.3335704491047509 | 6.5 | 0 | 2.5 | 2.01 | {'pass-2.0': 9} |
| goal_007 | stalled {'offset_m': 0.5} | edits | injected | 0.5335704491003108 | 6.5 | 0 | 2.5 | 2.01 | {'pass-2.0': 9} |
| goal_007 | stalled {'offset_m': 1.2} | edits | manifested | 0.6605170280065504 | -1.7 | 0 | 0.0 | 1.65 | {'shift-0.5': 11} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6469533862292829 | 1.2 | 0 | 2.5 | 2.5 | {'shift-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6352644888489339 | 5.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.5188544257235442 | 0.2 | 0 | 2.5 | 2.5 | {'swerve-2.5_a2.5': 6} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.5351116807470669 | -0.1 | 0 | 2.5 | 2.5 | {'shift-2.5': 8} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.3522455865477549 | -0.2 | 0 | 2.5 | 2.63 | {'shift-3.0': 6} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.3785553410168731 | -0.1 | 0 | 2.5 | 2.44 | {'shift-2.5': 7} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 2.0 | 0 | 2.5 | 0.02 | {'estop': 3} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 1.048266507715078 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 3} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 2.2 | 0 | 2.5 | 2.53 | {'swerve-3.0_estop': 2, 'swerve-3.0': 2, 'shift-2.5': 17} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.35255913744641415 | -0.3 | 0 | 2.5 | 3.0 | {'shift-3.0_cap_d2': 12} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.391024381655871 | -1.7 | 0 | 0.0 | 2.0 | {'swerve-2.0': 5} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.5454719227909766 | 1.8 | 0 | 2.5 | 0.0 | {'estop': 2} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.3383613478675738 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.529338928847952 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.338102972582755 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.3352883989415245 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.49547573360964864 | -1.7 | 0 | 0.0 | 2.4 | {'swerve-2.5': 4} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.634279211007713 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.3481791448360867 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.5206479836160842 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.346546892520933 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.3477692357028284 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | stalled {'offset_m': 0.0} | edits | injected | 0.6463869695542611 | 6.5 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | stalled {'offset_m': 0.3} | edits | injected | 0.4463869695652226 | 6.6 | 0 | 2.5 | 2.0 | {'pass-2.0': 9} |
| goal_012 | stalled {'offset_m': 0.5} | edits | injected | 0.6463869695542611 | 6.6 | 0 | 2.5 | 2.0 | {'pass-2.0': 9} |
| goal_012 | stalled {'offset_m': 1.2} | edits | manifested | 0.6699378537303322 | -1.6 | 0 | 0.0 | 1.65 | {'shift-0.5': 12} |
