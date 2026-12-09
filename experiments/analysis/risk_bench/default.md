# Risk bench (default): stock Autoware stand-in vs risk loop (levers / edits)

Scene oracle: onset.

156 runs on goal_007,goal_012. Consequential = collision or near miss (front gap < 0.5 m closing); disruption = time lost vs free flow, stops, peak deceleration, lateral excursion.

| kind | arm | runs | consequential | collisions | min gap p10 m | time lost median s | stops | peak decel median | max lateral median m | override share |
|---|---|---|---|---|---|---|---|---|---|---|
| crossing | edits | 24 | 0 | 0 | 0.48 | -0.9 | 0 | 2.5 | 0.01 | 0.02 |
| crossing | levers | 24 | 4 | 4 | 0.00 | -0.4 | 0 | 2.5 | 0.01 | 0.00 |
| crossing | stock | 24 | 4 | 4 | 0.00 | -0.4 | 0 | 2.5 | 0.01 | 0.00 |
| cut_in | edits | 8 | 3 | 3 | 0.00 | 1.8 | 0 | 2.5 | 0.01 | 0.19 |
| cut_in | levers | 8 | 3 | 3 | 0.00 | 3.0 | 0 | 2.5 | 0.01 | 0.04 |
| cut_in | stock | 8 | 3 | 3 | 0.00 | 3.0 | 0 | 2.5 | 0.01 | 0.00 |
| lead_brake | edits | 12 | 0 | 0 | 0.36 | 5.0 | 1 | 2.5 | 2.50 | 0.29 |
| lead_brake | levers | 12 | 4 | 3 | 0.00 | 7.2 | 12 | 2.5 | 0.00 | 0.05 |
| lead_brake | stock | 12 | 2 | 2 | 0.06 | 7.2 | 12 | 2.5 | 0.00 | 0.00 |
| stalled | edits | 8 | 0 | 0 | 0.35 | 6.4 | 0 | 2.5 | 2.00 | 0.16 |
| stalled | levers | 8 | 0 | 0 | 0.17 | 48.2 | 6 | 2.5 | 0.02 | 0.00 |
| stalled | stock | 8 | 0 | 0 | 0.17 | 48.2 | 6 | 2.5 | 0.02 | 0.00 |

## Per case

| goal | scenario | arm | tier | min gap | time lost | stops | peak decel | max lat | actions |
|---|---|---|---|---|---|---|---|---|---|
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6277535191602202 | 7.0 | 0 | 2.5 | 2.5 | {'pass-2.5': 22} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.985193053761119 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.985193053761119 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.618866145516696 | 5.8 | 0 | 2.5 | 2.5 | {'pass-2.5': 21} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.982881014914999 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.982881014914999 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.4659860346741782 | 0.5 | 0 | 2.5 | 2.76 | {'shift-3.0_cap_d2': 18} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | consequential | 0.16424654813366923 | 7.4 | 1 | 2.5 | 0.0 | {'estop': 7, 'cap_d2': 3} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | manifested | 0.5691850110114723 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6249539783735184 | 5.6 | 1 | 2.5 | 2.5 | {'pass-2.5': 26} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.81032024544887 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.81032024544887 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.34130288165391853 | 0.4 | 0 | 2.5 | 2.6 | {'shift-3.0_cap_d2': 17} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | consequential | 0.0 | 7.1 | 1 | 2.5 | 0.0 | {'estop': 7, 'cap_d2': 3} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.6263090626338375 | 4.7 | 0 | 2.5 | 2.5 | {'estop': 9, 'pass-2.5': 19} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | manifested | 2.674443154802255 | 6.4 | 1 | 2.5 | 0.0 | {'estop': 9} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 3.2353704390116524 | 6.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 3.3 | 0 | 2.5 | 3.0 | {'swerve-3.0_stop': 8, 'swerve-3.0': 46} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | consequential | 0.0 | 4.4 | 0 | 2.5 | 0.01 | {'estop': 12} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.21912116630456477 | 0.4 | 0 | 2.4 | 2.79 | {'swerve-3.0_stop': 13} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.6116607260049565 | 1.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.6116607260049565 | 1.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | stock | manifested | 1.6116607260049565 | 1.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.338766360408359 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | levers | injected | 2.338766360408359 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | stock | injected | 2.338766360408359 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.5029915187187006 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | levers | manifested | 1.5029915187187006 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | stock | manifested | 1.5029915187187006 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.338011140168614 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | levers | injected | 2.338011140168614 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | stock | injected | 2.338011140168614 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.3402842991006345 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | levers | injected | 2.3402842991006345 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | stock | injected | 2.3402842991006345 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.46807713710177457 | 0.4 | 0 | 2.5 | 1.5 | {'swerve-1.5_stop': 12} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.6423425643194485 | 1.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.6423425643194485 | 1.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | stock | manifested | 1.6423425643194485 | 1.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.3430263636508735 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | levers | injected | 2.3430263636508735 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | stock | injected | 2.3430263636508735 | 1.7 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.5374171022732654 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | levers | manifested | 1.5374171022732654 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | stock | manifested | 1.5374171022732654 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.330966626343412 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | levers | injected | 2.330966626343412 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | stock | injected | 2.330966626343412 | -0.9 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.331739869588446 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | levers | injected | 2.331739869588446 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | stock | injected | 2.331739869588446 | -1.3 | 0 | 2.5 | 0.01 | {} |
| goal_007 | stalled {'offset_m': 0.0} | edits | injected | 0.5329528585492139 | 6.4 | 0 | 2.5 | 2.51 | {'pass-2.5': 21} |
| goal_007 | stalled {'offset_m': 0.0} | levers | manifested | 5.963660573913362 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.0} | stock | manifested | 5.963660573913362 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.3} | edits | injected | 0.3335704491047509 | 6.4 | 0 | 2.5 | 2.01 | {'pass-2.0': 21} |
| goal_007 | stalled {'offset_m': 0.3} | levers | manifested | 5.970099162094483 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.3} | stock | manifested | 5.970099162094483 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.5} | edits | injected | 0.5335704491003108 | 6.4 | 0 | 2.5 | 2.01 | {'pass-2.0': 21} |
| goal_007 | stalled {'offset_m': 0.5} | levers | manifested | 5.974391554234241 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.5} | stock | manifested | 5.974391554234241 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 1.2} | edits | manifested | 0.3676844649293344 | -1.7 | 0 | 0.0 | 1.2 | {'shift-0.5': 7} |
| goal_007 | stalled {'offset_m': 1.2} | levers | manifested | 0.16124103499928505 | -1.7 | 0 | 0.0 | 1.15 | {} |
| goal_007 | stalled {'offset_m': 1.2} | stock | manifested | 0.16124103499928505 | -1.7 | 0 | 0.0 | 1.15 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6382794711059465 | 7.0 | 0 | 2.5 | 2.5 | {'pass-2.5': 22} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.986431094418052 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.986431094418052 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6353118300072044 | 5.8 | 0 | 2.5 | 2.5 | {'pass-2.5': 21} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.980703692667825 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.980703692667825 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.4518033035729084 | -0.4 | 0 | 2.5 | 2.77 | {'shift-3.0': 15} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | consequential | 0.0 | 7.4 | 1 | 2.5 | 0.0 | {'estop': 7, 'cap_d2': 3} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | manifested | 0.612459170313989 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6382794710988036 | 5.2 | 0 | 2.5 | 2.5 | {'pass-2.5': 23} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.981866363016028 | 7.0 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.981866363016028 | 7.0 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.3522455865477549 | -0.2 | 0 | 2.5 | 2.63 | {'shift-3.0': 15} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | consequential | 0.0 | 7.1 | 1 | 2.5 | 0.0 | {'estop': 7, 'cap_d2': 3} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.42968900389982334 | 0.5 | 0 | 2.5 | 2.66 | {'shift-3.0': 17} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 3.977421670547913 | 6.5 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 3.977421670547913 | 6.5 | 1 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 2.0 | 0 | 2.5 | 0.02 | {'estop': 7} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | consequential | 0.0 | 2.0 | 0 | 2.5 | 0.02 | {'estop': 7} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 1.9 | 0 | 2.5 | 0.02 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.8679732718613916 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | manifested | 0.8679732718613916 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | manifested | 0.8679732718613916 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 1.3 | 0 | 2.5 | 3.0 | {'swerve-3.0_stop': 6, 'swerve-3.0': 40} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | consequential | 0.0 | 4.4 | 0 | 2.5 | 0.0 | {'estop': 12} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.35255913744641415 | -0.3 | 0 | 2.5 | 3.0 | {'shift-3.0_cap_d2': 29} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | injected | 4.034054842672307 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | injected | 4.034054842672307 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.391024381655871 | -1.7 | 0 | 0.0 | 2.0 | {'swerve-2.0': 11} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.6284686605823722 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.6284686605823722 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | stock | manifested | 1.6284686605823722 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.3383613478675738 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | levers | injected | 2.3383613478675738 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | stock | injected | 2.3383613478675738 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.529338928847952 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | levers | manifested | 1.529338928847952 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | stock | manifested | 1.529338928847952 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.338102972582755 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | levers | injected | 2.338102972582755 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | stock | injected | 2.338102972582755 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.3352883989415245 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | levers | injected | 2.3352883989415245 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | stock | injected | 2.3352883989415245 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.49547573360964864 | -1.7 | 0 | 0.0 | 2.4 | {'swerve-2.5': 10} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.634279211007713 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.634279211007713 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | stock | manifested | 1.634279211007713 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | edits | injected | 2.3481791448360867 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | levers | injected | 2.3481791448360867 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 4.0} | stock | injected | 2.3481791448360867 | 1.7 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | edits | manifested | 1.5206479836160842 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | levers | manifested | 1.5206479836160842 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 2.0} | stock | manifested | 1.5206479836160842 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | edits | injected | 2.346546892520933 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | levers | injected | 2.346546892520933 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 3.0} | stock | injected | 2.346546892520933 | -0.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | edits | injected | 2.3477692357028284 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | levers | injected | 2.3477692357028284 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 3.0, 'tta_trigger_s': 4.0} | stock | injected | 2.3477692357028284 | -1.3 | 0 | 2.5 | 0.0 | {} |
| goal_012 | stalled {'offset_m': 0.0} | edits | injected | 0.6463869695542611 | 6.4 | 0 | 2.5 | 2.5 | {'pass-2.5': 21} |
| goal_012 | stalled {'offset_m': 0.0} | levers | manifested | 5.984116952841207 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.0} | stock | manifested | 5.984116952841207 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.3} | edits | injected | 0.4463869695652226 | 6.4 | 0 | 2.5 | 2.0 | {'pass-2.0': 21} |
| goal_012 | stalled {'offset_m': 0.3} | levers | manifested | 5.984115770947543 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.3} | stock | manifested | 5.984115770947543 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.5} | edits | injected | 0.6463869695685737 | 6.6 | 0 | 2.5 | 2.0 | {'pass-2.0': 21} |
| goal_012 | stalled {'offset_m': 0.5} | levers | manifested | 5.984115770944915 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.5} | stock | manifested | 5.984115770944915 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 1.2} | edits | manifested | 0.363991687067898 | -1.6 | 0 | 0.0 | 1.19 | {'shift-0.5': 7} |
| goal_012 | stalled {'offset_m': 1.2} | levers | manifested | 0.16905238170705525 | -1.6 | 0 | 0.0 | 1.15 | {} |
| goal_012 | stalled {'offset_m': 1.2} | stock | manifested | 0.16905238170705525 | -1.6 | 0 | 0.0 | 1.15 | {} |
