# Risk bench (default_cvpred): stock Autoware stand-in vs risk loop (levers / edits)

Scene oracle: cv.

156 runs on goal_007,goal_012. Consequential = collision or near miss (front gap < 0.5 m closing); disruption = time lost vs free flow, stops, peak deceleration, lateral excursion.

| kind | arm | runs | consequential | collisions | min gap p10 m | time lost median s | stops | peak decel median | max lateral median m | override share |
|---|---|---|---|---|---|---|---|---|---|---|
| crossing | edits | 24 | 0 | 0 | 0.52 | -0.9 | 0 | 2.5 | 0.01 | 0.03 |
| crossing | levers | 24 | 4 | 4 | 0.00 | -0.4 | 0 | 2.5 | 0.01 | 0.01 |
| crossing | stock | 24 | 4 | 4 | 0.00 | -0.4 | 0 | 2.5 | 0.01 | 0.00 |
| cut_in | edits | 8 | 3 | 3 | 0.00 | 1.9 | 0 | 2.5 | 0.01 | 0.08 |
| cut_in | levers | 8 | 3 | 3 | 0.00 | 2.9 | 0 | 2.5 | 0.01 | 0.03 |
| cut_in | stock | 8 | 3 | 3 | 0.00 | 3.0 | 0 | 2.5 | 0.01 | 0.00 |
| lead_brake | edits | 12 | 1 | 1 | 0.40 | 6.2 | 5 | 2.5 | 2.50 | 0.25 |
| lead_brake | levers | 12 | 2 | 2 | 0.06 | 7.2 | 12 | 2.5 | 0.00 | 0.00 |
| lead_brake | stock | 12 | 2 | 2 | 0.06 | 7.2 | 12 | 2.5 | 0.00 | 0.00 |
| stalled | edits | 8 | 0 | 0 | 0.41 | 6.5 | 0 | 2.5 | 2.00 | 0.24 |
| stalled | levers | 8 | 0 | 0 | 0.17 | 48.2 | 6 | 2.5 | 0.02 | 0.00 |
| stalled | stock | 8 | 0 | 0 | 0.17 | 48.2 | 6 | 2.5 | 0.02 | 0.00 |

## Per case

| goal | scenario | arm | tier | min gap | time lost | stops | peak decel | max lat | actions |
|---|---|---|---|---|---|---|---|---|---|
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6287283878861072 | 6.7 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.985193053761119 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.985193053761119 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6220385927540084 | 5.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.982881014914999 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.982881014914999 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.5691850110114723 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | manifested | 0.5691850110114723 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | manifested | 0.5691850110114723 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6259745726381363 | 5.5 | 1 | 2.5 | 2.5 | {'pass-2.5': 11} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.81032024544887 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.81032024544887 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.40090061358474716 | 6.7 | 1 | 2.5 | 2.29 | {'shift-3.0_cap_d2': 1, 'swerve-2.5': 7, 'pass-2.5': 3} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.6286099468301806 | 4.4 | 0 | 2.5 | 2.5 | {'pass-2.5': 8} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 3.2353704390116524 | 6.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 3.2353704390116524 | 6.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | manifested | 1.0527095173014087 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | manifested | 1.0527095173014087 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 1.0527095173014087 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | manifested | 1.0527095173014087 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.11142232366632594 | 0.3 | 0 | 2.4 | 2.59 | {'swerve-3.0_stop': 5} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.5345856029740674 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.5345856029740674 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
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
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.5837265082144616 | -0.2 | 0 | 2.5 | 1.75 | {'swerve-2.0_stop': 4} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 0.8673773663011071 | 0.8 | 0 | 2.5 | 0.23 | {'shift-0.5_cap_d2': 2} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.5469044525897067 | 1.8 | 0 | 2.5 | 0.01 | {'estop': 2} |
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
| goal_007 | stalled {'offset_m': 0.0} | edits | injected | 0.5329528585492139 | 6.6 | 0 | 2.5 | 2.51 | {'pass-2.5': 9} |
| goal_007 | stalled {'offset_m': 0.0} | levers | manifested | 5.963660573913362 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.0} | stock | manifested | 5.963660573913362 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.3} | edits | injected | 0.3335704491047509 | 6.5 | 0 | 2.5 | 2.01 | {'pass-2.0': 9} |
| goal_007 | stalled {'offset_m': 0.3} | levers | manifested | 5.970099162094483 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.3} | stock | manifested | 5.970099162094483 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.5} | edits | injected | 0.5335704491003108 | 6.5 | 0 | 2.5 | 2.01 | {'pass-2.0': 9} |
| goal_007 | stalled {'offset_m': 0.5} | levers | manifested | 5.974391554234241 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 0.5} | stock | manifested | 5.974391554234241 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_007 | stalled {'offset_m': 1.2} | edits | manifested | 0.6605170280065504 | -1.7 | 0 | 0.0 | 1.65 | {'shift-0.5': 11} |
| goal_007 | stalled {'offset_m': 1.2} | levers | manifested | 0.16124103499928505 | -1.7 | 0 | 0.0 | 1.15 | {} |
| goal_007 | stalled {'offset_m': 1.2} | stock | manifested | 0.16124103499928505 | -1.7 | 0 | 0.0 | 1.15 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6382794710988036 | 6.7 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.986431094418052 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.986431094418052 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6352644888489339 | 5.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.980703692667825 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.980703692667825 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | consequential | 0.0 | 7.3 | 1 | 2.5 | 1.72 | {'shift-3.0_cap_d2': 1, 'swerve-2.0': 6} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | manifested | 0.612459170313989 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | manifested | 0.612459170313989 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6382794710988036 | 5.1 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.981866363016028 | 7.0 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.981866363016028 | 7.0 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.40632794210596895 | 6.7 | 1 | 2.5 | 2.29 | {'shift-3.0_cap_d2': 1, 'swerve-2.5': 7, 'pass-2.5': 3} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6245823065874161 | 4.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 8} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 3.977421670547913 | 6.5 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 3.977421670547913 | 6.5 | 1 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 1.9 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | consequential | 0.0 | 1.9 | 0 | 2.5 | 0.01 | {'estop': 2} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 1.9 | 0 | 2.5 | 0.02 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 1.0496865625377119 | 1.8 | 0 | 2.5 | 0.0 | {'estop': 2} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | manifested | 1.0496865625377119 | 1.8 | 0 | 2.5 | 0.0 | {'estop': 2} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | manifested | 0.8679732718613916 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.48073883962549363 | 0.4 | 0 | 2.5 | 2.5 | {'shift-1.5': 3, 'swerve-2.0_stop': 1, 'swerve-2.5': 9, 'shift-2.5': 3} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | manifested | 2.333747179749948 | 3.9 | 0 | 2.5 | 0.0 | {'cap_d4': 2} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | injected | 4.034054842672307 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.391024381655871 | -1.7 | 0 | 0.0 | 2.0 | {'swerve-2.0': 5} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.5454719227909766 | 1.8 | 0 | 2.5 | 0.0 | {'estop': 2} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.5454719227909766 | 1.8 | 0 | 2.5 | 0.0 | {'estop': 2} |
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
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.49547573360964864 | -1.7 | 0 | 0.0 | 2.4 | {'swerve-2.5': 4} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.634279211007713 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.5410710553019866 | 1.8 | 0 | 2.5 | 0.0 | {'estop': 2} |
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
| goal_012 | stalled {'offset_m': 0.0} | edits | injected | 0.6463869695542611 | 6.5 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | stalled {'offset_m': 0.0} | levers | manifested | 5.984116952841207 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.0} | stock | manifested | 5.984116952841207 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.3} | edits | injected | 0.4463869695652226 | 6.6 | 0 | 2.5 | 2.0 | {'pass-2.0': 9} |
| goal_012 | stalled {'offset_m': 0.3} | levers | manifested | 5.984115770947543 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.3} | stock | manifested | 5.984115770947543 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.5} | edits | injected | 0.6463869695542611 | 6.6 | 0 | 2.5 | 2.0 | {'pass-2.0': 9} |
| goal_012 | stalled {'offset_m': 0.5} | levers | manifested | 5.984115770944915 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 0.5} | stock | manifested | 5.984115770944915 | 48.2 | 1 | 2.5 | 0.02 | {} |
| goal_012 | stalled {'offset_m': 1.2} | edits | manifested | 0.6699378537303322 | -1.6 | 0 | 0.0 | 1.65 | {'shift-0.5': 12} |
| goal_012 | stalled {'offset_m': 1.2} | levers | manifested | 0.16905238170705525 | -1.6 | 0 | 0.0 | 1.15 | {} |
| goal_012 | stalled {'offset_m': 1.2} | stock | manifested | 0.16905238170705525 | -1.6 | 0 | 0.0 | 1.15 | {} |
