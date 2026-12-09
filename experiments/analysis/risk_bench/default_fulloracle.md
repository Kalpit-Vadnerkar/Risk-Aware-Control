# Risk bench (default_fulloracle): stock Autoware stand-in vs risk loop (levers / edits)

Scene oracle: full.

156 runs on goal_007,goal_012. Consequential = collision or near miss (front gap < 0.5 m closing); disruption = time lost vs free flow, stops, peak deceleration, lateral excursion.

| kind | arm | runs | consequential | collisions | min gap p10 m | time lost median s | stops | peak decel median | max lateral median m | override share |
|---|---|---|---|---|---|---|---|---|---|---|
| crossing | edits | 24 | 0 | 0 | 0.74 | -0.9 | 1 | 2.5 | 0.01 | 0.07 |
| crossing | levers | 24 | 0 | 0 | 1.41 | 0.4 | 4 | 2.5 | 0.01 | 0.06 |
| crossing | stock | 24 | 4 | 4 | 0.00 | -0.4 | 0 | 2.5 | 0.01 | 0.00 |
| cut_in | edits | 8 | 0 | 0 | 0.70 | 2.0 | 0 | 2.5 | 0.02 | 0.19 |
| cut_in | levers | 8 | 0 | 0 | 0.98 | 3.0 | 0 | 2.5 | 0.01 | 0.19 |
| cut_in | stock | 8 | 3 | 3 | 0.00 | 3.0 | 0 | 2.5 | 0.01 | 0.00 |
| lead_brake | edits | 12 | 0 | 0 | 0.38 | 0.9 | 0 | 2.5 | 2.50 | 0.32 |
| lead_brake | levers | 12 | 0 | 0 | 4.54 | 7.7 | 12 | 2.5 | 0.00 | 0.24 |
| lead_brake | stock | 12 | 2 | 2 | 0.06 | 7.2 | 12 | 2.5 | 0.00 | 0.00 |
| stalled | edits | 8 | 0 | 0 | 0.41 | 6.5 | 0 | 2.5 | 2.00 | 0.24 |
| stalled | levers | 8 | 0 | 0 | 0.17 | 48.2 | 6 | 2.5 | 0.02 | 0.00 |
| stalled | stock | 8 | 0 | 0 | 0.17 | 48.2 | 6 | 2.5 | 0.02 | 0.00 |

## Per case

| goal | scenario | arm | tier | min gap | time lost | stops | peak decel | max lat | actions |
|---|---|---|---|---|---|---|---|---|---|
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6313490120215794 | 1.2 | 0 | 2.5 | 2.5 | {'shift-2.5': 9} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.985193053761119 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.985193053761119 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6220385927540084 | 5.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.982588614333131 | 7.8 | 1 | 2.5 | 0.0 | {'stop': 10} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.982881014914999 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.4109920970325104 | 0.5 | 0 | 2.5 | 2.5 | {'shift-2.5_cap_d2': 8} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.980468883725229 | 8.0 | 1 | 2.5 | 0.0 | {'stop': 10} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | manifested | 0.5691850110114723 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.38069413325345436 | 4.3 | 0 | 2.5 | 2.5 | {'shift-2.5': 2, 'pass-2.5': 7} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.9814668282114125 | 7.0 | 1 | 2.5 | 0.0 | {'stop': 11} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.81032024544887 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.5670115415405313 | 0.6 | 0 | 2.5 | 2.5 | {'shift-2.5_cap_d2': 8} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 4.351326993488304 | 7.5 | 1 | 2.5 | 0.0 | {'estop': 5} |
| goal_007 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | manifested | 0.6256070635192327 | 4.3 | 0 | 2.5 | 2.5 | {'estop': 3, 'pass-2.5': 7} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.980338136172828 | 6.7 | 1 | 2.5 | 0.0 | {'stop': 11} |
| goal_007 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 3.2353704390116524 | 6.4 | 1 | 2.5 | 0.0 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | injected | 1.8922655236971124 | 1.9 | 0 | 2.5 | 0.02 | {'cap_d2': 4} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | injected | 1.8922655236971124 | 1.9 | 0 | 2.5 | 0.02 | {'cap_d2': 4} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | injected | 1.8922655236971124 | 1.9 | 0 | 2.5 | 0.02 | {'cap_d2': 4} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | injected | 1.8922655236971124 | 1.9 | 0 | 2.5 | 0.02 | {'cap_d2': 4} |
| goal_007 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | manifested | 1.0927056741059675 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | injected | 1.5477098536941267 | 5.1 | 0 | 2.5 | 0.01 | {'stop': 10} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | injected | 1.5477098536941267 | 5.1 | 0 | 2.5 | 0.01 | {'stop': 10} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.01 | {} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | injected | 1.7955729876604378 | 3.8 | 0 | 2.5 | 0.0 | {'stop': 8} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | injected | 1.7955729876604378 | 3.8 | 0 | 2.5 | 0.0 | {'stop': 8} |
| goal_007 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | injected | 4.031286988482381 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 2.3395837970352136 | 9.0 | 1 | 2.4 | 0.01 | {'stop': 2, 'estop': 10} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | injected | 2.3395837970352136 | 9.0 | 1 | 2.4 | 0.01 | {'stop': 2, 'estop': 10} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.3913905035153642 | 3.1 | 0 | 2.5 | 0.01 | {'cap_d2': 4, 'cap_d4': 2} |
| goal_007 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.3913905035153642 | 3.1 | 0 | 2.5 | 0.01 | {'cap_d2': 4, 'cap_d4': 2} |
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
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.39107123218203305 | 1.8 | 0 | 1.25 | 2.0 | {'shift-1.0_cap_d2': 6, 'shift-1.5_cap_d2': 2, 'shift-2.0_cap_d2': 5} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | injected | 2.3416012537658046 | 9.0 | 1 | 2.4 | 0.01 | {'stop': 2, 'estop': 10} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.01 | {} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.749420021092814 | 3.1 | 0 | 2.5 | 0.37 | {'cap_d2': 4, 'shift-0.5_cap_d2': 2} |
| goal_007 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.420843286661027 | 3.1 | 0 | 2.5 | 0.01 | {'cap_d2': 4, 'cap_d4': 2} |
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
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6469533862292829 | 1.2 | 0 | 2.5 | 2.5 | {'shift-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.986431094418052 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.986431094418052 | 8.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.6352644888489339 | 5.6 | 0 | 2.5 | 2.5 | {'pass-2.5': 9} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.98080291498263 | 7.8 | 1 | 2.5 | 0.0 | {'stop': 10} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 3.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.980703692667825 | 7.8 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.4144848339756913 | -0.2 | 0 | 2.5 | 2.5 | {'shift-2.5': 7} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.969682354336344 | 8.0 | 1 | 2.5 | 0.0 | {'stop': 10} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | manifested | 0.612459170313989 | 7.4 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.5351116807470669 | -0.1 | 0 | 2.5 | 2.5 | {'shift-2.5': 8} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.981510788587827 | 7.0 | 1 | 2.5 | 0.0 | {'stop': 11} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 6.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 5.981866363016028 | 7.0 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.570971295409861 | -0.4 | 0 | 2.5 | 2.5 | {'shift-2.5': 7} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 4.38567237484374 | 7.6 | 1 | 2.5 | 0.0 | {'estop': 5} |
| goal_012 | lead_brake {'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | consequential | 0.0 | 6.9 | 1 | 2.5 | 0.0 | {} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | edits | injected | 0.3785553410168731 | -0.1 | 0 | 2.5 | 2.44 | {'shift-2.5': 7} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | levers | injected | 5.973212640326088 | 6.7 | 1 | 2.5 | 0.03 | {'stop': 11} |
| goal_012 | lead_brake {'gap_m': 25, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8} | stock | injected | 3.977421670547913 | 6.5 | 1 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | injected | 1.0485511112028492 | 2.1 | 0 | 2.5 | 0.02 | {'cap_d4': 7} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | injected | 1.0485511112028492 | 2.1 | 0 | 2.5 | 0.02 | {'cap_d4': 7} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 1.9 | 0 | 2.5 | 0.02 | {} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.8290714673215867 | 1.8 | 0 | 2.5 | 0.0 | {'cap_d4': 4} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | manifested | 0.8290714673215867 | 1.8 | 0 | 2.5 | 0.0 | {'cap_d4': 4} |
| goal_012 | cut_in {'gap_m': 20, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | manifested | 0.8679732718613916 | 1.8 | 0 | 2.5 | 0.01 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | edits | injected | 2.244881523376426 | 6.1 | 0 | 2.5 | 0.86 | {'shift-2.5_cap_d2': 3, 'cap_d4': 12} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | levers | injected | 2.2460696222929433 | 6.9 | 0 | 1.0 | 0.0 | {'stop': 19} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0} | stock | consequential | 0.0 | 4.2 | 0 | 2.5 | 0.0 | {} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | edits | manifested | 0.40271282889659676 | -1.2 | 0 | 0.0 | 3.0 | {'shift-3.0': 8} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | levers | injected | 1.7901414846895827 | 3.8 | 0 | 2.5 | 0.0 | {'stop': 8} |
| goal_012 | cut_in {'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 3.5} | stock | injected | 4.034054842672307 | 4.0 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | injected | 0.458192040746108 | -1.7 | 0 | 0.0 | 2.0 | {'shift-2.0': 10} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | injected | 2.3372909055905415 | 9.0 | 1 | 2.4 | 0.0 | {'stop': 2, 'estop': 10} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.402582916554435 | 3.1 | 0 | 2.5 | 0.0 | {'cap_d2': 4, 'cap_d4': 2} |
| goal_012 | crossing {'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.402582916554435 | 3.1 | 0 | 2.5 | 0.0 | {'cap_d2': 4, 'cap_d4': 2} |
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
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | edits | manifested | 0.401230987010672 | -1.7 | 0 | 0.0 | 2.0 | {'shift-2.0': 10} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | levers | injected | 2.3412985578308563 | 9.0 | 1 | 2.4 | 0.0 | {'stop': 2, 'estop': 10} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0} | stock | consequential | 0.0 | 0.1 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | edits | manifested | 1.634279211007713 | 1.9 | 0 | 2.5 | 0.0 | {} |
| goal_012 | crossing {'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 3.0} | levers | manifested | 1.406922265194205 | 3.1 | 0 | 2.5 | 0.0 | {'cap_d2': 4, 'cap_d4': 2} |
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
