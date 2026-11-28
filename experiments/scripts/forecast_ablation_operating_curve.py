#!/usr/bin/env python3
"""
Lead time vs harmless-fault alarm share for every forecaster in the Gate-1
ablation, over a sweep of nominal false-alarm rates (the ablation reports
only 1%). Reuses layer2_forecast_ablation.py outputs (nominal_0.npz,
faults/*.pkl) and layer2_envelope.summarize; nothing is recomputed.

A forecaster that buys lead with harmless-fault alarms shows it here: compare
configurations at matched no-departure in-alarm share, not at matched FAR.

Usage (ROS + venv, STGAT_GRAPH_FRAME=ego_v6):
  python3 experiments/scripts/forecast_ablation_operating_curve.py
Writes <ANALYSIS_ROOT>/layer2_forecast_ablation/operating_curve.{json,md}.
"""

import glob
import json
import os
import pickle
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import layer2_forecast_ablation as FA  # noqa: E402
import layer2_envelope as LE  # noqa: E402

FARS = [0.0025, 0.005, 0.01, 0.02, 0.05]


def main():
    out_dir = FA.OUT_DIR
    nom = np.load(os.path.join(out_dir, 'nominal_0.npz'))
    faults = [pickle.load(open(p, 'rb')) for p in sorted(glob.glob(os.path.join(out_dir, 'faults', '*.pkl')))]
    faults = [r for r in faults if not r.get('skipped')]
    alarms = [f'{c}|evidence' for c in FA.CONFIGS]
    LE.ALARMS = alarms
    res = {}
    L = ["# Forecaster ablation: operating curve (evidence variant)\n",
         "Per nominal FAR: departures caught / 14, median lead (s), no-departure trials' in-fault alarm share max / mean.\n",
         "| config | " + " | ".join(f"FAR {f:.2%}" for f in FARS) + " |", "|---|" + "---|" * len(FARS)]
    for a in alarms:
        cells, rr = [], []
        for far in FARS:
            thr = {x: max(float(np.quantile(nom[x], 1 - far)), 0.0) for x in alarms}
            summ = [LE.summarize(r['trial'], r['t'], r['P'], r['D'], r['fault_windows'], r['departure'], thr, 1.0) for r in faults]
            dep = [s for s in summ if s['departure'] is not None]
            nod = [s for s in summ if s['departure'] is None]
            leads = [s[a]['lead_time_s'] for s in dep if s[a]['lead_time_s'] is not None]
            ia = [s[a]['in_fault_alarm_rate'] or 0.0 for s in nod]
            d = {'far': far, 'thr': thr[a], 'caught': len(leads), 'n': len(dep),
                 'lead_median': float(np.median(leads)) if leads else None,
                 'lead_min': float(min(leads)) if leads else None,
                 'nodep_max': float(max(ia)), 'nodep_mean': float(np.mean(ia))}
            rr.append(d)
            cells.append(f"{d['caught']}/{d['n']}, {d['lead_median'] if d['lead_median'] is None else round(d['lead_median'], 1)} s, "
                         f"{d['nodep_max']:.2f} / {d['nodep_mean']:.3f}")
        res[a] = rr
        L.append(f"| {a.split('|')[0]} | " + " | ".join(cells) + " |")
    with open(os.path.join(out_dir, 'operating_curve.json'), 'w') as f:
        json.dump(res, f, indent=2)
    with open(os.path.join(out_dir, 'operating_curve.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
