#!/usr/bin/env python3
"""The paper's main results table: per fault, from detection to consequence to response.

Joins three sources, all already computed (no bag reads here):
  stock arm   framework_eval_v3 rows (offline replay on the stock-Autoware recordings; dev +
              heldout JSONs): was the fault harmful (recorded outcome, onset + 60 s: road-edge
              departure or lane exit), and did the twin predict it (prediction for "no action"
              under the best model at the decision) -> TP / FN / FP / TN
  live logs   paper_results.analyse_trial: detected, delay, side, the twin's live verdict under
              monitor (best model), action, release delay, premature releases, stops
  live rec.   live_eval rows.json: recorded outcome of the live trial, onset + 60 s (same
              definition as the stock arm), peak deviation

Per fault the questions are, in order: detected? harmful without a response (stock)? predicted
harmful? what was done? was a correction necessary (stock harmful)? did it make things better
(live harmful vs stock harmful, peak deviation)? when was it released?

  python3 experiments/scripts/paper_table.py
Writes experiments/analysis/paper_results/table.md and table.json.
"""
import glob
import json
import os
import statistics as st
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paper_results as PR  # noqa: E402

REPO = PR.REPO
FE = os.path.join(REPO, 'experiments', 'analysis', 'framework_eval')
STOCK_FILES = ['v3_eval_idp_live_hc_gr8.json', 'v3_eval_heldout_idp_live_hc_gr8.json']
LIVE_EVAL = os.path.join(REPO, 'experiments', 'analysis', 'live_eval', 'rows.json')
OUT = PR.OUT


def stock_rows():
    rows = {}
    for f in STOCK_FILES:
        p = os.path.join(FE, f)
        if os.path.exists(p):
            for r in json.load(open(p))['rows']:
                rows[r['trial']] = r
    return rows


def decision_verdict(preds):
    """The prediction the decision rests on: harmful if ANY hypothesis is consequential under
    monitor (with the release guard; 'none' when there was no hold), as in _choose / choose().
    None when the pipeline made no prediction."""
    if not preds:
        return None
    vs = []
    for p in preds.values():
        o = p.get('monitor') or p.get('none')
        if o is not None and o.get('consequential') is not None:
            vs.append(bool(o['consequential']))
    return any(vs) if vs else None


def stock_view(r):
    """Truth and twin prediction for one stock trial (None where the pipeline gave none)."""
    a = r.get('autoware_horizon') or {}
    pn = decision_verdict(r.get('predicted'))
    return dict(trial=r['trial'], harmful=a.get('consequential'), peak=a.get('peak_dev_m'),
                dep_s=a.get('departure_s'), exit_s=a.get('lane_exit_s'), detected=r.get('detect_s') is not None,
                pred_harmful=pn, offline_choice=r.get('choice'))


def med(xs, nd=2):
    xs = [x for x in xs if x is not None]
    return round(st.median(xs), nd) if xs else None


def frac(k, n):
    return f'{k}/{n}' if n else '-'


def main():
    stock = stock_rows()
    src = LIVE_EVAL if os.path.exists(LIVE_EVAL) else LIVE_EVAL.replace('rows.json', 'rows_outcome.json')
    live_eval = {r['trial']: r for r in json.load(open(src))} if os.path.exists(src) else {}
    camps = sorted(os.path.basename(p) for p in glob.glob(os.path.join(PR.DATA, 'live_*'))
                   if not os.path.basename(p).startswith('live_shadow'))
    table, trials_out = [], []
    for c in camps:
        ctrl = c[len('live_'):]
        lrows = [PR.analyse_trial(d) for d in PR.trial_dirs(c)]
        goals = {r['goal'] for r in lrows}
        sv = [stock_view(r) for k, r in stock.items() if k.split('__')[0] == ctrl and k.split('__')[1] in goals]
        known = [s for s in sv if s['harmful'] is not None]
        tp = sum(1 for s in known if s['harmful'] and s['pred_harmful'])
        fn = sum(1 for s in known if s['harmful'] and not s['pred_harmful'])
        fp = sum(1 for s in known if not s['harmful'] and s['pred_harmful'])
        tn = sum(1 for s in known if not s['harmful'] and s['pred_harmful'] is False)
        # live: one row per trial, its first detected episode (LiDAR: the single episode;
        # IMU: the first cycle) for the twin verdict, all episodes for detection / release
        eps = [e for r in lrows for e in r['episodes']]
        det = [e for e in eps if e['detected']]
        mon_harm = [decision_verdict(r['preds0']) for r in lrows if r.get('preds0') is not None]
        actions = {}
        for r in lrows:
            fin = [e.get('choice') for e in r['episodes'] if e.get('choice')]
            a = 'stop' if 'stop' in fin else (fin[-1] if fin else 'none')
            actions[a] = actions.get(a, 0) + 1
        le = [live_eval.get('__'.join(r['trial'].split(os.sep))) for r in lrows]
        le = [x for x in le if x]
        live_harm = [bool(x['outcome']['consequential']) for x in le if x['outcome'].get('consequential') is not None]
        row = dict(
            campaign=c, control=ctrl, live_n=len(lrows), stock_n=len(sv),
            stock_harmful=frac(sum(bool(s['harmful']) for s in known), len(known)),
            stock_peak_med=med([s['peak'] for s in known]),
            twin_on_stock=dict(TP=tp, FN=fn, FP=fp, TN=tn),
            detected=frac(len(det), len(eps)), delay_med=med([e.get('delay_s') for e in det]),
            live_pred_harmful=frac(sum(bool(x) for x in mon_harm), len(mon_harm)),
            actions=actions,
            live_harmful=frac(sum(live_harm), len(live_harm)) if le else 'pending',
            live_peak_med=med([x['outcome'].get('peak_dev_m') for x in le]) if le else None,
            release_med=med([e.get('release_delay_s') for e in det]),
            premature=sum(e.get('premature_n', 0) for e in det),
            held_to_end=sum(bool(e.get('held_to_end')) for e in det),
            late_alarm=sum((e.get('alarm_lag_s') or 0) > 2.0 for e in det))
        sh = [s['harmful'] for s in known]
        row['correction_necessary'] = ('yes' if sh and all(sh) else 'no' if sh and not any(sh)
                                       else f'{sum(sh)}/{len(sh)}' if sh else 'unknown (no stock outcome)')
        row['stock_trials'] = sv
        row['live_trials'] = []
        for r in lrows:
            x = live_eval.get('__'.join(r['trial'].split(os.sep))) or {}
            o = x.get('outcome') or {}
            row['live_trials'].append(dict(
                trial=r['trial'], harmful=o.get('consequential'), peak=o.get('peak_dev_m'),
                dep_s=o.get('departure_s'), exit_s=o.get('lane_exit_s'),
                pred_harmful=decision_verdict(r.get('preds0')),
                action=next((e.get('choice') for e in r['episodes'] if e.get('choice') == 'stop'),
                            next((e.get('choice') for e in reversed(r['episodes']) if e.get('choice')), None)),
                delays=[e['delay_s'] for e in r['episodes'] if e.get('delay_s') is not None],
                release=[e['release_delay_s'] for e in r['episodes'] if e.get('release_delay_s') is not None]))
        table.append(row)
        for r, x in zip(lrows, [live_eval.get('__'.join(r['trial'].split(os.sep))) for r in lrows]):
            trials_out.append(dict(trial=r['trial'], status=r['status'],
                                   outcome=(x or {}).get('outcome'), episodes=r['episodes'], twin=r['twin']))

    json.dump(dict(table=table, trials=trials_out), open(os.path.join(OUT, 'table.json'), 'w'), indent=1, default=str)
    L = ['# Detection -> consequence -> response, per fault', '',
         'Harmful = recorded road-edge departure or lane exit within onset + 60 s (stock: no response; '
         'live: with the supervisor). Twin on stock = offline v3 on the stock recording, prediction for '
         '"carry on" vs the recorded outcome. Predicted harmful = ANY hypothesis consequential under monitor '
         '(with the 0.08 m release guard), the prediction the decision rests on (first decision).', '',
         '| fault | detected (episodes) | delay s (med) | harmful, stock | twin on stock TP/FN/FP/TN | '
         'predicted harmful, live | action (trials) | correction necessary | harmful, live | peak dev m stock -> live | '
         'release s after fault end (med) | premature releases | held to end | alarm >2 s late |',
         '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in table:
        if r['campaign'] == 'live_nominal':
            continue
        t = r['twin_on_stock']
        L.append(f"| {r['control']} | {r['detected']} | {PR.fmt(r['delay_med'])} | {r['stock_harmful']} | "
                 f"{t['TP']}/{t['FN']}/{t['FP']}/{t['TN']} | {r['live_pred_harmful']} | "
                 f"{' '.join(f'{k} {v}' for k, v in sorted(r['actions'].items()))} | {r['correction_necessary']} | "
                 f"{r['live_harmful']} | {PR.fmt(r['stock_peak_med'])} -> {PR.fmt(r['live_peak_med'])} | "
                 f"{PR.fmt(r['release_med'])} | {r['premature']} | {r['held_to_end']} | {r['late_alarm']} |")
    nom = next((r for r in table if r['campaign'] == 'live_nominal'), None)
    if nom:
        L += ['', f"Nominal: {nom['live_n']} live drives, actions {nom['actions']}, harmful {nom['live_harmful']}."]
    md = '\n'.join(L) + '\n'
    open(os.path.join(OUT, 'table.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
