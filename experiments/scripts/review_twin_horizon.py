#!/usr/bin/env python3
"""Review check (2026-12-04): when does the twin's 60 s rollout actually decide its verdict?

From the saved v2 results (v2_eval.json, v2_eval_heldout.json), no new simulation:
  1 for every twin rollout that ends consequential, the violation time after the decision
  2 the v2 choice re-derived with every rollout truncated at a horizon H after the decision
    (a violation after H counts as safe), and whether the chosen response then still prevents
    the consequence (judged on the full 60 s counterfactual).
"""
import json, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
FE = os.path.join(REPO, 'experiments', 'analysis', 'framework_eval')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'fault_model_review')


def ft(o):
    if not o:
        return None
    xs = [x for x in (o.get('departure_s'), o.get('lane_exit_s')) if x is not None]
    return min(xs) if xs else None


def cons_h(o, dec, H):
    t = ft(o)
    return o is not None and o.get('consequential') and t is not None and t - dec <= H


def rechoose(r, H):
    preds = r['predicted']
    dec = r['decision_s']
    hold = r.get('hold')
    if r.get('early_stop'):
        return 'stop'
    mk = 'monitor' if hold else 'none'
    if all(not cons_h(p[mk], dec, H) for p in preds.values()):
        return 'monitor'
    sides = {'ndt' if m.startswith('ndt') else 'gyro' for m in preds}
    if len(sides) == 1 and 'ndt_lost' not in preds and \
            all(p.get('correct') is not None and not cons_h(p['correct'], dec, H) for p in preds.values()):
        return 'correct'
    return 'stop'


def main():
    rows = []
    for fn, split in (('v2_eval.json', 'dev'), ('v2_eval_heldout.json', 'heldout')):
        for r in json.load(open(os.path.join(FE, fn)))['rows']:
            r['_split'] = split
            rows.append(r)
    lat = []          # (violation - decision) for every consequential rollout
    for r in rows:
        if r.get('decision_s') is None:
            continue
        dec = r['decision_s']
        for m, p in (r.get('predicted') or {}).items():
            for a, o in p.items():
                if o and o.get('consequential') and ft(o) is not None:
                    lat.append(('pred', r['trial'], m, a, ft(o) - dec))
        for a, o in (r.get('cf') or {}).items():
            if o and o.get('consequential') and ft(o) is not None:
                lat.append(('cf', r['trial'], 'true', a, ft(o) - dec))
    L = ['# Twin horizon check (review notes, section 7)', '',
         'Source: saved v2 results (dev + held-out), no new simulation. Times in s after the final decision.', '']
    for src in ('pred', 'cf'):
        x = np.array([l[4] for l in lat if l[0] == src])
        if len(x) == 0:
            continue
        q = np.percentile(x, [50, 90, 99, 100])
        L.append(f"- {'predicted (estimated fault)' if src == 'pred' else 'counterfactual (true fault)'} rollouts that end "
                 f"consequential: {len(x)}; violation after decision: median {q[0]:.1f}, p90 {q[1]:.1f}, "
                 f"p99 {q[2]:.1f}, max {q[3]:.1f}; before decision {int((x < 0).sum())}; later than 10 s "
                 f"{int((x > 10).sum())}, 20 s {int((x > 20).sum())}, 30 s {int((x > 30).sum())}")
    late = sorted([l for l in lat if l[4] > 10], key=lambda l: -l[4])
    if late:
        L += ['', 'Rollouts violating more than 10 s after the decision:', '',
              '| source | trial | model | response | violation after decision (s) |', '|---|---|---|---|---|']
        L += [f"| {l[0]} | {l[1]} | {l[2]} | {l[3]} | {l[4]:.1f} |" for l in late[:40]]
    L += ['', '## Choice with a shorter horizon', '',
          'Choice re-derived with rollouts cut at H s after the decision; outcome judged on the full 60 s.', '',
          '| H (s) | choice changed | stop / correct / monitor | consequences prevented (of Autoware-consequential, twin-faithful) | caused |',
          '|---|---|---|---|---|']
    dec_rows = [r for r in rows if r.get('predicted') and r.get('cf')
                and r.get('fidelity_true_none', {}).get('consequential') == r['autoware_horizon']['consequential']]
    for H in (3, 5, 10, 15, 20, 30, 60):
        chg, cnt, prev, caused, ncons = 0, {'stop': 0, 'correct': 0, 'monitor': 0}, 0, 0, 0
        for r in dec_rows:
            c = rechoose(r, H)
            cnt[c] += 1
            chg += c != r['choice']
            cf = r['cf']
            out = cf.get('monitor', r['autoware_horizon']) if c == 'monitor' else cf['correct'] if c == 'correct' else cf['stop_gate']
            if r['autoware_horizon']['consequential']:
                ncons += 1
                prev += not out['consequential']
            else:
                caused += bool(out['consequential'])
        L.append(f"| {H} | {chg}/{len(dec_rows)} | {cnt['stop']} / {cnt['correct']} / {cnt['monitor']} | {prev}/{ncons} | {caused} |")
    md = '\n'.join(L) + '\n'
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'twin_horizon.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
