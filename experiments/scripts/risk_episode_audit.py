#!/usr/bin/env python3
"""Was each fault-free override needed? (2026-12-08)

Reads experiments/analysis/risk_loop/nominal_<config>.json (risk_loop_offline.py) and, for every
override episode, compares what the loop predicted with what Autoware actually did next in the
recording (the bag's ego truth and the triggering agent's perceived track):

  predicted   min gap if the ego follows Autoware's plan of that moment (the trigger)
  realised    min footprint gap between the recorded ego and that agent over the next 8 s
              (Autoware replans every 0.1 s; this is what its replanning really achieved)

Classes:
  needed         realised < gap_min (0.3 m): Autoware itself came inside the margin
  pre-empted     predicted < 0 (contact on the plan of that moment), realised >= gap_min:
                 Autoware's later replanning handled it; the override acted earlier
  precautionary  0 <= predicted < gap_min, realised >= gap_min: a thin predicted margin restored
  untracked      the triggering agent's track ends before the episode (cannot score)

  python3 experiments/scripts/risk_episode_audit.py [--config gt_edits]
Output: experiments/analysis/risk_loop/episode_audit_<config>.md / .json
"""
import argparse
import json
import os
import sys
from collections import Counter

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
import risk_loop as RL  # noqa: E402

SCENE = os.path.join(REPO, 'experiments', 'analysis', 'scene_cache')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'risk_loop')
LABEL = {1: 'car', 2: 'truck', 3: 'bus', 4: 'trailer', 5: 'motorcycle', 6: 'bicycle', 7: 'pedestrian'}


def realised_gap(key, track, t0, horizon=8.0):
    sc = np.load(os.path.join(SCENE, key + '.npz'), allow_pickle=True)
    ego, obj = sc['ego'], sc['obj']
    r = obj[(obj[:, 1] == track) & (obj[:, 0] >= t0 - 0.05) & (obj[:, 0] <= t0 + horizon)]
    if len(r) < 2:
        return None, 0.0
    ex = np.interp(r[:, 0], ego[:, 0], ego[:, 1])
    ey = np.interp(r[:, 0], ego[:, 0], ego[:, 2])
    eyaw = np.interp(r[:, 0], ego[:, 0], np.unwrap(ego[:, 3]))
    E = RL._boxes(ex, ey, eyaw, RL.EGO_L, RL.EGO_W, RL.EGO_REAR)
    A = RL._boxes(r[:, 2], r[:, 3], r[:, 4], float(np.median(r[:, 7])), float(np.median(r[:, 8])))
    g = RL.sat_gap(E, A)
    return float(g.min()), float(r[-1, 0] - r[0, 0])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default='gt_edits')
    a = ap.parse_args()
    gmin = RL.Params().gap_min_m
    data = json.load(open(os.path.join(OUT, f'nominal_{a.config}.json')))
    rows = []
    for key, v in sorted(data.items()):
        trig = {}
        for r in v['rows']:
            trig[r['t']] = r
        for e in v['episodes']:
            first = trig.get(e['t0'])
            # the cycle that triggered: the unsafe one at or just before t0
            cand = [r for r in v['rows'] if r['t'] <= e['t0'] + 1e-6 and r['follow_gap'] < gmin][-1:]
            r0 = cand[0] if cand else first
            track = r0.get('agent_track') if r0 else None
            pred = r0['follow_gap'] if r0 else None
            real, cov = (None, 0.0) if track is None else realised_gap(key, track, e['t0'])
            if real is None or cov < 1.0:
                cls = 'untracked'
            elif real < gmin:
                cls = 'needed'
            elif pred is not None and pred < 0:
                cls = 'pre-empted'
            else:
                cls = 'precautionary'
            rows.append({'trial': key, 't0': e['t0'], 'dur_s': e['dur_s'], 'v0': e['v0'],
                         'actions': dict(e['actions']), 'label': LABEL.get(r0.get('agent_label'), str(r0.get('agent_label'))) if r0 else None,
                         'predicted_gap': pred, 'realised_gap': None if real is None else round(real, 2),
                         'track_cover_s': round(cov, 1), 'class': cls})
    cnt = Counter(r['class'] for r in rows)
    hours = sum(len(v['rows']) for v in data.values()) * 0.5 / 3600
    lines = [f'# Fault-free override episodes: needed or not ({a.config})', '',
             f'{len(rows)} episodes in {hours:.2f} h ({len(rows) / hours:.1f} / h). gap_min {gmin} m. '
             'Realised = recorded ego vs the triggering agent\'s perceived track over the next 8 s.', '',
             '| class | episodes | per hour | median predicted gap | median realised gap | agents |',
             '|---|---|---|---|---|---|']
    for c in ('needed', 'pre-empted', 'precautionary', 'untracked'):
        g = [r for r in rows if r['class'] == c]
        if not g:
            lines.append(f'| {c} | 0 | 0 | | | |')
            continue
        pg = [r['predicted_gap'] for r in g if r['predicted_gap'] is not None]
        rg = [r['realised_gap'] for r in g if r['realised_gap'] is not None]
        lines.append(f"| {c} | {len(g)} | {len(g) / hours:.1f} | {np.median(pg) if pg else float('nan'):.2f} | "
                     f"{np.median(rg) if rg else float('nan'):.2f} | {dict(Counter(r['label'] for r in g))} |")
    lines += ['', '| trial | t0 | class | predicted | realised | agent | v0 | responses |', '|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['trial'].replace('nominal__', '')} | {r['t0']} | {r['class']} | {r['predicted_gap']} | "
                     f"{r['realised_gap']} | {r['label']} | {r['v0']} | {r['actions']} |")
    open(os.path.join(OUT, f'episode_audit_{a.config}.md'), 'w').write('\n'.join(lines) + '\n')
    json.dump(rows, open(os.path.join(OUT, f'episode_audit_{a.config}.json'), 'w'), indent=1)
    print('\n'.join(lines[:12]))


if __name__ == '__main__':
    main()
