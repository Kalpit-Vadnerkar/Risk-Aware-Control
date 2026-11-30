#!/usr/bin/env python3
"""Interaction-aware Layer 3: the world model (scene_baselines) inside the response choice (2026-11-30).

The frozen offline evaluator (framework_offline_eval.py, docs/framework_eval_freeze.md) chooses a
response from the vehicle's own consequence only (lane exit / road departure, surrogate). A stop
also changes what the other road users do: a follower has to brake for it. This script adds
that second future to the choice. It is a new layer on top of the frozen evaluator, run on dev
and held-out rows together, and it is post-freeze exploratory: the held-out rows were already
scored once by the frozen evaluator.

For every fault trial the evaluator detected and decided on, at the decision time t_r:
  scene      the perceived objects Autoware had at t_r (scene cache, extract_scene_tracks.py),
             with their 1.5 s track history and Autoware's own predicted path
  candidates the ego's 8 s future under each response:
               continue   the recorded ego future (what Autoware actually did)
               stop a     the recorded path, speed min(recorded, v(t_r) - a t), a in DECELS
  world      each agent predicted under each candidate by
               lane_ego   lane + IDM reacting to the candidate ego future (the rule-aware,
                          ego-conditioned world model; IDM fitted on nominal train goals)
               autoware   Autoware's recorded prediction (lane-following, constant speed,
                          does not react to the ego)
               cv         constant velocity
  rear risk  min bumper gap over 8 s to each agent in the ego's corridor (lateral overlap),
             behind or ahead; < GAP_SAFE_M is unsafe, < 0 a collision
  own risk   the surrogate (framework_offline_eval.sim_outcome) with the TRUE fault and a stop
             at a from t_r: does the lane consequence still happen?
Decision (per world model): the gentlest response that is predicted safe on both counts: the
evaluator's choice (monitor / correct) if it was predicted safe, else the gentlest stop a whose
surrogate outcome is safe AND whose predicted rear gap is >= GAP_SAFE_M; if none, the stop that
keeps the larger worst gap among the consequence-safe ones (or the hardest stop).

Validation of the world models (the part with ground truth): on the 'continue' candidate the
recorded future of each agent is known, so the predicted min gap is compared with the real one,
split by whether the ego braked (> 1.5 m/s^2 within the 8 s) -- the regime a stop creates.

Caveats: AWSIM NPCs are rule-based (they follow the ego with IDM-like behaviour, findings.md), so a
rule world model is close to their truth by construction; the counterfactual stops have no
ground truth for the agents (only the model); traffic-light state is the recorded one for the
ego's route only (scene_baselines caveat); the ego follows its recorded path under a stop (no
lateral counterfactual).

  python3 experiments/scripts/framework_interaction_eval.py [--jobs 5]
Reads experiments/analysis/framework_eval/eval*.json; writes
experiments/analysis/framework_eval/interaction.{json,md}.
"""
import argparse
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_offline_eval as E  # noqa: E402
import predict_imu_sweep as P  # noqa: E402
import scene_baselines as SB  # noqa: E402

REPO = E.REPO
OUT = E.OUT
DECELS = (1.5, 2.5, 4.0, 6.0)
GAP_SAFE_M = 2.0
EGO_W = 1.90
MODELS = ('lane_ego', 'autoware', 'cv')
BRAKE_ACC = 1.5
HIST_S = 1.5


# ── scene and candidates ─────────────────────────────────────────────────────
def scene_at(d, t):
    obj = d['obj']
    ego = d['ego']
    if t < ego[0, 0] or t > ego[-1, 0]:
        return None
    fr = np.unique(obj[:, 0])
    f = fr[np.argmin(np.abs(fr - t))] if len(fr) else t
    if abs(f - t) > 0.25:
        f = t           # no object message lists anything near t: an empty scene, not a skip
    m = obj[:, 0] == f
    rows = obj[m]
    hist = []
    for r in rows:
        h = obj[(obj[:, 1] == r[1]) & (obj[:, 0] <= f) & (obj[:, 0] >= f - HIST_S)]
        hist.append(h[np.argsort(h[:, 0])][:, [0, 2, 3, 4]])
    e_now = [np.interp(f, ego[:, 0], ego[:, i]) for i in (1, 2)]
    yaw = math.atan2(np.interp(f, ego[:, 0], np.sin(ego[:, 3])), np.interp(f, ego[:, 0], np.cos(ego[:, 3])))
    v = float(np.interp(f, ego[:, 0], ego[:, 4]))
    return {'t': float(f), 'rows': rows, 'agents': rows[:, [2, 3, 4, 5, 6, 7, 8]], 'history': hist,
            'aw_pred': d['pred'][m], 'ego': np.array([e_now[0], e_now[1], yaw, v])}


def ego_future(ego, f, decel=None):
    """(80, 4) rear-axle x, y, yaw, v at f + 0.1 .. f + 8.0 s along the recorded path; with decel,
    speed = min(recorded, v(f) - decel * t) (the evaluator's stop profile, started at f)."""
    t, x, y, yaw, v = (ego[:, i] for i in range(5))
    v = np.clip(v, 0, None)
    tq = f + np.arange(0, SB.K_SIM + 1) * SB.DT_SIM
    s_rec = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    vq = np.interp(tq, t, v)
    if decel is not None:
        vq = np.minimum(vq, np.maximum(0.0, vq[0] - decel * (tq - f)))
        sq = np.interp(f, t, s_rec) + np.r_[0, np.cumsum(0.5 * (vq[1:] + vq[:-1]) * SB.DT_SIM)]
    else:
        sq = np.interp(tq, t, s_rec)
    sq = np.minimum(sq, s_rec[-1])
    xq, yq = np.interp(sq, s_rec, x), np.interp(sq, s_rec, y)
    c, s_ = np.interp(sq, s_rec, np.cos(yaw)), np.interp(sq, s_rec, np.sin(yaw))
    return np.column_stack([xq, yq, np.arctan2(s_, c), vq])[1:]


def predict_all(sc, fut):
    st = {'agents': sc['agents'], 'ego': sc['ego'], 'history': sc['history'], 'aw_pred': sc['aw_pred']}
    out = {}
    for m in MODELS:
        try:
            out[m] = SB.predict(m, st, ego_future=fut if m == 'lane_ego' else None)
        except Exception as ex:          # noqa: BLE001 (a model failing on a scene is reported)
            out[m] = ex
    return out


def corridor_gaps(sc, fut, xy):
    """Min bumper gap (m) over the 8 s between the ego (candidate future) and each agent, counted
    only while the agent overlaps the ego laterally. xy (n, 16, 2) agent centres. Returns (n,)."""
    ctr = SB.ego_center_traj(sc['ego'], fut)[SB.SUB::SB.SUB][:SB.H_STEPS]     # 0.5 .. 8.0 s
    L = sc['agents'][:, 5]
    Wd = sc['agents'][:, 6]
    gaps = np.full(len(xy), np.inf)
    for i in range(len(xy)):
        d = xy[i] - ctr[:, :2]
        lon = np.cos(ctr[:, 2]) * d[:, 0] + np.sin(ctr[:, 2]) * d[:, 1]
        lat = -np.sin(ctr[:, 2]) * d[:, 0] + np.cos(ctr[:, 2]) * d[:, 1]
        over = np.abs(lat) < (EGO_W + Wd[i]) / 2
        if not over.any():
            continue
        g = np.abs(lon[over]) - (SB.EGO_LEN + L[i]) / 2
        gaps[i] = float(np.nanmin(g))
    return gaps


def agent_truth(d, rows, f):
    """Recorded future (n, 16, 2) of each agent row (NaN where its track ends)."""
    obj = d['obj']
    out = np.full((len(rows), SB.H_STEPS, 2), np.nan)
    tq = f + SB._tq()
    for i, r in enumerate(rows):
        h = obj[(obj[:, 1] == r[1]) & (obj[:, 0] >= f)]
        h = h[np.argsort(h[:, 0])]
        if len(h) < 2:
            continue
        brk = np.flatnonzero(np.diff(h[:, 0]) > SB.GAP_MAX)
        if len(brk):
            h = h[:brk[0] + 1]
        ok = tq <= h[-1, 0] + 1e-6
        out[i, ok, 0] = np.interp(tq[ok], h[:, 0], h[:, 2])
        out[i, ok, 1] = np.interp(tq[ok], h[:, 0], h[:, 3])
    return out


def relevant(sc):
    """Agents that can interact with the ego along its lane in 8 s: vehicles within 60 m, heading
    within 60 deg of the ego, lateral offset < 1.75 m (in the ego frame now). Returns (idx, role)."""
    ex, ey, eyaw, _ = sc['ego']
    a = sc['agents']
    d = a[:, :2] - np.array([ex, ey])
    lon = np.cos(eyaw) * d[:, 0] + np.sin(eyaw) * d[:, 1]
    lat = -np.sin(eyaw) * d[:, 0] + np.cos(eyaw) * d[:, 1]
    dh = np.abs(P.wrap(a[:, 2] - eyaw))
    dh = np.minimum(dh, math.pi - dh)        # perceived heading flips (7 % of rows) are 180 deg
    veh = np.isin(a[:, 4].astype(int), SB.VEHICLE_LABELS)
    ok = veh & (np.abs(lat) < SB.LAT_TOL) & (np.abs(lon) < 60) & (dh < SB.HEAD_TOL)
    return np.flatnonzero(ok), np.where(lon < 0, 'behind', 'ahead')


# ── one trial ────────────────────────────────────────────────────────────────
def evaluate(row):
    key = row['trial']
    path = os.path.join(SB.SCENE_CACHE, key + '.npz')
    out = {'trial': key, 'split': row['_split'], 'family': row['family'], 'choice': row.get('choice'),
           'aw_consequential': row['autoware_horizon']['consequential']}
    if not os.path.exists(path):
        out['skipped'] = 'no scene cache'
        return out
    d = np.load(path)
    t_r = row['onset_t'] + row['decision_s']
    sc = scene_at(d, t_r)
    if sc is None:
        out['skipped'] = 't_r outside the recorded ego track'
        return out
    idx, role = relevant(sc)
    out['t_r'] = round(sc['t'], 2)
    out['ego_v'] = round(float(sc['ego'][3]), 2)
    out['n_agents'] = int(len(sc['agents']))
    out['n_relevant'] = int(len(idx))
    out['n_behind'] = int(sum(role[i] == 'behind' for i in idx))
    # own consequence of each stop (surrogate, TRUE fault) -- only if a response was needed
    gt = P.load_cache(key)['gt']
    t_h = min(gt[-1, 0] - 1, row['onset_t'] + row['detect_s'] + E.HORIZON_S)
    true_wins = _true_windows(row, key)
    own = {}
    if true_wins is not None and row.get('choice') in ('correct', 'stop'):
        for a in DECELS:
            prof = gt.copy()
            v0 = float(np.interp(t_r, gt[:, 0], gt[:, 4]))
            m = gt[:, 0] >= t_r
            prof[m, 4] = np.minimum(gt[m, 4], np.maximum(0.0, v0 - a * (gt[m, 0] - t_r)))
            o = E.sim_outcome(key, true_wins, row['onset_t'], t_h, prof=prof)
            own[str(a)] = {'consequential': o['consequential'], 'first_s': E.first_t(o)}
    out['own'] = own
    # predicted gaps per candidate and model
    cands = {'continue': ego_future(d['ego'], sc['t'])}
    for a in DECELS:
        cands[f'stop{a}'] = ego_future(d['ego'], sc['t'], a)
    gaps = {}
    for cname, fut in cands.items():
        pr = predict_all(sc, fut)
        gaps[cname] = {}
        for mname, xy in pr.items():
            if isinstance(xy, Exception):
                gaps[cname][mname] = f'error: {xy}'
                continue
            g = corridor_gaps(sc, fut, xy)[idx] if len(idx) else np.zeros(0)
            gaps[cname][mname] = {'min_gap_m': float(g.min()) if len(g) else None,
                                  'min_gap_behind_m': (float(g[role[idx] == 'behind'].min())
                                                       if (role[idx] == 'behind').any() else None)}
    out['gaps'] = gaps
    # truth for the recorded future
    fut = cands['continue']
    tr = agent_truth(d, sc['rows'], sc['t'])
    if len(idx):
        gt_g = corridor_gaps(sc, fut, np.where(np.isnan(tr), np.inf, tr))[idx]
        full = ~np.isnan(tr[idx, -1, 0])
        out['truth_continue'] = {'min_gap_m': float(gt_g.min()), 'n_full_tracks': int(full.sum()),
                                 'per_agent': [round(float(x), 2) if np.isfinite(x) else None for x in gt_g]}
        pred = predict_all(sc, fut)
        out['per_agent_pred'] = {m: [round(float(x), 2) if np.isfinite(x) else None
                                     for x in corridor_gaps(sc, fut, pred[m])[idx]]
                                 for m in MODELS if not isinstance(pred[m], Exception)}
        out['per_agent_role'] = [str(role[i]) for i in idx]
        out['per_agent_full'] = [bool(x) for x in full]
    acc = np.diff(fut[:, 3]) / SB.DT_SIM
    out['ego_braked'] = bool((np.convolve(acc, np.ones(5) / 5, 'valid') < -BRAKE_ACC).any())
    out['decision'] = {m: decide(out, m) for m in MODELS}
    return out


def _true_windows(row, key):
    z = P.load_cache(key)
    if row['family'] == 'imu':
        return P.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
    _, _, _, _, w = E.lidar_truth(E.trial_dir(key), z)
    return [w] if w else None


def decide(o, model):
    """Gentlest response safe on both counts under this world model."""
    ch = o.get('choice')
    if ch in ('monitor', None) or not o['own']:
        g = o['gaps']['continue'].get(model)
        return {'response': ch, 'rear_gap_m': None if isinstance(g, str) else g['min_gap_m'], 'why': 'evaluator choice'}
    if ch == 'correct':
        return {'response': 'correct', 'rear_gap_m': None, 'why': 'correction predicted safe'}
    best = None
    for a in DECELS:
        g = o['gaps'][f'stop{a}'].get(model)
        gap = None if isinstance(g, str) else g['min_gap_m']
        own_ok = not o['own'][str(a)]['consequential']
        rear_ok = gap is None or gap >= GAP_SAFE_M
        if own_ok and rear_ok:
            return {'response': f'stop{a}', 'rear_gap_m': gap, 'why': 'gentlest safe on both'}
        if own_ok and (best is None or (gap or 1e9) > (best[1] or 1e9)):
            best = (a, gap)
    if best is not None:
        return {'response': f'stop{best[0]}', 'rear_gap_m': best[1], 'why': 'consequence-safe, rear gap short'}
    return {'response': f'stop{DECELS[-1]}', 'rear_gap_m': None, 'why': 'no stop prevents the consequence'}


# ── report ───────────────────────────────────────────────────────────────────
def _f(x, nd=1):
    return '–' if x is None else (f'{x:.{nd}f}' if isinstance(x, float) else str(x))


def report(R):
    ok = [r for r in R if not r.get('skipped')]
    L = ['# Interaction-aware response choice (generated by framework_interaction_eval.py)', '',
         'Post-freeze, exploratory: a layer on top of the frozen evaluator (docs/framework_eval_freeze.md). '
         f'Stops at {DECELS} m/s^2; rear-safe = predicted min bumper gap >= {GAP_SAFE_M} m to every agent '
         'in the ego corridor over 8 s.', '',
         f'Trials with a decision: {len(R)}; with a scene: {len(ok)}; with an agent in the corridor at t_r: '
         f'{sum(1 for r in ok if r["n_relevant"])} (behind: {sum(1 for r in ok if r["n_behind"])}).', '']
    # validation
    L += ['## World-model validation: predicted vs real min gap on the recorded future', '',
          'Per agent in the ego corridor at t_r with a full 8 s recorded track. Error = predicted - real '
          '(negative = model too pessimistic).', '',
          '| subset | n | ' + ' | '.join(f'{m} MAE / bias (m)' for m in MODELS) + ' |',
          '|---|---|' + '---|' * len(MODELS)]
    for name, sel in (('all', lambda r, i: True), ('behind', lambda r, i: r['per_agent_role'][i] == 'behind'),
                      ('behind, ego braked', lambda r, i: r['per_agent_role'][i] == 'behind' and r['ego_braked']),
                      ('ahead', lambda r, i: r['per_agent_role'][i] == 'ahead')):
        errs = {m: [] for m in MODELS}
        n = 0
        for r in ok:
            if 'truth_continue' not in r:
                continue
            for i, real in enumerate(r['truth_continue']['per_agent']):
                if not r['per_agent_full'][i] or real is None or not sel(r, i):
                    continue
                if any(r['per_agent_pred'].get(m, [None] * 99)[i] is None for m in MODELS):
                    continue
                n += 1
                for m in MODELS:
                    errs[m].append(min(r['per_agent_pred'][m][i], 30) - min(real, 30))
        cells = [f'{np.mean(np.abs(errs[m])):.2f} / {np.mean(errs[m]):+.2f}' if errs[m] else '–' for m in MODELS]
        L.append(f'| {name} | {n} | ' + ' | '.join(cells) + ' |')
    L += ['', 'Gaps capped at 30 m before differencing (a far agent is not an interaction).', '']
    # decisions
    L += ['## Decisions where a stop was needed', '',
          '| trial | split | v (m/s) | behind | own consequence by decel | ' +
          ' | '.join(f'{m}: response (rear gap)' for m in MODELS) + ' |',
          '|---|---|---|---|---|' + '---|' * len(MODELS)]
    changed = 0
    for r in ok:
        if r.get('choice') != 'stop':
            continue
        own = ' '.join(f"{a}:{'X' if r['own'][str(a)]['consequential'] else 'ok'}" for a in DECELS)
        ds = [r['decision'][m] for m in MODELS]
        if len({d['response'] for d in ds}) > 1:
            changed += 1
        L.append(f"| {r['trial'].replace('__', ' ').replace('goal_0', 'g')[:46]} | {r['split']} | {_f(r['ego_v'])} | "
                 f"{r['n_behind']} | {own} | " +
                 ' | '.join(f"{d['response']} ({_f(d['rear_gap_m'])})" for d in ds) + ' |')
    L += ['', f'Stop decisions that differ between world models: {changed}.', '']
    # counterfactual gap table for every trial with a follower
    L += ['## Predicted min gap to the follower under each candidate (trials with a vehicle behind)', '',
          '| trial | ' + ' | '.join(f'{c}: ' + '/'.join(MODELS) for c in ['continue'] + [f'stop{a}' for a in DECELS]) + ' |',
          '|---|' + '---|' * (1 + len(DECELS))]
    for r in ok:
        if not r['n_behind']:
            continue
        cells = []
        for c in ['continue'] + [f'stop{a}' for a in DECELS]:
            cells.append('/'.join(_f(r['gaps'][c][m]['min_gap_behind_m']) if isinstance(r['gaps'][c][m], dict)
                                  else 'err' for m in MODELS))
        L.append(f"| {r['trial'].replace('__', ' ').replace('goal_0', 'g')[:46]} | " + ' | '.join(cells) + ' |')
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=5)
    a = ap.parse_args()
    rows = []
    for split, fn in (('dev', 'eval.json'), ('heldout', 'eval_heldout.json')):
        p = os.path.join(OUT, fn)
        if os.path.exists(p):
            for r in json.load(open(p))['rows']:
                if r.get('choice') and not r.get('skipped'):
                    rows.append(dict(r, _split=split))
    SB.get_ctx()
    E.floors(); P._sdf()
    with Pool(a.jobs) as pool:
        R = list(pool.imap(evaluate, rows))
    json.dump(R, open(os.path.join(OUT, 'interaction.json'), 'w'), indent=1, default=P._json)
    md = report(R)
    open(os.path.join(OUT, 'interaction.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
