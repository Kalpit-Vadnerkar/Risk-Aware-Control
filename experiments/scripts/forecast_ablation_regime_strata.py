#!/usr/bin/env python3
"""
Stratify the Gate-1 forecaster ablation (layer2_forecast_ablation.py) by
driving regime, reusing its saved outputs only (no model, no Layer 2 rerun).

Question: do the existing windows contain regimes where a learned forecast
should beat kinematic extrapolation (a turn that begins inside the 3 s
horizon, braking), and does the ST-GAT gain there show up in the
consequence estimate?

Regimes (fixed before looking at any stratified number; mutually exclusive,
assigned in this priority order). Angles from the TRUE future path on
nominal windows (estimate = truth there), from the AWSIM truth path on fault
windows; course = direction of a 0.5 s displacement.
  slow        current speed < 3 m/s
  braking     min future speed (0.5 s displacements) < 0.75 x current speed
  turn_onset  |course change over the future 3 s| >= 15 deg and
              |course change over the past 1 s| < 5 deg (the turn is not
              visible in the history: CV/CTRV cannot know it)
  in_turn     |course change over the past 1 s| >= 5 deg
  straight    everything else

Parts:
  1. forecast accuracy by regime, all calibration-pool windows (36k):
     +3 s endpoint error of stgat / cv / ctrv / plan (plan from plan_cache)
  2. nominal consequence by regime (the 7209 ablation windows): P mean,
     share above each config's 1% threshold (where the FAR budget goes),
     Brier against the realized road departure
  3. fault windows by regime (24 trials, regime from the AWSIM truth path):
     Brier / AUROC of P_road vs the true departure within 3 s, and the
     alarm share on no-departure trials
  4. Layer 1's role in 2b: share of 2b-active fault windows where Layer 1
     does not distrust (D = 0), and D at each caught departure's alarm onset

Usage (ROS + Autoware + venv, STGAT_GRAPH_FRAME=ego_v6):
  python3 experiments/scripts/forecast_ablation_regime_strata.py
Writes <ANALYSIS_ROOT>/layer2_forecast_ablation/regime_strata.{json,md}.
"""

import glob
import json
import math
import os
import pickle
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import layer2_forecast_ablation as FA  # noqa: E402
from layer2_envelope import L2, cfg, R_POS, DT  # noqa: E402
from conformal_horizon_calibration import _trial_ids_for  # noqa: E402
import residual_triangle_check as RTC  # noqa: E402

OUT = FA.OUT_DIR
REF = FA.REF_DIR
REGIMES = ['straight', 'in_turn', 'turn_onset', 'braking', 'slow']
FAR = 0.01


def course(d):
    return np.arctan2(d[..., 1], d[..., 0])


def wrapd(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def label(past_xy, fut_xy):
    """past_xy: (>=11, 2) positions at 10 Hz ending at 'now'; fut_xy: (30, 2)."""
    now = past_xy[-1]
    v_now = np.linalg.norm(past_xy[-1] - past_xy[-6]) / 0.5
    pts = np.vstack([now[None], fut_xy])            # 31 points, 0..3 s
    seg = pts[5::5] - pts[:-5:5]                    # six 0.5 s displacements
    v_fut = np.linalg.norm(seg, axis=1) / 0.5
    c_p = wrapd(course(past_xy[-1] - past_xy[-6]) - course(past_xy[-6] - past_xy[-11]))
    c_p = abs(c_p) * 2 if v_now > 1 else 0.0        # over 1 s: two 0.5 s steps ~ rate*1 s
    c_f = abs(wrapd(course(seg[-1]) - course(seg[0]))) if v_fut.min() > 1 else 0.0
    if v_now < 3.0:
        r = 'slow'
    elif v_fut.min() < 0.75 * v_now:
        r = 'braking'
    elif c_f >= math.radians(15) and c_p < math.radians(5):
        r = 'turn_onset'
    elif c_p >= math.radians(5):
        r = 'in_turn'
    else:
        r = 'straight'
    return r, math.degrees(c_f), math.degrees(c_p), v_now


def brier(p, y):
    return float(np.mean((p - y) ** 2)) if len(y) else None


def part_pool():
    """Regime + forecast endpoint error per calibration-pool window."""
    files = sorted(f for f in os.listdir(cfg.CAL_DIR) if f.endswith('.pkl'))
    trial, _ = _trial_ids_for(cfg.CAL_DIR)
    z = np.load(glob.glob(os.path.join(OUT, 'cal_pool_*.npz'))[0])
    pos_mean, pos_err = z['pos_mean'].astype(float), z['pos_err'].astype(float)
    N = len(trial)
    reg = np.empty(N, object)
    cf = np.zeros(N); cp = np.zeros(N); vn = np.zeros(N)
    err = {f: np.zeros(N) for f in ('stgat', 'cv', 'ctrv', 'plan')}
    el = {f: np.zeros((N, 2)) for f in err}          # ego-local +3 s endpoint residual (m)
    kin = np.zeros((N, 4))
    goal = np.empty(N, object)
    for tid, fn in enumerate(files):
        m = np.where(trial == tid)[0]
        with open(os.path.join(cfg.CAL_DIR, fn), 'rb') as f:
            seqs = pickle.load(f)
        assert len(seqs) == len(m), (fn, len(seqs), len(m))
        plan = np.load(os.path.join(OUT, 'plan_cache', f'cal_{fn[:-4]}.npz'))['mu']
        run = FA.LE.find_nominal_run(fn[:-4])
        g = run.split(os.sep)[-2] if run else '?'
        for j, (i, s) in enumerate(zip(m, seqs)):
            ref = L2._ref(s)
            fut_n = np.array([q['position'] for q in s['future']], float)
            dev = np.abs(fut_n - (pos_mean[i] + pos_err[i])).max()
            assert dev < 1e-3, (fn, j, dev)
            past = L2._past_xy(s)
            fut = ref + fut_n * R_POS
            reg[i], cf[i], cp[i], vn[i] = label(past, fut)
            goal[i] = g
            yaw = float(s['past'][-1]['yaw'])
            cy, sy = math.cos(-yaw), math.sin(-yaw)
            kin[i] = FA.kin_feature(s)
            for f, mu in (('stgat', pos_mean[i]), ('cv', FA.forecast_cv(s)), ('ctrv', FA.forecast_ctrv(s)), ('plan', plan[j])):
                d = (fut_n[-1] - mu[-1]) * R_POS
                err[f][i] = float(np.linalg.norm(d))
                el[f][i] = (cy * d[0] - sy * d[1], sy * d[0] + cy * d[1])
        del seqs
        print(f"  {fn} ({g}): {len(m)} windows", flush=True)
    return {'reg': reg, 'cf': cf, 'cp': cp, 'v': vn, 'err': err, 'goal': goal, 'trial': trial,
            'el': el, 'kin': kin / (kin.std(0) + 1e-9), 'h': z['h'].astype(np.float32)}


def part_envelope(P, idx, k=150, draws=200, seed=0):
    """2a envelope quality at +3 s, nominal windows: the counterfactual endpoint
    minus the truth is eps_j - e_now (ego-local), so the energy score
    ES = E|eps_j - e_now| - 0.5 E|eps_j - eps_j'| needs residuals only.
    Neighbours: k nearest of OTHER trials by key, draws slots as in the method."""
    rng = np.random.default_rng(seed)
    res = {}
    for key in ('h', 'kin'):
        X = P['h'] if key == 'h' else P['kin'].astype(np.float32)
        nn = np.zeros((len(idx), k), int)
        for c0 in range(0, len(idx), 256):
            q = idx[c0:c0 + 256]
            d = ((X[q][:, None, :] - X[None, :, :]) ** 2).sum(-1) if key == 'kin' else \
                (X[q] ** 2).sum(1)[:, None] - 2 * X[q] @ X.T + (X ** 2).sum(1)[None]
            d[P['trial'][q][:, None] == P['trial'][None, :]] = np.inf
            nn[c0:c0 + 256] = np.argpartition(d, k, axis=1)[:, :k]
        slots = rng.integers(0, k, (len(idx), draws))
        J = np.take_along_axis(nn, slots, 1)
        for f in P['el']:
            E = P['el'][f]
            Xd = E[J]                                   # (n, draws, 2)
            y = E[idx][:, None, :]
            t1 = np.linalg.norm(Xd - y, axis=-1).mean(1)
            t2 = np.concatenate([np.linalg.norm(Xd[a:a + 100, :, None] - Xd[a:a + 100, None, :], axis=-1).mean((1, 2))
                                 for a in range(0, len(Xd), 100)])
            r90 = np.quantile(np.linalg.norm(Xd - np.median(Xd, 1, keepdims=True), axis=-1), 0.9, axis=1)
            cov = np.linalg.norm(y[:, 0] - np.median(Xd, 1), axis=-1) <= r90
            res[f'{f}/{key}'] = {'es': t1 - 0.5 * t2, 'spread': t2, 'cov90': cov.astype(float), 'r90': r90}
        print(f"  envelope key {key} done", flush=True)
    return res


def part_faults(pool_thr):
    """Regime per fault window from the AWSIM truth path; P per config."""
    sf = {r['trial']: r for r in pickle.load(open(os.path.join(REF, 'series_faults.pkl'), 'rb'))}
    rows = []
    for p in sorted(glob.glob(os.path.join(OUT, 'faults', '*.pkl'))):
        r = pickle.load(open(p, 'rb'))
        if r.get('skipped'):
            continue
        run = os.path.join(L2.DATA_DIR, r['trial'])
        gt = RTC.read_pose_yaw(os.path.join(run, 'rosbag'), L2.GT_TOPIC)
        gt = np.asarray(gt, float)
        s = sf[r['trial']]
        assert len(s['rm_t']) == len(gt), (r['trial'], len(s['rm_t']), len(gt))
        t0 = gt[0, 0] - s['rm_t'][0]
        tg = gt[:, 0] - t0
        reg = []
        for x in r['t']:
            q_p = x + np.arange(-30, 1) * DT
            q_f = x + np.arange(1, 31) * DT
            px = np.stack([np.interp(q_p, tg, gt[:, 1]), np.interp(q_p, tg, gt[:, 2])], -1)
            fx = np.stack([np.interp(q_f, tg, gt[:, 1]), np.interp(q_f, tg, gt[:, 2])], -1)
            reg.append(label(px, fx)[0])
        r['reg'] = np.array(reg, object)
        rows.append(r)
        print(f"  {r['trial']}: {dict(zip(*np.unique(r['reg'], return_counts=True)))}", flush=True)
    return rows


def main():
    nom = np.load(os.path.join(OUT, 'nominal_0.npz'))
    alarms = [f'{c}|evidence' for c in FA.CONFIGS] + [f'{c}|nominal' for c in FA.CONFIGS]
    thr = {a: max(float(np.quantile(nom[a], 1 - FAR)), 0.0) for a in alarms}
    print("part 1: calibration pool")
    P = part_pool()
    out = {'definitions': __doc__.split('Parts:')[0].strip(), 'thresholds': thr}
    L = ["# Forecaster ablation stratified by driving regime\n",
         "Generated by `experiments/scripts/forecast_ablation_regime_strata.py` from the saved ablation outputs.",
         "Regimes (fixed before computing): slow < 3 m/s; braking = min future speed < 0.75 x now; "
         "turn_onset = |future 3 s course change| >= 15 deg with |past 1 s course change| < 5 deg; "
         "in_turn = |past 1 s course change| >= 5 deg; straight = rest.\n"]
    # part 1
    L += ["## 1. +3 s endpoint error by regime, all calibration windows (m, median / p90)\n",
          "| regime | n | share | stgat | cv | ctrv | plan | stgat better than best simple (share of windows) |",
          "|---|---|---|---|---|---|---|---|"]
    p1 = {}
    for g in REGIMES:
        m = P['reg'] == g
        if not m.any():
            continue
        e = {f: P['err'][f][m] for f in P['err']}
        best_simple = np.minimum(np.minimum(e['cv'], e['ctrv']), e['plan'])
        win = float((e['stgat'] < best_simple).mean())
        p1[g] = {'n': int(m.sum()), **{f: [float(np.median(v)), float(np.quantile(v, .9))] for f, v in e.items()}, 'stgat_wins': win}
        L.append(f"| {g} | {m.sum()} | {m.mean():.1%} | " + " | ".join(
            f"{np.median(e[f]):.2f} / {np.quantile(e[f], .9):.2f}" for f in ('stgat', 'cv', 'ctrv', 'plan')) + f" | {win:.0%} |")
    out['part1_forecast_error'] = p1
    # regime per goal (where do turn onsets exist)
    L += ["\nRegime share per calibration goal (windows):\n", "| goal | n | " + " | ".join(REGIMES) + " |",
          "|---|---|" + "---|" * len(REGIMES)]
    for g in sorted(set(P['goal'])):
        m = P['goal'] == g
        L.append(f"| {g} | {m.sum()} | " + " | ".join(f"{(P['reg'][m] == r).mean():.1%}" for r in REGIMES) + " |")
    # part 2
    reg_n = P['reg'][nom['idx']]
    L += ["\n## 2. Nominal windows (7209): where the 1% FAR budget goes\n",
          "Share of each regime's windows above the config's own 1% threshold (evidence variant; "
          "overall = 1% by construction), and P mean. Realized road departures in nominal windows: "
          f"{int(nom['label_road'].sum())}.\n",
          "| config | thr | " + " | ".join(f"{g} (n={(reg_n == g).sum()})" for g in REGIMES) + " |",
          "|---|---|" + "---|" * len(REGIMES)]
    p2 = {}
    for c in FA.CONFIGS:
        a = f'{c}|evidence'
        cells, d = [], {}
        for g in REGIMES:
            m = reg_n == g
            if not m.any():
                cells.append('-'); continue
            above = float((nom[a][m] > thr[a]).mean())
            share_of_alarms = float((nom[a][m] > thr[a]).sum() / max((nom[a] > thr[a]).sum(), 1))
            d[g] = {'above_thr': above, 'share_of_alarms': share_of_alarms, 'P_mean': float(nom[a][m].mean())}
            cells.append(f"{above:.1%} ({share_of_alarms:.0%} of alarms), P̄ {nom[a][m].mean():.3f}")
        p2[c] = d
        L.append(f"| {c} | {thr[a]:.2f} | " + " | ".join(cells) + " |")
    out['part2_nominal'] = p2
    # part 2b: 2a envelope quality (energy score) at +3 s on the same nominal windows
    print("part 2b: envelope energy score")
    EN = part_envelope(P, nom['idx'])
    L += ["\n## 2b. 2a envelope as a distribution: +3 s endpoint energy score (m, lower = better), nominal windows\n",
          "Counterfactual endpoint - truth = eps_j - e_now (recorded residual of a neighbour minus this window's residual), "
          "so a sharper, calibrated envelope needs residuals that are predictable from the key, not a small forecast error. "
          "Cells: ES mean / 90%-radius coverage / median 90% radius.\n",
          "| config | all | " + " | ".join(REGIMES) + " |", "|---|---|" + "---|" * len(REGIMES)]
    p2b = {}
    for c, v in EN.items():
        row, d = [], {}
        for g in ['all'] + REGIMES:
            m = np.ones(len(reg_n), bool) if g == 'all' else reg_n == g
            d[g] = {'es': float(v['es'][m].mean()), 'cov90': float(v['cov90'][m].mean()), 'r90_med': float(np.median(v['r90'][m]))}
            row.append(f"{d[g]['es']:.2f} / {d[g]['cov90']:.2f} / {d[g]['r90_med']:.1f}")
        p2b[c] = d
        L.append(f"| {c} | " + " | ".join(row) + " |")
    out['part2b_envelope'] = p2b
    # part 3
    print("part 3: fault trials")
    F = part_faults(thr)
    L += ["\n## 3. Fault windows by regime (truth path), evidence variant\n",
          "Windows up to the first departure (as in the ablation's Brier). pos = windows whose true path leaves the road within 3 s. "
          "AUROC only where both classes exist. Alarm share = share of windows above the 1% threshold on no-departure trials, in the fault period.\n"]
    p3 = {}
    for g in REGIMES:
        rows = []
        for c in FA.CONFIGS:
            a = f'{c}|evidence'
            pp, yy, al = [], [], []
            for r in F:
                keep = (r['t'] <= r['departure']) if r['departure'] is not None else np.ones(len(r['t']), bool)
                m = keep & (r['reg'] == g)
                pp.append(r['P'][a + '|road'][m]); yy.append(r['label_road'][m])
                if r['departure'] is None:
                    inf_ = np.array([any(w['start'] <= x <= w['end'] for w in r['fault_windows']) for x in r['t']])
                    mm = inf_ & (r['reg'] == g)
                    al.append(r['P'][a][mm] > thr[a])
            pp, yy = np.concatenate(pp), np.concatenate(yy)
            al = np.concatenate(al) if al else np.array([])
            auc = FA._auc(pp, yy)
            rows.append((c, len(yy), int(yy.sum()), brier(pp, yy), auc, float(al.mean()) if len(al) else None, len(al)))
        p3[g] = [dict(zip(['config', 'n', 'pos', 'brier', 'auroc', 'nodep_alarm_share', 'n_nodep'], x)) for x in rows]
        n, pos = rows[0][1], rows[0][2]
        L += [f"\n**{g}** — {n} windows, {pos} positive; no-departure fault windows {rows[0][6]}\n",
              "| config | Brier | AUROC | no-dep alarm share |", "|---|---|---|---|"]
        for c, _n, _p, b, auc, al, _na in rows:
            L.append(f"| {c} | {b if b is None else f'{b:.4f}'} | {'-' if auc is None else f'{auc:.3f}'} | "
                     f"{'-' if al is None else f'{al:.3f}'} |")
    out['part3_faults'] = p3
    # regime at departure time and at the stgat/h onset
    L += ["\nRegime of the truth path at the window just before each departure (t <= departure - 3 s .. departure):\n",
          "| trial | regimes in the 3 s before departure |", "|---|---|"]
    for r in F:
        if r['departure'] is None:
            continue
        m = (r['t'] >= r['departure'] - 3) & (r['t'] <= r['departure'])
        u, k = np.unique(r['reg'][m], return_counts=True)
        L.append(f"| {r['trial'][:45]} | " + ", ".join(f"{a} {b}" for a, b in zip(u, k)) + " |")
    # part 4
    L += ["\n## 4. Layer 1's role in the 2b result\n"]
    act = np.concatenate([r['tau'] > 0 for r in F])
    D = np.concatenate([r['D'] > 0 for r in F])
    L.append(f"2b-active fault windows: {act.sum()}; of these Layer 1 distrusts (D = 1): {(D & act).sum() / max(act.sum(), 1):.1%}; "
             f"active with D = 0 (moved by |delta| > nominal p99.9 alone): {(act & ~D).sum() / max(act.sum(), 1):.1%}.\n")
    L += ["| trial | stgat/h onset: D | cv/kin onset: D | 2b active at onset |", "|---|---|---|---|"]
    on = []
    for r in F:
        if r['departure'] is None:
            continue
        cells = []
        for c in ('stgat/h', 'cv/kin'):
            a = f'{c}|evidence'
            al = r['P'][a] > thr[a]
            eps = L2._alarm_episodes(r['t'], al, 1.0)
            live = [e for e in eps if e[0] <= r['departure'] and e[1] >= r['departure'] - 1.0]
            if live:
                i0 = int(np.argmin(np.abs(r['t'] - live[0][0])))
                cells.append((int(r['D'][i0] > 0), int(r['tau'][i0] > 0)))
            else:
                cells.append((None, None))
        on.append({'trial': r['trial'], 'stgat_h': cells[0], 'cv_kin': cells[1]})
        L.append(f"| {r['trial'][:45]} | {cells[0][0]} | {cells[1][0]} | {cells[0][1]} / {cells[1][1]} |")
    out['part4_layer1'] = {'active_windows': int(act.sum()), 'active_with_D': float((D & act).sum() / max(act.sum(), 1)),
                           'onsets': on}
    with open(os.path.join(OUT, 'regime_strata.json'), 'w') as f:
        json.dump(out, f, indent=2, default=lambda x: x.tolist() if hasattr(x, 'tolist') else str(x))
    with open(os.path.join(OUT, 'regime_strata.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
