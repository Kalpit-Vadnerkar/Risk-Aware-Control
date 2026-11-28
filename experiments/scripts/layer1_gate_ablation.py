#!/usr/bin/env python3
"""
Layer 1 gate ablation (2026-11-28), on the forecast-ablation data.

Question: is ST-GAT's Layer 1 WHEN signal what keeps the consequence alarm's
false alarms down and / or buys lead time, and is a learned WHEN signal
better than a non-learned one?

How the pipeline already uses Layer 1 (layer2_envelope.apply_estimator):
  moved = (D > 0) | (|Psi_hat| > gate_psi) | (|Y_hat| > gate_y)
  tau   = moved ? max(tau, DT) : 0
2b (evidence_bundle) only moves the counterfactuals while tau > 0, so Layer 1
is an OR-gate on the evidence path, next to the filter's own band gate
(q0.999 of the nominal estimate: 0.35 deg / 0.09 m). 2a (the nominal bundle)
and the alarm P > c are never gated.

Because evidence_bundle uses tau only as "tau > 0", P(evidence) at a window
is either P(2a) (not moved) or P(2a+2b forced on). The prepare stage
re-evaluates every window with tau forced > 0, consuming the random numbers
exactly as layer2_forecast_ablation.py does, so any activation rule X gives
  P_X = where(moved_X, P_forced, P_2a)
without new sampling. Activation rules:
  L1|band   the pipeline (must reproduce the cached P exactly)
  band      Layer 1 removed from 2b: the filter's band gate only
  always    2b always on
  cv|band   the non-learned CV WHEN signal in place of Layer 1
Alarm rules (threshold recalibrated per variant at 1% nominal FAR,
c = max(q99 on nominal, 0), as in the ablation):
  ungated   P > c
  gate:G    D_G > 0 and P > c          (G = a WHEN signal at its own operating point)
  gate5:G   same, G's CUSUM threshold loosened to flag 5% of nominal windows
  soft:G    P * clip(S_G / h_G, 0, 1) > c   (S = the CUSUM, h its threshold)
WHEN signals, all conformalized the same way as Layer 1 (per-channel
conformal p-values vs nominal, leave-one-trial-out on nominal; Bonferroni ->
bounded score u; capped CUSUM, kappa = q99 of u, h = lowest giving <= 6
distrust episodes per nominal hour; scan-count recovery):
  stgat      ST-GAT Layer 1 (all 11 channels; must reproduce the cached D)
  stgat_beh  ST-GAT behavioural channels only (lateral, heading, along, speed, TL)
  cv / ctrv  residual of a constant-velocity / constant-turn-rate extrapolation
             (lateral, heading, along; same "recent" construction)
  gaps       raw de-biased per-step consistency gaps (pose - vehicle yaw rate,
             along and lateral speed), 0.5 s trailing mean: non-learned
             counterpart of the consistency heads
  cv+gaps    both
Manifested (three-tier scoring): true heading or lateral error (AWSIM) outside
the nominal p99 band of the same quantity on the calibration trials.

Stages:
  prepare --part nominal                 forced-2b nominal P + WHEN channels -> cache/nominal.npz
  prepare --part faults [--trials ...]   per trial -> cache/faults/<trial>.pkl
  report                                 summary.md / summary.json / nominal_tail.csv

Usage (ROS + Autoware + venv, STGAT_GRAPH_FRAME=ego_v6, PYTHONPATH=$PWD):
  python3 experiments/scripts/layer1_gate_ablation.py --stage prepare --part nominal
  python3 experiments/scripts/layer1_gate_ablation.py --stage prepare --part faults --trials imu_stuck
  python3 experiments/scripts/layer1_gate_ablation.py --stage report
"""

import argparse
import csv
import glob
import json
import math
import os
import pickle
import sys
import time

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import layer2_forecast_ablation as FA  # noqa: E402
import layer2_envelope as LE  # noqa: E402
from layer2_envelope import L2, cfg, DT, R_POS  # noqa: E402
import residual_triangle_check as RTC  # noqa: E402
from conformal_horizon_calibration import _trial_ids_for  # noqa: E402
from trials import fault_campaigns, find_nominal_run  # noqa: E402

OUT_DIR = os.path.join(cfg.ANALYSIS_ROOT, 'layer1_gate_ablation')
WHEN = ['stgat', 'stgat_beh', 'cv', 'ctrv', 'gaps', 'cv+gaps']
ACTS = ['L1|band', 'band', 'always', 'cv|band']
BEH_COLS = [5, 6, 7, 8, 9, 10]          # LE.CHANNEL_NAMES: lateral .. tl_confidence
TAIL_CONFIGS = ['stgat/h', 'cv/h', 'cv/kin', 'ctrv/h']


# ── WHEN channels ───────────────────────────────────────────────────────────

def extrap_channels(seqs, mu, prev_ok):
    """|recent| lateral, heading, along residual of an extrapolation forecast mu
    (normalised offsets, like the ST-GAT mean), same construction as Layer 1."""
    lat, along, head = RTC.residual_components(seqs, mu)
    K = LE.K_RECENT_BEH
    return np.stack([np.abs(LE.recent_at(lat, prev_ok, K)), np.abs(LE.recent_at(head, prev_ok, K)),
                     np.abs(LE.recent_at(along, prev_ok, K))], 1)


def gap_channels(g, t):
    """|0.5 s trailing mean| of the de-biased per-step gaps (yaw rate, along, lateral);
    restarts after a time gap > 1 s. NaN where fewer than 3 valid steps."""
    n = len(t)
    out = np.full((n, 3), np.nan)
    for i in range(n):
        j0 = i
        while j0 > 0 and i - j0 < 4 and t[j0] - t[j0 - 1] <= 1.0:
            j0 -= 1
        w = g[j0:i + 1]
        ok = np.isfinite(w).all(1)
        if ok.sum() >= 3:
            out[i] = np.abs(w[ok].mean(0))
    return out


def window_mus_batch(seqs):
    return (np.array([FA.forecast_cv(s) for s in seqs]), np.array([FA.forecast_ctrv(s) for s in seqs]))


# ── prepare ─────────────────────────────────────────────────────────────────

def prepare_nominal(args, ctx):
    model, device, map_data, drivable, pool, fpool = ctx
    trial, t_all, seqs = pool['trial'], pool['t_all'], pool['seqs']
    N = len(trial)
    # ST-GAT Layer 1 channels (recomputed from the same inference cache build_pool used)
    cache = os.path.join(args.output_dir, f"cal_pool_{int(os.path.getmtime(args.model))}.npz")
    z = np.load(cache, allow_pickle=True)
    inf = {k: z[k] for k in z.files}
    prev_ok = RTC.prev_ok_from_trial(trial)
    _e, Xst = LE._layer1_raw(inf, seqs, prev_ok)
    del inf, z
    Xcv = extrap_channels(seqs, fpool['fp']['cv']['mu'], prev_ok)
    Xctrv = extrap_channels(seqs, fpool['fp']['ctrv']['mu'], prev_ok)
    G, _RH, _ZA, _NV, TRUE = LE.step_inputs(trial, args)
    v_all = pool['v']
    moving = v_all > 1.0
    Gd = np.zeros_like(G)
    for tid in np.unique(trial):
        m = trial == tid
        Gd[m] = G[m] - G[moving & ~m].mean(0)
    Xgap = np.zeros((N, 3))
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        Xgap[m] = gap_channels(Gd[m], t_all[m])
    print(f"  nominal channels: stgat {Xst.shape}, cv {Xcv.shape}, gaps NaN {np.isnan(Xgap).mean():.1%}", flush=True)
    # forced-2b evaluation (same random numbers as the ablation's nominal shard 0 of 1)
    ev_f = dict(pool['ev'])
    ev_f['tau'] = np.maximum(ev_f['tau'], DT)
    rng = np.random.default_rng(args.seed)
    idx = np.arange(0, N, args.nominal_stride)
    if args.limit:
        idx = idx[:args.limit]
    res = {}
    t0 = time.time()
    for n, i in enumerate(idx):
        seq = seqs[i]
        mus = FA.window_mus(seq, pool['pos_mean'][i], fpool['fp']['plan']['mu'][i])
        out = FA.evaluate_all(seq, mus, FA.window_keys(seq, pool['h'][i], fpool), pool, fpool, ev_f, i,
                              drivable, map_data, rng, args, exclude_trial=trial[i])
        for k, x in out.items():
            res.setdefault(k, []).append(x)
        if (n + 1) % 1000 == 0:
            print(f"  forced nominal {n + 1}/{len(idx)} ({(time.time() - t0) / (n + 1):.3f} s/window)", flush=True)
    # tail metadata at the scored windows
    _, files = _trial_ids_for(cfg.CAL_DIR)
    names = np.array([f[:-4] for f in files])
    goals = np.array([os.path.basename(os.path.dirname(find_nominal_run(nm) or '/x/unknown/x')) for nm in names])
    ref = np.array([L2._ref(seqs[i]) for i in idx])
    kin = np.array([FA.kin_feature(seqs[i]) for i in idx])
    yaw = np.array([seqs[i]['past'][-1]['yaw'] for i in idx])
    sdf = drivable.signed_distance(ref[:, 0], ref[:, 1])
    inter_in, inter_15, turn_dir = intersection_info(map_data, ref)
    np.savez(os.path.join(args.out_dir, 'cache', 'nominal.npz'),
             trial=trial, t_all=t_all, v=v_all, D=pool['ev']['D'], S=pool['ev']['S'], u=pool['ev']['u'],
             Psi=pool['ev']['Psi'], Y=pool['ev']['Y'], tau=pool['ev']['tau'],
             step_gate=np.array(pool['cal']['step_gate']), h_stgat=pool['cal']['h'], kappa_stgat=pool['cal']['kappa'],
             n_off_stgat=pool['cal']['n_off'],
             Xst=Xst, Xcv=Xcv, Xctrv=Xctrv, Xgap=Xgap, true=TRUE, idx=idx, names=names, goals=goals,
             ref=ref, kin=kin, yaw=yaw, road_margin=L2.margin_lib.road_margin(sdf),
             inter_in=inter_in, inter_15=inter_15, turn_dir=turn_dir,
             **{f'F::{k}': np.array(v) for k, v in res.items()})
    print(f"nominal prepared: {len(idx)} windows forced in {time.time() - t0:.0f} s", flush=True)


def intersection_info(map_data, xy):
    """Per point: inside an intersection lanelet (one with a turn_direction
    attribute), within 15 m of one, and that lanelet's turn_direction."""
    import lanelet2
    n = len(xy)
    inside, near, td = np.zeros(n, bool), np.zeros(n, bool), np.array([''] * n, dtype=object)
    for k, (x, y) in enumerate(xy):
        hits = lanelet2.geometry.findWithin2d(map_data.laneletLayer, lanelet2.core.BasicPoint2d(float(x), float(y)), 15.0)
        for d, ll in hits:
            if 'turn_direction' in ll.attributes:
                near[k] = True
                if d <= 0.0:
                    inside[k] = True
                    td[k] = ll.attributes['turn_direction']
    return inside, near, td.astype(str)


def prepare_faults(args, ctx):
    model, device, map_data, drivable, pool, fpool = ctx
    from st_gat.pipeline.State_Estimator.MapProcessor import MapProcessor
    from st_gat.pipeline.sequence_builder import SequenceBuilder
    builder = SequenceBuilder(MapProcessor(cfg.MAP_FILE).map_data, route=[])
    od = os.path.join(args.out_dir, 'cache', 'faults')
    os.makedirs(od, exist_ok=True)
    for run_dir in L2._fault_trials(fault_campaigns()):
        rel = os.path.relpath(run_dir, L2.DATA_DIR)
        if args.trials and not any(rel.startswith(x) for x in args.trials):
            continue
        outp = os.path.join(od, rel.replace('/', '__') + '.pkl')
        if os.path.exists(outp) and not args.overwrite:
            print(f"[{rel}] exists, skipping")
            continue
        print(f"\n[{rel}]", flush=True)
        t0 = time.time()
        tr = LE.process_trial(run_dir, model, device, pool, builder, args)
        if tr is None:
            with open(outp, 'wb') as f:
                pickle.dump({'trial': rel, 'skipped': True}, f)
            continue
        g = LE.ground_truth(tr, drivable)
        seqs, t = tr['seqs'], tr['t']
        prev_ok = RTC.prev_ok_from_time(t)
        mcv, mctrv = window_mus_batch(seqs)
        Xcv, Xctrv = extrap_channels(seqs, mcv, prev_ok), extrap_channels(seqs, mctrv, prev_ok)
        Xgap = gap_channels(tr['gap'], t) if tr['gap'] is not None else np.full((len(t), 3), np.nan)
        ev_f = dict(tr['ev'])
        ev_f['tau'] = np.maximum(ev_f['tau'], DT)
        rng = np.random.default_rng(args.seed)
        idx = np.arange(0, len(seqs), args.fault_stride)
        mu_plan, _pinfo = FA.plan_series(os.path.join(run_dir, 'rosbag'), t[idx] + tr['t0'], [seqs[i] for i in idx])
        res = {}
        for r, i in enumerate(idx):
            seq = seqs[i]
            mus = FA.window_mus(seq, tr['inf']['pos_mean'][i], mu_plan[r])
            out = FA.evaluate_all(seq, mus, FA.window_keys(seq, tr['inf']['h'][i], fpool), pool, fpool, ev_f, i,
                                  drivable, map_data, rng, args)
            for k, x in out.items():
                res.setdefault(k, []).append(x)
        ev = tr['ev']
        rec = {'trial': rel, 't': t, 'idx': idx, 'D': ev['D'], 'S': ev['S'], 'u': ev['u'], 'Psi': ev['Psi'],
               'Y': ev['Y'], 'tau': ev['tau'], 'Xst': tr['Xch'], 'Xcv': Xcv, 'Xctrv': Xctrv, 'Xgap': Xgap,
               'true_psi': g['true_psi'], 'true_lat': g['true_lat'], 'departure': g['departure'],
               'fault_windows': tr['fault_windows'], 'F': {k: np.array(v) for k, v in res.items()}}
        with open(outp, 'wb') as f:
            pickle.dump(rec, f)
        print(f"  {len(idx)} windows in {time.time() - t0:.0f} s; departure {g['departure']}", flush=True)


# ── WHEN calibration (exactly as build_pool does for Layer 1) ───────────────

def calibrate_when(X, trial, t_all, args):
    ref_all = [np.sort(X[~np.isnan(X[:, c]), c]) for c in range(X.shape[1])]
    Pn = np.ones_like(X)
    for tid in np.unique(trial):
        m = trial == tid
        ref_loo = [np.sort(X[(~m) & ~np.isnan(X[:, c]), c]) for c in range(X.shape[1])]
        Pn[m] = LE.pvalues(X[m], ref_loo)
    u, pc = LE.combined_score(Pn)
    flag = (pc < LE.ALPHA_FLAG).astype(float)
    cal = {'ref': ref_all, 'kappa': float(np.quantile(u, args.kappa_q))}
    S_by = {tid: LE.capped_cusum(t_all[trial == tid], u[trial == tid], cal['kappa'], np.inf) for tid in np.unique(trial)}
    hours = len(trial) * DT / 3600
    S_unc = np.concatenate(list(S_by.values()))
    cal['h'] = float(np.quantile(S_unc, 0.9999))
    for q in np.linspace(0.95, 0.9999, 200):
        h = float(np.quantile(S_unc, q))
        if h <= 0:
            continue
        eps = sum(len(L2._alarm_episodes(t_all[trial == tid], S_by[tid] > h, LE.RECOVERY_W_S)) for tid in S_by)
        if eps / hours <= args.max_episodes_per_hour:
            cal['h'] = h
            break
    cal['cap'] = 2.0 * cal['h']
    Nall = np.concatenate([LE.scan_count(t_all[trial == tid], flag[trial == tid]) for tid in np.unique(trial)])
    cal['n_off'] = float(np.quantile(Nall, 0.95))
    cal['S_unc'] = S_unc
    return cal, u, flag


def run_when(t, u, flag, cal, base_cal, h=None):
    c = dict(base_cal)
    c.update({k: cal[k] for k in ('kappa', 'n_off')})
    c['h'] = cal['h'] if h is None else h
    c['cap'] = 2.0 * c['h']
    n = len(t)
    o = LE.evidence_state(t, u, flag, np.zeros((n, 5)), np.zeros(n), c, None)
    return o['D'], o['S'], c['h']


BASE_CAL = {'int_ch': (2, 3, 4), 'bands': {'tau': np.array([1.0]), 'Psi': np.array([1e9]), 'X': np.array([1e9]),
                                            'Y': np.array([1e9])}}


def nominal_D(trial, t_all, u, flag, cal, h=None):
    D, S = np.zeros(len(trial)), np.zeros(len(trial))
    hh = None
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        D[m], S[m], hh = run_when(t_all[m], u[m], flag[m], cal, BASE_CAL, h)
    return D, S, hh


def h_for_rate(trial, t_all, u, flag, cal, rate):
    """Lower the CUSUM threshold until the nominal distrust share reaches rate (bisection on quantiles)."""
    lo, hi = 0.5, 0.99999
    best = cal['h']
    for _ in range(18):
        q = 0.5 * (lo + hi)
        h = max(float(np.quantile(cal['S_unc'], q)), 1e-6)
        r = nominal_D(trial, t_all, u, flag, cal, h)[0].mean()
        if r > rate:
            lo = q
        else:
            hi, best = q, h
    return best


def fault_pvals(X, cal):
    P = LE.pvalues(X, cal['ref'])
    u, pc = LE.combined_score(P)
    return u, (pc < LE.ALPHA_FLAG).astype(float)


# ── scoring ─────────────────────────────────────────────────────────────────

def score_alarm(t, a, fault_windows, dep, gap):
    """layer2_envelope.summarize for one boolean alarm series."""
    fs = min((w['start'] for w in fault_windows), default=None)
    pre = t < (fs if fs is not None else np.inf)
    inf_ = np.array([any(w['start'] <= x <= w['end'] for w in fault_windows) for x in t])
    eps = L2._alarm_episodes(t, a, gap)
    d = {'pre': float(a[pre].mean()) if pre.any() else None,
         'in_fault': float(a[inf_].mean()) if inf_.any() else None, 'lead': None, 'inf_mask': inf_, 'fs': fs}
    if dep is not None and fs is not None:
        live = [(a0, a1) for (a0, a1) in eps if a0 <= dep and a1 >= dep - gap]
        d['lead'] = float(dep - live[0][0]) if live else None
    return d


def brier(p, y):
    return float(np.mean((p - y) ** 2)) if len(y) else None


def row_metrics(name, nom_score, fault_scores, fault_proad, nom_proad, nom_lab, faults, thr, args, man):
    """nom_score / fault_scores: the alarm score (alarm = score > thr)."""
    far = float((nom_score > thr).mean())
    dep, nodep, mani = [], [], []
    pf, yf = [], []
    for r, sc, pr in zip(faults, fault_scores, fault_proad):
        t = r['t'][r['idx']]
        a = sc > thr
        s = score_alarm(t, a, r['fault_windows'], r['departure'], args.alarm_gap_s)
        if r['departure'] is not None:
            dep.append((r['trial'], s['lead']))
        else:
            nodep.append((r['trial'], s['in_fault'] or 0.0))
        # manifested: in-fault windows with the true error outside the nominal p99 band
        mf = man[r['trial']] & s['inf_mask']
        if mf.any():
            tm = t[mf][0]
            fa = t[a & s['inf_mask']]
            mani.append({'trial': r['trial'], 'hit': bool((a & mf).any()),
                         'latency': float(fa[0] - tm) if len(fa) else None,
                         'recall_win': float(a[mf].mean()),
                         'nonman_rate': float(a[s['inf_mask'] & ~mf].mean()) if (s['inf_mask'] & ~mf).any() else None})
        keep = (t <= r['departure']) if r['departure'] is not None else np.ones(len(t), bool)
        pf.append(pr[keep])
        yf.append(r['label_road'][keep])
    leads = [x for _, x in dep if x is not None]
    infa = [x for _, x in nodep]
    pf, yf = np.concatenate(pf), np.concatenate(yf)
    lat = [m['latency'] for m in mani if m['latency'] is not None]
    return {'name': name, 'threshold': float(thr), 'nominal_far': far, 'caught': len(leads), 'n_dep': len(dep),
            'lead_min': min(leads) if leads else None, 'lead_median': float(np.median(leads)) if leads else None,
            'lead_max': max(leads) if leads else None,
            'missed': [tr for tr, x in dep if x is None], 'leads': dict(dep),
            'nodep_in_alarm_max': max(infa) if infa else None, 'nodep_in_alarm_median': float(np.median(infa)) if infa else None,
            'nodep_in_alarm_mean': float(np.mean(infa)) if infa else None, 'nodep_in_alarm': dict(nodep),
            'brier_all': brier(np.r_[nom_proad, pf], np.r_[nom_lab, yf]) if nom_proad is not None else None,
            'manifested_trials': len(mani), 'manifested_hit': sum(m['hit'] for m in mani),
            'manifested_latency_median': float(np.median(lat)) if lat else None,
            'manifested_recall_win': float(np.mean([m['recall_win'] for m in mani])) if mani else None,
            'nonmanifested_alarm_rate': float(np.nanmean([m['nonman_rate'] for m in mani if m['nonman_rate'] is not None]))
            if any(m['nonman_rate'] is not None for m in mani) else None}


def thr_at(score, far):
    return max(float(np.quantile(score, 1 - far)), 0.0)


def report(args):
    cdir = os.path.join(args.out_dir, 'cache')
    Z = np.load(os.path.join(cdir, 'nominal.npz'), allow_pickle=True)
    nomc = {k: Z[k] for k in Z.files}
    A = np.load(os.path.join(FA.OUT_DIR, 'nominal_0.npz'))
    abl = {k: A[k] for k in A.files}
    idx = abl['idx']
    assert np.array_equal(idx, nomc['idx']), 'nominal windows differ from the ablation'
    trial, t_all = nomc['trial'], nomc['t_all']
    faults = []
    for p in sorted(glob.glob(os.path.join(cdir, 'faults', '*.pkl'))):
        with open(p, 'rb') as f:
            r = pickle.load(f)
        if r.get('skipped'):
            continue
        with open(os.path.join(FA.OUT_DIR, 'faults', os.path.basename(p)), 'rb') as f:
            a = pickle.load(f)
        assert np.allclose(a['t'], r['t'][r['idx']]), r['trial']
        r['A'] = a['P']
        r['label_road'] = a['label_road']
        r['D_abl'] = a['D']
        r['tau_abl'] = a['tau']
        faults.append(r)
    print(f"{len(idx)} nominal windows, {len(faults)} fault trials")
    checks = {}
    # ── reproduction 1: ST-GAT Layer 1 D from my calibration == the pipeline's D
    gate_psi, gate_y = nomc['step_gate']
    Xn = {'stgat': nomc['Xst'], 'stgat_beh': nomc['Xst'][:, BEH_COLS], 'cv': nomc['Xcv'], 'ctrv': nomc['Xctrv'],
          'gaps': nomc['Xgap'], 'cv+gaps': np.concatenate([nomc['Xcv'], nomc['Xgap']], 1)}
    Xf = lambda r, w: {'stgat': r['Xst'], 'stgat_beh': r['Xst'][:, BEH_COLS], 'cv': r['Xcv'], 'ctrv': r['Xctrv'],
                       'gaps': r['Xgap'], 'cv+gaps': np.concatenate([r['Xcv'], r['Xgap']], 1)}[w]
    W = {}
    for w in WHEN:
        cal, u, flag = calibrate_when(Xn[w], trial, t_all, args)
        Dn, Sn, h = nominal_D(trial, t_all, u, flag, cal)
        h5 = h_for_rate(trial, t_all, u, flag, cal, 0.05)
        D5n, _S5, _ = nominal_D(trial, t_all, u, flag, cal, h5)
        fd = []
        for r in faults:
            uf, ff = fault_pvals(Xf(r, w), cal)
            D, S, _ = run_when(r['t'], uf, ff, cal, BASE_CAL)
            D5, _, _ = run_when(r['t'], uf, ff, cal, BASE_CAL, h5)
            fd.append({'D': D, 'S': S, 'D5': D5, 'u': uf})
        W[w] = {'cal': {k: cal[k] for k in ('kappa', 'h', 'n_off')}, 'h5': h5, 'Dn': Dn, 'Sn': Sn, 'D5n': D5n, 'f': fd,
                'nominal_rate': float(Dn.mean()), 'nominal_rate5': float(D5n.mean()),
                'episodes_per_h': sum(len(L2._alarm_episodes(t_all[trial == tid], Dn[trial == tid] > 0, 1.0))
                                      for tid in np.unique(trial)) / (len(trial) * DT / 3600)}
        print(f"  WHEN {w:<9} kappa {cal['kappa']:.2f} h {cal['h']:.2f} n_off {cal['n_off']:.0f}: nominal distrust "
              f"{Dn.mean():.2%} ({W[w]['episodes_per_h']:.1f} ep/h); 5% gate h {h5:.2f} -> {D5n.mean():.2%}", flush=True)
    st = W['stgat']
    checks['stgat_kappa_h'] = (st['cal']['kappa'], st['cal']['h'], float(nomc['kappa_stgat']), float(nomc['h_stgat']))
    checks['stgat_D_nominal_mismatch'] = float(((st['Dn'] > 0) != (nomc['D'] > 0)).mean())
    checks['stgat_D_fault_mismatch'] = float(np.mean(np.concatenate(
        [(fd['D'][r['idx']] > 0) != (r['D_abl'] > 0) for fd, r in zip(st['f'], faults)])))
    print(f"  check: stgat kappa/h {checks['stgat_kappa_h']}, D mismatch nominal {checks['stgat_D_nominal_mismatch']:.4%}, "
          f"faults {checks['stgat_D_fault_mismatch']:.4%}")
    # ── activation rules -> P
    band_n = (np.abs(nomc['Psi']) > gate_psi) | (np.abs(nomc['Y']) > gate_y)
    def moved(rule, Dst, Dcv, band):
        return {'L1|band': (Dst > 0) | band, 'band': band, 'always': np.ones_like(band),
                'cv|band': (Dcv > 0) | band}[rule]
    configs = FA.CONFIGS
    PN, PF = {}, {}                  # (config, act) -> nominal P / [fault P], and |road
    dev_rep = []
    for c in configs:
        for act in ACTS:
            mn = moved(act, nomc['D'][idx], W['cv']['Dn'][idx], band_n[idx])
            for suf in ('', '|road'):
                PN[(c, act, suf)] = np.where(mn, nomc[f'F::{c}|evidence{suf}'], abl[f'{c}|nominal{suf}'])
            for suf in ('', '|road'):
                lst = []
                for r, fcv in zip(faults, W['cv']['f']):
                    ii = r['idx']
                    bf = (np.abs(r['Psi'][ii]) > gate_psi) | (np.abs(r['Y'][ii]) > gate_y)
                    mf = moved(act, r['D'][ii], fcv['D'][ii], bf)
                    lst.append(np.where(mf, r['F'][f'{c}|evidence{suf}'], r['A'][f'{c}|nominal{suf}']))
                PF[(c, act, suf)] = lst
            if act == 'L1|band':
                dn = np.abs(PN[(c, act, '')] - abl[f'{c}|evidence']).max()
                df = max(np.abs(p - r['A'][f'{c}|evidence']).max() for p, r in zip(PF[(c, act, '')], faults))
                dev_rep.append((c, float(dn), float(df)))
    checks['P_reproduction_maxdev'] = dev_rep
    print("  check: pipeline P rebuilt from forced/2a vs cached, max |dP| (nominal, faults):",
          ', '.join(f"{c} {a:.3g}/{b:.3g}" for c, a, b in dev_rep))
    # manifested label
    tru = nomc['true']
    b_psi, b_lat = float(np.quantile(np.abs(tru[:, 0]), .99)), float(np.quantile(np.abs(tru[:, 2]), .99))
    man = {r['trial']: (np.abs(r['true_psi'][r['idx']]) > b_psi) | (np.abs(r['true_lat'][r['idx']]) > b_lat) for r in faults}
    pre_man = np.mean(np.concatenate([man[r['trial']][r['t'][r['idx']] < min(w['start'] for w in r['fault_windows'])]
                                      for r in faults]))
    checks['manifest_band'] = {'psi_deg': math.degrees(b_psi), 'lat_m': b_lat, 'pre_fault_manifested_rate': float(pre_man)}
    print(f"  manifested band: |psi| > {math.degrees(b_psi):.2f} deg or |lat| > {b_lat:.2f} m; pre-fault rate {pre_man:.2%}")
    nom_lab = abl['label_road']
    rows = {}
    # ── detectors alone
    for w in WHEN:
        for tag, kn, kf in (('op', 'Dn', 'D'), ('5%', 'D5n', 'D5')):
            sn = W[w][kn][idx].astype(float)
            sf = [fd[kf][r['idx']].astype(float) for fd, r in zip(W[w]['f'], faults)]
            rows[f'detector|{w}@{tag}'] = row_metrics(f'{w}@{tag}', sn, sf, sf, sn, nom_lab, faults, 0.5, args, man)
            rows[f'detector|{w}@{tag}']['brier_all'] = None     # a binary flag is not a probability of departure
    # ── consequence variants
    for c in configs:
        for act in ACTS:
            pn, pf = PN[(c, act, '')], PF[(c, act, '')]
            pnr, pfr = PN[(c, act, '|road')], PF[(c, act, '|road')]
            key = f'{c}|{act}'
            thr = thr_at(pn, args.far)
            rows[f'{key}|ungated'] = row_metrics(f'{key}|ungated', pn, pf, pfr, pnr, nom_lab, faults, thr, args, man)
            for w in WHEN:
                if act != 'L1|band' and w not in ('stgat', 'cv'):
                    continue
                for gk, gn, gf in (('gate', 'Dn', 'D'), ('gate5', 'D5n', 'D5')):
                    Gn = W[w][gn][idx] > 0
                    Gf = [fd[gf][r['idx']] > 0 for fd, r in zip(W[w]['f'], faults)]
                    sn = np.where(Gn, pn, -1.0)
                    sf = [np.where(g, p, -1.0) for g, p in zip(Gf, pf)]
                    thr = thr_at(sn, args.far)
                    rows[f'{key}|{gk}:{w}'] = row_metrics(f'{key}|{gk}:{w}', sn, sf, [p * g for p, g in zip(pfr, Gf)],
                                                          pnr * Gn, nom_lab, faults, thr, args, man)
                    if gk == 'gate':
                        # same gate, the UNGATED threshold: does gating remove any alarm at a fixed c?
                        cu = rows[f'{key}|ungated']['threshold']
                        rows[f'{key}|gate@cu:{w}'] = row_metrics(f'{key}|gate@cu:{w}', sn, sf, [p * g for p, g in zip(pfr, Gf)],
                                                                 pnr * Gn, nom_lab, faults, cu, args, man)
                h = W[w]['cal']['h']
                gn_ = np.clip(W[w]['Sn'][idx] / h, 0, 1)
                gf_ = [np.clip(fd['S'][r['idx']] / h, 0, 1) for fd, r in zip(W[w]['f'], faults)]
                sn = pn * gn_
                sf = [p * g for p, g in zip(pf, gf_)]
                thr = thr_at(sn, args.far)
                rows[f'{key}|soft:{w}'] = row_metrics(f'{key}|soft:{w}', sn, sf, [p * g for p, g in zip(pfr, gf_)],
                                                      pnr * gn_, nom_lab, faults, thr, args, man)
            # ungated at the realized FAR of the ST-GAT hard gate (is it the gate or just a lower FAR?)
            if act == 'L1|band':
                fg = rows[f'{key}|gate:stgat']['nominal_far']
                thr = max(float(np.quantile(pn, 1 - fg)), 0.0) if fg > 0 else float(pn.max())
                rows[f'{key}|ungated@gateFAR'] = row_metrics(f'{key}|ungated@FAR{fg:.4f}', pn, pf, pfr, pnr, nom_lab,
                                                             faults, thr, args, man)
    # reproduction vs the ablation summary
    with open(os.path.join(FA.OUT_DIR, 'ablation_summary.json')) as f:
        AS = json.load(f)['table']
    rep = {}
    for c in configs:
        a, b = AS[f'{c}|evidence'], rows[f'{c}|L1|band|ungated']
        rep[c] = {'thr': (a['threshold'], b['threshold']), 'caught': (a['caught'], b['caught']),
                  'lead_median': (a['lead_median'], b['lead_median']),
                  'nodep_max': (a['nodep_in_alarm_max'], b['nodep_in_alarm_max']), 'brier': (a['brier_all'], b['brier_all'])}
        ok = (abs(a['threshold'] - b['threshold']) < 1e-9 and a['caught'] == b['caught'] and
              abs((a['lead_median'] or 0) - (b['lead_median'] or 0)) < 1e-9 and
              abs(a['nodep_in_alarm_max'] - b['nodep_in_alarm_max']) < 1e-9 and abs(a['brier_all'] - b['brier_all']) < 1e-9)
        rep[c]['match'] = ok
    checks['ablation_reproduction'] = rep
    print("  check: ablation rows reproduced:", {c: v['match'] for c, v in rep.items()})
    tail = tail_table(args, nomc, abl, idx)
    out = {'n_nominal_windows': int(len(idx)), 'n_fault_trials': len(faults), 'far': args.far, 'checks': checks,
           'when': {w: {k: W[w][k] for k in ('cal', 'h5', 'nominal_rate', 'nominal_rate5', 'episodes_per_h')} for w in WHEN},
           'rows': rows, 'tail_summary': tail}
    with open(os.path.join(args.out_dir, 'summary.json'), 'w') as f:
        json.dump(out, f, indent=1, default=float)
    write_md(args, out)


# ── nominal tail diagnosis ──────────────────────────────────────────────────

def tail_table(args, nomc, abl, idx):
    trial = nomc['trial'][idx]
    names, goals = nomc['names'], nomc['goals']
    kin = nomc['kin']
    speed, wrate, c1, c2 = kin[:, 0], kin[:, 1], kin[:, 2], kin[:, 3]
    curv = np.maximum(np.abs(c1), np.abs(c2))
    turning = np.abs(wrate) > 0.1
    turn_ahead = curv > 0.02
    geom = np.where(turning, 'turning', np.where(turn_ahead, 'turn_ahead', 'straight'))
    rows = []
    summ = {}
    base = {'n': int(len(idx)), 'turning': float(turning.mean()), 'turn_ahead_only': float((turn_ahead & ~turning).mean()),
            'straight': float((geom == 'straight').mean()), 'in_intersection': float(nomc['inter_in'].mean()),
            'within_15m_intersection': float(nomc['inter_15'].mean()),
            'road_margin_median': float(np.median(nomc['road_margin'])), 'speed_median': float(np.median(speed))}
    summ['base_rates'] = base
    top_sets = {}
    for c in TAIL_CONFIGS:
        p = abl[f'{c}|evidence']
        thr = max(float(np.quantile(p, .99)), 0.0)
        top = np.where(p >= thr)[0] if (p >= thr).mean() <= 0.02 else np.argsort(-p)[:int(round(0.01 * len(p)))]
        top = top[np.argsort(-p[top])]
        top_sets[c] = set(top.tolist())
        tg = geom[top]
        eps = 0
        for tid in np.unique(trial[top]):
            tt = np.sort(nomc['t_all'][idx][top][trial[top] == tid])
            eps += 1 + int((np.diff(tt) > 1.0).sum())
        g, cnt = np.unique(goals[trial[top]], return_counts=True)
        summ[c] = {'threshold': thr, 'n_top': int(len(top)), 'episodes': eps,
                   'turning': float((tg == 'turning').mean()), 'turn_ahead_only': float((tg == 'turn_ahead').mean()),
                   'straight': float((tg == 'straight').mean()),
                   'in_intersection': float(nomc['inter_in'][top].mean()),
                   'within_15m_intersection': float(nomc['inter_15'][top].mean()),
                   'road_margin_median': float(np.median(nomc['road_margin'][top])),
                   'speed_median': float(np.median(speed[top])),
                   'realized_departure': float(abl['label_road'][top].mean()),
                   'turn_dir': {k: int(v) for k, v in zip(*np.unique(nomc['turn_dir'][top], return_counts=True))},
                   'goals': {k: int(v) for k, v in zip(g, cnt)}}
        for rk, k in enumerate(top):
            i = idx[k]
            rows.append({'config': c, 'rank': rk + 1, 'P': float(p[k]), 'P_road': float(abl[f'{c}|evidence|road'][k]),
                         'P_stgat_h': float(abl['stgat/h|evidence'][k]), 'P_cv_h': float(abl['cv/h|evidence'][k]),
                         'P_cv_kin': float(abl['cv/kin|evidence'][k]),
                         'goal': goals[trial[k]], 'trial': names[trial[k]], 't_s': round(float(nomc['t_all'][i]), 1),
                         'x': round(float(nomc['ref'][k, 0]), 1), 'y': round(float(nomc['ref'][k, 1]), 1),
                         'yaw_deg': round(math.degrees(float(nomc['yaw'][k])), 1), 'speed_mps': round(float(speed[k]), 2),
                         'yaw_rate_rps': round(float(wrate[k]), 3), 'route_curv_0_15': round(float(c1[k]), 4),
                         'route_curv_15_45': round(float(c2[k]), 4), 'geometry': geom[k],
                         'in_intersection': bool(nomc['inter_in'][k]), 'within_15m_intersection': bool(nomc['inter_15'][k]),
                         'turn_direction': nomc['turn_dir'][k], 'road_margin_m': round(float(nomc['road_margin'][k]), 2),
                         'realized_departure': int(abl['label_road'][k]), 'L1_distrust': int(nomc['D'][i] > 0),
                         'twob_moved': int(nomc['tau'][i] > 0)})
    a, b = top_sets['stgat/h'], top_sets['cv/h']
    summ['overlap_stgat_cv'] = {'stgat_only': len(a - b), 'cv_only': len(b - a), 'both': len(a & b)}
    summ['stgat_top_L1_distrust'] = float(np.mean([r['L1_distrust'] for r in rows if r['config'] == 'stgat/h']))
    summ['stgat_top_2b_moved'] = float(np.mean([r['twob_moved'] for r in rows if r['config'] == 'stgat/h']))
    with open(os.path.join(args.out_dir, 'nominal_tail.csv'), 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        wr.writeheader()
        wr.writerows(rows)
    # location clusters (20 m grid) for stgat/h
    cl = {}
    for r in rows:
        if r['config'] != 'stgat/h':
            continue
        key = (r['goal'], round(r['x'] / 20) * 20, round(r['y'] / 20) * 20)
        cl.setdefault(key, []).append(r)
    summ['stgat_clusters'] = sorted([{'goal': k[0], 'x': k[1], 'y': k[2], 'n': len(v),
                                      'trials': len({r['trial'] for r in v}), 'geometry': max(set(r['geometry'] for r in v),
                                                                                             key=[r['geometry'] for r in v].count),
                                      'in_intersection': float(np.mean([r['in_intersection'] for r in v])),
                                      'turn_direction': max(set(r['turn_direction'] for r in v), key=[r['turn_direction'] for r in v].count),
                                      'P_stgat_mean': float(np.mean([r['P_stgat_h'] for r in v])),
                                      'P_cv_mean': float(np.mean([r['P_cv_h'] for r in v]))}
                                     for k, v in cl.items()], key=lambda d: -d['n'])
    return summ


# ── markdown ────────────────────────────────────────────────────────────────

def _f(x, fmt='{:.2f}'):
    return '-' if x is None else fmt.format(x)


def _line(key, r):
    ld = f"{_f(r['lead_min'], '{:.1f}')} / {_f(r['lead_median'], '{:.1f}')} / {_f(r['lead_max'], '{:.1f}')}"
    ms = ', '.join(m.split('/')[0].replace('imu_', '') + '/' + m.split('/')[1].replace('goal_', '') + '/' + m.split('/')[2][:2]
                   for m in r['missed']) or '-'
    return (f"| {key} | {r['threshold']:.3f} | {r['nominal_far']:.4f} | {r['caught']}/{r['n_dep']} | {ld} | "
            f"{_f(r['nodep_in_alarm_max'])} / {_f(r['nodep_in_alarm_median'])} | {_f(r['brier_all'], '{:.4f}')} | "
            f"{r['manifested_hit']}/{r['manifested_trials']} | {_f(r['manifested_recall_win'])} | {ms} |")


HDR = ("| variant | thr | nominal FAR | caught | lead min/med/max (s) | no-dep in-alarm max / median | Brier (road) | "
       "manifested hit | manifested windows in alarm | missed |\n|---|---|---|---|---|---|---|---|---|---|")


def write_md(args, out):
    R = out['rows']
    ck = out['checks']
    L = [f"# Layer 1 gate ablation ({out['n_nominal_windows']} nominal windows, {out['n_fault_trials']} IMU fault trials)\n",
         "Generated by `experiments/scripts/layer1_gate_ablation.py` from the forecast-ablation caches "
         "(`layer2_forecast_ablation/`). Alarm thresholds recalibrated per variant at 1% nominal FAR "
         "(c = max(q99, 0); a hard gate whose own nominal rate is < 1% cannot reach 1%, its realized FAR is shown).\n",
         "## Checks\n",
         f"- ST-GAT Layer 1 recalibrated here: kappa/h {ck['stgat_kappa_h'][0]:.2f}/{ck['stgat_kappa_h'][1]:.2f} "
         f"(pipeline {ck['stgat_kappa_h'][2]:.2f}/{ck['stgat_kappa_h'][3]:.2f}); D mismatch nominal "
         f"{ck['stgat_D_nominal_mismatch']:.3%}, faults {ck['stgat_D_fault_mismatch']:.3%}.",
         "- Pipeline P rebuilt as where(moved, P_forced, P_2a), max |dP| vs cached (nominal / faults): " +
         ', '.join(f"{c} {a:.2g}/{b:.2g}" for c, a, b in ck['P_reproduction_maxdev']) + '.',
         "- Ablation rows (evidence, ungated) reproduced: " +
         ', '.join(f"{c} {'yes' if v['match'] else 'NO'}" for c, v in ck['ablation_reproduction'].items()) + '.',
         f"- Manifested band (nominal p99 of the true error): |psi| > {ck['manifest_band']['psi_deg']:.2f} deg or "
         f"|lat| > {ck['manifest_band']['lat_m']:.2f} m; pre-fault windows flagged manifested: "
         f"{ck['manifest_band']['pre_fault_manifested_rate']:.1%}.\n",
         "## WHEN signals (nominal operating points)\n",
         "| WHEN | kappa | h | nominal distrust | episodes / h | h for 5% | rate at 5% h |", "|---|---|---|---|---|---|---|"]
    for w, x in out['when'].items():
        L.append(f"| {w} | {x['cal']['kappa']:.2f} | {x['cal']['h']:.2f} | {x['nominal_rate']:.2%} | {x['episodes_per_h']:.1f} | "
                 f"{x['h5']:.2f} | {x['nominal_rate5']:.2%} |")
    L += ["\n## Detectors alone (alarm = distrust D)\n", HDR]
    for w in WHEN:
        for tag in ('op', '5%'):
            L.append(_line(f'{w} @{tag}', R[f'detector|{w}@{tag}']))
    L += ["\n## Consequence with Layer 1 in the 2b activation (the pipeline), alarm rules\n", HDR]
    for c in FA.CONFIGS:
        for suf in ['ungated', 'ungated@gateFAR', 'gate:stgat', 'gate@cu:stgat', 'gate@cu:cv', 'gate@cu:gaps', 'gate5:stgat', 'soft:stgat', 'gate:stgat_beh',
                    'gate:cv', 'gate5:cv', 'soft:cv', 'gate:ctrv', 'gate:gaps', 'gate:cv+gaps', 'soft:gaps']:
            k = f'{c}|L1|band|{suf}'
            if k in R:
                L.append(_line(f'{c} {suf}', R[k]))
    L += ["\n## 2b activation without Layer 1 (band only), always on, or by the CV WHEN signal\n", HDR]
    for c in FA.CONFIGS:
        for act in ('band', 'always', 'cv|band'):
            for suf in ('ungated', 'gate:stgat', 'gate:cv', 'gate5:cv', 'soft:cv'):
                k = f'{c}|{act}|{suf}'
                if k in R:
                    L.append(_line(f'{c} [{act}] {suf}', R[k]))
    T = out['tail_summary']
    L += ["\n## Nominal off-road tail (top 1% P(violation), evidence variant)\n",
          "Full table: `nominal_tail.csv`. turning = |yaw rate| > 0.1 rad/s; turn_ahead = route curvature > 0.02 rad/m "
          "within 45 m; intersection = an intersection lanelet (turn_direction attribute) at the ego position / within 15 m.\n",
          "| set | n | episodes | turning | turn ahead | straight | in intersection | <= 15 m | road margin med (m) | speed med | realized departure | goals |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    b = T['base_rates']
    L.append(f"| all nominal | {b['n']} | - | {b['turning']:.2f} | {b['turn_ahead_only']:.2f} | {b['straight']:.2f} | "
             f"{b['in_intersection']:.2f} | {b['within_15m_intersection']:.2f} | {b['road_margin_median']:.2f} | {b['speed_median']:.1f} | - | - |")
    for c in TAIL_CONFIGS:
        x = T[c]
        L.append(f"| {c} (P >= {x['threshold']:.3f}) | {x['n_top']} | {x['episodes']} | {x['turning']:.2f} | {x['turn_ahead_only']:.2f} | "
                 f"{x['straight']:.2f} | {x['in_intersection']:.2f} | {x['within_15m_intersection']:.2f} | "
                 f"{x['road_margin_median']:.2f} | {x['speed_median']:.1f} | {x['realized_departure']:.2f} | "
                 f"{', '.join(f'{k}:{v}' for k, v in x['goals'].items())} |")
    o = T['overlap_stgat_cv']
    L.append(f"\nstgat/h vs cv/h top sets: {o['both']} shared, {o['stgat_only']} stgat only, {o['cv_only']} cv only. "
             f"stgat/h top windows with Layer 1 distrust: {T['stgat_top_L1_distrust']:.2f}, with 2b moved: {T['stgat_top_2b_moved']:.2f}.\n")
    L += ["stgat/h top-1% windows by location (20 m grid):\n",
          "| goal | x | y | windows | trials | geometry | in intersection | turn dir | P stgat mean | P cv mean |", "|---|---|---|---|---|---|---|---|---|---|"]
    for d in T['stgat_clusters'][:15]:
        L.append(f"| {d['goal']} | {d['x']} | {d['y']} | {d['n']} | {d['trials']} | {d['geometry']} | {d['in_intersection']:.2f} | "
                 f"{d['turn_direction'] or '-'} | {d['P_stgat_mean']:.2f} | {d['P_cv_mean']:.2f} |")
    with open(os.path.join(args.out_dir, 'summary.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    print('\n'.join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stage', choices=['prepare', 'report'], required=True)
    ap.add_argument('--part', choices=['nominal', 'faults'])
    ap.add_argument('--model', default=FA.MODEL)
    ap.add_argument('--batch', type=int, default=256)
    ap.add_argument('--k-draws', type=int, default=200)
    ap.add_argument('--k-neighbors', type=int, default=150)
    ap.add_argument('--nominal-stride', type=int, default=5)
    ap.add_argument('--fault-stride', type=int, default=2)
    ap.add_argument('--kappa-q', type=float, default=0.99)
    ap.add_argument('--max-episodes-per-hour', type=float, default=6.0)
    ap.add_argument('--far', type=float, default=0.01)
    ap.add_argument('--alarm-gap-s', type=float, default=1.0)
    ap.add_argument('--trials', nargs='*', default=None)
    ap.add_argument('--limit', type=int, default=None)
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--no-cache', action='store_true')
    ap.add_argument('--seed', type=int, default=20261007)
    ap.add_argument('--output-dir', default=FA.OUT_DIR, help='forecast-ablation dir: caches read from here (read-only)')
    ap.add_argument('--out-dir', default=OUT_DIR)
    args = ap.parse_args()
    os.makedirs(os.path.join(args.out_dir, 'cache'), exist_ok=True)
    if args.stage == 'report':
        return report(args)
    ctx = FA.setup(args)
    if args.part == 'nominal':
        prepare_nominal(args, ctx)
    else:
        prepare_faults(args, ctx)


if __name__ == '__main__':
    main()
