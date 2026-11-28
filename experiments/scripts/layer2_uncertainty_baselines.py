#!/usr/bin/env python3
"""Baselines from the vehicle's OWN uncertainty, on data already recorded
(2026-11-26). Asks: does Autoware's localization already know (a) that it is
wrong and (b) that it matters, without our monitor?

Signals, all read from each trial's rosbag at the Layer 2 window times:
  nis       EKF pose-innovation Mahalanobis distance (ekf_localizer
            diagnostics, `pose_mahalanobis_distance`, latest at or before t):
            the chi-square / NIS consistency test of the EKF itself.
  nis_1s    its 1 s running mean (windowed NIS, the textbook form).
  cov       EKF covariance ellipse long axis (`cov_ellipse_long_axis_size`).
  aw_diag   any Autoware localization diagnostic at WARN or worse
            (ekf_localizer, localization_error_monitor,
            pose_instability_detector, ndt scan_matching_status): binary, as
            shipped, its own nominal false-alarm rate is reported.
  aw_mrm    Autoware's minimum-risk manoeuvre state != NORMAL (what the
            vehicle actually did about it).
  ekfcov    (part 'consequence', needs the model) the Layer 2 consequence
            estimate with the envelope sized from the EKF's own pose
            covariance instead of our evidence: counterfactuals = the same 2a
            nominal bundle moved by N(0, Sigma_EKF) heading / lateral -- what
            P(violation) would say if the vehicle's own uncertainty were
            trusted.
Thresholds: each continuous signal at 1% of nominal calibration windows
(the same windows and stride as layer2_envelope.py); lead time = onset of
the alarm episode still active at the departure (1 s merge gap).

Also 'confident but drifting': NEES of the TRUE pose error (estimate - AWSIM
truth) against the EKF's own covariance. NEES > chi2_2(0.99) = 9.21 (heading + lateral) means
the true error is outside what the EKF claims at 99%.

Reads the Layer 2 final run (`--ref-dir`, default layer2_envelope_nov22_final)
for window times, departures, fault windows and our P(violation) series, so
every row is compared on identical windows.

Usage (ROS + Autoware sourced, then the venv; STGAT_GRAPH_FRAME=ego_v6):
  python3 experiments/scripts/layer2_uncertainty_baselines.py --part detect
  python3 experiments/scripts/layer2_uncertainty_baselines.py --part consequence
"""
import argparse
import json
import math
import os
import pickle
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

from st_gat.pipeline import config as cfg  # noqa: E402
import layer2_consequence_estimation as L2  # noqa: E402
from conformal_horizon_calibration import _trial_ids_for  # noqa: E402

EKF_TOPIC = '/localization/pose_with_covariance'
DIAG_TOPIC = '/diagnostics'
MRM_TOPIC = '/system/fail_safe/mrm_state'
DIAG_NAMES = {
    'ekf': 'localization: ekf_localizer',
    'lem': 'localization_error_monitor: ellipse_error_status',
    'pid': 'localization: pose_instability_detector',
    'ndt': 'ndt_scan_matcher: scan_matching_status',
}
CONT = ['nis', 'nis_1s', 'cov']
BINARY = ['aw_diag', 'aw_mrm']
CHI2_2_99 = 9.210
GAP_S = 1.0


# ── bag reading (cached per trial) ──────────────────────────────────────────

def read_uncertainty(bag_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    topics = [t for t in (EKF_TOPIC, DIAG_TOPIC, MRM_TOPIC, L2.GT_TOPIC) if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    mt = {k: get_message(types[k]) for k in topics}
    want = {v: k for k, v in DIAG_NAMES.items()}
    ekf, gt, mrm, nis, cov = [], [], [], [], []
    lev = {k: [] for k in DIAG_NAMES}
    while r.has_next():
        k, data, ts = r.read_next()
        t = ts * 1e-9
        m = deserialize_message(data, mt[k])
        if k == DIAG_TOPIC:
            for s in m.status:
                key = want.get(s.name)
                if key is None:
                    continue
                lv = s.level if isinstance(s.level, int) else int.from_bytes(s.level, 'little')
                lev[key].append((t, lv))
                if key == 'ekf':
                    kv = {x.key: x.value for x in s.values}
                    if 'pose_mahalanobis_distance' in kv:
                        nis.append((t, float(kv['pose_mahalanobis_distance'])))
                    if 'cov_ellipse_long_axis_size' in kv:
                        cov.append((t, float(kv['cov_ellipse_long_axis_size'])))
        elif k == MRM_TOPIC:
            mrm.append((t, int(m.state)))
        else:
            p, q = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            if k == EKF_TOPIC:
                c = m.pose.covariance
                ekf.append((t, p.x, p.y, yaw, c[0], c[1], c[7], c[35]))
            else:
                gt.append((t, p.x, p.y, yaw))
    out = {'ekf': np.array(ekf).reshape(-1, 8), 'gt': np.array(gt).reshape(-1, 4),
           'mrm': np.array(mrm).reshape(-1, 2), 'nis': np.array(nis).reshape(-1, 2),
           'cov': np.array(cov).reshape(-1, 2)}
    for key in DIAG_NAMES:
        out[f'lev_{key}'] = np.array(lev[key]).reshape(-1, 2)
    return out


def cached_uncertainty(bag_dir, cache_dir, name):
    path = os.path.join(cache_dir, f'{name}.npz')
    if os.path.exists(path):
        z = np.load(path)
        return {k: z[k] for k in z.files}
    U = read_uncertainty(bag_dir)
    os.makedirs(cache_dir, exist_ok=True)
    np.savez(path, **U)
    return U


def _latest(arr, ta, default=np.nan):
    """Value of the latest sample at or before each ta (sample-and-hold)."""
    if len(arr) == 0:
        return np.full(len(ta), default)
    j = np.searchsorted(arr[:, 0], ta, side='right') - 1
    v = arr[np.clip(j, 0, None), 1].astype(float)
    v[j < 0] = default
    return v


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def signals_at(U, ta):
    """Every baseline signal at absolute window times ta, plus EKF sigmas and
    the NEES of the true pose error."""
    s = {'nis': _latest(U['nis'], ta), 'cov': _latest(U['cov'], ta)}
    n = U['nis']
    if len(n):
        c = np.r_[0, np.cumsum(n[:, 1])]
        hi = np.searchsorted(n[:, 0], ta, side='right')
        lo = np.searchsorted(n[:, 0], ta - 1.0, side='right')
        cnt = hi - lo
        s['nis_1s'] = np.where(cnt > 0, (c[hi] - c[lo]) / np.maximum(cnt, 1), s['nis'])
    else:
        s['nis_1s'] = np.full(len(ta), np.nan)
    worst = np.zeros(len(ta))
    for key in DIAG_NAMES:
        lv = _latest(U[f'lev_{key}'], ta, default=0)
        worst = np.maximum(worst, np.nan_to_num(lv))
    s['aw_diag'] = (worst >= 1).astype(float)
    s['aw_mrm'] = (_latest(U['mrm'], ta, default=1) != 1).astype(float)   # MrmState.NORMAL = 1
    e, g = U['ekf'], U['gt']
    je = np.clip(np.searchsorted(e[:, 0], ta, side='right') - 1, 0, None)
    te = e[je, 0]                                   # truth interpolated to the EKF sample's own time
    gx, gy = np.interp(te, g[:, 0], g[:, 1]), np.interp(te, g[:, 0], g[:, 2])
    gyaw = np.interp(te, g[:, 0], np.unwrap(g[:, 3]))
    yaw = e[je, 3]
    nrm = np.stack([-np.sin(yaw), np.cos(yaw)], -1)
    S2 = np.stack([e[je, 4], e[je, 5], e[je, 5], e[je, 6]], -1).reshape(-1, 2, 2)
    s['sig_lat'] = np.sqrt(np.einsum('ni,nij,nj->n', nrm, S2, nrm))
    s['sig_yaw'] = np.sqrt(e[je, 7])
    s['true_lat'] = ((e[je, 1:3] - np.stack([gx, gy], -1)) * nrm).sum(-1)
    s['true_psi'] = _wrap(yaw - gyaw)
    # NEES on heading + lateral only: along-track is dominated by receive-clock
    # timing (~11 m/s x tens of ms), not by estimation error
    s['nees'] = (s['true_lat'] / np.maximum(s['sig_lat'], 1e-6)) ** 2 + (s['true_psi'] / np.maximum(s['sig_yaw'], 1e-9)) ** 2
    return s


# ── nominal and fault window times ──────────────────────────────────────────

def nominal_windows(ref_dir, stride):
    """(name, run_dir, ta) of every calibration trial, ta at the stride
    layer2_envelope.py's nominal mode scores (window times cached by its
    step_inputs in ref_dir/step_gaps)."""
    from trials import find_nominal_run
    _, files = _trial_ids_for(cfg.CAL_DIR)
    out = []
    for fname in files:
        name = fname[:-4]
        z = np.load(os.path.join(ref_dir, 'step_gaps', f'{name}.npz'))
        out.append((name, find_nominal_run(name), z['ta']))
    # the pool is the concatenation of these trials; nominal mode scores every
    # stride-th window of the concatenation, not of each trial
    sizes = [len(x[2]) for x in out]
    keep = np.zeros(sum(sizes), bool)
    keep[::stride] = True
    res, o = [], 0
    for (name, run, ta), n in zip(out, sizes):
        res.append((name, run, ta[keep[o:o + n]]))
        o += n
    return res


def fault_t0(run_dir, cache_dir=None):
    path = os.path.join(cache_dir, os.path.relpath(run_dir, L2.DATA_DIR).replace('/', '__') + '__t0.json') \
        if cache_dir else None
    if path and os.path.exists(path):
        return json.load(open(path))['t0']
    t0 = _fault_t0(run_dir)
    if path:
        os.makedirs(cache_dir, exist_ok=True)
        json.dump({'t0': t0}, open(path, 'w'))
    return t0


def _fault_t0(run_dir):
    from st_gat.pipeline.bag_reader import read_bag as read_frames
    frames = read_frames(os.path.join(run_dir, 'rosbag'), goal_id=os.path.basename(os.path.dirname(run_dir)),
                         verbose=False)
    return frames[0]['t_sim']


# ── scoring ─────────────────────────────────────────────────────────────────

def summarize(t, alarm, fault_windows, dep):
    fs = min((w['start'] for w in fault_windows), default=None)
    inf_ = np.array([any(w['start'] <= x <= w['end'] for w in fault_windows) for x in t])
    pre = t < (fs if fs is not None else np.inf)
    d = {'pre_fault_alarm_rate': float(alarm[pre].mean()) if pre.any() else None,
         'in_fault_alarm_rate': float(alarm[inf_].mean()) if inf_.any() else None}
    if dep is not None and fs is not None:
        eps = L2._alarm_episodes(t, alarm, GAP_S)
        live = [(a0, a1) for (a0, a1) in eps if a0 <= dep and a1 >= dep - GAP_S]
        d['lead_time_s'] = float(dep - live[0][0]) if live else None
        first = [a0 for (a0, _a1) in eps if a0 >= fs]
        d['first_alarm_after_fault_s'] = float(first[0] - fs) if first else None
    return d


def table(rows, names, title):
    dep = [r for r in rows if r['departure'] is not None]
    nod = [r for r in rows if r['departure'] is None]
    print(f"\n=== {title}: {len(dep)} departures, {len(nod)} no-departure trials ===")
    print(f"{'signal':<12}{'caught':>8}  {'lead s (min-max)':<18}{'no-dep in-alarm max':>20}{'median':>8}"
          f"{'first alarm after onset, median s':>36}")
    out = {}
    for v in names:
        leads = [r[v]['lead_time_s'] for r in dep if r[v].get('lead_time_s') is not None]
        na = [r[v]['in_fault_alarm_rate'] or 0.0 for r in nod]
        fa = [r[v].get('first_alarm_after_fault_s') for r in dep + nod if r[v].get('first_alarm_after_fault_s') is not None]
        lr = f"{min(leads):.1f}-{max(leads):.1f}" if leads else '-'
        print(f"{v:<12}{len(leads):>4}/{len(dep):<3}  {lr:<18}{(max(na) if na else 0):>20.2f}"
              f"{(float(np.median(na)) if na else 0):>8.2f}{(float(np.median(fa)) if fa else float('nan')):>36.1f}")
        out[v] = {'caught': len(leads), 'n_dep': len(dep), 'lead_min': min(leads) if leads else None,
                  'lead_max': max(leads) if leads else None, 'nodep_alarm_max': max(na) if na else 0.0,
                  'nodep_alarm_median': float(np.median(na)) if na else 0.0}
    return out


def part_detect(args):
    cache = os.path.join(args.output_dir, 'bag_cache')
    nom = nominal_windows(args.ref_dir, args.nominal_stride)
    N = {k: [] for k in CONT + BINARY + ['nees', 'sig_lat', 'sig_yaw', 'true_lat', 'true_psi']}
    for name, run, ta in nom:
        print(f"  nominal {name}: {len(ta)} windows")
        s = signals_at(cached_uncertainty(os.path.join(run, 'rosbag'), cache, f'nominal__{os.path.basename(os.path.dirname(run))}__{name}'), ta)
        for k in N:
            N[k].append(s[k])
    N = {k: np.concatenate(v) for k, v in N.items()}
    thr = {k: float(np.nanquantile(N[k], 1 - args.far)) for k in CONT}
    nominal = {'n_windows': int(len(N['nis'])), 'thresholds': thr,
               'binary_nominal_rate': {k: float(N[k].mean()) for k in BINARY},
               'nees_gt_chi2_99': float((N['nees'] > CHI2_2_99).mean()),
               'nees_median': float(np.nanmedian(N['nees']))}
    print(f"\nNominal ({nominal['n_windows']} windows): thresholds @ {args.far:.0%} {thr}")
    print(f"  as-shipped binary alarm rates on nominal: {nominal['binary_nominal_rate']}")
    print(f"  NEES of true error vs EKF covariance: median {nominal['nees_median']:.2f}, "
          f"> chi2_2(0.99) on {nominal['nees_gt_chi2_99']:.1%} of nominal windows (expected 1%)")

    with open(os.path.join(args.ref_dir, 'series_faults.pkl'), 'rb') as f:
        series = pickle.load(f)
    ref_summary = {s['trial']: s for s in json.load(open(os.path.join(args.ref_dir, 'fault_summary.json')))}
    thr_ours = json.load(open(os.path.join(args.ref_dir, 'nominal_floor.json')))['thresholds']
    rows, drift = [], []
    for sr in series:
        rel = sr['trial']
        run = os.path.join(L2.DATA_DIR, rel)
        t = np.asarray(sr['t'])
        t0 = fault_t0(run, cache)
        s = signals_at(cached_uncertainty(os.path.join(run, 'rosbag'), cache, rel.replace('/', '__')), t + t0)
        # same clock as the reference run? its true heading error must match ours
        dpsi = np.nanmedian(np.abs(_wrap(s['true_psi'] - np.asarray(sr['true_psi']))))
        row = {'trial': rel, 'departure': sr['departure'], 'clock_check_dpsi_deg': float(np.degrees(dpsi))}
        alarms = {k: np.nan_to_num(s[k]) > thr[k] for k in CONT}
        alarms.update({k: s[k] > 0 for k in BINARY})
        alarms['evidence'] = np.asarray(sr['P_evidence']) > thr_ours['evidence']
        alarms['layer1'] = np.asarray(sr['D']) > 0
        for k, a in alarms.items():
            row[k] = summarize(t, a, sr['fault_windows'], sr['departure'])
        inf_ = np.array([any(w['start'] <= x <= w['end'] for w in sr['fault_windows']) for x in t])
        big = inf_ & ((np.abs(s['true_psi']) > math.radians(2)) | (np.abs(s['true_lat']) > 0.5))
        row['drift'] = {
            'fault_windows': int(inf_.sum()),
            'nees_gt_chi2_99_in_fault': float((s['nees'][inf_] > CHI2_2_99).mean()) if inf_.any() else None,
            'big_error_windows': int(big.sum()),
            'big_error_but_cov_quiet': float((big & ~alarms['cov']).sum() / max(big.sum(), 1)),
            'big_error_but_nis_quiet': float((big & ~alarms['nis_1s']).sum() / max(big.sum(), 1)),
            'max_true_psi_deg': float(np.degrees(np.nanmax(np.abs(s['true_psi'][inf_])))) if inf_.any() else None,
            'max_true_lat_m': float(np.nanmax(np.abs(s['true_lat'][inf_]))) if inf_.any() else None,
            'ekf_2sig_psi_deg_at_max': float(np.degrees(2 * s['sig_yaw'][inf_][np.nanargmax(np.abs(s['true_psi'][inf_]))]))
            if inf_.any() else None,
            'ekf_2sig_lat_m_at_max': float(2 * s['sig_lat'][inf_][np.nanargmax(np.abs(s['true_lat'][inf_]))])
            if inf_.any() else None,
        }
        assert ref_summary[rel]['departure'] == sr['departure']
        rows.append(row)
        print(f"  {rel}: dep {sr['departure']}, clock check |dpsi| {row['clock_check_dpsi_deg']:.3f} deg, "
              + "  ".join(f"{k}:{row[k].get('lead_time_s') if sr['departure'] else row[k]['in_fault_alarm_rate']}"
                          for k in ['evidence', 'nis_1s', 'cov', 'aw_diag', 'aw_mrm']))
    names = ['evidence', 'layer1'] + CONT + BINARY
    tab = table(rows, names, 'Detection / consequence baselines at matched 1% nominal FAR')
    print("\n=== Confident but drifting: true error vs the EKF's own claimed uncertainty (in fault) ===")
    print(f"{'trial':<44}{'max|psi| deg':>13}{'EKF 2sig':>9}{'max|lat| m':>11}{'EKF 2sig':>9}"
          f"{'NEES>chi2':>10}{'big err, cov quiet':>19}{'NIS quiet':>10}")
    for r in rows:
        d = r['drift']
        if d['fault_windows'] == 0:
            continue
        print(f"{r['trial'][:43]:<44}{d['max_true_psi_deg']:>13.2f}{d['ekf_2sig_psi_deg_at_max']:>9.2f}"
              f"{d['max_true_lat_m']:>11.2f}{d['ekf_2sig_lat_m_at_max']:>9.2f}{d['nees_gt_chi2_99_in_fault']:>10.2f}"
              f"{d['big_error_but_cov_quiet']:>19.2f}{d['big_error_but_nis_quiet']:>10.2f}")
    with open(os.path.join(args.output_dir, 'detect_baselines.json'), 'w') as f:
        json.dump({'nominal': nominal, 'table': tab, 'trials': rows}, f, indent=2)
    return nominal, rows


def part_consequence(args):
    """ekfcov: P(violation) with the envelope sized by the EKF's own covariance."""
    import torch
    import layer2_envelope as LE
    from st_gat.pipeline.State_Estimator.MapProcessor import MapProcessor
    from st_gat.pipeline.sequence_builder import SequenceBuilder
    LE_args = argparse.Namespace(output_dir=args.ref_dir, no_cache=False, batch=256, kappa_q=0.99,
                                 max_episodes_per_hour=6.0, k_neighbors=150, k_draws=200, seed=20261007,
                                 model=cfg.MODEL_CONFIG['model_path'])
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    model = L2._load_model(LE_args.model, device)
    map_data = L2.margin_lib.load_map(cfg.MAP_FILE)
    drivable = L2.margin_lib.DrivableArea(map_data)
    pool = LE.build_pool(model, device, LE_args)
    cache = os.path.join(args.output_dir, 'bag_cache')

    def p_ekfcov(seq, mu, h, sig_yaw, sig_lat, rng, exclude=None):
        ref = L2._ref(seq)
        yaw = seq['past'][-1]['yaw']
        h_past, _ = L2._past_heading_and_velocity(seq, map_data)
        objs = L2.window_objects(seq, map_data, cfg.OUTPUT_SEQ_LEN)
        ok = pool['trial'] != exclude if exclude is not None else np.ones(len(pool['trial']), bool)
        bi = np.where(ok)[0]
        d = np.linalg.norm(pool['h'][bi] - h[None, :], axis=1)
        nn = bi[np.argpartition(d, LE_args.k_neighbors)[:LE_args.k_neighbors]]
        j = nn[rng.integers(0, len(nn), LE_args.k_draws)]
        base = LE.nominal_bundle(seq, mu, pool['err_local'][j])
        tr, sh, dp = L2.pose_counterfactuals(base, ref, yaw, (0.0, 0.0, 0.0),
                                             np.array([max(sig_yaw, 1e-6), max(sig_lat, 1e-6), 0.0]), rng)
        road_v, obj_v, _ = L2.score(tr, ref, h_past, L2._move_objects(objs, ref, sh, dp), drivable)
        return float((road_v | obj_v).mean())

    # nominal threshold (leave-one-trial-out kNN, same windows as the reference run)
    rng = np.random.default_rng(LE_args.seed)
    nom = nominal_windows(args.ref_dir, args.nominal_stride)
    idx = np.arange(0, len(pool['trial']), args.nominal_stride)
    sig = []
    for name, run, ta in nom:
        s = signals_at(cached_uncertainty(os.path.join(run, 'rosbag'), cache, f'nominal__{os.path.basename(os.path.dirname(run))}__{name}'), ta)
        sig.append(np.stack([s['sig_yaw'], s['sig_lat']], -1))
    sig = np.concatenate(sig)
    assert len(sig) == len(idx), (len(sig), len(idx))
    Pn = np.zeros(len(idx))
    for r, i in enumerate(idx):
        Pn[r] = p_ekfcov(pool['seqs'][i], pool['pos_mean'][i], pool['h'][i], sig[r, 0], sig[r, 1], rng,
                         exclude=pool['trial'][i])
        if (r + 1) % 1000 == 0:
            print(f"  nominal {r + 1}/{len(idx)}")
    thr = float(np.quantile(Pn, 1 - args.far))
    print(f"ekfcov nominal: mean {Pn.mean():.4f} p99 {np.quantile(Pn, .99):.3f} threshold {thr:.3f}")

    builder = SequenceBuilder(MapProcessor(cfg.MAP_FILE).map_data, route=[])
    from inspect_fault_predictions import process_trial as pt
    from trials import campaign_kind
    with open(os.path.join(args.ref_dir, 'series_faults.pkl'), 'rb') as f:
        series = {s['trial']: s for s in pickle.load(f)}
    rows = []
    for rel, sr in series.items():
        run = os.path.join(L2.DATA_DIR, rel)
        camp = rel.split('/')[0]
        trd = pt(run, camp, builder, campaign_kind(camp))
        inf = LE._flatten_series(L2.infer(model, device, L2._SeqList(trd['sequences']), 256))
        ii = np.arange(0, len(trd['sequences']), args.fault_stride)
        t = trd['t_rel'][ii]
        assert np.allclose(t, sr['t']), rel
        s = signals_at(cached_uncertainty(os.path.join(run, 'rosbag'), cache, rel.replace('/', '__')), t + trd['t0'])
        rng = np.random.default_rng(LE_args.seed)
        P = np.array([p_ekfcov(trd['sequences'][i], inf['pos_mean'][i], inf['h'][i], s['sig_yaw'][r],
                               s['sig_lat'][r], rng) for r, i in enumerate(ii)])
        row = {'trial': rel, 'departure': sr['departure'],
               'ekfcov': summarize(t, P > thr, sr['fault_windows'], sr['departure']),
               'P_ekfcov_max': float(P.max())}
        rows.append(row)
        print(f"  {rel}: dep {sr['departure']}, ekfcov lead {row['ekfcov'].get('lead_time_s')}, "
              f"in-fault {row['ekfcov']['in_fault_alarm_rate']}, max P {P.max():.2f}")
    tab = table(rows, ['ekfcov'], 'Consequence with the EKF covariance as the envelope')
    with open(os.path.join(args.output_dir, 'ekfcov_consequence.json'), 'w') as f:
        json.dump({'threshold': thr, 'nominal_p99': float(np.quantile(Pn, .99)), 'table': tab, 'trials': rows},
                  f, indent=2)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--part', choices=['detect', 'consequence', 'all'], default='detect')
    ap.add_argument('--ref-dir', default=os.path.join(cfg.ANALYSIS_ROOT, 'layer2_envelope_nov22_final'))
    ap.add_argument('--output-dir', default=os.path.join(cfg.ANALYSIS_ROOT, 'layer2_uncertainty_baselines'))
    ap.add_argument('--far', type=float, default=0.01)
    ap.add_argument('--nominal-stride', type=int, default=5)
    ap.add_argument('--fault-stride', type=int, default=2)
    args = ap.parse_args()
    os.makedirs(args.output_dir, exist_ok=True)
    if args.part in ('detect', 'all'):
        part_detect(args)
    if args.part in ('consequence', 'all'):
        part_consequence(args)


if __name__ == '__main__':
    main()
