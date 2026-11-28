#!/usr/bin/env python3
"""
Forecaster ablation for the Layer 2 consequence estimate (layer2_envelope.py).

Question: does the learned ST-GAT forecast earn its place in 2a, or would a
simple forecaster give the same P(violation) result at 1% nominal FAR?

Only 2a changes (the forecast mean and its recorded-error model). The Layer 1
evidence, the 2b state-error estimate (pose_error_filter, fix A), the 2b
projection (evidence_bundle, hybrid, PSI_LOCK) and the 2c scoring (L2.score)
are imported unchanged from layer2_envelope.py / layer2_consequence_estimation.py.

Forecasters (all in the vehicle's ESTIMATED frame, like the ST-GAT forecast;
normalised offsets from position_ref, i.e. forecast_xy = ref + mu * R_POS):
  stgat  the ST-GAT position mean (the method)
  plan   Autoware's /planning/trajectory: latest message received at or before
         the window time, ego projected onto it, advanced along the path with
         its planned speed profile (time_from_start is 0 in these bags, so time
         is integrated from the point velocities, constant accel per segment);
         falls back to cv when no plan is within PLAN_MAX_DIST_M of the ego
  cv     constant velocity, velocity = past displacement over the last 0.5 s
  ctrv   constant speed + turn rate: course of the last 0.5 s displacement,
         turn rate = course change between the last two 0.5 s displacements
         (0 below 1 m/s), clipped to +/- 1 rad/s

Error model, identical construction for every forecaster: recorded residuals
(true future - that forecaster's forecast) of the calibration windows, rotated
into the ego frame, K = 200 drawn from the k = 150 nearest calibration windows
of OTHER trials (nominal windows: leave-one-trial-out), by one of two keys:
  h    the ST-GAT scene embedding (as the method)
  kin  standardised kinematic features: speed, turn rate, route curvature
       0-15 m and 15-45 m ahead (route_ahead)
All configurations share the same random numbers (same neighbour slots, same
2b draws), so differences are the forecaster / key, not sampling noise. The
stgat/h configuration is the method and must reproduce layer2_envelope.py.

Stages (so the work can be sharded over processes):
  nominal --shard i --nshards n   nominal floor windows (stride 5) -> nominal_<i>.npz
  faults [--trials ...]           fault trials (stride 2) -> faults/<trial>.pkl
  report                          thresholds at 1% nominal FAR per config x variant,
                                  departures caught / lead, in-alarm on no-departure
                                  trials, nominal p99, I2, Brier -> ablation_summary.json/.md

Usage (ROS + venv, STGAT_GRAPH_FRAME=ego_v6):
  python3 experiments/scripts/layer2_forecast_ablation.py --stage nominal --shard 0 --nshards 4
  python3 experiments/scripts/layer2_forecast_ablation.py --stage faults --trials imu_stuck/goal_007
  python3 experiments/scripts/layer2_forecast_ablation.py --stage report
"""

import argparse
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

import layer2_envelope as LE  # noqa: E402
from layer2_envelope import L2, cfg, R_POS, DT  # noqa: E402
from conformal_horizon_calibration import _trial_ids_for  # noqa: E402
from trials import fault_campaigns  # noqa: E402

T = cfg.OUTPUT_SEQ_LEN
FORECASTERS = ['stgat', 'plan', 'cv', 'ctrv']
KEYS = ['h', 'kin']
CONFIGS = [f'{f}/{k}' for f in FORECASTERS for k in KEYS]
VARS = ['nominal', 'evidence']
PLAN_TOPIC = '/planning/trajectory'
PLAN_MAX_DIST_M = 3.0
PLAN_MAX_AGE_S = 1.0
REF_DIR = os.path.join(cfg.ANALYSIS_ROOT, 'layer2_envelope_nov22_final')
OUT_DIR = os.path.join(cfg.ANALYSIS_ROOT, 'layer2_forecast_ablation')
MODEL = os.path.join(REPO_DIR, 'st_gat', 'checkpoints', 'h30_30_ego6_nov22', 'best_model.pth')


# ── forecasters ─────────────────────────────────────────────────────────────

def kinematics(seq):
    """Speed (m/s), velocity vector, course (rad) and course rate (rad/s) from
    the window's past positions (estimated frame)."""
    p = L2._past_xy(seq)
    v = (p[-1] - p[-6]) / 0.5
    vp = (p[-6] - p[-11]) / 0.5
    sp = float(np.hypot(*v))
    if sp > 1.0 and np.hypot(*vp) > 1.0:
        course = math.atan2(v[1], v[0])
        w = LE.PG.wrap(course - math.atan2(vp[1], vp[0])) / 0.5
    else:
        course = math.atan2(v[1], v[0]) if sp > 0.3 else float(seq['past'][-1]['yaw'])
        w = 0.0
    return sp, v, course, float(np.clip(w, -1.0, 1.0))


def forecast_cv(seq):
    _sp, v, _c, _w = kinematics(seq)
    t = np.arange(1, T + 1) * DT
    return (t[:, None] * v[None, :]) / R_POS


def forecast_ctrv(seq):
    sp, _v, c, w = kinematics(seq)
    t = np.arange(1, T + 1) * DT
    if abs(w) < 1e-4:
        xy = sp * t[:, None] * np.array([math.cos(c), math.sin(c)])[None, :]
    else:
        xy = np.stack([sp / w * (np.sin(c + w * t) - math.sin(c)), -sp / w * (np.cos(c + w * t) - math.cos(c))], -1)
    return xy / R_POS


def route_curvature(seq):
    """Mean heading change per metre of the route ahead over 0-15 m and 15-45 m."""
    ra = seq.get('route_ahead')
    if ra is None:
        return 0.0, 0.0
    ra = np.asarray(ra, float)
    d = np.diff(ra, axis=0)
    ok = np.hypot(d[:, 0], d[:, 1]) > 0.5
    if ok.sum() < 3:
        return 0.0, 0.0
    hd = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    sp = cfg.ROUTE_AHEAD_SPACING_M
    def seg(a, b):
        ia, ib = int(a / sp), min(int(b / sp), len(hd) - 1)
        if ib <= ia or not ok[ia] or not ok[ib]:
            return 0.0
        return float((hd[ib] - hd[ia]) / ((ib - ia) * sp))
    return seg(0, 15), seg(15, 45)


def kin_feature(seq):
    sp, _v, _c, w = kinematics(seq)
    c1, c2 = route_curvature(seq)
    return np.array([sp, w, c1, c2])


def read_plans(bag_dir):
    """All /planning/trajectory messages: receive times (s) and per message
    (x, y, v) arrays."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[PLAN_TOPIC]))
    M = get_message(types[PLAN_TOPIC])
    ts, pts = [], []
    while r.has_next():
        _k, data, t = r.read_next()
        m = deserialize_message(data, M)
        ts.append(t * 1e-9)
        pts.append(np.array([(p.pose.position.x, p.pose.position.y, p.longitudinal_velocity_mps) for p in m.points],
                            dtype=float).reshape(-1, 3))
    return np.array(ts), pts


def plan_forecast(ts, pts, t_win, ref):
    """Planned positions at t_win + k*DT (k = 1..T), normalised like mu.
    Returns (mu (T,2) or None, projection distance m, message age s)."""
    i = int(np.searchsorted(ts, t_win, side='right')) - 1
    if i < 0:
        return None, np.inf, np.inf
    P = pts[i]
    age = t_win - ts[i]
    if len(P) < 2 or age > PLAN_MAX_AGE_S:
        return None, np.inf, age
    xy, v = P[:, :2], np.maximum(P[:, 2], 0.0)
    a, b = xy[:-1], xy[1:]
    d = b - a
    L = np.maximum((d ** 2).sum(1), 1e-12)
    u = np.clip(((ref - a) * d).sum(1) / L, 0, 1)
    proj = a + u[:, None] * d
    dist = np.hypot(*(proj - ref).T)
    k = int(np.argmin(dist))
    if dist[k] > PLAN_MAX_DIST_M:
        return None, float(dist[k]), age
    seg = np.sqrt(L)
    s = np.r_[0.0, np.cumsum(seg)]
    s0 = s[k] + u[k] * seg[k]
    v0 = v[k] + u[k] * (v[k + 1] - v[k])
    # remaining path from the projection: arc length and speed at each node
    ss = np.r_[s0, s[k + 1:]]
    vv = np.r_[v0, v[k + 1:]]
    ds = np.diff(ss)
    vm = 0.5 * (vv[:-1] + vv[1:])
    dt = np.where(vm > 1e-3, ds / np.maximum(vm, 1e-3), np.inf)
    tt = np.r_[0.0, np.cumsum(dt)]
    q = np.arange(1, T + 1) * DT
    fin = np.isfinite(tt)
    tt_f, ss_f, vv_f = tt[fin], ss[fin], vv[fin]
    sq = np.empty(T)
    for n, tq in enumerate(q):
        j = int(np.searchsorted(tt_f, tq, side='right')) - 1
        if j >= len(tt_f) - 1:
            sq[n] = ss_f[-1]
            continue
        # constant acceleration within the segment
        h = ss_f[j + 1] - ss_f[j]
        v1, v2 = vv_f[j], vv_f[j + 1]
        acc = (v2 ** 2 - v1 ** 2) / (2 * max(h, 1e-9))
        tau = tq - tt_f[j]
        sq[n] = ss_f[j] + min(h, v1 * tau + 0.5 * acc * tau ** 2)
    pos = np.stack([np.interp(sq, s, xy[:, 0]), np.interp(sq, s, xy[:, 1])], -1)
    return (pos - ref) / R_POS, float(dist[k]), age


def plan_series(bag_dir, t_abs, seqs):
    """Plan forecasts for a list of windows; cv where no plan is usable."""
    ts, pts = read_plans(bag_dir)
    mu = np.zeros((len(seqs), T, 2))
    info = np.zeros((len(seqs), 3))   # fallback flag, projection distance, age
    for n, (t, s) in enumerate(zip(t_abs, seqs)):
        m, dist, age = plan_forecast(ts, pts, t, L2._ref(s))
        if m is None:
            m = forecast_cv(s)
            info[n, 0] = 1
        mu[n] = m
        info[n, 1:] = dist, age
    return mu, info


# ── calibration pool for every forecaster ───────────────────────────────────

def forecaster_pool(pool, args):
    """Per forecaster: the calibration forecasts and their ego-local residuals
    (true future - forecast); kin keys. Plan forecasts cached per trial."""
    seqs = pool['seqs']
    yaw = np.array([s['past'][-1]['yaw'] for s in seqs])
    fut = np.array([[f['position'] for f in s['future']] for s in seqs], float)
    mu = {'stgat': pool['pos_mean'].astype(float),
          'cv': np.array([forecast_cv(s) for s in seqs]),
          'ctrv': np.array([forecast_ctrv(s) for s in seqs])}
    trial = pool['trial']
    _, files = _trial_ids_for(cfg.CAL_DIR)
    mp = np.zeros_like(mu['cv'])
    pinfo = np.zeros((len(seqs), 3))
    os.makedirs(os.path.join(args.output_dir, 'plan_cache'), exist_ok=True)
    for tid, fname in enumerate(files):
        m = np.where(trial == tid)[0]
        name = fname[:-4]
        cache = os.path.join(args.output_dir, 'plan_cache', f'cal_{name}.npz')
        if os.path.exists(cache):
            z = np.load(cache)
            mp[m], pinfo[m] = z['mu'], z['info']
            continue
        ta = np.load(os.path.join(args.output_dir, 'step_gaps', f'{name}.npz'))['ta']
        assert len(ta) == len(m), (name, len(ta), len(m))
        run = LE.find_nominal_run(name)
        mu_t, info = plan_series(os.path.join(run, 'rosbag'), ta, [seqs[i] for i in m])
        np.savez(cache, mu=mu_t, info=info)
        mp[m], pinfo[m] = mu_t, info
        print(f"  plan {name}: fallback {info[:, 0].mean():.1%}, projection dist median {np.median(info[:, 1]):.2f} m")
    mu['plan'] = mp
    fp = {}
    for f in FORECASTERS:
        fp[f] = {'mu': mu[f], 'err_local': L2._rot(fut - mu[f], -yaw)}
    # the stgat residuals must be the ones layer2_envelope.py records
    dev = np.abs(fp['stgat']['err_local'] - pool['err_local']).max()
    assert dev < 1e-4, dev
    kin = np.array([kin_feature(s) for s in seqs])
    kin_std = kin.std(0) + 1e-9
    out = {'fp': fp, 'kin': kin / kin_std, 'kin_std': kin_std, 'plan_info': pinfo, 'fut': fut}
    for f in FORECASTERS:
        e = np.linalg.norm(fp[f]['err_local'][:, -1] * R_POS, axis=-1)
        a = np.linalg.norm(fp[f]['err_local'] * R_POS, axis=-1).mean(1)
        print(f"  {f:<6} calibration residual: +3 s endpoint median {np.median(e):.2f} m, p90 {np.quantile(e, .9):.2f} m; "
              f"ADE median {np.median(a):.2f} m")
    print(f"  plan fallback to cv on {pinfo[:, 0].mean():.1%} of calibration windows")
    return out


# ── evaluation (same draws for every configuration) ─────────────────────────

def evaluate_all(seq, mus, keys, pool, fpool, ev, i, drivable, map_data, rng, args, exclude_trial=None):
    """Like layer2_envelope.evaluate, for every configuration. The rng is
    consumed exactly as evaluate() consumes it (k-draws slots, then a seed),
    so stgat/h reproduces it and all configurations share the draws."""
    ref = L2._ref(seq)
    yaw = seq['past'][-1]['yaw']
    h_past, _ = L2._past_heading_and_velocity(seq, map_data)
    objs = L2.window_objects(seq, map_data, cfg.OUTPUT_SEQ_LEN)
    ok = pool['trial'] != exclude_trial if exclude_trial is not None else np.ones(len(pool['trial']), bool)
    base_idx = np.where(ok)[0]
    nn = {}
    for key, kv in keys.items():
        P = pool['h'] if key == 'h' else fpool['kin']
        d = np.linalg.norm(P[base_idx] - kv[None, :], axis=1)
        nn[key] = base_idx[np.argpartition(d, args.k_neighbors)[:args.k_neighbors]]
    slots = rng.integers(0, args.k_neighbors, args.k_draws)
    seed = int(rng.integers(1 << 31))
    out = {}
    for c in CONFIGS:
        f, key = c.split('/')
        j = nn[key][slots]
        base = LE.nominal_bundle(seq, mus[f], fpool['fp'][f]['err_local'][j])
        tr, sh, dp = LE.evidence_bundle(base, ref, yaw, ev, i, pool['se_rate'], np.random.default_rng(seed))
        for v, (traj, ob) in (('nominal', (base, objs)),
                              ('evidence', (tr, L2._move_objects(objs, ref, sh, dp) if ev['tau'][i] > 0 else objs))):
            road_v, obj_v, _ = L2.score(traj, ref, h_past, ob, drivable)
            out[f'{c}|{v}'] = float((road_v | obj_v).mean())
            out[f'{c}|{v}|road'] = float(road_v.mean())
    return out


def skip_draws(rng, args):
    rng.integers(0, args.k_neighbors, args.k_draws)
    rng.integers(1 << 31)


def window_mus(seq, mu_stgat, mu_plan):
    return {'stgat': np.asarray(mu_stgat, float), 'plan': mu_plan, 'cv': forecast_cv(seq), 'ctrv': forecast_ctrv(seq)}


def window_keys(seq, h, fpool):
    return {'h': h, 'kin': kin_feature(seq) / fpool['kin_std']}


# ── stages ──────────────────────────────────────────────────────────────────

def setup(args, need_model=True):
    import torch
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    model = L2._load_model(args.model, device)
    map_data = L2.margin_lib.load_map(cfg.MAP_FILE)
    drivable = L2.margin_lib.DrivableArea(map_data)
    pool = LE.build_pool(model, device, args)
    fpool = forecaster_pool(pool, args)
    return model, device, map_data, drivable, pool, fpool


def stage_nominal(args, ctx):
    _model, _dev, map_data, drivable, pool, fpool = ctx
    rng = np.random.default_rng(args.seed)
    idx = np.arange(0, len(pool['trial']), args.nominal_stride)
    mine = idx[args.shard::args.nshards] if args.limit is None else idx[args.shard::args.nshards][:args.limit]
    mine_set = set(mine.tolist())
    res = {}
    t0 = time.time()
    n = 0
    for i in idx:
        if i not in mine_set:
            skip_draws(rng, args)
            continue
        seq = pool['seqs'][i]
        mus = window_mus(seq, pool['pos_mean'][i], fpool['fp']['plan']['mu'][i])
        out = evaluate_all(seq, mus, window_keys(seq, pool['h'][i], fpool), pool, fpool, pool['ev'], i,
                           drivable, map_data, rng, args, exclude_trial=pool['trial'][i])
        for k, x in out.items():
            res.setdefault(k, []).append(x)
        n += 1
        if n % 200 == 0:
            print(f"  nominal shard {args.shard}: {n}/{len(mine)} ({(time.time() - t0) / n:.2f} s/window)", flush=True)
        if args.limit is not None and n >= args.limit:
            break
    # realized nominal future (estimated frame = truth on nominal): did it leave the road / hit an object?
    lab = []
    for i in mine[:n]:
        seq = pool['seqs'][i]
        ref = L2._ref(seq)
        fut = (ref + fpool['fut'][i] * R_POS)[None]
        h_past, _ = L2._past_heading_and_velocity(seq, map_data)
        road_v, _o, _ = L2.score(fut, ref, h_past, L2.window_objects(seq, map_data, T), drivable)
        lab.append(float(road_v[0]))
    np.savez(os.path.join(args.output_dir, f'nominal_{args.shard}.npz'), idx=mine[:n], trial=pool['trial'][mine[:n]],
             label_road=np.array(lab), plan_fallback=fpool['plan_info'][mine[:n], 0],
             **{k: np.array(v) for k, v in res.items()})
    print(f"nominal shard {args.shard} done: {n} windows in {time.time() - t0:.0f} s")


def stage_faults(args, ctx):
    model, device, map_data, drivable, pool, fpool = ctx
    from st_gat.pipeline.State_Estimator.MapProcessor import MapProcessor
    from st_gat.pipeline.sequence_builder import SequenceBuilder
    builder = SequenceBuilder(MapProcessor(cfg.MAP_FILE).map_data, route=[])
    os.makedirs(os.path.join(args.output_dir, 'faults'), exist_ok=True)
    for run_dir in L2._fault_trials(fault_campaigns()):
        rel = os.path.relpath(run_dir, L2.DATA_DIR)
        if args.trials and not any(rel.startswith(x) for x in args.trials):
            continue
        outp = os.path.join(args.output_dir, 'faults', rel.replace('/', '__') + '.pkl')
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
        rng = np.random.default_rng(args.seed)
        idx = np.arange(0, len(tr['seqs']), args.fault_stride)
        mu_plan, pinfo = plan_series(os.path.join(run_dir, 'rosbag'), tr['t'][idx] + tr['t0'], [tr['seqs'][i] for i in idx])
        res = {}
        for r, i in enumerate(idx):
            seq = tr['seqs'][i]
            mus = window_mus(seq, tr['inf']['pos_mean'][i], mu_plan[r])
            out = evaluate_all(seq, mus, window_keys(seq, tr['inf']['h'][i], fpool), pool, fpool, tr['ev'], i,
                               drivable, map_data, rng, args)
            for k, x in out.items():
                res.setdefault(k, []).append(x)
        t = tr['t'][idx]
        # per-window label: the TRUE (AWSIM) path leaves the road within the 3 s horizon
        lab = np.array([float(((g['gt_t'] > x) & (g['gt_t'] <= x + T * DT) & (g['rm'] < 0)).any()) for x in t])
        rec = {'trial': rel, 't': t, 'D': tr['ev']['D'][idx], 'tau': tr['ev']['tau'][idx],
               'fault_windows': tr['fault_windows'], 'departure': g['departure'], 'label_road': lab,
               'plan_info': pinfo, 'P': {k: np.array(v) for k, v in res.items()}}
        with open(outp, 'wb') as f:
            pickle.dump(rec, f)
        print(f"  {len(idx)} windows in {time.time() - t0:.0f} s; departure {g['departure']}; "
              f"plan fallback {pinfo[:, 0].mean():.1%}", flush=True)


# ── report ──────────────────────────────────────────────────────────────────

def _brier(p, y):
    return float(np.mean((p - y) ** 2)) if len(y) else None


def _auc(p, y):
    pos, neg = p[y > 0.5], p[y < 0.5]
    if not len(pos) or not len(neg):
        return None
    from scipy.stats import rankdata
    r = rankdata(np.r_[pos, neg])
    return float((r[:len(pos)].sum() - len(pos) * (len(pos) + 1) / 2) / (len(pos) * len(neg)))


def stage_report(args):
    shards = sorted(glob.glob(os.path.join(args.output_dir, 'nominal_*.npz')))
    Z = [np.load(s) for s in shards]
    nom = {k: np.concatenate([z[k] for z in Z]) for k in Z[0].files}
    order = np.argsort(nom['idx'])
    nom = {k: v[order] for k, v in nom.items()}
    n_nom = len(nom['idx'])
    faults = []
    for p in sorted(glob.glob(os.path.join(args.output_dir, 'faults', '*.pkl'))):
        with open(p, 'rb') as f:
            faults.append(pickle.load(f))
    faults = [r for r in faults if not r.get('skipped')]
    alarms = [f'{c}|{v}' for c in CONFIGS for v in VARS]
    thr = {a: max(float(np.quantile(nom[a], 1 - args.far)), 0.0) for a in alarms}
    LE.ALARMS = alarms          # summarize() iterates over this module list
    summ = []
    for r in faults:
        s = LE.summarize(r['trial'], r['t'], r['P'], r['D'], r['fault_windows'], r['departure'], thr, args.alarm_gap_s)
        summ.append(s)
    dep = [s for s in summ if s['departure'] is not None]
    nodep = [s for s in summ if s['departure'] is None]
    table = {}
    for a in alarms:
        c, v = a.split('|')
        leads = [s[a]['lead_time_s'] for s in dep]
        caught = [x for x in leads if x is not None]
        infa = [s[a]['in_fault_alarm_rate'] or 0.0 for s in nodep]
        pre = [s[a]['pre_fault_alarm_rate'] or 0.0 for s in summ if s[a]['pre_fault_alarm_rate'] is not None]
        row = {'threshold': thr[a], 'nominal_mean': float(nom[a].mean()), 'nominal_p99': float(np.quantile(nom[a], .99)),
               'caught': len(caught), 'n_departures': len(dep),
               'lead_min': min(caught) if caught else None, 'lead_median': float(np.median(caught)) if caught else None,
               'lead_max': max(caught) if caught else None,
               'missed': [s['trial'] for s in dep if s[a]['lead_time_s'] is None],
               'nodep_in_alarm_max': max(infa) if infa else None, 'nodep_in_alarm_mean': float(np.mean(infa)) if infa else None,
               'pre_fault_alarm_mean': float(np.mean(pre)) if pre else None,
               'leads': {s['trial']: s[a]['lead_time_s'] for s in dep},
               'nodep_in_alarm': {s['trial']: s[a]['in_fault_alarm_rate'] for s in nodep}}
        if v == 'evidence':
            dP = nom[a] - nom[f'{c}|nominal']
            row['I2_dP_p99'] = float(np.quantile(dP, .99))
            row['I2_dP_max'] = float(np.abs(dP).max())
        # Brier / AUROC of P_road against the realized road departure within the horizon:
        # nominal windows + fault-trial windows up to the first departure
        pf = np.concatenate([r['P'][a + '|road'][(r['t'] <= r['departure']) if r['departure'] is not None
                                                   else np.ones(len(r['t']), bool)] for r in faults])
        yf = np.concatenate([r['label_road'][(r['t'] <= r['departure']) if r['departure'] is not None
                                             else np.ones(len(r['t']), bool)] for r in faults])
        pall, yall = np.r_[nom[a + '|road'], pf], np.r_[nom['label_road'], yf]
        row.update({'brier_all': _brier(pall, yall), 'brier_faults': _brier(pf, yf), 'brier_nominal': _brier(nom[a + '|road'], nom['label_road']),
                    'auroc_faults': _auc(pf, yf), 'auroc_all': _auc(pall, yall),
                    'n_pos_faults': int(yf.sum()), 'n_pos_nominal': int(nom['label_road'].sum())})
        table[a] = row
    # per-campaign lead summary
    camps = sorted({s['trial'].split('/')[0] for s in summ})
    per_camp = {a: {cp: {'caught': sum(1 for s in dep if s['trial'].startswith(cp) and s[a]['lead_time_s'] is not None),
                         'n_dep': sum(1 for s in dep if s['trial'].startswith(cp)),
                         'leads': [s[a]['lead_time_s'] for s in dep if s['trial'].startswith(cp)],
                         'nodep_in_alarm': [s[a]['in_fault_alarm_rate'] for s in nodep if s['trial'].startswith(cp)]}
                    for cp in camps} for a in alarms}
    plan_fb = {'nominal': float(nom['plan_fallback'].mean()),
               'faults': float(np.mean(np.concatenate([r['plan_info'][:, 0] for r in faults])))}
    out = {'n_nominal_windows': n_nom, 'n_fault_trials': len(summ), 'far': args.far, 'configs': CONFIGS,
           'plan_fallback_rate': plan_fb, 'table': table, 'per_campaign': per_camp, 'trials': summ}
    with open(os.path.join(args.output_dir, 'ablation_summary.json'), 'w') as f:
        json.dump(out, f, indent=2)
    # markdown table
    L = [f"# Forecaster ablation ({n_nom} nominal windows, {len(summ)} IMU fault trials, {len(dep)} departures)\n",
         "| forecaster/key | variant | thr@1% | nominal p99 | caught | lead min/med/max (s) | missed | no-dep in-alarm max / mean | I2 dP p99 | Brier (all) | AUROC (faults) |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for a in alarms:
        c, v = a.split('|')
        x = table[a]
        ld = (f"{x['lead_min']:.1f} / {x['lead_median']:.1f} / {x['lead_max']:.1f}" if x['caught'] else '-')
        ms = ', '.join(m.split('/')[0].replace('imu_', '') + '/' + m.split('/')[1].replace('goal_', '') + '/' + m.split('/')[2][:2]
                       for m in x['missed']) or '-'
        L.append(f"| {c} | {v} | {x['threshold']:.3f} | {x['nominal_p99']:.3f} | {x['caught']}/{x['n_departures']} | {ld} | {ms} | "
                 f"{x['nodep_in_alarm_max']:.2f} / {x['nodep_in_alarm_mean']:.3f} | "
                 f"{x.get('I2_dP_p99', float('nan')):.3f} | {x['brier_all']:.4f} | "
                 f"{x['auroc_faults'] if x['auroc_faults'] is None else round(x['auroc_faults'], 3)} |")
    L.append(f"\nPlan fallback to cv: nominal {plan_fb['nominal']:.1%}, fault windows {plan_fb['faults']:.1%}.\n")
    L.append("## Lead time per departure trial (s; MISS = not caught)\n")
    L.append("| trial | " + " | ".join(a.replace('|', ' ') for a in alarms if a.endswith('evidence')) + " |")
    L.append("|---|" + "---|" * len([a for a in alarms if a.endswith('evidence')]))
    for s in dep:
        L.append(f"| {s['trial'][:40]} | " + " | ".join(
            ('MISS' if s[a]['lead_time_s'] is None else f"{s[a]['lead_time_s']:.1f}") for a in alarms if a.endswith('evidence')) + " |")
    L.append("\n## In-fault alarm fraction, no-departure trials (evidence variant)\n")
    L.append("| trial | " + " | ".join(a.replace('|', ' ') for a in alarms if a.endswith('evidence')) + " |")
    L.append("|---|" + "---|" * len([a for a in alarms if a.endswith('evidence')]))
    for s in nodep:
        L.append(f"| {s['trial'][:40]} | " + " | ".join(f"{s[a]['in_fault_alarm_rate'] or 0:.2f}" for a in alarms if a.endswith('evidence')) + " |")
    L.append("\n## Same, nominal variant (2a only)\n")
    L.append("| trial | " + " | ".join(a.replace('|', ' ') for a in alarms if a.endswith('nominal')) + " |")
    L.append("|---|" + "---|" * len([a for a in alarms if a.endswith('nominal')]))
    for s in dep:
        L.append(f"| {s['trial'][:40]} | " + " | ".join(
            ('MISS' if s[a]['lead_time_s'] is None else f"{s[a]['lead_time_s']:.1f}") for a in alarms if a.endswith('nominal')) + " |")
    for s in nodep:
        L.append(f"| {s['trial'][:40]} | " + " | ".join(f"{s[a]['in_fault_alarm_rate'] or 0:.2f}" for a in alarms if a.endswith('nominal')) + " |")
    with open(os.path.join(args.output_dir, 'ablation_summary.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    print('\n'.join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stage', choices=['nominal', 'faults', 'report'], required=True)
    ap.add_argument('--model', default=MODEL)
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
    ap.add_argument('--shard', type=int, default=0)
    ap.add_argument('--nshards', type=int, default=1)
    ap.add_argument('--limit', type=int, default=None, help='nominal: at most this many windows per shard (dev)')
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--no-cache', action='store_true')
    ap.add_argument('--seed', type=int, default=20261007)
    ap.add_argument('--output-dir', default=OUT_DIR)
    ap.add_argument('--ref-dir', default=REF_DIR, help='reference run whose caches (cal_pool, step_gaps) are reused')
    args = ap.parse_args()
    os.makedirs(args.output_dir, exist_ok=True)
    if args.stage == 'report':
        return stage_report(args)
    # reuse the reference run's caches (read-only: symlinked into the output dir)
    for src in glob.glob(os.path.join(args.ref_dir, 'cal_pool_*.npz')) + [os.path.join(args.ref_dir, 'step_gaps')]:
        dst = os.path.join(args.output_dir, os.path.basename(src))
        if os.path.exists(src) and not os.path.lexists(dst):
            os.symlink(src, dst)
    ctx = setup(args)
    if args.stage == 'nominal':
        stage_nominal(args, ctx)
    else:
        stage_faults(args, ctx)


if __name__ == '__main__':
    main()
