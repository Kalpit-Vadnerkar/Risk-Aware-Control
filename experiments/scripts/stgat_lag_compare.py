#!/usr/bin/env python3
"""
Forecast-residual detection lag (ST-GAT digital twin) vs v3 analytical-redundancy
detection, on the same fault trials (2026-12-11, for the advisor slide on the
committee's "forecast lag" question).

ST-GAT detectors (model st_gat/checkpoints/h30_30_ego6_nov22/best_model.pth,
STGAT_GRAPH_FRAME=ego_v6), all built from layer2_envelope.py's Layer 1 machinery
(per-channel conformal p-values vs the 21 nominal CAL trials, leave-one-trial-out
on CAL itself, Bonferroni-combined bounded score u):

  fc_recent   forecast residual only: lateral / heading / along-track / speed
              residual of the most recent observed step of forecasts made in
              the last 1 s (Layer 1's behavioural channels). Capped CUSUM on u.
  fc_recent_inst  same score, no CUSUM: alarm when u > threshold.
  fc_3s       3 s horizon: |position| / heading / speed residual at step 30 of
              the forecast made 3 s ago (the T-ITS style "predicted vs what
              happened" comparison). Capped CUSUM on u.
  layer1_all  every Layer 1 channel, i.e. also the model's learned cross-source
              consistency heads (EKF vs vehicle yaw rate / speed, pose
              consistency) and the traffic-light heads. Capped CUSUM on u.

Every threshold is the lowest giving <= 6 alarm episodes per hour of nominal
CAL driving (episodes merged over 2 s), the same operating point as
layer2_envelope.py. Delay = first alarm at or after the fault onset
(fault_log window start).

v3 delays: offline detect_s from framework_eval_v3 outputs (onset = first true
fault window), and the live supervisor's from paper_results/results.json.

Usage (ROS + venv sourced):
  STGAT_GRAPH_FRAME=ego_v6 python3 experiments/scripts/stgat_lag_compare.py trial <campaign/goal/trial> ...
  STGAT_GRAPH_FRAME=ego_v6 python3 experiments/scripts/stgat_lag_compare.py summary
Outputs: experiments/analysis/stgat_lag/{cache/*.npz, cal_channels.npz, summary.json, summary.md}
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import layer2_envelope as LE  # noqa: E402
from layer2_envelope import cfg, L2, RTC  # noqa: E402

OUT = os.path.join(REPO_DIR, 'experiments', 'analysis', 'stgat_lag')
CACHE = os.path.join(OUT, 'cache')
MODEL = os.path.join(REPO_DIR, 'st_gat', 'checkpoints', 'h30_30_ego6_nov22', 'best_model.pth')
CAL_POOL = os.path.join(REPO_DIR, 'experiments', 'analysis', 'h30_30_ego6', 'layer2_envelope_nov22_hybrid2',
                        'cal_pool_1795361404.npz')
V3_OFFLINE = [os.path.join(REPO_DIR, 'experiments', 'analysis', 'framework_eval', f)
              for f in ('v3_eval_idp_live_hc_gr8.json', 'v3_eval_heldout_idp_live_hc_gr8.json')]
LIVE = os.path.join(REPO_DIR, 'experiments', 'analysis', 'paper_results', 'results.json')
EPS_PER_H = 6.0
H3 = 30       # 3 s horizon step count


def at_horizon(X, t, k):
    """(N,T) per-forecast array -> (N,) value at step k-1 of the forecast made
    k steps (k*0.1 s) earlier, NaN if that forecast is missing (time gap)."""
    N = X.shape[0]
    out = np.full(N, np.nan)
    src = np.arange(N) - k
    ok = src >= 0
    ok[ok] &= np.abs((t[ok] - t[src[ok]]) - k * LE.DT) < 0.3
    out[ok] = X[src[ok], k - 1]
    return out


def channels(inf, seqs, t, prev_ok):
    """Layer 1 channel matrix (11 cols, LE.CHANNEL_NAMES) + 3 s horizon channels."""
    e, Xch = LE._layer1_raw(inf, seqs, prev_ok)
    lat, along, head = RTC.residual_components(seqs, inf['pos_mean'])
    pos = np.hypot(lat, along)
    h3 = np.stack([at_horizon(pos, t, H3), np.abs(at_horizon(head, t, H3)),
                   at_horizon(inf['series_velocity_longitudinal'], t, H3)], 1)
    return Xch, h3


DET = {  # name -> (source, column indices, cusum?)
    'fc_recent': ('l1', [5, 6, 7, 8], True),
    'fc_recent_inst': ('l1', [5, 6, 7, 8], False),
    'fc_3s': ('h3', [0, 1, 2], True),
    'layer1_all': ('l1', list(range(11)), True),
}


# ── per-trial extraction (model inference on the fault bag) ─────────────────
def run_trials(keys):
    import torch
    from st_gat.pipeline.State_Estimator.MapProcessor import MapProcessor
    from st_gat.pipeline.sequence_builder import SequenceBuilder
    from inspect_fault_predictions import process_trial as pt
    from trials import campaign_kind
    os.makedirs(CACHE, exist_ok=True)
    torch.set_num_threads(4)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    model = L2._load_model(MODEL, device)
    builder = SequenceBuilder(MapProcessor(cfg.MAP_FILE).map_data, route=[])
    for key in keys:
        out = os.path.join(CACHE, key.replace('/', '__') + '.npz')
        if os.path.exists(out):
            continue
        run_dir = os.path.join(L2.DATA_DIR, key)
        camp = key.split('/')[0]
        print(f"[{key}]", flush=True)
        lidar = camp.startswith('lidar_')
        tr = pt(run_dir, camp, builder, 'imu' if lidar else campaign_kind(camp))
        if tr is None:
            print("  skipped")
            continue
        if lidar:   # inspect_fault_predictions has no LiDAR kind: windows from the lidar_fault_on/off events
            ev = [json.loads(x) for x in open(os.path.join(run_dir, 'fault_log.jsonl'))]
            on = [e['wall_time'] - tr['t0'] for e in ev if e['event'] == 'lidar_fault_on']
            offs = [e['wall_time'] - tr['t0'] for e in ev if e['event'] == 'lidar_fault_off']
            tr['fault_windows'] = [{'start': on[0], 'end': max(offs) if offs else on[0] + 60,
                                    'reason': 'lidar_fault_on'}] if on else []
        seqs, t = tr['sequences'], tr['t_rel']
        inf = LE._flatten_series(L2.infer(model, device, L2._SeqList(seqs), 256))
        Xch, h3 = channels(inf, seqs, t, RTC.prev_ok_from_time(t))
        np.savez(out, t=t, t0=tr['t0'], l1=Xch, h3=h3,
                 fw=json.dumps(tr['fault_windows'], default=float))
        print(f"  {len(t)} windows, fault windows {tr['fault_windows'][:2]}", flush=True)


# ── nominal calibration ──────────────────────────────────────────────────────
def cal_channels():
    p = os.path.join(OUT, 'cal_channels.npz')
    if os.path.exists(p):
        z = np.load(p)
        return z['trial'], z['t'], z['l1'], z['h3']
    from st_gat.model import TrajectoryDataset
    from conformal_horizon_calibration import _trial_ids_for
    z = np.load(CAL_POOL, allow_pickle=True)
    inf = {k: z[k] for k in z.files}
    ds = TrajectoryDataset(cfg.CAL_DIR)
    trial, _ = _trial_ids_for(cfg.CAL_DIR)
    t = np.zeros(len(trial))
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        t[m] = np.arange(len(m)) * LE.DT
    l1, h3 = channels(inf, ds.sequences, t, RTC.prev_ok_from_trial(trial))
    # prev_ok_from_trial is trial-aware; at_horizon's time check uses the
    # synthetic per-trial clock, so also mask cross-trial sources:
    src = np.arange(len(trial)) - H3
    bad = (src < 0) | (trial[np.maximum(src, 0)] != trial)
    h3[bad] = np.nan
    os.makedirs(OUT, exist_ok=True)
    np.savez(p, trial=trial, t=t, l1=l1, h3=h3)
    return trial, t, l1, h3


def episodes(t, a, gap=LE.RECOVERY_W_S):
    return L2._alarm_episodes(t, a, gap)


def calibrate(trial, t, X):
    """LOO conformal p-values -> u; kappa (q99 of u), CUSUM threshold h and
    a raw-u threshold, each the lowest giving <= EPS_PER_H nominal episodes/h."""
    ref = [np.sort(X[~np.isnan(X[:, c]), c]) for c in range(X.shape[1])]
    Pn = np.ones_like(X)
    for tid in np.unique(trial):
        m = trial == tid
        Pn[m] = LE.pvalues(X[m], [np.sort(X[(~m) & ~np.isnan(X[:, c]), c]) for c in range(X.shape[1])])
    u, _ = LE.combined_score(Pn)
    kappa = float(np.quantile(u, 0.99))
    hours = len(trial) * LE.DT / 3600
    tids = np.unique(trial)
    S = {tid: LE.capped_cusum(t[trial == tid], u[trial == tid], kappa, np.inf) for tid in tids}
    U = {tid: u[trial == tid] for tid in tids}

    def lowest(stat):
        allv = np.concatenate(list(stat.values()))
        for q in np.linspace(0.95, 0.99999, 400):
            h = float(np.quantile(allv, q))
            if h <= 0:
                continue
            n = sum(len(episodes(t[trial == tid], stat[tid] > h)) for tid in tids)
            if n / hours <= EPS_PER_H:
                return h, n / hours
        h = float(allv.max())
        return h, 0.0
    h, rate_c = lowest(S)
    hu, rate_u = lowest(U)
    return {'ref': ref, 'kappa': kappa, 'h': h, 'cap': 2 * h, 'h_inst': hu,
            'rate_cusum': rate_c, 'rate_inst': rate_u, 'hours': hours}


def alarm_series(z, cal, src, cols, cusum):
    X = z[src][:, cols]
    u, _ = LE.combined_score(LE.pvalues(X, [cal['ref'][c] for c in range(len(cols))]))
    if cusum:
        S = LE.capped_cusum(z['t'], u, cal['kappa'], cal['cap'])
        return S > cal['h']
    return u > cal['h_inst']


def delays(z, a, onset, off):
    t = z['t']
    pre = (t >= onset - 60) & (t < onset)
    after = np.where((t >= onset) & (t <= off) & a)[0]
    ext = np.where((t >= onset) & (t <= off + 10) & a)[0]
    return {'detect_s': float(t[after[0]] - onset) if len(after) else None,
            'detect_ext_s': float(t[ext[0]] - onset) if len(ext) else None,
            'pre_onset_alarm': bool(a[pre].any()),
            'alarm_at_onset': bool(a[(t >= onset - 2) & (t < onset)].any()),
            'window_s': float(off - onset)}


def sim_of_wall(key, wall):
    """sim_time_sec of the fault_log event nearest this wall time (to check
    that the ST-GAT onset and v3's onset_t are the same event)."""
    best = None
    for line in open(os.path.join(L2.DATA_DIR, key.replace('__', '/'), 'fault_log.jsonl')):
        e = json.loads(line)
        if 'sim_time_sec' in e and 'wall_time' in e:
            d = abs(e['wall_time'] - wall)
            if best is None or d < best[0]:
                best = (d, e['sim_time_sec'])
    return None if best is None or best[0] > 0.5 else float(best[1])


def v3_rows():
    rows = {}
    for f in V3_OFFLINE:
        for r in json.load(open(f))['rows']:
            rows.setdefault(r['trial'], r)
    return rows


def live_rows():
    try:
        d = json.load(open(LIVE))
    except Exception:
        return []
    return d


def fmt(v):
    v = [x for x in v if x is not None]
    if not v:
        return '–'
    return f"{np.median(v):.2f} [{min(v):.2f}–{max(v):.2f}]"


def summary():
    trial, t, l1, h3 = cal_channels()
    cals = {}
    for name, (src, cols, cus) in DET.items():
        X = (l1 if src == 'l1' else h3)[:, cols]
        cals[name] = calibrate(trial, t, X)
        print(f"{name}: kappa {cals[name]['kappa']:.2f} h {cals[name]['h']:.2f} ({cals[name]['rate_cusum']:.1f}/h) "
              f"h_inst {cals[name]['h_inst']:.2f} ({cals[name]['rate_inst']:.1f}/h)")
    v3 = v3_rows()
    res = []
    for p in sorted(glob.glob(os.path.join(CACHE, '*.npz'))):
        key = os.path.basename(p)[:-4]
        z = dict(np.load(p))
        fw = json.loads(str(z['fw']))
        if not fw:
            continue
        onset = min(w['start'] for w in fw)
        off = max(w['end'] for w in fw)
        r = {'trial': key, 'campaign': key.split('__')[0], 'onset_rel_s': onset, 'onset_abs': float(z['t0']) + onset}
        for name, (src, cols, cus) in DET.items():
            r[name] = delays(z, alarm_series(z, cals[name], src, cols, cus), onset, off)
        vr = v3.get(key.replace('__t', '__t'))  # same key format campaign__goal__trial
        if vr is None:
            cand = [k for k in v3 if k.startswith(key[:-2]) or key.startswith(k)]
            vr = v3.get(cand[0]) if cand else None
        r['v3_detect_s'] = vr.get('detect_s') if vr else None
        r['onset_sim'] = sim_of_wall(key, r['onset_abs'])
        r['v3_onset_t'] = vr.get('onset_t') if vr else None
        r['v3_channel'] = vr.get('channel') if vr else None
        res.append(r)
    os.makedirs(OUT, exist_ok=True)
    json.dump({'cal': {k: {kk: vv for kk, vv in c.items() if kk != 'ref'} for k, c in cals.items()},
               'rows': res}, open(os.path.join(OUT, 'summary.json'), 'w'), indent=1)
    # table per fault type
    lines = ['# ST-GAT forecast-residual alarm vs v3 detection, delay after fault onset (s)', '',
             'median [range]; "miss" = no alarm between onset and fault end; pre = alarm in the 60 s before onset', '',
             '| campaign | n | ' + ' | '.join(f'{d} (miss, pre)' for d in DET) + ' | v3 offline (miss) |',
             '|---' * (len(DET) + 3) + '|']
    for camp in sorted({r['campaign'] for r in res}):
        rr = [r for r in res if r['campaign'] == camp]
        cells = []
        for d in DET:
            v = [r[d]['detect_s'] for r in rr]
            cells.append(f"{fmt(v)} ({sum(x is None for x in v)}, {sum(r[d]['pre_onset_alarm'] for r in rr)})")
        v3v = [r['v3_detect_s'] for r in rr]
        lines.append(f"| {camp} | {len(rr)} | " + ' | '.join(cells) + f" | {fmt(v3v)} ({sum(x is None for x in v3v)}) |")
    lines += ['', '## Per trial', '', '| trial | ' + ' | '.join(DET) + ' | v3 | onset sim time (stgat / v3) |',
              '|---' * (len(DET) + 3) + '|']
    for r in res:
        lines.append(f"| {r['trial']} | " + ' | '.join(
            ('–' if r[d]['detect_s'] is None else f"{r[d]['detect_s']:.2f}") + ('*' if r[d]['pre_onset_alarm'] else '')
            for d in DET) + f" | {r['v3_detect_s']} | {r['onset_sim']} / {r['v3_onset_t']} |")
    lines += ['', '## Calibration (21 nominal CAL trials, 1.0 h, LOO)', '']
    for k, c in cals.items():
        lines.append(f"- {k}: kappa {c['kappa']:.2f}, CUSUM h {c['h']:.2f} ({c['rate_cusum']:.1f} episodes/h), "
                     f"raw-u threshold {c['h_inst']:.2f} ({c['rate_inst']:.1f} episodes/h)")
    open(os.path.join(OUT, 'summary.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['trial', 'summary', 'cal'])
    ap.add_argument('keys', nargs='*')
    a = ap.parse_args()
    if a.mode == 'trial':
        run_trials(a.keys)
    elif a.mode == 'cal':
        cal_channels()
    else:
        summary()


if __name__ == '__main__':
    main()
