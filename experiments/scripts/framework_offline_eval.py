#!/usr/bin/env python3
"""Offline evaluation of the framework chain against Autoware, IMU and LiDAR faults (2026-11-29).

For every cached fault trial (predict_imu_sweep cache: AWSIM truth, EKF output,
NDT pose, gyro, diagnostics), run the chain the dissertation claims, causally:

  1 DETECT   consistency between the two independent heading/position sources:
             r_k = (NDT yaw change) - (integral of the gyro Autoware used), summed
             over the last 1 s (R1); NDT sideways displacement over 1 s relative to
             its own mid-heading (L1; a car cannot move sideways). Threshold =
             1.2 x the max over the nominal trials (both goals).
  2 ATTRIBUTE + SIZE (evidence from [det-1, det+2] s only)
             - step-like heading residual (>= 80 % of it within 0.5 s) or NDT heading
               inconsistent with NDT's own direction of travel (beta, 2 s, moving and
               straight)                 -> LiDAR/NDT pose fault: yaw offset d_hat
             - sideways jump without a heading step -> NDT lateral offset l_hat
             - ramp-like residual with NDT self-consistent -> gyro fault: gyro - NDT
               yaw rate = b + c * w (bias b, scale 1 + c), or a frozen gyro (stuck)
  3 PREDICT  the surrogate (predict_imu_sweep.simulate: Autoware's EKF incl. the
             yaw-bias state, NDT lock model, MPC, gates) driven by the ESTIMATED
             fault, assumed to persist, from 15 s before onset to det + 30 s:
             consequential (road departure or lane exit) and its time = the deadline
  4 RESPOND  candidate responses, each run in the surrogate against the TRUE fault
             (a counterfactual: the surrogate as plant, validated per family below):
               none     fault as injected
               correct  from det + 2.3 s, the estimate is subtracted (gyro: b_hat /
                        k_hat; stuck: NDT-derived yaw rate; NDT: d_hat, l_hat; a ramp
                        is tracked with the 2 s evidence lag)
               stop     2.5 m/s^2 deceleration from det + 2.3 s, fault as injected
             choose: correct if it is predicted safe, else stop.
             (2026-11-30, frozen: docs/framework_eval_freeze.md) a gyro scale fit needs k > 0.1,
             corr(gyro, NDT rate) > 0.5 and an identifiable yaw rate (mean |w| > 0.02 rad/s or
             std > 0.3 mean); at low yaw rate a bias call needs a steady residual; a stuck gyro is
             the raw gyro frozen over the last 1 s while moving; an alarm whose accumulated
             residual falls back under the floor is 'unconfirmed' (monitor only).
             REFERENCE LOST: NDT silent > 0.5 s while moving (twist speed) -> nothing to size or
             correct; predict dead reckoning (surrogate window 'ndt_lost'); monitor or stop.
  5 AUTOWARE what actually happened in the trial (recorded), and its first
             error-level monitor (EKF / localization-error / pose-instability /
             NDT / AEB / MRM) relative to onset.

Validation rows ("fidelity"): the surrogate with the TRUE fault and no response,
compared with the recorded trial. Rows where that disagrees are not evidence.

Caveats (stated in the report): the speed profile is the trial's own recorded one
(the plan's speed profile is the H5 design, not yet built); nominal floors come
from 6 nominal trials; "correct" is applied to the measurements only, Autoware's
EKF state is not reset; the surrogate is the plant for steps 3-4.

  python3 experiments/scripts/framework_offline_eval.py [--jobs 4] [--families imu,lidar] [--split dev|heldout|all]
Writes experiments/analysis/framework_eval/{eval.json, eval.md}. Cache only:
run predict_imu_sweep / lidar_screen_report extraction first for new trials.
"""
import argparse
import glob
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import predict_imu_sweep as P  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(REPO, 'experiments', 'data')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'framework_eval')
W = P.wrap
EVID_S = 2.0          # evidence window after detection
ACT_S = 0.3           # actuation latency after the estimate
HORIZON_S = 60.0      # prediction horizon after detection
STOP_DECEL = 2.5
IMU_CAMPAIGNS = ('imu_bias_003', 'imu_bias_008', 'imu_scale', 'imu_stuck', 'h2_bias005_none20',
                 'imu_sweep_stuck_straight', 'imu_sweep_stuck_ttt06')
LIDAR_SKIP = ('lidar_relay_nominal',)


# ── signals ──────────────────────────────────────────────────────────────────
def gyro_of(z):
    g = z['imu_f'] if len(z['imu_f']) > 100 else z['imu']
    return g


def signals(z):
    n = z['ndt']
    g = gyro_of(z)
    t = n[:, 0]
    cg = np.concatenate([[0.0], np.cumsum(np.diff(g[:, 0]) * g[1:, 1])])
    gi = np.interp(t, g[:, 0], cg)
    r = np.r_[0.0, np.degrees(W(np.diff(n[:, 3]) - np.diff(gi)))]
    # across an NDT pause the comparison (NDT heading change vs gyro integral) stays valid
    C = np.cumsum(r)

    def back(arr_t, span):
        # the last sample at or before t - span: across an NDT pause longer than span the
        # window still spans the pause (a heading jump during a pause is not skipped)
        return np.clip(np.searchsorted(arr_t, arr_t - span, side='right') - 1, 0, None)
    i1 = back(t, 1.0)
    R1 = C - C[i1]
    hm = n[i1, 3] + 0.5 * W(n[:, 3] - n[i1, 3])
    dx, dy = n[:, 1] - n[i1, 1], n[:, 2] - n[i1, 2]
    L1 = -np.sin(hm) * dx + np.cos(hm) * dy
    L1[np.r_[True, np.diff(t) > 0.5] | (t - t[i1] > 1.5)] = 0.0
    i2 = back(t, 2.0)
    dx2, dy2 = n[:, 1] - n[i2, 1], n[:, 2] - n[i2, 2]
    d2 = np.hypot(dx2, dy2)
    hm2 = n[i2, 3] + 0.5 * W(n[:, 3] - n[i2, 3])
    beta = np.degrees(W(np.arctan2(dy2, dx2) - hm2))
    straight = np.abs(np.degrees(W(n[:, 3] - n[i2, 3]))) < 1.0
    beta[~((d2 > 8) & straight & (t - t[i2] < 2.6))] = np.nan
    # NDT yaw rate (0.5 s central) and gyro at NDT times, for the gyro-fault fit
    ih = back(t, 0.5)
    dt5 = np.maximum(t - t[ih], 1e-3)
    w_ndt = W(n[:, 3] - n[ih, 3]) / dt5
    g_at = (gi - gi[ih]) / dt5                   # gyro averaged over the same 0.5 s
    v = np.interp(t, z['est'][:, 0], np.abs(z['est'][:, 4]))
    return {'t': t, 'C': C, 'R1': R1, 'L1': L1, 'beta': beta, 'w_ndt': w_ndt, 'g': g_at, 'v': v,
            'graw': g, 'v_of': lambda tq: np.interp(tq, z['est'][:, 0], np.abs(z['est'][:, 4]))}


_FLOOR = None
LOST_S, LOST_X = 0.5, 3.0


FLOOR_FILE = os.path.join(REPO, 'experiments', 'configs', 'framework_eval_floors.json')


def floors(recompute=False):
    """Nominal floors. Frozen in FLOOR_FILE (2026-11-30, from the 6 nominal trials then cached),
    so nominal trials added to the cache later cannot move them; --refloor recomputes."""
    global _FLOOR
    if _FLOOR is None and not recompute and os.path.exists(FLOOR_FILE):
        _FLOOR = json.load(open(FLOOR_FILE))
    if _FLOOR is None:
        keys = sorted(glob.glob(os.path.join(P.CACHE_DIR, 'nominal__*.npz')))
        R, L, B, G, S = [], [], [], [], []
        for k in keys:
            s = signals(P.load_cache(os.path.basename(k)[:-4]))
            m = s['t'] > s['t'][0] + 5
            R.append(np.abs(s['R1'][m]).max()); L.append(np.abs(s['L1'][m]).max())
            B.append(np.nanmax(np.abs(s['beta'][m])))
            mv = s['v'][1:] > 1.0
            G.append(float(np.diff(s['t'])[mv & m[1:]].max()))
            g = s['graw']
            vg = s['v_of'](g[:, 0])
            S.append(min(np.std(g[i:i + 30, 1]) for i in range(0, len(g) - 30, 15) if vg[i:i + 30].min() > 1))
        _FLOOR = {'n': len(R), 'R1_deg': 1.2 * max(R), 'L1_m': 1.2 * max(L), 'beta_deg': 1.2 * max(B),
                  'R1_nom_max': max(R), 'L1_nom_max': max(L), 'beta_nom_max': max(B),
                  # reference lost: NDT silent while moving for longer than LOST_S (nominal max gap
                  # while moving x LOST_X); a frozen gyro: raw 1 s std below 1 % of the nominal minimum
                  'gap_nom_max': max(G), 'lost_s': max(LOST_S, LOST_X * max(G)),
                  'gyro_sd_nom_min': min(S), 'frozen_sd': 0.01 * min(S),
                  'trials': [os.path.basename(k)[:-4] for k in keys]}
    return _FLOOR


# ── trial truth ──────────────────────────────────────────────────────────────
def trial_dir(key):
    c, g, tr = key.split('__')
    d = os.path.join(DATA, c, g, tr)
    return d if os.path.isdir(d) else None


def lidar_truth(run_dir, z):
    ev = [json.loads(l) for l in open(os.path.join(run_dir, 'fault_log.jsonl'))]
    st = next(e for e in ev if e['event'] == 'lidar_startup')
    on = next((e['sim_time_sec'] for e in ev if e['event'] == 'lidar_fault_on'), None)
    offs = [e['sim_time_sec'] for e in ev if e['event'] == 'lidar_fault_off']
    p = st['lidar_params'] or {}
    sch = p.get('schedule') or {}
    ramp = max([v.get('ramp_s', 0.0) for v in sch.values()] + [p.get('ramp_s', 0.0)])
    off = max(offs) if offs else (on + 60 if on else None)
    w = None
    if st['lidar_fault'] == 'extrinsic' and on is not None:
        # NDT pose error = minus the injected kit offset (screen: +5 deg -> -5.0 deg, +1 m -> -1.04 m)
        w = {'on': on, 'off': off, 'kind': 'ndt', 'dyaw': -math.radians(p.get('dyaw_deg', 0.0)),
             'dlat': -p.get('dy_m', 0.0), 'ramp_s': ramp}
    return st['lidar_fault'], p, on, off, w


# ── detection / attribution / sizing ─────────────────────────────────────────
def lost_alarms(s):
    """Times the reference-lost channel fires: NDT silent for lost_s while the car moves
    (speed from the twist, which does not depend on NDT). Returns [(t_alarm, t_gap_start, t_gap_end)]."""
    F = floors()
    t = s['t']
    out = []
    for i in np.flatnonzero(np.diff(t) > F['lost_s']):
        ta = t[i] + F['lost_s']
        if s['v_of'](ta) > 1.0:
            out.append((float(ta), float(t[i]), float(t[i + 1])))
    return out


def detect(s, onset, end):
    """First alarm in [onset - 0.2, end] from either channel: consistency (R1 / L1) or
    reference lost. Returns (t, channel, pre-onset false alarm)."""
    F = floors()
    t = s['t']
    m = (t >= onset - 0.2) & (t <= end)
    hit = m & ((np.abs(s['R1']) > F['R1_deg']) | (np.abs(s['L1']) > F['L1_m']))
    pre = (t >= onset - 60) & (t < onset - 0.2)
    lost = lost_alarms(s)
    pre_fa = bool(((np.abs(s['R1'][pre]) > F['R1_deg']) | (np.abs(s['L1'][pre]) > F['L1_m'])).any()
                  or any(onset - 60 <= a < onset - 0.2 for a, _, _ in lost))
    i = np.flatnonzero(hit)
    cands = [(float(t[i[0]]), 'consistency')] if len(i) else []
    cands += [(a, 'lost') for a, _, _ in lost if onset - 0.2 <= a <= end][:1]
    if not cands:
        return None, None, pre_fa
    d, ch = min(cands)
    return d, ch, pre_fa


MAX_EVID_S = 6.0      # longest the framework waits to attribute / size
K_MIN = 0.1           # smallest scale factor fitted (a sign flip is a mounting fault, not modelled)
CORR_MIN = 0.5        # a scale fit needs the gyro to follow NDT's rotation
STEADY_FRAC = 0.3     # a bias residual: spread < 30 % of its level


def _seg(s, a, b):
    t = s['t']
    a = t[max(int(np.searchsorted(t, a, side='right')) - 1, 0)]   # include the sample before a pause
    m = (t >= a) & (t <= b)
    return m, t[m], s['C'][m] - s['C'][m][0]


def classify(s, det, te):
    """Attribution + size from [det - 1, te]. Returns (info, window, conclusive)."""
    F = floors()
    m, tt, C = _seg(s, det - 1.0, te)
    if len(C) < 3:
        return None, None, False
    dC = float(C[-1])
    j = np.searchsorted(tt, te - 0.5)
    late = float(C[-1] - C[min(j, len(C) - 1)])           # growth over the last 0.5 s
    n_late = int(((tt >= te - 0.5)).sum())
    dense = n_late >= 4 and tt[-1] >= te - 0.15            # NDT actually published at the end
    plateau = abs(dC) > F['R1_deg'] and abs(late) < 0.2 * abs(dC) and te - det >= 0.5 and dense
    bet = s['beta'][m]
    bet = bet[np.isfinite(bet)]
    beta_med = float(np.median(bet[-5:])) if len(bet) >= 3 else None
    L1 = s['L1'][m]
    lat_jump = float(L1[int(np.abs(L1).argmax())]) if len(L1) else 0.0
    info = {'evidence_s': round(te - det, 1), 'dC_deg': round(dC, 2), 'plateau': bool(plateau),
            'beta_deg': None if beta_med is None else round(beta_med, 2), 'lat_jump_m': round(lat_jump, 2)}
    if beta_med is not None and abs(beta_med) > F['beta_deg']:
        info.update(kind='ndt_yaw', dyaw_deg=round(-beta_med, 2), via='heading vs travel')
        return info, {'kind': 'ndt', 'dyaw': -math.radians(beta_med), 'dlat': 0.0, 'ramp_s': 0.0}, True
    ndt_consistent = beta_med is not None and abs(beta_med) < 0.5 * F['beta_deg']
    # a fast step (>= 80 % of it within 0.5 s of detection, then flat) is a pose jump: a gyro
    # error cannot rotate the heading residual that quickly and then stop. A slow plateau is
    # ambiguous (a transient gyro error looks the same) and needs NDT's own heading-vs-travel
    # inconsistency (beta) to call it a pose offset.
    j5 = np.searchsorted(tt, det + 0.5)
    quick = (te - det >= 1.0 and abs(dC) > 3 * F['R1_deg'] and dense
             and abs(C[min(j5, len(C) - 1)]) >= 0.8 * abs(dC))
    slow_ok = beta_med is not None and abs(beta_med) > 0.5 * F['beta_deg'] and np.sign(beta_med) == -np.sign(dC)
    if plateau and not ndt_consistent and (quick or slow_ok):
        info.update(kind='ndt_yaw', dyaw_deg=round(dC, 2), via='heading step')
        return info, {'kind': 'ndt', 'dyaw': math.radians(dC), 'dlat': 0.0, 'ramp_s': 0.0}, True
    if abs(dC) <= F['R1_deg'] and abs(lat_jump) > F['L1_m'] and te - det >= 1.0:
        info.update(kind='ndt_lat', dlat_m=round(lat_jump, 2), via='sideways jump')
        return info, {'kind': 'ndt', 'dyaw': 0.0, 'dlat': lat_jump, 'ramp_s': 0.0}, True
    # gyro side: a heading residual that keeps growing while NDT stays self-consistent
    g, w = s['g'][m], s['w_ndt'][m]
    if abs(dC) <= F['R1_deg'] and not (np.std(s['graw'][(s['graw'][:, 0] >= te - 1.0) & (s['graw'][:, 0] <= te), 1])
                                        < F['frozen_sd']):
        # the alarm was not confirmed: the accumulated residual is back under the floor (a noisy
        # NDT, e.g. 5 % decimation, against which a scale fit of c * w finds k ~ 0.1). No action.
        info.update(kind='unconfirmed', via='residual under the floor')
        return info, {'kind': 'unconfirmed'}, te - det >= MAX_EVID_S
    e = g - w
    moving = float(np.median(s['v'][m])) > 1.0
    # frozen while driving (parked, the gyro reads 0): the raw gyro over the last 1 s (the 0.5 s
    # averages at the window start still mix in pre-fault samples)
    gr = s['graw']
    gl = gr[(gr[:, 0] >= te - 1.0) & (gr[:, 0] <= te), 1]
    if len(gl) >= 10 and np.std(gl) < F['frozen_sd'] and moving and s['v_of'](te - 1.0) > 1.0:
        info.update(kind='stuck', stuck_rads=round(float(np.mean(gl)), 4), via='gyro frozen')
        return info, {'kind': 'stuck'}, True
    sse_b = float(((e - np.median(e)) ** 2).sum())
    ww = float((w * w).sum())
    # bias: e constant; scale: e proportional to the yaw rate. The two are identifiable only if w
    # varies: at a near-constant yaw rate c * w mimics a constant. So the scale fit needs either
    # |w| > 0.02 rad/s on average or w varying (std > 0.3 x mean |w|: goal_012 pulling away from a
    # light, w rising from 0.002 to 0.01 rad/s with the residual rising in proportion). Otherwise
    # only a bias is fitted, and a bias call is conclusive only if the residual after detection
    # is steady.
    mw = float(np.mean(np.abs(w)))
    ident = mw > 0.02 or float(np.std(w)) > 0.3 * mw
    # A gain fault keeps the sign (k = 1 + c > 0). Under a bias the closed loop steers against
    # the drifting EKF heading, so the true yaw rate becomes anti-correlated with the residual
    # and an unconstrained fit reads it as k < 0 (seen on every bias trial).
    # The gyro must also see NDT's rotation pattern (corr(g, w) > CORR_MIN): with a noisy NDT
    # (decimation) the regression of e = g - w on a noisy w is pulled to c = -1 (errors in
    # variables) although the gyro is fine.
    corr = float(np.corrcoef(g, w)[0, 1]) if np.std(g) > 0 and np.std(w) > 0 else 0.0
    info['corr_gw'] = round(corr, 2)
    if ident and ww > 0 and corr > CORR_MIN and 1 + float((e * w).sum() / ww) > K_MIN:
        c = float((e * w).sum() / ww)
        sse_c = float(((e - c * w) ** 2).sum())
    else:
        c, sse_c = 0.0, float('inf')
    ep = e[tt >= det + 0.5]                      # 0.5 s averages fully after detection
    steady = len(ep) >= 5 and np.std(ep) < STEADY_FRAC * abs(float(np.median(ep)))
    separable = (sse_c < 0.5 * sse_b) or (sse_b < 0.5 * sse_c) or (not ident and steady)
    conclusive = te - det >= EVID_S and (separable or te - det >= MAX_EVID_S)
    if not sse_c < sse_b and te - det < MAX_EVID_S:
        # a bias is a steady residual rate: still accelerating -> wait for more evidence
        h = np.searchsorted(tt, det + 0.5 * (te - det))
        s1 = (C[h] - C[0]) / max(tt[h] - tt[0], 1e-3)
        s2 = (C[-1] - C[h]) / max(tt[-1] - tt[h], 1e-3)
        if abs(s2 - s1) > 0.3 * max(abs(s1), abs(s2)):
            conclusive = False
    if sse_c < sse_b:
        info.update(kind='scale', k=round(1 + c, 3), via='gyro vs NDT rate')
        return info, {'kind': 'scale', 'k': 1 + c}, conclusive
    info.update(kind='bias', b_rads=round(float(np.median(e)), 4), via='gyro vs NDT rate')
    return info, {'kind': 'bias', 'b': float(np.median(e))}, conclusive


def decide(s, det):
    """Earliest conclusive attribution on a growing evidence window (0.5 s steps)."""
    te = det + 0.5
    info = win = None
    while te <= det + MAX_EVID_S + 1e-6:
        info, win, ok = classify(s, det, te)
        if ok:
            return info, win, te
        te += 0.5
    return info, win, det + MAX_EVID_S


# ── surrogate runs ───────────────────────────────────────────────────────────
def est_windows(est, on, off):
    if est['kind'] == 'unconfirmed':
        return []
    w = dict(est)
    w.update(on=on, off=off)
    if w['kind'] == 'bias':
        w.update(k=1.0, rate=0.0, max=0.0)
    elif w['kind'] == 'scale':
        w.update(b=0.0, rate=0.0, max=0.0)
    elif w['kind'] == 'stuck':
        w.update(b=0.0, k=1.0, rate=0.0, max=0.0)
    return [w]


def corrected_windows(true_wins, est, t_r):
    """True fault with the framework's correction from t_r. The correction depends only on the
    attribution: gyro side -> the gyro is replaced by the NDT-derived yaw rate (the fault is gone
    from t_r, an idealisation: no substitution noise); pose side -> the estimated NDT offset is
    subtracted (a ramp is tracked with the evidence lag when attributed as a heading offset).
    A wrong attribution corrects nothing."""
    pose_est = est['kind'] == 'ndt'
    if est['kind'] in ('ndt_lost', 'unconfirmed'):
        return list(true_wins)               # nothing to correct: the reference is absent
    out = []
    for w in true_wins:
        if w['kind'] == 'ndt':
            w = dict(w)
            if pose_est:
                w['corr_t'] = t_r
                if w.get('ramp_s', 0) > 0 and est.get('dyaw', 0.0):
                    w['corr_lag_s'] = EVID_S
                    w['corr_ratio_yaw'] = w['corr_ratio_lat'] = 1.0
                else:
                    w['corr_lag_s'] = 0.0
                    w['corr_ratio_yaw'] = (est.get('dyaw', 0.0) / w['dyaw']) if w['dyaw'] else 0.0
                    w['corr_ratio_lat'] = (est.get('dlat', 0.0) / w['dlat']) if w['dlat'] else 0.0
            out.append(w)
            continue
        if pose_est or w['off'] <= t_r:
            out.append(w)
            continue
        if w['on'] < t_r:
            out.append(dict(w, off=t_r))
    return out


def stop_profile(gt, t_r):
    prof = gt.copy()
    v0 = float(np.interp(t_r, gt[:, 0], gt[:, 4]))
    m = gt[:, 0] >= t_r
    prof[m, 4] = np.minimum(gt[m, 4], np.maximum(0.0, v0 - STOP_DECEL * (gt[m, 0] - t_r)))
    return prof


def sim_outcome(key, wins, onset, t_end, prof=None, seed=0):
    z = P.load_cache(key)
    goal = key.split('__')[1]
    route, sdf = P._route(goal), P._sdf()
    gt = z['gt'] if prof is None else prof
    t0 = max(gt[0, 0] + 1, onset - 15.0)
    L = P.simulate(route, sdf, gt, t0, t_end, wins, seed=seed)
    s = P.summarize_series(L['t'], L['psi'], L['lat_err'], L['tlat'], L['margin'],
                           L['t'][L['ndt'] > 0.5], onset, t_end)
    return {'consequential': bool(s['departure'] or s['lane_exit']),
            'departure_s': s['departure_s'], 'lane_exit_s': s['lane_exit_s'],
            'peak_dev_m': s['peak_dev_m'], 'peak_psi_deg': s['peak_psi_deg']}


def recorded_outcome(key, onset, t_end):
    z = P.load_cache(key)
    goal = key.split('__')[1]
    route, sdf = P._route(goal), P._sdf()
    t, psi, lat, tlat, mg = P.recorded_series(z, route, sdf)
    s = P.summarize_series(t, psi, lat, tlat, mg, z['ndt'][:, 0], onset, t_end)
    mon = P.recorded_monitors(z, onset, t_end)
    first = [v for k, v in mon.items() if k in ('ekf_error', 'lem_error', 'pose_instability', 'ndt_warn',
                                               'aeb', 'mrm') and isinstance(v, (int, float))]
    return {'consequential': bool(s['departure'] or s['lane_exit']), 'departure_s': s['departure_s'],
            'lane_exit_s': s['lane_exit_s'], 'peak_dev_m': s['peak_dev_m'],
            'peak_psi_deg': s['peak_psi_deg'], 'monitors': mon,
            'aw_first_error_s': min(first) if first else None, 'aw_mrm_s': mon.get('mrm')}


def first_t(o):
    xs = [x for x in (o.get('departure_s'), o.get('lane_exit_s')) if x is not None]
    return min(xs) if xs else None


# ── one trial ────────────────────────────────────────────────────────────────
def evaluate(key):
    z = P.load_cache(key)
    camp = key.split('__')[0]
    run_dir = trial_dir(key)
    gt = z['gt']
    if camp.startswith('lidar_'):
        fam = 'lidar'
        lf, lp, onset, off, tw = lidar_truth(run_dir, z)
        true_wins = [tw] if tw else None
        truth = {'fault': lf, **{k: v for k, v in lp.items() if k not in ('schedule', 'onset_gate')}}
        if onset is None:
            return {'trial': key, 'family': fam, 'skipped': 'no onset'}
    else:
        fam = 'imu'
        fault = json.loads(str(z['fault']))
        true_wins = P.windows_from_fault(fault, z['fw'])
        onset = true_wins[0]['on']
        offs = [w['off'] for w in true_wins if w['off'] < 1e11]
        off = max(offs) if offs else gt[-1, 0]
        truth = {'fault': fault.get('imu_fault'), **{k: v for k, v in fault.get('imu_params', {}).items()
                                                      if k != 'onset_gate'}}
    t_end_rec = min(gt[-1, 0] - 1, off + 10.0)
    st = json.load(open(os.path.join(run_dir, 'result.json')))['status'] if run_dir else None
    res = {'trial': key, 'family': fam, 'campaign': camp, 'truth': truth, 'aw_status': st,
           'onset_t': round(float(onset), 2), 'window_s': round(float(off - onset), 1)}
    rec = recorded_outcome(key, onset, t_end_rec)
    res['autoware'] = rec
    s = signals(z)
    det, chan, pre_fa = detect(s, onset, off)
    res['pre_onset_false_alarm'] = pre_fa
    res['detect_s'] = None if det is None else round(det - onset, 2)
    res['channel'] = chan
    rec_t = first_t(rec)
    if det is None:
        res['verdict'] = 'not detected'
        return res
    if chan == 'lost':
        # the reference is gone: nothing to size or correct. Predict dead reckoning (NDT silent,
        # assumed to persist); the truth is the observed silence.
        gap = next(g for g in lost_alarms(s) if g[0] == det)
        est_info = {'kind': 'ndt_lost', 'via': 'NDT silent while moving', 'evidence_s': 0.0}
        est_win = {'kind': 'ndt_lost'}
        t_ev = det
        if true_wins is None:
            true_wins = [{'on': gap[1], 'off': gap[2], 'kind': 'ndt_lost'}]
            res['truth']['observed_silence_s'] = round(gap[2] - gap[1], 1)
    else:
        est_info, est_win, t_ev = decide(s, det)
    res['estimate'] = est_info
    t_r = t_ev + ACT_S
    res['decision_s'] = round(t_r - onset, 2)
    t_h = min(gt[-1, 0] - 1, det + HORIZON_S)
    # 3 predict (estimated fault, persists)
    pw = est_windows(est_win, det - 0.5, t_h + 1)
    pred = sim_outcome(key, pw, onset, t_h)
    res['predicted_none'] = pred
    # fidelity: surrogate with the true fault, no response, same horizon
    if true_wins:
        res['fidelity_true_none'] = sim_outcome(key, true_wins, onset, t_h)
        res['cf_correct'] = sim_outcome(key, corrected_windows(true_wins, est_win, t_r), onset, t_h)
        res['cf_stop'] = sim_outcome(key, true_wins, onset, t_h, prof=stop_profile(gt, t_r))
    # recorded outcome within the same horizon
    rec_h = recorded_outcome(key, onset, t_h)
    res['autoware_horizon'] = {k: rec_h[k] for k in ('consequential', 'departure_s', 'lane_exit_s', 'peak_dev_m')}
    # Layer 3 in the framework's own model (ESTIMATED fault): the least disruptive response
    # predicted safe. monitor = no action; correct = the estimate removed from t_r; stop.
    p_corr = sim_outcome(key, corrected_windows(pw, est_win, t_r), onset, t_h)
    p_stop = sim_outcome(key, pw, onset, t_h, prof=stop_profile(gt, t_r))
    res['predicted_correct'], res['predicted_stop'] = p_corr, p_stop
    if not pred['consequential']:
        choice = 'monitor'
    elif not p_corr['consequential'] and est_win['kind'] != 'ndt_lost':
        choice = 'correct'
    else:
        choice = 'stop'
    res['choice'] = choice
    # the chosen response against the TRUE fault: monitor = what actually happened (recorded)
    res['chosen_outcome'] = (res['autoware_horizon'] if choice == 'monitor' else
                             res.get('cf_correct') if choice == 'correct' else res.get('cf_stop'))
    pt = first_t(pred)
    res['predicted_deadline_s'] = pt
    res['lead_s'] = None if rec_t is None else round(rec_t - (det - onset), 2)
    res['aw_lead_s'] = (None if rec_t is None or rec['aw_first_error_s'] is None
                        else round(rec_t - rec['aw_first_error_s'], 2))
    return res


# ── report ───────────────────────────────────────────────────────────────────
def f(x, nd=1):
    if x is None:
        return '–'
    if isinstance(x, bool):
        return 'yes' if x else 'no'
    return f'{x:.{nd}f}' if isinstance(x, float) else str(x)


def tag(o):
    if o is None:
        return '–'
    t = first_t(o)
    return f"CONSEQ@{f(t)}" if o['consequential'] else f"ok ({f(o['peak_dev_m'], 2)} m)"


def truth_str(r):
    tr = r['truth']
    if r['family'] == 'lidar':
        bits = [f"{k}={v}" for k, v in tr.items() if k not in ('fault', 'onset_delay_s', 'sensors')]
        return f"{tr['fault']} " + ' '.join(bits)
    k = tr.get('fault', '')
    if k == 'imu_bias':
        return f"bias {tr.get('gyro_bias_rads')} rad/s"
    if k == 'imu_scale_factor':
        return f"scale x{tr.get('gyro_scale_factor')}"
    return k.replace('imu_', '')


def est_str(e):
    if not e:
        return '–'
    k = e['kind']
    return {'ndt_yaw': f"NDT yaw {e.get('dyaw_deg')}°", 'ndt_lat': f"NDT lat {e.get('dlat_m')} m",
            'stuck': 'gyro stuck', 'scale': f"scale x{e.get('k')}", 'ndt_lost': 'NDT lost',
            'unconfirmed': 'unconfirmed',
            'bias': f"bias {e.get('b_rads')} rad/s"}[k]


def report(rows, controls=(), split='dev'):
    F = floors()
    L = [f"# Framework vs Autoware, offline: {split} split (generated by framework_offline_eval.py)\n",
         f"Nominal floors ({F['n']} trials): |R1| max {F['R1_nom_max']:.2f}°, |L1| max {F['L1_nom_max']:.2f} m, "
         f"|beta| max {F['beta_nom_max']:.2f}°; thresholds x1.2. Times in s after fault onset. "
         f"Horizon: detection + {HORIZON_S:.0f} s. Response acts {ACT_S:.1f} s after the evidence window "
         f"(attribution on a growing window, 0.5 s steps, up to {MAX_EVID_S:.0f} s; column 'act' = decision + {ACT_S} s).\n",
         '| trial | fault (truth) | Autoware: outcome / first monitor | detect | act | estimate | '
         'predicted (est., no response) | surrogate fidelity (true, none) | correct (true) | stop (true) | '
         'chosen -> outcome |',
         '|' + '---|' * 11]
    for r in rows:
        if r.get('skipped'):
            continue
        aw = r['autoware_horizon'] if 'autoware_horizon' in r else r['autoware']
        awm = r['autoware'].get('aw_first_error_s')
        stt = '' if r.get('aw_status') in (None, 'goal_reached') else f" [{r['aw_status']}]"
        L.append(f"| {r['trial'].replace('__', ' ').replace('goal_0', 'g')[:48]} | {truth_str(r)} | "
                 f"{tag(aw)}{stt} / {f(awm)} | {f(r['detect_s'], 2)} | {f(r.get('decision_s'), 1)} | {est_str(r.get('estimate'))} | "
                 f"{tag(r.get('predicted_none'))} | {tag(r.get('fidelity_true_none'))} | "
                 f"{tag(r.get('cf_correct'))} | {tag(r.get('cf_stop'))} | "
                 f"{r.get('choice', '–')} -> {tag(r.get('chosen_outcome'))} |")
    L += ['', summary(rows)]
    if controls:
        n_c = sum(c['consistency_alarms'] for c in controls)
        n_l = sum(c['lost_alarms'] for c in controls)
        hrs = sum(c['drive_s'] for c in controls) / 3600
        L += [f"**Controls** (fault-free drives through the same pipeline, not used for the floors): "
              f"{len(controls)} trials, {hrs:.2f} h; consistency alarms {n_c}, reference-lost alarms {n_l}; "
              f"trials with any alarm: {sum(1 for c in controls if c['consistency_alarms'] or c['lost_alarms'])}", '']
    return '\n'.join(L) + '\n'


def summary(rows):
    out = ['## Summary', '']
    for fam in ('imu', 'lidar'):
        R = [r for r in rows if r.get('family') == fam and not r.get('skipped')]
        if not R:
            continue
        aw_c = [r for r in R if r['autoware_horizon' if 'autoware_horizon' in r else 'autoware']['consequential']]
        det = [r for r in R if r.get('detect_s') is not None]
        fid = [r for r in det if r.get('fidelity_true_none') is not None]
        fid_ok = [r for r in fid if r['fidelity_true_none']['consequential'] == r['autoware_horizon']['consequential']]
        pred_ok = [r for r in fid_ok if r['predicted_none']['consequential'] == r['autoware_horizon']['consequential']]
        ch = [r for r in fid_ok if r.get('chosen_outcome') is not None]
        prevented = [r for r in ch if r['autoware_horizon']['consequential'] and not r['chosen_outcome']['consequential']]
        caused = [r for r in ch if not r['autoware_horizon']['consequential'] and r['chosen_outcome']['consequential']]
        conseq_ch = [r for r in ch if r['autoware_horizon']['consequential']]
        leads = [first_t(r['autoware_horizon']) - r['detect_s'] for r in det
                 if r['autoware_horizon']['consequential'] and first_t(r['autoware_horizon']) is not None]
        aw_first = [r['autoware']['aw_first_error_s'] for r in R if r['autoware'].get('aw_first_error_s') is not None]
        pre_fa = sum(1 for r in R if r.get('pre_onset_false_alarm'))
        n_lost = sum(1 for r in det if r.get('channel') == 'lost')
        harmless = [r for r in det if not r['autoware_horizon']['consequential']]
        acted = [r for r in harmless if r.get('choice') in ('correct', 'stop')]
        stops = [r for r in harmless if r.get('choice') == 'stop']
        choices = {}
        for r in ch:
            choices[r['choice']] = choices.get(r['choice'], 0) + 1
        out += [f"**{fam.upper()}** ({len(R)} fault trials; Autoware consequential within the horizon: {len(aw_c)})",
                f"- detected: {len(det)}/{len(R)}; of Autoware's consequential trials: "
                f"{sum(1 for r in aw_c if r.get('detect_s') is not None)}/{len(aw_c)}; median detection "
                f"{np.median([r['detect_s'] for r in det]):.2f} s after onset; lead to the consequence: median "
                f"{np.median(leads):.1f} s, min {min(leads):.1f} s" if leads else f"- detected: {len(det)}/{len(R)}",
                f"- Autoware's first error-level monitor: in {len(aw_first)}/{len(R)} trials, median "
                f"{np.median(aw_first):.1f} s after onset; MRM before a consequence: "
                f"{sum(1 for r in aw_c if r['autoware'].get('aw_mrm_s') is not None and r['autoware']['aw_mrm_s'] < (first_t(r['autoware_horizon']) or 1e9))}/{len(aw_c)}"
                if aw_first else "- Autoware's first error-level monitor: never",
                f"- surrogate fidelity (true fault, no response, consequential yes/no matches the trial): "
                f"{len(fid_ok)}/{len(fid)}; rows that miss are not evidence below",
                f"- predicted consequential yes/no (ESTIMATED fault) matches the trial: {len(pred_ok)}/{len(fid_ok)}",
                f"- chosen responses: {choices}; consequences prevented {len(prevented)}/{len(conseq_ch)}, "
                f"caused {len(caused)}",
                f"- detected by the reference-lost channel: {n_lost}",
                f"- detected but harmless in the trial ({len(harmless)}): acted on {len(acted)} "
                f"(correct {len(acted) - len(stops)}, stop {len(stops)}); stopping a harmless drive is "
                f"the disruption cost",
                f"- false alarms in the 60 s before onset: {pre_fa}/{len(R)} trials", '']
    return '\n'.join(out)


HELDOUT = os.path.join(REPO, 'experiments', 'configs', 'framework_eval_heldout.json')
CONTROL_CAMPAIGNS = ('lidar_relay_nominal', 'imu_sweep_nominal')


def heldout_keys():
    return set(json.load(open(HELDOUT))['lidar_trials'])


def imu_dev_keys():
    """The IMU trials the rules were developed on, listed by trial (2026-12-04). Before that
    the split was by campaign (IMU_CAMPAIGNS), which would put new imu_sweep_stuck_ttt06
    trials in dev; the list holds exactly the IMU trials that existed then, so the dev split
    is unchanged."""
    d = json.load(open(HELDOUT))
    return set(d['imu_dev_trials']) if 'imu_dev_trials' in d else None


def keys_for(families, split='dev'):
    """split: dev (the trials the rules were developed on), heldout (the manifest + the IMU
    sweep), all. Controls (fault-free drives) come back separately."""
    held = heldout_keys()
    imu_dev = imu_dev_keys()
    ks, ctrl = [], []
    for p in sorted(glob.glob(os.path.join(P.CACHE_DIR, '*__*__*.npz'))):
        k = os.path.basename(p)[:-4]
        c = k.split('__')[0]
        if c.startswith('lidar_'):
            if 'lidar' not in families or not trial_dir(k):
                continue
            is_held = k in held
        elif c.startswith('imu_') or c.startswith('h2_'):
            if 'imu' not in families:
                continue
            is_held = (k not in imu_dev) if imu_dev is not None else (c not in IMU_CAMPAIGNS)
        else:
            continue
        if split != 'all' and is_held != (split == 'heldout'):
            continue
        (ctrl if c in CONTROL_CAMPAIGNS or c in LIDAR_SKIP else ks).append(k)
    return ks, ctrl


def control_alarms(key):
    """A fault-free drive: every alarm either channel raises after the first 5 s."""
    z = P.load_cache(key)
    s = signals(z)
    F = floors()
    t = s['t']
    m = t > t[0] + 5
    hit = m & ((np.abs(s['R1']) > F['R1_deg']) | (np.abs(s['L1']) > F['L1_m']))
    lost = [a for a, _, _ in lost_alarms(s) if a > t[0] + 5]
    return {'trial': key, 'consistency_alarms': int(np.sum(np.diff(np.r_[0, hit.astype(int)]) == 1)),
            'lost_alarms': len(lost), 'drive_s': round(float(t[-1] - t[0]), 1),
            'first_alarm_t': (float(t[hit][0] - t[0]) if hit.any() else None)}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--families', default='imu,lidar')
    ap.add_argument('--only', default=None, help='substring filter on trial keys')
    ap.add_argument('--split', default='dev', choices=('dev', 'heldout', 'all'))
    ap.add_argument('--refloor', action='store_true', help='recompute the nominal floors and rewrite FLOOR_FILE')
    a = ap.parse_args()
    if a.refloor:
        json.dump(floors(recompute=True), open(FLOOR_FILE, 'w'), indent=1)
    ks, ctrl = keys_for(a.families.split(','), a.split)
    if a.only:
        ks = [k for k in ks if a.only in k]
        ctrl = [k for k in ctrl if a.only in k]
    floors()
    P._sdf()
    with Pool(a.jobs) as pool:
        rows = []
        for r in pool.imap(evaluate, ks):
            rows.append(r)
            print(r['trial'], r.get('detect_s'), est_str(r.get('estimate')), flush=True)
        ctl = list(pool.imap(control_alarms, ctrl))
    os.makedirs(OUT, exist_ok=True)
    tag_ = ('' if a.split == 'dev' else '_' + a.split) + ('' if not a.only else '_' + a.only)
    json.dump({'split': a.split, 'rows': rows, 'controls': ctl},
              open(os.path.join(OUT, f'eval{tag_}.json'), 'w'), indent=1, default=P._json)
    md = report(rows, ctl, a.split)
    open(os.path.join(OUT, f'eval{tag_}.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
