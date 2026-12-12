#!/usr/bin/env python3
"""Framework evaluator v3 (2026-12-05): v2's response stage driven by the per-sensor error
model (explain_v3s: slip-aware K, review notes sections 1, 3 and 7) instead of v2's six named
fault models. framework_eval_v2.py and the twin (predict_imu_sweep.simulate) are NOT edited;
the twin's two fault hooks are wrapped here at import (every pre-existing window kind behaves
exactly as before).

What changes from v2
1 DETECT   v2's alarms + the K alarm (steering witness, explain_v3.detect).
2 EXPLAIN  explain_v3s: hypothesis = which sensor (gyro / NDT / steering / none); each sensor's
           error = b + d t + c w (gyro), a + d t (NDT heading, NDT lateral), b + c delta
           (steering), or a free spline. Side, plausible set, settling as in explain_v3.
3 TWIN     each plausible model becomes a twin fault window in SENSOR space:
             gyro_gen  gyro output += b + d (t - tau) + c w_true + spline(t)   (c uses the twin's
                       own yaw rate: a scale error stays state-dependent in the future)
             ndt_gen   NDT pose offset (yaw, lateral) = sampled on [tau, decision], continued
                       at its last rate
           plus the error FUTURES of the best model (section 7), from the decision on:
             hold      the error stops changing (gyro: rate error 0; NDT: offset frozen)
             trend     the error keeps its last-1 s rate
             up / down the largest rate seen in the last 2 s after tau, either sign
           Each future is one more hypothesis the response must be safe under. --no-futures
           runs the plausible models alone (the cost of the band, measured).
4 RESPOND  as v2 (hold-out at side + ACT_S; least disruptive of monitor / correct / stop safe
           under every hypothesis at decision + ACT_S), except
             correct (NDT side): NDT back on with the estimate subtracted. In the prediction each
                       hypothesis is corrected by its own estimate, which keeps being re-fitted
                       and so follows the error with a TRACK_S = 2 s lag (v2's lag for a ramp),
                       holding its decision value first. Against the true fault (the counter-
                       factual) the BEST estimate's extrapolation is subtracted, no tracking
                       (conservative). Gyro side: substitution, as v2.
             steering side: the steering witness is dropped (K); localization does not use it,
                       so the twin outcome is the no-response one and the choice is monitor.
  Twin horizon 60 s (review: twin_horizon.md, a shorter horizon passes monitor where it fails).

  Early check at the hold-out: one-term models only, no futures (multi-term fits are not
  identified one sample after the change). Gyro gain bounded to [0, 2] (explain_v3.C_MAX = 1).

  Added 2026-12-05 (twin_v3.py, twin_fidelity_v3.py):
  --plant identified[_planned]   (kinematic_planned also exists, for the decomposition)
                       the twin's car is the plant identified on the 6 nominal drives (understeer,
                       sideslip, AWSIM's fast steering); the controller stays Autoware's MPC. Holding
                       out / correcting the gyro now substitutes the slip-aware kinematic yaw rate
                       (window kind 'subst'), with its modelled error, instead of a perfect gyro.
  --live-info          the response's predictions use only what a live supervisor has at decision
                       time: the EKF estimate history for the start state and speed so far, and a
                       speed prior after it (median speed by route position over the goal's fault-
                       free drives, approached from the current speed). Rollouts start 15 s before
                       the ALARM, not the true onset. Counterfactuals against the true fault keep
                       the recorded speed (they stand in for reality).

  python3 framework_eval_v3.py [--jobs 6] [--split dev|heldout|all] [--only SUBSTR] [--no-futures]
                               [--plant kinematic|identified] [--live-info]
Writes experiments/analysis/framework_eval/v3_eval{_split}{_nofut}{_id}{_live}.json/.md, with v2's
rows for the same trials alongside.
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
import framework_eval_v2 as V  # noqa: E402
import explain_v3s as XS       # noqa: E402
import twin_v3 as TW            # noqa: E402

X = XS.B                        # explain_v3 module with SLIP on
X.C_MAX = 1.0                   # gyro gain within [0, 2]: frozen (c = -1) to a 2x over-read; an unidentified
                                # scale term (c = -103 one sample after onset) otherwise spins the twin
P, E = V.P, V.E
OUT = V.OUT
ACT_S = V.ACT_S
STOPS = V.STOPS
FUTURES = True
NDT_DT = 0.1
TRACK_S = E.EVID_S      # after 'correct' the NDT estimate keeps being re-fitted; it follows the error
                        # with this lag (v2's lag for a ramp), holding its value at the decision first
SIMPLE = ('gyro:b', 'gyro:c', 'ndt_yaw:a', 'ndt_lat:a')   # early-check models (v2's level models)
PLANT_NAME = 'kinematic'
LIVE_INFO = False
HOLD_NDT = 'drop'       # --hold-correct: at the NDT side decision, 'correct' NDT with the current
                        # estimate (act first, verify after) instead of 'drop'ping it until the decision
GUARD_RELEASE_M = 0.0   # --guard-release: the guard applied only to 'monitor' (releasing a correction /
                        # doing nothing), the one choice that leaves the fault in the loop
GUARD_M = 0.0           # --guard: predictions (not the scoring) treat the road edge as this much closer
PRIOR_TAU_S = 2.0       # live speed prior: current speed relaxes to the prior with this time constant

# ── twin hooks (wrapped, original behaviour kept for every existing window kind) ──
_orig_gyro, _orig_ndt = P.faulted_gyro, P.ndt_offset


def _gyro(w, t, windows, state):
    g = _orig_gyro(w, t, windows, state)
    for win in windows:
        if win.get('kind') == 'gyro_gen' and win['on'] <= t < win['off']:
            e = win.get('b', 0.0) + win.get('d', 0.0) * (t - win['tau']) + win.get('c', 0.0) * w
            if win.get('sk') is not None:
                e += float(np.interp(t, win['sk'], win['sv']))
            g += e
    return g


def _ndt(t, windows):
    oy, ol = _orig_ndt(t, windows)
    for win in windows:
        if win.get('kind') == 'ndt_gen' and win['on'] <= t < win['off']:
            tg, te_ = win['tg'], t
            if win.get('track_from') is not None:      # framework correction tracking with a lag
                te_ = max(t - win['lag'], win['track_from'])
            if te_ < tg[0]:
                continue
            if te_ <= tg[-1]:
                y_, l_ = np.interp(te_, tg, win['yy']), np.interp(te_, tg, win['ll'])
            else:
                y_ = win['yy'][-1] + win['sy'] * (te_ - tg[-1])
                l_ = win['ll'][-1] + win['sl'] * (te_ - tg[-1])
            oy += win.get('sign', 1.0) * y_
            ol += win.get('sign', 1.0) * l_
    return oy, ol


P.faulted_gyro, P.ndt_offset = _gyro, _ndt
_NDT_FLAG = {'kind': 'ndt', 'dyaw': 0.0, 'dlat': 0.0, 'on': 0.0, 'off': 0.0}   # switches the twin's NDT hook on


def _with_flag(wins):
    if any(w.get('kind') == 'ndt_gen' for w in wins) and not any(w.get('kind') == 'ndt' for w in wins):
        wins = wins + [dict(_NDT_FLAG)]
    return wins


# ── fitted model -> sensor-space error ───────────────────────────────────────
def _wkin(ch):
    return np.gradient(ch['Wk'], ch['t'])


def _knots(ws, te):
    k = list(np.arange(ws, te - 0.3 + 1e-9, X.KNOT_S))
    if te - k[-1] > 1e-6:
        k.append(te)
    return np.array(k)


def sensor_curve(ch, f, ws, te, tt):
    """Error of the suspected sensor at times tt (<= te): gyro rate error (rad/s), or NDT
    (yaw rad, lateral m). Same parameterisation as explain_v3's columns."""
    s, terms, th = f['sensor'], f['terms'], list(f['theta'])
    tau = f['tau'] if terms != 'spline' else ws
    a = (tt >= tau).astype(float)
    if s == 'gyro':
        if terms == 'spline':
            return np.interp(tt, _knots(ws, te), th)
        wk = np.interp(tt, ch['t'], _wkin(ch))
        e = np.zeros_like(tt)
        for k, v in zip(terms, th):
            e += v * (a if k == 'b' else a * (tt - tau) if k == 'd' else a * wk)
        return e
    comps = {'ndt_yaw': ('yaw',), 'ndt_lat': ('lat',), 'ndt_both': ('yaw', 'lat')}[s]
    out = {'yaw': np.zeros_like(tt), 'lat': np.zeros_like(tt)}
    if terms == 'spline':
        kn = _knots(ws, te)
        n = len(kn)
        for i, c in enumerate(comps):
            r = np.interp(tt, kn, th[i * n:(i + 1) * n])
            out[c] = np.r_[0.0, np.cumsum(0.5 * (r[1:] + r[:-1]) * np.diff(tt))]
    else:
        i = 0
        for c in comps:
            for k in terms:
                out[c] += th[i] * (a if k == 'a' else a * (tt - tau))
                i += 1
    return np.c_[out['yaw'], out['lat']]


def model_window(ch, f, ws, te, t_off):
    """Twin window for a fitted model, extrapolated by its own structure."""
    s, terms = f['sensor'], f['terms']
    if s == 'gyro':
        if terms == 'spline':
            kn = _knots(ws, te)
            return {'kind': 'gyro_gen', 'on': ws, 'off': t_off, 'tau': ws, 'sk': list(kn), 'sv': list(f['theta'])}
        d = dict(zip(terms, f['theta']))
        return {'kind': 'gyro_gen', 'on': f['tau'], 'off': t_off, 'tau': f['tau'],
                'b': d.get('b', 0.0), 'd': d.get('d', 0.0), 'c': d.get('c', 0.0)}
    if s.startswith('ndt'):
        on = ws if terms == 'spline' else f['tau']
        tg = np.arange(on, te + 1e-9, NDT_DT)
        if len(tg) < 2:
            tg = np.array([on, te + NDT_DT])
        e = sensor_curve(ch, f, ws, te, tg)
        n = min(10, len(tg) - 1)
        sy = (e[-1, 0] - e[-1 - n, 0]) / (tg[-1] - tg[-1 - n])
        sl = (e[-1, 1] - e[-1 - n, 1]) / (tg[-1] - tg[-1 - n])
        if terms != 'spline':            # exact slope of the parametric model
            sy = sl = 0.0
            comps = {'ndt_yaw': ('yaw',), 'ndt_lat': ('lat',), 'ndt_both': ('yaw', 'lat')}[s]
            i = 0
            for c in comps:
                for k in terms:
                    if k == 'd':
                        if c == 'yaw':
                            sy = f['theta'][i]
                        else:
                            sl = f['theta'][i]
                    i += 1
        return {'kind': 'ndt_gen', 'on': on, 'off': t_off, 'tg': list(tg), 'yy': list(e[:, 0]),
                'll': list(e[:, 1]), 'sy': float(sy), 'sl': float(sl)}
    return None                                 # steering: no twin effect (not used by localization)


def future_windows(ch, f, ws, te, t_off):
    """The best model up to te, then hold / trend / up / down (sensor space)."""
    tau = f['tau'] if f['terms'] != 'spline' else ws
    tt = np.arange(max(ws, tau), te + 1e-9, NDT_DT)
    if len(tt) < 3:
        return {}
    e = sensor_curve(ch, f, ws, te, tt)
    out = {}
    if f['sensor'] == 'gyro':
        base = dict(model_window(ch, f, ws, te, te))     # the fitted error up to te
        r_now = float(np.mean(e[tt >= te - 1.0]))
        r_max = float(np.max(np.abs(e[tt >= te - 2.0])))
        sg = 1.0 if r_now >= 0 else -1.0
        for nm, val in (('hold', 0.0), ('trend', r_now), ('up', sg * r_max), ('down', -sg * r_max)):
            out['fut:' + nm] = [base, {'kind': 'gyro_gen', 'on': te, 'off': t_off, 'tau': te, 'b': val}]
        return out
    if f['sensor'].startswith('ndt'):
        rates = np.diff(e, axis=0) / NDT_DT
        t0 = tt[:-1]
        l1, l2 = t0 >= te - 1.0, t0 >= te - 2.0
        r_now = rates[l1].mean(axis=0) if l1.any() else np.zeros(2)
        r_max = np.abs(rates[l2]).max(axis=0) if l2.any() else np.abs(r_now)
        sg = np.where(r_now >= 0, 1.0, -1.0)
        for nm, r in (('hold', np.zeros(2)), ('trend', r_now), ('up', sg * r_max), ('down', -sg * r_max)):
            tg = list(tt)
            out['fut:' + nm] = [{'kind': 'ndt_gen', 'on': tt[0], 'off': t_off, 'tg': tg, 'yy': list(e[:, 0]),
                                 'll': list(e[:, 1]), 'sy': float(r[0]), 'sl': float(r[1])}]
        return out
    return {}


# ── responses ────────────────────────────────────────────────────────────────
GYRO_KINDS = V.GYRO_KINDS + ('gyro_gen',)


def _cut(w, cuts):
    pieces = [(w['on'], w['off'])]
    for a, b in cuts:
        nxt = []
        for lo, hi in pieces:
            if hi <= a or lo >= b:
                nxt.append((lo, hi))
                continue
            if lo < a:
                nxt.append((lo, a))
            if hi > b:
                nxt.append((b, hi))
        pieces = nxt
    return [dict(w, on=lo, off=hi) for lo, hi in pieces if hi > lo]


def plan_windows(wins, hold_side, t_hold, action, t_r, corr=None, track=False, hold_corr=None):
    """v2's plan_windows for sensor-space windows. corr: the best estimate's windows, used by
    'correct' on the NDT side (subtracted from t_r on).
    NDT hold-out (t_hold to the action at t_r; to the end for stop): HOLD_NDT 'drop' = NDT lost;
    'correct' = NDT corrected by hold_corr (the estimate at the side decision, untracked, for
    counterfactual scoring) or, when hold_corr is None (predictions), by the hypothesis' own windows
    tracked from t_hold; hold_corr == [] falls back to drop."""
    if action == 'none':
        return _with_flag([dict(w) for w in wins])
    end_hold = t_r if action in ('monitor', 'correct') else float('inf')
    corr_side = None
    if action == 'correct':
        corr_side = hold_side
    out = []
    for w in wins:
        if w['kind'] in GYRO_KINDS:
            cuts = []
            if hold_side == 'gyro':
                cuts.append((t_hold, end_hold if corr_side != 'gyro' else float('inf')))
            if corr_side == 'gyro':
                cuts.append((t_r, float('inf')))
            out += _cut(dict(w), cuts)
        else:
            out.append(dict(w))
    if corr_side == 'ndt' and corr:
        for c in corr:
            if c['kind'] == 'ndt_gen':
                cc = dict(c, sign=-1.0, on=max(c['on'], t_r))
                if track:
                    cc.update(track_from=t_r, lag=TRACK_S)
                out.append(cc)
    if hold_side == 'ndt' and t_hold is not None and end_hold > t_hold:
        hc = None
        if HOLD_NDT == 'correct':
            hc = [dict(w, track_from=t_hold, lag=TRACK_S) for w in wins if w.get('kind') == 'ndt_gen'] \
                if hold_corr is None else [dict(w) for w in hold_corr if w and w.get('kind') == 'ndt_gen']
        if hc:
            for c in hc:
                out.append(dict(c, sign=-1.0, on=max(c['on'], t_hold), off=min(c['off'], end_hold)))
        else:
            out.append({'kind': 'ndt_lost', 'on': t_hold, 'off': end_hold})
    # gyro held out / corrected: the slip-aware kinematic yaw rate replaces it (twin_v3 'subst';
    # exact with the kinematic plant, so v3's earlier results are unchanged there)
    subs = []
    if hold_side == 'gyro' and t_hold is not None:
        subs.append((t_hold, end_hold if corr_side != 'gyro' else 1e12))
    if corr_side == 'gyro':
        subs.append((t_r, 1e12))
    out += [{'kind': 'subst', 'on': a_, 'off': min(b_, 1e12)} for a_, b_ in subs if b_ > a_]
    return _with_flag(out)


def run(key, wins, onset, t_h, prof=None):
    return E.sim_outcome(key, _with_flag(wins), onset, t_h, prof=prof)


def run_pred(key, wins, onset, t_h, prof=None, guard=None):
    """A prediction: run() with the road edge `guard` (default GUARD_M) closer (the twin's own
    error, from twin_fidelity_v3: median peak-deviation error 0.08 m). Counterfactual scoring uses run()."""
    g = GUARD_M if guard is None else guard
    if g <= 0:
        return run(key, wins, onset, t_h, prof)
    hw = P.P['half_width']
    P.P['half_width'] = hw + g
    try:
        return run(key, wins, onset, t_h, prof)
    finally:
        P.P['half_width'] = hw


def choose(key, gt, hyps, corr, hold_side, t_hold, t_r, onset, t_h, allow_monitor=True):
    """gt: the speed profile the predictions use (the recording, or the live profile)."""
    preds = {}
    pb = gt if LIVE_INFO else None
    for name, ws_ in hyps.items():
        preds[name] = {
            'none': run_pred(key, ws_, onset, t_h, prof=pb, guard=None if hold_side else max(GUARD_M, GUARD_RELEASE_M)),
            'monitor': run_pred(key, plan_windows(ws_, hold_side, t_hold, 'monitor', t_r), onset, t_h, prof=pb,
                                guard=max(GUARD_M, GUARD_RELEASE_M))
            if hold_side else None,
            # each hypothesis is corrected by its own (tracked) estimate: monitoring continues
            'correct': run_pred(key, plan_windows(ws_, hold_side, t_hold, 'correct', t_r, ws_, track=True), onset, t_h,
                           prof=pb),
            'stop': run_pred(key, plan_windows(ws_, hold_side, t_hold, 'stop', t_r), onset, t_h,
                        prof=V.stop_profile(gt, t_r, 'gate')),
        }

    def safe(opt):
        return all(p[opt] is not None and not p[opt]['consequential'] for p in preds.values())
    mon = 'monitor' if hold_side else 'none'
    if allow_monitor and all(not p[mon]['consequential'] for p in preds.values()):
        return 'monitor', preds
    if safe('correct'):
        return 'correct', preds
    return 'stop', preds


def hypotheses(ch, fits, sel, ws, te, side, t_off, futures=True, simple=False):
    """simple: one-term models only (the early check at the hold-out, about one sample after
    the change: multi-term and spline fits are not identified there)."""
    hyps = {}
    for m in sel['plausible']:
        if m == 'none' or X.SIDE[fits[m]['sensor']] != side:
            continue
        if simple and m not in SIMPLE:
            continue
        w = model_window(ch, fits[m], ws, te, t_off)
        if w is not None:
            hyps[m] = [w]
    best = sel['best']
    if simple and hyps:
        best = min(hyps, key=lambda m: sel['bic'][m])
    corr = [model_window(ch, fits[best], ws, te, t_off)] if X.SIDE[fits[best]['sensor']] == side else None
    if futures and best != 'none':
        hyps.update(future_windows(ch, fits[best], ws, te, t_off))
    return hyps, corr


# ── live information ─────────────────────────────────────────────────────────
_PRIOR = {}


def speed_prior(goal):
    """Median speed by route position over the goal's fault-free drives (moving samples only, so a
    red-light stop in one drive does not stall the prior). Returns (s grid, v)."""
    if goal not in _PRIOR:
        route = P._route(goal)
        grid = route.s
        V_ = []
        for pre in ('nominal', 'lidar_relay_nominal'):
            for k in sorted(os.path.basename(q)[:-4] for q in
                            glob.glob(os.path.join(P.CACHE_DIR, f'{pre}__{goal}__*.npz'))):
                g = P.load_cache(k)['gt'][::6]
                hint = int(route.s_of_xy(g[0, 1], g[0, 2]) / route.ds)
                ss = np.empty(len(g))
                for i in range(len(g)):
                    hint, ss[i], _, _ = route.nearest(g[i, 1], g[i, 2], hint)
                mv = g[:, 4] > 1.0
                o = np.argsort(ss[mv])
                V_.append(np.interp(grid, ss[mv][o], g[mv, 4][o]))
        _PRIOR[goal] = (grid, np.median(np.array(V_), axis=0))
    return _PRIOR[goal]


def live_prof(key, z, t_d, horizon=None):
    """The profile a live supervisor can build at t_d: the EKF estimate history up to t_d (pose,
    speed), then the route ahead driven at the speed prior, starting from the current speed."""
    goal = key.split('__')[1]
    route = P._route(goal)
    est = z['est']
    past = est[est[:, 0] <= t_d][:, :6]
    t0, x0, y0, _, v0, _ = past[-1]
    grid, vp = speed_prior(goal)
    hint = int(route.s_of_xy(x0, y0) / route.ds)
    _, s, _, _ = route.nearest(x0, y0, hint)
    dt = 0.05
    n = int(((horizon or E.HORIZON_S) + 20.0) / dt)
    fut = np.empty((n, 6))
    gap = v0 - float(np.interp(s, grid, vp))          # current speed minus the prior here
    for i in range(n):
        tt = t0 + (i + 1) * dt
        v = max(0.0, float(np.interp(s, grid, vp)) + gap * math.exp(-(i + 1) * dt / PRIOR_TAU_S))
        s = min(s + v * dt, grid[-1])
        k_, yaw = route.at(s)
        fut[i] = (tt, np.interp(s, route.s, route.x), np.interp(s, route.s, route.y), yaw, v, v * k_)
    return np.vstack([past, fut])


# ── one trial ────────────────────────────────────────────────────────────────
def evaluate(key):
    z = P.load_cache(key)
    camp = key.split('__')[0]
    run_dir = E.trial_dir(key)
    gt = z['gt']
    if camp.startswith(('lidar_', 'live_lidar_')):   # live LiDAR recordings too (live_eval)
        fam = 'lidar'
        lf, lp, onset, off, tw = E.lidar_truth(run_dir, z)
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
    res = {'trial': key, 'family': fam, 'campaign': camp, 'truth': truth,
           'onset_t': round(float(onset), 2), 'window_s': round(float(off - onset), 1)}
    ch = XS.channels(z)
    det, chan, pre_fa = XS.detect(ch, onset, off)
    res['pre_onset_false_alarm'] = pre_fa
    res['detect_s'] = None if det is None else round(det - onset, 2)
    res['channel'] = chan
    if det is None:
        res['verdict'] = 'not detected'
        return res
    t_h = min(gt[-1, 0] - 1, det + E.HORIZON_S)
    rec_h = E.recorded_outcome(key, onset, t_h)
    res['autoware_horizon'] = {k: rec_h[k] for k in ('consequential', 'departure_s', 'lane_exit_s', 'peak_dev_m')}
    if chan == 'lost':
        gap = next(g for g in E.lost_alarms(ch['s']) if g[0] == det)
        if true_wins is None:
            true_wins = [{'on': gap[1], 'off': gap[2], 'kind': 'ndt_lost'}]
        hyps = {'ndt_lost': [{'kind': 'ndt_lost', 'on': det - 0.5, 'off': t_h + 1}]}
        corr, hold_side, t_hold = None, None, None
        hold_corr = []
        t_r = det + ACT_S
        pg_h = pg_r = live_prof(key, z, det) if LIVE_INFO else gt
        p_on = det if LIVE_INFO else onset
        res['estimate'] = {'kind': 'ndt_lost'}
        res['hold'] = None
        res['side'] = 'ndt'
    else:
        side_t, side, (te, sel, fits) = X.explain(ch, det, gt[-1, 0] - 1)
        ws = det - V.WIN_PRE_S
        res['side'] = side
        res['side_s'] = None if side_t is None else round(side_t - onset, 2)
        res['selection'] = {k: sel[k] for k in ('best', 'side', 'side_ok', 'side_margin', 'plausible')}
        if side in (None, 'none') or sel['side'] == 'none' or side == 'steer':
            res['estimate'] = {'kind': {'none': 'unconfirmed', None: 'undecided'}.get(side, sel['best']),
                               'plausible': sel['plausible']}
            res['choice'] = 'monitor'
            res['decision_s'] = round(te - onset, 2)
            res['hold'] = {'side': 'steer', 't_s': round(side_t + ACT_S - onset, 2)} if side == 'steer' else None
            res['chosen_outcome'] = res['autoware_horizon']
            return _finish(res, key, true_wins, onset, t_h)
        hold_side = side
        t_hold = side_t + ACT_S
        res['hold'] = {'side': hold_side, 't_s': round(t_hold - onset, 2)}
        t_r = te + ACT_S
        if LIVE_INFO:
            pg_h, pg_r, p_on = live_prof(key, z, side_t), live_prof(key, z, te), det
        else:
            pg_h = pg_r = gt
            p_on = onset
        hyps, corr = hypotheses(ch, fits, sel, ws, te, side, t_h + 1, FUTURES)
        best = sel['best']
        res['estimate'] = {'kind': best, 'theta': [round(v, 5) for v in fits[best]['theta']][:6],
                           'tau_s': None if fits[best]['tau'] is None else round(fits[best]['tau'] - onset, 2),
                           'plausible': sorted(hyps), 'side_margin': sel['side_margin']}
        # early check at the hold-out (as v2): if correcting from the hold-out already fails, stop
        fits0, N0 = X.fit_all(ch, ws, side_t, det)
        hold_corr = []
        if fits0 is not None:
            sel0 = X.select(fits0, N0)
            h0, c0w = hypotheses(ch, fits0, sel0, ws, side_t, side, t_h + 1, False, simple=True)
            hold_corr = [w for w in (c0w or []) if w]
            if h0:
                c0, _ = choose(key, pg_h, h0, c0w, hold_side, t_hold, t_hold, p_on, t_h, allow_monitor=False)
                res['early'] = c0
                if c0 == 'stop':
                    t_r = t_hold
                    res['early_stop'] = True
    res['decision_s'] = round(t_r - onset, 2)
    if not hyps:
        res['choice'] = 'monitor'
        res['chosen_outcome'] = res['autoware_horizon']
        return _finish(res, key, true_wins, onset, t_h)
    if res.get('early_stop'):
        choice = 'stop'
        preds = {m: {'stop': run_pred(key, plan_windows(w, hold_side, t_hold, 'stop', t_r), p_on, t_h,
                                      prof=V.stop_profile(pg_h, t_r)),
                     'none': run_pred(key, w, p_on, t_h, prof=pg_h if LIVE_INFO else None)}
                 for m, w in hyps.items()}
    else:
        choice, preds = choose(key, pg_r, hyps, corr, hold_side, t_hold, t_r, p_on, t_h)
    res['choice'] = choice
    res['predicted'] = preds
    pn = [p['none'] for p in preds.values()]
    res['predicted_none'] = max(pn, key=lambda o: (o['consequential'], -(E.first_t(o) or 1e9)))
    if true_wins:
        res['fidelity_true_none'] = run(key, true_wins, onset, t_h)
        cf = {}
        if hold_side:
            cf['monitor'] = run(key, plan_windows(true_wins, hold_side, t_hold, 'monitor', t_r, hold_corr=hold_corr),
                                onset, t_h)
            cf['correct'] = run(key, plan_windows(true_wins, hold_side, t_hold, 'correct', t_r, corr, hold_corr=hold_corr),
                                onset, t_h)
        cf['stop_gate'] = run(key, plan_windows(true_wins, hold_side, t_hold, 'stop', t_r, hold_corr=hold_corr), onset, t_h,
                              prof=V.stop_profile(gt, t_r, 'gate'))
        res['cf'] = cf
        res['chosen_outcome'] = (cf.get('monitor', res['autoware_horizon']) if choice == 'monitor' else
                                 cf['correct'] if choice == 'correct' else cf['stop_gate'])
    return _finish(res, key, true_wins, onset, t_h)


def _finish(res, key, true_wins, onset, t_h):
    if 'fidelity_true_none' not in res and true_wins:
        res['fidelity_true_none'] = run(key, true_wins, onset, t_h)
    if 'predicted_none' not in res:
        res['predicted_none'] = {'consequential': False}
    return res


# ── report ───────────────────────────────────────────────────────────────────
def stats(rows):
    R = [r for r in rows if not r.get('skipped')]
    det = [r for r in R if r.get('detect_s') is not None]
    fid = [r for r in det if r.get('fidelity_true_none') is not None]
    fid_ok = [r for r in fid if r['fidelity_true_none']['consequential'] == r['autoware_horizon']['consequential']]
    ch = [r for r in fid_ok if r.get('chosen_outcome') is not None]
    cons = [r for r in ch if r['autoware_horizon']['consequential']]
    prev = [r for r in cons if not r['chosen_outcome']['consequential']]
    caused = [r for r in ch if not r['autoware_horizon']['consequential'] and r['chosen_outcome']['consequential']]
    harmless = [r for r in ch if not r['autoware_horizon']['consequential']]
    sides = [r for r in det if r.get('side_s') is not None]
    right = [r for r in sides if r.get('side') == V.truth_side(r)]
    choices = {}
    for r in ch:
        choices[r['choice']] = choices.get(r['choice'], 0) + 1
    dec = [r['decision_s'] for r in ch if r.get('decision_s') is not None]
    return {'n': len(R), 'detected': len(det), 'side_decided': len(sides), 'side_right': len(right),
            'fid_ok': len(fid_ok), 'fid': len(fid), 'cons': len(cons), 'prevented': len(prev),
            'caused': len(caused), 'harmless': len(harmless),
            'harmless_stop': sum(1 for r in harmless if r['choice'] == 'stop'),
            'harmless_correct': sum(1 for r in harmless if r['choice'] == 'correct'),
            'choices': choices, 'decision_med': float(np.median(dec)) if dec else None,
            'pre_fa': sum(1 for r in R if r.get('pre_onset_false_alarm'))}


def report(rows, v2rows, split, futures):
    L = [f"# Framework v3 (per-sensor error model) vs v2, offline: {split} split (framework_eval_v3.py)\n",
         f"Futures band: {'on' if futures else 'off'}. Twin horizon {E.HORIZON_S:.0f} s. Same trials, same twin, "
         "same response rules; v2 numbers recomputed from v2's saved rows on the same trial set.\n",
         '| trial | truth | AW | v2 side / choice -> outcome | v3 detect | v3 side @ | v3 best (+hyps) | v3 decide | '
         'v3 choice -> outcome |', '|' + '---|' * 9]
    v2m = {r['trial']: r for r in v2rows}
    for r in rows:
        if r.get('skipped'):
            continue
        o = v2m.get(r['trial'], {})
        e = r.get('estimate') or {}
        L.append(f"| {r['trial'].replace('__', ' ').replace('goal_0', 'g')[:44]} | {E.truth_str(r)} | "
                 f"{V.tag(r.get('autoware_horizon'))} | {o.get('side', '–')} / {o.get('choice', '–')} -> "
                 f"{V.tag(o.get('chosen_outcome'))} | {V.f(r.get('detect_s'), 2)} {r.get('channel', '')} | "
                 f"{r.get('side') or '–'} {V.f(r.get('side_s'), 1)} | {e.get('kind', '–')} ({len(e.get('plausible') or [])}) | "
                 f"{V.f(r.get('decision_s'), 1)} | {r.get('choice', '–')} -> {V.tag(r.get('chosen_outcome'))} |")
    L += ['', '## Summary', '',
          '| family | version | detected | side right | twin fidelity | Autoware consequential | prevented | caused | '
          'harmless trials: stop / correct | choices | decision median (s) | pre-onset false alarms |',
          '|' + '---|' * 12]
    for fam in ('imu', 'lidar'):
        keys = {r['trial'] for r in rows if r.get('family') == fam}
        if not keys:
            continue
        for ver, rr in (('v2', [r for r in v2rows if r['trial'] in keys]), ('v3', [r for r in rows if r['trial'] in keys])):
            s = stats(rr)
            L.append(f"| {fam} | {ver} | {s['detected']}/{s['n']} | {s['side_right']}/{s['side_decided']} | "
                     f"{s['fid_ok']}/{s['fid']} | {s['cons']} | {s['prevented']}/{s['cons']} | {s['caused']} | "
                     f"{s['harmless_stop']} / {s['harmless_correct']} of {s['harmless']} | {s['choices']} | "
                     f"{'–' if s['decision_med'] is None else round(s['decision_med'], 2)} | {s['pre_fa']} |")
    return '\n'.join(L) + '\n'


def main():
    global FUTURES
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--families', default='imu,lidar')
    ap.add_argument('--only', default=None)
    ap.add_argument('--split', default='dev', choices=('dev', 'heldout', 'all'))
    ap.add_argument('--no-futures', action='store_true')
    ap.add_argument('--report-only', action='store_true')
    ap.add_argument('--plant', default='kinematic', choices=('kinematic', 'identified', 'kinematic_planned', 'identified_planned'))
    ap.add_argument('--live-info', action='store_true')
    ap.add_argument('--guard', type=float, default=0.0, help='prediction guard band to the road edge (m)')
    ap.add_argument('--hold-correct', action='store_true', help="NDT hold-out = correct with the current estimate")
    ap.add_argument('--guard-release', type=float, default=0.0, help="guard (m) for 'monitor' only")
    a = ap.parse_args()
    global PLANT_NAME, LIVE_INFO, GUARD_M, HOLD_NDT, GUARD_RELEASE_M
    GUARD_RELEASE_M = a.guard_release
    HOLD_NDT = 'correct' if a.hold_correct else 'drop'
    FUTURES = not a.no_futures
    PLANT_NAME, LIVE_INFO, GUARD_M = a.plant, a.live_info, a.guard
    TW.use_plant(PLANT_NAME)        # before the Pool forks: every worker runs this twin
    tg = ('' if a.split == 'dev' else '_' + a.split) + ('' if FUTURES else '_nofut') + \
         {'kinematic': '', 'identified': '_id', 'kinematic_planned': '_kp', 'identified_planned': '_idp'}[PLANT_NAME] + \
         ('_live' if LIVE_INFO else '') + (f'_g{int(round(GUARD_M * 100))}' if GUARD_M > 0 else '') + \
         ('_hc' if HOLD_NDT == 'correct' else '') + \
         (f'_gr{int(round(GUARD_RELEASE_M * 100))}' if GUARD_RELEASE_M > 0 else '') + ('' if not a.only else '_' + a.only)
    v2f = os.path.join(OUT, 'v2_eval' + ('' if a.split == 'dev' else '_' + a.split) + '.json')
    v2rows = json.load(open(v2f))['rows'] if os.path.exists(v2f) else []
    jf = os.path.join(OUT, f'v3_eval{tg}.json')
    if a.report_only:
        rows = json.load(open(jf))['rows']
    else:
        ks, _ = E.keys_for(a.families.split(','), a.split)
        if a.only:
            ks = [k for k in ks if a.only in k]
        E.floors(); P._sdf(); XS.sig(); X.floor_k()
        rows = []
        with Pool(a.jobs) as pool:
            for r in pool.imap(evaluate, ks):
                rows.append(r)
                print(r['trial'], r.get('detect_s'), r.get('side'), (r.get('estimate') or {}).get('kind'),
                      r.get('choice'), V.tag(r.get('chosen_outcome')), flush=True)
        json.dump({'split': a.split, 'futures': FUTURES, 'plant': PLANT_NAME, 'live_info': LIVE_INFO,
                   'guard_m': GUARD_M, 'guard_release_m': GUARD_RELEASE_M, 'hold_ndt': HOLD_NDT, 'rows': rows}, open(jf, 'w'), indent=1, default=P._json)
    md = report(rows, v2rows, a.split, FUTURES)
    open(jf[:-5] + '.md', 'w').write(md)
    print(md[md.index('## Summary'):])


if __name__ == '__main__':
    main()
