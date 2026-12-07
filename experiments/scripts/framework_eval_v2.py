#!/usr/bin/env python3
"""Framework evaluator v2 (2026-12-03): one model-selection test instead of the rule cascade,
hold-out of the suspect source at the alarm, and Autoware's real stop interfaces.

What changes from v1 (framework_offline_eval.py, frozen 2026-11-30; detection is unchanged):

1 EXPLAIN = one test. After an alarm, every fault model is fitted to the same evidence window
  [det - 3 s, te] and scored by BIC. The evidence is three residual channels, all at NDT times:
    C  heading residual: NDT heading change - gyro integral (deg)
    K  kinematic residual: integral of v tan(steer)/L - gyro integral (deg). A third, independent
       witness of the yaw rate (fault-free: 0.005 rad/s rms against truth)
    Y  NDT sideways motion in NDT's own heading, accumulated (m). A car does not move sideways,
       so a correct NDT keeps Y flat
  Each model predicts all three channels from its parameter, a change time tau (grid, profiled)
  and, for pose faults, a ramp length r (profiled):
    none          C = K = Y = 0
    gyro bias b   C = K = -b (t - tau)                     Y = 0
    gyro scale c  C = K = -c * integral(kin. yaw rate)      Y = 0      (gain k = 1 + c)
    gyro frozen   C = K = integral(kin. yaw rate) - g0 (t - tau)       Y = 0
    NDT yaw d     C = d h(t)    K = 0    Y = -d * integral(h dS)       (h: step or ramp from tau)
    NDT lateral l C = 0         K = 0    Y = l h(t)
  plus one free offset per channel. Channel noise sigma comes from fault-free drives only
  (experiments/configs/framework_eval_v2_noise.json); when the best model leaves more residual
  than that noise explains, every score is deflated by the same factor (a noisy NDT makes the
  test less decisive, never more).
  Decisions use one margin, DELTA_BIC = 10 ("very strong" evidence, Kass & Raftery 1995),
  fixed before any trial was scored:
    side       the best model's side (gyro / NDT / none) beats every model of the other sides
    plausible  every model within DELTA_BIC of the best: predictions use all of them and the
               response must be safe under each (ambiguity costs caution, not a rule)
  v1's special cases fall out: 'unconfirmed' = the none model wins; bias vs scale needing an
  identifiable yaw rate = both stay plausible; NDT self-consistency (beta) = the Y channel.

2 RESPOND in two steps.
  t_hold = (side decided) + ACT_S: hold the suspect source out, which needs no size:
           gyro side -> the gyro is replaced by the kinematic / NDT yaw rate (the twin: the gyro
           fault ends); NDT side -> NDT is switched off and the EKF dead-reckons (Autoware's
           pose_estimator trigger_node; twin window 'ndt_lost').
           The twin is run once with the current estimate: if even the corrected course is
           predicted to leave the lane, stop now.
  t_r    = (estimate settled) + ACT_S, settled = one side, the best model's parameter moved less
           than 10 % over the last 0.5 s (or MAX_EVID_S): least disruptive of
             monitor  release the hold-out, the fault stays
             correct  gyro side: keep the substitution; NDT side: NDT back on, estimated offset
                      subtracted
             stop     the gate's external emergency (Autoware: -2.4 m/s^2 within 0.1 s)
           predicted safe under every plausible model.

3 STOP PROFILES (the v1 twin braked with a step to 2.5 m/s^2 at once, optimistic against the
  MRM). Both of Autoware's emergency interfaces are modelled and reported:
    gate  0.2 s to engage (0.1 s interface + actuation), then -2.4 m/s^2   <- the framework's stop
    mrm   0.2 s, then a -1.5 m/s^3 ramp to -2.5 m/s^2 (1.7 s)               (sensitivity row)

  python3 framework_eval_v2.py [--jobs 4] [--split dev|heldout|all] [--only SUBSTR] [--renoise]
Writes experiments/analysis/framework_eval/v2_eval{_split}.json/.md.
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

P = E.P
W = P.wrap
OUT = E.OUT
NOISE_FILE = os.path.join(E.REPO, 'experiments', 'configs', 'framework_eval_v2_noise.json')

DELTA_BIC = 10.0       # Kass & Raftery "very strong"; the only decision constant of the test
WIN_PRE_S = 3.0        # evidence window starts this long before the alarm
STEP_S = 0.1           # the test is re-run at every NDT-rate step
SETTLE_S = 0.5         # "settled" = the parameter moved < SETTLE_REL over this long
SETTLE_REL = 0.10
SETTLE_ABS = 1e-3      # rad/s, rad, m or gain: below this, changes do not count
MAX_EVID_S = E.MAX_EVID_S
ACT_S = E.ACT_S
RAMPS = (0.0, 1.0, 2.0, 4.0)
STOPS = {'gate': dict(delay=0.2, jerk=None, a=2.4), 'mrm': dict(delay=0.2, jerk=1.5, a=2.5)}
SIDE = {'none': 'none', 'bias': 'gyro', 'scale': 'gyro', 'frozen': 'gyro', 'ndt_yaw': 'ndt', 'ndt_lat': 'ndt'}


# ── evidence channels ────────────────────────────────────────────────────────
def channels(z):
    s = E.signals(z)
    n = z['ndt']
    t = s['t']
    g = E.gyro_of(z)
    cg = np.r_[0.0, np.cumsum(np.diff(g[:, 0]) * g[1:, 1])]
    G = np.interp(t, g[:, 0], cg)
    est = z['est']
    st = z['steer']
    tq = np.arange(max(est[0, 0], st[0, 0]), min(est[-1, 0], st[-1, 0]), 0.02)
    v = np.interp(tq, est[:, 0], est[:, 4])
    wk = v * np.tan(np.interp(tq, st[:, 0], st[:, 1])) / P.P['L']
    Wk = np.interp(t, tq, np.r_[0.0, np.cumsum(np.diff(tq) * wk[1:])])
    S = np.interp(t, tq, np.r_[0.0, np.cumsum(np.diff(tq) * np.abs(v[1:]))])
    hm = n[:-1, 3] + 0.5 * W(np.diff(n[:, 3]))
    side = -np.sin(hm) * np.diff(n[:, 1]) + np.cos(hm) * np.diff(n[:, 2])
    Y = np.r_[0.0, np.cumsum(side)]
    return {'t': t, 'C': s['C'], 'K': np.degrees(Wk - G), 'Y': Y, 'Wk': Wk, 'S': S, 's': s}


def noise(recompute=False):
    """Per-channel noise: rms residual of the none model (offset only) over 3 s windows of the
    fault-free drives that set v1's floors (moving, after the first 5 s)."""
    if not recompute and os.path.exists(NOISE_FILE):
        return json.load(open(NOISE_FILE))
    acc = {'C': [], 'K': [], 'Y': []}
    for k in E.floors()['trials']:
        ch = channels(P.load_cache(k))
        t = ch['t']
        v = ch['s']['v']
        for a in np.arange(t[0] + 5, t[-1] - WIN_PRE_S, 1.0):
            m = (t >= a) & (t <= a + WIN_PRE_S)
            if m.sum() < 10 or v[m].min() < 1.0:
                continue
            for c in acc:
                x = ch[c][m]
                acc[c] += list(x - x.mean())
    out = {c: float(np.sqrt(np.mean(np.square(acc[c])))) for c in acc}
    out.update(n_samples=len(acc['C']), trials=E.floors()['trials'],
               note='rms of the offset-only residual, 3 s windows, fault-free drives, moving')
    return out


_SIG = None


def sig():
    global _SIG
    if _SIG is None:
        _SIG = noise()
    return _SIG


# ── the test ─────────────────────────────────────────────────────────────────
def _design(ch, m, model, tau, r):
    """Columns (stacked C, K, Y; unweighted) for the model parameter and the known part."""
    t = ch['t'][m]
    n = len(t)
    z0 = np.zeros(n)
    after = t >= tau
    dt = np.where(after, t - tau, 0.0)
    if model == 'bias':
        x = np.degrees(-dt)
        return np.r_[x, x, z0], None
    if model in ('scale', 'frozen'):
        Wk = ch['Wk'][m]
        dW = np.where(after, Wk - np.interp(tau, ch['t'], ch['Wk']), 0.0)
        if model == 'scale':
            x = np.degrees(-dW)
            return np.r_[x, x, z0], None
        x = np.degrees(-dt)                      # g0 (rad/s)
        known = np.degrees(dW)
        return np.r_[x, x, z0], np.r_[known, known, z0]
    h = np.clip((t - tau) / r, 0, 1) if r > 0 else after.astype(float)
    if model == 'ndt_yaw':
        S = ch['S'][m]
        dS = np.r_[0.0, np.diff(S)]
        iy = -np.cumsum(h * dS)
        return np.r_[np.degrees(h), z0, iy], None
    if model == 'ndt_lat':
        return np.r_[z0, z0, h], None
    raise ValueError(model)


def fit_all(ch, det, te):
    """Every model, profiled over tau (and r), on [det - WIN_PRE_S, te]. Returns per model the
    best fit {J, p, theta, se, tau, r, n} (J: whitened SSE, not yet deflated)."""
    t = ch['t']
    ws = det - WIN_PRE_S
    m = (t >= ws) & (t <= te + 1e-9)
    n = int(m.sum())
    if n < 8:
        return None, 0
    S = sig()
    wv = np.r_[np.full(n, 1 / S['C']), np.full(n, 1 / S['K']), np.full(n, 1 / S['Y'])]
    y = np.r_[ch['C'][m], ch['K'][m], ch['Y'][m]] * wv
    off = np.zeros((3 * n, 3))
    for i in range(3):
        off[i * n:(i + 1) * n, i] = 1.0
    off *= wv[:, None]
    # none: offsets only
    beta, *_ = np.linalg.lstsq(off, y, rcond=None)
    res = {'none': {'J': float(np.sum((y - off @ beta) ** 2)), 'p': 0, 'theta': 0.0, 'se': 0.0,
                    'tau': None, 'r': 0.0}}
    # change times: midway between consecutive NDT samples up to the alarm (a step lands between
    # two samples; a coarser grid misplaces it by a sample and the misfit swamps the noise)
    tm = t[m]
    taus = 0.5 * (tm[1:] + tm[:-1])
    taus = np.r_[tm[0], taus[taus <= det + 1e-9]]
    for model in ('bias', 'scale', 'frozen', 'ndt_yaw', 'ndt_lat'):
        best = None
        for r in (RAMPS if model.startswith('ndt') else (0.0,)):
            for tau in taus:
                x, known = _design(ch, m, model, tau, r)
                yy = y - (known * wv if known is not None else 0.0)
                X = np.c_[x * wv, off]
                if not np.any(x):
                    continue
                b, *_ = np.linalg.lstsq(X, yy, rcond=None)
                J = float(np.sum((yy - X @ b) ** 2))
                if best is None or J < best['J']:
                    try:
                        cov = np.linalg.inv(X.T @ X)
                        se = float(math.sqrt(max(cov[0, 0], 0)))
                    except np.linalg.LinAlgError:
                        se = float('inf')
                    best = {'J': J, 'theta': float(b[0]), 'se': se, 'tau': float(tau), 'r': float(r),
                            'p': 2 + (1 if r > 0 else 0)}
        if best is not None:
            if model == 'scale' and 1 + best['theta'] <= E.K_MIN:
                continue      # a gain fault keeps the sign (k = 1 + c > 0.1); a sign flip is not modelled
            res[model] = best
    return res, 3 * n


def select(fits, N):
    """BIC with a common deflation; side and plausible set."""
    jb = min(f['J'] for f in fits.values())
    pb = min(fits.values(), key=lambda f: f['J'])['p']
    s2 = max(1.0, jb / max(N - 3 - pb, 1))
    bic = {k: f['J'] / s2 + f['p'] * math.log(N) for k, f in fits.items()}
    best = min(bic, key=bic.get)
    side = SIDE[best]
    other = min((v for k, v in bic.items() if SIDE[k] != side), default=float('inf'))
    plaus = sorted(k for k, v in bic.items() if v <= bic[best] + DELTA_BIC)
    return {'best': best, 'side': side, 'side_margin': round(other - bic[best], 1),
            'side_ok': other - bic[best] >= DELTA_BIC, 'plausible': plaus, 's2': round(s2, 2),
            'bic': {k: round(v - bic[best], 1) for k, v in bic.items()}}


def explain(ch, det, t_end):
    """Run the test every STEP_S from the alarm. Returns the side decision (time, side) and the
    settled decision (time, selection, fits)."""
    side_t = side = None
    hist = []
    te = det
    last = None
    while te <= min(det + MAX_EVID_S, t_end) + 1e-9:
        fits, N = fit_all(ch, det, te)
        if fits is None:
            te += STEP_S
            continue
        sel = select(fits, N)
        last = (te, sel, fits)
        if side is None and sel['side_ok']:
            side_t, side = te, sel['side']
            if side == 'none':
                return side_t, side, last          # the alarm is not confirmed: monitor
        if side is not None and sel['side_ok'] and sel['side'] != 'none':
            th = fits[sel['best']]['theta']
            hist.append((te, sel['best'], th))
            old = [h for h in hist if h[0] <= te - SETTLE_S + 1e-9]
            one_side = {SIDE[q] for q in sel['plausible']} == {sel['side']}
            if old and one_side:
                o = old[-1]
                if o[1] == sel['best'] and abs(th - o[2]) <= SETTLE_REL * abs(th) + SETTLE_ABS:
                    return side_t, side, last
        te += STEP_S
    return side_t, side, last


def est_window(model, f, t_h):
    on, off = f['tau'], t_h + 1
    th = f['theta']
    if model == 'bias':
        return {'kind': 'bias', 'b': th, 'k': 1.0, 'rate': 0.0, 'max': 0.0, 'on': on, 'off': off}
    if model == 'scale':
        return {'kind': 'scale', 'k': 1 + th, 'b': 0.0, 'rate': 0.0, 'max': 0.0, 'on': on, 'off': off}
    if model == 'frozen':
        return {'kind': 'stuck', 'value': th, 'b': 0.0, 'k': 1.0, 'rate': 0.0, 'max': 0.0, 'on': on, 'off': off}
    if model == 'ndt_yaw':
        return {'kind': 'ndt', 'dyaw': th, 'dlat': 0.0, 'ramp_s': f['r'], 'on': on, 'off': off}
    if model == 'ndt_lat':
        return {'kind': 'ndt', 'dyaw': 0.0, 'dlat': th, 'ramp_s': f['r'], 'on': on, 'off': off}
    raise ValueError(model)


# ── responses as fault windows ───────────────────────────────────────────────
GYRO_KINDS = ('bias', 'scale', 'stuck', 'ramp')


def plan_windows(wins, hold_side, t_hold, action, t_r, est=None):
    """The fault windows the twin sees under a response.
    hold_side / t_hold: the source held out from t_hold (None: no hold-out).
    action at t_r: 'monitor' (release the hold-out), 'correct' (est = the window used for the
    correction: gyro side keeps the substitution, NDT side brings NDT back with est subtracted),
    'stop' (hold-out kept; the speed profile does the stopping), 'none' (no response at all)."""
    out = []
    if action == 'none':
        return [dict(w) for w in wins]
    end_hold = t_r if action in ('monitor', 'correct') else float('inf')
    corr_side = None if action != 'correct' or est is None else ('ndt' if est['kind'] == 'ndt' else 'gyro')
    for w in wins:
        w = dict(w)
        if w['kind'] in GYRO_KINDS:
            # substitution: from t_hold if the gyro was held out, and for good from t_r if corrected
            cuts = []
            if hold_side == 'gyro':
                cuts.append((t_hold, end_hold if corr_side != 'gyro' else float('inf')))
            if corr_side == 'gyro':
                cuts.append((t_r, float('inf')))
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
            out += [dict(w, on=lo, off=hi) for lo, hi in pieces if hi > lo]
            continue
        if w['kind'] == 'ndt' and corr_side == 'ndt':
            w['corr_t'] = t_r
            if w.get('ramp_s', 0) > 0 and est.get('ramp_s', 0) > 0:
                w['corr_lag_s'] = 0.0
                w['corr_ratio_yaw'] = (est['dyaw'] / w['dyaw']) if w.get('dyaw') else 0.0
                w['corr_ratio_lat'] = (est['dlat'] / w['dlat']) if w.get('dlat') else 0.0
            elif w.get('ramp_s', 0) > 0:
                w['corr_lag_s'] = E.EVID_S        # a step estimate of a ramp tracks it with a lag
                w['corr_ratio_yaw'] = w['corr_ratio_lat'] = 1.0
            else:
                w['corr_lag_s'] = 0.0
                w['corr_ratio_yaw'] = (est['dyaw'] / w['dyaw']) if w.get('dyaw') else 0.0
                w['corr_ratio_lat'] = (est['dlat'] / w['dlat']) if w.get('dlat') else 0.0
        out.append(w)
    if hold_side == 'ndt' and t_hold is not None and end_hold > t_hold:
        out.append({'kind': 'ndt_lost', 'on': t_hold, 'off': end_hold})
    return out


def stop_profile(gt, t_r, kind='gate'):
    c = STOPS[kind]
    prof = gt.copy()
    t0 = t_r + c['delay']
    v0 = float(np.interp(t0, gt[:, 0], gt[:, 4]))
    tau = np.clip(gt[:, 0] - t0, 0, None)
    if c['jerk'] is None:
        dv = c['a'] * tau
    else:
        tr = c['a'] / c['jerk']
        dv = np.where(tau < tr, 0.5 * c['jerk'] * tau ** 2, 0.5 * c['a'] * tr + c['a'] * (tau - tr))
    m = gt[:, 0] >= t0
    prof[m, 4] = np.minimum(gt[m, 4], np.maximum(0.0, v0 - dv[m]))
    return prof


def run(key, wins, onset, t_h, prof=None):
    return E.sim_outcome(key, wins, onset, t_h, prof=prof)


def choose(key, gt, ests, hold_side, t_hold, t_r, onset, t_h, allow_monitor=True):
    """Least disruptive response predicted safe under every plausible estimated fault."""
    preds = {}
    for name, ew in ests.items():
        preds[name] = {
            'none': run(key, [ew], onset, t_h),
            'monitor': run(key, plan_windows([ew], hold_side, t_hold, 'monitor', t_r), onset, t_h)
            if hold_side else None,
            'correct': run(key, plan_windows([ew], hold_side, t_hold, 'correct', t_r, ew), onset, t_h),
            'stop': run(key, plan_windows([ew], hold_side, t_hold, 'stop', t_r), onset, t_h,
                        prof=stop_profile(gt, t_r, 'gate')),
        }
    sides = set('ndt' if ew['kind'] == 'ndt' else 'gyro' for ew in ests.values())

    def safe(opt):
        return all(p[opt] is not None and not p[opt]['consequential'] for p in preds.values())
    mon_key = 'monitor' if hold_side else 'none'
    if allow_monitor and all(not p[mon_key]['consequential'] for p in preds.values()):
        choice = 'monitor'
    elif len(sides) == 1 and 'ndt_lost' not in [ew['kind'] for ew in ests.values()] and safe('correct'):
        choice = 'correct'
    else:
        choice = 'stop'
    return choice, preds


# ── one trial ────────────────────────────────────────────────────────────────
def evaluate(key):
    z = P.load_cache(key)
    camp = key.split('__')[0]
    run_dir = E.trial_dir(key)
    gt = z['gt']
    if camp.startswith('lidar_'):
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
    t_end_rec = min(gt[-1, 0] - 1, off + 10.0)
    res = {'trial': key, 'family': fam, 'campaign': camp, 'truth': truth,
           'onset_t': round(float(onset), 2), 'window_s': round(float(off - onset), 1)}
    rec = E.recorded_outcome(key, onset, t_end_rec)
    res['autoware'] = rec
    ch = channels(z)
    s = ch['s']
    det, chan, pre_fa = E.detect(s, onset, off)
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
        gap = next(g for g in E.lost_alarms(s) if g[0] == det)
        if true_wins is None:
            true_wins = [{'on': gap[1], 'off': gap[2], 'kind': 'ndt_lost'}]
        ests = {'ndt_lost': {'kind': 'ndt_lost', 'on': det - 0.5, 'off': t_h + 1}}
        hold_side, t_hold = None, None
        t_r = det + ACT_S
        res['estimate'] = {'kind': 'ndt_lost', 'via': 'NDT silent while moving'}
        res['hold'] = None
    else:
        side_t, side, (te, sel, fits) = explain(ch, det, gt[-1, 0] - 1)
        res['side'] = side
        res['side_s'] = None if side_t is None else round(side_t - onset, 2)
        res['selection'] = sel
        res['fits'] = {k: {kk: (round(vv, 5) if isinstance(vv, float) else vv) for kk, vv in f.items()}
                       for k, f in fits.items()}
        if side == 'none' or side is None or sel['side'] == 'none':
            res['estimate'] = {'kind': 'unconfirmed' if side == 'none' else 'undecided',
                               'plausible': sel['plausible']}
            res['choice'] = 'monitor'
            res['decision_s'] = round(te - onset, 2)
            res['chosen_outcome'] = res['autoware_horizon']
            res['hold'] = None
            return _finish(res, key, true_wins, onset, t_h, rec)
        hold_side = side
        t_hold = side_t + ACT_S
        res['hold'] = {'side': hold_side, 't_s': round(t_hold - onset, 2)}
        plaus = [m for m in sel['plausible'] if m != 'none']
        ests = {m: est_window(m, fits[m], t_h) for m in plaus}
        best = sel['best']
        res['estimate'] = {'kind': best, 'theta': round(fits[best]['theta'], 5),
                           'tau_s': round(fits[best]['tau'] - onset, 2), 'ramp_s': fits[best]['r'],
                           'plausible': plaus, 'side_margin': sel['side_margin']}
        t_r = te + ACT_S
        # early check at the hold-out: if even correcting from the hold-out is predicted to fail
        # under the then estimate, stop at once
        _, sel0, fits0 = _sel_at(ch, det, side_t)
        e0 = {m: est_window(m, fits0[m], t_h) for m in sel0['plausible']
              if m != 'none' and SIDE[m] == hold_side}
        if e0:
            c0, _ = choose(key, gt, e0, hold_side, t_hold, t_hold, onset, t_h, allow_monitor=False)
            res['early'] = c0
            if c0 == 'stop':
                t_r = t_hold
                res['early_stop'] = True
    res['decision_s'] = round(t_r - onset, 2)
    if res.get('early_stop'):
        choice = 'stop'
        preds = {m: {'stop': run(key, plan_windows([ew], hold_side, t_hold, 'stop', t_r), onset, t_h,
                                 prof=stop_profile(gt, t_r))} for m, ew in ests.items()}
        preds = {m: dict(p, none=run(key, [ests[m]], onset, t_h)) for m, p in preds.items()}
    else:
        choice, preds = choose(key, gt, ests, hold_side, t_hold, t_r, onset, t_h)
    res['choice'] = choice
    res['predicted'] = preds
    # the framework's prediction of the consequence with no response: consequential if any
    # plausible estimate says so (the worst one)
    pn = [p['none'] for p in preds.values()]
    res['predicted_none'] = max(pn, key=lambda o: (o['consequential'], -(E.first_t(o) or 1e9)))
    # counterfactuals against the TRUE fault
    if true_wins:
        best_ew = ests[res['estimate']['kind']] if res['estimate']['kind'] in ests else None
        res['fidelity_true_none'] = run(key, true_wins, onset, t_h)
        cf = {}
        if hold_side:
            cf['monitor'] = run(key, plan_windows(true_wins, hold_side, t_hold, 'monitor', t_r), onset, t_h)
            cf['correct'] = run(key, plan_windows(true_wins, hold_side, t_hold, 'correct', t_r, best_ew),
                                onset, t_h)
        for sk in STOPS:
            cf['stop_' + sk] = run(key, plan_windows(true_wins, hold_side, t_hold, 'stop', t_r), onset, t_h,
                                   prof=stop_profile(gt, t_r, sk))
        cf['stop_v1'] = run(key, true_wins, onset, t_h, prof=E.stop_profile(gt, t_r))
        res['cf'] = cf
        res['chosen_outcome'] = (cf.get('monitor', res['autoware_horizon']) if choice == 'monitor' else
                                 cf['correct'] if choice == 'correct' else cf['stop_gate'])
    return _finish(res, key, true_wins, onset, t_h, rec)


def _sel_at(ch, det, te):
    fits, N = fit_all(ch, det, te)
    return te, select(fits, N), fits


def _finish(res, key, true_wins, onset, t_h, rec):
    if 'fidelity_true_none' not in res and true_wins:
        res['fidelity_true_none'] = run(key, true_wins, onset, t_h)
    if 'predicted_none' not in res:      # unconfirmed / undecided: no fault, so nothing predicted
        res['predicted_none'] = {'consequential': False, 'departure_s': None, 'lane_exit_s': None,
                                 'peak_dev_m': None}
    rec_t = E.first_t(res['autoware_horizon'])
    res['lead_s'] = None if rec_t is None else round(rec_t - res['detect_s'], 2)
    return res


# ── report ───────────────────────────────────────────────────────────────────
f = E.f
tag = E.tag


def est_str(r):
    e = r.get('estimate') or {}
    k = e.get('kind')
    if k is None:
        return '–'
    th = e.get('theta')
    lab = {'bias': lambda: f"bias {th:+.4f} rad/s", 'scale': lambda: f"scale x{1 + th:.2f}",
           'frozen': lambda: 'gyro frozen', 'ndt_yaw': lambda: f"NDT yaw {math.degrees(th):+.1f}°"
           + (f" r{e.get('ramp_s'):.0f}s" if e.get('ramp_s') else ''),
           'ndt_lat': lambda: f"NDT lat {th:+.2f} m", 'ndt_lost': lambda: 'NDT lost',
           'unconfirmed': lambda: 'unconfirmed', 'undecided': lambda: 'undecided'}[k]()
    pl = [p for p in e.get('plausible', []) if p != k]
    return lab + (f" (+{','.join(pl)})" if pl else '')


def summary(rows):
    out = ['## Summary', '']
    for fam in ('imu', 'lidar'):
        R = [r for r in rows if r.get('family') == fam and not r.get('skipped')]
        if not R:
            continue
        det = [r for r in R if r.get('detect_s') is not None]
        aw_c = [r for r in det if r['autoware_horizon']['consequential']]
        fid = [r for r in det if r.get('fidelity_true_none') is not None]
        fid_ok = [r for r in fid if r['fidelity_true_none']['consequential'] == r['autoware_horizon']['consequential']]
        pred_ok = [r for r in fid_ok if r['predicted_none']['consequential'] == r['autoware_horizon']['consequential']]
        ch = [r for r in fid_ok if r.get('chosen_outcome') is not None]
        cons = [r for r in ch if r['autoware_horizon']['consequential']]
        prev = [r for r in cons if not r['chosen_outcome']['consequential']]
        caused = [r for r in ch if not r['autoware_horizon']['consequential'] and r['chosen_outcome']['consequential']]
        choices = {}
        for r in ch:
            choices[r['choice']] = choices.get(r['choice'], 0) + 1
        sides = [r for r in det if r.get('side_s') is not None]
        right = [r for r in sides if r.get('side') == truth_side(r)]
        harmless = [r for r in det if not r['autoware_horizon']['consequential']]
        acted = [r for r in harmless if r.get('choice') in ('correct', 'stop')]
        held = [r for r in harmless if r.get('hold')]
        stops = {sk: sum(1 for r in cons if r.get('cf') and not r['cf']['stop_' + sk]['consequential'])
                 for sk in list(STOPS) + ['v1']}
        out += [f"**{fam.upper()}** ({len(R)} fault trials, {len(det)} detected; Autoware consequential: {len(aw_c)})",
                f"- side decided: {len(sides)}/{len(det) - sum(1 for r in det if r.get('channel') == 'lost')} "
                f"consistency alarms, median {np.median([r['side_s'] for r in sides]) if sides else float('nan'):.2f} s "
                f"after onset; right side (gyro for IMU faults, NDT for LiDAR faults): {len(right)}/{len(sides)}",
                f"- model right (extrinsic LiDAR: NDT yaw / lateral; IMU: bias / scale / frozen): "
                f"{sum(1 for r in sides if model_right(r))}/{sum(1 for r in sides if model_right(r) is not None)}",
                f"- twin fidelity (true fault, none) matches the trial: {len(fid_ok)}/{len(fid)}",
                f"- predicted consequential yes/no (estimated fault, worst plausible) matches: {len(pred_ok)}/{len(fid_ok)}",
                f"- chosen: {choices}; consequences prevented {len(prev)}/{len(cons)}, caused {len(caused)}",
                f"- a stop at the same decision time prevents: gate {stops['gate']}/{len(cons)}, "
                f"MRM ramp {stops['mrm']}/{len(cons)}, v1 step {stops['v1']}/{len(cons)}",
                f"- harmless in the trial ({len(harmless)}): held out a source in {len(held)}, "
                f"final correct/stop in {len(acted)} (stop {sum(1 for r in acted if r['choice'] == 'stop')})",
                f"- false alarms in the 60 s before onset: {sum(1 for r in R if r.get('pre_onset_false_alarm'))}/{len(R)}",
                '']
    return '\n'.join(out)


def model_right(r):
    tr = r['truth']
    k = (r.get('estimate') or {}).get('kind')
    if r['family'] == 'imu':
        want = {'imu_bias': 'bias', 'imu_scale_factor': 'scale', 'imu_stuck_at': 'frozen',
                'imu_bias_ramp': 'bias'}.get(tr.get('fault'))   # drift: no ramp model, bias is right (set 2026-12-04, before the sweep)
    elif tr.get('fault') == 'extrinsic':
        want = 'ndt_yaw' if tr.get('dyaw_deg') else 'ndt_lat'
    else:
        return None
    return k == want


def truth_side(r):
    if r['family'] == 'imu':
        return 'gyro'
    tr = r['truth']
    return 'ndt'          # every LiDAR fault reaches the EKF through NDT (extrinsic ones are in the library)


def report(rows, split):
    S = sig()
    L = [f"# Framework v2 vs Autoware, offline: {split} split (framework_eval_v2.py)\n",
         f"One test: BIC over none / gyro bias / scale / frozen / NDT yaw / NDT lateral on channels C, K, Y "
         f"(noise {S['C']:.3f}°, {S['K']:.3f}°, {S['Y']:.3f} m from fault-free drives); margin {DELTA_BIC:.0f}. "
         f"Times in s after onset. hold = suspect source held out; act = final decision + {ACT_S} s.\n",
         '| trial | fault (truth) | Autoware outcome | detect | side @ | hold | act | estimate (+plausible) | '
         'predicted (none) | twin (true, none) | chosen -> outcome | stop gate / mrm |',
         '|' + '---|' * 12]
    for r in rows:
        if r.get('skipped'):
            continue
        aw = r.get('autoware_horizon', r['autoware'])
        cf = r.get('cf') or {}
        L.append(f"| {r['trial'].replace('__', ' ').replace('goal_0', 'g')[:46]} | {E.truth_str(r)} | {tag(aw)} | "
                 f"{f(r['detect_s'], 2)} | {r.get('side') or '–'} {f(r.get('side_s'), 1)} | "
                 f"{(r.get('hold') or {}).get('side', '–')} | {f(r.get('decision_s'), 1)} | {est_str(r)} | "
                 f"{tag(r.get('predicted_none'))} | {tag(r.get('fidelity_true_none'))} | "
                 f"{r.get('choice', '–')} -> {tag(r.get('chosen_outcome'))} | "
                 f"{tag(cf.get('stop_gate'))} / {tag(cf.get('stop_mrm'))} |")
    L += ['', summary(rows)]
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--families', default='imu,lidar')
    ap.add_argument('--only', default=None)
    ap.add_argument('--split', default='dev', choices=('dev', 'heldout', 'all'))
    ap.add_argument('--report-only', action='store_true', help='rewrite the .md from the saved .json')
    ap.add_argument('--renoise', action='store_true', help='recompute the channel noise and rewrite NOISE_FILE')
    a = ap.parse_args()
    if a.renoise:
        json.dump(noise(recompute=True), open(NOISE_FILE, 'w'), indent=1)
    sig()
    tg = ('' if a.split == 'dev' else '_' + a.split) + ('' if not a.only else '_' + a.only)
    if a.report_only:
        rows = json.load(open(os.path.join(OUT, f'v2_eval{tg}.json')))['rows']
        md = report(rows, a.split)
        open(os.path.join(OUT, f'v2_eval{tg}.md'), 'w').write(md)
        print(md[md.index('## Summary'):])
        return
    ks, _ = E.keys_for(a.families.split(','), a.split)
    if a.only:
        ks = [k for k in ks if a.only in k]
    E.floors()
    P._sdf()
    rows = []
    with Pool(a.jobs) as pool:
        for r in pool.imap(evaluate, ks):
            rows.append(r)
            print(r['trial'], r.get('detect_s'), r.get('side'), est_str(r), r.get('choice'), flush=True)
    os.makedirs(OUT, exist_ok=True)
    tg = ('' if a.split == 'dev' else '_' + a.split) + ('' if not a.only else '_' + a.only)
    json.dump({'split': a.split, 'rows': rows, 'noise': sig(), 'delta_bic': DELTA_BIC},
              open(os.path.join(OUT, f'v2_eval{tg}.json'), 'w'), indent=1, default=P._json)
    md = report(rows, a.split)
    open(os.path.join(OUT, f'v2_eval{tg}.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
