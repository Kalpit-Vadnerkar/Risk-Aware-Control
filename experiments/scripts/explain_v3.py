#!/usr/bin/env python3
"""Explain step v3 prototype (2026-12-04, review notes section 3): one error model per SENSOR
instead of a list of named faults.

Hypothesis = which single sensor is wrong (gyro, NDT, steering) or none. Each sensor's error is
the standard sensor-error model, nested by complexity, switched on at a change time tau:
  gyro   rate error e_g = b + d (t - tau) + c w          w: kinematic yaw rate (scale term)
         channels: C = K = -integral(e_g)  (Y untouched)
  NDT    heading error e_psi = a + d (t - tau)         C = e_psi, Y = -integral(e_psi dS)
         lateral error e_l   = a + d (t - tau)         Y = e_l
  steer  tyre-angle error e_d = b + c delta            K = integral(v e_d / (L cos^2 delta))
plus, per sensor, a FREE curve (linear spline, knots every KNOT_S s over the window, no tau)
for errors no low-order term describes: the gyro's rate error, the NDT pose error's rate and the
steering error, so every free curve has the same smoothness in its channel. v2's six models are special cases: bias {b},
scale {c}, frozen {b, c} (output held = -w + const), NDT step {a}, ramp ~ {d} then spline.
Scoring is v2's unchanged: whitened least squares with one offset per channel, the common
deflation s^2, BIC with p = terms + 1 (tau) or the spline's columns, side margin 10, plausible
= within 10 of the best, settled = same sensor and the best model's predicted channel effect
at alarm + 10 s moved < 10 % over 0.5 s.
Prediction: each plausible model extrapolated (the spline holds its last value / last rate).
Detection adds a K alarm (steering witness), floor = 1.2 x max over the nominal drives.
"""
import math, os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v2 as V  # noqa: E402
P, E, W = V.P, V.E, V.P.wrap
DELTA = V.DELTA_BIC
KNOT_S = 1.0
FLOOR_K = None
C_MAX = None      # bound on the gyro scale term |c| (None = unbounded, as in the 2026-12-04 review runs)

GYRO_SETS = (('b',), ('b', 'd'), ('c',), ('b', 'c'), ('b', 'd', 'c'))
LEVEL_SETS = (('a',), ('d',), ('a', 'd'))
STEER_SETS = (('b',), ('c',), ('b', 'c'))
SIDE = {'gyro': 'gyro', 'ndt_yaw': 'ndt', 'ndt_lat': 'ndt', 'ndt_both': 'ndt', 'steer': 'steer', 'none': 'none'}


def extra(z, ch):
    """Steering integrals on NDT times (cumulative, fine grid like v2's Wk)."""
    if 'Qb' in ch:
        return ch
    est, st = z['est'], z['steer']
    tq = np.arange(max(est[0, 0], st[0, 0]), min(est[-1, 0], st[-1, 0]), 0.02)
    v = np.interp(tq, est[:, 0], est[:, 4])
    d = np.interp(tq, st[:, 0], st[:, 1])
    g = v / (P.P['L'] * np.cos(d) ** 2)
    cum = lambda x: np.interp(ch['t'], tq, np.r_[0.0, np.cumsum(np.diff(tq) * x[1:])])
    ch['Qb'] = cum(g)            # integral of v / (L cos^2 d)      (steer bias column)
    ch['Qc'] = cum(g * d)        # integral of v d / (L cos^2 d)    (steer scale column)
    return ch


# slip-aware K (review notes section 1): kinematic yaw rate minus gyro = (A + B v^2) w_kin in
# fault-free driving (steering scale + understeer), fitted on the 6 nominal drives
# (review_lateral_accel.py, tested on the 7 relay-nominal drives). Off by default; the
# explain_v3s module switches it on.
SLIP = False
SLIP_A, SLIP_B = 0.0180, 0.001932


def channels(z):
    ch = extra(z, V.channels(z))
    if SLIP:
        est, st = z['est'], z['steer']
        tq = np.arange(max(est[0, 0], st[0, 0]), min(est[-1, 0], st[-1, 0]), 0.02)
        v = np.interp(tq, est[:, 0], est[:, 4])
        wk = v * np.tan(np.interp(tq, st[:, 0], st[:, 1])) / P.P['L']
        corr = np.r_[0.0, np.cumsum(np.diff(tq) * ((SLIP_A + SLIP_B * v[1:] ** 2) * wk[1:]))]
        ch['K'] = ch['K'] - np.degrees(np.interp(ch['t'], tq, corr))
    return ch


_SIG3 = None


def sig():
    """v2's noise, with sigma_K recomputed on the corrected K when SLIP is on (same drives,
    same 3 s windows as v2's noise())."""
    global _SIG3
    if _SIG3 is None:
        _SIG3 = dict(V.sig())
        if SLIP:
            acc = []
            for k in E.floors()['trials']:
                ch = channels(P.load_cache(k))
                t, v = ch['t'], ch['s']['v']
                for a in np.arange(t[0] + 5, t[-1] - V.WIN_PRE_S, 1.0):
                    m = (t >= a) & (t <= a + V.WIN_PRE_S)
                    if m.sum() < 10 or v[m].min() < 1.0:
                        continue
                    x = ch['K'][m]
                    acc += list(x - x.mean())
            _SIG3['K'] = float(np.sqrt(np.mean(np.square(acc))))
    return _SIG3


# ── columns: each returns stacked (C, K, Y) columns over mask m ──────────────
def _rate_cols(ch, m, tau, terms, sensor):
    t = ch['t'][m]
    a = t >= tau
    cols = []
    for k in terms:
        if sensor == 'gyro':
            if k == 'b':
                I = np.where(a, t - tau, 0.0)
            elif k == 'd':
                I = np.where(a, 0.5 * (t - tau) ** 2, 0.0)
            else:                       # c: scale on the kinematic yaw rate
                I = np.where(a, ch['Wk'][m] - np.interp(tau, ch['t'], ch['Wk']), 0.0)
            x = np.degrees(-I)
            cols.append(np.r_[x, x, np.zeros_like(x)])
        else:                           # steer
            Q = ch['Qb'] if k == 'b' else ch['Qc']
            I = np.where(a, Q[m] - np.interp(tau, ch['t'], Q), 0.0)
            z0 = np.zeros_like(I)
            cols.append(np.r_[z0, np.degrees(I), z0])
    return cols


def _level_cols(ch, m, tau, terms, comp):
    t = ch['t'][m]
    a = t >= tau
    cols = []
    for k in terms:
        h = np.where(a, 1.0, 0.0) if k == 'a' else np.where(a, t - tau, 0.0)
        cols.append(_level_map(ch, m, h, comp))
    return cols


def _level_map(ch, m, h, comp):
    z0 = np.zeros_like(h)
    if comp == 'yaw':
        dS = np.r_[0.0, np.diff(ch['S'][m])]
        return np.r_[np.degrees(h), z0, -np.cumsum(h * dS)]
    return np.r_[z0, z0, h]


def _hats(t, ws, te, drop_first):
    knots = list(np.arange(ws, te - 0.3 + 1e-9, KNOT_S))
    if te - knots[-1] > 1e-6:
        knots.append(te)
    knots = np.array(knots)
    H = []
    for j, kn in enumerate(knots):
        x = np.zeros(len(knots)); x[j] = 1.0
        h = np.interp(t, knots, x)            # holds the end values beyond the last knot
        if j == len(knots) - 1:
            h = np.where(t >= kn, 1.0, h)
        H.append(h)
    return H[1:] if drop_first else H


def _spline_cols(ch, m, ws, te, sensor):
    t = ch['t'][m]
    if sensor == 'gyro':
        out = []
        for h in _hats(t, ws, te, False):
            I = np.r_[0.0, np.cumsum(0.5 * (h[1:] + h[:-1]) * np.diff(t))]
            x = np.degrees(-I)
            out.append(np.r_[x, x, np.zeros_like(x)])
        return out
    if sensor == 'steer':
        out = []
        q = ch['Qb'][m]
        for h in _hats(t, ws, te, False):
            I = np.r_[0.0, np.cumsum(0.5 * (h[1:] + h[:-1]) * np.diff(q))]
            z0 = np.zeros_like(I)
            out.append(np.r_[z0, np.degrees(I), z0])
        return out
    # NDT: the RATE of the pose error is the spline (the same function class the gyro spline
    # gives in C), so gyro and NDT curves are told apart by K and Y only, not by smoothness
    comps = {'ndt_yaw': ('yaw',), 'ndt_lat': ('lat',), 'ndt_both': ('yaw', 'lat')}[sensor]
    out = []
    for c in comps:
        for h in _hats(t, ws, te, False):
            I = np.r_[0.0, np.cumsum(0.5 * (h[1:] + h[:-1]) * np.diff(t))]
            out.append(_level_map(ch, m, I, c))
    return out


MODELS = ([('gyro', s) for s in GYRO_SETS] + [('ndt_yaw', s) for s in LEVEL_SETS] +
          [('ndt_lat', s) for s in LEVEL_SETS] + [('ndt_both', ('a',))] + [('steer', s) for s in STEER_SETS] +
          [(s, 'spline') for s in ('gyro', 'ndt_yaw', 'ndt_lat', 'ndt_both', 'steer')])


def name(sensor, terms):
    return f"{sensor}:{'spline' if terms == 'spline' else '+'.join(terms)}"


def cols(ch, m, sensor, terms, tau, ws, te):
    if terms == 'spline':
        return _spline_cols(ch, m, ws, te, sensor)
    if sensor in ('gyro', 'steer'):
        return _rate_cols(ch, m, tau, terms, sensor)
    if sensor == 'ndt_both':
        return _level_cols(ch, m, tau, terms, 'yaw') + _level_cols(ch, m, tau, terms, 'lat')
    return _level_cols(ch, m, tau, terms, 'yaw' if sensor == 'ndt_yaw' else 'lat')


def fit_all(ch, ws, te, det):
    t = ch['t']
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
    b, *_ = np.linalg.lstsq(off, y, rcond=None)
    res = {'none': {'J': float(np.sum((y - off @ b) ** 2)), 'p': 0, 'theta': [], 'tau': None,
                    'sensor': 'none', 'terms': ()}}
    tm = t[m]
    taus = 0.5 * (tm[1:] + tm[:-1])
    taus = np.r_[tm[0], taus[taus <= det + 1e-9]]
    for sensor, terms in MODELS:
        best = None
        for tau in (taus if terms != 'spline' else (ws,)):
            X = np.column_stack(cols(ch, m, sensor, terms, tau, ws, te))
            if not np.any(X):
                continue
            Xw = np.c_[X * wv[:, None], off]
            bb, *_ = np.linalg.lstsq(Xw, y, rcond=None)
            J = float(np.sum((y - Xw @ bb) ** 2))
            if C_MAX is not None and sensor == 'gyro' and 'c' in terms and \
                    abs(bb[list(terms).index('c')]) > C_MAX:
                continue          # gyro gain outside [1 - C_MAX, 1 + C_MAX]: not a physical scale error
            if best is None or J < best['J']:
                k = X.shape[1]
                best = {'J': J, 'theta': [float(v) for v in bb[:k]], 'tau': float(tau),
                        'p': k + (0 if terms == 'spline' else 1), 'sensor': sensor, 'terms': terms}
        if best is not None:
            res[name(sensor, terms)] = best
    return res, 3 * n


def select(fits, N):
    jb = min(f['J'] for f in fits.values())
    pb = min(fits.values(), key=lambda f: f['J'])['p']
    s2 = max(1.0, jb / max(N - 3 - pb, 1))
    bic = {k: f['J'] / s2 + f['p'] * math.log(N) for k, f in fits.items()}
    best = min(bic, key=bic.get)
    side = SIDE[fits[best]['sensor']]
    other = min((v for k, v in bic.items() if SIDE[fits[k]['sensor']] != side), default=float('inf'))
    plaus = sorted(k for k, v in bic.items() if v <= bic[best] + DELTA)
    return {'best': best, 'side': side, 'side_ok': other - bic[best] >= DELTA, 'side_margin': round(other - bic[best], 1),
            'plausible': plaus, 's2': s2, 'bic': bic}


def effect(ch, f, ws, te, t_at):
    """Predicted channel effect (C, K, Y) at times t_at (array) relative to ws, in channel units."""
    if f['sensor'] == 'none':
        return np.zeros((len(t_at), 3))
    m = (ch['t'] >= ws) & (ch['t'] <= max(t_at) + 1e-9)
    X = np.column_stack(cols(ch, m, f['sensor'], f['terms'], f['tau'], ws, te))
    y = X @ np.array(f['theta'])
    n = int(m.sum())
    tt = ch['t'][m]
    return np.array([[np.interp(ta, tt, y[i * n:(i + 1) * n]) - y[i * n] for i in range(3)] for ta in t_at])


def explain(ch, det, t_end):
    ws = det - V.WIN_PRE_S
    S = sig()
    sv = np.array([S['C'], S['K'], S['Y']])
    side_t = side = None
    h_ref = min(det + 10.0, ch['t'][-1])
    hist = []
    te = det
    last = None
    while te <= min(det + V.MAX_EVID_S, t_end) + 1e-9:
        fits, N = fit_all(ch, ws, te, det)
        if fits is None:
            te += V.STEP_S
            continue
        sel = select(fits, N)
        last = (te, sel, fits)
        if side is None and sel['side_ok']:
            side_t, side = te, sel['side']
            if side == 'none':
                return side_t, side, last
        if side is not None and sel['side_ok'] and sel['side'] != 'none':
            # what is compared: the predicted effect at a FIXED future time (alarm + 10 s), so a
            # growing error counts as settled once successive fits agree on where it is going
            eff = effect(ch, fits[sel['best']], ws, te, [h_ref])[0] / sv
            hist.append((te, sel['best'], eff))
            old = [h for h in hist if h[0] <= te - V.SETTLE_S + 1e-9]
            one_side = {SIDE[fits[q]['sensor']] for q in sel['plausible']} == {sel['side']}
            if old and one_side:
                o = old[-1]
                # settled = same SENSOR and its predicted channel effect stable; which nested
                # error model is best may still change (they agree on what matters)
                if SIDE[fits[o[1]]['sensor']] == sel['side'] and \
                        np.linalg.norm(eff - o[2]) <= V.SETTLE_REL * np.linalg.norm(eff) + 1.0:
                    return side_t, side, last
        te += V.STEP_S
    return side_t, side, last


# ── K alarm ──────────────────────────────────────────────────────────────────
def k1(ch):
    t = ch['t']
    i1 = np.clip(np.searchsorted(t, t - 1.0, side='right') - 1, 0, None)
    K1 = ch['K'] - ch['K'][i1]
    K1[(t - t[i1] > 1.5) | (ch['s']['v'] < 1.0)] = 0.0
    return K1


def floor_k():
    global FLOOR_K
    if FLOOR_K is None:
        mx = 0.0
        for k in E.floors()['trials']:
            ch = channels(P.load_cache(k))
            t = ch['t']
            K1 = k1(ch)
            mx = max(mx, float(np.abs(K1[t > t[0] + 5]).max()))
        FLOOR_K = 1.2 * mx
    return FLOOR_K


def detect(ch, onset, end):
    d, c, pre = E.detect(ch['s'], onset, end)
    t = ch['t']
    K1 = k1(ch)
    hit = np.flatnonzero((t >= onset - 0.2) & (t <= end) & (np.abs(K1) > floor_k()))
    if len(hit) and (d is None or t[hit[0]] < d):
        return float(t[hit[0]]), 'K1', pre
    return d, c, pre


# ── hook for review_unmodelled.py ────────────────────────────────────────────
FUT = ('fut:hold', 'fut:trend', 'fut:up', 'fut:down')


def futures(ch, f, ws, te, hi):
    """Generic error futures in channel space from the best model's fitted effect curve:
    hold (stops growing), trend (keeps its last-1 s rate), up / down (the largest rate seen in
    the last 2 s after the fitted change, either sign: the error may come back at its worst)."""
    tt = np.arange(ws, te + 1e-9, 0.1)
    e = effect(ch, f, ws, te, tt)
    # rates on 0.1 s steps; the step containing the fitted change time is skipped (a step's jump
    # is not a rate the error keeps up), and so is anything before it
    tau = f['tau'] if f['terms'] != 'spline' and f['tau'] is not None else ws
    rates = np.diff(e, axis=0) / 0.1
    t0 = tt[:-1]
    ok = t0 >= tau
    last1 = ok & (t0 >= te - 1.0)
    last2 = ok & (t0 >= te - 2.0)
    r_now = rates[last1].mean(axis=0) if last1.any() else np.zeros(3)
    r_max = np.abs(rates[last2]).max(axis=0) if last2.any() else np.abs(r_now)
    dt = hi - te
    return {'fut:hold': e[-1], 'fut:trend': e[-1] + r_now * dt,
            'fut:up': e[-1] + r_max * dt * np.sign(r_now + 1e-12),
            'fut:down': e[-1] - r_max * dt * np.sign(r_now + 1e-12)}


def explain_for_review(ch, det, t_end):
    side_t, side, (te, sel, fits) = explain(ch, det, t_end)
    ws = det - V.WIN_PRE_S
    best = sel['best']
    pl = list(sel['plausible'])
    cache = {}

    def predict(model, hi):
        if model.startswith('fut:'):
            if hi not in cache:
                cache[hi] = futures(ch, fits[best], ws, te, hi)
            return cache[hi][model]
        return effect(ch, fits[model], ws, te, [hi])[0]
    return {'side_t': side_t, 'side': side, 'te': te, 'best': best, 'best_side': SIDE[fits[best]['sensor']],
            'plausible': pl + (list(FUT) if best != 'none' else []), 'ws': ws, 'predict': predict}
