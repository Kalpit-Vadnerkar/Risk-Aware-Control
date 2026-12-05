#!/usr/bin/env python3
"""Review check (2026-12-04, notes section 3): does the explain step hold up on faults outside
its library?

Offline, OPEN LOOP: a synthetic sensor error is added to a cached fault-free drive (gyro, NDT
pose or steering); Autoware's reaction is not simulated (the EKF, NDT's prior and the vehicle
path stay as recorded). So this tests detection, isolation and sizing on the evidence channels,
not the response. A library fault of each kind is the control: its rows should look like the
real closed-loop trials.

Per (drive, onset, fault): the v2 alarm, the side (gyro / NDT / none) and the best model at the
settled decision, and the 10 s-ahead prediction: the change of the fault's true effect on the
channels over [decision, decision + 10 s] against the change the chosen model predicts
(weighted by 1/sigma per channel). The explain step is pluggable (--explainer v2 | v3).

  python3 review_unmodelled.py [--jobs 6] [--explainer v2] [--only FAULT]
"""
import argparse, glob, json, math, os, sys, time
from multiprocessing import Pool
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v2 as V  # noqa: E402
P, E, W = V.P, V.E, V.P.wrap
OUT = os.path.join(E.REPO, 'experiments', 'analysis', 'fault_model_review')
AHEAD_S = 10.0
D2R = math.pi / 180

# kind: library (v2 has this model) or unmodelled; side: the sensor at fault
FAULTS = {
    # library controls
    'gyro_bias':      dict(lib=True,  side='gyro', g=lambda t, g, a: np.where(a, 0.03, 0.0)),
    'gyro_scale':     dict(lib=True,  side='gyro', g=lambda t, g, a: np.where(a, -0.3 * g, 0.0)),
    'gyro_frozen':    dict(lib=True,  side='gyro', frozen=True),
    'ndt_yaw_step':   dict(lib=True,  side='ndt',  yaw=lambda dt: np.where(dt >= 0, 2.0 * D2R, 0.0)),
    'ndt_lat_step':   dict(lib=True,  side='ndt',  lat=lambda dt: np.where(dt >= 0, 1.0, 0.0)),
    # outside the library
    'gyro_sine':      dict(lib=False, side='gyro', g=lambda t, g, a: np.where(a, 0.03 * np.sin(2 * np.pi * t / 4.0), 0.0)),
    'gyro_intermit':  dict(lib=False, side='gyro', g=lambda t, g, a: np.where(a & ((t % 2.0) < 1.0), 0.04, 0.0)),
    'gyro_drift':     dict(lib=False, side='gyro', g=lambda t, g, a: np.where(a, 0.01 * t, 0.0)),
    'gyro_bias_scale': dict(lib=False, side='gyro', g=lambda t, g, a: np.where(a, 0.02 - 0.2 * g, 0.0)),
    'gyro_delay':     dict(lib=False, side='gyro', delay=0.3),
    'ndt_yaw_drift':  dict(lib=False, side='ndt',  yaw=lambda dt: np.where(dt >= 0, 0.3 * D2R * dt, 0.0)),
    'ndt_yaw_sine':   dict(lib=False, side='ndt',  yaw=lambda dt: np.where(dt >= 0, 1.5 * D2R * np.sin(2 * np.pi * dt / 3.0), 0.0)),
    'ndt_yaw_lat':    dict(lib=False, side='ndt',  yaw=lambda dt: np.where(dt >= 0, 1.5 * D2R, 0.0),
                           lat=lambda dt: np.where(dt >= 0, 0.5, 0.0)),
    'ndt_lat_drift':  dict(lib=False, side='ndt',  lat=lambda dt: np.where(dt >= 0, 0.2 * dt, 0.0)),
    'ndt_lon_step':   dict(lib=False, side='ndt',  lon=lambda dt: np.where(dt >= 0, 1.5, 0.0)),
    'ndt_latency':    dict(lib=False, side='ndt',  ndelay=0.3),
    'steer_offset':   dict(lib=False, side='steer', s=lambda t, d, a: np.where(a, 2.0 * D2R, 0.0)),
    'steer_scale':    dict(lib=False, side='steer', s=lambda t, d, a: np.where(a, -0.3 * d, 0.0)),
}


def inject(z, f, on):
    z = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in z.items()}
    for gk in ('imu_f', 'imu'):
        g = z[gk]
        if len(g) == 0:
            continue
        a = g[:, 0] >= on
        if 'g' in f:
            g[:, 1] += f['g'](g[:, 0] - on, g[:, 1], a)
        if f.get('frozen'):
            g[a, 1] = np.interp(on, g[:, 0], g[:, 1])
        if 'delay' in f:
            g[a, 1] = np.interp(g[a, 0] - f['delay'], g[:, 0], g[:, 1])
    if 's' in f:
        st = z['steer']
        a = st[:, 0] >= on
        st[:, 1] += f['s'](st[:, 0] - on, st[:, 1], a)
    n = z['ndt']
    dt = n[:, 0] - on
    if 'ndelay' in f:
        a = dt >= 0
        src = n.copy()
        uy = np.unwrap(src[:, 3])
        for j, col in ((1, src[:, 1]), (2, src[:, 2]), (3, uy)):
            n[a, j] = np.interp(n[a, 0] - f['ndelay'], src[:, 0], col)
        n[:, 3] = W(n[:, 3])
    hd = n[:, 3].copy()
    if 'lat' in f:
        l = f['lat'](dt)
        n[:, 1] += -np.sin(hd) * l
        n[:, 2] += np.cos(hd) * l
    if 'lon' in f:
        l = f['lon'](dt)
        n[:, 1] += np.cos(hd) * l
        n[:, 2] += np.sin(hd) * l
    if 'yaw' in f:
        n[:, 3] = W(n[:, 3] + f['yaw'](dt))
    return z


def onsets(z):
    gt = z['gt']
    t0, t1 = gt[0, 0] + 30, gt[-1, 0] - 25
    out = []
    for t in np.arange(t0, t1, 20.0):
        v = np.interp(np.arange(t, t + 8, 0.5), gt[:, 0], gt[:, 4])
        if v.min() < 2.0:
            continue
        m = (gt[:, 0] >= t) & (gt[:, 0] <= t + 8)
        turn = float(np.abs(gt[m, 5]).max()) > 0.1
        out.append((float(t), 'turn' if turn else 'straight'))
    return out


def model_curve(ch, ws, t_hi, model, f):
    """The chosen model's predicted channel effect (C, K, Y) over [ws, t_hi], offsets excluded."""
    m = (ch['t'] >= ws) & (ch['t'] <= t_hi + 1e-9)
    if model == 'none':
        n = int(m.sum())
        return m, np.zeros(n), np.zeros(n), np.zeros(n)
    x, known = V._design(ch, m, model, f['tau'], f['r'])
    y = x * f['theta'] + (known if known is not None else 0.0)
    n = int(m.sum())
    return m, y[:n], y[n:2 * n], y[2 * n:]


def score_ahead(ch_c, ch_f, ex, S):
    """The fault's total effect at decision + AHEAD_S (since the window start), true (faulty -
    clean) vs predicted, in sigma units per channel. point = the best model; band = every
    plausible model (coverage: the truth inside the band's [min, max] +- max(3 sigma, 30 %) on the channel
    where the true effect is largest)."""
    t = ch_f['t']
    ws, dec = ex['ws'], ex['te']
    hi = dec + AHEAD_S
    if t[-1] < hi:
        return None
    sv = np.array([S['C'], S['K'], S['Y']])
    eff = {c: ch_f[c] - np.interp(t, ch_c['t'], ch_c[c]) for c in 'CKY'}
    tv = np.array([(np.interp(hi, t, eff[c]) - np.interp(ws, t, eff[c])) for c in 'CKY']) / sv
    pred = {mname: np.asarray(ex['predict'](mname, hi)) / sv for mname in ex['plausible']}
    pv = pred.get(ex['best'], np.zeros(3))
    nt = float(np.linalg.norm(tv))
    if nt < 3.0:
        return {'true_n': round(nt, 1), 'rel': None}
    j = int(np.argmax(np.abs(tv)))
    band = np.array([p[j] for p in pred.values()] or [0.0])
    tol = max(3.0, 0.3 * abs(tv[j]))
    cov = bool(band.min() - tol <= tv[j] <= band.max() + tol)
    width = float((band.max() - band.min()) / abs(tv[j]))
    return {'true_n': round(nt, 1), 'rel': round(float(np.linalg.norm(pv - tv) / nt), 3),
            'ratio_main': round(float(pv[j] / tv[j]), 3), 'covered': cov, 'band_rel': round(width, 3)}


EXPLAINERS = {}


def explain_v2(ch, det, t_end):
    side_t, side, last = V.explain(ch, det, t_end)
    te, sel, fits = last
    ws = det - V.WIN_PRE_S

    def predict(mname, hi):
        if mname == 'none':
            return np.zeros(3)
        m, Cc, Kc, Yc = model_curve(ch, ws, hi, mname, fits[mname])
        tt = ch['t'][m]
        return np.array([np.interp(hi, tt, y) - y[0] for y in (Cc, Kc, Yc)])
    return {'side_t': side_t, 'side': side, 'te': te, 'best': sel['best'], 'best_side': V.SIDE[sel['best']],
            'plausible': sel['plausible'], 'ws': ws, 'predict': predict}


EXPLAINERS['v2'] = (explain_v2, V.channels, lambda ch, on, end: E.detect(ch['s'], on, end))


def one(job):
    key, on, where, fname, explainer = job
    if explainer not in EXPLAINERS:
        import importlib
        mod = importlib.import_module(explainer)
        EXPLAINERS[explainer] = (mod.explain_for_review, mod.channels, mod.detect)
    fx, chf, detf = EXPLAINERS[explainer]
    f = FAULTS[fname]
    z0 = P.load_cache(key)
    zf = inject(z0, f, on)
    ch_c, ch_f = chf(z0), chf(zf)
    det, chan, pre = detf(ch_f, on, on + 30)
    r = {'trial': key, 'onset': round(on, 1), 'where': where, 'fault': fname, 'lib': f['lib'],
         'truth_side': f['side'], 'detect_s': None if det is None else round(det - on, 2), 'channel': chan}
    if det is None or chan == 'lost':
        return r
    ex = fx(ch_f, det, min(on + 30, ch_f['t'][-1] - 1))
    r.update(side=ex['best_side'] if ex['side'] not in (None, 'none') else ex['side'], first_side=ex['side'],
             side_s=None if ex['side_t'] is None else round(ex['side_t'] - on, 2),
             decision_s=round(ex['te'] - on, 2), best=ex['best'], plausible=ex['plausible'])
    r['ahead'] = score_ahead(ch_c, ch_f, ex, V.sig())
    return r


def jobs(explainer, only=None):
    keys = sorted(os.path.basename(k)[:-4] for k in glob.glob(os.path.join(P.CACHE_DIR, '*nominal__*.npz')))
    out = []
    for k in keys:
        for on, where in onsets(P.load_cache(k)):
            for fn in FAULTS:
                if only and fn not in only.split(','):
                    continue
                out.append((k, on, where, fn, explainer))
    return out


def report(rows, explainer):
    L = [f'# Faults outside the library: explain step {explainer} (open-loop injection)', '',
         f"{len(rows)} injections: {len({r['trial'] for r in rows})} fault-free drives x onsets every 20 s "
         f"(moving > 2 m/s; 'turn' = truth yaw rate > 0.1 rad/s within 8 s) x {len(FAULTS)} faults. "
         f"Side = the best model's side at the final decision. Side right = the faulty sensor's side (v2 has no steering side). "
         f"Ahead = the fault's total effect on C, K, Y at decision + 10 s, model vs truth, 1/sigma weighted; "
         f"good = relative error <= 0.3.", '',
         '| fault | library | n | detected | detect s (median) | side right | side wrong | undecided | best model (top) | '
         'ahead scored | point good | rel. error median | band covers truth | band width median |', '|' + '---|' * 14]
    for fn in FAULTS:
        R = [r for r in rows if r['fault'] == fn]
        if not R:
            continue
        D = [r for r in R if r.get('detect_s') is not None and r.get('channel') != 'lost']
        want = {'gyro': 'gyro', 'ndt': 'ndt', 'steer': 'steer'}[R[0]['truth_side']]
        right = [r for r in D if r.get('side') == want]
        wrong = [r for r in D if r.get('side') not in (None, want, 'none')]
        und = [r for r in D if r.get('side') in (None, 'none')]
        top = {}
        for r in D:
            top[r.get('best')] = top.get(r.get('best'), 0) + 1
        topl = ', '.join(f"{k} {v}" for k, v in sorted(top.items(), key=lambda kv: -kv[1])[:3])
        A = [r for r in D if r.get('ahead') and r['ahead'].get('rel') is not None]
        good = [r for r in A if r['ahead']['rel'] <= 0.3]
        med = np.median([r['ahead']['rel'] for r in A]) if A else float('nan')
        dmed = np.median([r['detect_s'] for r in D]) if D else float('nan')
        cov = sum(1 for r in A if r['ahead'].get('covered'))
        bw = np.median([r['ahead']['band_rel'] for r in A]) if A else float('nan')
        L.append(f"| {fn} | {'yes' if R[0]['lib'] else 'no'} | {len(R)} | {len(D)} | {dmed:.2f} | {len(right)} | {len(wrong)} | "
                 f"{len(und)} | {topl} | {len(A)} | {len(good)} | {med:.2f} | {cov} | {bw:.2f} |")
    L += ['', 'By onset place (unmodelled faults only):', '', '| where | detected | side right | point good / scored | band covers / scored |', '|---|---|---|---|---|']
    for w in ('straight', 'turn'):
        R = [r for r in rows if not r['lib'] and r['where'] == w]
        D = [r for r in R if r.get('detect_s') is not None and r.get('channel') != 'lost']
        rt = [r for r in D if r.get('side') == r['truth_side']]
        A = [r for r in D if r.get('ahead') and r['ahead'].get('rel') is not None]
        L.append(f"| {w} | {len(D)}/{len(R)} | {len(rt)}/{len(D)} | {sum(r['ahead']['rel'] <= 0.3 for r in A)}/{len(A)} | "
                 f"{sum(1 for r in A if r['ahead'].get('covered'))}/{len(A)} |")
    return '\n'.join(L) + '\n'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--explainer', default='v2')
    ap.add_argument('--only', default=None)
    ap.add_argument('--limit', type=int, default=0)
    a = ap.parse_args()
    V.sig(); E.floors()
    J = jobs(a.explainer, a.only)
    if a.limit:
        J = J[:a.limit]
    print(len(J), 'jobs', flush=True)
    t0 = time.time()
    rows = []
    with Pool(a.jobs) as pool:
        for i, r in enumerate(pool.imap_unordered(one, J, chunksize=2)):
            rows.append(r)
            if i % 100 == 0:
                print(i, round(time.time() - t0), flush=True)
    os.makedirs(OUT, exist_ok=True)
    tag = a.explainer + ('' if not a.only else '_' + a.only.replace(',', '+'))
    json.dump(rows, open(os.path.join(OUT, f'unmodelled_{tag}.json'), 'w'), indent=0, default=P._json)
    md = report(rows, a.explainer)
    open(os.path.join(OUT, f'unmodelled_{tag}.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
