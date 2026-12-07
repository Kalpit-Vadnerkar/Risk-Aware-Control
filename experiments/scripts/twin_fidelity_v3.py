#!/usr/bin/env python3
"""Identify the twin's vehicle plant from fault-free driving and recheck twin fidelity (2026-12-05).

  planned    Autoware's planned trajectory (/planning/trajectory, first 60 points of each message)
             from the route-source nominal bag of each goal -> planned_path_<goal>.npz (needs ROS
             sourced; two topic-filtered bag reads, ~45 s; never alongside a live sim)
  identify   fit A, B (understeer) and s (sideslip) on the 6 nominal drives only
             -> experiments/configs/twin_plant_v3.json
  selftest   twin_v3 with the kinematic plant == predict_imu_sweep.simulate (bit for bit), timing
  nominal    replay all 13 fault-free drives in the twin (no fault), both plants: steering angle,
             yaw rate and path offset against the recording. Train = 6 nominal, test = 7 relay-nominal.
  faults     every trial the v2 evaluator scored for fidelity (dev + held-out): the twin with the
             TRUE fault and no response, both plants, against what Autoware actually did
  report     -> experiments/analysis/twin_fidelity_v3/report.md

Plant (twin_v3.py): r = v tan(delta) / L / (1 + A + B v^2), sideslip beta = s v r at base_link.
"""
import argparse
import glob
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import predict_imu_sweep as PS  # noqa: E402
import twin_v3 as T  # noqa: E402
import framework_offline_eval as E  # noqa: E402

REPO = PS.REPO_DIR
OUT = os.path.join(REPO, 'experiments', 'analysis', 'twin_fidelity_v3')
EVALS = [os.path.join(REPO, 'experiments', 'analysis', 'framework_eval', f) for f in ('v2_eval.json', 'v2_eval_heldout.json')]
PLANTS = ('kinematic', 'identified', 'kinematic_planned', 'identified_planned')
TURN_ALAT = 0.5


def nominal_keys(prefix):
    ks = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(PS.CACHE_DIR, prefix + '__goal_*.npz')))
    return ks


# ── identify ────────────────────────────────────────────────────────────────
def _rates(key):
    """0.5 s rates at 10 Hz while moving: kinematic yaw rate (steering report, truth speed), truth
    yaw rate, truth sideslip at base_link, lateral acceleration."""
    z = PS.load_cache(key)
    gt, st = z['gt'], z['steer']
    t = np.arange(gt[0, 0] + 5, gt[-1, 0] - 1, 0.1)
    v = np.interp(t, gt[:, 0], gt[:, 4])
    yaw = np.interp(t, gt[:, 0], np.unwrap(gt[:, 3]))
    x = np.interp(t, gt[:, 0], gt[:, 1]); y = np.interp(t, gt[:, 0], gt[:, 2])
    tq = np.arange(t[0] - 1, t[-1], 0.02)
    wk = np.interp(tq, gt[:, 0], gt[:, 4]) * np.tan(np.interp(tq, st[:, 0], st[:, 1])) / PS.P['L']
    Wk = np.interp(t, tq, np.r_[0.0, np.cumsum(np.diff(tq) * wk[1:])])
    i = np.arange(len(t)) - 5
    ok = (i >= 0) & (v > 1.0)
    i = np.clip(i, 0, None)
    dt = t - t[i] + 1e-9
    w_true = (yaw - yaw[i]) / dt
    w_kin = (Wk - Wk[i]) / dt
    trav = np.arctan2(y - y[i], x - x[i])
    beta = PS.wrap(trav - 0.5 * (yaw + yaw[i]))
    vm = 0.5 * (v + v[i])
    return dict(v=vm[ok], w_true=w_true[ok], w_kin=w_kin[ok], beta=beta[ok], alat=(vm * w_true)[ok])


def _cat(keys):
    D = {}
    for k in keys:
        for c, a in _rates(k).items():
            D.setdefault(c, []).append(a)
    return {c: np.concatenate(a) for c, a in D.items()}


def _steer_fit(keys, grid_d=(0.0, 0.01, 0.02, 0.03, 0.05, 0.1, 0.24), grid_t=(0.005, 0.01, 0.02, 0.03, 0.05, 0.1, 0.27)):
    """Steering actuator: steering report = first-order lag (tau) of the gate's command delayed by
    delay. Returns {(delay, tau): rms deg}."""
    res = {}
    for k in keys:
        z = PS.load_cache(k)
        c, st = z['cmd'], z['steer']
        m = (st[:, 0] > c[0, 0] + 5) & (st[:, 0] < c[-1, 0] - 1)
        t, y = st[m, 0][::3], st[m, 1][::3]
        dt = 0.005
        tt = np.arange(t[0], t[-1], dt)
        for de in grid_d:
            u = np.interp(tt - de, c[:, 0], c[:, 1])
            for ta in grid_t:
                a_ = min(1.0, dt / ta)
                d = np.empty_like(tt); x = y[0]
                for i, ui in enumerate(u):
                    x += (ui - x) * a_; d[i] = x
                e = np.interp(t, tt, d) - y
                res.setdefault((de, ta), []).append(e)
    return {k: float(np.degrees(np.sqrt(np.mean(np.concatenate(v) ** 2)))) for k, v in res.items()}


def cmd_identify(args):
    s_tr = _steer_fit(nominal_keys('nominal'))
    s_te = _steer_fit(nominal_keys('lidar_relay_nominal'))
    (sd, stau) = min(s_tr, key=s_tr.get)
    tr = _cat(nominal_keys('nominal'))
    te = _cat(nominal_keys('lidar_relay_nominal'))
    X = lambda d: np.c_[d['w_true'], d['v'] ** 2 * d['w_true']]
    (A, B), *_ = np.linalg.lstsq(X(tr), tr['w_kin'] - tr['w_true'], rcond=None)
    (s,), *_ = np.linalg.lstsq(tr['alat'][:, None], tr['beta'], rcond=None)

    def rms(d, pred_kin, beta_pred):
        m = np.abs(d['alat']) >= TURN_ALAT
        e_w = np.degrees(d['w_kin'] - pred_kin)
        e_b = np.degrees(d['beta'] - beta_pred)
        return dict(n=int(len(e_w)), n_turn=int(m.sum()),
                    w_rms=float(np.sqrt(np.mean(e_w ** 2))), w_rms_turn=float(np.sqrt(np.mean(e_w[m] ** 2))),
                    beta_rms=float(np.sqrt(np.mean(e_b ** 2))), beta_rms_turn=float(np.sqrt(np.mean(e_b[m] ** 2))))
    ev = {}
    for name, d in (('train_nominal6', tr), ('test_relay7', te)):
        ev[name] = {'kinematic': rms(d, d['w_true'], 0 * d['beta']),
                    'identified': rms(d, d['w_true'] * (1 + A + B * d['v'] ** 2), s * d['alat'])}
    out = {'identified': time.strftime('%Y-%m-%d'), 'A': float(A), 'B': float(B), 's_rad_per_mps2': float(s),
           's_deg_per_mps2': math.degrees(s),
           'fit_on': nominal_keys('nominal'), 'tested_on': nominal_keys('lidar_relay_nominal'),
           'model': 'r = v tan(delta)/L/(1+A+B v^2); beta = s v r (base_link); truth from AWSIM ground truth, '
                    'delta from the steering report, 0.5 s rates at 10 Hz while v > 1 m/s',
           'eval_kinematic_rate_error_deg_s': ev,
           'steer_delay_s': sd, 'steer_tau_s': stau,
           'steer_fit_rms_deg': {'train_nominal6': s_tr[(sd, stau)], 'test_relay7': s_te[(sd, stau)],
                                 'mpc_model_0.24_0.27_train': s_tr[(0.24, 0.27)], 'mpc_model_0.24_0.27_test': s_te[(0.24, 0.27)]},
           'max_abs_alat_mps2': float(max(np.abs(tr['alat']).max(), np.abs(te['alat']).max()))}
    os.makedirs(os.path.dirname(T.PLANT_FILE), exist_ok=True)
    json.dump(out, open(T.PLANT_FILE, 'w'), indent=1)
    print(json.dumps(out, indent=1))


# ── planned path ────────────────────────────────────────────────────────────
def cmd_planned(args):
    sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
    import bag_access as BA
    for g in PS.GOALS:
        key = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(PS.CACHE_DIR, f'nominal__{g}__*.npz')))[0]
        c, _, t = key.split('__')
        pts = []
        for _, msg, _ in BA.iter_messages(os.path.join(REPO, 'experiments', 'data', c, g, t, 'rosbag'),
                                          topics=['/planning/trajectory']):
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            for k, pt in enumerate(msg.points[:60]):
                pts.append((st, k, pt.pose.position.x, pt.pose.position.y, pt.longitudinal_velocity_mps))
        pts = np.array(pts)
        np.savez_compressed(os.path.join(OUT, f'planned_{g}.npz'), pts=pts, source=key)
        R = PS._route(g)
        S, Lt = np.empty(len(pts)), np.empty(len(pts))
        for i0 in range(0, len(pts), 5000):
            x, y = pts[i0:i0 + 5000, 2][:, None], pts[i0:i0 + 5000, 3][:, None]
            j = np.clip(np.argmin((R.x[None] - x) ** 2 + (R.y[None] - y) ** 2, 1), 0, R.n - 2)
            ex, ey = x[:, 0] - R.x[j], y[:, 0] - R.y[j]
            S[i0:i0 + 5000] = R.s[j] + np.cos(R.yaw[j]) * ex + np.sin(R.yaw[j]) * ey
            Lt[i0:i0 + 5000] = -np.sin(R.yaw[j]) * ex + np.cos(R.yaw[j]) * ey
        bins = np.round(S / R.ds).astype(int)
        off = np.full(R.n, np.nan)
        for b in np.unique(bins):
            m = bins == b
            if 0 <= b < R.n and m.sum() >= 3:
                off[b] = np.median(Lt[m])
        ok = ~np.isnan(off)
        off = np.interp(R.s, R.s[ok], off[ok])
        np.savez_compressed(os.path.join(OUT, f'planned_path_{g}.npz'), s=R.s, off=off,
                            x=R.x - np.sin(R.yaw) * off, y=R.y + np.cos(R.yaw) * off)
        cv = np.abs(R.kappa) > 0.02
        print(g, key, f"planned - driven: |off| p95 {np.percentile(np.abs(off), 95):.3f} m, max {np.abs(off).max():.3f} m, "
                      f"in curves {np.mean((off * np.sign(R.kappa))[cv]):+.3f} m toward the inside")


# ── selftest ────────────────────────────────────────────────────────────────
def cmd_selftest(args):
    key = sorted(
        os.path.basename(p)[:-4] for p in glob.glob(os.path.join(PS.CACHE_DIR, 'imu_bias_008__goal_007__*.npz')))[0]
    z = PS.load_cache(key)
    wins = PS.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
    on = wins[0]['on']
    route, sdf = PS._route('goal_007'), PS._sdf()
    orig = PS.simulate
    T.CTRL = 'driven'
    t0 = time.time(); a = orig(route, sdf, z['gt'], on - 15, on + 30, wins, seed=0); t1 = time.time()
    T.set_fast(False)
    b = T.simulate(route, sdf, z['gt'], on - 15, on + 30, wins, seed=0, plant=T.KINEMATIC); t2 = time.time()
    T.set_fast(True)
    T.simulate(route, sdf, z['gt'], on - 15, on + 16, wins, seed=0, plant=T.KINEMATIC)    # JIT warm-up
    t3 = time.time()
    f = T.simulate(route, sdf, z['gt'], on - 15, on + 30, wins, seed=0, plant=T.KINEMATIC); t4 = time.time()
    c = T.simulate(route, sdf, z['gt'], on - 15, on + 30, wins, seed=0, plant=T.identified())
    same = all(np.array_equal(a[k], b[k]) for k in a)
    dfast = max(float(np.max(np.abs(a[k] - f[k]))) for k in ('x', 'y', 'th', 'delta', 'psi', 'tlat'))
    print(f'{key}: kinematic twin_v3 (python MPC) == frozen simulate: {same}; numba MPC max abs diff {dfast:.2e}; '
          f'45 s simulated in {t1 - t0:.1f} s frozen / {t2 - t1:.1f} s python / {t4 - t3:.2f} s numba')
    same = same and dfast < 1e-6
    print(f'peak |tlat| frozen {np.abs(a["tlat"]).max():.3f} m, identified {np.abs(c["tlat"]).max():.3f} m')
    if not same:
        sys.exit(1)


# ── nominal replay ──────────────────────────────────────────────────────────
def _nominal_one(job):
    key, plant = job
    T.use_plant(plant)
    z = PS.load_cache(key)
    gt, st = z['gt'], z['steer']
    goal = key.split('__')[1]
    route, sdf = PS._route(goal), PS._sdf()
    mv = np.flatnonzero(gt[:, 4] > 1.0)
    t0, t1 = gt[mv[0], 0] + 5.0, gt[mv[-1], 0]
    L = T.simulate(route, sdf, gt, t0, t1, [], seed=0)
    t = L['t']
    v = np.interp(t, gt[:, 0], gt[:, 4])
    wz = np.interp(t, gt[:, 0], gt[:, 5])
    d_rec = np.interp(t, st[:, 0], st[:, 1])
    _, _, _, tlat_rec, _ = PS.recorded_series(z, route, sdf)
    t_r = gt[::6, 0]
    tlat_rec = np.interp(t, t_r, tlat_rec)
    m = v > 1.0
    turn = m & (np.abs(v * wz) >= TURN_ALAT)
    e_d = np.degrees(L['delta'] - d_rec)
    e_w = np.degrees(L['w_true'] - wz)
    e_l = L['tlat'] - tlat_rec
    sg = np.sign(wz)
    r = lambda e, mm: float(np.sqrt(np.mean(e[mm] ** 2))) if mm.any() else None
    return key, plant, dict(
        dur_s=float(t[-1] - t[0]), n_turn=int(turn.sum()),
        steer_rms=r(e_d, m), steer_rms_turn=r(e_d, turn),
        steer_signed_turn=float(np.mean((e_d * sg)[turn])) if turn.any() else None,
        yawrate_rms=r(e_w, m), yawrate_rms_turn=r(e_w, turn),
        tlat_rms=r(e_l, m), tlat_max=float(np.abs(e_l[m]).max()),
        departure=bool((L['margin'] < 0).any()))


def cmd_nominal(args):
    keys = nominal_keys('nominal') + nominal_keys('lidar_relay_nominal')
    jobs = [(k, p) for k in keys for p in PLANTS]
    res = {}
    with Pool(min(args.jobs, 6)) as pool:
        for k, p, s in pool.imap_unordered(_nominal_one, jobs):
            res.setdefault(k, {})[p] = s
            print(k, p, {a: (round(b, 3) if isinstance(b, float) else b) for a, b in s.items()}, flush=True)
    os.makedirs(OUT, exist_ok=True)
    json.dump(res, open(os.path.join(OUT, 'nominal.json'), 'w'), indent=1)


# ── fault trials ────────────────────────────────────────────────────────────
def _true_windows(key, det_s=None):
    z = PS.load_cache(key)
    if key.startswith('lidar_'):
        lf, lp, onset, off, tw = E.lidar_truth(E.trial_dir(key), z)
        if tw is None:
            # NDT lost (dropout / range / delay): as framework_eval_v2, the recorded gap at the alarm
            det = onset + det_s
            gaps = E.lost_alarms(E.signals(z))
            g = min(gaps, key=lambda q: abs(q[0] - det))
            return [{'on': g[1], 'off': g[2], 'kind': 'ndt_lost'}], onset
        return [tw], onset
    w = PS.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
    return w, w[0]['on']


def _fault_one(job):
    key, plant, det_s, t_h_stored = job
    T.use_plant(plant)
    wins, onset = _true_windows(key, det_s)
    gt = PS.load_cache(key)['gt']
    t_h = min(gt[-1, 0] - 1, onset + det_s + E.HORIZON_S)
    return key, plant, E.sim_outcome(key, wins, onset, t_h)


def eval_rows():
    rows = {}
    for f in EVALS:
        split = 'heldout' if 'heldout' in f else 'dev'
        for r in json.load(open(f))['rows']:
            if r.get('fidelity_true_none') is not None:
                rows[r['trial']] = dict(r, split=split)
    return rows


def cmd_faults(args):
    rows = eval_rows()
    jobs = [(k, p, r['detect_s'], None) for k, r in rows.items() for p in PLANTS]
    res = {}
    with Pool(min(args.jobs, 6)) as pool:
        for k, p, o in pool.imap_unordered(_fault_one, jobs):
            res.setdefault(k, {})[p] = o
            print(k, p, o['consequential'], o['departure_s'], o['lane_exit_s'], flush=True)
    out = {k: {'split': rows[k]['split'], 'family': rows[k]['family'], 'autoware': rows[k]['autoware_horizon'],
               'stored_v2': rows[k]['fidelity_true_none'], **res[k]} for k in rows}
    os.makedirs(OUT, exist_ok=True)
    json.dump(out, open(os.path.join(OUT, 'faults.json'), 'w'), indent=1)


# ── report ──────────────────────────────────────────────────────────────────
def cmd_report(args):
    plant = json.load(open(T.PLANT_FILE))
    L = ['# Twin fidelity with an identified plant (twin_v3)', '',
         f"Plant identified on the 6 nominal drives (`twin_fidelity_v3.py identify`): "
         f"A = {plant['A']:+.4f}, B = {plant['B']:+.6f} s^2/m^2, s = {plant['s_deg_per_mps2']:+.3f} deg per m/s^2. "
         f"Largest lateral acceleration in the data: {plant['max_abs_alat_mps2']:.2f} m/s^2.",
         f"Steering actuator (command -> steering report): delay {plant['steer_delay_s']:.2f} s, lag {plant['steer_tau_s']:.2f} s; "
         f"rms {plant['steer_fit_rms_deg']['train_nominal6']:.3f} / {plant['steer_fit_rms_deg']['test_relay7']:.3f} deg (train / test) "
         f"vs {plant['steer_fit_rms_deg']['mpc_model_0.24_0.27_train']:.3f} / {plant['steer_fit_rms_deg']['mpc_model_0.24_0.27_test']:.3f} "
         "for the MPC's own 0.24 s + 0.27 s model, which the frozen twin used as the plant.", '',
         '## Rate-level check (0.5 s rates, deg/s and deg)', '',
         '| set | plant | yaw-rate error rms / in turns | sideslip error rms / in turns |', '|---|---|---|---|']
    for sname, d in plant['eval_kinematic_rate_error_deg_s'].items():
        for p, e in d.items():
            L.append(f"| {sname} | {p} | {e['w_rms']:.3f} / {e['w_rms_turn']:.3f} | {e['beta_rms']:.3f} / {e['beta_rms_turn']:.3f} |")
    nf = os.path.join(OUT, 'nominal.json')
    if os.path.exists(nf):
        N = json.load(open(nf))
        L += ['', '## Fault-free drives replayed in the twin (no fault, closed loop)', '',
              'Twin against the recording while moving; "turns" = |a_lat| >= 0.5 m/s^2. '
              'Steering: the twin\'s MPC steering against the recorded steering angle. Path: the car\'s '
              'truth offset from the reference path, twin minus recording.', '',
              '| set | plant | drives | steering rms / turns (deg) | steering signed mean in turns (deg) | '
              'yaw rate rms / turns (deg/s) | path offset rms / max (m) | departures |',
              '|---|---|---|---|---|---|---|---|']
        for sname, pre in (('train: nominal', 'nominal__'), ('test: relay-nominal', 'lidar_relay_nominal__')):
            ks = [k for k in N if k.startswith(pre)]
            for p in PLANTS:
                S = [N[k][p] for k in ks]
                q = lambda c: np.sqrt(np.mean([s[c] ** 2 for s in S if s[c] is not None]))
                L.append(f"| {sname} | {p} | {len(S)} | {q('steer_rms'):.3f} / {q('steer_rms_turn'):.3f} | "
                         f"{np.mean([s['steer_signed_turn'] for s in S if s['steer_signed_turn'] is not None]):+.3f} | "
                         f"{q('yawrate_rms'):.3f} / {q('yawrate_rms_turn'):.3f} | {q('tlat_rms'):.3f} / "
                         f"{max(s['tlat_max'] for s in S):.3f} | {sum(s['departure'] for s in S)} |")
    ff = os.path.join(OUT, 'faults.json')
    if os.path.exists(ff):
        F = json.load(open(ff))
        L += ['', '## Fault trials: the twin with the true fault and no response vs Autoware', '',
              'Same trials and horizon (detection + 60 s) as the v2 evaluator\'s fidelity line. '
              '"kinematic (stored)" is v2\'s own number; "kinematic" is recomputed through twin_v3 and must match it.', '',
              '| split | family | trials | consequential in Autoware | match: stored v2 / ' + ' / '.join(PLANTS) + ' | '
              'first-consequence time error, median abs (s): ' + ' / '.join(PLANTS) + ' | peak deviation error, median abs (m): '
              + ' / '.join(PLANTS) + ' |', '|---|---|---|---|---|---|---|']
        groups = {}
        for k, r in F.items():
            groups.setdefault((r['split'], r['family']), []).append((k, r))
        groups[('all', 'all')] = list(F.items())
        for (sp, fam), items in groups.items():
            def match(p):
                return sum(r[p]['consequential'] == r['autoware']['consequential'] for _, r in items)

            def terr(p):
                e = [abs(E.first_t(r[p]) - E.first_t(r['autoware'])) for _, r in items
                     if E.first_t(r[p]) is not None and E.first_t(r['autoware']) is not None]
                return f"{np.median(e):.1f} (n={len(e)})" if e else '-'

            def perr(p):
                e = [abs(r[p]['peak_dev_m'] - r['autoware']['peak_dev_m']) for _, r in items
                     if r[p].get('peak_dev_m') is not None and r['autoware'].get('peak_dev_m') is not None]
                return f"{np.median(e):.2f}" if e else '-'
            L.append(f"| {sp} | {fam} | {len(items)} | {sum(r['autoware']['consequential'] for _, r in items)} | "
                     f"{match('stored_v2')} / " + ' / '.join(str(match(p)) for p in PLANTS) + ' | ' +
                     ' / '.join(terr(p) for p in PLANTS) + ' | ' + ' / '.join(perr(p) for p in PLANTS) + ' |')
        L += ['', '### Trials where a plant disagrees with Autoware', '',
              '| trial | split | Autoware | ' + ' | '.join(PLANTS) + ' |', '|---|---|---|' + '---|' * len(PLANTS)]
        tag = lambda o: ('**C** ' if o['consequential'] else 'ok ') + (f"{E.first_t(o):.1f}s" if E.first_t(o) is not None else '') + \
            (f" pk {o['peak_dev_m']:.2f}" if o.get('peak_dev_m') is not None else '')
        for k, r in sorted(F.items()):
            if any(r[p]['consequential'] != r['autoware']['consequential'] for p in PLANTS):
                L.append(f"| {k} | {r['split']} | {tag(r['autoware'])} | " + ' | '.join(tag(r[p]) for p in PLANTS) + ' |')
    md = '\n'.join(L) + '\n'
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'report.md'), 'w').write(md)
    print(md)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=('planned', 'identify', 'selftest', 'nominal', 'faults', 'report', 'all'))
    ap.add_argument('--jobs', type=int, default=6)
    a = ap.parse_args()
    for c in (('identify', 'selftest', 'nominal', 'faults', 'report') if a.cmd == 'all' else (a.cmd,)):
        globals()['cmd_' + c](a)


if __name__ == '__main__':
    main()
