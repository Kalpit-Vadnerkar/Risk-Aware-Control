#!/usr/bin/env python3
"""Figures for framework v3 (2026-12-07, revision notes 3, 4 and 9). One tool for the lecture and the
paper, so the figures always come from the current code and constants.

  signatures  how each sensor error moves the witness channels C, K, Y after it starts, from the
              error models alone (explain_v3's columns on a recorded fault-free drive with a turn);
              one panel per sensor / error term, in units of each channel's fault-free sigma
  fit         estimated sensor error (best model at the decision, extrapolated dashed) vs the true
              error over time, one panel per recorded fault trial
  futures     the best model's error up to the decision, then the four futures (hold, trend, up,
              down) and the other plausible models' extrapolations
  twin        twin-predicted lateral offset and road-edge margin over the horizon, for every
              hypothesis under each action (monitor, correct, stop), with the lane-exit and
              road-edge limits: which actions stay safe under every hypothesis
  timeline    C, K, Y around the fault with onset, alarm, side decision + hold-out, settled and
              action marked
  all         every figure for the default trials

  python3 plot_v3.py all [--plant identified_planned] [--hold-correct] [--out DIR]
  python3 plot_v3.py fit --trials imu_bias_008__goal_007__t1,lidar_extr_dy_all_10__goal_007__t2
Writes PNG (200 dpi) and PDF to experiments/analysis/figures_v3/ (or --out). Trials are matched by
prefix against the extraction cache. Never reads bags.
"""
import argparse
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v3 as F  # noqa: E402

X, XS, V, E, P, TW = F.X, F.XS, F.V, F.E, F.P, F.TW
OUT = os.path.join(P.REPO_DIR, 'experiments', 'analysis', 'figures_v3')
FIT_TRIALS = ('imu_bias_008__goal_007__t1', 'imu_scale__goal_007__t1', 'imu_stuck__goal_007__t1',
              'lidar_extr_yaw_all_50__goal_007__t1', 'lidar_extr_dy_all_10__goal_007__t2',
              'lidar_extr_yaw_all_ramp__goal_007__t1')
DECISION_TRIALS = ('imu_bias_008__goal_007__t1', 'lidar_extr_dy_all_10__goal_007__t2')
COL = {'C': '#1f77b4', 'K': '#d62728', 'Y': '#2ca02c'}
plt.rcParams.update({'font.size': 8, 'axes.titlesize': 8.5, 'axes.labelsize': 8, 'legend.fontsize': 7,
                     'figure.dpi': 100, 'axes.spines.top': False, 'axes.spines.right': False})


def key_of(prefix):
    ks = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(P.CACHE_DIR, prefix + '*.npz')))
    if not ks:
        raise SystemExit(f'no cached trial matches {prefix}')
    return ks[0]


def save(fig, out, name):
    os.makedirs(out, exist_ok=True)
    for ext in ('png', 'pdf'):
        fig.savefig(os.path.join(out, f'{name}.{ext}'), dpi=200, bbox_inches='tight')
    plt.close(fig)
    print('wrote', os.path.join(out, name + '.png'))


def sigv():
    S = XS.sig()
    return np.array([S['C'], S['K'], S['Y']])


# ── the decision path of one trial, with its intermediate results ───────────
def trace(key):
    z = P.load_cache(key)
    ch = XS.channels(z)
    gt = z['gt']
    if key.startswith('lidar_'):
        lf, lp, onset, off, tw = E.lidar_truth(E.trial_dir(key), z)
        true_wins = [tw] if tw else None
    else:
        true_wins = P.windows_from_fault(json.loads(str(z['fault'])), z['fw'])
        onset = true_wins[0]['on']
    det, chan, _ = XS.detect(ch, onset, gt[-1, 0] - 1)
    out = {'key': key, 'z': z, 'ch': ch, 'onset': onset, 'det': det, 'chan': chan, 'true_wins': true_wins}
    if det is None or chan == 'lost':
        return out
    side_t, side, (te, sel, fits) = X.explain(ch, det, gt[-1, 0] - 1)
    ws = det - V.WIN_PRE_S
    t_h = det + E.HORIZON_S
    out.update(side_t=side_t, side=side, te=te, sel=sel, fits=fits, ws=ws, t_h=t_h)
    if side in (None, 'none', 'steer'):
        return out
    hyps, corr = F.hypotheses(ch, fits, sel, ws, te, side, t_h + 1, F.FUTURES)
    fits0, N0 = X.fit_all(ch, ws, side_t, det)
    hold_corr = []
    if fits0 is not None:
        h0, c0 = F.hypotheses(ch, fits0, X.select(fits0, N0), ws, side_t, side, t_h + 1, False, simple=True)
        hold_corr = [w for w in (c0 or []) if w]
    out.update(hyps=hyps, corr=corr, hold_corr=hold_corr, t_hold=side_t + F.ACT_S, t_r=te + F.ACT_S)
    return out


def true_error(tr, tt):
    """The true error of the faulted sensor at times tt: gyro rate error (rad/s) from the faulted vs
    clean IMU; NDT (yaw rad, lateral m) from the NDT pose vs ground truth."""
    z = tr['z']
    if tr['key'].startswith('lidar_'):
        n, gt = z['ndt'], z['gt']
        x, y = np.interp(n[:, 0], gt[:, 0], gt[:, 1]), np.interp(n[:, 0], gt[:, 0], gt[:, 2])
        yaw = np.interp(n[:, 0], gt[:, 0], np.unwrap(gt[:, 3]))
        ey = P.wrap(n[:, 3] - yaw)
        el = -np.sin(yaw) * (n[:, 1] - x) + np.cos(yaw) * (n[:, 2] - y)
        return np.c_[np.interp(tt, n[:, 0], ey), np.interp(tt, n[:, 0], el)]
    f, c = z['imu_f'], z['imu']
    return np.interp(tt, f[:, 0], f[:, 1]) - np.interp(tt, c[:, 0], c[:, 1])


def win_error(ch, wins, tt):
    """Sensor error a list of twin windows describes (gyro rate error, or NDT yaw / lateral)."""
    wk = np.interp(tt, ch['t'], F._wkin(ch))
    g = np.zeros_like(tt)
    nd = np.zeros((len(tt), 2))
    for w in wins:
        on = (tt >= w['on']) & (tt < w['off'])
        if w['kind'] == 'gyro_gen':
            e = w.get('b', 0.0) + w.get('d', 0.0) * (tt - w['tau']) + w.get('c', 0.0) * wk
            if w.get('sk') is not None:
                e = e + np.interp(tt, w['sk'], w['sv'])
            g += np.where(on, e, 0.0)
        elif w['kind'] == 'ndt_gen':
            tg = np.array(w['tg'])
            for j, (vals, sl) in enumerate(((w['yy'], w['sy']), (w['ll'], w['sl']))):
                v = np.where(tt <= tg[-1], np.interp(tt, tg, vals), vals[-1] + sl * (tt - tg[-1]))
                v = np.where(tt < tg[0], 0.0, v)
                nd[:, j] += np.where(on, v, 0.0)
    return g if any(w['kind'] == 'gyro_gen' for w in wins) else nd


# ── figures ──────────────────────────────────────────────────────────────────
SIG_CASES = [  # (title, sensor, terms, theta (SI: rad, rad/s, m, ...))
    ('gyro bias b = 0.01 rad/s', 'gyro', ('b',), [0.01]),
    ('gyro drift d = 0.002 rad/s$^2$', 'gyro', ('d',), [0.002]),
    ('gyro scale c = 0.05', 'gyro', ('c',), [0.05]),
    ('NDT heading step a = 1$^\\circ$', 'ndt_yaw', ('a',), [math.radians(1.0)]),
    ('NDT heading drift d = 0.2$^\\circ$/s', 'ndt_yaw', ('d',), [math.radians(0.2)]),
    ('NDT lateral step a = 0.3 m', 'ndt_lat', ('a',), [0.3]),
    ('NDT lateral drift d = 0.05 m/s', 'ndt_lat', ('d',), [0.05]),
    ('steering offset b = 0.3$^\\circ$', 'steer', ('b',), [math.radians(0.3)]),
    ('steering gain c = 0.05', 'steer', ('c',), [0.05]),
]


def fig_signatures(a):
    """Error models alone, on a recorded fault-free drive through a turn (goal_007)."""
    key = key_of('nominal__goal_007__')
    ch = XS.channels(P.load_cache(key))
    t, v = ch['t'], ch['s']['v']
    wk = np.abs(F._wkin(ch))
    # a 20 s window whose last 15 s contain the drive's sharpest sustained turn, car moving
    ok = (v > 2.0) & (t > t[0] + 30) & (t < t[-1] - 30)
    i = int(np.argmax(np.where(ok, np.convolve(wk, np.ones(30) / 30, 'same'), -1)))
    tau = t[i] - 8.0
    ws, te = tau - 2.0, tau + 15.0
    m = (t >= ws) & (t <= te)
    tt = t[m] - tau
    sv = sigv()
    fig, axs = plt.subplots(3, 3, figsize=(7.2, 5.6), sharex=True)
    for ax, (title, sensor, terms, th) in zip(axs.flat, SIG_CASES):
        Xc = np.column_stack(X.cols(ch, m, sensor, terms, tau, ws, te))
        y = Xc @ np.array(th)
        n = int(m.sum())
        for i_, c in enumerate('CKY'):
            ax.plot(tt, y[i_ * n:(i_ + 1) * n] / sv[i_], color=COL[c], lw=1.2, label=c)
        ax.axvline(0, color='k', lw=0.6, ls=':')
        ax.axhspan(-1, 1, color='0.9', zorder=0)
        ax.set_title(title)
    for ax in axs[-1]:
        ax.set_xlabel('time since the error starts (s)')
    for ax in axs[:, 0]:
        ax.set_ylabel('channel effect (fault-free $\\sigma$)')
    axs[0, 0].legend(loc='upper left', frameon=False)
    fig.suptitle('Signatures: each sensor error in the witness channels C (heading), K (steering yaw), '
                 'Y (lateral)\nerror models only, on a recorded fault-free drive through a turn; grey = $\\pm 1\\sigma$ '
                 'fault-free (a gyro error enters C and K with the same degrees; K is about 5x noisier)', fontsize=8.5)
    fig.tight_layout()
    save(fig, a.out, 'signatures')


def fig_fit(a):
    trials = [key_of(p) for p in (a.trials.split(',') if a.trials else FIT_TRIALS)]
    n = len(trials)
    fig, axs = plt.subplots(n, 1, figsize=(6.5, 1.9 * n), squeeze=False)
    for ax, key in zip(axs[:, 0], trials):
        tr = trace(key)
        if 'fits' not in tr or tr.get('side') in (None, 'none', 'steer'):
            ax.set_title(f'{key}: no fitted error (side {tr.get("side")})')
            continue
        on, te = tr['onset'], tr['te']
        tt = np.arange(on - 3, min(on + 30, tr['z']['gt'][-1, 0] - 1), 0.05)
        f = tr['fits'][tr['sel']['best']]
        w = F.model_window(tr['ch'], f, tr['ws'], te, tr['t_h'] + 1)
        est = win_error(tr['ch'], [w], tt)
        tru = true_error(tr, tt)
        if tr['side'] == 'gyro':
            ax.plot(tt - on, np.degrees(tru), color='0.4', lw=1.0, label='true')
            ax.plot((tt - on)[tt <= te], np.degrees(est[tt <= te]), color='C3', lw=1.4, label='fitted')
            ax.plot((tt - on)[tt >= te], np.degrees(est[tt >= te]), color='C3', lw=1.2, ls='--', label='extrapolated')
            ax.set_ylabel('gyro error (deg/s)')
        else:
            ax2 = ax.twinx()
            for j, (axx, lab, sc, cc) in enumerate(((ax, 'NDT heading error (deg)', 180 / math.pi, 'C0'),
                                                    (ax2, 'NDT lateral error (m)', 1.0, 'C2'))):
                axx.plot(tt - on, sc * tru[:, j], color=cc, lw=0.9, alpha=0.5)
                axx.plot((tt - on)[tt <= te], sc * est[tt <= te, j], color=cc, lw=1.5)
                axx.plot((tt - on)[tt >= te], sc * est[tt >= te, j], color=cc, lw=1.2, ls='--')
                axx.set_ylabel(lab, color=cc)
            ax2.spines['right'].set_visible(True)
        ax.axvline(0, color='k', lw=0.6, ls=':')
        ax.axvline(te - on, color='C1', lw=0.8, ls='-.')
        ax.set_title(f"{key.split('__')[0]} {key.split('__')[1]}: best model {tr['sel']['best']}, decided "
                     f"{te - on:.1f} s after onset (faint/grey = true, solid = fitted, dashed = extrapolated)")
        if tr['side'] == 'gyro':
            ax.legend(loc='best', frameon=False)
    axs[-1, 0].set_xlabel('time since fault onset (s)')
    fig.tight_layout()
    save(fig, a.out, 'fit_vs_true')


def fig_futures(a):
    for key in [key_of(p) for p in (a.trials.split(',') if a.trials else DECISION_TRIALS)]:
        tr = trace(key)
        if 'hyps' not in tr:
            continue
        on, te, ch = tr['onset'], tr['te'], tr['ch']
        tt = np.arange(on - 2, te + 20, 0.05)
        fig, axs = plt.subplots(1, 2 if tr['side'] == 'ndt' else 1, figsize=(7.0, 2.8), squeeze=False)
        best = tr['sel']['best']
        for nm, wins in sorted(tr['hyps'].items()):
            e = win_error(ch, wins, tt)
            fut = nm.startswith('fut:')
            sty = dict(lw=1.3, ls='--' if fut else '-', alpha=0.9 if fut or nm == best else 0.6,
                       color={'fut:hold': 'C0', 'fut:trend': 'C1', 'fut:up': 'C3', 'fut:down': 'C2'}.get(nm, 'k' if nm == best else '0.55'))
            lab = nm.replace('fut:', 'future: ') + (' (best)' if nm == best else '')
            if tr['side'] == 'gyro':
                axs[0, 0].plot(tt - on, np.degrees(e), label=lab, **sty)
            else:
                axs[0, 0].plot(tt - on, np.degrees(e[:, 0]), label=lab, **sty)
                axs[0, 1].plot(tt - on, e[:, 1], **sty)
        axs[0, 0].set_ylabel('gyro error (deg/s)' if tr['side'] == 'gyro' else 'NDT heading error (deg)')
        if tr['side'] == 'ndt':
            axs[0, 1].set_ylabel('NDT lateral error (m)')
        for ax in axs[0]:
            ax.axvline(te - on, color='C1', lw=0.8, ls='-.')
            ax.axvline(0, color='k', lw=0.6, ls=':')
            ax.set_xlabel('time since fault onset (s)')
        axs[0, 0].legend(frameon=False, fontsize=6.5)
        fig.suptitle(f"{key.split('__')[0]} {key.split('__')[1]}: hypotheses at the decision ({te - on:.1f} s); "
                     'solid = plausible models, dashed = futures of the best model' +
                     ('\n(gyro futures are rates: hold = the heading error stops growing, trend = keeps the last '
                      'second\'s rate, up / down = the largest recent rate either way)' if tr['side'] == 'gyro' else ''),
                     fontsize=8.5)
        fig.tight_layout()
        save(fig, a.out, f"futures_{key.split('__')[0]}")


def fig_twin(a):
    for key in [key_of(p) for p in (a.trials.split(',') if a.trials else DECISION_TRIALS)]:
        tr = trace(key)
        if 'hyps' not in tr:
            continue
        goal = key.split('__')[1]
        route, sdf = P._route(goal), P._sdf()
        z, on, det, th = tr['z'], tr['onset'], tr['det'], tr['t_h']
        prof = F.live_prof(key, z, tr['te']) if F.LIVE_INFO else z['gt']
        p_on = det if F.LIVE_INFO else on
        acts = ('monitor', 'correct', 'stop')
        fig, axs = plt.subplots(2, 3, figsize=(7.4, 4.0), sharex=True, sharey='row')
        for j, act in enumerate(acts):
            for nm, w in sorted(tr['hyps'].items()):
                wins = F.plan_windows(w, tr['side'], tr['t_hold'], act, tr['t_r'], w if act == 'correct' else None,
                                      track=act == 'correct')
                pr = V.stop_profile(prof, tr['t_r'], 'gate') if act == 'stop' else prof
                L = P.simulate(route, sdf, pr, max(prof[0, 0] + 1, p_on - 15.0), th, F._with_flag(wins), seed=0)
                k = L['t'] >= on - 2
                cons = (np.abs(L['tlat'][k]) > P.LANE_EXIT_M).any() or (L['margin'][k] < 0).any()
                c = 'C3' if cons else '0.35'
                axs[0, j].plot(L['t'][k] - on, L['tlat'][k], color=c, lw=0.9, alpha=0.8)
                axs[1, j].plot(L['t'][k] - on, L['margin'][k], color=c, lw=0.9, alpha=0.8)
            axs[0, j].set_title(act)
            for r_ in (0, 1):
                axs[r_, j].axvline(tr['t_r'] - on, color='C1', lw=0.8, ls='-.')
            axs[0, j].axhline(P.LANE_EXIT_M, color='C3', lw=0.6, ls=':')
            axs[0, j].axhline(-P.LANE_EXIT_M, color='C3', lw=0.6, ls=':')
            axs[1, j].axhline(0, color='C3', lw=0.6, ls=':')
            axs[1, j].set_xlabel('time since fault onset (s)')
        axs[0, 0].set_ylabel('lateral offset from path (m)')
        axs[1, 0].set_ylabel('margin to road edge (m)')
        fig.suptitle(f"{key.split('__')[0]} {key.split('__')[1]}: twin predictions for every hypothesis "
                     f"({len(tr['hyps'])}) under each action; red = consequential (lane exit beyond "
                     f"{P.LANE_EXIT_M} m or road edge crossed)", fontsize=8.5)
        fig.tight_layout()
        save(fig, a.out, f"twin_{key.split('__')[0]}")


def fig_timeline(a):
    for key in [key_of(p) for p in (a.trials.split(',') if a.trials else DECISION_TRIALS)]:
        tr = trace(key)
        if tr.get('det') is None:
            continue
        ch, on = tr['ch'], tr['onset']
        t = ch['t']
        m = (t >= on - 3) & (t <= on + 10)
        sv = sigv()
        fig, ax = plt.subplots(figsize=(6.5, 2.6))
        base = {c: np.interp(on - 3, t, ch[c]) for c in 'CKY'}
        for i_, c in enumerate('CKY'):
            ax.plot(t[m] - on, (ch[c][m] - base[c]) / sv[i_], color=COL[c], lw=1.1, label=c)
        marks = [('onset', on, 'k'), ('alarm', tr['det'], 'C3')]
        if tr.get('side_t') is not None:
            marks.append(('side + hold-out', tr['side_t'] + F.ACT_S, 'C4'))
        if tr.get('te') is not None:
            marks.append(('settled', tr['te'], 'C1'))
            marks.append(('action', tr['te'] + F.ACT_S, 'C2'))
        for i_, (lab, tm, c) in enumerate(marks):
            ax.axvline(tm - on, color=c, lw=0.9, ls='--', label=f'{lab} ({tm - on:+.2f} s)')
        ax.axhspan(-1, 1, color='0.92', zorder=0)
        ax.set_xlabel('time since fault onset (s)')
        ax.set_ylabel('channel (fault-free $\\sigma$)')
        ax.legend(loc='center left', bbox_to_anchor=(1.01, 0.5), frameon=False)
        ax.set_title(f"{key.split('__')[0]} {key.split('__')[1]}: alarm {tr['det'] - on:+.2f} s ({tr['chan']}), "
                     f"side {tr.get('side')}, best {(tr.get('sel') or {}).get('best')}")
        fig.tight_layout()
        save(fig, a.out, f"timeline_{key.split('__')[0]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('figure', choices=('signatures', 'fit', 'futures', 'twin', 'timeline', 'all'))
    ap.add_argument('--trials', default=None, help='comma-separated cache-key prefixes')
    ap.add_argument('--plant', default='identified_planned')
    ap.add_argument('--hold-correct', action='store_true')
    ap.add_argument('--live-info', action='store_true')
    ap.add_argument('--out', default=OUT)
    a = ap.parse_args()
    TW.use_plant(a.plant)
    TW.set_fast(True)
    F.HOLD_NDT = 'correct' if a.hold_correct else 'drop'
    F.LIVE_INFO = a.live_info
    figs = {'signatures': fig_signatures, 'fit': fig_fit, 'futures': fig_futures, 'twin': fig_twin,
            'timeline': fig_timeline}
    for name, fn in figs.items():
        if a.figure in (name, 'all'):
            fn(a)


if __name__ == '__main__':
    main()
