#!/usr/bin/env python3
"""Every paper / slide figure, from one registry, in one style (experiments/lib/figstyle.py).

  python3 experiments/scripts/figures.py list
  python3 experiments/scripts/figures.py make all                  # paper size (PDF + PNG)
  python3 experiments/scripts/figures.py make peak_dev delays --mode slide
  python3 experiments/scripts/figures.py make all --mode both

Output: experiments/analysis/figures/<mode>/<name>.png/.pdf, provenance in
experiments/analysis/figures/manifest.json (inputs, git commit, time). Results figures read
experiments/analysis/paper_results/table.json: run paper_results.py / paper_table.py first
(`make` warns when the table is older than the trial data). The v3 method figures are made by
plot_v3.py and registered here as `v3`.

Add a figure: write a function `def fig_<name>(T)` (T = the loaded table) that builds it with
S.figure(...) and returns S.save(...), and decorate it with @figure('<name>', '<what it shows>').
"""
import argparse
import glob
import json
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
import figstyle as S  # noqa: E402

TABLE = os.path.join(REPO, 'experiments', 'analysis', 'paper_results', 'table.json')

# display names, in the order faults appear in every figure (IMU then LiDAR, mild to severe)
FAULTS = [
    ('imu_bias_003', 'Gyro bias 0.03 rad/s'),
    ('imu_bias_008', 'Gyro bias 0.08 rad/s'),
    ('imu_scale', 'Gyro scale x1.8'),
    ('imu_stuck', 'Gyro stuck'),
    ('lidar_extr_yaw_all_20', 'LiDAR yaw 2 deg (all)'),
    ('lidar_extr_yaw_all_50', 'LiDAR yaw 5 deg (all)'),
    ('lidar_extr_yaw_top_50', 'LiDAR yaw 5 deg (top)'),
    ('lidar_extr_dy_all_10', 'LiDAR shift 1 m (all)'),
    ('lidar_range_all_08', 'LiDAR range 8 m (all)'),
    ('lidar_dropout_all_20', 'LiDAR dropout 20 s (all)'),
]
LABEL = dict(FAULTS)
REGISTRY = {}


def figure(name, desc):
    def deco(fn):
        REGISTRY[name] = (fn, desc)
        return fn
    return deco


def load_table():
    if not os.path.exists(TABLE):
        sys.exit(f'{TABLE} missing: run paper_results.py and paper_table.py first')
    newest = max((os.path.getmtime(p) for p in glob.glob(os.path.join(REPO, 'experiments', 'data', 'live_*',
                                                                        'goal_*', 't*', 'result.json'))), default=0)
    if newest > os.path.getmtime(TABLE):
        print('WARNING: trial data newer than table.json; re-run paper_table.py', file=sys.stderr)
    t = json.load(open(TABLE))
    rows = {r['control']: r for r in t['table'] if r['campaign'] != 'live_nominal'}
    return [(k, LABEL[k], rows[k]) for k, _ in FAULTS if k in rows and rows[k]['live_n']]


def _legend_harm(ax, loc='lower right'):
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker='o', ls='', color=S.C['stock'], label='stock Autoware'),
         Line2D([], [], marker='o', ls='', color=S.C['live'], label='with supervisor'),
         Line2D([], [], marker='o', ls='', mfc='none', mec=S.C['muted'], label='not harmful'),
         Line2D([], [], marker='X', ls='', color=S.C['muted'], label='harmful (left margin / lane)')]
    ax.legend(handles=h, loc='upper center', bbox_to_anchor=(0.5, -0.16), ncol=4)


@figure('peak_dev', 'Peak lateral deviation per trial, stock vs supervisor, per fault (harmful trials marked)')
def fig_peak_dev(T):
    fig, ax = S.figure('double_tall')
    for i, (k, lab, r) in enumerate(T):
        y = len(T) - 1 - i
        for arm, trials, dy in (('stock', r['stock_trials'], 0.16), ('live', r['live_trials'], -0.16)):
            for j, tr in enumerate(trials):
                if tr.get('peak') is None:
                    continue
                jit = (j - (len(trials) - 1) / 2) * 0.03
                harm = bool(tr.get('harmful'))
                ax.plot(tr['peak'], y + dy + jit, marker='X' if harm else 'o', ls='',
                        mfc=S.C[arm] if harm else 'none', mec=S.C[arm], mew=1.2)
    ax.set_yticks(range(len(T)))
    ax.set_yticklabels([lab for _, lab, _ in T][::-1])
    ax.set_xscale('log')
    ax.set_xlabel('peak lateral deviation from the lane centre within 60 s of onset (m, log)')
    ax.set_title('Peak deviation per trial: stock Autoware vs with the supervisor')
    ax.grid(axis='y', visible=False)
    _legend_harm(ax)
    ax.set_xlabel(ax.get_xlabel(), labelpad=2)
    return S.save(fig, 'peak_dev', inputs=[TABLE], note='table.json stock_trials / live_trials peak, harmful')


@figure('harm_rate', 'Share of trials harmful within 60 s of onset, stock vs supervisor, per fault')
def fig_harm_rate(T):
    fig, ax = S.figure('double')
    for i, (k, lab, r) in enumerate(T):
        y = len(T) - 1 - i
        st = [t for t in r['stock_trials'] if t.get('harmful') is not None]
        lv = [t for t in r['live_trials'] if t.get('harmful') is not None]
        if not st or not lv:
            continue
        fs, fl = np.mean([t['harmful'] for t in st]), np.mean([t['harmful'] for t in lv])
        ax.plot([fs, fl], [y, y], color=S.C['grid'], lw=3, zorder=1)
        ax.plot(fs, y, 'o', color=S.C['stock'], zorder=2)
        ax.plot(fl, y, 'o', color=S.C['live'], zorder=3)
        ax.text(1.04, y, f'{sum(t["harmful"] for t in st)}/{len(st)} -> {sum(t["harmful"] for t in lv)}/{len(lv)}',
                va='center', fontsize='small', color=S.C['muted'], transform=ax.get_yaxis_transform())
    ax.set_yticks(range(len(T)))
    ax.set_yticklabels([lab for _, lab, _ in T][::-1])
    ax.set_xlim(-0.03, 1.03)
    ax.set_xlabel('share of trials harmful (road-edge departure or lane exit, onset + 60 s)')
    ax.set_title('Harmful trials: stock Autoware (orange) vs with the supervisor (blue)')
    ax.grid(axis='y', visible=False)
    return S.save(fig, 'harm_rate', inputs=[TABLE], note='stock n differs per fault (1-7 trials)')


@figure('twin_confusion', "Twin's harm prediction on stock recordings vs the recorded outcome")
def fig_twin_confusion(T):
    from matplotlib.colors import LinearSegmentedColormap
    cm = np.zeros((2, 2), int)
    for _, _, r in T:
        t = r['twin_on_stock']
        cm += np.array([[t['TP'], t['FN']], [t['FP'], t['TN']]])
    fig, ax = S.figure('single')
    cmap = LinearSegmentedColormap.from_list('twin', ['#ffffff', S.C['twin']])
    ax.imshow(cm, cmap=cmap, vmin=0, vmax=cm.max())
    for i in range(2):
        for j in range(2):
            ax.text(j, i, str(cm[i, j]), ha='center', va='center', color=S.C['ink'], fontsize='x-large')
    ax.set_xticks([0, 1], ['harmful', 'harmless'])
    ax.set_xlabel('twin prediction')
    ax.set_yticks([0, 1], ['harmful', 'harmless'])
    ax.set_ylabel('recorded outcome (stock)')
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)
    n = cm.sum()
    ax.set_title(f'Twin vs recorded outcome, {n} stock trials')
    return S.save(fig, 'twin_confusion', inputs=[TABLE],
                  note='prediction = any hypothesis consequential under monitor (0.08 m guard)')


@figure('delays', 'Detection delay after onset and release delay after the fault ends, per fault')
def fig_delays(T):
    fig, axs = S.figure('double_tall', 1, 2, sharey=True)
    for ax, key, title in ((axs[0], 'delays', 'detection: alarm after onset (s)'),
                           (axs[1], 'release', 'release after the fault ended (s)')):
        for i, (k, lab, r) in enumerate(T):
            y = len(T) - 1 - i
            v = [x for t in r['live_trials'] for x in t[key]]
            if v:
                jit = np.linspace(-0.18, 0.18, len(v)) if len(v) > 1 else [0]
                ax.plot(v, y + np.asarray(jit), 'o', mfc='none', mec=S.C['live'], mew=1)
                ax.plot(np.median(v), y, '|', color=S.C['ink'], ms=12, mew=2)
        ax.set_xscale('symlog', linthresh=1.0)
        ax.set_xlabel(title)
        ax.grid(axis='y', visible=False)
    axs[0].set_yticks(range(len(T)))
    axs[0].set_yticklabels([lab for _, lab, _ in T][::-1])
    axs[0].set_title('Detection and release timing (every fault episode; bar = median)')
    return S.save(fig, 'delays', inputs=[TABLE], note='IMU faults cycle 15 s on / 10 s off: several episodes per trial')


# ── story figures (deck 2026-12-11): fault impact on stock Autoware, and the witness residuals ─
STORY_CACHE = os.path.join(S.OUT, '_cache', 'stock_series.json')
STOCK_EVAL = [os.path.join(REPO, 'experiments', 'analysis', 'framework_eval', f)
              for f in ('v3_eval_idp_live_hc_gr8.json', 'v3_eval_heldout_idp_live_hc_gr8.json')]
IMPACT = ['imu_bias_008', 'imu_scale', 'imu_stuck', 'lidar_extr_yaw_all_50', 'lidar_extr_dy_all_10',
          'lidar_extr_yaw_all_20']


def _stock_rows():
    rows = {}
    for f in STOCK_EVAL:
        for r in json.load(open(f))['rows']:
            if r.get('onset_t') is not None:
                rows[r['trial']] = r
    return rows


def _one_series(args):
    key, onset = args
    sys.path.insert(0, HERE)
    import predict_imu_sweep as P
    z = P.load_cache(key)
    goal = key.split('__')[1]
    t, psi, lat, tlat, mg = P.recorded_series(z, P._route(goal), P._sdf())
    w = (t >= onset - 5) & (t <= onset + 60)
    mon = P.recorded_monitors(z, onset, onset + 60)
    return key, dict(t=np.round(t[w] - onset, 2).tolist(), margin=np.round(mg[w], 3).tolist(),
                     tlat=np.round(tlat[w], 3).tolist(), psi=np.round(np.degrees(psi[w]), 3).tolist(),
                     monitors=mon)


def stock_series(campaigns=None):
    """Recorded margin to the road edge / offset from the path for the stock (no response) trials
    of each fault, -5..+60 s around onset. Cached (route projection is slow)."""
    cache = json.load(open(STORY_CACHE)) if os.path.exists(STORY_CACHE) else {}
    rows = _stock_rows()
    want = [(k, r['onset_t']) for k, r in rows.items()
            if k.split('__')[0] in (campaigns or [c for c, _ in FAULTS]) and k not in cache]
    if want:
        from multiprocessing import Pool
        with Pool(5) as pool:
            for k, v in pool.imap_unordered(_one_series, want):
                cache[k] = v
        os.makedirs(os.path.dirname(STORY_CACHE), exist_ok=True)
        json.dump(cache, open(STORY_CACHE, 'w'))
    return {k: dict(cache[k], row=rows[k]) for k in cache if k in rows}


def _harm_t(r):
    a = r['row'].get('autoware_horizon') or {}
    if not a.get('consequential'):
        return None
    xs = [x for x in (a.get('departure_s'), a.get('lane_exit_s')) if x is not None]
    return min(xs) if xs else None


def _conformal():
    """v3.1 alarm thresholds (conformal_floors.py) for every story figure; returns its config."""
    sys.path.insert(0, HERE)
    import conformal_floors as CF
    return CF.apply()


def _status(k):
    sys.path.insert(0, HERE)
    import framework_offline_eval as E
    d = E.trial_dir(k)
    return json.load(open(os.path.join(d, 'result.json'))).get('status') if d else None


def _stuck_t(k, d, h):
    """Time after onset at which a trial that ended 'stuck' stopped for good (speed < 0.3 m/s to the end)."""
    if h is None or _status(k) != 'stuck':
        return None
    import predict_imu_sweep as P
    gt = P.load_cache(k)['gt']
    on = d['row']['onset_t']
    mv = np.flatnonzero((gt[:, 0] > on + h) & (np.abs(gt[:, 4]) > 0.3))
    return float(gt[mv[-1], 0] - on) if len(mv) else h


AV = 'AV stack alone (Autoware, no supervisor)'


@figure('fault_impact', 'AV stack alone under each fault: offset from the path after onset, every trial, harm and stuck marked')
def fig_fault_impact(T):
    D = stock_series(IMPACT)
    fig, axs = S.figure('double_tall', 2, 3, sharey=True)
    big = S.mode() == 'slide'
    for ax, camp in zip(axs.flat, IMPACT):
        tr = sorted(k for k in D if k.split('__')[0] == camp)
        nh = 0
        for k in tr:
            d = D[k]
            t, m = np.array(d['t']), np.abs(np.array(d['tlat']))
            h = _harm_t(d)
            st = _stuck_t(k, d, h)
            end = 30 if h is None else min(30, st if st is not None else h + 3)
            sel = t <= end
            ax.plot(t[sel], np.minimum(m[sel], 2.9), color=S.C['stock'], lw=1.6 if big else 1.0, alpha=0.85)
            if h is not None:
                nh += 1
                ax.plot(h, min(np.interp(h, t, m), 2.8), marker='X', color=S.C['harm'], ms=9 if big else 5, ls='', zorder=5)
            if st is not None and st <= 30:
                ax.plot(st, min(np.interp(st, t, m), 2.8), marker='s', color=S.C['ink'], ms=7 if big else 4, ls='', zorder=5)
        ax.axvline(0, **{k: v for k, v in S.EVENT['onset'].items() if k != 'label'})
        ax.set_title(f'{LABEL[camp]}\nharmful {nh}/{len(tr)}')
        ax.set_xlim(-3, 30)
        ax.set_ylim(0, 3.0)
    for ax in axs[1]:
        ax.set_xlabel('time from fault onset (s)')
    for ax in axs[:, 0]:
        ax.set_ylabel('offset from path (m)')
    from matplotlib.lines import Line2D
    fig.legend(handles=[Line2D([], [], color=S.C['stock'], label='one trial, ' + AV),
                        Line2D([], [], marker='X', ls='', color=S.C['harm'], label='harm: leaves its lane or the road'),
                        Line2D([], [], marker='s', ls='', color=S.C['ink'], label='stuck: stops off its path for good')],
               loc='lower center', ncol=3, bbox_to_anchor=(0.5, -0.04))
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    return S.save(fig, 'fault_impact', inputs=STOCK_EVAL,
                  note='control arms; |offset from planned path| clipped at 2.9 m; harm = lane exit (>1.5 m) or road-edge departure '
                       'within 60 s; stuck = result status stuck, time the car stopped for good')


HARM_CAMPS = ['imu_bias_008', 'imu_scale', 'imu_stuck', 'lidar_extr_yaw_all_50', 'lidar_extr_yaw_top_50',
              'lidar_extr_dy_all_10']


@figure('time_to_harm', 'When harm comes, per fault and route, AV stack alone (no supervisor results)')
def fig_time_to_harm(T):
    D = stock_series()
    fig, ax = S.figure('double')
    big = S.mode() == 'slide'
    if big:
        fig.set_size_inches(9.0, 5.2)
    mk = {'goal_007': ('o', 'route A'), 'goal_012': ('^', 'route B')}
    for i, camp in enumerate(HARM_CAMPS):
        y = len(HARM_CAMPS) - 1 - i
        tr = sorted(k for k in D if k.split('__')[0] == camp)
        for g, (m, lab) in mk.items():
            hs = [_harm_t(D[k]) for k in tr if k.split('__')[1] == g and _harm_t(D[k]) is not None]
            off = 0.13 if g == 'goal_007' else -0.13
            ax.scatter(hs, [y + off] * len(hs), marker=m, s=80 if big else 24, color=S.C['harm'] if g == 'goal_007' else 'none',
                       edgecolor=S.C['harm'], lw=1.5, zorder=4, label=lab if i == 0 else None)
        nh = sum(_harm_t(D[k]) is not None for k in tr)
        ax.text(46.5, y, f'{nh}/{len(tr)}', va='center', ha='right', color=S.C['muted'], fontsize=plt_small())
    ax.text(46.5, len(HARM_CAMPS) - 0.35, 'harmful', va='bottom', ha='right', color=S.C['muted'], fontsize=plt_small())
    ax.axhline(2.5, color=S.C['grid'], lw=1.0)
    ax.set_yticks(range(len(HARM_CAMPS)))
    ax.set_yticklabels([LABEL[c] for c in HARM_CAMPS][::-1])
    ax.set_xlabel('time from fault onset to harm (s)')
    ax.set_xlim(0, 47)
    ax.set_ylim(-0.6, len(HARM_CAMPS) - 0.2)
    ax.legend(loc='upper center', bbox_to_anchor=(0.45, -0.18), ncol=2)
    return S.save(fig, 'time_to_harm', inputs=STOCK_EVAL, note='control arms (AV stack alone); harm within 60 s; route A = goal_007, B = goal_012')


@figure('detect_vs_harm', 'Alarm time vs harm time on the same recordings (AV stack alone): time left to act')
def fig_detect_vs_harm(T):
    _conformal()
    D = stock_series()
    det = json.load(open(os.path.join(REPO, 'experiments', 'analysis', 'conformal_floors', 'detect.json')))
    fig, ax = S.figure('double')
    big = S.mode() == 'slide'
    if big:
        fig.set_size_inches(9.0, 5.2)
    y = 0
    ticks = []
    for camp in HARM_CAMPS[::-1]:
        tr = sorted(k for k in D if k.split('__')[0] == camp and _harm_t(D[k]) is not None and k in det)
        ys = np.linspace(y - 0.3, y + 0.3, max(len(tr), 2))[:len(tr)] if len(tr) > 1 else [y]
        for yy, k in zip(ys, tr):
            a = det[k]['conformal']['detect_s']
            h = _harm_t(D[k])
            a = max(a, 0.01)
            ax.plot([a, h], [yy, yy], color=S.C['band'], lw=3 if big else 2, solid_capstyle='butt', zorder=2)
            ax.plot(a, yy, 'o', color=S.C['live'], ms=7 if big else 4, zorder=3)
            ax.plot(h, yy, 'X', color=S.C['harm'], ms=9 if big else 5, zorder=3)
        ticks.append((y, LABEL[camp]))
        y += 1
    ax.set_xscale('log')
    ax.set_xlim(0.008, 60)
    ax.set_xticks([0.01, 0.1, 1, 10, 60])
    ax.set_xticklabels(['0.01', '0.1', '1', '10', '60'])
    ax.set_yticks([t for t, _ in ticks])
    ax.set_yticklabels([l for _, l in ticks])
    ax.set_xlabel('time from fault onset (s, log scale)')
    from matplotlib.lines import Line2D
    ax.legend(handles=[Line2D([], [], marker='o', ls='', color=S.C['live'], label='alarm (residual leaves its band)'),
                       Line2D([], [], marker='X', ls='', color=S.C['harm'], label='harm, ' + AV),
                       Line2D([], [], color=S.C['band'], lw=3, label='time left to act')],
              loc='upper center', bbox_to_anchor=(0.45, -0.18), ncol=3)
    return S.save(fig, 'detect_vs_harm', inputs=STOCK_EVAL, note='alarm = v3.1 conformal detect on the same control-arm recording')


def plt_small():
    return S.FONTS[S.mode()]['small']


WITNESS = [('imu_scale', 'Gyro scale ×1.8'), ('lidar_extr_yaw_all_50', 'LiDAR yaw 5°')]


def _witness_trial(camp):
    rows = _stock_rows()
    ks = sorted(k for k in rows if k.split('__')[0] == camp and rows[k].get('detect_s') is not None)
    pick = {'imu_scale': 'goal_007__t1', 'lidar_extr_yaw_all_50': 'goal_007__t1'}.get(camp, '')
    return next((k for k in ks if pick in k), ks[0]), rows


def _thr():
    sys.path.insert(0, HERE)
    import framework_offline_eval as E
    import explain_v3s as XS
    c = _conformal()
    return {'C': E.floors()['R1_deg'], 'K': XS.B.floor_k(), 'Y': E.floors()['L1_m']}, c


@figure('witness', 'Heading change from NDT, gyro and steering and the three residuals around a fault (gyro, LiDAR)')
def fig_witness(T):
    sys.path.insert(0, HERE)
    import predict_imu_sweep as P
    import explain_v3s as XS
    import framework_offline_eval as E
    X = XS.B
    thr, _ = _thr()
    out = []
    for camp, title in WITNESS:
        key, rows = _witness_trial(camp)
        r = rows[key]
        on = r['onset_t']
        z = P.load_cache(key)
        ch = XS.channels(z)
        det, _, _ = XS.detect(ch, on, on + 60)
        det = det - on
        a = r.get('autoware_horizon') or {}
        harm = min([x for x in (a.get('departure_s'), a.get('lane_exit_s')) if x is not None], default=None) \
            if a.get('consequential') else None
        hi = max(6.0, (harm or 0) + 1.5)
        t = ch['t'] - on
        w = (t >= -3) & (t <= hi)
        s = ch['s']
        n = z['ndt']
        i0 = np.flatnonzero(w)[0]
        g = E.gyro_of(z)
        cg = np.r_[0.0, np.cumsum(np.diff(g[:, 0]) * g[1:, 1])]
        G = np.interp(ch['t'], g[:, 0], cg)
        psi = np.interp(ch['t'], n[:, 0], np.unwrap(n[:, 3]))
        hdr = [(r'$\psi_{\mathrm{NDT}}$  LiDAR matched to the map', np.degrees(psi - psi[i0])),
               (r'$G=\int\omega_g\,dt$  gyro', np.degrees(G - G[i0])),
               (r'$W_k=\int v\tan\delta/L\,dt$  steering + car model', np.degrees(ch['Wk'] - ch['Wk'][i0]))]
        res = [(r'$C_1$', r'1 s change of $C=\psi_{\mathrm{NDT}}-G$ (deg)', s['R1'], thr['C']),
               (r'$K_1$', r'1 s change of $K=W_k-G$ (deg)', X.k1(ch), thr['K']),
               (r'$Y_1$', r'1 s change of $Y$, NDT sideways motion (m)', s['L1'], thr['Y'])]
        fig, axs = S.figure('double_tall', 4, 1, sharex=True)
        if S.mode() == 'slide':
            fig.set_size_inches(9.0, 6.6)
        cols = [S.C['ink'], S.C['stock'], S.C['twin']]
        for (lab, y), c, ls in zip(hdr, cols, ('-', '--', ':')):
            axs[0].plot(t[w], y[w], color=c, ls=ls, label=lab)
        axs[0].set_ylabel('heading change\nsince $t_0$ (deg)')
        axs[0].legend(loc='lower left', bbox_to_anchor=(0, 1.0), ncol=2, borderaxespad=0.2)
        axs[0].set_title(title + ' (AV stack alone)', pad=56 if S.mode() == 'slide' else 34)
        for ax, (sym, lab, y, th) in zip(axs[1:], res):
            ax.axhspan(-th, th, color=S.C['band'], lw=0, zorder=0)
            ax.plot(t[w], y[w], color=S.C['live'])
            ax.set_ylabel(sym, rotation=0, ha='right', va='center')
            ax.text(-2.9, -th * 1.1, lab, va='top', fontsize=plt_small(), color=S.C['muted'])
            lim = max(3 * th, np.nanmax(np.abs(y[w])) * 1.1)
            ax.set_ylim(-lim, lim)
        for ax in axs:
            S.events(ax, {'onset': 0.0, 'alarm': det}, labels=False)
            if harm is not None:
                ax.axvline(harm, color=S.C['harm'], lw=1.4)
        if harm is not None:
            axs[0].text(harm, axs[0].get_ylim()[1], ' harm', color=S.C['harm'], va='top', fontsize=plt_small())
        axs[-1].set_xlabel('time from fault onset (s)\ngrey band: conformal alarm band   black: onset   dashed: alarm   red: harm')
        fig.tight_layout()
        name = 'witness_' + ('gyro' if camp.startswith('imu') else 'lidar')
        out += S.save(fig, name, inputs=[key], note=f'{key}; alarm {det:.2f} s, harm {harm} s after onset (v3.1 thresholds)')
    return out


def _band_data():
    sys.path.insert(0, HERE)
    import predict_imu_sweep as P
    import explain_v3s as XS
    import conformal_floors as CF
    c = _conformal()
    sc = CF.scores_cached()
    Ca = np.vstack([v for v in sc['cal'].values() if len(v)])
    q = [c['R1_deg'], c['K1_deg'], c['L1_m']]
    ho = sorted(k for k in c['heldout_trials'] if k.startswith('live_nominal'))[0]
    ch = XS.channels(P.load_cache(ho))
    tr = [ch['s']['R1'], XS.B.k1(ch), ch['s']['L1']]
    return c, Ca, q, ho, ch, tr


BAND_NAMES = [(r'$C_1$', 'deg', 'NDT vs gyro'), (r'$K_1$', 'deg', 'steering vs gyro'), (r'$Y_1$', 'm', 'NDT sideways')]


@figure('conformal_band', 'A held-out fault-free drive inside the conformal alarm bands')
def fig_conformal_band(T):
    c, Ca, q, ho, ch, tr = _band_data()
    t = ch['t'] - ch['t'][0]
    fig, axs = S.figure('double_tall', 3, 1, sharex=True)
    if S.mode() == 'slide':
        fig.set_size_inches(11.5, 4.6)
    m = (t > 5)
    for j, b in enumerate(axs):
        b.axhspan(-q[j], q[j], color=S.C['band'], lw=0)
        b.plot(t[m], tr[j][m], color=S.C['live'], lw=0.9)
        b.set_ylim(-1.6 * q[j], 1.6 * q[j])
        b.set_xlim(t[m][0], t[m][-1])
        b.set_ylabel(f"{BAND_NAMES[j][0]} ({BAND_NAMES[j][1]})", rotation=0, ha='right', va='center')
        b.text(0.995, 0.92, BAND_NAMES[j][2], transform=b.transAxes, ha='right', va='top', fontsize=plt_small(),
               color=S.C['muted'])
    axs[-1].set_xlabel('time (s)')
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    fig.legend(handles=[Patch(color=S.C['band'], label='alarm band (from fault-free driving)'),
                        Line2D([], [], color=S.C['live'], lw=1.5, label='1 s change of the residual, live drive never used for the band')],
               loc='lower center', ncol=2, frameon=False, fontsize=plt_small())
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    return S.save(fig, 'conformal_band', inputs=['experiments/configs/framework_eval_floors_conformal.json'],
                  note=f"alpha {c['alpha_per_s']} per s, Bonferroni over 3 residuals; held-out: {ho}")


@figure('conformal_hist', 'Calibration scores (per-second peak) with the conformal threshold, backup')
def fig_conformal_hist(T):
    c, Ca, q, ho, ch, tr = _band_data()
    fig, axs = S.figure('double', 1, 3)
    if S.mode() == 'slide':
        fig.set_size_inches(11.5, 3.8)
    for j, a in enumerate(axs):
        x = Ca[:, j]
        bins = np.linspace(0, max(x.max(), q[j]) * 1.05, 40)
        a.hist(x, bins=bins, color=S.C['muted'], alpha=0.6)
        a.axvline(q[j], color=S.C['harm'], lw=1.5)
        a.set_yscale('log')
        a.set_title(f"{BAND_NAMES[j][0]}  {BAND_NAMES[j][2]}", fontsize=plt_small() + 1)
        a.text(q[j], a.get_ylim()[1] * 0.4, f' {q[j]:.3g} {BAND_NAMES[j][1]}', color=S.C['harm'], fontsize=plt_small())
        a.set_xlabel(f'largest |change| in a second ({BAND_NAMES[j][1]})')
    axs[0].set_ylabel('seconds (log)')
    fig.tight_layout()
    return S.save(fig, 'conformal_hist', inputs=['experiments/configs/framework_eval_floors_conformal.json'],
                  note=f"{len(Ca)} fault-free seconds, {c['n_cal_trials']} drives; red: the threshold")


EXPLAIN = [('lidar_extr_yaw_all_50', 'LiDAR yaw 5°'), ('imu_scale', 'Gyro scale ×1.8')]


def _explain_track(key, on):
    """Re-run the explanation every 0.1 s from the alarm as the live supervisor does; per step the BIC of
    the best model on each sensor side relative to the overall best, the plausible set and the best fit."""
    sys.path.insert(0, HERE)
    import predict_imu_sweep as P
    import explain_v3s as XS
    import framework_eval_v2 as V
    X = XS.B
    _conformal()
    z = P.load_cache(key)
    ch = XS.channels(z)
    det, _, _ = XS.detect(ch, on, on + 60)
    side_t, side, (te_end, sel_end, fits_end) = X.explain(ch, det, z['gt'][-1, 0] - 1)
    ws = det - V.WIN_PRE_S
    rows = []
    te = det
    while te <= te_end + 1e-9:
        fits, N = X.fit_all(ch, ws, te, det)
        if fits is not None:
            sel = X.select(fits, N)
            best = sel['bic'][sel['best']]
            sides = {}
            for k, b in sel['bic'].items():
                sd = X.SIDE[fits[k]['sensor']]
                sides[sd] = min(sides.get(sd, np.inf), b - best)
            rows.append((te - on, sides, sel['best'], list(sel['plausible']), fits))
        te += V.STEP_S
    return dict(ch=ch, det=det - on, side_t=None if side_t is None else side_t - on, te=te_end - on, ws=ws, on=on,
                sel=sel_end, fits=fits_end, rows=rows, side=side)


MODEL_NAME = {'b': 'bias', 'c': 'scale', 'd': 'drift', 'a': 'step', 'spline': 'free curve'}
FAN_TRIAL = tuple(os.environ.get('FAN_TRIAL', 'imu_bias_008|goal_007__t1|Gyro bias 0.08 rad/s').split('|'))


def _model_label(name):
    sd, terms = name.split(':')
    if terms == 'spline':
        return f"{SIDE_NAME.get(sd, sd)}: free curve"
    return f"{SIDE_NAME.get(sd, sd).split(' ')[0]}: " + ' + '.join(MODEL_NAME.get(x, x) for x in terms.split('+'))


@figure('plausible_fan', 'Every 0.1 s after the alarm: each plausible model\'s C, the selected one highlighted (gyro bias 0.08)')
def fig_plausible_fan(T):
    sys.path.insert(0, HERE)
    import explain_v3s as XS
    X = XS.B
    rows = _stock_rows()
    camp, pick, title = FAN_TRIAL
    key = next(k for k in sorted(rows) if k.startswith(camp) and pick in k)
    on = rows[key]['onset_t']
    tr = _explain_track(key, on)
    ch, ws = tr['ch'], tr['ws']
    steps = tr['rows'][:9]
    names = sorted({n for r in steps for n in r[3]})
    cyc = [S.C[c] for c in ('stock', 'twin', 'harm', 'muted', 'live', 'fault')]
    pal = ['#e07b39', '#2a9d8f', '#8d6cab', '#c9a227', '#6c757d', '#d1495b', '#3d405b']
    col = {n: pal[i % len(pal)] for i, n in enumerate(names)}
    nc = 3
    nr = int(np.ceil(len(steps) / nc))
    fig, axs = S.figure('double_tall', nr, nc, sharex=True, sharey=True)
    if S.mode() == 'slide':
        fig.set_size_inches(12.0, 5.6)
    axs = np.atleast_2d(axs)
    t = ch['t']
    hi = steps[-1][0] + on + 4.0
    m = (t >= ws) & (t <= hi)
    pre = (t >= ws) & (t <= on)
    c0 = ch['C'][pre].mean()
    for ax, r in zip(axs.flat, steps):
        te = r[0] + on
        fits = r[4]
        known = m & (t <= te)
        ax.plot(t[known] - on, ch['C'][known] - c0, '.', color=S.C['ink'], ms=2.5, zorder=4)
        ax.plot(t[m & (t > te)] - on, ch['C'][m & (t > te)] - c0, '.', color=S.C['muted'], ms=2, alpha=0.35, zorder=1)
        tt = t[m]
        for n in r[3]:
            if n == r[2]:
                continue
            ef = X.effect(ch, fits[n], ws, te, tt)
            ax.plot(tt - on, ef[:, 0], color=col[n], lw=1.3, alpha=0.9, zorder=2)
        ef = X.effect(ch, fits[r[2]], ws, te, tt)
        ax.plot(tt - on, ef[:, 0], color=S.C['live'], lw=3, zorder=3)
        ax.axvline(0, color=S.C['ink'], lw=1)
        ax.axvline(te - on, color=S.C['live'], lw=1, ls='--')
        ax.set_title(f"t = {te - on:.1f} s:  {len(r[3])} plausible", fontsize=plt_small() + 1, loc='left')
    yy = ch['C'][m] - c0
    lo, up = np.nanmin(yy), np.nanmax(yy)
    pad = max(0.5, 0.6 * (up - lo))
    axs.flat[0].set_ylim(lo - pad, up + pad)
    for ax in axs.flat[len(steps):]:
        ax.axis('off')
    for ax in axs[:, 0]:
        ax.set_ylabel('C (deg)')
    for ax in axs[-1, :]:
        ax.set_xlabel('time from fault onset (s)')
    from matplotlib.lines import Line2D
    hs = [Line2D([], [], color=S.C['live'], lw=3, label='selected at that step')]
    hs += [Line2D([], [], color=col[n], lw=1.5, label=_model_label(n)) for n in names]
    hs += [Line2D([], [], marker='.', ls='', color=S.C['ink'], label='measured so far'),
           Line2D([], [], marker='.', ls='', color=S.C['muted'], alpha=0.5, label='not yet measured')]
    fig.legend(handles=hs, loc='center right', frameon=False, fontsize=plt_small())
    fig.tight_layout(rect=(0, 0, 0.78, 1))
    return S.save(fig, 'plausible_fan', inputs=STOCK_EVAL,
                  note=f'{key}; black line: onset; dashed: the re-run time; models given the recorded sensor inputs')


SIDE_COL = {'gyro': 'stock', 'ndt': 'live', 'steer': 'twin', 'none': 'muted'}
SIDE_NAME = {'gyro': 'gyro', 'ndt': 'NDT (LiDAR)', 'steer': 'steering', 'none': 'no fault'}


@figure('explain_rerun', 'The explanation re-run every 0.1 s after the alarm: BIC of each sensor side vs the best, two trials')
def fig_explain_rerun(T):
    rows = _stock_rows()
    fig, axs = S.figure('double', 1, 2)
    if S.mode() == 'slide':
        fig.set_size_inches(11.5, 4.3)
    for ax, (camp, title) in zip(axs, EXPLAIN):
        key, _ = _witness_trial(camp)
        tr = _explain_track(key, rows[key]['onset_t'])
        tt = np.array([r[0] for r in tr['rows']])
        for sd in ('gyro', 'ndt', 'steer', 'none'):
            y = np.array([r[1].get(sd, np.nan) for r in tr['rows']])
            ax.plot(tt, np.maximum(y, 0.3), color=S.C[SIDE_COL[sd]], lw=2, marker='o', ms=5, label=SIDE_NAME[sd])
        ax.axhline(10, color=S.C['ink'], lw=1, ls='--')
        ax.text(tt[-1], 11, 'ΔBIC = 10', ha='right', va='bottom', fontsize=plt_small(), color=S.C['ink'])
        ax.set_yscale('log')
        ax.set_ylim(0.3, None)
        S.events(ax, {'alarm': tr['det']}, labels=False)
        if tr['side_t'] is not None:
            ax.axvline(tr['side_t'], color=S.C['ok'], lw=1.4)
        ax.axvline(tr['te'], color=S.C['ink'], lw=1.0, ls=':')
        ax.set_title(f"{title}\nsensor named at {tr['side_t']:.2f} s, settled at {tr['te']:.1f} s")
        ax.text(tt[0], 0.42, ' best model (0)', color=S.C['muted'], fontsize=plt_small(), va='bottom')
        ax.set_xlabel('time from fault onset (s)')
    axs[0].set_ylabel('BIC − best BIC\n(best model per sensor)')
    axs[1].legend(loc='upper left', bbox_to_anchor=(1.0, 1.0))
    fig.tight_layout()
    return S.save(fig, 'explain_rerun', inputs=STOCK_EVAL, note='green line: sensor decided (other sides >= 10 worse); dotted: settled')


@figure('model_fit', 'Selected fault model vs the measured residuals at the decision, two trials')
def fig_model_fit(T):
    sys.path.insert(0, HERE)
    import explain_v3s as XS
    X = XS.B
    rows = _stock_rows()
    fig, axs = S.figure('double_tall', 3, 2, sharex='col')
    if S.mode() == 'slide':
        fig.set_size_inches(11.5, 5.6)
    units = ['C (deg)', 'K (deg)', 'Y (m)']
    for j, (camp, title) in enumerate(EXPLAIN):
        key, _ = _witness_trial(camp)
        tr = _explain_track(key, rows[key]['onset_t'])
        ch, on, ws = tr['ch'], tr['on'], tr['ws']
        te = tr['te'] + on
        f = tr['fits'][tr['sel']['best']]
        t = ch['t']
        hi = te + 6
        m = (t >= ws) & (t <= hi)
        ef = X.effect(ch, f, ws, te, t[m])
        pre = (t >= ws) & (t <= (f['tau'] if f.get('tau') else ws + 1))
        for i, c in enumerate('CKY'):
            ax = axs[i, j]
            y = ch[c][m] - ch[c][pre].mean()
            ax.plot(t[m] - on, y, '.', color=S.C['muted'], ms=3.5, label='measured')
            fit = (t[m] <= te)
            ax.plot((t[m] - on)[fit], ef[fit, i], color=S.C['live'], lw=2.2, label='selected model, fitted')
            ax.plot((t[m] - on)[~fit], ef[~fit, i], color=S.C['live'], lw=2, ls='--', label='same model, predicted ahead')
            ax.axvspan(ws - on, te - on, color=S.C['fault'], lw=0, zorder=0)
            if j == 0:
                ax.set_ylabel(units[i])
        nm = {'ndt_both': 'NDT heading + lateral offset', 'ndt_yaw': 'NDT heading offset', 'ndt_lat': 'NDT lateral offset',
              'gyro': 'gyro error', 'steer': 'steering error'}.get(f['sensor'], f['sensor'])
        terms = {'a': 'step', 'b': 'bias', 'c': 'scale', 'd': 'drift'}
        axs[0, j].set_title(f"{title}\nselected: {nm}\n({' + '.join(terms.get(x, x) for x in f['terms'])})")
        axs[-1, j].set_xlabel('time from fault onset (s)')
    h, l = axs[0, 1].get_legend_handles_labels()
    fig.legend(h, l, loc='lower center', ncol=3, frameon=False)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    return S.save(fig, 'model_fit', inputs=STOCK_EVAL, note='shaded: the window the test used at the decision; dashed: extrapolation')



OOL_MD = os.path.join(REPO, 'experiments', 'analysis', 'fault_model_review', 'unmodelled_explain_v31.md')
OOL_NAME = {'gyro_sine': 'gyro: oscillating error', 'gyro_intermit': 'gyro: intermittent', 'gyro_drift': 'gyro: drift',
            'gyro_bias_scale': 'gyro: bias + scale', 'gyro_delay': 'gyro: latency', 'ndt_yaw_drift': 'NDT: heading drift',
            'ndt_yaw_sine': 'NDT: oscillating heading', 'ndt_yaw_lat': 'NDT: heading + lateral step',
            'ndt_lat_drift': 'NDT: lateral drift', 'ndt_lon_step': 'NDT: along-track step', 'ndt_latency': 'NDT: latency',
            'steer_offset': 'steering: offset', 'steer_scale': 'steering: gain'}


@figure('out_of_library', 'Faults outside the library (open loop): right sensor / wrong sensor / not detected per shape')
def fig_out_of_library(T):
    rows = []
    for ln in open(OOL_MD):
        c = [x.strip() for x in ln.strip().strip('|').split('|')]
        if len(c) > 8 and c[1] == 'no':
            rows.append((c[0], int(c[2]), int(c[3]), int(c[5]), int(c[6])))
    fig, ax = S.figure('double')
    if S.mode() == 'slide':
        fig.set_size_inches(8.6, 5.4)
    for i, (f, n, det, right, wrong) in enumerate(rows[::-1]):
        ax.barh(i, right / n, color=S.C['ok'], height=0.7)
        ax.barh(i, wrong / n, left=right / n, color=S.C['harm'], height=0.7)
        ax.barh(i, (n - det) / n, left=det / n, color=S.C['band'], height=0.7)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([OOL_NAME.get(r[0], r[0]) for r in rows[::-1]])
    ax.set_xlim(0, 1)
    ax.set_xticks([0, 0.5, 1])
    ax.set_xticklabels(['0', '50 %', '100 %'])
    ax.set_xlabel('share of 98 injections per shape (19 fault-free drives, onsets every 20 s)')
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=S.C['ok'], label='right sensor named'), Patch(color=S.C['harm'], label='wrong sensor'),
                       Patch(color=S.C['band'], label='not detected')], loc='upper center', bbox_to_anchor=(0.4, -0.16), ncol=3)
    return S.save(fig, 'out_of_library', inputs=[OOL_MD], note='open-loop injection into recorded fault-free drives; v3 explain, conformal (v3.1) thresholds')


@figure('v3', 'Method figures (signatures, fits, futures, twin per action, timelines) via plot_v3.py')
def fig_v3(T):
    out = os.path.join(S.OUT, S.mode(), 'v3')
    subprocess.run([sys.executable, os.path.join(HERE, 'plot_v3.py'), 'all', '--hold-correct', '--out', out], check=True)
    return [out]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    sub.add_parser('list')
    m = sub.add_parser('make')
    m.add_argument('names', nargs='+', help="figure names or 'all' ('all' skips v3; name it to run it)")
    m.add_argument('--mode', default='paper', choices=('paper', 'slide', 'both'))
    a = ap.parse_args()
    if a.cmd == 'list':
        for n, (_, d) in REGISTRY.items():
            print(f'{n:16} {d}')
        return
    names = [n for n in REGISTRY if n != 'v3'] if a.names == ['all'] else a.names
    bad = [n for n in names if n not in REGISTRY]
    if bad:
        sys.exit(f'unknown figure(s): {bad}; see `figures.py list`')
    T = load_table()
    for md in (('paper', 'slide') if a.mode == 'both' else (a.mode,)):
        S.use(md)
        for n in names:
            print(md, n, '->', REGISTRY[n][0](T))


if __name__ == '__main__':
    main()
