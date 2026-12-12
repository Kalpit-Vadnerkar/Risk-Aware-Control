#!/usr/bin/env python3
"""Side-by-side videos of a fault with the AV stack alone vs with the live supervisor (2026-12-11).

For the advisor deck: the same fault on the same route, two real recordings (no simulation):
  left   the control-arm trial (AV stack alone): real car, the stack's belief (EKF), harm
  right  the live trial with the supervisor: same, plus the supervisor's events (alarm, sensor
         named, correction, decision with the twin's verdicts, release)
  bottom the real car's offset from its path in both, with the lane-exit lines.
Car rectangles: solid = where the car really is (AWSIM ground truth), dashed = where the stack
believes it is (EKF). Real time, 20 frames per second.

  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash && source .venv/bin/activate
  python3 experiments/scripts/live_videos.py [--only NAME] [--fps 20]
Writes presentation/media/<name>.mp4 and a poster frame <name>.png.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

import predict_imu_sweep as P  # noqa: E402

OUT = os.path.join(REPO, 'presentation', 'media')
LIVE_ROWS = os.path.join(REPO, 'experiments', 'analysis', 'live_eval', 'rows.json')
# name: (title, stock key, live key, seconds after onset to show)
PAIRS = {
    'gyro_frozen': ('Gyro frozen (stuck at its last reading)', 'imu_stuck__goal_007__t1_20261122_070856',
                    'live_imu_stuck__goal_007__t1_20261210_001230', 11.0),
    'lidar_yaw5': ('LiDAR mount rotated 5°', 'lidar_extr_yaw_all_50__goal_007__t1_20261129_160151',
                   'live_lidar_extr_yaw_all_50__goal_007__t1_20261210_032621', 9.0),
    'gyro_scale': ('Gyro reads 1.8 × the true turn rate', 'imu_scale__goal_007__t1_20261122_063255',
                   'live_imu_scale__goal_007__t2_20261209_235206', 14.0),
}
PRE_S = 3.0
CAR_L, CAR_W = 4.9, 1.9
VIEW = 34.0               # metres shown across each map
INK, MUTED, LANE = '#1d2326', '#7a8488', '#c9ced0'
RED, GREEN, BLUE, ORANGE = '#c0392b', '#2e7d4f', '#1f6fd1', '#d9822b'
PURPLE = '#6a3d9a'
TWIN_DIR = os.path.join(REPO, 'presentation', 'media', '_twin')   # twin_paths.py output
TWIN_AHEAD_S = 12.0       # how far past the decision to draw the twin's roll-forward
# event markers: kind -> (letter, colour, label)
MARK = {'fault': ('F', INK, 'fault on'), 'alarm': ('A', PURPLE, 'alarm'), 'decision': ('D', BLUE, 'fault fitted + twin'),
        'release': ('R', MUTED, 'released')}
MODEL = {'b': 'bias', 'c': 'scale', 'd': 'drift', 'a': 'step', 'spline': 'free curve'}
SIDE = {'gyro': 'gyro', 'ndt_yaw': 'NDT heading', 'ndt_lat': 'NDT lateral', 'ndt_both': 'NDT heading + lateral',
        'steer': 'steering', 'ndt': 'NDT (LiDAR)'}


def model_name(best):
    sd, terms = best.split(':')
    return f"{SIDE.get(sd, sd)} {' + '.join(MODEL.get(x, x) for x in terms.split('+'))}"


def lanelets():
    from plotting import load_map
    return load_map(P.MAP_FILE)


def trial_dir(key):
    camp, goal, t = key.split('__')
    return os.path.join(REPO, 'experiments', 'data', camp, goal, t)


def onset_of(key):
    if key.startswith('live_'):
        rows = json.load(open(LIVE_ROWS))
        rows = rows['rows'] if isinstance(rows, dict) else rows
        return next(r['onset_t'] for r in rows if r['trial'] == key)
    sys.path.insert(0, HERE)
    import figures as FG
    return FG._stock_rows()[key]['onset_t']


def harm_of(key):
    """(time, what) of the first harm with the AV stack alone, or (None, None)."""
    import figures as FG
    D = FG.stock_series()
    if key not in D:
        return None, None
    a = D[key]['row'].get('autoware_horizon') or {}
    if not a.get('consequential'):
        return None, None
    c = [(t, w) for t, w in ((a.get('lane_exit_s'), 'left its lane'), (a.get('departure_s'), 'reached the road edge'))
         if t is not None]
    return min(c) if c else (None, None)


def events(key, on):
    ev = []
    for ln in open(os.path.join(trial_dir(key), 'fault_log.jsonl')):
        e = json.loads(ln)
        k = e.get('event', '')
        if not k.startswith('supervisor_') or 't' not in e:
            continue
        t = e['t'] - on
        if k == 'supervisor_alarm':
            ev.append((t, 'alarm', 'Alarm: a residual left its band'))
        elif k == 'supervisor_side':
            s = SIDE.get(e.get('side'), e.get('side'))
            act = 'gyro replaced by the car-model yaw rate' if e.get('side') == 'gyro' else 'LiDAR clouds corrected'
            ev.append((t, 'side', f'Faulty sensor: {s}  →  {act}'))
        elif k == 'supervisor_decision':
            best = e.get('best', '')
            p = (e.get('preds') or {}).get(best, {})
            mon, cor = p.get('monitor', {}), p.get('correct', {})
            def verdict(o):
                if not o:
                    return '?'
                if o.get('consequential'):
                    xs = [x for x in (o.get('lane_exit_s'), o.get('departure_s')) if x is not None]
                    return f"harm at {min(xs):.1f} s" if xs else 'harm'
                return f"stays in lane (peak {o.get('peak_dev_m', 0):.2f} m)"
            ev.append((t, 'decision', f"Fault fitted: {model_name(best)}\nTwin: carry on → {verdict(mon)};  "
                                      f"correct → {verdict(cor)}\nDecision: {e.get('choice', '').upper()}"))
        elif k == 'supervisor_release':
            ev.append((t, 'release', 'Fault gone: correction released'))
    return sorted(ev)


def twin_runs(key, on):
    """The twin's roll-forward at the live decision: [(hyp, stage, harmful, t, x, y)], t from onset,
    from the decision on (twin_paths.py). [] if not captured."""
    p = os.path.join(TWIN_DIR, key + '.json')
    if not os.path.exists(p):
        print('no twin paths for', key, '(run experiments/scripts/twin_paths.py)')
        return [], None
    d = json.load(open(p))
    t_dec = d['decision_t'] - on
    route = P._route(key.split('__')[1])
    out = []
    for r in d['runs']:
        if not r.get('path'):
            continue
        t = np.asarray(r['path']['t']) - on
        k = (t >= t_dec - 0.2) & (t <= t_dec + TWIN_AHEAD_S)
        if k.sum() < 2:
            continue
        xx, yy = np.asarray(r['path']['x'])[k], np.asarray(r['path']['y'])[k]
        hint = int(route.s_of_xy(xx[0], yy[0]) / route.ds)
        lat = []
        for x, y in zip(xx, yy):
            hint, _, l, _ = route.nearest(x, y, hint)
            lat.append(l)
        out.append((r['hyp'], r['stage'], bool(r['summary'].get('consequential')), t[k], xx, yy, np.array(lat)))
    return out, t_dec


def series(key, on, t0, t1, dt):
    z = P.load_cache(key)
    tt = np.arange(t0, t1 + 1e-9, dt)
    out = {}
    for nm in ('gt', 'est'):
        a = z[nm]
        th = np.unwrap(a[:, 3])
        out[nm] = np.column_stack([np.interp(on + tt, a[:, 0], a[:, i]) for i in (1, 2)] +
                                  [np.interp(on + tt, a[:, 0], th)])
    route = P._route(key.split('__')[1])
    x0, y0 = out['gt'][0, :2]
    hint = int(route.s_of_xy(x0, y0) / route.ds)
    lat = []
    for x, y, _ in out['gt']:
        hint, _, l, _ = route.nearest(x, y, hint)
        lat.append(l)
    out['lat'] = np.array(lat)
    out['t'] = tt
    return out


def car(x, y, th):
    c, s = math.cos(th), math.sin(th)
    pts = [(CAR_L / 2, CAR_W / 2), (-CAR_L / 2, CAR_W / 2), (-CAR_L / 2, -CAR_W / 2), (CAR_L / 2, -CAR_W / 2),
           (CAR_L / 2 + 0.6, 0)]
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in pts[:4]]


def make(name, fps=20, mp=None):
    title, sk, lk, dur = PAIRS[name]
    son, lon = onset_of(sk), onset_of(lk)
    dt = 1.0 / fps
    S = series(sk, son, -PRE_S, dur, dt)
    L = series(lk, lon, -PRE_S, dur, dt)
    harm, harm_what = harm_of(sk)
    ev = events(lk, lon)
    twin, t_twin = twin_runs(lk, lon)
    first = {}
    for t, kind, _ in ev:
        first.setdefault(kind, t)
    marks = [(0.0, 'fault')] + [(first[k], k) for k in ('alarm', 'decision', 'release') if k in first and first[k] <= dur]
    polys = []
    allxy = np.vstack([S['gt'][:, :2], L['gt'][:, :2]])
    lo, hi = allxy.min(0) - 40, allxy.max(0) + 40
    for ll in mp.laneletLayer:
        pts = np.array([(q.x, q.y) for q in ll.leftBound] + [(q.x, q.y) for q in reversed(list(ll.rightBound))])
        if (pts[:, 0].max() < lo[0] or pts[:, 0].min() > hi[0] or pts[:, 1].max() < lo[1] or pts[:, 1].min() > hi[1]):
            continue
        polys.append(pts)

    fig = plt.figure(figsize=(12.8, 7.2), dpi=150)
    gs = fig.add_gridspec(2, 2, height_ratios=[3.2, 1.0], hspace=0.28, wspace=0.06, left=0.05, right=0.98, top=0.9,
                          bottom=0.08)
    fig.suptitle(title, fontsize=17, fontweight='bold', color=INK, x=0.05, ha='left')
    axs = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
    axl = fig.add_subplot(gs[1, :])
    heads = [('AV stack alone', RED), ('AV stack + supervisor', GREEN)]
    arts = []
    for ax, D, (h, col) in zip(axs, (S, L), heads):
        ax.set_aspect('equal')
        ax.set_xticks([]); ax.set_yticks([])
        for sp in ax.spines.values():
            sp.set_color(LANE)
        for pts in polys:
            ax.add_patch(Polygon(pts, closed=True, fc='#f4f5f4', ec=LANE, lw=0.8))
        ax.set_title(h, fontsize=14, color=col, fontweight='bold', loc='left')
        trail_t, = ax.plot([], [], color=INK, lw=2)
        trail_b, = ax.plot([], [], color=MUTED, lw=1.5, ls='--')
        bel = Polygon(car(0, 0, 0), closed=True, fc='none', ec=MUTED, lw=2, ls='--', zorder=5)
        tru = Polygon(car(0, 0, 0), closed=True, fc=col, ec=INK, lw=1.5, alpha=0.9, zorder=6)
        ax.add_patch(bel); ax.add_patch(tru)
        txt = ax.text(0.02, 0.97, '', transform=ax.transAxes, va='top', ha='left', fontsize=10.5, color=INK,
                      bbox=dict(fc='white', ec=LANE, alpha=0.92, boxstyle='round,pad=0.4'), zorder=10)
        pins = []
        for tm, kind in (marks if col == GREEN else [(0.0, 'fault')]):
            letter, mc, _ = MARK[kind]
            j = int(np.argmin(np.abs(D['t'] - tm)))
            px, py = D['gt'][j, :2]
            pin = ax.scatter([px], [py], s=170, color=mc, edgecolor='white', lw=1.5, zorder=8, visible=False)
            lab = ax.text(px, py, letter, color='white', fontsize=8.5, fontweight='bold', ha='center', va='center',
                          zorder=9, visible=False)
            pins.append((tm, pin, lab))
        tw = []
        if col == GREEN:
            for hyp, stage, bad, tt, xx, yy, _ in twin:
                c_ = ORANGE if stage != 'correct' else BLUE
                ln, = ax.plot(xx, yy, color=c_, lw=1.3 if stage != 'correct' else 1.8, alpha=0.75,
                              ls='--' if stage != 'correct' else '-', zorder=4, visible=False)
                tw.append(ln)
        banner = ax.text(1.0, 1.015, '', transform=ax.transAxes, ha='right', va='bottom', fontsize=12.5,
                         fontweight='bold', color='white', zorder=11, visible=False,
                         bbox=dict(fc=INK, ec='none', boxstyle='round,pad=0.45'))
        arts.append((ax, D, trail_t, trail_b, bel, tru, txt, pins, tw, banner))
    from matplotlib.lines import Line2D
    hl = [Line2D([], [], color=INK, lw=2, label='real car'),
          Line2D([], [], color=MUTED, lw=2, ls='--', label="car's belief (EKF)")]
    if twin:
        hl += [Line2D([], [], color=ORANGE, lw=1.5, ls='--', label='twin: carry on (each explanation)'),
               Line2D([], [], color=BLUE, lw=1.8, label='twin: corrected (each explanation)')]
    axs[1].legend(handles=hl, loc='lower right', fontsize=9.5, framealpha=0.9)
    # offset plot
    axl.axhspan(-1.5, 1.5, color='#eef0ef', lw=0)
    for y in (-1.5, 1.5):
        axl.axhline(y, color=RED, lw=1, ls='--')
    axl.text(dur, 1.55, 'lane exit', color=RED, fontsize=9, ha='right', va='bottom')
    axl.plot(S['t'], S['lat'], color=RED, lw=1, alpha=0.25)
    axl.plot(L['t'], L['lat'], color=GREEN, lw=1, alpha=0.25)
    ls_, = axl.plot([], [], color=RED, lw=2.2, label='AV stack alone')
    ll_, = axl.plot([], [], color=GREEN, lw=2.2, label='+ supervisor')
    strip_twin = []
    for hyp, stage, bad, tt, xx, yy, lat in twin:
        c_ = ORANGE if stage != 'correct' else BLUE
        ln, = axl.plot(tt, lat, color=c_, lw=1.1 if stage != 'correct' else 1.5, alpha=0.7,
                       ls='--' if stage != 'correct' else '-', visible=False, zorder=3)
        strip_twin.append(ln)
    strip_marks = []
    for k_, (tm, kind) in enumerate(marks):
        letter, mc, lab = MARK[kind]
        vl = axl.axvline(tm, color=mc, lw=1.6, ls='-' if kind == 'fault' else '--', visible=False)
        tx = axl.text(tm + 0.08, 0.96 - 0.22 * k_, f'{letter}  {lab}  {tm:.1f} s', fontsize=8.5, color=mc,
                      fontweight='bold', va='top', transform=axl.get_xaxis_transform(), visible=False,
                      bbox=dict(fc='white', ec='none', alpha=0.8, pad=1))
        strip_marks.append((tm, vl, tx))
    harm_art = []
    if harm is not None and harm <= dur:
        hx, = axl.plot([harm], [np.interp(harm, S['t'], S['lat'])], 'X', color=RED, ms=11, visible=False)
        ht = axl.text(harm + 0.08, np.interp(harm, S['t'], S['lat']), '  harm (alone)', color=RED, fontsize=8.5,
                      fontweight='bold', va='center', visible=False)
        harm_art = [hx, ht]
    cur = axl.axvline(-PRE_S, color=INK, lw=1, alpha=0.6)
    yl = max(3.0, min(6.0, 1.15 * np.nanmax(np.abs(np.r_[S['lat'], L['lat']]))))
    axl.set_ylim(-yl, yl)
    axl.set_xlim(-PRE_S, dur)
    axl.set_xlabel('time from fault onset (s)', fontsize=11)
    axl.set_ylabel('offset from\npath (m)', fontsize=10)
    hs = [ls_, ll_]
    if twin:
        hs += [Line2D([], [], color=ORANGE, lw=1.2, ls='--', label='twin: carry on'),
               Line2D([], [], color=BLUE, lw=1.5, label='twin: corrected')]
    axl.legend(handles=hs, loc='lower left', fontsize=9, ncol=4, framealpha=0.9)

    def status_left(t):
        if t < 0:
            return f't = {t:+.1f} s   driving normally'
        s = f't = {t:+.1f} s   fault on, no response'
        if harm is not None and t >= harm:
            s += f'\nHARM at {harm:.1f} s: {harm_what}'
        return s

    def status_right(t):
        if t < 0:
            return f't = {t:+.1f} s   driving normally'
        lines = [f't = {t:+.1f} s   fault on']
        for te, kind, msg in ev:
            if te <= t and te <= dur:
                lines.append(f'{te:4.1f} s  ' + msg.replace('\n', '\n         '))
        return '\n'.join(lines[-6:])

    def frame(i):
        t = S['t'][i]
        for k, (ax, D, trt, trb, bel, tru, txt, pins, tw, banner) in enumerate(arts):
            for tm, pin, lab in pins:
                pin.set_visible(t >= tm); lab.set_visible(t >= tm)
            for ln in tw:
                ln.set_visible(t_twin is not None and t >= t_twin)
            msg = None
            if 0 <= t < 1.5:
                msg = 'FAULT INJECTED'
            if k == 1:
                for tm, kind in marks[1:]:
                    if tm <= t < tm + 1.5:
                        msg = {'alarm': 'ALARM: sensor named, correction on', 'decision': 'TWIN: carry on vs correct',
                               'release': 'FAULT GONE: correction released'}[kind]
            elif harm is not None and harm <= t < harm + 2.0:
                msg = 'HARM'
            banner.set_visible(msg is not None)
            if msg:
                banner.set_text(msg)
                banner.get_bbox_patch().set_facecolor(RED if msg == 'HARM' else (BLUE if 'TWIN' in msg else
                                                      (PURPLE if 'ALARM' in msg else INK)))
            x, y, th = D['gt'][i]
            bx, by, bth = D['est'][i]
            j0 = max(0, i - int(6 / dt))
            trt.set_data(D['gt'][j0:i + 1, 0], D['gt'][j0:i + 1, 1])
            trb.set_data(D['est'][j0:i + 1, 0], D['est'][j0:i + 1, 1])
            tru.set_xy(car(x, y, th))
            bel.set_xy(car(bx, by, bth))
            ax.set_xlim(x - VIEW / 2, x + VIEW / 2)
            ax.set_ylim(y - VIEW * 0.36, y + VIEW * 0.36)
            txt.set_text(status_left(t) if k == 0 else status_right(t))
            if k == 0:
                txt.set_color(RED if (harm is not None and t >= harm) else INK)
        ls_.set_data(S['t'][:i + 1], S['lat'][:i + 1])
        ll_.set_data(L['t'][:i + 1], L['lat'][:i + 1])
        cur.set_xdata([t, t])
        for tm, vl, tx in strip_marks:
            vl.set_visible(t >= tm); tx.set_visible(t >= tm)
        for a_ in harm_art:
            a_.set_visible(t >= harm)
        for ln in strip_twin:
            ln.set_visible(t_twin is not None and t >= t_twin)

    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, name + '.mp4')
    plt.rcParams['savefig.bbox'] = None   # figstyle sets 'tight', which crops frames and shears the video
    w = FFMpegWriter(fps=fps, codec='libx264', bitrate=4000, extra_args=['-pix_fmt', 'yuv420p'])
    n = len(S['t'])
    with w.saving(fig, path, dpi=150):
        for i in range(n):
            frame(i)
            w.grab_frame()
    poster_t = min(dur - 0.5, (harm or dur) + 0.5)
    frame(int(np.argmin(np.abs(S['t'] - poster_t))))
    fig.savefig(os.path.join(OUT, name + '.png'), dpi=150)   # full 1920x1080 frame, used as the slide poster
    plt.close(fig)
    print(name, '->', path, f'{n / fps:.1f} s; harm (stock) {harm}; live events {[(round(t, 2), k) for t, k, _ in ev]}')
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--only', default=None)
    ap.add_argument('--fps', type=int, default=20)
    a = ap.parse_args()
    mp = lanelets()
    for name in PAIRS:
        if a.only and name != a.only:
            continue
        make(name, a.fps, mp)


if __name__ == '__main__':
    main()
