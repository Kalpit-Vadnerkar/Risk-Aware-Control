#!/usr/bin/env python3
"""Film strips and videos of risk-bench cases: stock Autoware stand-in vs levers vs edits.

(2026-12-07; render v2 2026-12-08) Re-runs chosen experiments/scripts/risk_bench.py cases with
recording on (onset scene oracle) and draws a top-down view per arm, side by side and in sync:
  - the lanelet map: road, lane markings (solid / dashed), road borders, crosswalks, stop lines,
    traffic-light heads (experiments/analysis/map_render.pkl, build_map_render_cache.py; the bench
    has no light states, so heads are drawn unlit)
  - each panel's camera follows its own ego (aligned with the route)
  - ego box: blue = Autoware driving, orange = risk-loop override, green = keep-going pass
  - Autoware's (stand-in's) plan: dotted; the commanded trajectory: solid
  - the futures the loop weighed at its last decision: light green = predicted safe, light red = not
  - TAKEOVER / HANDBACK banners at mode changes, a star where the takeover happened
  - a collision (ego and actor footprints overlap) freezes that panel with a COLLISION mark
  - the actor (red car / magenta pedestrian) with its trail

  python3 experiments/scripts/plot_risk_bench_film.py            # the showcase cases
  python3 experiments/scripts/plot_risk_bench_film.py --case B --arms stock,edits
Output: experiments/analysis/risk_bench/films/<case>.mp4, <case>_strip.png, <case>.json
"""
import argparse
import json
import math
import os
import pickle
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
import risk_bench as B  # noqa: E402
import risk_loop as RL  # noqa: E402

OUT = os.path.join(REPO, 'experiments', 'analysis', 'risk_bench', 'films')
MAP_RENDER = os.path.join(REPO, 'experiments', 'analysis', 'map_render.pkl')
CASES = {
    'A': ('goal_012', {'kind': 'stalled', 'offset_m': 0.0},
          'Stalled car in the lane centre'),
    'B': ('goal_012', {'kind': 'lead_brake', 'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8},
          'Lead car brakes at 8 m/s² (15 m gap)'),
    'C': ('goal_012', {'kind': 'cut_in', 'gap_m': 30, 'speed_ratio': 0.6, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0},
          'Cut-in from the next lane at TTC 2 s: a case the loop does NOT save'),
    'D': ('goal_012', {'kind': 'crossing', 'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0},
          'Pedestrian steps out from the right (2 s before the car arrives)'),
    'E': ('goal_012', {'kind': 'crossing', 'side': 'left', 'speed_mps': 1.4, 'tta_trigger_s': 2.0},
          'Pedestrian steps out from the left (kerb side), 2 s before the car arrives'),
}
C = {'bg': '#e9e6df', 'road': '#4b5059', 'cross': '#5a606a', 'mark': '#f4f4f2', 'border': '#c9c4b8',
     'stop': '#ffffff', 'autoware': '#3b82f6', 'override': '#f97316', 'pass': '#22c55e',
     'car': '#ef4444', 'ped': '#d946ef', 'plan': '#e2e8f0', 'hist': '#93c5fd', 'trail': '#fca5a5',
     'safe': '#86efac', 'unsafe': '#fca5a5', 'hit': '#dc2626'}
ARM_T = {'stock': 'Stock Autoware (stand-in)', 'levers': 'Risk loop: levers only (slow / stop)',
         'edits': 'Risk loop: trajectory edits'}
VIEW = (-28.0, 47.0, -8.5, 8.5)        # local view: behind, ahead, right, left (m)


def to_local(pts, origin, h):
    p = np.asarray(pts, float) - origin
    c, s = math.cos(-h), math.sin(-h)
    return np.stack([c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]], -1)


def box(x, y, yaw, L, W, rear=None):
    return RL._boxes(np.array([x]), np.array([y]), np.array([yaw]), L, W, rear)[0]


def pretty(action):
    """Human-readable response name."""
    if action in (None, 'follow'):
        return 'follow Autoware'
    if action.startswith('cap_d'):
        return f'slow by {action[5:]} m/s'
    if action == 'stop':
        return 'stop (1 m/s²)'
    if action == 'estop':
        return 'emergency stop'
    out = []
    for kind in ('pass', 'swerve', 'shift'):
        if action.startswith(kind):
            d = float(action[len(kind):].split('_')[0])
            side = 'left' if d > 0 else 'right'
            out.append({'pass': f'keep going: pass {abs(d):.1f} m {side}',
                        'swerve': f'swerve {abs(d):.1f} m {side}',
                        'shift': f'shift {abs(d):.1f} m {side}'}[kind])
    if '_a' in action:
        out[-1] += f" at {action.split('_a')[1].split('_')[0]} m/s² lateral"
    if action.endswith('_cap_d2'):
        out.append('slow 2 m/s')
    if action.endswith('_cap_d4'):
        out.append('slow 4 m/s')
    if action.endswith('_estop') or (action.startswith('swerve') and action.endswith('_stop')
                                     and '_a' not in action and action.count('_') == 1):
        out.append('brake hard')
    elif action.endswith('_stop'):
        out.append('stop')
    return ' + '.join(out) or action


def load_map(route_xy, pad=70.0):
    m = pickle.load(open(MAP_RENDER, 'rb'))
    lo, hi = route_xy.min(0) - pad, route_xy.max(0) + pad

    def near(a):
        a = np.asarray(a)
        return a.size and (a[:, 0].max() >= lo[0]) and (a[:, 0].min() <= hi[0]) and \
            (a[:, 1].max() >= lo[1]) and (a[:, 1].min() <= hi[1])
    return {'roads': [p for p in m['roads'] if near(p)],
            'crosswalks': [p for p in m['crosswalks'] if near(p)],
            'lines': [(k, l) for k, l in m['lines'] if k != 'virtual' and near(l)],
            'stop_lines': [l for l in m['stop_lines'] if near(l)],
            'lights': [(xy, h) for xy, h in m['lights'] if near(np.asarray(xy)[None])]}


def collision_frame(trace):
    """First frame whose ego and actor footprints overlap (SAT gap <= 0), else None."""
    for k, f in enumerate(trace):
        if f['actor'] is None:
            continue
        ex, ey, eyaw, _ = f['ego']
        ax_, ay_, ayaw, L, W, lab = f['actor']
        g = RL.sat_gap(box(ex, ey, eyaw, RL.EGO_L, RL.EGO_W, RL.EGO_REAR)[None],
                       box(ax_, ay_, ayaw, L, W)[None])[0]
        if g <= 0.0:
            return k
    return None


def render(case, arms, every=2, fps=10, strip_only=False):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, FancyBboxPatch, Polygon

    goal, scen, title = CASES[case]
    runs = {a: B.run_case((goal, scen, a, 0, True, {'oracle': 'onset'})) for a in arms}
    import hazard_scenarios as HS
    arcs = json.load(open(B.ARCS))['goals']
    route = np.asarray(arcs[goal]['xy'], float)
    frame = HS.RouteFrame(route)
    gmap = load_map(route)
    T = max(len(r['trace']) for r in runs.values())

    # per arm: collision freeze, decision events, last candidate set, camera along the route
    info = {}
    for a in arms:
        tr = runs[a]['trace']
        kc = collision_frame(tr)
        events, last_c, cands = [], None, []
        prev = 'autoware'
        for k, f in enumerate(tr):
            if f['cands'] is not None:
                last_c = f['cands']
            cands.append(last_c if a != 'stock' else None)
            if f['mode'] != prev:
                events.append((k, 'takeover' if prev == 'autoware' else
                               ('handback' if f['mode'] == 'autoware' else 'switch'), f['action'], f['ego']))
            prev = f['mode']
        s_e = []
        s_prev = None
        for f in tr:
            win = None if s_prev is None else (s_prev - 5, s_prev + 15)
            s_prev = frame.project(f['ego'][0], f['ego'][1], win)[0]
            s_e.append(s_prev)
        s_c = np.convolve(np.pad(np.array(s_e) + 10.0, 8, mode='edge'), np.ones(17) / 17, mode='valid')
        info[a] = {'kc': kc, 'events': events, 'cands': cands, 's_c': s_c}

    def fidx(a, k):
        tr = runs[a]['trace']
        k = min(k, len(tr) - 1)
        kc = info[a]['kc']
        return min(k, kc) if kc is not None else k

    def draw_map(ax, origin, h):
        ax.set_facecolor(C['bg'])
        for p in gmap['roads']:
            ax.add_patch(Polygon(to_local(p, origin, h), closed=True, fc=C['road'], ec=C['road'], lw=0.6, zorder=1))
        for p in gmap['crosswalks']:
            ax.add_patch(Polygon(to_local(p, origin, h), closed=True, fc=C['cross'], ec='none', zorder=1.2))
        for kind, l in gmap['lines']:
            q = to_local(l, origin, h)
            if kind == 'dashed':
                ax.plot(q[:, 0], q[:, 1], color=C['mark'], lw=0.9, dashes=(4, 5), zorder=2)
            elif kind == 'solid':
                ax.plot(q[:, 0], q[:, 1], color=C['mark'], lw=0.9, zorder=2)
            elif kind == 'border':
                ax.plot(q[:, 0], q[:, 1], color=C['border'], lw=1.8, zorder=2)
            elif kind == 'zebra':
                ax.plot(q[:, 0], q[:, 1], color=C['mark'], lw=2.2, alpha=0.85, zorder=2, solid_capstyle='butt')
        for l in gmap['stop_lines']:
            q = to_local(l, origin, h)
            ax.plot(q[:, 0], q[:, 1], color=C['stop'], lw=2.6, zorder=2.1)
        for xy, hh in gmap['lights']:
            q = to_local(np.asarray(xy)[None], origin, h)[0]
            if VIEW[0] - 5 < q[0] < VIEW[1] + 5 and VIEW[2] - 5 < q[1] < VIEW[3] + 5:
                ax.add_patch(FancyBboxPatch((q[0] - 0.9, q[1] - 0.35), 1.8, 0.7, boxstyle='round,pad=0.05',
                                            fc='#111827', ec='#9ca3af', lw=0.5, zorder=6))
                for i, cc in enumerate(('#4b5563', '#4b5563', '#4b5563')):
                    ax.add_patch(Circle((q[0] - 0.55 + 0.55 * i, q[1]), 0.2, fc=cc, ec='none', zorder=6.1))

    def draw(k, axes, small=False):
        fs = 5.6 if small else 8
        for ax, a in zip(axes, arms):
            ax.clear()
            tr = runs[a]['trace']
            kk = fidx(a, k)
            f = tr[kk]
            I = info[a]
            sc = I['s_c'][min(kk, len(I['s_c']) - 1)]
            x0, y0, h = frame.pose(sc)
            origin = np.array([x0, y0])
            draw_map(ax, origin, h)
            # candidate futures from the last decision
            cs = I['cands'][kk]
            if cs:
                for nm, xy, safe in cs:
                    q = to_local(xy, origin, h)
                    ax.plot(q[:, 0], q[:, 1], color=C['safe'] if safe else C['unsafe'],
                            lw=0.8, alpha=0.65 if safe else 0.45, zorder=3)
            ego_hist = to_local(np.array([q['ego'][:2] for q in tr[:kk + 1]]), origin, h)
            ax.plot(ego_hist[:, 0], ego_hist[:, 1], color=C['hist'], lw=1.4, zorder=3.5)
            for ke, kind, act, eg in I['events']:
                if ke <= kk and kind == 'takeover':
                    q = to_local(np.array(eg[:2])[None], origin, h)[0]
                    ax.plot(q[0], q[1], marker='*', ms=11 if not small else 7, color=C['override'],
                            mec='white', mew=0.7, zorder=7)
            if f['actor'] is not None:
                hist = [q['actor'][:2] for q in tr[:kk + 1] if q['actor'] is not None]
                ah = to_local(np.array(hist), origin, h)
                ax.plot(ah[:, 0], ah[:, 1], color=C['trail'], lw=1.1, zorder=3.6)
                ax_, ay_, ayaw, L, W, lab = f['actor']
                if lab == 7:
                    q = to_local(np.array([[ax_, ay_]]), origin, h)[0]
                    ax.add_patch(Circle(q, 0.45, fc=C['ped'], ec='white', lw=0.8, zorder=8))
                else:
                    pb = to_local(box(ax_, ay_, ayaw, L, W), origin, h)
                    ax.add_patch(Polygon(pb, closed=True, fc=C['car'], ec='white', lw=0.6, zorder=8))
            fo = to_local(f['follow'], origin, h)
            ax.plot(fo[:, 0], fo[:, 1], ':', color=C['plan'], lw=1.6, zorder=4)
            cm = to_local(f['cmd'], origin, h)
            col = C[f['mode']]
            ax.plot(cm[:, 0], cm[:, 1], '-', color=col, lw=2.2, zorder=4.5)
            ex, ey, eyaw, ev = f['ego']
            eb = to_local(box(ex, ey, eyaw, RL.EGO_L, RL.EGO_W, RL.EGO_REAR), origin, h)
            ax.add_patch(Polygon(eb, closed=True, fc=col, ec='white', lw=0.8, zorder=9))
            # windscreen mark: front quarter of the box
            fr = eb[1] + 0.25 * (eb[0] - eb[1]), eb[2] + 0.25 * (eb[3] - eb[2])
            ax.plot([fr[0][0], fr[1][0]], [fr[0][1], fr[1][1]], color='white', lw=1.0, zorder=9.1)
            what = f['reason'].replace('_', ' ') if f['mode'] == 'autoware' else pretty(f['action'])
            label = {'autoware': 'Autoware', 'override': 'override', 'pass': 'pass'}[f['mode']]
            tb = dict(boxstyle='round,pad=0.25', fc='white', ec='none', alpha=0.85)
            ax.text(VIEW[0] + 0.8, VIEW[3] - 0.6, ARM_T[a], fontsize=fs + 0.5, weight='bold', va='top', bbox=tb, zorder=12)
            ax.text(VIEW[0] + 0.8, VIEW[2] + 0.6, f"t {f['t']:4.1f} s   v {ev:4.1f} m/s   {label}: {what}",
                    fontsize=fs, va='bottom', color='#111827', bbox=tb, zorder=12)
            # banners: takeover / handback for 2 s after the event
            for ke, kind, act, eg in I['events']:
                if 0 <= kk - ke < 20 and kind in ('takeover', 'handback'):
                    txt = (f'TAKEOVER  {pretty(act)}' if kind == 'takeover' else 'HANDBACK to Autoware')
                    ax.text(VIEW[1] - 0.8, VIEW[3] - 0.6, txt, fontsize=fs + 0.5, weight='bold', ha='right', va='top',
                            color='white', zorder=13,
                            bbox=dict(boxstyle='round,pad=0.3', fc=C['override'] if kind == 'takeover' else C['autoware'],
                                      ec='none'))
            if I['kc'] is not None and k >= I['kc']:
                q = to_local(np.array([[ex, ey]]), origin, h)[0]
                ax.plot(q[0] + 2.0, q[1], marker='X', ms=22 if not small else 12, color=C['hit'], mec='white',
                        mew=1.2, zorder=14)
                ax.text(VIEW[1] - 0.8, VIEW[2] + 0.6, 'COLLISION', fontsize=fs + 3, weight='bold', ha='right',
                        va='bottom', color='white', zorder=14,
                        bbox=dict(boxstyle='round,pad=0.3', fc=C['hit'], ec='none'))
            ax.set_xlim(VIEW[0], VIEW[1])
            ax.set_ylim(VIEW[2], VIEW[3])
            ax.set_aspect('equal')
            ax.set_xticks([])
            ax.set_yticks([])

    legend = ('blue: Autoware drives   orange: risk loop overrides   green: keep-going pass   '
              'dotted: Autoware\'s plan   light green / red: futures the loop weighed (safe / not)   '
              '★ takeover')
    tmp = tempfile.mkdtemp(prefix='film_')
    fig_h = 1.95 * len(arms) + 0.6
    if not strip_only:
        fig, axes = plt.subplots(len(arms), 1, figsize=(10, fig_h))
        axes = np.atleast_1d(axes)
        fig.suptitle(f'{case}. {title}', fontsize=10.5, weight='bold')
        fig.text(0.5, 0.005, legend, ha='center', va='bottom', fontsize=6.5, color='#374151')
        fig.subplots_adjust(left=0.01, right=0.99, top=0.95, bottom=0.035, hspace=0.05)
        n = 0
        for k in range(0, T, every):
            draw(k, axes)
            fig.savefig(os.path.join(tmp, f'f{n:05d}.png'), dpi=110)
            n += 1
        for _ in range(int(1.5 * fps / every)):          # hold the last frame 1.5 s
            fig.savefig(os.path.join(tmp, f'f{n:05d}.png'), dpi=110)
            n += 1
        plt.close(fig)
    os.makedirs(OUT, exist_ok=True)
    mp4 = os.path.join(OUT, f'{case}.mp4')
    if not strip_only:
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps / every), '-i',
                        os.path.join(tmp, 'f%05d.png'), '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2',
                        '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-r', '20', mp4], check=True)
    # strip: 5 moments around the first event (edits takeover, else the first collision)
    ref = 'edits' if 'edits' in arms else arms[-1]
    evs = [e[0] for e in info[ref]['events'] if e[1] == 'takeover']
    kcs = [info[a]['kc'] for a in arms if info[a]['kc'] is not None]
    ev_k = evs[0] if evs else (min(kcs) if kcs else T // 2)
    ks = [min(max(0, x), T - 1) for x in (ev_k - 25, ev_k - 4, ev_k + 8, ev_k + 20, ev_k + 40)]
    fig, axs = plt.subplots(len(arms), len(ks), figsize=(3.3 * len(ks), 0.78 * len(arms) + 0.55),
                            gridspec_kw={'hspace': 0.06, 'wspace': 0.03})
    axs = np.atleast_2d(axs) if len(arms) > 1 else axs[None, :]
    for j, k in enumerate(ks):
        draw(k, axs[:, j], small=True)
    fig.suptitle(f'{case}. {title}', fontsize=9.5, weight='bold', y=0.995)
    fig.text(0.5, 0.003, legend, ha='center', va='bottom', fontsize=6, color='#374151')
    fig.subplots_adjust(left=0.004, right=0.996, top=0.9, bottom=0.06)
    png = os.path.join(OUT, f'{case}_strip.png')
    fig.savefig(png, dpi=150)
    plt.close(fig)
    summ = {a: {**{k: runs[a][k] for k in ('tier', 'collision', 'min_gap_m', 'time_lost_s', 'stops', 'max_lat_m',
                                           'peak_decel', 'actions')},
                'collision_frame_t': runs[a]['trace'][info[a]['kc']]['t'] if info[a]['kc'] is not None else None,
                'takeovers': [(runs[a]['trace'][e[0]]['t'], e[2]) for e in info[a]['events'] if e[1] == 'takeover']}
            for a in arms}
    json.dump({'case': case, 'goal': goal, 'scenario': scen, 'title': title, 'oracle': 'onset', 'arms': summ},
              open(os.path.join(OUT, f'{case}.json'), 'w'), indent=1, default=str)
    return mp4, png, summ


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--case', default=','.join(CASES))
    ap.add_argument('--arms', default='stock,levers,edits')
    ap.add_argument('--strip-only', action='store_true')
    a = ap.parse_args()
    for c in a.case.split(','):
        mp4, png, summ = render(c, a.arms.split(','), strip_only=a.strip_only)
        print(c, mp4, png)
        for arm, r in summ.items():
            print(f"   {arm:6s} {r['tier']:13s} collision {r['collision']} gap {r['min_gap_m'] and round(r['min_gap_m'], 2)} "
                  f"lost {r['time_lost_s']} s stops {r['stops']} lat {r['max_lat_m']} takeovers {r['takeovers']}")


if __name__ == '__main__':
    main()
