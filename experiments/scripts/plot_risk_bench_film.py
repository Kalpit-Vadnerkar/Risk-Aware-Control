#!/usr/bin/env python3
"""Film strips and videos of risk-bench cases: stock Autoware stand-in vs levers vs edits.

(2026-12-07) Re-runs chosen experiments/scripts/risk_bench.py cases with recording on and draws
a top-down view aligned with the road at the hazard spot, the arms side by side and in sync:
  - drivable area (grey), route centre line
  - ego box: blue = Autoware driving, orange = risk-loop override, green = keep-going pass
  - Autoware's (stand-in's) plan: dotted; the executed trajectory: solid
  - the actor (red car / magenta pedestrian) with its trail
  - per arm: speed, what Autoware is doing (stand-in reason) or the loop's response

  python3 experiments/scripts/plot_risk_bench_film.py            # the four showcase cases
  python3 experiments/scripts/plot_risk_bench_film.py --case B --arms stock,edits
Output: experiments/analysis/risk_bench/films/<case>.mp4, <case>_strip.png
"""
import argparse
import json
import math
import os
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
CASES = {
    'A': ('goal_012', {'kind': 'stalled', 'offset_m': 0.0},
          'Stalled car in the lane centre'),
    'B': ('goal_012', {'kind': 'lead_brake', 'gap_m': 15, 'decel_mps2': 8.0, 'cruise_s': 4, 'hold_s': 8},
          'Lead car brakes at 8 m/s^2 (15 m gap)'),
    'C': ('goal_007', {'kind': 'cut_in', 'gap_m': 30, 'speed_ratio': 0.8, 'lat_dur_s': 2.5, 'ttc_trigger_s': 2.0},
          'Cut-in from the next lane (TTC 2 s)'),
    'D': ('goal_012', {'kind': 'crossing', 'side': 'right', 'speed_mps': 1.4, 'tta_trigger_s': 2.0},
          'Pedestrian steps out (time to arrive 2 s)'),
}
MODE_C = {'autoware': '#2b6cb0', 'override': '#dd6b20', 'pass': '#2f855a'}
ARM_T = {'stock': 'Stock Autoware (stand-in)', 'levers': 'Risk loop, levers only', 'edits': 'Risk loop, trajectory edits'}


def to_local(pts, origin, h):
    p = np.asarray(pts, float) - origin
    c, s = math.cos(-h), math.sin(-h)
    return np.stack([c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]], -1)


def box(x, y, yaw, L, W, rear=None):
    return RL._boxes(np.array([x]), np.array([y]), np.array([yaw]), L, W, rear)[0]


def render(case, arms, every=2, fps=10):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    goal, scen, title = CASES[case]
    runs = {a: B.run_case((goal, scen, a, 0, True)) for a in arms}
    import hazard_scenarios as HS
    arcs = json.load(open(B.ARCS))['goals']
    frame = HS.RouteFrame(arcs[goal]['xy'])
    T = max(len(r['trace']) for r in runs.values())
    xs, ys = np.linspace(-55, 35, 300), np.linspace(-8, 8, 54)
    gx, gy = np.meshgrid(xs, ys)
    sdf_fn = RL.SDF.get()
    ref = runs.get('edits', runs[arms[-1]])['trace']

    # the camera follows the action: the actor's route position (or the edits ego + 25 m before
    # the actor exists), smoothed
    cam_s = []
    for k in range(T):
        f = ref[min(k, len(ref) - 1)]
        if f['actor'] is not None:
            sa, _ = frame.project(f['actor'][0], f['actor'][1])
        else:
            sa = frame.project(f['ego'][0], f['ego'][1])[0] + 25
        cam_s.append(sa)
    cam_s = np.convolve(np.pad(cam_s, 10, mode='edge'), np.ones(21) / 21, mode='valid')

    def camera(k):
        s0 = cam_s[min(k, len(cam_s) - 1)] - 10
        x0, y0, h = frame.pose(s0)
        c, s_ = math.cos(h), math.sin(h)
        sdf = sdf_fn(x0 + c * gx - s_ * gy, y0 + s_ * gx + c * gy)
        route = to_local(np.array([frame.pose(q)[:2] for q in np.arange(s0 - 60, s0 + 40, 1.0)]), (x0, y0), h)
        return np.array([x0, y0]), h, sdf, route

    tmp = tempfile.mkdtemp(prefix='film_')
    fig_h = 1.75 * len(arms) + 0.5

    def draw(k, axes):
        spot, h, sdf, route = camera(k)
        for ax, a in zip(axes, arms):
            ax.clear()
            tr = runs[a]['trace']
            f = tr[min(k, len(tr) - 1)]
            ax.imshow((sdf > 0).astype(float), extent=(xs[0], xs[-1], ys[0], ys[-1]), origin='lower',
                      cmap='Greys', vmin=0, vmax=4, aspect='equal', interpolation='nearest')
            ax.plot(route[:, 0], route[:, 1], color='white', lw=1, ls='--')
            ego_hist = to_local(np.array([q['ego'][:2] for q in tr[:k + 1]]), spot, h)
            ax.plot(ego_hist[:, 0], ego_hist[:, 1], color='#90cdf4', lw=1.5)
            if f['actor'] is not None:
                act_hist = to_local(np.array([q['actor'][:2] for q in tr[:k + 1] if q['actor'] is not None]), spot, h)
                ax.plot(act_hist[:, 0], act_hist[:, 1], color='#feb2b2', lw=1.2)
                ax_, ay_, ayaw, L, W, lab = f['actor']
                pb = to_local(box(ax_, ay_, ayaw, L, W), spot, h)
                ax.add_patch(Polygon(pb, closed=True, color='#c026d3' if lab == 7 else '#e53e3e'))
            fo = to_local(f['follow'], spot, h)
            ax.plot(fo[:, 0], fo[:, 1], ':', color='#4a5568', lw=1.5)
            cm = to_local(f['cmd'], spot, h)
            col = MODE_C[f['mode']]
            ax.plot(cm[:, 0], cm[:, 1], '-', color=col, lw=2)
            ex, ey, eyaw, ev = f['ego']
            eb = to_local(box(ex, ey, eyaw, RL.EGO_L, RL.EGO_W, RL.EGO_REAR), spot, h)
            ax.add_patch(Polygon(eb, closed=True, color=col))
            what = f['reason'].replace('_', ' ') if f['mode'] == 'autoware' else f['action']
            label = {'autoware': 'Autoware', 'override': 'override', 'pass': 'keep-going pass'}[f['mode']]
            ax.text(xs[0] + 1, ys[-1] - 0.4, f"{ARM_T[a]}", fontsize=8.5, weight='bold', va='top')
            ax.text(xs[0] + 1, ys[0] + 0.4, f"t {f['t']:4.1f} s   v {ev:4.1f} m/s   {label}: {what}", fontsize=8,
                    va='bottom', color=col)
            ax.set_xlim(xs[0], xs[-1])
            ax.set_ylim(ys[0], ys[-1])
            ax.set_xticks([])
            ax.set_yticks([])

    fig, axes = plt.subplots(len(arms), 1, figsize=(10, fig_h))
    axes = np.atleast_1d(axes)
    fig.suptitle(f'{case}. {title}  ({goal})', fontsize=10)
    fig.subplots_adjust(left=0.01, right=0.99, top=0.94, bottom=0.01, hspace=0.06)
    n = 0
    for k in range(0, T, every):
        draw(k, axes)
        fig.savefig(os.path.join(tmp, f'f{n:05d}.png'), dpi=110)
        n += 1
    plt.close(fig)
    os.makedirs(OUT, exist_ok=True)
    mp4 = os.path.join(OUT, f'{case}.mp4')
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps / every), '-i', os.path.join(tmp, 'f%05d.png'),
                    '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                    '-r', '20', mp4], check=True)
    # strip: 5 moments around the event (first override / closest approach) for every arm
    edits = runs.get('edits', runs[arms[-1]])['trace']
    ev_k = next((i for i, q in enumerate(edits) if q['mode'] != 'autoware'), len(edits) // 2)
    ks = [min(max(0, x), T - 1) for x in (ev_k - 25, ev_k - 3, ev_k + 10, ev_k + 22, ev_k + 40)]
    fig, axs = plt.subplots(len(arms), len(ks), figsize=(3.1 * len(ks), 0.62 * len(arms) + 0.45),
                            gridspec_kw={'hspace': 0.08, 'wspace': 0.04})
    axs = np.atleast_2d(axs) if len(arms) > 1 else axs[None, :]
    for j, k in enumerate(ks):
        draw(k, axs[:, j])
        for ax in axs[:, j]:
            for t_ in ax.texts:
                t_.set_fontsize(5.5)
    fig.suptitle(f'{case}. {title}  ({goal})', fontsize=9, y=0.995)
    fig.subplots_adjust(left=0.005, right=0.995, top=0.9, bottom=0.01)
    png = os.path.join(OUT, f'{case}_strip.png')
    fig.savefig(png, dpi=140)
    plt.close(fig)
    summ = {a: {k: runs[a][k] for k in ('tier', 'collision', 'min_gap_m', 'time_lost_s', 'stops', 'max_lat_m',
                                         'peak_decel', 'actions')} for a in arms}
    json.dump({'case': case, 'goal': goal, 'scenario': scen, 'title': title, 'arms': summ},
              open(os.path.join(OUT, f'{case}.json'), 'w'), indent=1, default=str)
    return mp4, png, summ


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--case', default='A,B,C,D')
    ap.add_argument('--arms', default='stock,levers,edits')
    a = ap.parse_args()
    for c in a.case.split(','):
        mp4, png, summ = render(c, a.arms.split(','))
        print(c, mp4, png)
        for arm, r in summ.items():
            print(f"   {arm:6s} {r['tier']:13s} collision {r['collision']} gap {r['min_gap_m'] and round(r['min_gap_m'], 2)} "
                  f"lost {r['time_lost_s']} s stops {r['stops']} lat {r['max_lat_m']}")


if __name__ == '__main__':
    main()
