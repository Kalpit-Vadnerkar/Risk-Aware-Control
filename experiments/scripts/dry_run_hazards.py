#!/usr/bin/env python3
"""Dry run of the step-2 scenarios on recorded nominal drives (2026-12-07). No AWSIM.

Feeds each nominal trial's ground-truth ego trajectory (goal_007 / goal_012) through
hazard_scenarios exactly as hazard_director.py does live, for every `s2_*` campaign in
campaigns.yaml, and reports per trial:

  - whether and where the actor spawns (ego arc length, distance, time to arrival, speed);
  - for stalled / lead_brake / cut_in: the ego's lateral offset from the route polyline at
    the actor's position (the actor is placed relative to route_arcs.json's polyline, so a
    large offset here means it would not be in the lane the car drives);
  - the open-loop ("blind ego", the recording does not react) consequence label from
    hazard_metrics: a centred stalled car must collide, an offset one beside the lane must not.

The ego trajectories are read once from the bags (GT topic only) and cached in
experiments/analysis/step2/gt_cache/. Output: experiments/analysis/step2/dry_run.md.

  python3 experiments/scripts/dry_run_hazards.py                # ROS sourced (first run reads bags)
"""
import argparse
import math
import os
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]
import config  # noqa: E402
import hazard_metrics as HM  # noqa: E402
import hazard_scenarios as HS  # noqa: E402

OUT_DIR = os.path.join(REPO_DIR, 'experiments', 'analysis', 'step2')
CACHE = os.path.join(OUT_DIR, 'gt_cache')
GT_TOPIC = '/awsim/ground_truth/localization/kinematic_state'
SPOTS = os.path.join(REPO_DIR, 'experiments', 'configs', 'scenario_spots.json')
ARCS = os.path.join(REPO_DIR, 'experiments', 'configs', 'route_arcs.json')


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ego_track(trial_dir):
    key = os.path.basename(os.path.dirname(trial_dir)) + '__' + os.path.basename(trial_dir)
    f = os.path.join(CACHE, key + '.npy')
    if os.path.exists(f):
        return np.load(f)
    import bag_access as BA
    rows = []
    for _, m, _t in BA.iter_messages(os.path.join(trial_dir, 'rosbag'), topics=[GT_TOPIC]):
        p = m.pose.pose
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.position.x, p.position.y,
                     _yaw(p.orientation), m.twist.twist.linear.x))
    a = np.array(rows)
    os.makedirs(CACHE, exist_ok=True)
    np.save(f, a)
    return a


def nominal_trials(goal, n):
    base = os.path.join(REPO_DIR, 'experiments', 'data', 'nominal', goal)
    ts = sorted(d for d in os.listdir(base) if d.startswith('t'))
    return [os.path.join(base, d) for d in ts if os.path.exists(os.path.join(base, d, 'rosbag', 'metadata.yaml'))][:n]


def run_one(cfg, frame, ego, spots, goal, stride=2):
    cfg = HS.resolve_spot(cfg, goal, spots)
    sc = HS.make_scenario(cfg, frame)
    prog = HS.Progress(frame)
    actor, ego_d_at_actor, events = [], [], []
    for k in range(0, len(ego), stride):
        t, x, y, yaw, v = ego[k]
        s, d = prog.update(x, y)
        events += sc.step(t, s, d, v)
        gt = sc.ground_truth(t)
        if gt:
            actor.append([t, gt['x'], gt['y'], gt['yaw'], gt['vx'], gt['vy']])
            if abs(s - gt['s']) < 6.0:
                ego_d_at_actor.append(d)
        if sc.phase == 'done':
            break
    return cfg, sc, np.array(actor), ego_d_at_actor, events


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goals', default='goal_007,goal_012')
    ap.add_argument('--trials', type=int, default=3)
    args = ap.parse_args()
    import json
    arcs = json.load(open(ARCS))['goals']
    spots = json.load(open(SPOTS))
    camps = {n: c for n, c in config.load_campaigns().items() if n.startswith('s2_') and c.scenario}
    lines = ['# Step-2 scenarios: dry run on recorded nominal drives', '',
             'Open loop: the recorded ego does not react, so the label is what a blind ego would get. '
             '`ego |d|` = the ego\'s lateral distance from the route polyline (the actor\'s reference) '
             'while it passes the actor\'s position; `tta` = time to arrive at the actor at spawn.', '',
             '| campaign | goal | trial | spawned | ego s at spawn | dist m | tta s | v m/s | ego abs(d) at actor m | end | open-loop tier | min gap m |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    worst = []
    for goal in args.goals.split(','):
        frame = HS.RouteFrame(arcs[goal]['xy'])
        for td in nominal_trials(goal, args.trials):
            ego = ego_track(td)
            mv = np.r_[True, np.hypot(np.diff(ego[:, 1]), np.diff(ego[:, 2])) > 0.005]
            ego = ego[mv]
            for name, c in camps.items():
                if goal not in c.goals:
                    continue
                try:
                    cfg, sc, actor, dd, ev = run_one(c.scenario, frame, ego, spots, goal)
                except ValueError as exc:
                    lines.append(f'| {name} | {goal} | {os.path.basename(td)[:2]} | config error: {exc} |||||||||')
                    continue
                tr = sc.trigger
                lab = HM.label_trial(ego, actor, sc.shape) if len(actor) else {'tier': '-', 'min_gap_m': None}
                gap_s = '' if lab.get('min_gap_m') is None else '%.2f' % lab['min_gap_m']
                dmax = max((abs(x) for x in dd), default=float('nan'))
                worst.append((dmax, name, goal))
                lines.append(
                    f"| {name} | {goal} | {os.path.basename(td)[:2]} | {'yes' if sc.t_spawn is not None else 'NO'} | "
                    f"{tr.get('ego_s', float('nan')):.0f} | {tr.get('dist_m', tr.get('gap_m', float('nan'))):.0f} | "
                    f"{(tr.get('tta_s') or float('nan')):.1f} | {tr.get('ego_v', float('nan')):.1f} | {dmax:.2f} | "
                    f"{sc.end_reason} | {lab['tier']} | "
                    f"{gap_s} |")
    os.makedirs(OUT_DIR, exist_ok=True)
    out = os.path.join(OUT_DIR, 'dry_run.md')
    open(out, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    print(f'\nwrote {out}')


if __name__ == '__main__':
    main()
