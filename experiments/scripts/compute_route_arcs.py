#!/usr/bin/env python3
"""Arc-length route polylines for the time-to-turn onset gates (2026-11-28).

For each goal: the planned route (the /planning/mission_planning/route
message in one nominal bag whose goal matches, same as compute_turn_zones.py)
as a centerline resampled every --step-m metres, and every turn of
turn_zones.json projected onto it (s_start = entry, s_end = end), in route
order. turn_zones.json is read, never rewritten, so the IMU zone gating that
existing campaigns use is untouched; the file's sha256 is stored so a stale
route_arcs.json is detectable (onset_gates / the dry run warn on mismatch).

Also prints per-goal route stats used to pick test goals: length, reachable
turns, longest straight between turns (curved-road zones count as breaks).

Output: experiments/configs/route_arcs.json, read by experiments/lib/onset_gates.py.

Usage (ROS + Autoware sourced, then the venv):
  python3 experiments/scripts/compute_route_arcs.py            # all goals in turn_zones.json
  python3 experiments/scripts/compute_route_arcs.py --goals goal_007,goal_012
"""
import argparse
import hashlib
import json
import math
import os
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

from compute_turn_zones import (  # noqa: E402
    DEFAULT_GOALS_FILE, DEFAULT_MAP_FILE, ROUTE_GOAL_MATCH_TOL_M, ROUTE_TOPIC,
    build_route_polyline, find_first_bag, load_map, resample_by_arc_length,
)

TURN_ZONES_FILE = os.path.join(REPO_DIR, 'experiments', 'configs', 'turn_zones.json')
OUTPUT = os.path.join(REPO_DIR, 'experiments', 'configs', 'route_arcs.json')
TL_ZONES_FILE = os.path.join(REPO_DIR, 'experiments', 'configs', 'tl_zones.json')
TL_MATCH_M = 15.0     # a light whose position is farther than this from the route is not on it


def tl_arc_positions(xy, step_m, tl_goal):
    """Route arc length of each traffic light in tl_zones.json for this goal
    (nearest route point, kept if within TL_MATCH_M). Added 2026-11-29 for the
    onset gates' clear_of ["tl"] (onset_gates.py)."""
    xy = np.asarray(xy, dtype=float)
    out = []
    for z in (tl_goal or {}).get('tl_zones', []):
        d = np.hypot(xy[:, 0] - z['x'], xy[:, 1] - z['y'])
        i = int(d.argmin())
        if d[i] <= TL_MATCH_M:
            out.append(round(i * step_m, 1))
    return sorted(out)


def add_tl_only(path):
    """Add tl_s to an existing route_arcs.json without the bags or the map."""
    data = json.load(open(path))
    tl = json.load(open(TL_ZONES_FILE))
    tl = tl.get('goals', tl)
    for gid, g in data['goals'].items():
        g['tl_s'] = tl_arc_positions(g['xy'], data.get('step_m', 1.0), tl.get(gid))
        print(gid, 'tl_s', g['tl_s'])
    data['tl_zones_sha256'] = hashlib.sha256(open(TL_ZONES_FILE, 'rb').read()).hexdigest()
    with open(path, 'w') as f:
        json.dump(data, f)
    print(f'Updated {path}')


def read_route_ids_filtered(bag_dir, goal_xy, tol=ROUTE_GOAL_MATCH_TOL_M):
    """compute_turn_zones.read_route_ids with a topic filter (it reads every
    message of a multi-GB bag; this reads only the route topic)."""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from autoware_planning_msgs.msg import LaneletRoute
    r = SequentialReader()
    r.open(StorageOptions(uri=bag_dir, storage_id=''), ConverterOptions('', ''))
    r.set_filter(StorageFilter(topics=[ROUTE_TOPIC]))
    best = None
    while r.has_next():
        _, data, _ = r.read_next()
        msg = deserialize_message(data, LaneletRoute)
        if math.hypot(msg.goal_pose.position.x - goal_xy[0], msg.goal_pose.position.y - goal_xy[1]) <= tol:
            best = [seg.preferred_primitive.id for seg in msg.segments]
    return best


def project_sequential(xy, step, pts, s_from=0.0):
    """Arc length of each point, searching forward from the previous one."""
    out = []
    s_prev = s_from
    for (x, y) in pts:
        i0 = max(0, int((s_prev - 5.0) / step))
        P = xy[i0:]
        d = np.hypot(P[:, 0] - x, P[:, 1] - y)
        j = int(np.argmin(d))
        s = (i0 + j) * step
        out.append((s, float(d[j])))
        s_prev = s
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goals', default=None, help='comma-separated (default: every goal in turn_zones.json)')
    ap.add_argument('--nominal-campaign', default='nominal')
    ap.add_argument('--step-m', type=float, default=1.0)
    ap.add_argument('--output', default=OUTPUT)
    ap.add_argument('--add-tl-only', action='store_true',
                    help='only add tl_s (traffic-light arc positions) to the existing --output file')
    a = ap.parse_args()
    if a.add_tl_only:
        add_tl_only(a.output)
        return

    tz_bytes = open(TURN_ZONES_FILE, 'rb').read()
    tz = json.loads(tz_bytes)
    goals = a.goals.split(',') if a.goals else sorted(tz['goals'])
    goals_by_id = {g['id']: g for g in json.load(open(DEFAULT_GOALS_FILE))['goals']}
    map_data = load_map(DEFAULT_MAP_FILE)
    tl_all = json.load(open(TL_ZONES_FILE))
    tl_all = tl_all.get('goals', tl_all)

    result, rows = {}, []
    for gid in goals:
        bag = find_first_bag(a.nominal_campaign, gid)
        z = tz['goals'].get(gid)
        if bag is None or z is None:
            print(f'{gid}: no nominal bag or no turn_zones entry, skipped', file=sys.stderr)
            continue
        g = goals_by_id[gid]['goal']
        ids = read_route_ids_filtered(bag, (g['position']['x'], g['position']['y']))
        if ids is None:
            print(f'{gid}: no matching route message in {bag}, skipped', file=sys.stderr)
            continue
        res = resample_by_arc_length(build_route_polyline(map_data, ids), a.step_m)
        xy = np.array([(p[0], p[1]) for p in res])
        turns, s_prev, worst = [], 0.0, 0.0
        for i, t in enumerate(z.get('turn_zones', [])):
            (s0, d0), (s1, d1) = project_sequential(xy, a.step_m, [(t['x'], t['y']), (t['end_x'], t['end_y'])], s_prev)
            worst = max(worst, d0, d1)
            turns.append({'idx': i, 's_start': round(s0, 1), 's_end': round(max(s1, s0 + 1.0), 1),
                          'x': t['x'], 'y': t['y'], 'reachable': t.get('reachable', True),
                          'proj_err_m': round(max(d0, d1), 2)})
            s_prev = s0
        curved = [round(s, 1) for s, _ in project_sequential(
            xy, a.step_m, [(c['x'], c['y']) for c in z.get('curved_road_zones', [])])]
        lanechg = [round(s, 1) for s, _ in project_sequential(
            xy, a.step_m, [(c['x'], c['y']) for c in z.get('lane_change_zones', [])])]
        length = (len(xy) - 1) * a.step_m
        breaks = sorted([(t['s_start'], t['s_end']) for t in turns] + [(s, s + 20.0) for s in curved])
        edges, last = [], 0.0
        for b0, b1 in breaks:
            edges.append(b0 - last)
            last = max(last, b1)
        edges.append(length - last)
        result[gid] = {'xy': [[round(float(x), 2), round(float(y), 2)] for x, y in xy], 'turns': turns,
                       'curved_road_s': curved, 'lane_change_s': lanechg, 'length_m': round(length, 1),
                       'tl_s': tl_arc_positions(xy, a.step_m, tl_all.get(gid))}
        n_reach = sum(t['reachable'] for t in turns)
        rows.append((gid, length, len(turns), n_reach, max(edges), len(curved), len(lanechg), worst))

    with open(a.output, 'w') as f:
        json.dump({'step_m': a.step_m, 'source': 'planned route (nominal bag) + turn_zones.json',
                   'source_campaign': a.nominal_campaign,
                   'turn_zones_sha256': hashlib.sha256(tz_bytes).hexdigest(),
                   'tl_zones_sha256': hashlib.sha256(open(TL_ZONES_FILE, 'rb').read()).hexdigest(), 'goals': result}, f)
    print(f"{'goal':<9} {'len_m':>6} {'turns':>5} {'reach':>5} {'max_straight_m':>14} {'curved':>6} {'lanechg':>7} {'proj_err_m':>10}")
    for r in rows:
        print(f'{r[0]:<9} {r[1]:6.0f} {r[2]:5d} {r[3]:5d} {r[4]:14.0f} {r[5]:6d} {r[6]:7d} {r[7]:10.2f}')
    print(f'\nWrote {a.output}')


if __name__ == '__main__':
    main()
