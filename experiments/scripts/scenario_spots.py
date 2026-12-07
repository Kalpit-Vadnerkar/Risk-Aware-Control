#!/usr/bin/env python3
"""Candidate places for the step-2 hazard scenarios on each goal's route (2026-12-07).

For each goal in route_arcs.json, walk the planned route (lanelet centrelines, 1 m) and
find:

  stalled     H3, stalled vehicle seen late: the route point `--after-turn` m past the end
              of a reachable turn, with the road straight from 10 m before to 40 m after it,
              no traffic light within 30 m before / 15 m after, no lane change nearby.
              The ego is still in or before the turn when the actor spawns 70 m ahead, so
              buildings hide it until the corner exit.
  lead_brake  H2: a straight run of >= `--straight-m` with no turn, curve, light or lane
              change, where a lead vehicle can cruise and brake.
  cut_in      H1: such a straight run whose route lanelets all have a same-direction
              neighbour (lane-changeable, from the routing graph) on the same side. The
              offset to it is the measured centreline distance.

Every spot is checked against AWSIM's spawn ray (hazard_scenarios.spawn_ground_ok): the
map height at the actor's position must be below the scene's MGRS offset z + 1.33 m.

Output: experiments/configs/scenario_spots.json (read by hazard_director via
hazard_scenarios.resolve_spot) and one map figure per goal in
experiments/analysis/step2/spots/.

Usage (ROS + Autoware sourced, then the venv):
  python3 experiments/scripts/scenario_spots.py                    # all goals
  python3 experiments/scripts/scenario_spots.py --goals goal_007,goal_012 --plot
"""
import argparse
import json
import math
import os
import sys

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import hazard_scenarios as HS  # noqa: E402

ROUTE_ARCS = os.path.join(REPO_DIR, 'experiments', 'configs', 'route_arcs.json')
OUTPUT = os.path.join(REPO_DIR, 'experiments', 'configs', 'scenario_spots.json')
FIG_DIR = os.path.join(REPO_DIR, 'experiments', 'analysis', 'step2', 'spots')
CURV_STRAIGHT = 0.01        # rad/m: max |curvature| (5 m smoothing) for "straight"


def route_curvature(frame, s):
    h = np.unwrap([frame.heading(x) for x in s])
    k = np.gradient(h, s)
    w = 5
    return np.convolve(np.abs(k), np.ones(w) / w, mode='same')


class LaneInfo:
    """Lanelet facts along the route, by map matching every metre (nearest lanelet whose
    heading agrees within 30 deg)."""

    def __init__(self, map_file):
        import lanelet2
        from compute_turn_zones import load_map
        self.L = lanelet2
        self.map = load_map(map_file)
        rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                              lanelet2.traffic_rules.Participants.Vehicle)
        self.graph = lanelet2.routing.RoutingGraph(self.map, rules)

    def _cl(self, ll):
        return np.array([(p.x, p.y, p.z) for p in ll.centerline])

    def match(self, x, y, yaw):
        from lanelet2.core import BasicPoint2d
        best = None
        for d, ll in self.L.geometry.findNearest(self.map.laneletLayer, BasicPoint2d(x, y), 6):
            if d > 0.5 and best is not None:
                break
            cl = self._cl(ll)
            seg = np.diff(cl[:, :2], axis=0)
            i = int(np.argmin(np.hypot(cl[:-1, 0] - x, cl[:-1, 1] - y)))
            hh = math.atan2(seg[i, 1], seg[i, 0])
            if abs((hh - yaw + math.pi) % (2 * math.pi) - math.pi) < math.radians(30):
                if best is None or d < best[0]:
                    best = (d, ll)
        return None if best is None else best[1]

    def above(self, x, y, z, dz=3.0, r=2.0):
        """True if some lanelet within r m (2-D) has its centreline >= dz above z there."""
        from lanelet2.core import BasicPoint2d
        for d, ll in self.L.geometry.findNearest(self.map.laneletLayer, BasicPoint2d(x, y), 12):
            if d > r:
                break
            cl = self._cl(ll)
            i = int(np.argmin(np.hypot(cl[:, 0] - x, cl[:, 1] - y)))
            if cl[i, 2] >= z + dz:
                return True
        return False

    def facts(self, ll, x, y):
        cl = self._cl(ll)
        left = np.array([(p.x, p.y) for p in ll.leftBound])
        right = np.array([(p.x, p.y) for p in ll.rightBound])

        def dist(poly):
            seg = poly[1:] - poly[:-1]
            p = np.array([x, y]) - poly[:-1]
            u = np.clip(np.einsum('ij,ij->i', p, seg) / np.maximum(np.einsum('ij,ij->i', seg, seg), 1e-9), 0, 1)
            return float(np.min(np.hypot(*(p - u[:, None] * seg).T)))
        i = int(np.argmin(np.hypot(cl[:, 0] - x, cl[:, 1] - y)))
        out = {'id': int(ll.id), 'width': dist(left) + dist(right), 'z': float(cl[i, 2])}
        for side, fn in (('left', self.graph.left), ('right', self.graph.right)):
            nb = fn(ll)
            if nb is not None:
                ncl = self._cl(nb)
                d = float(np.min(np.hypot(ncl[:, 0] - x, ncl[:, 1] - y)))
                out[side] = {'id': int(nb.id), 'offset_m': d if side == 'left' else -d}
        return out


def runs(mask):
    """[(i0, i1)] of True runs, inclusive."""
    out, i0 = [], None
    for i, m in enumerate(mask):
        if m and i0 is None:
            i0 = i
        if not m and i0 is not None:
            out.append((i0, i - 1))
            i0 = None
    if i0 is not None:
        out.append((i0, len(mask) - 1))
    return out


def goal_spots(goal, arc, lanes, args):
    f = HS.RouteFrame(arc['xy'])
    s = np.arange(0.0, f.length, 1.0)
    curv = route_curvature(f, s)
    lane = []
    for x in s:
        px, py, yaw = f.pose(x)
        ll = lanes.match(px, py, yaw)
        lane.append(lanes.facts(ll, px, py) if ll is not None else None)
    blocked = np.zeros(len(s), bool)          # turn, curve, light, lane change
    for t in arc['turns']:
        blocked |= (s >= t['s_start'] - 10) & (s <= t['s_end'] + 5)
    for c in arc.get('curved_road_s', []):
        blocked |= (s >= c - 10) & (s <= c + 20)
    for c in arc.get('lane_change_s', []):
        blocked |= (s >= c - 30) & (s <= c + 30)
    tl = np.array(arc.get('tl_s', []), float)
    near_tl = np.zeros(len(s), bool)
    for c in tl:
        near_tl |= (s >= c - 40) & (s <= c + 10)
    straight = (curv < CURV_STRAIGHT) & ~blocked
    ground = np.array([HS.spawn_ground_ok(l['z']) if l else False for l in lane])   # False also = no lanelet matched
    spots = []

    def lane_ok(i0, i1):
        ok = [lane[i] for i in range(i0, i1 + 1)]
        return all(o is not None and o['width'] >= 2.6 for o in ok)

    # H3 stalled: past each reachable turn
    for t in arc['turns']:
        if not t.get('reachable', True):
            continue
        for extra in (args.after_turn, args.after_turn + 10):
            sp = t['s_end'] + extra
            i = int(round(sp))
            if i + 40 >= len(s) or i - 10 < 0:
                continue
            win = slice(i - 10, i + 41)
            tl_bad = np.any((tl >= sp - 30) & (tl <= sp + 15))
            if np.all(curv[win] < CURV_STRAIGHT * 1.5) and not tl_bad and lane_ok(i - 10, i + 40) \
                    and ground[i]:
                l = lane[i]
                spots.append({'kind': 'stalled', 'name': f"stalled_t{t['idx']}", 's': float(sp),
                              'turn_idx': t['idx'], 'turn_s_end': t['s_end'], 'lane_id': l['id'],
                              'lane_width_m': round(l['width'], 2), 'z': round(l['z'], 2),
                              'spawn_ok': bool(ground[i])})
                break
    # H2 / H1: clear straights
    clear = straight & ~near_tl
    k = 0
    for i0, i1 in runs(clear):
        if i1 - i0 < args.straight_m or not lane_ok(i0, i1) or not ground[i0:i1 + 1].all():
            continue
        k += 1
        base = {'s': float(s[i0]), 's_end': float(s[i1]), 'length_m': float(i1 - i0),
                'lane_width_m': round(float(np.median([lane[i]['width'] for i in range(i0, i1 + 1)])), 2)}
        spots.append({'kind': 'lead_brake', 'name': f'lead_brake_{k}', **base})

    # H1: clear straight with a same-direction neighbour on one side for >= cut_in_m
    k = 0
    for side in ('left', 'right'):
        has = np.array([bool(l) and side in l for l in lane])
        for i0, i1 in runs(clear & has & ground):
            if i1 - i0 < args.cut_in_m or not lane_ok(i0, i1):
                continue
            offs = [lane[i][side]['offset_m'] for i in range(i0, i1 + 1)]
            if np.ptp(offs) > 0.5:
                continue
            k += 1
            spots.append({'kind': 'cut_in', 'name': f'cut_in_{k}_{side}', 's': float(s[i0]),
                          's_end': float(s[i1]), 'length_m': float(i1 - i0),
                          'lane_width_m': round(float(np.median([lane[i]['width'] for i in range(i0, i1 + 1)])), 2),
                          'adjacent_side': side, 'adjacent_offset_m': round(float(np.median(offs)), 2)})
    for sp in spots:
        i = int(round(sp['s']))
        sp['z'] = round(lane[i]['z'], 2)
        # AWSIM casts the spawn ray down from a fixed height (Unity y 1.33 = map z 43.8): under
        # a bridge it would land the actor on the deck. Flag any lanelet passing >= 3 m above.
        px, py, _ = f.pose(sp['s'])
        sp['overpass_above'] = lanes.above(px, py, lane[i]['z'])
    summary = {'length_m': round(f.length, 1), 'straight_clear_m': int(clear.sum()),
               'unmatched_or_no_ground_m': int((~ground).sum()),
               'z_range': [round(min(l['z'] for l in lane if l), 2), round(max(l['z'] for l in lane if l), 2)],
               'two_lane_m': int(sum(1 for l in lane if l and ('left' in l or 'right' in l)))}
    return spots, summary, (f, s, clear, ground)


def plot(goal, arc, spots, aux, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    f, s, clear, ground = aux
    xy = np.array([f.pose(x)[:2] for x in s])
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.plot(xy[:, 0], xy[:, 1], color='0.7', lw=3, label='route')
    ax.scatter(xy[clear, 0], xy[clear, 1], s=2, color='tab:blue', label='clear straight')
    if (~ground).any():
        ax.scatter(xy[~ground, 0], xy[~ground, 1], s=4, color='tab:red', label='spawn ray misses ground')
    ax.plot(*xy[0], 'go', label='start')
    col = {'stalled': 'tab:orange', 'lead_brake': 'tab:green', 'cut_in': 'tab:purple'}
    for sp in spots:
        x, y, _ = f.pose(sp['s'])
        ax.plot(x, y, 'o', color=col[sp['kind']], ms=8)
        ax.annotate(sp['name'], (x, y), fontsize=7, xytext=(4, 4), textcoords='offset points')
    ax.set_aspect('equal')
    ax.set_title(f'{goal}: step-2 scenario spots')
    ax.legend(fontsize=7, loc='best')
    fig.tight_layout()
    os.makedirs(out_dir, exist_ok=True)
    fig.savefig(os.path.join(out_dir, f'{goal}.png'), dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--goals', default=None)
    ap.add_argument('--map-file', default=None)
    ap.add_argument('--after-turn', type=float, default=25.0, help='H3 spot, metres past the turn end')
    ap.add_argument('--straight-m', type=float, default=100.0, help='H2 minimum clear straight')
    ap.add_argument('--cut-in-m', type=float, default=80.0, help='H1 minimum clear straight with a neighbour lane')
    ap.add_argument('--plot', action='store_true')
    ap.add_argument('--out', default=OUTPUT)
    args = ap.parse_args()
    from compute_turn_zones import DEFAULT_MAP_FILE
    arcs = json.load(open(ROUTE_ARCS))
    goals = args.goals.split(',') if args.goals else sorted(arcs['goals'])
    lanes = LaneInfo(args.map_file or DEFAULT_MAP_FILE)
    out = {'source': 'scenario_spots.py', 'route_arcs_turn_zones_sha256': arcs.get('turn_zones_sha256'),
           'params': {'after_turn_m': args.after_turn, 'straight_m': args.straight_m, 'cut_in_m': args.cut_in_m,
                      'curv_straight': CURV_STRAIGHT, 'mgrs_offset': HS.NISHISHINJUKU_MGRS_OFFSET},
           'goals': {}}
    if os.path.exists(args.out) and args.goals:
        out['goals'] = json.load(open(args.out)).get('goals', {})
    print(f"{'goal':<9} {'len':>5} {'clear':>5} {'2lane':>5} {'z range':>14} {'noray':>5}  spots")
    for g in goals:
        arc = arcs['goals'][g]
        spots, summ, aux = goal_spots(g, arc, lanes, args)
        out['goals'][g] = {'summary': summ, 'spots': spots}
        kinds = {k: sum(1 for x in spots if x['kind'] == k) for k in ('stalled', 'lead_brake', 'cut_in')}
        print(f"{g:<9} {summ['length_m']:>5.0f} {summ['straight_clear_m']:>5} {summ['two_lane_m']:>5} "
              f"{str(summ['z_range']):>14} {summ['unmatched_or_no_ground_m']:>5}  {kinds}")
        if args.plot:
            plot(g, arc, spots, aux, FIG_DIR)
    with open(args.out, 'w') as fh:
        json.dump(out, fh, indent=1)
    print(f'wrote {args.out}')


if __name__ == '__main__':
    main()
