#!/usr/bin/env python3
"""Map geometry for top-down renders without ROS (2026-12-08).

Reads the lanelet2 map once (MGRS projector, as Autoware does) and writes, for the whole map:
  roads       road-lanelet polygons (left bound + reversed right bound)
  lines       every lanelet bound once: kind 'solid' | 'dashed' | 'virtual' (not drawn); plus the
              road_border ('border'), line_thick ('solid') and pedestrian_marking ('zebra') linestrings
  crosswalks  crosswalk-lanelet polygons
  stop_lines  stop-line linestrings
  lights      traffic-light heads: midpoint and facing direction of each head linestring
Used by plot_risk_bench_film.py (load_render_map). Needs ROS + the venv:

  source /opt/ros/humble/setup.bash && source ../autoware/install/setup.bash && source .venv/bin/activate
  python3 experiments/scripts/build_map_render_cache.py
Output: experiments/analysis/map_render.pkl (pickled lists; a few MB)
"""
import os
import pickle
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [HERE, os.path.join(REPO, 'experiments', 'lib')]
OUT = os.path.join(REPO, 'experiments', 'analysis', 'map_render.pkl')


def attr(x, k, d=''):
    try:
        return x.attributes[k]
    except Exception:
        return d


def main():
    import plotting as P
    from compute_turn_zones import DEFAULT_MAP_FILE
    m = P.load_map(DEFAULT_MAP_FILE)
    roads, crosswalks, lines, seen = [], [], [], set()
    for ll in m.laneletLayer:
        sub = attr(ll, 'subtype')
        poly = np.array(P.lanelet_polygon_xy(ll), np.float32)
        if sub == 'crosswalk':
            crosswalks.append(poly)
            continue
        if sub not in ('road', '', 'road_shoulder'):
            continue
        roads.append(poly)
        for b in (ll.leftBound, ll.rightBound):
            if b.id in seen:
                continue
            seen.add(b.id)
            t, st = attr(b, 'type'), attr(b, 'subtype')
            kind = ('border' if t in ('road_border', 'curbstone') else
                    'virtual' if t == 'virtual' or t == '' else
                    'dashed' if st == 'dashed' else 'solid')
            lines.append((kind, np.array([(p.x, p.y) for p in b], np.float32)))
    stops, lights = [], []
    for ls in m.lineStringLayer:
        if attr(ls, 'type') in ('road_border', 'line_thick', 'pedestrian_marking'):
            kind = {'road_border': 'border', 'line_thick': 'solid', 'pedestrian_marking': 'zebra'}[attr(ls, 'type')]
            lines.append((kind, np.array([(p.x, p.y) for p in ls], np.float32)))
        if attr(ls, 'type') == 'stop_line':
            stops.append(np.array([(p.x, p.y) for p in ls], np.float32))
        if attr(ls, 'type') == 'traffic_light':
            xy = np.array([(p.x, p.y) for p in ls], np.float32)
            if len(xy) >= 2:
                d = xy[-1] - xy[0]
                lights.append((xy.mean(0), float(np.arctan2(d[1], d[0]))))
    pickle.dump({'roads': roads, 'lines': lines, 'crosswalks': crosswalks, 'stop_lines': stops,
                 'lights': lights}, open(OUT, 'wb'))
    print(f'{OUT}: {len(roads)} roads, {len(lines)} lines '
          f'({sum(k == "dashed" for k, _ in lines)} dashed, {sum(k == "border" for k, _ in lines)} border), '
          f'{len(crosswalks)} crosswalks, {len(stops)} stop lines, {len(lights)} lights')


if __name__ == '__main__':
    main()
