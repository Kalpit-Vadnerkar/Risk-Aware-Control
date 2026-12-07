#!/usr/bin/env python3
"""Tests for experiments/lib/onset_gates.py on synthetic drives (no ROS).

  python3 -m pytest -q experiments/scripts/test_onset_gates.py
"""
import math
import os
import sys

import numpy as np
import pytest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))
import onset_gates as G  # noqa: E402


def l_route():
    """500 m east, then a 90 deg left turn (s 500..530), then 300 m north."""
    xy = [(float(i), 0.0) for i in range(500)]
    for k in range(31):
        a = k / 30 * math.pi / 2
        xy.append((500 + 19.1 * math.sin(a), 19.1 * (1 - math.cos(a))))
    x_end, y_end = xy[-1]
    xy += [(x_end, y_end + i) for i in range(1, 300)]
    # resample to exactly 1 m
    P = np.array(xy)
    s = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    grid = np.arange(0, s[-1], 1.0)
    R = np.stack([np.interp(grid, s, P[:, 0]), np.interp(grid, s, P[:, 1])], 1)
    turns = [{'idx': 0, 's_start': 500.0, 's_end': 530.0, 'reachable': True}]
    return G.RouteGeometry(R, 1.0, turns)


def drive(gate, geom, v_of_s, dt=0.05, steer_of_s=None, until_s=None, stop_of_s=None):
    """Drive along the route with speed profile v_of_s(s). Returns firing times
    and the s at each firing."""
    s, t, fires, prev = 0.0, 0.0, [], 0
    latest = {'stop': None}
    gate.planned_stop = lambda: latest['stop']
    until_s = until_s or geom.length_m - 2
    while s < until_s:
        v = v_of_s(s)
        x, y = np.interp(s, np.arange(len(geom.xy)), geom.xy[:, 0]), np.interp(s, np.arange(len(geom.xy)), geom.xy[:, 1])
        if stop_of_s:
            latest['stop'] = stop_of_s(s)
        gate.update_velocity_status(t, v)
        if steer_of_s:
            gate.update_steering(t, steer_of_s(s))
        gate.update_pose(t, x, y)
        if gate.fired > prev:
            prev = gate.fired
            fires.append((t, s, dict(gate.snapshot)))
        if v <= 0:
            raise ValueError('drive() needs v > 0 (simulate stops by hand)')
        s += v * dt
        t += dt
    return fires


def test_route_progress_monotone_and_lateral():
    geom = l_route()
    p = G.RouteProgress(geom)
    assert p.update(0.0, 0.5) == pytest.approx(0.0, abs=0.01)
    assert p.update(120.0, 1.0) is not None
    assert p.s == pytest.approx(0.0, abs=0.01)    # 120 m jump is outside the window: s held
    for x in np.arange(0, 450, 2.0):
        p.update(x, 1.5)
    assert p.s == pytest.approx(448.0, abs=0.5) and p.lateral_m == pytest.approx(1.5, abs=0.01)
    p.update(448.0, 30.0)                          # departed the road: s frozen, flagged
    assert p.off_route and p.s == pytest.approx(448.0, abs=0.5)


@pytest.mark.parametrize('ttt', [3.0, 6.0, 12.0])
def test_time_to_turn_fires_once_at_target(ttt):
    geom = l_route()
    g = G.OnsetGate({'mode': 'time_to_turn', 'ttt_s': ttt}, geom)
    fires = drive(g, geom, lambda s: 10.0)
    assert len(fires) == 1
    _, s, snap = fires[0]
    assert snap['ttt_s'] == pytest.approx(ttt, abs=0.06)
    assert s == pytest.approx(500 - 10 * ttt, abs=0.6)
    assert snap['target_turn'] == 0


def test_time_to_turn_skips_turn_when_window_missed():
    """Stopped 15 m before the turn (red light), then pulls away at 3 m/s:
    ttt goes from inf straight to 5 s < ttt_s - tol, so this turn is skipped
    rather than armed late; a normal approach arms at the target."""
    geom = l_route()
    g = G.OnsetGate({'mode': 'time_to_turn', 'ttt_s': 12.0, 'tol_s': 1.5}, geom)
    for k, x in enumerate(np.arange(0, 486, 1.0)):     # roll up with speed 0 reported: ttt = inf
        g.update_velocity_status(k * 0.1, 0.0)
        g.update_pose(k * 0.1, x, 0.0)
    for t in np.arange(0, 20, 0.05):                    # stopped: ttt = inf
        g.update_velocity_status(100 + t, 0.0)
        g.update_pose(100 + t, 485.0, 0.0)
    assert g.fired == 0 and 0 not in g._used_turns
    for t in np.arange(0, 2, 0.05):                     # pulls away: 15 m at 3 m/s = 5 s
        g.update_velocity_status(200 + t, 3.0)
        g.update_pose(200 + t, 485.0, 0.0)
    assert g.fired == 0 and 0 in g._used_turns
    g2 = G.OnsetGate({'mode': 'time_to_turn', 'ttt_s': 12.0, 'tol_s': 1.5}, geom)
    assert len(drive(g2, geom, lambda s: 10.0, until_s=480)) == 1


def test_none_within_conservative_and_release():
    geom = l_route()
    g = G.OnsetGate({'mode': 'none_within', 'none_s': 20.0}, geom)
    fires = drive(g, geom, lambda s: min(11.0, 2 + s / 5), until_s=520)
    assert len(fires) == 1
    _, s, snap = fires[0]
    assert snap['dist_to_turn_m'] / 11.11 >= 20.0 - 1e-6
    # release: before_turn ends the window 30 m / 8 s before the turn
    g2 = G.OnsetGate({'mode': 'none_within'}, geom)
    drive(g2, geom, lambda s: 10.0, until_s=400)
    assert g2.end_reached('before_turn', None) is None
    drive(g2, geom, lambda s: 10.0, until_s=425)   # continues from 0 but progress keeps the max
    g3 = G.OnsetGate({'mode': 'none_within'}, geom)
    drive(g3, geom, lambda s: 10.0, until_s=421)
    assert g3.end_reached('before_turn', None) == 'before_turn'   # 79 m at 10 m/s < 8 s


def test_none_within_clear_of_lights_and_curves():
    """clear_of ["turn", "curve", "tl"] (2026-11-29): a light at s 450 (approach
    from 405) and a curve at s 150 count as features; the default stays turns only."""
    base = l_route()
    geom = G.RouteGeometry(base.xy, 1.0, base.turns, curved_s=[150.0], tl_s=[450.0])
    assert [h['kind'] for h in geom.hazards] == ['curve', 'tl', 'turn']
    cfg = {'mode': 'none_within', 'none_s': 15.0, 'clear_of': ['turn', 'curve', 'tl']}
    # before the curve (140..170) only 140 m is clear (< 15 s * 11.11 = 167 m); the
    # light approach 405..455 leaves 170..405 clear (235 m), so one firing in it
    fires = drive(G.OnsetGate(cfg, geom), geom, lambda s: 10.0, until_s=480)
    assert len(fires) == 1
    _, s_fire, snap = fires[0]
    assert 170.0 <= s_fire <= 405.0 - 15.0 * 11.11 + 1.0
    assert snap['next_hazard'] == 'tl'
    g = G.OnsetGate(cfg, geom)
    drive(g, geom, lambda s: 10.0, until_s=300)
    assert g.end_reached('before_turn', None) is None
    g = G.OnsetGate(cfg, geom)
    drive(g, geom, lambda s: 10.0, until_s=330)
    assert g.end_reached('before_turn', None) == 'before_tl'     # 75 m at 10 m/s < 8 s
    g = G.OnsetGate(cfg, geom)
    drive(g, geom, lambda s: 10.0, until_s=420)
    assert g.end_reached('before_turn', None) == 'in_tl'
    # default clear_of: the light and curve are ignored, exactly as before
    g = G.OnsetGate({'mode': 'none_within'}, geom)
    drive(g, geom, lambda s: 10.0, until_s=330)
    assert g.end_reached('before_turn', None) is None
    with pytest.raises(ValueError):
        G.gate_config({'mode': 'none_within', 'clear_of': ['tl']})
    with pytest.raises(ValueError):
        G.gate_config({'mode': 'none_within', 'clear_of': ['turn', 'npc']})


def test_route_arcs_has_tl_positions():
    arcs = G.load_route_arcs(['goal_007', 'goal_012'])
    assert [h['s'] for h in arcs['goal_007'].hazards if h['kind'] == 'tl'] == [48.0, 268.0, 628.0, 827.0]
    assert any(h['kind'] == 'curve' for h in arcs['goal_007'].hazards)


def test_turn_end():
    geom = l_route()
    g = G.OnsetGate({'mode': 'time_to_turn', 'ttt_s': 6.0}, geom)
    drive(g, geom, lambda s: 10.0, until_s=520)
    assert g.end_reached('turn_end', 0) is None
    g = G.OnsetGate({'mode': 'time_to_turn', 'ttt_s': 6.0}, geom)
    drive(g, geom, lambda s: 10.0, until_s=532)
    assert g.end_reached('turn_end', 0) == 'turn_end'


def test_braking_needs_planned_stop_and_turn_exclusion():
    geom = l_route()

    def v_brake(s):          # cruise, brake hard 200 -> 260 m, stop
        return 10.0 if s < 200 else max(0.0, 10.0 - (s - 200) / 6.0)
    g = G.OnsetGate({'mode': 'braking'}, geom)
    assert drive(g, geom, lambda s: max(v_brake(s), 0.5), until_s=259) == []       # no planned stop
    g = G.OnsetGate({'mode': 'braking'}, geom)
    fires = drive(g, geom, lambda s: max(v_brake(s), 0.5), until_s=259,
                  stop_of_s=lambda s: max(0.0, 262 - s))
    assert len(fires) == 1 and fires[0][2]['planned_stop_m'] <= 40.0 and fires[0][2]['accel_mps2'] < -0.8
    g = G.OnsetGate({'mode': 'braking', 'require_planned_stop': False}, geom)
    assert len(drive(g, geom, lambda s: max(v_brake(s), 0.5), until_s=259)) == 1
    # the same braking 30 m before the turn is the turn stratum, not this one

    def v_turn(s):
        return 10.0 if s < 465 else max(3.0, 10.0 - (s - 465) / 4.0)
    g = G.OnsetGate({'mode': 'braking', 'require_planned_stop': False}, geom)
    assert drive(g, geom, v_turn, until_s=505) == []


def test_curve_entry_edge_and_hysteresis():
    geom = l_route()

    def steer(s):
        return 0.3 * min(1, max(0, (s - 500) / 5)) if s < 530 else 0.0
    g = G.OnsetGate({'mode': 'curve_entry'}, geom)
    fires = drive(g, geom, lambda s: 4.0, steer_of_s=steer, until_s=600)
    assert len(fires) == 1 and 500 < fires[0][1] < 503 and fires[0][2]['in_turn'] == 0
    g = G.OnsetGate({'mode': 'curve_entry', 'where': 'outside_turns'}, geom)
    assert drive(g, geom, lambda s: 4.0, steer_of_s=steer, until_s=600) == []


def test_gate_config_rejects_unknown_mode():
    with pytest.raises(ValueError):
        G.gate_config({'mode': 'tight_turn'})
    assert G.default_end('none_within', 'imu_bias') == 'before_turn'
    assert G.default_end('time_to_turn', 'imu_stuck_at') == 'turn_end'
    assert G.default_end('time_to_turn', 'imu_bias') == 'duration'


def test_planned_stop_distance():
    pts = [(float(i), 0.0, 10.0 if i < 35 else 0.0) for i in range(60)]
    assert G.planned_stop_distance(pts, (10.2, 0.3)) == pytest.approx(25.0)
    assert G.planned_stop_distance([(float(i), 0.0, 5.0) for i in range(10)], (0, 0)) is None


def test_route_arcs_file_matches_turn_zones():
    path = G.DEFAULT_ROUTE_ARCS_FILE
    if not os.path.exists(path):
        pytest.skip('route_arcs.json not generated')
    import hashlib
    import json
    meta = json.load(open(path))
    tz = os.path.join(REPO_DIR, 'experiments', 'configs', 'turn_zones.json')
    assert meta['turn_zones_sha256'] == hashlib.sha256(open(tz, 'rb').read()).hexdigest(), \
        'route_arcs.json is stale: rerun experiments/scripts/compute_route_arcs.py'
    arcs = G.load_route_arcs()
    for gid, geom in arcs.items():
        s = [t['s_start'] for t in geom.turns]
        assert s == sorted(s), gid
        assert all(t['proj_err_m'] < 1.0 for t in geom.turns), gid
