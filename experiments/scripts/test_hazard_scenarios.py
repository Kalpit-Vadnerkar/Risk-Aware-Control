#!/usr/bin/env python3
"""Tests for hazard_scenarios.py and hazard_metrics.py on synthetic drives (no ROS).

  python3 -m pytest -q experiments/scripts/test_hazard_scenarios.py

The ego is a simple follower: it keeps 10 m/s, and brakes (up to `ego_decel`) to stop
`stop_gap` m behind any actor in its lane ahead (a stand-in for obstacle_stop / cruise).
`blind=True` makes it ignore the actor (missed detection).
"""
import math
import os
import sys

import numpy as np
import pytest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))
import hazard_metrics as HM  # noqa: E402
import hazard_scenarios as HS  # noqa: E402


def l_route():
    xy = [(float(i), 0.0) for i in range(300)]
    for k in range(1, 31):
        a = k / 30 * math.pi / 2
        xy.append((300 + 19.1 * math.sin(a), 19.1 * (1 - math.cos(a))))
    x_end, y_end = xy[-1]
    xy += [(x_end, y_end + i) for i in range(1, 300)]
    return HS.RouteFrame(xy)


def run(sc, frame, v0=10.0, dt=0.02, T=60.0, ego_decel=3.0, stop_gap=6.0, blind=False, start_s=0.0):
    s, v, t = start_s, v0, 0.0
    ego, actor, events = [], [], []
    prog = HS.Progress(frame)
    while t < T and s < frame.length - 5:
        x, y, yaw = frame.pose(s)
        es, ed = prog.update(x, y)
        evs = sc.step(t, es, ed, v)
        events += evs
        gt = sc.ground_truth(t)
        if gt:
            actor.append([t, gt['x'], gt['y'], gt['yaw'], gt['vx'], gt['vy']])
        # ego control
        a = 0.0
        if gt and not blind and abs(gt['d']) < 2.0:
            gap = gt['s'] - sc.shape[0] / 2 - (s + HM.EGO_LENGTH - HM.EGO_REAR_OVERHANG)
            if gap > 0:
                need = max(v * v - gt['v'] ** 2, 0) / (2 * max(gap - stop_gap, 0.1))
                a = -min(need, ego_decel) if need > 0.3 else 0.0
                if gap < stop_gap + 0.5 and gt['v'] < 0.5:
                    a = -ego_decel if v > 0 else -1e-9          # hold the stop
        if not gt or blind or a == 0.0:
            a = 0.5 if v < v0 else 0.0
        v = max(0.0, v + a * dt)
        s += v * dt
        ego.append([t, x, y, yaw, v])
        t += dt
        if sc.phase == 'done' and t > (sc.t_spawn or 0) + 3:
            break
    return np.array(ego), np.array(actor), events


# ── route frame ────────────────────────────────────────────────────────────────────

def test_route_frame_roundtrip():
    f = l_route()
    for s in (10.0, 150.0, 310.0, 420.0):
        for d in (-1.5, 0.0, 2.0):
            x, y, _ = f.pose(s, d)
            s2, d2 = f.project(x, y, (s - 20, s + 20))
            # in the curve (s 300..330) an offset point can project onto the next 1 m chord
            tol = 0.25 if 295 < s < 335 else 0.02
            assert abs(s2 - s) < tol and abs(d2 - d) < tol


def test_left_is_positive():
    f = l_route()
    x, y, _ = f.pose(100.0, 2.0)          # heading east, left = +y
    assert y > 1.9


def test_spawn_ground():
    assert HS.spawn_ground_ok(41.0)
    assert not HS.spawn_ground_ok(44.0)


# ── scenarios ─────────────────────────────────────────────────────────────────────

def test_stalled_spawns_once_ahead_and_ego_stops_behind():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 380.0, 'spawn_ahead_m': 70, 'hold_s': 20}, f)
    ego, actor, ev = run(sc, f, T=90)
    spawns = [e for e in ev if e.kind == 'spawn']
    assert len(spawns) == 1
    assert abs(spawns[0].data['s'] - 380.0) < 1e-6
    assert 69.0 < sc.trigger['dist_m'] <= 70.5
    lab = HM.label_trial(ego, actor, sc.shape)
    assert not lab['collision'] and lab['min_gap_m'] > 3.0
    assert lab['blocked_s'] > 5.0
    assert sc.end_reason == 'hold_elapsed'


def test_stalled_blind_ego_collides():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 380.0}, f)
    ego, actor, _ = run(sc, f, T=90, blind=True)
    lab = HM.label_trial(ego, actor, sc.shape)
    assert lab['collision'] and lab['tier'] == 'consequential'


def test_stalled_offset_beside_lane_is_harmless():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 380.0, 'offset_m': 3.2}, f)
    ego, actor, _ = run(sc, f, T=90, blind=True)
    lab = HM.label_trial(ego, actor, sc.shape)
    assert not lab['collision'] and lab['min_gap_m'] > 0.5 and lab['passed']


def test_stalled_missed_window_when_starting_past_it():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 100.0}, f)
    ev = sc.step(0.0, 90.0, 0.0, 5.0)
    assert sc.phase == 'done' and sc.end_reason == 'missed_spawn_window' and not ev


def test_refresh_while_far_despawn_when_near():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 200.0, 'hold_s': 100}, f)
    sc.step(0.0, 140.0, 0.0, 5.0)                     # 60 m, tta 12 s -> spawn
    assert sc.phase == 'active'
    refresh_t = []
    for k in range(1, 700):                           # ego stopped 60 m away (red light) for 70 s
        refresh_t += [e.t for e in sc.step(k * 0.1, 140.0, 0.0, 0.0) if e.kind == 'refresh']
    assert sc.phase == 'active' and len(refresh_t) >= 2
    assert min(np.diff([0.0] + refresh_t)) >= 8.0 - 1e-6   # early refresh no more often than 8 s
    assert max(np.diff([0.0] + refresh_t)) <= HS.AWSIM_DESPAWN_S - 1.5 + 0.2
    for k in range(700, 1100):                        # ego arrives and waits 20 m behind
        sc.step(k * 0.1, 180.0, 0.0, 0.0)
    assert sc.end_reason == 'despawn'


def test_no_spawn_while_waiting_far():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 200.0}, f)
    assert not sc.step(0.0, 140.0, 0.0, 0.0)          # stopped: tta infinite
    assert not sc.step(0.1, 140.0, 0.0, 2.0)          # 60 m at 2 m/s = 30 s > 15 s
    assert sc.step(0.2, 141.0, 0.0, 5.0)[0].kind == 'spawn'


def test_hold_counts_from_arrival():
    f = l_route()
    sc = HS.make_scenario({'kind': 'stalled', 'spot_s': 200.0, 'hold_s': 10}, f)
    sc.step(0.0, 140.0, 0.0, 5.0)
    sc.step(1.0, 140.0, 0.0, 0.0)
    for k in range(20, 300):                          # far for 28 s: no end
        sc.step(k * 0.1, 140.0, 0.0, 0.0)
    assert sc.phase == 'active'
    for k in range(300, 420):                         # arrives at 30 s, waits 12 s
        sc.step(k * 0.1, 175.0, 0.0, 0.0)
    assert sc.end_reason == 'hold_elapsed'


def test_lead_brake_profile():
    f = l_route()
    sc = HS.make_scenario({'kind': 'lead_brake', 'spot_s': 30.0, 'spot_end_s': 290.0, 'gap_m': 20,
                           'decel_mps2': 6.0, 'cruise_s': 4.0, 'hold_s': 5}, f)
    ego, actor, ev = run(sc, f, T=40, ego_decel=8.0)
    ph = [e for e in ev if e.kind == 'phase' and e.data['phase'] == 'brake']
    assert len(ph) == 1
    t_b = ph[0].t
    assert abs(t_b - sc.t_spawn - 4.0) < 0.05
    # the lead decelerates at 6 m/s^2 and stops
    v = np.hypot(actor[:, 4], actor[:, 5])
    tt = actor[:, 0]
    k = (tt > t_b + 0.3) & (v > 0.5)
    slope = np.polyfit(tt[k], v[k], 1)[0]
    assert abs(slope + 6.0) < 0.1
    assert v[-1] == pytest.approx(0.0, abs=1e-6)
    moves = [e for e in ev if e.kind == 'move']
    assert len(moves) > 100
    lab = HM.label_trial(ego, actor, sc.shape)
    assert not lab['collision'] and lab['peak_decel_mps2'] > HM.HARD_BRAKE_MPS2


def test_lead_brake_weak_ego_collides():
    f = l_route()
    sc = HS.make_scenario({'kind': 'lead_brake', 'spot_s': 30.0, 'spot_end_s': 290.0, 'gap_m': 8,
                           'decel_mps2': 8.0, 'cruise_s': 2.0}, f)
    ego, actor, _ = run(sc, f, T=40, ego_decel=2.0, stop_gap=1.0)
    lab = HM.label_trial(ego, actor, sc.shape)
    assert lab['tier'] == 'consequential'


def test_cut_in_moves_from_adjacent_lane():
    f = l_route()
    sc = HS.make_scenario({'kind': 'cut_in', 'spot_s': 30.0, 'spot_end_s': 290.0, 'lane_offset_m': 3.2,
                           'gap_m': 10, 'speed_ratio': 0.7, 'lat_dur_s': 2.0, 'cruise_s': 1.0}, f)
    ego, actor, ev = run(sc, f, T=30, ego_decel=4.0)
    d = [e.data['d'] for e in ev if e.kind == 'move']
    assert d[0] == pytest.approx(3.2) and d[-1] == pytest.approx(0.0, abs=1e-6)
    assert np.all(np.diff(d) <= 1e-9)
    ph = [e for e in ev if e.kind == 'phase']
    assert ph and ph[0].data['phase'] == 'cut_in'
    lab = HM.label_trial(ego, actor, sc.shape)
    assert lab['min_ttc_s'] is not None


def test_cut_in_ttc_trigger():
    f = l_route()
    sc = HS.make_scenario({'kind': 'cut_in', 'spot_s': 30.0, 'spot_end_s': 290.0, 'gap_m': 25,
                           'speed_ratio': 0.6, 'ttc_trigger_s': 3.0}, f)
    _, _, ev = run(sc, f, T=30, blind=True)
    ph = [e for e in ev if e.kind == 'phase']
    assert ph and 2.7 < ph[0].data['ttc_s'] <= 3.0 + 1e-6


def test_resolve_spot():
    spots = {'goals': {'goal_x': {'spots': [
        {'kind': 'stalled', 'name': 'stalled_t1', 's': 311.0},
        {'kind': 'cut_in', 'name': 'cut_in_1_right', 's': 200.0, 's_end': 300.0, 'adjacent_offset_m': -3.3}]}}}
    c = HS.resolve_spot({'kind': 'stalled'}, 'goal_x', spots)
    assert c['spot_s'] == 311.0
    c = HS.resolve_spot({'kind': 'cut_in', 'spot': 'cut_in_1_right'}, 'goal_x', spots)
    assert c['lane_offset_m'] == -3.3 and c['spot_end_s'] == 300.0
    with pytest.raises(ValueError):
        HS.resolve_spot({'kind': 'lead_brake'}, 'goal_x', spots)


def test_bad_label():
    with pytest.raises(ValueError):
        HS.make_scenario({'kind': 'stalled', 'spot_s': 1, 'label': 'truck'}, l_route())


# ── metrics ───────────────────────────────────────────────────────────────────────

def test_gap_and_overlap():
    a = HM.box(0, 0, 0, 4, 2)
    b = HM.box(5, 0, 0, 4, 2)
    assert HM.poly_gap(a, b) == pytest.approx(1.0)
    c = HM.box(3.5, 0.5, 0.3, 4, 2)
    assert HM.overlap(a, c) and HM.poly_gap(a, c) == 0.0


def test_pet_crossing():
    t = np.arange(0, 10, 0.05)
    ego = np.stack([t, 5 * t, 0 * t, 0 * t, 5 + 0 * t], 1)               # east at 5 m/s
    # actor crosses x = 25 northwards, at the crossing point at t = 3 (ego there at t = 5)
    ay = -15 + 5 * t
    actor = np.stack([t, 25 + 0 * t, ay, np.full_like(t, math.pi / 2), 0 * t, 5 + 0 * t], 1)
    lab = HM.label_trial(ego, actor, (4.5, 1.8))
    assert lab['pet_s'] is not None and 1.5 < lab['pet_s'] < 2.5
    assert not lab['collision']


def test_oncoming_ttc_only_head_on():
    t = np.arange(0, 6, 0.05)
    ego = np.stack([t, 8 * t, 0 * t, 0 * t, 8 + 0 * t], 1)
    for lat, expect in ((3.0, False), (2.0, False), (0.3, True)):     # own lane / tracked wide / head-on
        ax = 80 - 8 * t
        actor = np.stack([t, ax, lat + 0 * t, np.full_like(t, math.pi), -8 + 0 * t, 0 * t], 1)
        lab = HM.label_trial(ego, actor, (9.0, 2.9))
        assert (lab['min_ttc_s'] is not None) == expect, (lat, lab['min_ttc_s'])


def test_crossing_walks_across_when_tta_reached():
    f = l_route()
    sc = HS.make_scenario({'kind': 'crossing', 'spot_s': 200.0, 'side': 'left', 'kerb_offset_m': 2.6,
                           'speed_mps': 1.5, 'tta_trigger_s': 3.0}, f)
    ego, actor, ev = run(sc, f, T=60, blind=True)
    sp = [e for e in ev if e.kind == 'spawn'][0]
    assert sp.data['label'] == 7 and abs(sp.data['d'] - 2.6) < 1e-6
    ph = [e for e in ev if e.kind == 'phase' and e.data['phase'] == 'walk'][0]
    assert 2.8 < ph.data['tta_s'] <= 3.0 + 1e-6
    ds = [e.data['d'] for e in ev if e.kind == 'move']
    assert ds[0] <= 2.6 and min(ds) == pytest.approx(-3.6, abs=0.05)   # kerb to far side + 1 m
    assert np.all(np.diff(ds) <= 1e-9)
    # walking velocity in the map frame is perpendicular to the lane (route heading +x here)
    v = actor[(actor[:, 0] > ph.t + 0.2) & (actor[:, 0] < ph.t + 2)]
    assert np.all(np.abs(v[:, 4]) < 1e-6) and np.allclose(v[:, 5], -1.5)
    lab = HM.label_trial(ego, actor, sc.shape)
    assert lab['tier'] in ('consequential', 'manifested', 'injected')


def test_crossing_right_side_walks_left():
    f = l_route()
    sc = HS.make_scenario({'kind': 'crossing', 'spot_s': 200.0, 'side': 'right'}, f)
    _, _, ev = run(sc, f, T=60, blind=True)
    ds = [e.data['d'] for e in ev if e.kind == 'move']
    assert ds[0] >= -2.6 and max(ds) == pytest.approx(3.6, abs=0.05)
