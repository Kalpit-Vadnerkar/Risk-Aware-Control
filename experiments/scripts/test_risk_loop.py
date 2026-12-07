#!/usr/bin/env python3
"""Tests for experiments/lib/risk_loop.py on synthetic scenes (no ROS).

  python3 -m pytest -q experiments/scripts/test_risk_loop.py
"""
import math
import os
import sys

import numpy as np
import pytest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(SCRIPT_DIR)), 'experiments', 'lib'))
import risk_loop as RL  # noqa: E402


def plan_straight(v=10.0, length=150, stop_at=None):
    """Plan along +x from x = 0; with stop_at, Autoware slows at 1 m/s^2 to stop there."""
    s = np.arange(200, dtype=float)
    vv = np.full(200, v)
    if stop_at is not None:
        vv = np.minimum(vv, np.sqrt(np.maximum(2 * 1.0 * (stop_at - s), 0)))
    xy = np.stack([s, np.zeros(200)], 1)
    n = min(length, 200)
    return {'xy': xy, 'yaw': np.zeros(200), 'v': vv, 'n': n}


def agent(x, y, yaw=0.0, v=0.0, label=1, L=4.5, W=1.8):
    return [x, y, yaw, v, label, L, W]


def pred_cv(a):
    t = (np.arange(16) + 1) * 0.5
    return np.stack([a[0] + a[3] * t * math.cos(a[2]), a[1] + a[3] * t * math.sin(a[2])], 1)


def run(plan, agents, ego=(0.0, 0.0, 0.0, 10.0), **kw):
    p = RL.Params(**kw)
    A = np.array(agents, float).reshape(-1, 7)
    P = np.array([pred_cv(a) for a in A]).reshape(-1, 16, 2)
    path = RL.PlanPath(plan['xy'], plan['yaw'], plan['v'], plan['n'], ego[:2])
    ef = RL.ego_futures(path, ego[3], p)
    af = RL.agent_futures(A, P, ego[:2], ego[2], ego[3], ef, p)
    res = RL.evaluate(ef, A, af, p)
    return RL.choose(res, p), res, ef


def test_sat_gap():
    a = RL._boxes(np.array([0.0]), np.array([0.0]), np.array([0.0]), 4.0, 2.0)
    b = RL._boxes(np.array([6.0]), np.array([0.0]), np.array([0.0]), 4.0, 2.0)
    assert RL.sat_gap(a, b)[0] == pytest.approx(2.0)
    c = RL._boxes(np.array([3.0]), np.array([0.5]), np.array([0.4]), 4.0, 2.0)
    assert RL.sat_gap(a, c)[0] < 0


def test_follow_profile_respects_plan_stop():
    _, _, ef = run(plan_straight(v=6.0, stop_at=25), [], ego=(0.0, 0.0, 0.0, 6.0))
    f = ef['follow'][:80]
    assert f[-1, 3] < 0.2                   # the plan's own approach to its stop is gradual
    assert 22 < f[-1, 0] <= 25.5


def test_plan_already_stops_for_obstacle_is_safe():
    # Autoware sees the stopped car and plans to stop 5 m behind its rear (front bumper)
    car_x = 70.0
    stop_base = car_x - 2.25 - 5.0 - (RL.EGO_L - RL.EGO_REAR)
    act, res, _ = run(plan_straight(stop_at=stop_base), [agent(car_x, 0.0)])
    assert act == 'follow' and res['follow']['gap'] > 3.0


def test_blind_plan_at_70m_needs_a_comfortable_stop():
    act, res, _ = run(plan_straight(), [agent(70.0, 0.0)])
    assert res['follow']['gap'] < 0
    assert act == 'stop'


def test_blind_plan_at_40m_needs_the_emergency_stop():
    act, res, _ = run(plan_straight(), [agent(40.0, 0.0)])
    assert res['stop']['gap'] < 0.3 <= res['estop']['gap']
    assert act == 'estop'


def test_slower_lead_needs_only_a_cap():
    # lead at 7 m/s, 30 m ahead, ego plan at 10 m/s (Autoware not following it)
    act, res, _ = run(plan_straight(), [agent(30.0, 0.0, v=7.0)], hypotheses=('aw',))
    assert res['follow']['gap'] < 0
    assert act.startswith('cap_d')


def test_adjacent_lane_same_speed_is_safe():
    act, res, _ = run(plan_straight(), [agent(5.0, 3.3, v=10.0)])
    assert act == 'follow' and res['follow']['gap'] > 1.0


def test_lead_brake_hypothesis_flags_short_gap():
    lead = agent(18.0, 0.0, v=10.0)
    act0, r0, _ = run(plan_straight(), [lead], hypotheses=('aw',))
    act1, r1, _ = run(plan_straight(), [lead], hypotheses=('aw', 'brake'), brake_mps2=6.0)
    assert act0 == 'follow'
    assert r1['follow']['gap'] < 0.3 and r1['follow']['hyp'] == 'brake'


def test_rear_vehicle_makes_emergency_stop_risky():
    rear = agent(-9.0, 0.0, v=10.0)
    act, res, _ = run(plan_straight(), [agent(75.0, 0.0), rear])
    assert res['estop']['gap'] < res['stop']['gap']
    assert res['estop']['hyp'] == 'react'
    assert act == 'stop'


def test_hysteresis():
    loop = RL.Loop(RL.Params(on_cycles=2, off_cycles=2))
    A = np.array([agent(40.0, 0.0)], float)
    P = np.array([pred_cv(A[0])])
    plan = plan_straight()
    a1, *_ = loop.step((0, 0, 0, 10.0), plan, A, P)
    a2, *_ = loop.step((0, 0, 0, 10.0), plan, A, P)
    assert a1 == 'follow' and a2 == 'estop'
    E = np.zeros((0, 7))
    EP = np.zeros((0, 16, 2))
    a3, *_ = loop.step((0, 0, 0, 10.0), plan, E, EP)
    a4, *_ = loop.step((0, 0, 0, 10.0), plan, E, EP)
    assert a3 != 'follow' and a4 == 'follow'          # held one more cycle, then released


def test_follower_reacts_to_a_stopped_ego():
    # ego stopped (plan holds it), car behind at 8 m/s, 30 m back: it brakes for us
    plan = plan_straight(v=0.0)
    act, res, _ = run(plan, [agent(-30.0, 0.0, v=8.0)], ego=(0.0, 0.0, 0.0, 0.0))
    assert act == 'follow' and res['follow']['gap'] > 0.3


def test_no_override_when_nothing_helps():
    # a car crossing straight through the ego right now: every response is equally bad
    loop = RL.Loop(RL.Params(on_cycles=1, hypotheses=('aw',)))
    A = np.array([agent(2.0, 0.0, yaw=math.pi / 2, v=0.0)], float)
    P = np.array([pred_cv(A[0])])
    act, res, *_ = loop.step((0, 0, 0, 0.0), plan_straight(v=0.0), A, P)
    assert res['follow']['gap'] < 0 and act == 'follow' and not loop.overriding


def test_stale_plan_rejected():
    with pytest.raises(ValueError):
        RL.PlanPath(plan_straight()['xy'], np.zeros(200), np.full(200, 10.0), 150, (0.0, 20.0))
