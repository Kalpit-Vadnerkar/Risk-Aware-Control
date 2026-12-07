#!/usr/bin/env python3
"""Tests for experiments/lib/risk_loop.py on synthetic scenes (no ROS).

  python3 -m pytest -q experiments/scripts/test_risk_loop.py

Scenes are on a straight road along +x; `road(half)` is a stand-in drivable-area SDF
(|y| <= half). Agent futures are ground truth given as arrays (constant velocity here).
"""
import math
import os
import sys

import numpy as np
import pytest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(SCRIPT_DIR)), 'experiments', 'lib'))
import risk_loop as RL  # noqa: E402


def road(half):
    return lambda x, y: (half - np.abs(np.asarray(y))).astype(np.float32)


def plan_straight(v=10.0, length=150, stop_at=None):
    s = np.arange(200, dtype=float)
    vv = np.full(200, v)
    if stop_at is not None:
        vv = np.minimum(vv, np.sqrt(np.maximum(2 * 1.0 * (stop_at - s), 0)))
    return {'xy': np.stack([s, np.zeros(200)], 1), 'yaw': np.zeros(200), 'v': vv, 'n': min(length, 200)}


def agent(x, y, yaw=0.0, v=0.0, label=1, L=4.5, W=1.8):
    return [x, y, yaw, v, label, L, W]


def fut_cv(a, vx=None, vy=None, T=80):
    vx = a[3] * math.cos(a[2]) if vx is None else vx
    vy = a[3] * math.sin(a[2]) if vy is None else vy
    t = (np.arange(T) + 1) * RL.DT
    yaw = a[2] if (vx == 0 and vy == 0) else math.atan2(vy, vx)
    return np.stack([a[0] + vx * t, a[1] + vy * t, np.full(T, yaw)], 1)


def run(plan, agents, futs=None, ego=(0.0, 0.0, 0.0, 10.0), half=5.0, **kw):
    p = RL.Params(**kw)
    A = np.array(agents, float).reshape(-1, 7)
    F = [fut_cv(a) for a in A] if futs is None else futs
    path = RL.PlanPath(plan['xy'], plan['yaw'], plan['v'], plan['n'], ego[:2])
    ef = RL.ego_futures(path, ego[3], p)
    T = next(iter(ef.values())).shape[0]
    af = RL.agent_futures(A, F, ego[:2], ego[2], T, p)
    res = RL.evaluate(ef, A, af, p, road(half))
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
    assert f[-1, 3] < 0.2 and 22 < f[-1, 0] <= 25.5


def test_plan_already_stops_for_obstacle_is_safe():
    car_x = 70.0
    stop_base = car_x - 2.25 - 5.0 - (RL.EGO_L - RL.EGO_REAR)
    act, res, _ = run(plan_straight(stop_at=stop_base), [agent(car_x, 0.0)])
    assert act == 'follow' and res['follow']['gap'] > 3.0


def test_levers_blind_plan_at_70m_needs_a_stop():
    act, res, _ = run(plan_straight(), [agent(70.0, 0.0)], mode='levers')
    assert res['follow']['gap'] < 0 and act == 'stop'


def test_levers_blind_plan_at_40m_needs_the_emergency_stop():
    act, res, _ = run(plan_straight(), [agent(40.0, 0.0)], mode='levers')
    assert res['stop']['gap'] < 0.3 <= res['estop']['gap'] and act == 'estop'


def test_edits_weave_around_stalled_car_instead_of_stopping():
    # 7 m road half-width: room to pass a stalled car in the lane
    act, res, ef = run(plan_straight(), [agent(40.0, 0.0)], half=7.0)
    assert act.startswith('shift') and 'cap' not in act
    assert res[act]['gap'] >= 0.3
    assert RL.Params().cost()[act] < RL.Params().cost()['estop']


def test_edits_offroad_rejected_on_narrow_road():
    act, res, _ = run(plan_straight(), [agent(40.0, 0.0)], half=2.0)
    big = [a for a in res if a.startswith('shift') and abs(float(a[5:9])) >= 1.0]
    assert big and all(res[a]['hyp'] == 'offroad' for a in big)    # 0.5 m still fits a 4 m road
    assert act == 'estop'


def test_pedestrian_crossing_weave_or_stop():
    # pedestrian 30 m ahead, 4 m to the right, walking left across at 1.5 m/s
    ped = agent(30.0, -4.0, yaw=math.pi / 2, v=1.5, label=7, L=0.6, W=0.6)
    act, res, _ = run(plan_straight(), [ped], half=7.0)
    assert res['follow']['gap'] < 0.3
    assert act != 'follow' and res[act]['gap'] >= 0.3


def test_slower_lead_needs_only_a_cap():
    act, res, _ = run(plan_straight(), [agent(30.0, 0.0, v=7.0)], mode='levers')
    assert res['follow']['gap'] < 0 and act.startswith('cap_d')


def test_adjacent_lane_same_speed_is_safe():
    act, res, _ = run(plan_straight(), [agent(5.0, 3.3, v=10.0)])
    assert act == 'follow' and res['follow']['gap'] > 1.0


def test_follower_not_evaluated():
    act, res, _ = run(plan_straight(v=0.0), [agent(-6.0, 0.0, v=8.0)], ego=(0.0, 0.0, 0.0, 0.0))
    assert res['follow']['gap'] == np.inf and act == 'follow'


def test_brake_variation_flags_short_gap():
    lead = agent(18.0, 0.0, v=10.0)
    _, r0, _ = run(plan_straight(), [lead])
    _, r1, _ = run(plan_straight(), [lead], hypotheses=('gt', 'brake'), brake_mps2=6.0)
    assert r0['follow']['gap'] >= 0.3
    assert r1['follow']['gap'] < 0.3 and r1['follow']['hyp'] == 'brake'


def test_no_override_when_nothing_helps():
    loop = RL.Loop(RL.Params(on_cycles=1), sdf=road(5.0))
    A = np.array([agent(2.0, 0.0, yaw=math.pi / 2, v=0.0)], float)
    act, res, *_ = loop.step((0, 0, 0, 0.0), plan_straight(v=0.0), A, [fut_cv(A[0])])
    assert res['follow']['gap'] < 0 and act == 'follow' and not loop.overriding


def test_hysteresis():
    loop = RL.Loop(RL.Params(on_cycles=2, off_cycles=2, mode='levers', defer=False), sdf=road(5.0))
    A = np.array([agent(40.0, 0.0)], float)
    F = [fut_cv(A[0])]
    plan = plan_straight()
    a1, *_ = loop.step((0, 0, 0, 10.0), plan, A, F)
    a2, *_ = loop.step((0, 0, 0, 10.0), plan, A, F)
    assert a1 == 'follow' and a2 == 'estop'
    E, EF = np.zeros((0, 7)), []
    a3, *_ = loop.step((0, 0, 0, 10.0), plan, E, EF)
    a4, *_ = loop.step((0, 0, 0, 10.0), plan, E, EF)
    assert a3 != 'follow' and a4 == 'follow'


def test_stale_plan_rejected():
    with pytest.raises(ValueError):
        RL.PlanPath(plan_straight()['xy'], np.zeros(200), np.full(200, 10.0), 150, (0.0, 20.0))


def test_defer_while_a_cheap_response_remains():
    # stalled car 75 m ahead, plan blind to it: a stop is needed, but not yet
    loop = RL.Loop(RL.Params(on_cycles=1, mode='levers'), sdf=road(5.0))
    A = np.array([agent(75.0, 0.0)], float)
    act, res, *_ = loop.step((0, 0, 0, 10.0), plan_straight(), A, [fut_cv(A[0])])
    assert res['follow']['gap'] < 0 and loop.deferred and act == 'follow'


def test_no_defer_at_the_last_moment():
    # 33 m: the emergency stop works now, but not half a second later
    loop = RL.Loop(RL.Params(on_cycles=1, mode='levers'), sdf=road(5.0))
    A = np.array([agent(33.0, 0.0)], float)
    act, *_ = loop.step((0, 0, 0, 10.0), plan_straight(), A, [fut_cv(A[0])])
    assert not loop.deferred and act == 'estop'


def test_keep_going_pass_when_blocked_by_static_car():
    # Autoware stopped 8 m behind a stalled car and waits (plan v = 0); road wide enough to pass
    loop = RL.Loop(RL.Params(), sdf=road(7.0))
    A = np.array([agent(12.0, 0.0)], float)
    F = [fut_cv(A[0])]
    acts = [loop.step((0, 0, 0, 0.0), plan_straight(v=0.0), A, F)[0] for _ in range(8)]
    assert acts[0] == 'follow' and acts[-1].startswith('pass') and loop.passing


def test_no_pass_at_a_stop_factor():
    loop = RL.Loop(RL.Params(), sdf=road(7.0))
    A = np.array([agent(12.0, 0.0)], float)
    F = [fut_cv(A[0])]
    acts = [loop.step((0, 0, 0, 0.0), plan_straight(v=0.0), A, F, stop_factor_ahead=True)[0] for _ in range(8)]
    assert all(a == 'follow' for a in acts)


def test_swerve_for_late_pedestrian_when_stopping_is_too_late():
    # pedestrian stepping out 18 m ahead at 11 m/s: no stop fits; a quick swerve does
    ped = agent(18.0, -2.0, yaw=math.pi / 2, v=1.4, label=7, L=0.6, W=0.6)
    act, res, _ = run(plan_straight(v=11.0), [ped], ego=(0.0, 0.0, 0.0, 11.0), half=7.0)
    assert res['estop']['gap'] < 0.3
    assert act.startswith('swerve') and res[act]['gap'] >= 0.3
