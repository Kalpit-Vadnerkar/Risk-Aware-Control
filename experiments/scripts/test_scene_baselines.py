#!/usr/bin/env python3
"""Synthetic sanity tests for scene_baselines.py (no map, no bags needed for the first group).

  python3 -m pytest experiments/scripts/test_scene_baselines.py -q
The map test (lanelet match of a real centreline point) runs only when lanelet2 + the Autoware
extension are importable (source ROS + autoware + .venv first).
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scene_baselines as S  # noqa: E402


def _cv_track(x0, y0, yaw, v, n=20, dt=0.1):
    t = np.arange(n) * dt
    return np.column_stack([t, x0 + v * math.cos(yaw) * t, y0 + v * math.sin(yaw) * t, np.full(n, yaw)])


def test_cv_exact_on_constant_velocity():
    yaw, v = 0.7, 8.0
    h = _cv_track(10.0, -5.0, yaw, v)
    x, y = h[-1, 1], h[-1, 2]
    pred = S.cv_predict(x, y, yaw, v)[0]
    tq = (np.arange(16) + 1) * 0.5
    truth = np.column_stack([x + v * math.cos(yaw) * tq, y + v * math.sin(yaw) * tq])
    assert np.allclose(pred, truth, atol=1e-9)
    # CTRV with a zero yaw rate history reduces to CV
    w = S.yaw_rate_from_history(h)
    assert abs(w) < 1e-9
    assert np.allclose(S.ctrv_predict(x, y, yaw, v, w)[0], truth, atol=1e-9)
    # finite-difference CV recovers the same velocity
    vel = S.fd_velocity(h)
    assert np.allclose(vel, (v * math.cos(yaw), v * math.sin(yaw)), atol=1e-9)


def test_ctrv_exact_on_circle():
    R, v = 20.0, 5.0
    w = v / R
    t = np.arange(15) * 0.1
    th = w * t
    h = np.column_stack([t, R * np.sin(th), R * (1 - np.cos(th)), th])
    wf = S.yaw_rate_from_history(h)
    assert abs(wf - w) < 1e-6
    p = S.ctrv_predict(h[-1, 1], h[-1, 2], h[-1, 3], v, wf)[0]
    tq = t[-1] + (np.arange(16) + 1) * 0.5
    truth = np.column_stack([R * np.sin(w * tq), R * (1 - np.cos(w * tq))])
    assert np.abs(p - truth).max() < 1e-4


def test_yaw_rate_ignores_pi_flip():
    h = _cv_track(0, 0, 0.3, 5.0)
    h[10:, 3] += np.pi          # perception box flips heading
    assert abs(S.yaw_rate_from_history(h)) < 1e-9


def _entry(v0, lead=-1, lead_off=np.nan, stop=np.inf, L=4.5):
    e = S._empty_entry()
    e.update(path=S._straight_path(0.0, 0.0, 0.0), v0=v0, L=L, idm=True, lead=lead, lead_off=lead_off)
    e['stop_arc'] = stop
    e['stop_arc_inf'] = stop
    return e


P = dict(v0_mode='cruise', v0=10.0, v0_factor=1.0, T=1.5, s0=2.0, a=1.0, b=2.0)


def test_idm_free_road_is_constant_speed_in_cruise_mode():
    pk = S.pack([[_entry(10.0)]])
    xy = S.simulate(pk, P, 'rule')[0]
    assert np.allclose(xy[:, 0], 10.0 * (np.arange(16) + 1) * 0.5, atol=1e-6)
    assert np.allclose(xy[:, 1], 0.0)


def test_idm_stops_behind_stationary_lead_and_at_stop_line():
    # follower at 10 m/s, stationary lead 60 m ahead (centre to centre)
    ents = [_entry(10.0, lead=1, lead_off=60.0), _entry(0.0)]
    xy = S.simulate(S.pack([ents]), P, 'rule')
    final_gap = 60.0 - xy[0, -1, 0] - 4.5
    assert 0.5 < final_gap < 5.0          # stops near s0, never collides
    assert np.all(np.diff(xy[0, :, 0]) >= -1e-9)
    # red-light stop line 50 m ahead
    xy = S.simulate(S.pack([[_entry(10.0, stop=50.0)]]), P, 'rule')
    assert xy[0, -1, 0] < 50.0 - 4.5 / 2
    assert xy[0, -1, 0] > 40.0


def test_oracle_ego_lead_brakes_follower():
    # follower 20 m behind an ego that brakes to a stop; oracle mode must slow it, rule mode (no ego lead)
    e = _entry(10.0)
    tq = np.arange(81) * 0.1
    ve = np.maximum(10.0 - 3.0 * tq, 0.0)
    se = 20.0 + np.concatenate([[0], np.cumsum(ve[1:] * 0.1)])
    pk = S.pack([[e]], [se[None].astype(np.float32)], [ve[None].astype(np.float32)])
    free = S.simulate(pk, P, 'rule')[0]
    reac = S.simulate(pk, P, 'oracle')[0]
    assert reac[-1, 0] < free[-1, 0] - 20.0
    assert reac[-1, 0] < se[-1] - (4.5 + S.EGO_LEN) / 2


def test_tl_decision():
    assert S.tl_decision([(S.GREEN, S.CIRCLE)], 'straight') == 'go'
    assert S.tl_decision([(S.RED, S.CIRCLE)], 'straight') == 'stop'
    assert S.tl_decision([(S.RED, S.CIRCLE), (S.GREEN, S.RIGHT_A)], 'right') == 'go'
    assert S.tl_decision([(S.RED, S.CIRCLE), (S.GREEN, S.RIGHT_A)], 'left') == 'stop'
    assert S.tl_decision([], 'left') == 'unknown'


def test_path_points_interpolation():
    path = S._straight_path(1.0, 2.0, math.pi / 2)[None]
    xy = S.path_points(path, np.array([[0.0, 2.5, 10.0]]))
    assert np.allclose(xy[0], [[1, 2], [1, 4.5], [1, 12]], atol=1e-9)


def _have_map():
    try:
        import lanelet2  # noqa: F401
        from autoware_lanelet2_extension_python.projection import MGRSProjector  # noqa: F401
        return os.path.exists(S.MAP_FILE)
    except Exception:
        return False


@pytest.mark.skipif(not _have_map(), reason='lanelet2 / map not available')
def test_map_match_on_centreline_and_frame():
    ctx = S.get_ctx()
    k = 100
    p, h = ctx.pts[k], ctx.head[k]
    j = len(p) // 2
    m = ctx.match(p[j, 0], p[j, 1], h[j])
    assert m is not None and abs(m[2]) < 0.05
    # the nominal ego start pose (AWSIM ground truth) lies on a lanelet
    m = ctx.match(81384.59 + S.EGO_CENTER_OFF * math.cos(0.5847), 49921.996 + S.EGO_CENTER_OFF * math.sin(0.5847), 0.5847)
    assert m is not None and abs(m[2]) < 1.5
