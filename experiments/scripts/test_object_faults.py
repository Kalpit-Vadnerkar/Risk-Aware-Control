#!/usr/bin/env python3
"""Tests for object_faults.py on recorded PredictedObjects (needs ROS + Autoware sourced).

  python3 -m pytest -q experiments/scripts/test_object_faults.py

Fixture: experiments/analysis/step2/fixtures/objects_nominal_goal007.pkl, the first 400
non-empty /perception/object_recognition/objects messages of nominal goal_007 t1 (serialized),
made by `python3 experiments/scripts/test_object_faults.py --make-fixture`. Every faulted
message is serialized again: a field of the wrong type fails there, as it would in the relay.
"""
import copy
import math
import os
import pickle
import sys

import pytest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))
FIXTURE = os.path.join(REPO_DIR, 'experiments', 'analysis', 'step2', 'fixtures', 'objects_nominal_goal007.pkl')
BAG = os.path.join(REPO_DIR, 'experiments', 'data', 'nominal', 'goal_007', 't1_20261121_221739', 'rosbag')

try:
    from rclpy.serialization import deserialize_message, serialize_message
    from autoware_perception_msgs.msg import PredictedObjects
    import object_faults as OF
except ImportError:          # pragma: no cover
    pytest.skip('ROS / Autoware not sourced', allow_module_level=True)


@pytest.fixture(scope='module')
def msgs():
    if not os.path.exists(FIXTURE):
        pytest.skip(f'no fixture {FIXTURE}; run with --make-fixture')
    d = pickle.load(open(FIXTURE, 'rb'))
    return [(t * 1e-9, deserialize_message(b, PredictedObjects)) for t, b in d['objects']]


def xy(o):
    return OF.obj_xy(o)


def first_with(msgs, n=2):
    for t, m in msgs:
        if len(m.objects) >= n and m.objects[0].kinematics.predicted_paths:
            return t, m
    pytest.skip('no message with enough objects')


def roundtrip(m):
    return deserialize_message(serialize_message(m), PredictedObjects)


def test_drop_removes_only_target(msgs):
    t, m = first_with(msgs)
    before = copy.deepcopy(m)
    f = OF.ObjectFault('drop', {})
    out, info = f.apply(m, t, gt_xy=xy(m.objects[1]))
    assert info['target'] == 1 and len(out.objects) == len(m.objects) - 1
    assert serialize_message(m) == serialize_message(before)            # input untouched
    assert all(xy(o) != xy(m.objects[1]) for o in out.objects)
    roundtrip(out)


def test_no_target_passes_unchanged(msgs):
    t, m = first_with(msgs, 1)
    out, info = OF.ObjectFault('drop', {}).apply(m, t, gt_xy=(0.0, 0.0))
    assert info['target'] is None and serialize_message(out) == serialize_message(m)


def test_all_targets(msgs):
    t, m = first_with(msgs)
    out, _ = OF.ObjectFault('drop', {'target': 'all'}).apply(m, t)
    assert len(out.objects) == 0


def test_late_reveals_at_distance(msgs):
    t, m = first_with(msgs, 1)
    g = xy(m.objects[0])
    f = OF.ObjectFault('late', {'reveal_m': 25})
    out, _ = f.apply(m, t, gt_xy=g, ego_xy=(g[0] - 60, g[1]))
    assert len(out.objects) == len(m.objects) - 1
    out, info = f.apply(m, t, gt_xy=g, ego_xy=(g[0] - 20, g[1]))
    assert info.get('revealed') and len(out.objects) == len(m.objects)
    out, _ = f.apply(m, t, gt_xy=g, ego_xy=(g[0] - 60, g[1]))   # stays revealed
    assert len(out.objects) == len(m.objects)


def test_pos_bias_moves_object_and_paths(msgs):
    t, m = first_with(msgs, 1)
    o = m.objects[0]
    yaw = OF._yaw(o.kinematics.initial_pose_with_covariance.pose.orientation)
    out, _ = OF.ObjectFault('pos_bias', {'long_m': 5.0, 'lat_m': -1.0}).apply(m, t, gt_xy=xy(o))
    o2 = out.objects[0]
    dx, dy = xy(o2)[0] - xy(o)[0], xy(o2)[1] - xy(o)[1]
    assert dx * math.cos(yaw) + dy * math.sin(yaw) == pytest.approx(5.0, abs=1e-6)
    assert -dx * math.sin(yaw) + dy * math.cos(yaw) == pytest.approx(-1.0, abs=1e-6)
    p, p2 = o.kinematics.predicted_paths[0].path[-1].position, o2.kinematics.predicted_paths[0].path[-1].position
    assert (p2.x - p.x, p2.y - p.y) == pytest.approx((dx, dy), abs=1e-6)
    roundtrip(out)


def test_vel_scale(msgs):
    for t, m in msgs:
        moving = [o for o in m.objects if o.kinematics.initial_twist_with_covariance.twist.linear.x > 2
                  and o.kinematics.predicted_paths]
        if moving:
            break
    else:
        pytest.skip('no moving object in the fixture')
    o = moving[0]
    out, _ = OF.ObjectFault('vel_scale', {'k': 0.5}).apply(m, t, gt_xy=xy(o))
    o2 = [q for q in out.objects if math.hypot(xy(q)[0] - xy(o)[0], xy(q)[1] - xy(o)[1]) < 1e-6][0]
    assert o2.kinematics.initial_twist_with_covariance.twist.linear.x == pytest.approx(
        0.5 * o.kinematics.initial_twist_with_covariance.twist.linear.x)
    p, p2 = o.kinematics.predicted_paths[0].path[-1].position, o2.kinematics.predicted_paths[0].path[-1].position
    x0, y0 = xy(o)
    assert math.hypot(p2.x - x0, p2.y - y0) == pytest.approx(0.5 * math.hypot(p.x - x0, p.y - y0), rel=1e-6)
    roundtrip(out)


def test_class_flip(msgs):
    t, m = first_with(msgs, 1)
    out, _ = OF.ObjectFault('class_flip', {'label': 7}).apply(m, t, gt_xy=xy(m.objects[0]))
    assert all(c.label == 7 for c in out.objects[0].classification)
    roundtrip(out)


def test_pred_cv_is_straight(msgs):
    t, m = first_with(msgs, 1)
    o = m.objects[0]
    out, _ = OF.ObjectFault('pred_cv', {'horizon_s': 6}).apply(m, t, gt_xy=xy(o))
    paths = out.objects[0].kinematics.predicted_paths
    assert len(paths) == 1
    pts = [(p.position.x, p.position.y) for p in paths[0].path]
    if len(pts) > 2 and math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1]) > 1:
        # collinear: the cross product of first and last chords ~ 0
        ax, ay = pts[1][0] - pts[0][0], pts[1][1] - pts[0][1]
        bx, by = pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1]
        assert abs(ax * by - ay * bx) < 1e-6
    roundtrip(out)


def test_ghost_added_and_serializable(msgs):
    t, m = first_with(msgs, 1)
    f = OF.ObjectFault('ghost', {})
    out, info = f.apply(m, t, ghost_pose=(100.0, 200.0, 0.3))
    assert len(out.objects) == len(m.objects) + 1
    g = roundtrip(out).objects[-1]
    assert xy(g) == pytest.approx((100.0, 200.0))
    assert g.kinematics.initial_twist_with_covariance.twist.linear.x == 0.0
    assert all(p.position.x == pytest.approx(100.0) for p in g.kinematics.predicted_paths[0].path)
    assert g.classification[0].label == 1 and len(g.classification) == 1


def test_delay_buffers_and_releases_in_order(msgs):
    f = OF.ObjectFault('delay', {'delay_s': 0.5})
    seq = msgs[:20]
    released = []
    for t, m in seq:
        out, _ = f.apply(m, t)
        assert out is None
        released += [(t, r) for r in f.due(t)]
    assert released, 'nothing released within the window'
    t0 = seq[0][0]
    first_rel_t = released[0][0]
    assert first_rel_t - t0 >= 0.5 - 1e-9
    stamps = [r.header.stamp.sec + r.header.stamp.nanosec * 1e-9 for _, r in released]
    assert stamps == sorted(stamps)


def make_fixture():
    import bag_access as BA
    T = ['/perception/object_recognition/objects', '/awsim/ground_truth/localization/kinematic_state']
    objs, ego = [], []
    for topic, msg, t in BA.iter_messages(BAG, topics=T):
        if topic == T[0]:
            if msg.objects:
                objs.append((t, serialize_message(msg)))
        else:
            p = msg.pose.pose
            ego.append((t, p.position.x, p.position.y))
        if len(objs) >= 400:
            break
    os.makedirs(os.path.dirname(FIXTURE), exist_ok=True)
    pickle.dump({'bag': BAG, 'objects': objs, 'ego': ego}, open(FIXTURE, 'wb'))
    print(f'wrote {FIXTURE}: {len(objs)} messages')


if __name__ == '__main__':
    if '--make-fixture' in sys.argv:
        make_fixture()
