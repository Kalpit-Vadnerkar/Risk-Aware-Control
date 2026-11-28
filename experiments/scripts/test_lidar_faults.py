#!/usr/bin/env python3
"""Tests for experiments/lib/lidar_faults.py (the live LiDAR relay's core).

  python3 -m pytest -q experiments/scripts/test_lidar_faults.py
(ROS sourced: also checks the CDR builder against rclpy's serializer and the
fault math against lidar_fault_offline.corrupt; without ROS those skip.)
"""
import math
import os
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]
import lidar_faults as LF  # noqa: E402

try:
    import array
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import PointCloud2, PointField
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False
needs_ros = pytest.mark.skipif(not HAVE_ROS, reason='ROS 2 not sourced')

FIELDS = [('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('intensity', 12, 2), ('return_type', 13, 2),
          ('channel', 14, 4), ('azimuth', 16, 7), ('elevation', 20, 7), ('distance', 24, 7),
          ('time_stamp', 28, 6)]


def synth_points(n=5000, seed=1):
    rng = np.random.default_rng(seed)
    p = np.zeros(n, LF.PT)
    r = rng.uniform(1, 80, n)
    az = rng.uniform(-math.pi, math.pi, n)
    el = rng.uniform(-0.26, 0.26, n)
    p['x'], p['y'], p['z'] = r * np.cos(el) * np.cos(az), r * np.cos(el) * np.sin(az), r * np.sin(el)
    p['azimuth'], p['elevation'], p['distance'] = az, el, r
    p['channel'] = rng.integers(0, 16, n)
    p['intensity'] = rng.integers(0, 255, n)
    p['time_stamp'] = rng.integers(0, 10**8, n)
    return p


def synth_msg(points, frame='velodyne_top_base_link', sec=1700000000, nsec=123456789):
    m = PointCloud2()
    m.header.frame_id = frame
    m.header.stamp.sec, m.header.stamp.nanosec = sec, nsec
    m.height, m.width = 1, len(points)
    m.fields = [PointField(name=n, offset=o, datatype=d, count=1) for n, o, d in FIELDS]
    m.is_bigendian = False
    m.point_step, m.row_step = 32, 32 * len(points)
    m.data = array.array('B', points.tobytes())
    m.is_dense = True
    return m


def same_msg(a: bytes, b: bytes) -> bool:
    """Equal up to trailing CDR alignment padding (cyclone pads on the wire)."""
    n = min(len(a), len(b))
    return a[:n] == b[:n] and set(a[n:]) <= {0} and set(b[n:]) <= {0} and abs(len(a) - len(b)) < 4


# ── CDR layout / builder ─────────────────────────────────────────────────────

@needs_ros
@pytest.mark.parametrize('frame', ['velodyne_top_base_link', 'a', 'abcd', 'velodyne_left_base_linkX'])
@pytest.mark.parametrize('keep', [5000, 4999, 4998, 4997, 1, 0])
def test_build_matches_rclpy_serializer(frame, keep):
    pts = synth_points()
    raw = serialize_message(synth_msg(pts, frame))
    L = LF.parse_layout(raw)
    assert (L.width, L.point_step, L.frame_id, L.data_len) == (5000, 32, frame, 5000 * 32)
    assert LF.points_view(raw, L).tobytes() == pts.tobytes()
    assert LF.build(raw, L) == raw
    ref = synth_msg(pts[:keep], frame)
    assert same_msg(LF.build(raw, L, pts[:keep]), serialize_message(ref))
    back = deserialize_message(LF.build(raw, L, pts[:keep]), PointCloud2)
    assert back.width == keep and bytes(back.data) == pts[:keep].tobytes() and back.fields == ref.fields


@needs_ros
def test_build_padded_wire_bytes():
    """Wire bytes from cyclone carry up to 3 padding bytes; built messages too."""
    raw = serialize_message(synth_msg(synth_points()))
    padded = raw + b'\x00' * ((-len(raw)) % 4)
    L = LF.parse_layout(padded)
    out = LF.build(padded, L, LF.points_view(padded, L)[:10])
    assert deserialize_message(out, PointCloud2).width == 10


@needs_ros
@pytest.mark.parametrize('shift_ns', [-200_000_000, 50_000_000, -999_999_999, 1_500_000_000])
def test_stamp_shift(shift_ns):
    raw = serialize_message(synth_msg(synth_points(100)))
    out = LF.build(raw, LF.parse_layout(raw), None, shift_ns)
    m = deserialize_message(out, PointCloud2)
    assert m.header.stamp.sec * 10**9 + m.header.stamp.nanosec == 1700000000 * 10**9 + 123456789 + shift_ns
    assert bytes(m.data) == synth_points(100).tobytes()


# ── fault math equals the offline script ─────────────────────────────────────

def offline_args(**kw):
    a = dict(fault=None, frac=0.2, max_range=15.0, az0=-60.0, az1=60.0, sigma=0.1, dx=0.0, dy=0.0,
             dyaw=0.0, delay=0.2)
    a.update(kw)
    return SimpleNamespace(**a)


LIVE_KEYS = {'frac': 'frac', 'max_range': 'max_range_m', 'az0': 'az0_deg', 'az1': 'az1_deg',
             'sigma': 'sigma_m', 'dx': 'dx_m', 'dy': 'dy_m', 'dyaw': 'dyaw_deg', 'delay': 'delay_s'}

CASES = [
    ('decimate', dict(frac=0.3), 1.0), ('decimate', dict(frac=0.05), 0.4),
    ('range', dict(max_range=15.0), 1.0), ('range', dict(max_range=8.0), 0.5),
    ('sector', dict(az0=-60, az1=60), 1.0), ('sector', dict(az0=300, az1=30), 1.0),
    ('sector', dict(az0=90, az1=270), 1.0),
    ('noise', dict(sigma=0.2), 1.0), ('noise', dict(sigma=0.5), 0.3),
    ('extrinsic', dict(dyaw=2.0, dx=0.1, dy=-0.3), 1.0), ('extrinsic', dict(dyaw=-5.0), 0.25),
]


@needs_ros
@pytest.mark.parametrize('fault,kw,k', CASES)
def test_matches_offline_corrupt(fault, kw, k):
    import lidar_fault_offline as OFF
    pts = synth_points()
    a = offline_args(fault=fault, **kw)
    ref = OFF.corrupt(synth_msg(pts), k, a, np.random.default_rng(7))
    ref_pts = np.frombuffer(bytes(ref.data), dtype=LF.PT)
    live_p = {LIVE_KEYS[key]: v for key, v in kw.items()}
    live_p['frame'] = 'sensor'                    # the offline convention
    raw = serialize_message(synth_msg(pts))
    out, n_in, n_out = LF.apply_raw(raw, fault, k, live_p, np.random.default_rng(7))
    got = LF.points_view(out, LF.parse_layout(out))
    assert n_in == len(pts) and n_out == len(got) == len(ref_pts)
    for f in ('x', 'y', 'z', 'distance', 'azimuth', 'channel', 'time_stamp'):
        np.testing.assert_allclose(got[f], ref_pts[f], rtol=0, atol=2e-6 if f in 'xyz' else 0)


@needs_ros
def test_delay_matches_offline():
    import lidar_fault_offline as OFF
    pts = synth_points(50)
    ref = OFF.corrupt(synth_msg(pts), 0.5, offline_args(fault='delay', delay=0.3), None)
    out, _, _ = LF.apply_raw(serialize_message(synth_msg(pts)), 'delay', 0.5, {'delay_s': 0.3}, None)
    m = deserialize_message(out, PointCloud2)
    assert (m.header.stamp.sec, m.header.stamp.nanosec) == (ref.header.stamp.sec, ref.header.stamp.nanosec)


def test_dropout_drops():
    assert LF.apply_raw(b'', 'dropout', 1.0, {}, None)[0] is None


# ── kit-frame extrinsic ──────────────────────────────────────────────────────

@pytest.mark.parametrize('sensor', LF.SENSORS)
def test_kit_frame_extrinsic_is_one_rigid_error(sensor):
    """Points of any sensor, faulted in its own frame by the kit-frame affine
    and then mapped to the kit frame, equal the kit-frame error F applied to
    the unfaulted points in the kit frame: one physical mount error."""
    R, t = LF.kit_to_sensor_fallback(sensor)
    p = {'dyaw_deg': 3.0, 'dx_m': 0.2, 'dy_m': -0.4, 'dz_m': 0.05}
    A, b = LF.extrinsic_affine(1.0, p, R, t)
    pts = synth_points(200)
    xyz = np.stack([pts['x'], pts['y'], pts['z']]).astype(np.float64)
    faulted_kit = R @ (A @ xyz + b[:, None]) + t[:, None]
    F_R = LF.rpy_matrix(0, 0, math.radians(3.0))
    expect = F_R @ (R @ xyz + t[:, None]) + np.array([[0.2], [-0.4], [0.05]])
    np.testing.assert_allclose(faulted_kit, expect, atol=1e-9)


def test_extrinsic_keeps_raw_measurements():
    pts = synth_points(100)
    A, b = LF.extrinsic_affine(1.0, {'dyaw_deg': 5.0}, *LF.kit_to_sensor_fallback('left'))
    out = LF.corrupt_points(pts, 'extrinsic', 1.0, {}, None, (A, b))
    for f in ('azimuth', 'elevation', 'distance', 'channel', 'time_stamp', 'intensity'):
        assert np.array_equal(out[f], pts[f])
    assert not np.allclose(out['x'], pts['x'])


def test_quat_matches_rpy():
    R = LF.rpy_matrix(0.1, -0.4, 1.2)
    # quaternion from the same rpy (ZYX)
    cr, sr, cp, sp, cy, sy = (math.cos(0.05), math.sin(0.05), math.cos(-0.2), math.sin(-0.2),
                              math.cos(0.6), math.sin(0.6))
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    np.testing.assert_allclose(LF.quat_matrix(x, y, z, w), R, atol=1e-12)


# ── schedule ─────────────────────────────────────────────────────────────────

def test_magnitude():
    assert LF.magnitude(-0.1, 30, 0) == 0.0
    assert LF.magnitude(0.0, 30, 0) == 1.0
    assert LF.magnitude(29.9, 30, 0) == 1.0
    assert LF.magnitude(30.1, 30, 0) == 0.0
    assert LF.magnitude(15.0, 90, 60) == 0.25
    assert LF.magnitude(75.0, 90, 60) == 1.0
    assert LF.magnitude(1e6, 0, 0) == 1.0           # duration 0 = until the trial ends


def test_range_scales_with_k():
    pts = synth_points()
    r = np.sqrt(pts['x'] ** 2 + pts['y'] ** 2 + pts['z'] ** 2)
    out = LF.corrupt_points(pts, 'range', 0.5, {'max_range_m': 15.0}, None)
    assert len(out) == int((r <= 30.0).sum())
