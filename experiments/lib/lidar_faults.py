"""LiDAR fault models on serialized PointCloud2 bytes (2026-11-28).

Shared by the live relay (`lidar_fault_injector.py`) and its offline tests /
benchmark. No ROS import: it works on the CDR bytes a raw rclpy subscription
hands over, so a cloud that is not faulted is passed through without ever
being deserialized, and a faulted one is rebuilt without rclpy's per-element
uint8[] conversion (the slow part of `msg.data = bytes`).

The fault math is the one in `experiments/scripts/lidar_fault_offline.py`
(dropout, decimate, range, sector, noise, extrinsic, delay; ramps via the
magnitude k in (0, 1]); `test_lidar_faults.py` checks it point-for-point
against that script's `corrupt()`. Two deliberate differences, both options
defaulting to the live choice:
  - extrinsic: applied in `sensor_kit_base_link` (a mount miscalibration:
    dx = forward, dyaw = about the kit's z) instead of each sensor's own
    frame. The side sensors are pitched ~41 deg and yawed +-90 deg, so "dyaw
    in the sensor frame" means a different physical error per sensor.
    `frame: sensor` reproduces the offline behaviour exactly.
  - azimuth / elevation / distance fields are raw measurements and are left
    unchanged by an extrinsic error (the sensor measured the same ranges;
    only where software thinks the sensor sits is wrong). Range noise does
    change `distance`, as offline.

AWSIM pointcloud_raw_ex layout (32 bytes): x y z f4, intensity u1,
return_type u1, channel u2, azimuth elevation distance f4, time_stamp u4.
"""
import math
import struct
from typing import Optional, Tuple

import numpy as np

PT = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', 'u1'), ('return_type', 'u1'),
               ('channel', '<u2'), ('azimuth', '<f4'), ('elevation', '<f4'), ('distance', '<f4'),
               ('time_stamp', '<u4')])
FAULTS = ('dropout', 'decimate', 'range', 'sector', 'noise', 'extrinsic', 'delay')
SENSORS = ('top', 'left', 'right')

# sensor_kit_base_link -> velodyne_<s>_base_link from the AWSIM sensor kit's
# /tf_static (recorded in every nominal bag, 2026-11-21): translation (m) and
# roll/pitch/yaw (deg). Fallback only: the relay uses the live /tf_static.
KIT_TO_SENSOR_FALLBACK = {
    'top':   ((0.0, 0.0, 0.0), (0.0, 0.0, 90.24)),
    'left':  ((0.0, 0.59, -0.306), (-1.15, 40.68, 90.24)),
    'right': ((0.0, -0.59, -0.306), (-1.15, 40.68, -90.24)),
}


# ── CDR (XCDR1, little endian) PointCloud2 layout ────────────────────────────

class CloudLayout:
    """Byte offsets inside one serialized PointCloud2. Offsets are absolute
    (including the 4-byte encapsulation header); CDR alignment is relative
    to the end of that header."""
    __slots__ = ('stamp_off', 'width_off', 'height', 'width', 'point_step', 'row_step_off',
                 'data_len_off', 'data_off', 'data_len', 'tail_off', 'frame_id')


def _align(pos: int, n: int) -> int:
    rel = pos - 4
    return pos + (-rel) % n


def parse_layout(buf) -> CloudLayout:
    if buf[0:2] not in (b'\x00\x01', b'\x00\x03'):
        raise ValueError(f'not little-endian CDR (encapsulation {bytes(buf[0:4])!r})')
    u32 = struct.Struct('<I').unpack_from
    L = CloudLayout()
    L.stamp_off = 4
    p = 12
    n = u32(buf, p)[0]
    L.frame_id = bytes(buf[p + 4:p + 4 + n - 1]).decode()
    p = _align(p + 4 + n, 4)
    L.height = u32(buf, p)[0]
    L.width_off = p + 4
    L.width = u32(buf, p + 4)[0]
    p += 8
    nf = u32(buf, p)[0]
    p += 4
    for _ in range(nf):
        p = _align(p, 4)
        ln = u32(buf, p)[0]
        p = _align(p + 4 + ln, 4) + 4          # name, offset
        p = _align(p + 1, 4) + 4               # datatype u8, count u32
    p += 1                                      # is_bigendian
    p = _align(p, 4)
    L.point_step = u32(buf, p)[0]
    L.row_step_off = p + 4
    p += 8
    L.data_len_off = p
    L.data_len = u32(buf, p)[0]
    L.data_off = p + 4
    L.tail_off = L.data_off + L.data_len        # is_dense (+ any padding)
    return L


def points_view(buf, L: CloudLayout) -> np.ndarray:
    """Read-only structured view of the points (no copy)."""
    if L.point_step != PT.itemsize:
        raise ValueError(f'point_step {L.point_step} != {PT.itemsize} (not pointcloud_raw_ex)')
    return np.frombuffer(buf, dtype=PT, count=L.data_len // PT.itemsize, offset=L.data_off)


def build(buf, L: CloudLayout, points: Optional[np.ndarray] = None,
          stamp_shift_ns: int = 0) -> bytes:
    """New serialized cloud: same header/fields, `points` as data (None =
    keep the original data), stamp shifted by `stamp_shift_ns`."""
    head = bytearray(buf[:L.data_len_off])
    if stamp_shift_ns:
        sec, nsec = struct.unpack_from('<iI', head, L.stamp_off)
        ns = sec * 10**9 + nsec + int(stamp_shift_ns)
        struct.pack_into('<iI', head, L.stamp_off, ns // 10**9, ns % 10**9)
    if points is None:
        return bytes(head) + bytes(buf[L.data_len_off:])
    n = len(points)
    if L.height == 1:
        struct.pack_into('<I', head, L.width_off, n)
        struct.pack_into('<I', head, L.row_step_off, n * L.point_step)
    else:   # organized clouds are not produced by AWSIM; flatten like offline
        struct.pack_into('<II', head, L.width_off - 4, 1, n)
        struct.pack_into('<I', head, L.row_step_off, n * L.point_step)
    data = points.tobytes()
    tail = bytes(buf[L.tail_off:L.tail_off + 1])           # is_dense
    out = bytes(head) + struct.pack('<I', len(data)) + data + tail
    pad = (-(len(out) - 4)) % 4                              # serializer pads the message
    return out + b'\x00' * pad if pad and len(buf) % 4 == 0 else out


# ── Geometry ─────────────────────────────────────────────────────────────────

def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(x, y, z, w) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def kit_to_sensor_fallback(sensor: str) -> Tuple[np.ndarray, np.ndarray]:
    t, rpy = KIT_TO_SENSOR_FALLBACK[sensor]
    return rpy_matrix(*[math.radians(a) for a in rpy]), np.array(t)


def extrinsic_affine(k: float, p: dict, R_ks: Optional[np.ndarray] = None,
                     t_ks: Optional[np.ndarray] = None) -> Tuple[np.ndarray, np.ndarray]:
    """(A, b) with p_faulted = A @ p + b in the sensor frame, for magnitude k.
    frame 'kit' (default): the error F = (dyaw, droll, dpitch, dx, dy, dz) is
    a transform of sensor_kit_base_link, A = R_ks^T F_R R_ks, b = R_ks^T
    (F_R t_ks + F_t - t_ks). frame 'sensor': F applied in the sensor frame
    directly (offline behaviour: only dyaw, dx, dy)."""
    F_R = rpy_matrix(math.radians(k * p.get('droll_deg', 0.0)), math.radians(k * p.get('dpitch_deg', 0.0)),
                     math.radians(k * p.get('dyaw_deg', 0.0)))
    F_t = k * np.array([p.get('dx_m', 0.0), p.get('dy_m', 0.0), p.get('dz_m', 0.0)])
    if p.get('frame', 'kit') == 'sensor' or R_ks is None:
        return F_R, F_t
    A = R_ks.T @ F_R @ R_ks
    b = R_ks.T @ (F_R @ t_ks + F_t - t_ks)
    return A, b


# ── Correction (2026-12-08): undo an estimated pose error on the cloud ─────
#
# A rigid mount error F (kit frame) makes NDT report the pose P' = P E with, in the true base_link
# frame, E = T_bk F^-1 T_bk^-1. The supervisor (framework v3) estimates E as (e_yaw, e_lat): the
# NDT pose error, yaw and lateral along the left normal (the response relay's 'ndt correct' table).
# Applying E to every point in base_link, q_c = R(e_yaw) q' + (0, e_lat), undoes F for NDT AND for
# perception (both read these clouds), where correcting the NDT pose alone would leave every
# perceived object displaced. Only the command is used, never the fault truth.

# base_link -> sensor_kit_base_link, awsim_labs_sensor_kit_description sensors_calibration.yaml
# (x, y, z m; roll, pitch, yaw rad). Fallback only: the relay uses the live /tf_static.
BASE_TO_KIT_FALLBACK = ((0.9, 0.0, 2.0), (-0.001, 0.015, -0.0364))


def base_to_kit_fallback() -> Tuple[np.ndarray, np.ndarray]:
    t, rpy = BASE_TO_KIT_FALLBACK
    return rpy_matrix(*rpy), np.array(t)


def table_error(cmd: dict, t: float) -> Tuple[float, float]:
    """(e_yaw rad, e_lat m) at time t from a supervisor 'correct' command: the sampled table,
    held before its start and continued at its last rate past its end (as response_relay)."""
    tb = cmd['table']
    ts, ys, ls = tb['t'], tb['yaw'], tb['lat']
    if t <= ts[0]:
        return ys[0], ls[0]
    if t >= ts[-1]:
        ry, rl = cmd.get('rate', [0.0, 0.0])
        return ys[-1] + ry * (t - ts[-1]), ls[-1] + rl * (t - ts[-1])
    i = int(np.searchsorted(ts, t))
    f = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return ys[i - 1] + f * (ys[i] - ys[i - 1]), ls[i - 1] + f * (ls[i] - ls[i - 1])


def correction_affine(e_yaw: float, e_lat: float, R_ks: np.ndarray, t_ks: np.ndarray,
                      R_bk: np.ndarray, t_bk: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """(A, b) with p_corrected = A @ p + b in the sensor frame: E applied in base_link.
    sensor -> kit: R_ks p + t_ks; kit -> base: R_bk p + t_bk."""
    R_bs, t_bs = R_bk @ R_ks, R_bk @ t_ks + t_bk
    R_E = rpy_matrix(0.0, 0.0, e_yaw)
    t_E = np.array([0.0, e_lat, 0.0])
    return R_bs.T @ R_E @ R_bs, R_bs.T @ (R_E @ t_bs + t_E - t_bs)


def compose(outer: Tuple[np.ndarray, np.ndarray], inner: Tuple[np.ndarray, np.ndarray]):
    """outer o inner for affines p -> A p + b."""
    return outer[0] @ inner[0], outer[0] @ inner[1] + outer[1]


def cloud_stamp(buf) -> float:
    sec, nsec = struct.unpack_from('<iI', bytes(buf[:12]), 4)
    return sec + nsec * 1e-9


# ── Faults ───────────────────────────────────────────────────────────────────

def corrupt_points(pts: np.ndarray, fault: str, k: float, p: dict, rng: np.random.Generator,
                   affine: Optional[Tuple[np.ndarray, np.ndarray]] = None) -> np.ndarray:
    """Faulted copy (or masked subset) of a structured point array at
    magnitude k in (0, 1]. Vectorized; the same formulas as
    lidar_fault_offline.corrupt (param names: frac, max_range_m, az0_deg,
    az1_deg, sigma_m, dx_m, dy_m, dyaw_deg)."""
    if fault == 'decimate':
        return pts[rng.random(len(pts)) < 1.0 - k * (1.0 - p.get('frac', 0.2))]
    if fault == 'range':
        rmax = p.get('max_range_m', 15.0) / k
        x, y, z = pts['x'], pts['y'], pts['z']
        return pts[x * x + y * y + z * z <= np.float32(rmax * rmax)]
    if fault == 'sector':
        az = np.degrees(np.arctan2(pts['y'], pts['x'])) % 360
        lo, hi = p.get('az0_deg', -60.0) % 360, p.get('az1_deg', 60.0) % 360
        inside = (az >= lo) & (az <= hi) if lo <= hi else (az >= lo) | (az <= hi)
        return pts[~inside]
    out = pts.copy()
    if fault == 'noise':
        x, y, z = out['x'], out['y'], out['z']
        r = np.sqrt(x * x + y * y + z * z) + 1e-9
        dr = rng.normal(0, k * p.get('sigma_m', 0.1), len(out))
        f = 1 + dr / r
        out['x'] = x * f
        out['y'] = y * f
        out['z'] = z * f
        out['distance'] = out['distance'] + dr
        return out
    if fault == 'extrinsic':
        A, b = affine if affine is not None else extrinsic_affine(k, p)
        xyz = np.stack([out['x'], out['y'], out['z']]).astype(np.float64)
        q = A @ xyz + b[:, None]
        out['x'], out['y'], out['z'] = q[0], q[1], q[2]
        return out
    raise ValueError(f'corrupt_points: {fault!r} is not a point fault')


def apply_raw(buf, fault: str, k: float, p: dict, rng: np.random.Generator,
              affine: Optional[Tuple[np.ndarray, np.ndarray]] = None):
    """Fault one serialized cloud. Returns (bytes or None to drop, n_in, n_out)."""
    if fault == 'dropout':
        return None, -1, 0
    L = parse_layout(buf)
    n_in = L.width * L.height
    if fault == 'delay':
        return build(buf, L, None, int(round(k * p.get('delay_s', 0.2) * 1e9))), n_in, n_in
    pts = corrupt_points(points_view(buf, L), fault, k, p, rng, affine)
    return build(buf, L, pts), n_in, len(pts)


def magnitude(t_since_on: float, duration_s: float, ramp_s: float) -> float:
    """0 before / after the episode, linear 0 -> 1 over ramp_s, then 1
    (duration_s <= 0 = until the trial ends). Same shape as the offline
    script's magnitude()."""
    if t_since_on < 0 or (duration_s > 0 and t_since_on > duration_s):
        return 0.0
    if ramp_s > 0:
        return min(1.0, t_since_on / ramp_s) if t_since_on > 0 else 0.0
    return 1.0
