"""Autoware Trajectory <-> arrays, and the checks the controller needs (2026-12-07).

Shared by experiments/lib/risk_supervisor.py (builds the edited trajectory) and
experiments/lib/trajectory_relay.py (validates it, blends the handback). Requirements from
docs/autoware_trajectory_override.md §2:
  - >= 3 points, every field finite; pose orientation = path tangent
  - spacing 0.5-1 m (MPC resamples to 0.1 m); covers >= 5.5 s ahead and >= 30 m
  - ~5 m of path behind the ego (Autoware's extract_behind_dist); no v ~ 0 behind the ego
  - acceleration_mps2 filled (the PID's feedforward): a = v dv/ds
  - frame map, sim-time stamp
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

DS = 1.0
BEHIND_M = 5.0
MIN_AHEAD_M = 30.0
MIN_AHEAD_S = 5.5


def resample_xyv(xyv: np.ndarray, ds: float = DS) -> np.ndarray:
    """(N, 3+) x, y, ..., v (last column) at any spacing -> (M, 4) x, y, yaw, v every ds m."""
    xy = xyv[:, :2]
    v = xyv[:, -1]
    keep = np.r_[True, np.hypot(*np.diff(xy, axis=0).T) > 1e-3]
    xy, v = xy[keep], v[keep]
    if len(xy) < 2:
        return np.zeros((0, 4))
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    sq = np.arange(0, s[-1] + 1e-9, ds)
    x = np.interp(sq, s, xy[:, 0])
    y = np.interp(sq, s, xy[:, 1])
    vv = np.interp(sq, s, v)
    yaw = np.arctan2(np.gradient(y), np.gradient(x)) if len(sq) > 1 else np.zeros(1)
    return np.stack([x, y, yaw, vv], -1)


def with_behind(path: np.ndarray, behind_m: float = BEHIND_M, ds: float = DS) -> np.ndarray:
    """Prepend behind_m of path straight back along the first heading, at the first speed
    (never v ~ 0 behind the ego: the PID would see a stop point behind it)."""
    if not len(path):
        return path
    x0, y0, h0, v0 = path[0]
    k = np.arange(int(round(behind_m / ds)), 0, -1) * ds
    back = np.stack([x0 - k * math.cos(h0), y0 - k * math.sin(h0), np.full_like(k, h0),
                     np.full_like(k, max(v0, 0.5))], -1)
    return np.vstack([back, path])


def to_msg(path: np.ndarray, stamp, frame_id: str = 'map'):
    """(M, 4) x, y, yaw, v every ds m -> autoware_planning_msgs/Trajectory with accelerations and
    time_from_start filled."""
    from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
    msg = Trajectory()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(path[:, :2], axis=0).T))]
    v = np.maximum(path[:, 3], 0.0)
    dvds = np.gradient(v, s) if len(s) > 1 else np.zeros(1)
    acc = v * dvds
    t = np.r_[0, np.cumsum(np.diff(s) / np.maximum(0.5 * (v[1:] + v[:-1]), 0.1))]
    for i in range(len(path)):
        p = TrajectoryPoint()
        p.pose.position.x, p.pose.position.y = float(path[i, 0]), float(path[i, 1])
        p.pose.orientation.z = math.sin(path[i, 2] / 2)
        p.pose.orientation.w = math.cos(path[i, 2] / 2)
        p.longitudinal_velocity_mps = float(v[i])
        p.acceleration_mps2 = float(np.clip(acc[i], -5.0, 5.0))
        p.time_from_start.sec = int(t[i])
        p.time_from_start.nanosec = int((t[i] % 1) * 1e9)
        msg.points.append(p)
    return msg


def from_msg(msg) -> np.ndarray:
    """Trajectory -> (N, 4) x, y, yaw, v."""
    out = np.zeros((len(msg.points), 4))
    for i, p in enumerate(msg.points):
        q = p.pose.orientation
        out[i] = (p.pose.position.x, p.pose.position.y,
                  math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                  p.longitudinal_velocity_mps)
    return out


def validate(path: np.ndarray, ego_xy: Tuple[float, float], ego_v: float) -> Optional[str]:
    """None if the controller can track it, else the reason."""
    if len(path) < 3:
        return 'fewer than 3 points'
    if not np.isfinite(path).all():
        return 'non-finite values'
    d = np.hypot(path[:, 0] - ego_xy[0], path[:, 1] - ego_xy[1])
    i = int(np.argmin(d))
    if d[i] > 5.0:
        return f'does not pass the ego ({d[i]:.1f} m)'
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(path[:, :2], axis=0).T))]
    ahead = s[-1] - s[i]
    if ahead < min(MIN_AHEAD_M, max(5.0, MIN_AHEAD_S * ego_v)) and path[-1, 3] > 0.1:
        return f'too short ahead ({ahead:.1f} m) for a moving end'
    behind = path[:i, 3]
    if len(behind) and (behind < 0.05).any() and ego_v > 0.5:
        return 'zero velocity behind the ego'
    tang = np.arctan2(np.gradient(path[:, 1]), np.gradient(path[:, 0]))
    dyaw = np.abs((path[:, 2] - tang + math.pi) % (2 * math.pi) - math.pi)
    if np.median(dyaw) > 0.3:
        return 'orientation does not follow the path'
    return None


def blend_handback(aw: np.ndarray, ego_xy, ego_v: float, a_max: float = 1.0) -> np.ndarray:
    """Autoware's trajectory with its speed capped by what the ego can reach from its current
    speed at a_max (the velocity smoother keeps its own previous speed, not the ego's)."""
    out = aw.copy()
    d = np.hypot(aw[:, 0] - ego_xy[0], aw[:, 1] - ego_xy[1])
    i = int(np.argmin(d))
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(aw[:, :2], axis=0).T))]
    ds = np.maximum(s - s[i], 0.0)
    cap = np.sqrt(max(ego_v, 0.0) ** 2 + 2 * a_max * ds)
    out[:, 3] = np.minimum(aw[:, 3], np.where(np.arange(len(aw)) < i, max(ego_v, 0.5), cap))
    return out
