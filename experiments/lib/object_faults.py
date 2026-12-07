"""Object-level perception faults on Autoware's PredictedObjects (2026-12-07, step 2).

Pure functions over message objects (no rclpy): `object_fault_injector.py` applies them
live between /perception/object_recognition/objects and objects_filtered (what planning
reads; control's AEB keeps reading the unfaulted cloud). `experiments/scripts/
test_object_faults.py` applies them to recorded messages. Design: docs/step2_perception_scenarios.md B2.

Faults (`object_fault` + `object_params` in a campaign's fault block):

  drop        the target object(s) are removed.                                  {}
  late        the target is removed until the ego is within reveal_m of it.      {reveal_m: 25}
  delay       the whole list is published delay_s late (stamps unchanged).       {delay_s: 0.5}
  pos_bias    the target is moved by (long_m, lat_m) in its own frame; its
              predicted paths move with it.                                       {long_m: 5, lat_m: 0}
  vel_scale   the target's speed and predicted displacement are scaled by k.      {k: 0.5}
  class_flip  the target's classification label becomes `label`.                 {label: 7}
  pred_cv     the target's predicted paths become one constant-velocity straight
              path along its heading (hides a lane change / cut-in intent).      {horizon_s: 6}
  ghost       a car that does not exist, ghost_ahead_m ahead of the ego on its
              route, stopped, with a stationary predicted path.                  {ghost_ahead_m: 30, lat_m: 0}

Onset / duration (object_fault_injector.py): onset hazard | immediate | route (+ onset_s or
onset_spot), onset_delay_s, duration_s.

Target: `target: hazard` (default) = the object nearest the scripted actor's ground truth
(/rac/hazard/ground_truth) within match_m (3 m); `target: all` = every object. ghost needs
no target. Onset: `onset: hazard` (default) = when the actor's ground truth first appears,
plus `onset_delay_s`; `onset: immediate`.
"""
from __future__ import annotations

import copy
import math
from typing import Callable, List, Optional, Sequence, Tuple

FAULTS = ('drop', 'late', 'delay', 'pos_bias', 'vel_scale', 'class_flip', 'pred_cv', 'ghost')
MATCH_M = 3.0


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _set_yaw(q, yaw):
    q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def obj_xy(o) -> Tuple[float, float]:
    p = o.kinematics.initial_pose_with_covariance.pose.position
    return p.x, p.y


def match_target(objects: Sequence, gt_xy: Optional[Tuple[float, float]], match_m: float = MATCH_M
                 ) -> Optional[int]:
    """Index of the object nearest the ground-truth position within match_m, else None."""
    if gt_xy is None:
        return None
    best = None
    for i, o in enumerate(objects):
        x, y = obj_xy(o)
        d = math.hypot(x - gt_xy[0], y - gt_xy[1])
        if d <= match_m and (best is None or d < best[0]):
            best = (d, i)
    return None if best is None else best[1]


def _shift_pose(pose, dx, dy):
    pose.position.x += dx
    pose.position.y += dy


def pos_bias(o, long_m: float, lat_m: float):
    k = o.kinematics
    yaw = _yaw(k.initial_pose_with_covariance.pose.orientation)
    dx = long_m * math.cos(yaw) - lat_m * math.sin(yaw)
    dy = long_m * math.sin(yaw) + lat_m * math.cos(yaw)
    _shift_pose(k.initial_pose_with_covariance.pose, dx, dy)
    for path in k.predicted_paths:
        for p in path.path:
            _shift_pose(p, dx, dy)


def vel_scale(o, k_: float):
    k = o.kinematics
    tw = k.initial_twist_with_covariance.twist
    tw.linear.x *= k_
    tw.linear.y *= k_
    x0, y0 = obj_xy(o)
    for path in k.predicted_paths:
        for p in path.path:
            p.position.x = x0 + k_ * (p.position.x - x0)
            p.position.y = y0 + k_ * (p.position.y - y0)


def class_flip(o, label: int):
    for c in o.classification:
        c.label = int(label)


def pred_cv(o, horizon_s: float = 6.0, PredictedPath=None):
    """One straight constant-velocity path along the object's heading, same time step and
    point type as its first existing path."""
    k = o.kinematics
    if not k.predicted_paths:
        return
    proto = k.predicted_paths[0]
    dt = proto.time_step.sec + proto.time_step.nanosec * 1e-9 or 0.5
    pose0 = k.initial_pose_with_covariance.pose
    yaw = _yaw(pose0.orientation)
    tw = k.initial_twist_with_covariance.twist
    v = math.hypot(tw.linear.x, tw.linear.y)
    vh = yaw + math.atan2(tw.linear.y, tw.linear.x) if v > 0.1 else yaw
    n = max(2, int(round(horizon_s / dt)) + 1)
    new = copy.deepcopy(proto)
    pts = []
    for i in range(n):
        p = copy.deepcopy(pose0)
        p.position.x += v * i * dt * math.cos(vh)
        p.position.y += v * i * dt * math.sin(vh)
        pts.append(p)
    new.path = pts
    new.confidence = 1.0
    k.predicted_paths = [new]


def make_ghost(template, x: float, y: float, yaw: float, shape=(4.5, 1.8, 1.5), label: int = 1,
               horizon_s: float = 6.0, dt: float = 0.5, uuid_bytes: Optional[bytes] = None):
    """A stopped car at (x, y, yaw), built from a template PredictedObject (any recorded
    one) so every field has the right type."""
    o = copy.deepcopy(template)
    if uuid_bytes is not None:
        o.object_id.uuid = list(uuid_bytes)
    o.existence_probability = 1.0
    del o.classification[1:]
    if o.classification:
        o.classification[0].label = int(label)
        o.classification[0].probability = 1.0
    k = o.kinematics
    pose = k.initial_pose_with_covariance.pose
    pose.position.x, pose.position.y = float(x), float(y)
    _set_yaw(pose.orientation, yaw)
    tw = k.initial_twist_with_covariance.twist
    tw.linear.x = tw.linear.y = tw.angular.z = 0.0
    o.shape.dimensions.x, o.shape.dimensions.y, o.shape.dimensions.z = map(float, shape)
    o.shape.footprint.points = []
    if k.predicted_paths:
        path = k.predicted_paths[0]
        del k.predicted_paths[1:]
        path.path = [copy.deepcopy(pose) for _ in range(int(horizon_s / dt) + 1)]
        path.time_step.sec, path.time_step.nanosec = int(dt), int((dt % 1) * 1e9)
        path.confidence = 1.0
    return o


class ObjectFault:
    """Stateful application of one fault to a stream of PredictedObjects messages.

    apply(msg, t, gt_xy, ego_xy, ghost_pose) -> (msg_out or None, info). `msg_out` is a
    modified deep copy (the input is never changed); None means "publish nothing now"
    (delay buffers it: call `due(t)` for released messages). info = {'target': idx or None,
    'modified': bool}.
    """

    def __init__(self, fault: str, params: dict, template_factory: Optional[Callable] = None):
        if fault not in FAULTS:
            raise ValueError(f'object fault {fault!r}; known: {FAULTS}')
        self.fault, self.p = fault, dict(params)
        self.target_mode = self.p.get('target', 'hazard')
        self.match_m = float(self.p.get('match_m', MATCH_M))
        self._buf: List[Tuple[float, object]] = []
        self._template = None
        self.revealed = False

    def _targets(self, objs, gt_xy) -> List[int]:
        if self.target_mode == 'all':
            return list(range(len(objs)))
        i = match_target(objs, gt_xy, self.match_m)
        return [] if i is None else [i]

    def apply(self, msg, t: float, gt_xy=None, ego_xy=None, ghost_pose=None):
        f, p = self.fault, self.p
        if msg.objects and self._template is None:
            self._template = copy.deepcopy(msg.objects[0])
        if f == 'delay':
            self._buf.append((t + float(p.get('delay_s', 0.5)), msg))
            return None, {'target': None, 'modified': True}
        out = copy.deepcopy(msg)
        objs = out.objects
        if f == 'ghost':
            if ghost_pose is None or self._template is None:
                return out, {'target': None, 'modified': False}
            x, y, yaw = ghost_pose
            g = make_ghost(self._template, x, y, yaw, label=int(p.get('label', 1)),
                           uuid_bytes=bytes(range(16)))
            objs.append(g)
            return out, {'target': len(objs) - 1, 'modified': True}
        idx = self._targets(objs, gt_xy)
        if not idx:
            return out, {'target': None, 'modified': False}
        if f == 'drop':
            for i in sorted(idx, reverse=True):
                del objs[i]
        elif f == 'late':
            if not self.revealed and ego_xy is not None and gt_xy is not None:
                if math.hypot(ego_xy[0] - gt_xy[0], ego_xy[1] - gt_xy[1]) <= float(p.get('reveal_m', 25.0)):
                    self.revealed = True
            if self.revealed:
                return out, {'target': idx[0], 'modified': False, 'revealed': True}
            for i in sorted(idx, reverse=True):
                del objs[i]
        elif f == 'pos_bias':
            for i in idx:
                pos_bias(objs[i], float(p.get('long_m', 0.0)), float(p.get('lat_m', 0.0)))
        elif f == 'vel_scale':
            for i in idx:
                vel_scale(objs[i], float(p.get('k', 0.5)))
        elif f == 'class_flip':
            for i in idx:
                class_flip(objs[i], int(p.get('label', 7)))
        elif f == 'pred_cv':
            for i in idx:
                pred_cv(objs[i], float(p.get('horizon_s', 6.0)))
        return out, {'target': idx[0], 'modified': True}

    def due(self, t: float) -> list:
        """Messages whose delay has elapsed (delay fault only), oldest first."""
        out = [m for (tt, m) in self._buf if tt <= t]
        self._buf = [(tt, m) for (tt, m) in self._buf if tt > t]
        return out
