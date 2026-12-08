#!/usr/bin/env python3
"""Step-2 hazard director: spawns and moves one scripted actor in AWSIM (2026-12-07).

The scenario logic (where, when, how the actor moves) is `hazard_scenarios.py`; this node
only feeds it the ego's ground-truth pose and turns its events into messages:

  out  /simulation/dummy_perception_publisher/object_info  tier4_simulation_msgs/DummyObject
       (AWSIM RVIZNPCSpawner: spawn / move last / delete all; semantics in hazard_scenarios)
  out  /rac/hazard/ground_truth   autoware_perception_msgs/DetectedObjects, the commanded actor
       (empty list when none), at every step; record profile `perception` records it
  out  /rac/hazard/future         nav_msgs/Path, the actor's ground-truth future at 0.1 s steps
       (scenario copy stepped with the ego carrying on), 5 Hz: the risk supervisor's scene oracle
  in   /awsim/ground_truth/localization/kinematic_state   ego pose and speed
  in   /perception/object_recognition/tracking/objects     did Autoware's tracker see it?

Silent no-op guard (the actor never appearing is the step-2 analogue of a fault that never
reached Autoware): after a spawn, the nearest tracked object within SEEN_RADIUS_M of the
commanded position must appear while the ego is within SEEN_RANGE_M. The log carries
`hazard_spawned`, `hazard_seen` (latency, ego distance) or `hazard_not_seen`, and
`hazard_end` (reason). run_experiments.hazard_issues() marks a trial invalid on
`hazard_not_spawned` / `hazard_not_seen`.

The tracker check reads tracking/objects, upstream of the object relay, so an object fault
injected on objects_filtered (object_fault_injector.py) does not hide the actor from it.

Per-trial goal: ROS parameter `active_goal_id` (set by the runner, like the fault injectors).
A teleport of the ego (> 20 m between poses) is a trial reset: the actor is deleted and the
scenario restarts for the current goal.
"""
import argparse
import json
import math
import os
import sys
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hazard_scenarios as HS  # noqa: E402

import copy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Odometry, Path  # noqa: E402
from autoware_perception_msgs.msg import (DetectedObject, DetectedObjects, ObjectClassification,  # noqa: E402
                                          Shape, TrackedObjects)
from tier4_simulation_msgs.msg import DummyObject  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SPOTS_FILE = os.path.join(REPO, 'experiments', 'configs', 'scenario_spots.json')
DUMMY_TOPIC = '/simulation/dummy_perception_publisher/object_info'
GT_OUT_TOPIC = '/rac/hazard/ground_truth'
FUTURE_TOPIC = '/rac/hazard/future'      # the actor's ground-truth future, 0.1 s steps (scene oracle)
FUTURE_S = 20.0
FUTURE_HZ = 5.0
EGO_GT_TOPIC = '/awsim/ground_truth/localization/kinematic_state'
TRACK_TOPIC = '/perception/object_recognition/tracking/objects'
TELEPORT_JUMP_M = 20.0
SEEN_RADIUS_M = 3.0
SEEN_RANGE_M = 40.0          # ego-actor distance below which the tracker must have it
SEEN_GRACE_S = 3.0           # ... for this long, before hazard_not_seen
MOVE_HZ = 30.0
RELIABLE = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST, depth=10)
BEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                  history=HistoryPolicy.KEEP_LAST, depth=5)


def yaw_quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def dummy_msg(stamp, action, label, x=0.0, y=0.0, yaw=0.0, v=0.0, shape=(4.5, 1.8, 1.5), oid=None):
    m = DummyObject()
    m.header.stamp = stamp
    m.header.frame_id = 'map'
    m.id.uuid = list((oid or uuid.uuid4()).bytes)
    p = m.initial_state.pose_covariance.pose
    p.position.x, p.position.y, p.position.z = float(x), float(y), 0.0
    q = p.orientation
    q.x, q.y, q.z, q.w = yaw_quat(yaw)
    m.initial_state.twist_covariance.twist.linear.x = float(v)
    m.classification.label = int(label)
    m.classification.probability = 1.0
    m.shape.type = Shape.BOUNDING_BOX
    m.shape.dimensions.x, m.shape.dimensions.y, m.shape.dimensions.z = map(float, shape)
    m.max_velocity, m.min_velocity = 50.0, -50.0
    m.action = int(action)
    return m


def gt_msg(stamp, gt):
    out = DetectedObjects()
    out.header.stamp = stamp
    out.header.frame_id = 'map'
    if gt is None:
        return out
    o = DetectedObject()
    o.existence_probability = 1.0
    c = ObjectClassification()
    c.label, c.probability = int(gt['label']), 1.0
    o.classification = [c]
    k = o.kinematics
    k.pose_with_covariance.pose.position.x = gt['x']
    k.pose_with_covariance.pose.position.y = gt['y']
    q = k.pose_with_covariance.pose.orientation
    q.x, q.y, q.z, q.w = yaw_quat(gt['yaw'])
    k.has_twist = True
    # twist in the object frame (Autoware convention): longitudinal, lateral
    c_, s_ = math.cos(gt['yaw']), math.sin(gt['yaw'])
    k.twist_with_covariance.twist.linear.x = c_ * gt['vx'] + s_ * gt['vy']
    k.twist_with_covariance.twist.linear.y = -s_ * gt['vx'] + c_ * gt['vy']
    k.orientation_availability = 1
    o.shape.type = Shape.BOUNDING_BOX
    o.shape.dimensions.x, o.shape.dimensions.y, o.shape.dimensions.z = map(float, gt['shape'])
    out.objects = [o]
    return out


class HazardDirector(Node):

    def __init__(self, scenario_cfg: dict, log_file: str, spots_file: str, goals):
        super().__init__('hazard_director', parameter_overrides=[
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.declare_parameter('active_goal_id', '')
        self.cfg = scenario_cfg
        self._fh = open(log_file, 'a') if log_file else None
        self._lock = threading.Lock()
        arcs = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'route_arcs.json')))['goals']
        self._frames = {g: HS.RouteFrame(arcs[g]['xy']) for g in goals if g in arcs}
        self._spots = json.load(open(spots_file)) if os.path.exists(spots_file) else None
        self._pub = self.create_publisher(DummyObject, DUMMY_TOPIC, RELIABLE)
        self._gt_pub = self.create_publisher(DetectedObjects, GT_OUT_TOPIC, RELIABLE)
        self._fut_pub = self.create_publisher(Path, FUTURE_TOPIC, RELIABLE)
        self._t_fut = 0.0
        self.create_subscription(Odometry, EGO_GT_TOPIC, self._on_ego, BEST)
        self.create_subscription(TrackedObjects, TRACK_TOPIC, self._on_tracks, BEST)
        self._reset_state(None)
        self._last_xy = None
        self._outbox = []                   # [(not_before_wall, kind, msg)]
        self._last_cmd_wall = 0.0
        self._last_move_wall = 0.0
        self._stop = threading.Event()
        threading.Thread(target=self._pump, daemon=True).start()
        self.get_logger().info(f'HazardDirector ready: {scenario_cfg}')

    # ── state ──────────────────────────────────────────────────────────────
    def _reset_state(self, goal):
        self._goal = goal
        self._sc = None
        self._prog = None
        self._seen = None
        self._near_since = None
        self._not_seen_logged = False
        self._end_logged = False
        self._gt = None
        if goal is None:
            return
        frame = self._frames.get(goal)
        if frame is None:
            self._log('hazard_config_error', {'goal': goal, 'error': 'goal not in route_arcs / zone goals'},
                      level='error')
            return
        try:
            cfg = HS.resolve_spot(self.cfg, goal, self._spots)
            self._sc = HS.make_scenario(cfg, frame)
            self._prog = HS.Progress(frame)
            self._log('hazard_armed', {'goal': goal, 'scenario': cfg})
        except Exception as exc:
            self._log('hazard_config_error', {'goal': goal, 'error': repr(exc)}, level='error')

    def _log(self, event, extra=None, level='info'):
        try:
            sim = self.get_clock().now().nanoseconds * 1e-9
        except Exception:
            sim = 0.0
        rec = {'event': event, 'wall_time': time.time(), 'sim_time_sec': sim}
        if extra:
            rec.update(extra)
        line = json.dumps(rec, default=float)
        if self._fh:
            self._fh.write(line + '\n')
            self._fh.flush()
        # one call line per severity: rclpy raises if one call site changes severity
        if level == 'error':
            self.get_logger().error(f'[hazard_log] {line}')
        elif level == 'warn':
            self.get_logger().warn(f'[hazard_log] {line}')
        else:
            self.get_logger().info(f'[hazard_log] {line}')

    # ── inputs ─────────────────────────────────────────────────────────────
    def _on_ego(self, msg: Odometry):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        v = abs(msg.twist.twist.linear.x)
        t = self.get_clock().now().nanoseconds * 1e-9
        goal = self.get_parameter('active_goal_id').get_parameter_value().string_value or None
        with self._lock:
            jump = self._last_xy is not None and math.hypot(x - self._last_xy[0], y - self._last_xy[1]) > TELEPORT_JUMP_M
            self._last_xy = (x, y)
            if jump or goal != self._goal:
                if self._sc is not None and self._sc.phase == 'active':
                    self._queue('delete', self._delete_all())
                    self._log('hazard_end', {'reason': 'trial_reset'})
                if jump:
                    self._log('hazard_trial_reset_detected', {'goal': goal})
                self._reset_state(goal)
            if self._sc is None or self._sc.phase == 'done':
                self._publish_gt(None)
                return
            s, d = self._prog.update(x, y)
            self._ego = (t, x, y, v, s)
            events = self._sc.step(t, s, d, v)
            for e in events:
                self._handle(e, t)
            self._maybe_log_end()
            self._gt = self._sc.ground_truth(t)
            self._publish_gt(self._gt)
            if self._gt is not None and time.time() - self._t_fut >= 1.0 / FUTURE_HZ:
                self._t_fut = time.time()
                self._publish_future(t, s, v)
            if self._gt is not None:
                self._check_seen(t, x, y)

    def _on_tracks(self, msg: TrackedObjects):
        with self._lock:
            gt = self._gt
            if gt is None or self._seen is not None:
                return
            best = None
            for o in msg.objects:
                p = o.kinematics.pose_with_covariance.pose.position
                dd = math.hypot(p.x - gt['x'], p.y - gt['y'])
                if dd <= SEEN_RADIUS_M and (best is None or dd < best[0]):
                    best = (dd, o.classification[0].label if o.classification else -1)
            if best is not None:
                t, ex, ey, ev, es = self._ego
                self._seen = t
                self._log('hazard_seen', {'t_since_spawn_s': t - self._sc.t_spawn, 'match_m': best[0],
                                          'tracked_label': best[1],
                                          'ego_dist_m': math.hypot(ex - gt['x'], ey - gt['y']),
                                          'ego_speed_mps': ev})

    def _check_seen(self, t, x, y):
        if self._seen is not None or self._not_seen_logged:
            return
        dist = math.hypot(x - self._gt['x'], y - self._gt['y'])
        if dist <= SEEN_RANGE_M:
            self._near_since = self._near_since if self._near_since is not None else t
            if t - self._near_since >= SEEN_GRACE_S:
                self._not_seen_logged = True
                self._log('hazard_not_seen', {'ego_dist_m': dist, 'near_for_s': t - self._near_since,
                                              'hint': 'spawn failed (ray cast / bad pose) or the tracker '
                                                      'never picked it up'}, level='error')

    # ── outputs ────────────────────────────────────────────────────────────
    def _handle(self, e: HS.Event, t):
        stamp = self.get_clock().now().to_msg()
        sc = self._sc
        if e.kind in ('spawn', 'refresh'):
            d = e.data
            self._queue(e.kind, dummy_msg(stamp, HS.AWSIM_ACTION_SPAWN, d['label'], d['x'], d['y'],
                                          d['yaw'], 0.0, sc.shape))
            self._log('hazard_spawned' if e.kind == 'spawn' else 'hazard_refresh',
                      {**d, 'kind': sc.kind, 'trigger': sc.trigger, 'shape': sc.shape})
        elif e.kind == 'move':
            d = e.data
            self._queue('move', dummy_msg(stamp, HS.AWSIM_ACTION_MOVE, d['label'], d['x'], d['y'], d['yaw'],
                                          0.0, sc.shape))
        elif e.kind == 'delete':
            self._queue('delete', self._delete_all())
        elif e.kind == 'phase':
            self._log('hazard_phase', e.data)

    def _maybe_log_end(self):
        sc = self._sc
        if sc is None or sc.phase != 'done' or self._end_logged:
            return
        self._end_logged = True
        if sc.t_spawn is None:
            self._log('hazard_not_spawned', {'reason': sc.end_reason}, level='error')
        self._log('hazard_end', {'reason': sc.end_reason, 'seen': self._seen is not None,
                                 'active_s': (self._ego[0] - sc.t_spawn) if sc.t_spawn is not None else None})

    def _delete_all(self):
        return dummy_msg(self.get_clock().now().to_msg(), HS.AWSIM_ACTION_SPAWN, 0)

    def _queue(self, kind, msg):
        """Spawn / delete messages keep SPAWNER_GAP_S apart and from moves (the spawner
        handles one per physics frame; the latest wins). Moves are throttled to MOVE_HZ and
        replace any move still waiting."""
        now = time.time()
        if kind == 'move':
            self._outbox = [o for o in self._outbox if o[1] != 'move']
            self._outbox.append((max(now, self._last_move_wall + 1.0 / MOVE_HZ), kind, msg))
        else:
            last = max([o[0] for o in self._outbox if o[1] != 'move'] + [self._last_cmd_wall])
            self._outbox.append((max(now, last + HS.SPAWNER_GAP_S), kind, msg))
        self._outbox.sort(key=lambda o: o[0])

    def _pump(self):
        while not self._stop.wait(0.005):
            now = time.time()
            with self._lock:
                due = [o for o in self._outbox if o[0] <= now]
                if not due:
                    continue
                o = due[0]
                if o[1] == 'move' and now - self._last_cmd_wall < HS.SPAWNER_GAP_S:
                    continue
                self._outbox.remove(o)
                self._pub.publish(o[2])
                if o[1] == 'move':
                    self._last_move_wall = now
                else:
                    self._last_cmd_wall = now

    def _publish_future(self, t, ego_s, ego_v):
        """Ground-truth future of the actor: a copy of the scenario stepped forward with the ego
        carrying on along the route at its current speed (what happens if nothing changes). For
        the risk supervisor's scene prediction (oracle; a learned predictor replaces it).
        Intent is frozen (Scenario.freeze_intent): a manoeuvre appears in the future only once it
        has started."""
        c = copy.deepcopy(self._sc).freeze_intent()
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        s_ = ego_s
        for k in range(int(FUTURE_S / 0.1)):
            tk = t + (k + 1) * 0.1
            s_ += ego_v * 0.1
            c.step(tk, s_, 0.0, ego_v)
            g = c.ground_truth(tk)
            if g is None:
                break
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = g['x'], g['y']
            q = ps.pose.orientation
            q.x, q.y, q.z, q.w = yaw_quat(g['yaw'])
            msg.poses.append(ps)
        self._fut_pub.publish(msg)

    def _publish_gt(self, gt):
        self._gt_pub.publish(gt_msg(self.get_clock().now().to_msg(), gt))

    def shutdown(self):
        self._stop.set()
        try:
            self._pub.publish(self._delete_all())
        except Exception:
            pass
        self._log('hazard_shutdown', {})
        if self._fh:
            self._fh.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', required=True, help='JSON of the campaign scenario block')
    ap.add_argument('--log-file', default='/tmp/rac_hazard_log.jsonl')
    ap.add_argument('--spots', default=SPOTS_FILE)
    ap.add_argument('--zone-goals', default='')
    ap.add_argument('--goal', default='', help='initial active_goal_id (the runner sets it per trial)')
    a = ap.parse_args()
    cfg = json.loads(a.scenario)
    goals = [g for g in a.zone_goals.split(',') if g] or ([a.goal] if a.goal else [])
    with open(a.log_file, 'w') as f:
        f.write(json.dumps({'event': 'hazard_startup', 'scenario': cfg, 'zone_goals': goals,
                            'wall_time': time.time()}) + '\n')
    rclpy.init()
    node = HazardDirector(cfg, a.log_file, a.spots, goals)
    if a.goal:
        node.set_parameters([rclpy.Parameter('active_goal_id', rclpy.Parameter.Type.STRING, a.goal)])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
