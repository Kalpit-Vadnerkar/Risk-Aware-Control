#!/usr/bin/env python3
"""Object fault relay: /perception/object_recognition/objects -> objects_filtered (2026-12-07).

Replaces object_relay.py for campaigns whose fault block has `object_fault` (step 2). Without
a fault, or before onset, it copies the message unchanged. The faults themselves are
object_faults.py (pure, tested on recorded messages).

Inputs besides the objects: the scripted actor's ground truth (/rac/hazard/ground_truth,
from hazard_director.py) to pick the target and the onset, and the ego's ground-truth pose
for `late` (reveal distance) and `ghost` (placed on the route ahead).

Log (fault_log.jsonl, merged by the runner): object_fault_startup, object_fault_on,
object_fault_stats (every 5 s while on: in / out / modified / target matched),
object_fault_off, object_wiring_error, object_fault_noop.

Onset (`object_params.onset`): hazard (default; when the actor's ground truth appears, plus
onset_delay_s), immediate, or route (the ego passes onset_s, or 20 m into the goal's first
scenario spot of kind onset_spot, e.g. a ghost on a lead_brake straight). duration_s ends it.

Silent no-op guards:
  - wiring: the planning nodes must subscribe to objects_filtered and this node must be its
    only publisher (else the stock object_relay is also running, or planning reads objects);
  - effect: once on, a targeted fault must have matched the target in >= 1 message while the
    actor was within 60 m of the ego, else object_fault_noop at the end
    (run_experiments.object_issues marks the trial invalid).
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import hazard_scenarios as HS  # noqa: E402
import object_faults as OF  # noqa: E402

from autoware_perception_msgs.msg import DetectedObjects, PredictedObjects  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
IN_TOPIC = '/perception/object_recognition/objects'
OUT_TOPIC = '/perception/object_recognition/objects_filtered'
GT_TOPIC = '/rac/hazard/ground_truth'
EGO_TOPIC = '/awsim/ground_truth/localization/kinematic_state'
QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=5)
BEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                  history=HistoryPolicy.KEEP_LAST, depth=5)
PLANNING_HINT = 'planner'          # behavior_path_planner / motion_velocity_planner etc.
NOOP_RANGE_M = 60.0
TELEPORT_JUMP_M = 20.0


class ObjectFaultInjector(Node):

    def __init__(self, fault, params, log_file, goals):
        super().__init__('object_fault_injector', parameter_overrides=[
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.declare_parameter('active_goal_id', '')
        self.fault_name, self.p = fault, dict(params)
        self._fh = open(log_file, 'a') if log_file else None
        self._lock = threading.Lock()
        arcs = json.load(open(os.path.join(REPO, 'experiments', 'configs', 'route_arcs.json')))['goals']
        self._frames = {g: HS.RouteFrame(arcs[g]['xy']) for g in goals if g in arcs}
        self._pub = self.create_publisher(PredictedObjects, OUT_TOPIC, QOS)
        self.create_subscription(PredictedObjects, IN_TOPIC, self._on_objects, QOS)
        self.create_subscription(DetectedObjects, GT_TOPIC, self._on_gt, QOS)
        self.create_subscription(Odometry, EGO_TOPIC, self._on_ego, BEST)
        self._new_trial(None)
        self._last_xy = None
        self._stop = threading.Event()
        self._checks_at = [5.0, 20.0]
        self._t0 = time.time()
        threading.Thread(target=self._tick_loop, daemon=True).start()
        self.get_logger().info(f'ObjectFaultInjector ready: fault={fault} params={params}')

    def _new_trial(self, goal):
        self._goal = goal
        self._fault = OF.ObjectFault(self.fault_name, self.p) if self.fault_name else None
        self._on = False
        self._t_gt_first = None
        self._gt_xy = None
        self._ego_xy = None
        self._prog = HS.Progress(self._frames[goal]) if goal in self._frames else None
        self._ego_s = None
        self._stats = {'in': 0, 'out': 0, 'modified': 0, 'matched': 0, 'matched_near': 0, 'near_msgs': 0}
        self._ended_logged = False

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
            self.get_logger().error(f'[object_fault_log] {line}')
        elif level == 'warn':
            self.get_logger().warn(f'[object_fault_log] {line}')
        else:
            self.get_logger().info(f'[object_fault_log] {line}')

    # ── inputs ─────────────────────────────────────────────────────────────
    def _on_ego(self, m: Odometry):
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        goal = self.get_parameter('active_goal_id').get_parameter_value().string_value or None
        with self._lock:
            jump = self._last_xy is not None and math.hypot(x - self._last_xy[0], y - self._last_xy[1]) > TELEPORT_JUMP_M
            self._last_xy = (x, y)
            if jump or goal != self._goal:
                self._end_episode('trial_reset')
                self._new_trial(goal)
            self._ego_xy = (x, y)
            if self._prog is not None:
                self._ego_s, _ = self._prog.update(x, y)

    def _on_gt(self, m: DetectedObjects):
        t = self.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            if m.objects:
                p = m.objects[0].kinematics.pose_with_covariance.pose.position
                self._gt_xy = (p.x, p.y)
                if self._t_gt_first is None:
                    self._t_gt_first = t
            else:
                if self._gt_xy is not None and self._on:
                    self._end_episode('actor_gone')
                self._gt_xy = None

    def _route_onset_s(self):
        """onset: route -> the ego's route arc length that switches the fault on: onset_s, or the
        start of the goal's first scenario spot of kind onset_spot (scenario_spots.json) + 20 m."""
        if self.p.get('onset_s') is not None:
            return float(self.p['onset_s'])
        if not hasattr(self, '_spots'):
            f = os.path.join(REPO, 'experiments', 'configs', 'scenario_spots.json')
            self._spots = json.load(open(f)) if os.path.exists(f) else None
        try:
            c = HS.resolve_spot({'kind': self.p.get('onset_spot', 'lead_brake'), 'spot': self.p.get('spot')},
                                self._goal, self._spots)
            return c['spot_s'] + 20.0
        except Exception as exc:
            if not getattr(self, '_onset_err', False):
                self._onset_err = True
                self._log('object_fault_config_error', {'error': repr(exc)}, level='error')
            return None

    def _onset_reached(self, t):
        onset = self.p.get('onset', 'hazard')
        if onset == 'immediate':
            return self._ego_xy is not None
        if onset == 'route':
            s0 = self._route_onset_s()
            return s0 is not None and self._ego_s is not None and self._ego_s >= s0
        return self._t_gt_first is not None and t - self._t_gt_first >= float(self.p.get('onset_delay_s', 0.0))

    def _ghost_pose(self):
        if self.fault_name != 'ghost' or self._prog is None or self._ego_s is None:
            return None
        s = self._ego_s + float(self.p.get('ghost_ahead_m', 30.0))
        return self._prog.f.pose(s, float(self.p.get('lat_m', 0.0)))

    def _on_objects(self, msg: PredictedObjects):
        t = self.get_clock().now().nanoseconds * 1e-9
        with self._lock:
            self._stats['in'] += 1
            if self._fault is None or self._ended_logged:
                self._pub.publish(msg)
                self._stats['out'] += 1
                return
            if not self._on and self._onset_reached(t):
                self._on = True
                self._t_on = t
                self._log('object_fault_on', {'fault': self.fault_name, 'params': self.p,
                                              'goal': self._goal, 'gt_xy': self._gt_xy, 'ego_xy': self._ego_xy})
            if not self._on:
                self._pub.publish(msg)
                self._stats['out'] += 1
                return
            if self.p.get('duration_s') is not None and t - self._t_on >= float(self.p['duration_s']):
                self._end_episode('duration')
                self._pub.publish(msg)
                self._stats['out'] += 1
                return
            out, info = self._fault.apply(msg, t, self._gt_xy, self._ego_xy, self._ghost_pose())
            near = (self._gt_xy is not None and self._ego_xy is not None and
                    math.hypot(self._gt_xy[0] - self._ego_xy[0], self._gt_xy[1] - self._ego_xy[1]) <= NOOP_RANGE_M)
            self._stats['near_msgs'] += int(near)
            if info.get('target') is not None:
                self._stats['matched'] += 1
                self._stats['matched_near'] += int(near)
            if info.get('modified'):
                self._stats['modified'] += 1
            if info.get('revealed') and not getattr(self, '_reveal_logged', False):
                self._reveal_logged = True
                self._log('object_fault_revealed', {'ego_gt_m': math.hypot(self._gt_xy[0] - self._ego_xy[0],
                                                                         self._gt_xy[1] - self._ego_xy[1])})
            if out is not None:
                self._pub.publish(out)
                self._stats['out'] += 1
            for m in self._fault.due(t):
                self._pub.publish(m)
                self._stats['out'] += 1

    def _end_episode(self, reason):
        if self._on and not self._ended_logged:
            self._ended_logged = True
            self._log('object_fault_off', {'reason': reason, 'stats': self._stats})
            targeted = self.fault_name not in ('ghost', 'delay') and self.p.get('target', 'hazard') == 'hazard'
            if targeted and self._stats['near_msgs'] > 0 and self._stats['matched_near'] == 0:
                self._log('object_fault_noop', {'reason': 'target never matched while the actor was within '
                                                f'{NOOP_RANGE_M:.0f} m', 'stats': self._stats}, level='error')
            if self._fault is not None:
                for m in self._fault.due(1e18):       # flush a delay buffer
                    self._pub.publish(m)

    # ── wiring check ───────────────────────────────────────────────────────
    def selfcheck(self, reason):
        subs = [i.node_name for i in self.get_subscriptions_info_by_topic(OUT_TOPIC)]
        pubs = [i.node_name for i in self.get_publishers_info_by_topic(OUT_TOPIC)]
        raw_subs = [i.node_name for i in self.get_subscriptions_info_by_topic(IN_TOPIC)]
        ok = any(PLANNING_HINT in n for n in subs) and pubs == ['object_fault_injector']
        self._log('object_selfcheck', {'reason': reason, 'ok': ok, 'out_subscribers': subs,
                                       'out_publishers': pubs, 'in_subscribers': raw_subs})
        if not ok:
            self._log('object_wiring_error', {'reason': reason, 'out_subscribers': subs, 'out_publishers': pubs,
                                              'hint': 'planning must read objects_filtered and object_relay.py '
                                                      'must not run alongside'}, level='error')
        return ok

    def _tick_loop(self):
        nxt = time.time() + 5.0
        while not self._stop.wait(0.5):
            el = time.time() - self._t0
            if self._checks_at and el >= self._checks_at[0]:
                self._checks_at.pop(0)
                self.selfcheck(f'startup+{el:.0f}s')
            if time.time() >= nxt:
                nxt = time.time() + 5.0
                with self._lock:
                    if self._on and not self._ended_logged:
                        self._log('object_fault_stats', {'stats': dict(self._stats)})

    def shutdown(self):
        self._stop.set()
        with self._lock:
            self._end_episode('shutdown')
        self._log('object_fault_shutdown', {})
        if self._fh:
            self._fh.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--object-fault', choices=OF.FAULTS, default=None)
    ap.add_argument('--object-params', default='{}')
    ap.add_argument('--log-file', default='/tmp/rac_object_fault_log.jsonl')
    ap.add_argument('--zone-goals', default='')
    a = ap.parse_args()
    p = json.loads(a.object_params)
    goals = [g for g in a.zone_goals.split(',') if g]
    with open(a.log_file, 'w') as f:
        f.write(json.dumps({'event': 'object_fault_startup', 'object_fault': a.object_fault, 'object_params': p,
                            'zone_goals': goals, 'wall_time': time.time()}) + '\n')
    rclpy.init()
    node = ObjectFaultInjector(a.object_fault, p, a.log_file, goals)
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
