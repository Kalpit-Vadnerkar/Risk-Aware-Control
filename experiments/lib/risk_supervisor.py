#!/usr/bin/env python3
"""Risk supervisor: the risk loop live, editing Autoware's trajectory when needed (2026-12-07).

Every cycle (Params.cycle_s, 0.2 s since 2026-12-08) runs experiments/lib/risk_loop.Loop on:
  Autoware's plan   /planning/trajectory_autoware (with --traj-relay), else /planning/trajectory
  ego               /localization/kinematic_state (the stack's own estimate)
  road users        /perception/object_recognition/objects: current states only. Their futures
                    come from the scene predictor, never from Autoware's predictions:
                      - the scripted step-2 actor: its ground-truth future /rac/hazard/future
                        (nav_msgs/Path at 0.1 s steps, hazard_director.py), matched to the
                        perceived object nearest its ground truth /rac/hazard/ground_truth
                      - everything else: constant velocity along the heading (a stand-in for a
                        learned predictor; `--scene-delay` emulates its latency)
  stop factors      /planning/planning_factors/{traffic_light, stop_line, crosswalk, ...}: a fresh
                    STOP means Autoware's stop is legitimate (no keep-going pass)

Outputs:
  --mode active  /rac/risk/trajectory (autoware_planning_msgs/Trajectory: the edit, from the ego,
                 5 m behind, >= the horizon ahead, accelerations filled), then /rac/risk/command
                 (std_msgs/String JSON: mode follow | override | pass, action, gaps); the relay
                 (trajectory_relay.py) applies it
  --mode shadow  /rac/risk/decision only (same JSON); nothing reaches Autoware
Log (JSONL, merged into fault_log.jsonl by the runner): risk_startup, risk_ready, risk_cycle (every
cycle: action, mode, follow gap, step time), risk_override_start / _end, risk_pass_start / _end,
risk_error. Needs experiments/analysis/risk_loop/sdf_full.npz
(python3 experiments/scripts/risk_loop_offline.py --build-sdf).
"""
import argparse
import json
import math
import os
import sys
import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import risk_loop as RL  # noqa: E402
import risk_traj as RT  # noqa: E402

from autoware_perception_msgs.msg import DetectedObjects, PredictedObjects  # noqa: E402
from autoware_planning_msgs.msg import Trajectory  # noqa: E402
from nav_msgs.msg import Odometry, Path  # noqa: E402
from std_msgs.msg import String  # noqa: E402

STOP_FACTOR_MODULES = ('traffic_light', 'stop_line', 'crosswalk', 'walkway', 'intersection',
                       'intersection_occlusion', 'no_stopping_area', 'detection_area', 'blind_spot',
                       'virtual_traffic_light', 'merge_from_private')
STOP_FACTOR_FRESH_S = 1.0
QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=1)
BEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                  history=HistoryPolicy.KEEP_LAST, depth=1)


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RiskSupervisor(Node):

    def __init__(self, mode, responses, log_file, scene_delay, plan_topic, params=None):
        super().__init__('risk_supervisor', parameter_overrides=[
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.mode = mode
        self.p = RL.Params(mode=responses, **(params or {}))
        self.loop = RL.Loop(self.p)
        self.scene_delay = scene_delay
        self._fh = open(log_file, 'a') if log_file else None
        self._lock = threading.Lock()
        self._plan = None
        self._ego = None
        self._objs = deque(maxlen=60)          # (t, agents) for the emulated predictor delay
        self._actor_gt = None
        self._actor_future = None
        self._stop_factor_t = {}
        self._seq = 0
        self._was = 'follow'
        from autoware_internal_planning_msgs.msg import PlanningFactorArray
        self.create_subscription(Trajectory, plan_topic, self._on_plan, QOS)
        self.create_subscription(Odometry, '/localization/kinematic_state', self._on_ego, BEST)
        self.create_subscription(PredictedObjects, '/perception/object_recognition/objects', self._on_objs, BEST)
        self.create_subscription(DetectedObjects, '/rac/hazard/ground_truth', self._on_actor, QOS)
        self.create_subscription(Path, '/rac/hazard/future', self._on_future, QOS)
        for m in STOP_FACTOR_MODULES:
            self.create_subscription(PlanningFactorArray, f'/planning/planning_factors/{m}',
                                     (lambda msg, m=m: self._on_factor(m, msg)), BEST)
        self._pub_traj = self.create_publisher(Trajectory, '/rac/risk/trajectory', QOS)
        self._pub_cmd = self.create_publisher(String, '/rac/risk/command' if mode == 'active' else '/rac/risk/decision', QOS)
        try:
            RL.SDF.get()
        except Exception as exc:
            self._log('risk_error', {'error': f'drivable-area SDF missing: {exc!r}; run '
                                              'risk_loop_offline.py --build-sdf'}, level='error')
            raise
        self._stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()
        self._log('risk_ready', {'mode': mode, 'responses': responses, 'plan_topic': plan_topic,
                                 'scene_delay_s': scene_delay})

    def _log(self, event, extra=None, level='info'):
        try:
            sim = self.get_clock().now().nanoseconds * 1e-9
        except Exception:
            sim = 0.0
        rec = {'event': event, 'wall_time': time.time(), 'sim_time_sec': sim, **(extra or {})}
        line = json.dumps(rec, default=float)
        if self._fh:
            self._fh.write(line + '\n')
            self._fh.flush()
        if level == 'error':
            self.get_logger().error(f'[risk_log] {line}')
        elif event != 'risk_cycle':
            self.get_logger().info(f'[risk_log] {line}')

    # ── inputs ────────────────────────────────────────────────────────────
    def _on_plan(self, msg):
        path = RT.from_msg(msg)
        if len(path) < 2:
            return
        r = RT.resample_xyv(np.c_[path[:, :2], path[:, 3]])
        with self._lock:
            self._plan = r

    def _on_ego(self, m):
        p = m.pose.pose
        with self._lock:
            self._ego = (p.position.x, p.position.y, _yaw(p.orientation), m.twist.twist.linear.x)

    def _on_objs(self, msg):
        t = time.time()
        A = []
        for o in msg.objects:
            k = o.kinematics
            pose = k.initial_pose_with_covariance.pose
            tw = k.initial_twist_with_covariance.twist
            label = o.classification[0].label if o.classification else 0
            A.append([pose.position.x, pose.position.y, _yaw(pose.orientation), math.hypot(tw.linear.x, tw.linear.y),
                      label, o.shape.dimensions.x, o.shape.dimensions.y])
        with self._lock:
            self._objs.append((t, np.array(A, float).reshape(-1, 7)))

    def _on_actor(self, msg):
        with self._lock:
            if msg.objects:
                o = msg.objects[0]
                pos = o.kinematics.pose_with_covariance.pose.position
                self._actor_gt = (pos.x, pos.y, o.shape.dimensions.x, o.shape.dimensions.y)
            else:
                self._actor_gt = None

    def _on_future(self, msg):
        F = np.array([(p.pose.position.x, p.pose.position.y, _yaw(p.pose.orientation)) for p in msg.poses])
        with self._lock:
            self._actor_future = F.reshape(-1, 3)

    def _on_factor(self, module, msg):
        for f in msg.factors:
            if f.behavior == 3 and f.control_points and f.control_points[0].distance > -1.0:   # STOP ahead
                self._stop_factor_t[module] = time.time()

    # ── cycle ─────────────────────────────────────────────────────────────
    def _inputs(self):
        with self._lock:
            if self._plan is None or self._ego is None:
                return None
            target = time.time() - self.scene_delay
            snap = None
            for t, A in self._objs:
                if t <= target:
                    snap = A
            A = snap if snap is not None else (self._objs[-1][1] if self._objs else np.zeros((0, 7)))
            futures = [None] * len(A)
            if self._actor_gt is not None and self._actor_future is not None and len(A):
                d = np.hypot(A[:, 0] - self._actor_gt[0], A[:, 1] - self._actor_gt[1])
                i = int(np.argmin(d))
                if d[i] < 3.0:
                    futures[i] = self._actor_future
            stop_factor = any(time.time() - t < STOP_FACTOR_FRESH_S for t in self._stop_factor_t.values())
            plan = self._plan
            return self._ego, plan, A, futures, stop_factor

    def _run(self):
        # fixed rate: the next cycle is due cycle_s after the previous one was due, not cycle_s
        # after it finished (2026-12-08: waiting after the compute made every period 0.5 s + step)
        due = time.monotonic() + self.p.cycle_s
        while not self._stop.wait(max(0.0, due - time.monotonic())):
            due = max(due + self.p.cycle_s, time.monotonic())
            try:
                self._cycle()
            except Exception as exc:
                self._log('risk_error', {'error': repr(exc)}, level='error')

    def _cycle(self):
        inp = self._inputs()
        if inp is None:
            return
        ego, plan, A, futures, stop_factor = inp
        T = int(round((self.p.horizon_s + 12.0) / RL.DT))
        F = [f if f is not None else np.zeros((0, 3)) for f in futures]
        n = min(len(plan), 200)
        pl = {'xy': plan[:n, :2], 'yaw': plan[:n, 2], 'v': plan[:n, 3], 'n': n}
        t0 = time.perf_counter()
        try:
            act, res, ef, af = self.loop.step(ego, pl, A, F, stop_factor_ahead=stop_factor)
        except ValueError as exc:            # plan does not pass the ego (start / route change)
            self._log('risk_cycle', {'skip': str(exc)})
            return
        step_ms = (time.perf_counter() - t0) * 1e3
        mode = 'pass' if self.loop.passing else ('override' if self.loop.overriding else 'follow')
        f = res['follow']
        dec = {'mode': mode, 'action': act, 'seq': self._seq, 'follow_gap': f['gap'] if np.isfinite(f['gap']) else None,
               'hyp': f['hyp'], 't_ahead': f['t'], 'deferred': self.loop.deferred, 'stop_factor': stop_factor,
               'n_agents': int(len(A)), 'step_ms': round(step_ms, 1), 'v': round(float(ego[3]), 2)}
        self._seq += 1
        if self.mode == 'active' and mode != 'follow' and self.loop.command is not None:
            path = RT.resample_xyv(np.c_[self.loop.command[:, :2], self.loop.command[:, 3]])
            path = RT.with_behind(path)
            why = RT.validate(path, ego[:2], abs(ego[3]))
            if why:
                dec.update(mode='follow', rejected=why)
                mode = 'follow'
            else:
                self._pub_traj.publish(RT.to_msg(path, self.get_clock().now().to_msg()))
        self._pub_cmd.publish(String(data=json.dumps(dec, default=float)))
        self._log('risk_cycle', dec)
        if mode != self._was:
            if self._was != 'follow':
                self._log(f'risk_{self._was}_end', {'next': mode})
            if mode != 'follow':
                self._log(f'risk_{mode}_start', {'action': act, 'follow_gap': dec['follow_gap'], 't_ahead': f['t']})
            self._was = mode
        if step_ms > 1e3 * self.p.cycle_s:
            self._log('risk_slow', {'step_ms': step_ms}, level='error')

    def shutdown(self):
        self._stop.set()
        if self.mode == 'active':
            self._pub_cmd.publish(String(data=json.dumps({'mode': 'follow', 'action': 'shutdown'})))
        self._log('risk_shutdown', {})
        if self._fh:
            self._fh.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['shadow', 'active'], default='shadow')
    ap.add_argument('--responses', choices=['levers', 'edits'], default='edits')
    ap.add_argument('--scene-delay', type=float, default=0.0, help='emulated scene-predictor latency, s')
    ap.add_argument('--plan-topic', default='/planning/trajectory_autoware')
    ap.add_argument('--log-file', default='/tmp/rac_risk_log.jsonl')
    ap.add_argument('--params', default='{}', help='JSON overrides of risk_loop.Params, e.g. \'{"cycle_s": 0.5}\'')
    a = ap.parse_args()
    with open(a.log_file, 'w') as f:
        f.write(json.dumps({'event': 'risk_startup', 'mode': a.mode, 'responses': a.responses,
                            'scene_delay_s': a.scene_delay, 'plan_topic': a.plan_topic,
                            'params': json.loads(a.params),
                            'wall_time': time.time()}) + '\n')
    rclpy.init()
    node = RiskSupervisor(a.mode, a.responses, a.log_file, a.scene_delay, a.plan_topic, json.loads(a.params))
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
