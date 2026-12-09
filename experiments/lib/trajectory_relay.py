#!/usr/bin/env python3
"""Trajectory relay: owns /planning/trajectory for the risk supervisor (2026-12-07).

Autoware launched with ./Run_Autoware_Headless.sh --traj-relay writes its validated trajectory to
/planning/trajectory_autoware. This relay publishes /planning/trajectory, which the controller
(MPC + PID), AEB's predicted path and the lane-departure checker read:

  PASS      Autoware's serialized message, byte for byte, on arrival (default)
  OVERRIDE  the risk supervisor's edit of Autoware's trajectory (/rac/risk/trajectory), re-stamped
            and republished every 0.1 s while /rac/risk/command says override / pass. A plan
            older than STALE_S (1.0 s, two supervisor cycles) -> a stop along that plan (the
            supervisor died mid-manoeuvre).
            An invalid plan (risk_traj.validate) is rejected and logged; the relay hands back.
  HANDBACK  Autoware's trajectory with its speed capped by what the ego can reach from its current
            speed at 1 m/s^2 (the velocity smoother remembers its own speed, not the ego's), until
            |speed gap| < 1 m/s and the ego is within 0.3 m of Autoware's path, or 5 s.
MRM (mrm_state not NORMAL): in PASS / HANDBACK nothing changes (Autoware's own stop arrives in its
trajectory). In OVERRIDE the relay keeps the supervisor's path and brakes along it at MRM_DECEL_MPS2,
held MRM_HOLD_S after the MRM clears (the MRM state flaps in ~100 ms blips). Until 2026-12-08 any MRM
put the relay in PASS: mid-pass that steered the car back onto Autoware's path, into the stalled car
(ROS test with pure-pursuit steering). The supervisor's commands are still obeyed during an MRM.

Log (JSONL; the runner merges it into fault_log.jsonl): traj_relay_startup, traj_relay_mode
(every change), traj_relay_reject, traj_relay_stale, traj_relay_selfcheck, traj_relay_wiring_error.

Wiring check (silent no-op guard): the relay must be the only publisher of /planning/trajectory,
the controller must subscribe to it, and planning_validator must publish
/planning/trajectory_autoware. Otherwise traj_relay_wiring_error.
"""
import argparse
import json
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import risk_traj as RT  # noqa: E402

from autoware_planning_msgs.msg import Trajectory  # noqa: E402
from autoware_adapi_v1_msgs.msg import MrmState  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import String  # noqa: E402

AW_TOPIC = '/planning/trajectory_autoware'
OUT_TOPIC = '/planning/trajectory'
SUP_TRAJ = '/rac/risk/trajectory'
SUP_CMD = '/rac/risk/command'
EGO_TOPIC = '/localization/kinematic_state'
MRM_TOPIC = '/system/fail_safe/mrm_state'
CONTROLLER_HINT = 'controller'
VALIDATOR_HINT = 'planning_validator'
STALE_S = 1.0      # two 0.5 s supervisor cycles. 0.5 s (one cycle) fired on every late cycle
                   # (0.50-0.57 s with 70-85 ms of compute) and stopped a pass (ROS test, 2026-12-08)
HANDBACK_TIMEOUT_S = 5.0
MRM_DECEL_MPS2 = 2.5   # Autoware's MRM emergency stop deceleration
MRM_HOLD_S = 1.0
QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=1)
BEST = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                  history=HistoryPolicy.KEEP_LAST, depth=1)


class TrajectoryRelay(Node):

    def __init__(self, log_file):
        super().__init__('trajectory_relay', parameter_overrides=[
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self._fh = open(log_file, 'a') if log_file else None
        self._lock = threading.Lock()
        self.mode = 'PASS'
        self._aw_raw = None
        self._aw_msg = None
        self._sup = None              # (wall time received, path array)
        self._cmd = {'mode': 'follow'}
        self._ego = None
        self._mrm = False
        self._t_mrm = -1e9            # wall time the MRM was last seen active
        self._t_handback = None
        self.n_pass = self.n_override = self.n_handback = 0
        self._pub = self.create_publisher(Trajectory, OUT_TOPIC, QOS)
        self.create_subscription(Trajectory, AW_TOPIC, self._on_aw_raw, QOS, raw=True)
        self.create_subscription(Trajectory, SUP_TRAJ, self._on_sup, QOS)
        self.create_subscription(String, SUP_CMD, self._on_cmd, QOS)
        self.create_subscription(Odometry, EGO_TOPIC, self._on_ego, BEST)
        self.create_subscription(MrmState, MRM_TOPIC, self._on_mrm, QOS)
        self._t0 = time.time()
        self._checks = [5.0, 20.0]
        self._stop = threading.Event()
        threading.Thread(target=self._loop, daemon=True).start()
        self.get_logger().info('TrajectoryRelay ready (PASS)')

    # ── log ───────────────────────────────────────────────────────────────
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
            self.get_logger().error(f'[traj_relay_log] {line}')
        else:
            self.get_logger().info(f'[traj_relay_log] {line}')

    def _set_mode(self, mode, why):
        if mode != self.mode:
            self._log('traj_relay_mode', {'from': self.mode, 'to': mode, 'why': why})
            self.mode = mode
            if mode == 'HANDBACK':
                self._t_handback = time.time()

    # ── inputs ────────────────────────────────────────────────────────────
    def _on_aw_raw(self, raw):
        with self._lock:
            self._aw_raw = raw
            self._aw_msg = None
            if self.mode == 'PASS':
                self._pub.publish(raw)
                self.n_pass += 1

    def _aw_path(self):
        if self._aw_msg is None and self._aw_raw is not None:
            from rclpy.serialization import deserialize_message
            self._aw_msg = deserialize_message(self._aw_raw, Trajectory)
        return RT.from_msg(self._aw_msg) if self._aw_msg is not None else None

    def _on_sup(self, msg):
        path = RT.from_msg(msg)
        with self._lock:
            ego = self._ego
            why = RT.validate(path, ego[:2], ego[2]) if ego is not None else 'no ego state'
            if why:
                self._log('traj_relay_reject', {'reason': why, 'n': len(path)}, level='error')
                if self.mode == 'OVERRIDE':
                    self._set_mode('HANDBACK', f'invalid plan: {why}')
                return
            self._sup = (time.time(), path)

    def _on_cmd(self, msg):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        with self._lock:
            self._cmd = cmd
            if cmd.get('mode') in ('override', 'pass') and self._sup is not None:
                self._set_mode('OVERRIDE', f"{cmd.get('mode')}: {cmd.get('action')}")
            elif cmd.get('mode') == 'follow' and self.mode == 'OVERRIDE':
                self._set_mode('HANDBACK', 'supervisor hands back')

    def _on_ego(self, m):
        with self._lock:
            self._ego = (m.pose.pose.position.x, m.pose.pose.position.y, abs(m.twist.twist.linear.x))

    def _on_mrm(self, m):
        with self._lock:
            mrm = m.state not in (MrmState.NORMAL, MrmState.UNKNOWN)
            if mrm:
                self._t_mrm = time.time()
            if mrm != self._mrm:
                self._log('traj_relay_mrm', {'state': int(m.state), 'mode': self.mode,
                                             'action': 'brake along the override path' if self.mode == 'OVERRIDE'
                                             else 'none (Autoware stops on its own trajectory)'})
            self._mrm = mrm

    # ── output loop (10 Hz) ───────────────────────────────────────────────
    def _loop(self):
        while not self._stop.wait(0.1):
            try:
                self._tick()
            except Exception as exc:
                self._log('traj_relay_error', {'error': repr(exc)}, level='error')

    def _tick(self):
        el = time.time() - self._t0
        if self._checks and el >= self._checks[0]:
            self._checks.pop(0)
            self.selfcheck(f'startup+{el:.0f}s')
        with self._lock:
            stamp = self.get_clock().now().to_msg()
            if self.mode == 'OVERRIDE' and self._sup is not None:
                age = time.time() - self._sup[0]
                path = self._sup[1]
                braking = self._mrm or time.time() - self._t_mrm < MRM_HOLD_S
                if age > STALE_S or braking:
                    # stop along the plan at <= 2.5 m/s^2 from the ego (stale plan, or an MRM)
                    if self._ego is not None:
                        d = np.hypot(path[:, 0] - self._ego[0], path[:, 1] - self._ego[1])
                        i = int(np.argmin(d))
                        s = np.r_[0, np.cumsum(np.hypot(*np.diff(path[:, :2], axis=0).T))]
                        v_stop = np.sqrt(np.maximum(self._ego[2] ** 2 - 2 * MRM_DECEL_MPS2 * np.maximum(s - s[i], 0), 0))
                        path = path.copy()
                        path[:, 3] = np.where(np.arange(len(path)) < i, path[:, 3], np.minimum(path[:, 3], v_stop))
                    if age > STALE_S and not getattr(self, '_stale_logged', False):
                        self._stale_logged = True
                        self._log('traj_relay_stale', {'age_s': age}, level='error')
                if age <= STALE_S:
                    self._stale_logged = False
                self._pub.publish(RT.to_msg(path, stamp))
                self.n_override += 1
            elif self.mode == 'HANDBACK':
                aw = self._aw_path()
                if aw is None or self._ego is None:
                    self._set_mode('PASS', 'no Autoware trajectory / ego to blend')
                    return
                d = np.hypot(aw[:, 0] - self._ego[0], aw[:, 1] - self._ego[1])
                i = int(np.argmin(d))
                lat = float(d[i])
                gap = float(aw[i, 3] - self._ego[2])
                if (abs(gap) < 1.0 and lat < 0.3) or time.time() - self._t_handback > HANDBACK_TIMEOUT_S:
                    self._set_mode('PASS', f'converged (dv {gap:.2f}, lat {lat:.2f})')
                    return
                self._pub.publish(RT.to_msg(RT.blend_handback(aw, self._ego[:2], self._ego[2]), stamp))
                self.n_handback += 1

    # ── wiring check ──────────────────────────────────────────────────────
    def selfcheck(self, reason):
        pubs = [i.node_name for i in self.get_publishers_info_by_topic(OUT_TOPIC)]
        subs = [i.node_name for i in self.get_subscriptions_info_by_topic(OUT_TOPIC)]
        aw_pubs = [i.node_name for i in self.get_publishers_info_by_topic(AW_TOPIC)]
        ok = pubs == ['trajectory_relay'] and any(CONTROLLER_HINT in n for n in subs) and \
            any(VALIDATOR_HINT in n for n in aw_pubs)
        self._log('traj_relay_selfcheck', {'reason': reason, 'ok': ok, 'out_publishers': pubs,
                                           'out_subscribers': subs, 'autoware_publishers': aw_pubs,
                                           'counts': {'pass': self.n_pass, 'override': self.n_override,
                                                      'handback': self.n_handback}})
        if not ok:
            self._log('traj_relay_wiring_error', {'reason': reason, 'hint': 'launch Autoware with '
                      './Run_Autoware_Headless.sh --traj-relay; nothing else may publish /planning/trajectory'},
                      level='error')
        return ok

    def shutdown(self):
        self._stop.set()
        self._log('traj_relay_shutdown', {'counts': {'pass': self.n_pass, 'override': self.n_override,
                                                     'handback': self.n_handback}})
        if self._fh:
            self._fh.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--log-file', default='/tmp/rac_traj_relay_log.jsonl')
    a = ap.parse_args()
    with open(a.log_file, 'w') as f:
        f.write(json.dumps({'event': 'traj_relay_startup', 'wall_time': time.time()}) + '\n')
    rclpy.init()
    node = TrajectoryRelay(a.log_file)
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
