"""
LidarFaultInjector: ROS 2 relay for live LiDAR fault campaigns (2026-11-28).

  IN:  /sensing/lidar/{top,left,right}/pointcloud_raw_ex          (AWSIM, BEST_EFFORT, depth 5)
  OUT: /sensing/lidar/{top,left,right}/pointcloud_raw_ex_faulted  (BEST_EFFORT, depth 5)

Wiring, same pattern as the IMU relay (imu_data -> imu_data_faulted, consumer
repointed): Autoware's first LiDAR consumer, `crop_box_filter_self` in
`common_awsim_labs_sensor_launch/launch/velodyne_node_container.launch.py`,
reads `pointcloud_raw_ex_faulted` only when Autoware is launched with
RAC_LIDAR_INPUT_TOPIC=pointcloud_raw_ex_faulted (Run_Autoware_Headless.sh
--lidar-relay sets it). Default launch is unchanged and reads AWSIM directly.
From there the faulted clouds go through Autoware's own chain (crop, deskew,
ring outlier filter, concatenate) into NDT localization AND perception: a
raw-cloud fault is a sensor fault, it reaches every consumer of the cloud
(the traffic-light occlusion predictor, which reads /sensing/lidar/top/
pointcloud_raw_ex directly, is the one exception).

Passthrough: when no fault is armed the serialized bytes are republished
untouched (never deserialized). In relay mode this process must run for
EVERY campaign, nominal included, or Autoware has no LiDAR at all.

Arming (one episode per trial; trial resets detected from ground-truth
jumps > 3 m, like fault_injector.py):
  1. runway: >= --min-runway-m straight-line from the trial start AND
     moving >= 0.5 m/s (ground truth).
  2. onset: lidar_params.onset_delay_s after the runway clears, or an
     onset_gate (experiments/lib/onset_gates.py, e.g. time_to_turn).
  3. per sensor schedule: start offset, duration, ramp (lidar_params
     "schedule": {"top": {"start_s": 0, "duration_s": 60, "ramp_s": 0}};
     sensors not listed are not faulted). Magnitude k ramps 0 -> 1 over
     ramp_s and scales every fault parameter, as in lidar_fault_offline.py.

Fault models (experiments/lib/lidar_faults.py; params in lidar_params):
  dropout    nothing published                      (no magnitude)
  decimate   keep fraction `frac` of points          frac
  range      drop points beyond `max_range_m`        max_range_m
  sector     drop azimuth in [az0_deg, az1_deg]      az0_deg, az1_deg (sensor frame)
  noise      Gaussian range noise                    sigma_m
  extrinsic  rigid mount error of the sensor kit     dyaw_deg, dx_m, dy_m (+droll/dpitch/dz),
                                                     frame: kit (default) | sensor
  delay      header stamp shifted                    delay_s (negative = stamp older)

Correction (2026-12-08), commanded by the live supervisor on /rac/supervisor/command:
  {"lidar": "correct", "table": {"t", "yaw", "lat"}, "rate": [..]}   the estimated NDT pose error
      (yaw, lateral; the same table the response relay's 'ndt correct' takes) is undone on every
      cloud, in base_link, after any fault: NDT and perception both read corrected clouds
      (lidar_faults.correction_affine). Uses only the command, never the fault truth.
  {"lidar": "pass"}                                                 correction off
  Runs whenever this relay runs (fault or passthrough); a passthrough cloud is then deserialized.

Silent no-op guard (CLAUDE.md "Fault-injection topic wiring can silently
no-op"): a self-check at 5 s, 15 s, 30 s and then every 30 s, and again at
fault onset, logs `lidar_selfcheck` with, per sensor, the publisher count on
the input, the subscriber nodes on the output, and whether
crop_box_filter_self is subscribed to the output (it must be) and NOT to
the raw input (else the fault never reaches Autoware). Any failure while a
fault is configured logs `lidar_wiring_error` loudly; run_experiments.py
treats that as an invalid trial. experiments/scripts/
verify_lidar_fault_delivery.py checks afterwards, from the bag, that the
faulted clouds actually reached Autoware's concatenated input.

Log: JSON lines like fault_injector.py ({event, wall_time, sim_time_sec,
...}); events are prefixed lidar_. run_experiments.py merges this process's
log into each trial's fault_log.jsonl.

Usage (run_experiments.py starts it; by hand for a smoke test):
  python3 experiments/lib/lidar_fault_injector.py                       # passthrough
  python3 experiments/lib/lidar_fault_injector.py --lidar-fault extrinsic \\
      --lidar-params '{"dyaw_deg": 2.0, "onset_delay_s": 10,
                       "schedule": {"top": {"duration_s": 60}}}'
"""
import argparse
import json
import math
import os
import sys
import threading
import time
from typing import Dict, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lidar_faults as LF  # noqa: E402

IN_TOPIC = '/sensing/lidar/{}/pointcloud_raw_ex'
OUT_TOPIC = '/sensing/lidar/{}/pointcloud_raw_ex_faulted'
CMD_TOPIC = '/rac/supervisor/command'
EXPECTED_CONSUMER = 'crop_box_filter_self'
GT_TOPIC = '/awsim/ground_truth/localization/kinematic_state'
VEL_TOPIC = '/vehicle/status/velocity_status'
STEER_TOPIC = '/vehicle/status/steering_status'
TELEPORT_JUMP_M = 3.0
RUNWAY_MIN_SPEED = 0.5

# AWSIM publishes the raw clouds BEST_EFFORT, KEEP_LAST 5 (bag metadata +
# the RGL LiDAR prefab, 2026-11-28); crop_box_filter subscribes with
# SensorDataQoS (BEST_EFFORT). Mirror it on both sides.
_CLOUD_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                        history=HistoryPolicy.KEEP_LAST, depth=5)
_CMD_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST, depth=10)
_GT_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=5)
_TF_STATIC_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                            history=HistoryPolicy.KEEP_LAST, depth=100)


class _SensorStats:
    __slots__ = ('n_in', 'n_out', 'n_faulted', 'n_dropped', 'pts_in', 'pts_out', 'proc_ms', 'last_in_wall')

    def __init__(self):
        self.n_in = self.n_out = self.n_faulted = self.n_dropped = self.pts_in = self.pts_out = 0
        self.proc_ms = []
        self.last_in_wall = None

    def summary(self):
        p = np.array(self.proc_ms[-2000:]) if self.proc_ms else np.zeros(1)
        return {'in': self.n_in, 'out': self.n_out, 'faulted': self.n_faulted, 'dropped': self.n_dropped,
                'points_in': self.pts_in, 'points_out': self.pts_out,
                'proc_ms_p50': round(float(np.percentile(p, 50)), 3),
                'proc_ms_p99': round(float(np.percentile(p, 99)), 3),
                'proc_ms_max': round(float(p.max()), 3)}


class LidarFaultInjector(Node):

    def __init__(self, fault: Optional[str], params: dict, log_file: Optional[str],
                 min_runway_m: float, zone_goals):
        super().__init__('lidar_fault_injector', parameter_overrides=[
            rclpy.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        # Same per-trial goal parameter as fault_injector.py (set by
        # ros_utils.set_fault_injector_goal for /lidar_fault_injector too).
        self.declare_parameter('active_goal_id', '')
        self._fault = fault
        self._p = params
        self._min_runway_m = min_runway_m
        self._lock = threading.Lock()
        self._log_fh = open(log_file, 'a') if log_file else None
        self._rng = np.random.default_rng(int(params.get('seed', 20261128)))

        sched = params.get('schedule') or {s: {} for s in params.get('sensors', ['top'])}
        unknown = set(sched) - set(LF.SENSORS)
        if unknown:
            raise ValueError(f'unknown sensors in schedule: {unknown}')
        self._sched: Dict[str, dict] = {
            s: {'start_s': float(v.get('start_s', 0.0)),
                'duration_s': float(v.get('duration_s', params.get('duration_s', 60.0))),
                'ramp_s': float(v.get('ramp_s', params.get('ramp_s', 0.0)))}
            for s, v in sched.items()} if fault else {}

        # kit -> sensor transforms for extrinsic faults (live /tf_static
        # preferred; the recorded values are the fallback)
        self._kit_tf = {s: LF.kit_to_sensor_fallback(s) for s in LF.SENSORS}
        self._kit_tf_source = 'fallback'
        self._base_kit = LF.base_to_kit_fallback()
        self._base_kit_source = 'fallback'
        # supervisor-commanded correction (None = off)
        self._corr: Optional[dict] = None
        self._n_corrected = 0

        # arming state
        self._gen = 0
        self._origin = None
        self._last_xy = None
        self._last_t = None
        self._runway = False
        self._on_wall: Optional[float] = None     # episode start (wall), None = not armed
        self._episode_done = False
        self._ended = set()
        self._level_next: Dict[str, float] = {}
        self._wiring_ok: Optional[bool] = None

        # optional onset gate (time_to_turn etc.)
        self._gate = None
        gcfg = params.get('onset_gate')
        if fault and gcfg:
            import onset_gates as G
            goals = zone_goals or []
            self._route_arcs = G.load_route_arcs(goals)
            if not self._route_arcs:
                self.get_logger().error('onset_gate configured but route_arcs.json has none of '
                                        f'{goals}: run experiments/scripts/compute_route_arcs.py')
            self._gate_cfg = gcfg
            self._G = G
            self._gate_goal = None
            self._gate_seen = 0
            # Vehicle-status speed for EVERY gate mode, as fault_injector.py does. The
            # GT-position-delta fallback (update_speed_gt) spikes when GT messages
            # arrive in bursts: the 2026-11-29 goal_012 smoke trial armed a
            # none_within gate (min 6 m/s) at 21.7 m/s "speed" with the car at 4.25 m/s.
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from autoware_vehicle_msgs.msg import SteeringReport, VelocityReport
            _status_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.VOLATILE,
                                     history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(VelocityReport, VEL_TOPIC, self._on_vel, _status_qos)
            if G.needs_vehicle_status(gcfg):
                self.create_subscription(SteeringReport, STEER_TOPIC, self._on_steer, _status_qos)

        self._stats = {s: _SensorStats() for s in LF.SENSORS}
        self._pubs = {}
        for s in LF.SENSORS:
            self._pubs[s] = self.create_publisher(PointCloud2, OUT_TOPIC.format(s), _CLOUD_QOS)
            self.create_subscription(PointCloud2, IN_TOPIC.format(s),
                                     (lambda raw, s=s: self._on_cloud(s, raw)), _CLOUD_QOS, raw=True)
        self.create_subscription(Odometry, GT_TOPIC, self._on_gt, _GT_QOS)
        self.create_subscription(TFMessage, '/tf_static', self._on_tf_static, _TF_STATIC_QOS)
        self.create_subscription(String, CMD_TOPIC, self._on_cmd, _CMD_QOS)

        self._t_start = time.time()
        self._checks_at = [5.0, 15.0, 30.0]
        # Wall-clock thread, not a ROS timer: with use_sim_time a timer stops
        # whenever /clock does, which would silently disable the wiring
        # check and the episode timing exactly when something is wrong.
        self._stop = threading.Event()
        threading.Thread(target=self._tick_loop, daemon=True).start()
        self.get_logger().info(f'LidarFaultInjector ready: fault={fault or "passthrough"}, '
                               f'schedule={self._sched}, params={params}')

    # ── logging ─────────────────────────────────────────────────────────────
    def _log(self, event, extra=None, level='info'):
        try:
            sim = self.get_clock().now().nanoseconds * 1e-9
        except Exception:
            sim = 0.0
        rec = {'event': event, 'wall_time': time.time(), 'sim_time_sec': sim}
        if extra:
            rec.update(extra)
        line = json.dumps(rec)
        if self._log_fh:
            try:
                self._log_fh.write(line + '\n')
                self._log_fh.flush()
            except Exception as exc:
                self.get_logger().warn(f'could not write log: {exc}')
        getattr(self.get_logger(), level)(f'[lidar_fault_log] {line}')

    # ── self-check (silent no-op guard) ─────────────────────────────────────
    def selfcheck(self, reason: str) -> bool:
        res, ok_all = {}, True
        for s in LF.SENSORS:
            n_pub = self.count_publishers(IN_TOPIC.format(s))
            out_subs = [i.node_name for i in self.get_subscriptions_info_by_topic(OUT_TOPIC.format(s))]
            raw_subs = [i.node_name for i in self.get_subscriptions_info_by_topic(IN_TOPIC.format(s))]
            consumer_on_out = any(EXPECTED_CONSUMER in n for n in out_subs)
            consumer_on_raw = any(EXPECTED_CONSUMER in n for n in raw_subs)
            flowing = self._stats[s].last_in_wall is not None and time.time() - self._stats[s].last_in_wall < 2.0
            ok = n_pub >= 1 and consumer_on_out and not consumer_on_raw and flowing
            ok_all &= ok
            res[s] = {'input_publishers': n_pub, 'output_subscribers': out_subs,
                      'consumer_on_output': consumer_on_out, 'consumer_on_raw_input': consumer_on_raw,
                      'input_flowing': flowing, 'ok': ok}
        self._log('lidar_selfcheck', {'reason': reason, 'ok': ok_all, 'sensors': res,
                                      'kit_tf_source': self._kit_tf_source})
        if not ok_all:
            bad = {s: r for s, r in res.items() if not r['ok']}
            msg = ('LiDAR relay wiring check FAILED: ' + json.dumps(bad) +
                   ' -- Autoware must be launched with RAC_LIDAR_INPUT_TOPIC=pointcloud_raw_ex_faulted '
                   '(./Run_Autoware_Headless.sh --lidar-relay) so crop_box_filter_self reads the '
                   'faulted topic; otherwise a fault never reaches Autoware.')
            if self._fault:
                self._log('lidar_wiring_error', {'reason': reason, 'sensors': bad}, level='error')
            self.get_logger().error(msg)
        self._wiring_ok = ok_all
        return ok_all

    def _tick_loop(self):
        while not self._stop.wait(0.2):
            try:
                self._tick()
            except Exception as exc:
                self.get_logger().error(f'tick failed: {exc!r}')

    def _tick(self):
        el = time.time() - self._t_start
        if self._checks_at and el >= self._checks_at[0]:
            self._checks_at.pop(0)
            self.selfcheck(f'startup+{el:.0f}s')
            if not self._checks_at:
                self._checks_at = []
                self._periodic_next = el + 30.0
        elif not self._checks_at and el >= getattr(self, '_periodic_next', 1e18):
            self._periodic_next = el + 30.0
            self.selfcheck('periodic')
            self._log('lidar_stats', {s: st.summary() for s, st in self._stats.items()})
        self._maybe_arm_or_end()

    # ── inputs ──────────────────────────────────────────────────────────────
    def _on_tf_static(self, msg: TFMessage):
        tf = {t.child_frame_id: t for t in msg.transforms}
        bk = tf.get('sensor_kit_base_link')
        if bk is not None and bk.header.frame_id == 'base_link':
            q, tr = bk.transform.rotation, bk.transform.translation
            self._base_kit = (LF.quat_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z]))
            self._base_kit_source = 'tf_static'
        for s in LF.SENSORS:
            t = tf.get(f'velodyne_{s}_base_link')
            if t is None or t.header.frame_id != 'sensor_kit_base_link':
                continue
            q, tr = t.transform.rotation, t.transform.translation
            self._kit_tf[s] = (LF.quat_matrix(q.x, q.y, q.z, q.w), np.array([tr.x, tr.y, tr.z]))
            self._kit_tf_source = 'tf_static'

    def _on_vel(self, msg):
        if self._gate is not None:
            with self._lock:
                if self._runway:          # gate evaluated only once arming is possible
                    self._gate.update_velocity_status(time.time(), msg.longitudinal_velocity)
                else:
                    self._gate.v = msg.longitudinal_velocity

    def _on_steer(self, msg):
        if self._gate is not None:
            with self._lock:
                if self._runway:
                    self._gate.update_steering(time.time(), msg.steering_tire_angle)

    def _on_gt(self, msg: Odometry):
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        t = self.get_clock().now().nanoseconds * 1e-9
        reset = cleared = False
        with self._lock:
            if self._last_xy is None:
                self._origin = (x, y)
                speed = 0.0
            else:
                jump = math.hypot(x - self._last_xy[0], y - self._last_xy[1])
                speed = jump / max(t - self._last_t, 1e-3)
                if jump > TELEPORT_JUMP_M:
                    reset = True
                    self._gen += 1
                    self._origin = (x, y)
                    self._runway = False
                    self._on_wall = None
                    self._episode_done = False
                    self._ended = set()
                    if self._gate is not None:
                        self._gate.reset()
                    self._gate_seen = 0
            self._last_xy, self._last_t = (x, y), t
            if not self._runway and self._origin is not None:
                if math.hypot(x - self._origin[0], y - self._origin[1]) >= self._min_runway_m \
                        and speed >= RUNWAY_MIN_SPEED:
                    self._runway = True
                    self._runway_wall = time.time()
                    cleared = True
            if self._fault and self._p.get('onset_gate'):
                self._gate_feed(t, x, y, speed)
        if reset:
            self._log('lidar_trial_reset_detected', {'generation': self._gen})
        if cleared:
            self._log('lidar_runway_cleared', {'min_runway_m': self._min_runway_m, 'speed_mps': round(speed, 2)})

    def _gate_feed(self, t, x, y, speed):
        """Called under the lock. Builds the gate for the active goal lazily."""
        G = self._G
        gid = self.get_parameter('active_goal_id').get_parameter_value().string_value
        if self._gate is None or gid != self._gate_goal:
            geom = self._route_arcs.get(gid)
            self._gate = G.OnsetGate(self._gate_cfg, geom)
            self._gate_goal = gid
            self._gate_seen = 0
        self._gate.update_speed_gt(t, speed)
        # Evaluate the gate only once the runway has cleared, as fault_injector.py
        # does; before that, only track route progress. Otherwise a firing before
        # the runway (2026-11-29 goal_012 t1: fired at s~61, runway cleared 13 s
        # later) is consumed late and arms the fault at a position the gate never
        # approved (s~152, inside a traffic-light approach).
        if self._runway:
            self._gate.update_pose(t, x, y)
        elif self._gate.progress is not None:
            self._gate.progress.update(x, y)

    # ── episode control ─────────────────────────────────────────────────────
    def _maybe_arm_or_end(self):
        if not self._fault:
            return
        now = time.time()
        arm = False
        with self._lock:
            if self._runway and self._on_wall is None and not self._episode_done:
                if self._p.get('onset_gate'):
                    if self._gate is not None and self._gate.fired > self._gate_seen:
                        self._gate_seen = self._gate.fired
                        arm = True
                elif now - self._runway_wall >= float(self._p.get('onset_delay_s', 10.0)):
                    arm = True
                if arm:
                    self._on_wall = now
                    pos = self._last_xy
                    snap = dict(self._gate.snapshot) if self._gate is not None else None
                    gen = self._gen
        if arm:
            ok = self.selfcheck('fault_onset')
            self._log('lidar_fault_on', {
                'fault': self._fault, 'params': self._p, 'schedule': self._sched, 'generation': gen,
                'position': {'x': pos[0], 'y': pos[1]} if pos else None, 'gate': snap, 'wiring_ok': ok})
            return
        with self._lock:
            on = self._on_wall
        if on is None:
            return
        el = now - on
        for s, sc in self._sched.items():
            if s in self._ended:
                continue
            if sc['duration_s'] > 0 and el > sc['start_s'] + sc['duration_s']:
                self._ended.add(s)
                self._log('lidar_fault_off', {'sensor': s, 'fault': self._fault,
                                              'on_seconds': round(el - sc['start_s'], 2),
                                              'stats': self._stats[s].summary()})
            elif sc['ramp_s'] > 0 and el >= sc['start_s'] and now >= self._level_next.get(s, 0.0):
                self._level_next[s] = now + 5.0
                self._log('lidar_fault_level', {'sensor': s, 'k': round(self._k(s, now), 3)})
        if len(self._ended) == len(self._sched):
            with self._lock:
                self._on_wall = None
                self._episode_done = True

    def _k(self, sensor, now) -> float:
        on = self._on_wall
        sc = self._sched.get(sensor)
        if on is None or sc is None:
            return 0.0
        return LF.magnitude(now - on - sc['start_s'], sc['duration_s'], sc['ramp_s'])

    # ── supervisor correction ───────────────────────────────────────────────
    def _on_cmd(self, msg: String):
        try:
            c = json.loads(msg.data)
        except Exception:
            return
        mode = c.get('lidar')
        if mode is None:
            return
        if mode == 'correct':
            if not c.get('table'):
                self._log('lidar_bad_command', {'reason': 'correct without table'}, level='error')
                return
            first = self._corr is None
            with self._lock:
                self._corr = c
            if first or c.get('kind') != 'track':
                self._log('lidar_correction', {'mode': 'correct', 'kind': c.get('kind'), 'seq': c.get('seq'),
                                               'yaw_end': c['table']['yaw'][-1], 'lat_end': c['table']['lat'][-1],
                                               'base_kit': self._base_kit_source})
        elif mode == 'pass':
            with self._lock:
                self._corr = None
            self._log('lidar_correction', {'mode': 'pass', 'seq': c.get('seq'),
                                           'clouds_corrected': self._n_corrected})

    def _corr_affine(self, sensor: str, raw) -> Optional[tuple]:
        corr = self._corr
        if corr is None:
            return None
        e_yaw, e_lat = LF.table_error(corr, LF.cloud_stamp(raw))
        R, t = self._kit_tf[sensor]
        return LF.correction_affine(e_yaw, e_lat, R, t, *self._base_kit)

    # ── relay ───────────────────────────────────────────────────────────────
    def _on_cloud(self, sensor: str, raw: bytes):
        st = self._stats[sensor]
        st.n_in += 1
        st.last_in_wall = time.time()
        k = self._k(sensor, st.last_in_wall) if self._fault else 0.0
        corr = self._corr_affine(sensor, raw) if self._corr is not None else None
        if k <= 0.0 and corr is None:
            self._pubs[sensor].publish(raw)
            st.n_out += 1
            return
        t0 = time.perf_counter()
        try:
            if k <= 0.0:                              # correction only
                out, n_in, n_out = LF.apply_raw(raw, 'extrinsic', 1.0, {}, self._rng, corr)
            elif self._fault == 'extrinsic':          # fault then correction, one affine
                R, t = self._kit_tf[sensor]
                affine = LF.extrinsic_affine(k, self._p, R, t)
                if corr is not None:
                    affine = LF.compose(corr, affine)
                out, n_in, n_out = LF.apply_raw(raw, self._fault, k, self._p, self._rng, affine)
            else:
                out, n_in, n_out = LF.apply_raw(raw, self._fault, k, self._p, self._rng, None)
                if out is not None and corr is not None:
                    out, _, n_out = LF.apply_raw(out, 'extrinsic', 1.0, {}, self._rng, corr)
            if corr is not None:
                self._n_corrected += 1
        except Exception as exc:     # never stall the sensor stream on a bug: pass through, log loudly
            self._log('lidar_fault_error', {'sensor': sensor, 'error': repr(exc)}, level='error')
            self._pubs[sensor].publish(raw)
            st.n_out += 1
            return
        if k > 0.0:
            st.n_faulted += 1
        if out is None:
            st.n_dropped += 1
        else:
            self._pubs[sensor].publish(out)
            st.n_out += 1
            st.pts_in += n_in
            st.pts_out += n_out
        st.proc_ms.append((time.perf_counter() - t0) * 1e3)
        if len(st.proc_ms) > 20000:
            del st.proc_ms[:10000]

    def shutdown_log(self):
        self._stop.set()
        self._log('lidar_shutdown', {**{s: st.summary() for s, st in self._stats.items()},
                                     'clouds_corrected': self._n_corrected})
        if self._log_fh:
            try:
                self._log_fh.close()
            except Exception:
                pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lidar-fault', choices=LF.FAULTS, default=None)
    ap.add_argument('--lidar-params', default='{}')
    ap.add_argument('--log-file', default='/tmp/rise_lidar_fault_log.jsonl')
    ap.add_argument('--min-runway-m', type=float, default=150.0)
    ap.add_argument('--zone-goals', default='')
    ap.add_argument('--arm', default='A', choices=['A', 'B'])
    a = ap.parse_args()
    p = json.loads(a.lidar_params)
    goals = [g for g in a.zone_goals.split(',') if g]
    try:
        with open(a.log_file, 'w') as f:
            f.write(json.dumps({'event': 'lidar_startup', 'lidar_fault': a.lidar_fault, 'lidar_params': p,
                                'min_runway_m': a.min_runway_m, 'zone_goals': goals, 'arm': a.arm,
                                'wall_time': time.time()}) + '\n')
    except Exception:
        pass
    rclpy.init()
    node = LidarFaultInjector(a.lidar_fault, p, a.log_file, a.min_runway_m, goals)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown_log()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
