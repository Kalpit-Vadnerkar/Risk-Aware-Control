"""
ResponseRelay: the actuation side of the live supervisor (2026-12-05).

Sits in Autoware's sensor path, downstream of the fault injectors, and applies the response the
supervisor (live_supervisor.py) commands. It never sees the fault truth: it only reads the
supervisor's command topic and the vehicle reports.

  IMU    IN  /sensing/imu/imu_data_faulted          (fault_injector.py output)
         OUT /sensing/imu/imu_data_supervised       gyro_odometer reads this when Autoware runs with
                                                    RAC_IMU_INPUT_TOPIC=/sensing/imu/imu_data_supervised
  NDT    IN  /localization/pose_estimator/pose_with_covariance
         OUT /localization/pose_estimator/pose_with_covariance_supervised
                                                    ekf_localizer reads this when Autoware runs with
                                                    RAC_NDT_POSE_TOPIC=<that topic>
  (Run_Autoware_Headless.sh --supervisor sets both. Without it Autoware reads the usual topics and
  this relay must not run.)

Modes, set by JSON commands on /rac/supervisor/command (std_msgs/String):
  {"gyro": "pass"}                      republish untouched (serialized bytes, never deserialized)
  {"gyro": "subst"}                     angular_velocity.z := slip-aware kinematic yaw rate
                                        v tan(delta) / L / (1 + A + B v^2) from the velocity and
                                        steering reports (A, B: experiments/configs/twin_plant_v3.json,
                                        the same numbers the twin's substitute uses)
  {"ndt": "pass"}
  {"ndt": "drop"}                       NDT held out: nothing published, the EKF dead-reckons
  {"ndt": "correct", "table": {"t": [...], "yaw": [...], "lat": [...]}, "rate": [dyaw/s, dlat/s]}
                                        the estimated NDT error at the scan stamp (sampled table,
                                        continued at its last rate, as the twin's ndt_gen window)
                                        is subtracted: yaw -= e_yaw, position moved by -e_lat along
                                        the corrected heading's normal
  {"stop": true}                        logged only; the supervisor calls the gate's
                                        external_emergency_stop service itself
Every command is logged; the relay holds the last mode if commands stop.

Silent no-op guard (CLAUDE.md): a self-check at 5, 15, 30 s and every 30 s logs `relay_selfcheck`
with the subscribers of each output (gyro_odometer and ekf_localizer must be there) and of each
input (they must NOT be). A failure logs `relay_wiring_error`; run_experiments.py treats that as an
invalid trial.

Log: JSON lines {event, wall_time, sim_time_sec, ...} on stdout and --log.
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from autoware_vehicle_msgs.msg import SteeringReport, VelocityReport

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
PLANT_FILE = os.path.join(REPO, 'experiments', 'configs', 'twin_plant_v3.json')

IMU_IN, IMU_OUT = '/sensing/imu/imu_data_faulted', '/sensing/imu/imu_data_supervised'
NDT_IN = '/localization/pose_estimator/pose_with_covariance'
NDT_OUT = '/localization/pose_estimator/pose_with_covariance_supervised'
CMD_TOPIC = '/rac/supervisor/command'
VEL_TOPIC, STEER_TOPIC = '/vehicle/status/velocity_status', '/vehicle/status/steering_status'
WHEELBASE = 2.79                                   # vehicle_info (awsim_labs), as the twin
CONSUMERS = {IMU_OUT: 'gyro_odometer', NDT_OUT: 'ekf_localizer'}

_SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
_RELIABLE_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                           history=HistoryPolicy.KEEP_LAST, depth=10)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def ndt_error(cmd, t):
    """Sampled table, continued at its last rate past the end and held before the start."""
    tb = cmd['table']
    ts, ys, ls = tb['t'], tb['yaw'], tb['lat']
    if t <= ts[0]:
        return ys[0], ls[0]
    if t >= ts[-1]:
        ry, rl = cmd.get('rate', [0.0, 0.0])
        return ys[-1] + ry * (t - ts[-1]), ls[-1] + rl * (t - ts[-1])
    i = next(k for k in range(1, len(ts)) if ts[k] >= t)
    f = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    return ys[i - 1] + f * (ys[i] - ys[i - 1]), ls[i - 1] + f * (ls[i] - ls[i - 1])


def correct_pose(msg, e_yaw, e_lat):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = yaw_of(q) - e_yaw
    # twin: NDT pose = truth + e_lat along the normal of the truth heading; undo it
    p.x += math.sin(yaw) * e_lat
    p.y -= math.cos(yaw) * e_lat
    # keep roll / pitch: rotate the quaternion about z by -e_yaw
    c, s = math.cos(-e_yaw / 2), math.sin(-e_yaw / 2)
    w, x, y, z = q.w, q.x, q.y, q.z
    q.w, q.x, q.y, q.z = c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w
    return msg


class ResponseRelay(Node):
    def __init__(self, log_path):
        super().__init__('response_relay')
        self._logf = open(log_path, 'a') if log_path else None
        pl = json.load(open(PLANT_FILE))
        self.A, self.B = pl['A'], pl['B']
        self.gyro_mode, self.ndt_mode, self.ndt_cmd = 'pass', 'pass', None
        self.v, self.delta = 0.0, 0.0
        self.counts = {'imu_pass': 0, 'imu_subst': 0, 'ndt_pass': 0, 'ndt_drop': 0, 'ndt_correct': 0}
        self.imu_pub = self.create_publisher(Imu, IMU_OUT, _RELIABLE_QOS)
        self.ndt_pub = self.create_publisher(PoseWithCovarianceStamped, NDT_OUT, _RELIABLE_QOS)
        self.create_subscription(Imu, IMU_IN, self._on_imu, _SENSOR_QOS, raw=True)
        self.create_subscription(PoseWithCovarianceStamped, NDT_IN, self._on_ndt, _RELIABLE_QOS, raw=True)
        self.create_subscription(String, CMD_TOPIC, self._on_cmd, _RELIABLE_QOS)
        self.create_subscription(VelocityReport, VEL_TOPIC, self._on_vel, _SENSOR_QOS)
        self.create_subscription(SteeringReport, STEER_TOPIC, self._on_steer, _SENSOR_QOS)
        self._t0 = time.time()
        self._checks = [5.0, 15.0, 30.0]
        self._next_periodic = None
        self.create_timer(1.0, self._tick)
        self._log('relay_startup', {'A': self.A, 'B': self.B, 'imu': [IMU_IN, IMU_OUT], 'ndt': [NDT_IN, NDT_OUT]})

    # ── logging ──
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _log(self, event, data=None):
        rec = {'event': event, 'wall_time': time.time(), 'sim_time_sec': self._now(), **(data or {})}
        line = json.dumps(rec)
        print(line, flush=True)
        if self._logf:
            self._logf.write(line + '\n'); self._logf.flush()

    # ── inputs ──
    def _on_vel(self, m):
        self.v = m.longitudinal_velocity

    def _on_steer(self, m):
        self.delta = m.steering_tire_angle

    def _on_cmd(self, m):
        try:
            c = json.loads(m.data)
        except ValueError:
            self._log('relay_bad_command', {'data': m.data[:200]})
            return
        if 'gyro' in c and c['gyro'] in ('pass', 'subst'):
            self.gyro_mode = c['gyro']
        if 'ndt' in c and c['ndt'] in ('pass', 'drop', 'correct'):
            if c['ndt'] == 'correct' and not c.get('table'):
                self._log('relay_bad_command', {'reason': 'correct without table'})
            else:
                self.ndt_mode = c['ndt']
                self.ndt_cmd = c if c['ndt'] == 'correct' else None
        # table updates while tracking are frequent: log mode changes and every 10th update only
        self._log('relay_command', {'gyro': self.gyro_mode, 'ndt': self.ndt_mode,
                                    'stop': bool(c.get('stop')), 'seq': c.get('seq'),
                                    'last_err': None if not self.ndt_cmd else
                                    [self.ndt_cmd['table']['yaw'][-1], self.ndt_cmd['table']['lat'][-1]]})

    def _on_imu(self, raw):
        if self.gyro_mode == 'pass':
            self.imu_pub.publish(raw)      # raw publish of the serialized message
            self.counts['imu_pass'] += 1
            return
        m = deserialize_message(raw, Imu)
        v = self.v
        m.angular_velocity.z = v * math.tan(self.delta) / WHEELBASE / (1.0 + self.A + self.B * v * v)
        self.imu_pub.publish(m)
        self.counts['imu_subst'] += 1

    def _on_ndt(self, raw):
        if self.ndt_mode == 'pass':
            self.ndt_pub.publish(raw)
            self.counts['ndt_pass'] += 1
            return
        if self.ndt_mode == 'drop':
            self.counts['ndt_drop'] += 1
            return
        m = deserialize_message(raw, PoseWithCovarianceStamped)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ey, el = ndt_error(self.ndt_cmd, t)
        self.ndt_pub.publish(correct_pose(m, ey, el))
        self.counts['ndt_correct'] += 1

    # ── wiring self-check ──
    def selfcheck(self, reason):
        res, ok = {}, True
        for out_t, want in CONSUMERS.items():
            subs_out = [i.node_name for i in self.get_subscriptions_info_by_topic(out_t)]
            in_t = IMU_IN if out_t == IMU_OUT else NDT_IN
            subs_in = [i.node_name for i in self.get_subscriptions_info_by_topic(in_t)]
            good = any(want in n for n in subs_out) and not any(want in n for n in subs_in)
            res[out_t] = {'ok': good, 'out_subscribers': subs_out, 'in_subscribers': subs_in,
                          'in_publishers': self.count_publishers(in_t)}
            ok &= good
        self._log('relay_selfcheck', {'reason': reason, 'ok': ok, 'topics': res, 'counts': dict(self.counts)})
        if not ok:
            self._log('relay_wiring_error', {'reason': reason, 'topics': res,
                                             'hint': 'start Autoware with ./Run_Autoware_Headless.sh --supervisor'})
        return ok

    def _tick(self):
        el = time.time() - self._t0
        if self._checks and el >= self._checks[0]:
            self._checks.pop(0)
            self.selfcheck(f'startup+{el:.0f}s')
            if not self._checks:
                self._next_periodic = el + 30.0
        elif self._next_periodic is not None and el >= self._next_periodic:
            self._next_periodic = el + 30.0
            self.selfcheck('periodic')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--log', default=None)
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=['response_relay', '--ros-args', '-p', 'use_sim_time:=true'] + ros_args)   # argv[0] = program name
    node = ResponseRelay(a.log)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._log('relay_shutdown', {'counts': node.counts})
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
