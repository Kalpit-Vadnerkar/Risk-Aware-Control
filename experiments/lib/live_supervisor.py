"""
LiveSupervisor: framework v3 running in the loop (2026-12-05).

Reads the same signals the offline evaluator reads from the bags, runs
experiments/scripts/supervisor_core.py (detect -> explain -> hold -> decide -> act -> track), and
sends its commands to the response relay (experiments/lib/response_relay.py) and, for a stop, to the
vehicle_cmd_gate's external emergency stop (emergency_acceleration -2.4 m/s^2, the twin's 'gate'
stop). It never reads ground truth or the fault configuration.

  IN   /localization/kinematic_state                    EKF estimate (pose, speed)
       /localization/pose_estimator/pose_with_covariance NDT, BEFORE the relay (raw)
       /vehicle/status/steering_status                  steering report
       /sensing/imu/imu_data_faulted                    the gyro as the fault injector left it
  OUT  /rac/supervisor/command (std_msgs/String, JSON)  -> response_relay.py
       /control/vehicle_cmd_gate/external_emergency_stop        (std_srvs/Trigger)
       /control/vehicle_cmd_gate/clear_external_emergency_stop  (on every new trial)

Modes:
  --mode shadow   decide and log everything, send nothing (runs beside an ordinary campaign; no
                  Autoware relaunch needed). Use first, to compare live decisions with the offline ones.
  --mode active   send the commands (Autoware must run with ./Run_Autoware_Headless.sh --supervisor,
                  and response_relay.py must be running; live_preflight.py checks both)

Trials: the runner sets the parameter active_goal_id before each trial (like the LiDAR relay); a new
value starts a fresh core and clears the gate's external emergency. An EKF jump > 3 m (a teleport
reset) also starts a fresh core.

Twin rollouts run in a process pool (--pool, spawn context so no ROS state is forked; each worker
warms the routes, the planned paths and the numba MPC at start). The core runs in its own thread;
ROS callbacks only append to its buffers.

Log: JSON lines {event, wall_time, sim_time_sec, ...} on stdout and --log-file; run_experiments.py
merges them into the trial's fault_log.jsonl.
"""
import argparse
import concurrent.futures as cf
import json
import math
import multiprocessing as mp
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'scripts'))
sys.path.insert(0, HERE)
import lidar_faults as LFX  # noqa: E402  (table_error for --ndt-fix cloud; numpy only)

CMD_TOPIC = '/rac/supervisor/command'
STOP_SRV = '/control/vehicle_cmd_gate/external_emergency_stop'
CLEAR_SRV = '/control/vehicle_cmd_gate/clear_external_emergency_stop'
TOPICS = {'est': '/localization/kinematic_state', 'ndt': '/localization/pose_estimator/pose_with_covariance',
          'steer': '/vehicle/status/steering_status', 'imu_f': '/sensing/imu/imu_data_faulted'}


class ExecPool:
    """concurrent.futures pool with the .map(fn, jobs) -> list interface the core expects."""

    def __init__(self, n, plant):
        import supervisor_core as SC
        self.ex = cf.ProcessPoolExecutor(max_workers=n, mp_context=mp.get_context('spawn'),
                                         initializer=_init_worker, initargs=(plant,))
        # warm every worker (imports, routes, JIT) before the first decision
        list(self.ex.map(_warm, range(n)))

    def map(self, fn, jobs):
        return list(self.ex.map(fn, jobs))

    def submit(self, fn, job):
        return self.ex.submit(fn, job)

    def shutdown(self):
        self.ex.shutdown(wait=False, cancel_futures=True)


def _init_worker(plant):
    """Workers ignore Ctrl+C (the node shuts the pool down) and warm the twin."""
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    import supervisor_core as SC
    SC.init_worker(plant)


def _warm(_):
    import numpy as np
    import twin_v3 as TW
    TW.mpc_first_move(np.zeros(3), 0.0, np.full(50, 5.0), np.zeros(50))
    return True


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def _st(s):
    return s.sec + s.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=('shadow', 'active'), default='shadow')
    ap.add_argument('--plant', default='identified_planned')
    ap.add_argument('--pool', type=int, default=6)
    ap.add_argument('--no-futures', action='store_true')
    ap.add_argument('--guard', type=float, default=0.0, help='prediction guard band to the road edge (m)')
    ap.add_argument('--guard-release', type=float, default=0.08,
                    help="guard (m) on 'monitor' only: releasing a correction needs the twin's own error as margin")
    ap.add_argument('--hold-correct', action='store_true',
                    help='NDT hold-out = correct with the estimate at the side decision (act first, verify after)')
    ap.add_argument('--ndt-fix', choices=('pose', 'cloud'), default='cloud',
                    help="how an NDT-side correction is applied: 'cloud' (the method, 2026-12-08) = the LiDAR "
                         "relay undoes it on the point clouds (NDT and perception both corrected; needs "
                         "--lidar-relay, else falls back to 'pose'); 'pose' = the response relay corrects NDT's "
                         "pose (perceived objects keep the error; kept for replays of older runs). In 'cloud' the "
                         "NDT pose this node reads has the commanded error added back, so detection, explain and "
                         "tracking see what NDT would report uncorrected")
    ap.add_argument('--log-file', default=None)
    ap.add_argument('--goal', default=None, help='initial goal (otherwise wait for active_goal_id)')
    a, ros_args = ap.parse_known_args()

    pool = ExecPool(a.pool, a.plant)           # before rclpy: spawn workers never inherit ROS state

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rcl_interfaces.msg import SetParametersResult
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import Imu
    from autoware_vehicle_msgs.msg import SteeringReport
    import supervisor_core as SC
    SC.F.HOLD_NDT = 'correct' if a.hold_correct else 'drop'
    SC.F.GUARD_RELEASE_M = a.guard_release

    best = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST, depth=50)
    rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=50)

    class LiveSupervisor(Node):
        def __init__(self):
            super().__init__('live_supervisor')
            self.logf = open(a.log_file, 'a') if a.log_file else None
            self.lock = threading.Lock()
            self.core = None
            self.goal = None
            self.last_xy = None
            self.lidar_cmd = None                  # --ndt-fix cloud: the correction in force (command dict)
            self.lidar_t = None                    # sim time from which NDT poses come from corrected clouds
            self.declare_parameter('active_goal_id', a.goal or '')
            self.add_on_set_parameters_callback(self._on_param)
            self.cmd_pub = self.create_publisher(String, CMD_TOPIC, rel)
            self.stop_cli = self.create_client(Trigger, STOP_SRV)
            self.clear_cli = self.create_client(Trigger, CLEAR_SRV)
            self.create_subscription(Odometry, TOPICS['est'], self._on_est, best)
            self.create_subscription(PoseWithCovarianceStamped, TOPICS['ndt'], self._on_ndt, rel)
            self.create_subscription(SteeringReport, TOPICS['steer'], self._on_steer, best)
            self.create_subscription(Imu, TOPICS['imu_f'], self._on_imu, best)
            self._log('supervisor_startup', {'mode': a.mode, 'plant': a.plant, 'pool': a.pool,
                                             'futures': not a.no_futures, 'arm_s': SC.ARM_S, 'guard_m': a.guard,
                                             'hold_ndt': SC.F.HOLD_NDT, 'guard_release_m': a.guard_release,
                                             'ndt_fix': a.ndt_fix})
            if a.goal:
                self._new_core(a.goal, 'startup')
            self.running = True
            self.th = threading.Thread(target=self._loop, daemon=True)
            self.th.start()

        def _now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _log(self, event, data=None):
            rec = {'event': event, 'wall_time': time.time(), 'sim_time_sec': self._now(), **(data or {})}
            line = json.dumps(rec, default=float)
            print(line, flush=True)
            if self.logf:
                self.logf.write(line + '\n'); self.logf.flush()

        def _new_core(self, goal, reason):
            with self.lock:
                self.goal = goal
                self.core = SC.SupervisorCore(goal, plant=a.plant, futures=not a.no_futures, pool=pool,
                                              log=lambda ev, d: self._log(ev, d), guard=a.guard)
                # the hold is published the moment it is decided, before the early check's rollouts
                # (until 2026-12-09 it waited for them: 2.3 s in both live pilot fault trials)
                self.core.emit = self._emit_now
            self._log('supervisor_new_trial', {'goal': goal, 'reason': reason})
            if a.mode == 'active':
                self._send({'gyro': 'pass', 'ndt': 'pass', 'kind': 'reset'})
                self._call(self.clear_cli, 'clear_external_emergency_stop')

        def _pause(self, reason):
            """Between trials (active_goal_id = 'none'): no core, everything passes, no stop latched.
            Until 2026-12-09 the last trial's core stayed armed through the runner's reset: it alarmed
            on the parked / teleporting car, shifted the clouds and called the emergency stop during
            localization re-initialisation (the next trial started 4 m / 8.6 deg off and never moved)."""
            with self.lock:
                self.core, self.goal = None, None
            self._log('supervisor_paused', {'reason': reason})
            if a.mode == 'active':
                self._send({'gyro': 'pass', 'ndt': 'pass', 'kind': 'reset'})
                self._call(self.clear_cli, 'clear_external_emergency_stop')

        def _on_param(self, params):
            for p in params:
                if p.name == 'active_goal_id':
                    v = str(p.value or '')
                    if v in ('', 'none'):
                        self._pause('active_goal_id none')
                    else:
                        self._new_core(v, 'active_goal_id')
            return SetParametersResult(successful=True)

        # inputs
        def _on_est(self, m):
            p, tw = m.pose.pose.position, m.twist.twist
            if self.last_xy is not None and math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1]) > 3.0 \
                    and self.goal:
                self._new_core(self.goal, 'ekf_jump')
            self.last_xy = (p.x, p.y)
            c = m.pose.covariance
            if self.core:
                self.core.add('est', (_st(m.header.stamp), p.x, p.y, _yaw(m.pose.pose.orientation), tw.linear.x,
                                      tw.angular.z, c[0], c[1], c[7], c[35]))

        def _on_ndt(self, m):
            if self.core:
                p = m.pose.pose.position
                t, x, y, yaw = _st(m.header.stamp), p.x, p.y, _yaw(m.pose.pose.orientation)
                lc = self.lidar_cmd
                if lc is not None and self.lidar_t is not None and t >= self.lidar_t:
                    # NDT matched a corrected cloud: add the commanded error back (inverse of
                    # response_relay.correct_pose) so the core sees the uncorrected NDT it was built on
                    e_yaw, e_lat = LFX.table_error(lc, t)
                    x, y = x - math.sin(yaw) * e_lat, y + math.cos(yaw) * e_lat
                    yaw = yaw + e_yaw
                self.core.add('ndt', (t, x, y, yaw))

        def _on_steer(self, m):
            if self.core:
                self.core.add('steer', (_st(m.stamp), m.steering_tire_angle))

        def _on_imu(self, m):
            if self.core:
                self.core.add('imu_f', (_st(m.header.stamp), m.angular_velocity.z))

        # outputs
        def _cloud_ready(self):
            try:
                return any(i.node_name == 'lidar_fault_injector'
                           for i in self.get_subscriptions_info_by_topic(CMD_TOPIC))
            except Exception:
                return False

        def _to_cloud(self, c):
            """--ndt-fix cloud: an NDT 'correct' goes to the LiDAR relay; NDT itself passes."""
            if c.get('ndt') == 'correct' and c.get('table'):
                if not self._cloud_ready():
                    self._log('supervisor_cloud_unavailable', {'seq': c.get('seq'),
                                                               'fallback': 'pose correction'})
                    return c
                if self.lidar_cmd is None:
                    # NDT poses from clouds stamped after the relay receives this are corrected;
                    # one scan period (0.1 s) of slack
                    self.lidar_t = self._now() + 0.15
                self.lidar_cmd = c
                return {**c, 'ndt': 'pass', 'lidar': 'correct'}
            if c.get('ndt') in ('pass', 'drop') and self.lidar_cmd is not None:
                self.lidar_cmd, self.lidar_t = None, None
                return {**c, 'lidar': 'pass'}
            return c

        def _send(self, c):
            if a.mode != 'active':
                return
            if a.ndt_fix == 'cloud':
                c = self._to_cloud(c)
            self.cmd_pub.publish(String(data=json.dumps(c, default=float)))

        def _call(self, cli, name):
            if not cli.service_is_ready():
                self._log('supervisor_service_unavailable', {'service': name})
                return
            fut = cli.call_async(Trigger.Request())
            fut.add_done_callback(lambda f: self._log('supervisor_service_result', {
                'service': name, 'success': bool(f.result().success) if f.result() else None}))

        def _emit_now(self, c):
            c = dict(c, sim_time_issued=self._now())
            self._send(c)
            if c.get('stop') and a.mode == 'active':
                self._call(self.stop_cli, 'external_emergency_stop')

        def _loop(self):
            while self.running:
                t0 = time.time()
                with self.lock:
                    core = self.core
                if core is not None:
                    try:
                        cmds = core.step()
                    except Exception as e:           # never let the loop die silently
                        self._log('supervisor_error', {'error': repr(e)})
                        cmds = []
                    for c in cmds:
                        if c.get('emitted'):
                            continue                 # already published by _emit_now
                        c['sim_time_issued'] = self._now()
                        self._send(c)
                        if c.get('stop'):
                            if a.mode == 'active':
                                self._call(self.stop_cli, 'external_emergency_stop')
                        if c.get('clear_stop'):
                            # stop and recover (2026-12-10): the fault is seen to have gone
                            if a.mode == 'active':
                                self._call(self.clear_cli, 'clear_external_emergency_stop')
                time.sleep(max(0.0, 0.05 - (time.time() - t0)))

    rclpy.init(args=['live_supervisor', '--ros-args', '-p', 'use_sim_time:=true'] + ros_args)   # argv[0] = program name
    node = LiveSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node._log('supervisor_shutdown', {'timings': node.core.timings if node.core else []})
        pool.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
