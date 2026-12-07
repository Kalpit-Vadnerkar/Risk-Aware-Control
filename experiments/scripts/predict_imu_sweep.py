#!/usr/bin/env python3
"""Pre-collection prediction of the IMU-fault severity sweep from Autoware's
own source, checked against the 24 existing IMU trials (development data).

Closed loop modelled (docs: experiments/analysis/imu_sweep_predictions/predictions.md):

  faulted gyro (fault_injector._on_imu: bias / scale / stuck / ramp)
    -> gyro_odometer   (queue mean, stop compensation |wz|<0.01 & |vx|<0.01 -> 0;
                        autoware_gyro_odometer/src/gyro_odometer_fusion.cpp)
    -> ekf_localizer   (6-state x,y,yaw,yaw_bias,vx,wz; yaw_bias is a heading OFFSET
                        x += v cos(yaw+b), not a gyro-rate bias, Q_b = 0;
                        state_transition.cpp, ekf_module.cpp; params from
                        autoware_launch/config/localization/ekf_localizer.param.yaml)
       <- NDT pose     (initial guess = EKF pose; converged iff NVTL > 2.3 and
                        iterations < 30, else NOT published; ndt_scan_matcher_core.cpp.
                        Lock as a function of the EKF heading error: logistic fitted to
                        the dev-data lock table in findings.md, an ASSUMPTION)
       Mahalanobis gate sqrt(d' P_prior^-1 d) > 49.5 rejects (no R in the gate)
    -> MPC lateral     (kinematic e_y/e_psi/delta model, bilinear discretisation,
                        N=50, dt=0.1, Q=diag(1, 0.3 v^2), R=1+0.25 v^2, lat-jerk 0.1 v^2,
                        terminal (1, 0.1+0.3 v^2), input delay 0.24 s compensated,
                        steer tau 0.27; mpc.cpp, vehicle_model_bicycle_kinematics.cpp,
                        config/control/trajectory_follower/lateral/mpc.param.yaml.
                        Unconstrained QP; steer / rate limits applied to the first move)
    -> vehicle_cmd_gate (|delta| <= atan(5 L / v^2) lateral-acc limit, steer rate 1 rad/s)
    -> plant           (kinematic bicycle L=2.79 m, delay 0.24 s + first-order 0.27 s,
                        |delta| <= 0.70 rad; ASSUMED equal to the MPC's own model)
    -> truth -> NDT measurement of the true pose (noise from nominal NDT error).
  Speed is exogenous: the trial's own recorded truth speed (validation) or a nominal
  trial's speed profile (prediction). Road margin = drivable-area SDF - 0.948 m
  (experiments/lib/margin.py), departure = margin < 0, graze = min margin > -0.05 m.

Subcommands
  extract   (needs ROS + Autoware sourced, then .venv) compact per-trial caches of the
            24 IMU trials and the 6 nominal goal_007/012 trials + the drivable-area SDF.
  validate  run the model on the 24 trials with their logged onsets and compare.
  predict   every sweep / H2 cell (campaigns.yaml) on goal_007 / goal_012.
  all       validate + predict + write predictions.json (predictions.md is hand-written
            from the json).

  python3 experiments/scripts/predict_imu_sweep.py extract --jobs 3
  python3 experiments/scripts/predict_imu_sweep.py all
"""
import argparse
import glob
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path.insert(0, os.path.join(REPO_DIR, 'experiments', 'lib'))
DATA_DIR = os.path.join(REPO_DIR, 'experiments', 'data')
OUT_DIR = os.path.join(REPO_DIR, 'experiments', 'analysis', 'imu_sweep_predictions')
CACHE_DIR = os.path.join(OUT_DIR, 'cache')
MAP_FILE = os.path.normpath(os.path.join(REPO_DIR, '..', 'Map', 'nishishinjuku_autoware_map', 'lanelet2_map.osm'))
ROUTE_ARCS = os.path.join(REPO_DIR, 'experiments', 'configs', 'route_arcs.json')
CAMPAIGNS = os.path.join(REPO_DIR, 'experiments', 'configs', 'campaigns.yaml')
DEV_CAMPAIGNS = ('imu_bias_003', 'imu_bias_008', 'imu_scale', 'imu_stuck')
GOALS = ('goal_007', 'goal_012')

# ── Source-derived parameters (exact values in use) ──────────────────────────
P = dict(
    # ekf_localizer.param.yaml (local overrides: twist_smoothing_steps 4, max_twist_queue_size 4)
    ekf_rate=50.0, pose_smoothing=5, twist_smoothing=4, pose_gate=49.5, twist_gate=46.1,
    q_yaw=0.005, q_vx=10.0, q_wz=5.0, yaw_bias_est=True,
    pose_noupd_warn=50, pose_noupd_err=100,
    ell_scale=3.0, ell_err=1.5, ell_warn=1.2, ell_lat_err=0.3, ell_lat_warn=0.25,
    # ndt_scan_matcher.param.yaml: fixed output covariance (covariance_estimation_type 0)
    ndt_rate=10.0, ndt_var_xy=0.0225, ndt_var_yaw=0.000625, nvtl_thr=2.3, ndt_max_iter=30,
    ndt_step=0.1,
    # imu_corrector default angular_velocity_stddev_zz 0.03; vehicle twist var (velocity_converter 0.2^2)
    gyro_var=0.03 ** 2, vx_var=0.2 ** 2, twist_rate=27.0,
    # gyro_odometer_fusion.cpp apply_stop_compensation
    stop_wz=0.01, stop_vx=0.01,
    # mpc.param.yaml (nominal weights always: low_curvature_thresh 0.0 is never > |k|)
    mpc_N=50, mpc_dt=0.1, w_lat=1.0, w_head=0.0, w_head_v2=0.3, w_steer=1.0, w_steer_v2=0.25,
    w_jerk=0.1, w_term_lat=1.0, w_term_head=0.1, input_delay=0.24, steer_tau=0.27,
    zero_ff_deg=0.5, min_pred_len=5.0, ctrl_period=0.03,
    # nearest_search.param.yaml: MPC fails (holds steering) beyond these
    nearest_dist=3.0, nearest_yaw=1.046,
    # vehicle_info (awsim_labs): wheelbase, max steer; vehicle_cmd_gate nominal limits
    L=2.79, steer_max=0.70, gate_steer=1.0, gate_steer_rate=1.0, gate_lat_acc=5.0,
    steer_rate_mpc=math.radians(60.0),
    # pose_instability_detector.param.yaml
    pid_period=0.5, pid_vmax=16.667, pid_vscale=3.0, pid_wmax=0.523, pid_wscale=0.2,
    pid_wbias=0.00698, pid_lon_tol=0.11, pid_lat_tol=0.11, pid_ang_tol=0.0175,
    # control_validator.param.yaml
    cv_max_dev=1.0, cv_yaw_warn=0.5, cv_yaw_err=1.0,
    # margin.py
    half_width=0.948,
)
# ── Modelling assumptions (NOT from source; see predictions.md) ──────────────
A = dict(
    lock_c_deg=6.9, lock_w_deg=1 / 2.12,   # logistic P(lock | |psi|): 95 % at 5.5, 44 % at 7 (findings.md §4)
    lock_pos_m=3.0,                        # 30 iterations x 0.1 m step: NDT cannot travel further
    ndt_sd_yaw=math.radians(0.03), ndt_sd_xy=0.025,  # nominal NDT error (p99 0.08 deg / 0.06 m)
    gyro_sd=0.002,                         # gyro white noise
    plant_delay=0.24, plant_tau=0.27,      # plant steering = MPC's model
    ndt_latency=0.12,                      # scan stamp -> EKF (NDT exe + preprocessing), delay-slot update
    r_yaw_scale=1.5,                       # 1 = source value; 1.5 fitted on 3 bias windows (predictions.md)
    dt=0.01,
)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ══════════════════════════════════════════════════════════════════════════════
# extract (ROS)
# ══════════════════════════════════════════════════════════════════════════════
DIAG_NAMES = {
    'ekf': 'localization: ekf_localizer',
    'lem': 'localization_error_monitor: ellipse_error_status',
    'ndt': 'ndt_scan_matcher: scan_matching_status',
    'aeb': 'autonomous_emergency_braking: aeb_emergency_stop',
    'cv_dev': 'control_validator: control_validation_max_distance_deviation',
    'cv_yaw': 'control_validator: control_validation_yaw_deviation',
    'ldc': 'lane_departure_checker_node: lane_departure',
    'mvp_bd': 'motion_velocity_planner: boundary_departure',
    'mpc_state': 'controller_node_exe: control_state',
    'gyro_val': 'gyro_bias_scale_validator: gyro_bias_scale_validator',
}
DIAG_PREFIX = {'pid': 'localization: pose_instability_detector'}
TOPICS = {
    'gt': '/awsim/ground_truth/localization/kinematic_state',
    'est': '/localization/kinematic_state',
    'ndt': '/localization/pose_estimator/pose_with_covariance',
    'nvtl': '/localization/pose_estimator/nearest_voxel_transformation_likelihood',
    'imu_f': '/sensing/imu/imu_data_faulted',
    'imu': '/sensing/imu/imu_data',
    'steer': '/vehicle/status/steering_status',
    'cmd': '/control/command/control_cmd',
    'mrm': '/system/fail_safe/mrm_state',
    'diag': '/diagnostics',
}


def _stamp(s):
    return s.sec + s.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def extract_one(run_dir):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from trials import fault_log
    key = f"{run_dir.split(os.sep)[-3]}__{run_dir.split(os.sep)[-2]}__{os.path.basename(run_dir)}"
    path = os.path.join(CACHE_DIR, key + '.npz')
    if os.path.exists(path):
        return path
    bag = os.path.join(run_dir, 'rosbag')
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    topics = [t for t in TOPICS.values() if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    mt = {t: get_message(types[t]) for t in topics}
    inv = {v: k for k, v in TOPICS.items()}
    out = {k: [] for k in TOPICS if k != 'diag'}
    diag = {k: [] for k in list(DIAG_NAMES) + list(DIAG_PREFIX)}
    ekf_kv, pid_kv = [], []
    names = {v: k for k, v in DIAG_NAMES.items()}
    while r.has_next():
        topic, data, rx = r.read_next()
        k = inv[topic]
        m = deserialize_message(data, mt[topic])
        if k in ('gt', 'est'):
            p, q, tw = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
            c = m.pose.covariance
            out[k].append((_stamp(m.header.stamp), p.x, p.y, _yaw(q), tw.linear.x, tw.angular.z,
                           c[0], c[1], c[7], c[35]))
        elif k == 'ndt':
            p, q = m.pose.pose.position, m.pose.pose.orientation
            out[k].append((_stamp(m.header.stamp), p.x, p.y, _yaw(q)))
        elif k == 'nvtl':
            out[k].append((_stamp(m.stamp), float(m.data)))
        elif k in ('imu_f', 'imu'):
            out[k].append((_stamp(m.header.stamp), m.angular_velocity.z))
        elif k == 'steer':
            out[k].append((_stamp(m.stamp), m.steering_tire_angle))
        elif k == 'cmd':
            out[k].append((_stamp(m.stamp), m.lateral.steering_tire_angle, m.longitudinal.velocity,
                           m.longitudinal.acceleration))
        elif k == 'mrm':
            out[k].append((_stamp(m.stamp), m.state, m.behavior))
        elif k == 'diag':
            t = _stamp(m.header.stamp)
            for s in m.status:
                lvl = s.level if isinstance(s.level, int) else ord(s.level)
                dk = names.get(s.name)
                if dk is None and 'pose_instability_detector' in s.name:   # 'localization: pose_instability_detector'
                    dk = 'pid'
                if dk is None:
                    continue
                diag[dk].append((t, lvl))
                if dk == 'ekf':
                    kv = {v.key: v.value for v in s.values}
                    try:
                        ekf_kv.append((t, float(kv.get('pose_mahalanobis_distance', 'nan')),
                                       float(kv.get('pose_no_update_count', 'nan'))))
                    except ValueError:
                        pass
                elif dk == 'pid':
                    kv = {v.key: v.value for v in s.values}
                    try:
                        pid_kv.append((t, float(kv.get('diff_angle_z:value', 'nan')),
                                       float(kv.get('diff_position_y:value', 'nan'))))
                    except ValueError:
                        pass
    z = {k: np.array(v, dtype=float) for k, v in out.items()}
    for k, v in diag.items():
        z['diag_' + k] = np.array(v, dtype=float).reshape(-1, 2)
    z['ekf_kv'] = np.array(ekf_kv, dtype=float).reshape(-1, 3)
    z['pid_kv'] = np.array(pid_kv, dtype=float).reshape(-1, 3)
    fl = fault_log(run_dir)
    on, wins = None, []
    for e in fl:
        ev = e.get('event', '')
        if ev.endswith('_on'):
            on = e['sim_time_sec']
        elif ev.endswith('_off') and on is not None:
            wins.append((on, e['sim_time_sec']))
            on = None
    if on is not None:
        wins.append((on, np.inf))
    z['fw'] = np.array(wins, dtype=float).reshape(-1, 2)
    meta = json.load(open(os.path.join(run_dir, 'metadata.json')))
    z['fault'] = np.array(json.dumps(meta.get('fault', {})))
    os.makedirs(CACHE_DIR, exist_ok=True)
    np.savez_compressed(path, **z)
    return path


def build_sdf():
    path = os.path.join(CACHE_DIR, 'sdf_routes.npz')
    if os.path.exists(path):
        return path
    import margin as margin_lib
    ra = json.load(open(ROUTE_ARCS))['goals']
    xy = np.concatenate([np.array(ra[g]['xy']) for g in GOALS])
    da = margin_lib.DrivableArea(margin_lib.load_map(MAP_FILE))
    pad = 80.0
    x0, x1 = xy[:, 0].min() - pad, xy[:, 0].max() + pad
    y0, y1 = xy[:, 1].min() - pad, xy[:, 1].max() + pad
    i0, i1 = int((x0 - da.x0) / da.res), int((x1 - da.x0) / da.res)
    j0, j1 = int((y0 - da.y0) / da.res), int((y1 - da.y0) / da.res)
    crop = da.sdf[j0:j1, i0:i1].astype(np.float16)
    os.makedirs(CACHE_DIR, exist_ok=True)
    np.savez_compressed(path, sdf=crop, x0=da.x0 + i0 * da.res, y0=da.y0 + j0 * da.res, res=da.res)
    return path


def cmd_extract(args):
    runs = []
    for c in (args.campaigns.split(',') if args.campaigns else DEV_CAMPAIGNS):
        runs += sorted(glob.glob(os.path.join(DATA_DIR, c, 'goal_0*', 't*')))
    for g in GOALS:
        runs += sorted(glob.glob(os.path.join(DATA_DIR, 'nominal', g, 't*')))
    runs = [r for r in runs if os.path.isdir(os.path.join(r, 'rosbag'))]
    print(f'{len(runs)} trials', flush=True)
    print('sdf', build_sdf(), flush=True)
    with Pool(args.jobs) as pool:
        for p in pool.imap_unordered(extract_one, runs):
            print(p, flush=True)



# ══════════════════════════════════════════════════════════════════════════════
# geometry
# ══════════════════════════════════════════════════════════════════════════════
def load_cache(key):
    return dict(np.load(os.path.join(CACHE_DIR, key + '.npz'), allow_pickle=False))


class Route:
    """Reference path = a nominal trial's driven truth path (the planned path to within
    centimetres; route_arcs.json's xy is 6 m off it on part of goal_012), resampled at
    0.5 m, with yaw and curvature (central differences over +-3 m, like the MPC's
    curvature_smoothing_num_traj 15 x 0.1 m plus the planner's own smoothing)."""

    def __init__(self, gt, ds=0.5):
        mv = np.r_[True, np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) > 0.02]
        xy = gt[mv, 1:3]
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
        self.s = np.arange(0, s[-1], ds)
        x = np.interp(self.s, s, xy[:, 0])
        y = np.interp(self.s, s, xy[:, 1])
        k = 5
        ker = np.ones(2 * k + 1) / (2 * k + 1)
        xs = np.convolve(np.pad(x, k, mode='edge'), ker, 'valid')
        ys = np.convolve(np.pad(y, k, mode='edge'), ker, 'valid')
        self.x, self.y = x, y
        h = 6
        dx = np.gradient(xs, ds)
        dy = np.gradient(ys, ds)
        self.yaw = np.unwrap(np.arctan2(dy, dx))
        yaw_f = np.r_[self.yaw[h:], np.repeat(self.yaw[-1], h)]
        yaw_b = np.r_[np.repeat(self.yaw[0], h), self.yaw[:-h]]
        self.kappa = (yaw_f - yaw_b) / (2 * h * ds)
        self.ds = ds
        self.n = len(self.s)

    def nearest(self, x, y, hint, win=80):
        lo, hi = max(0, hint - win), min(self.n - 1, hint + win)
        dx = self.x[lo:hi + 1] - x
        dy = self.y[lo:hi + 1] - y
        i = lo + int(np.argmin(dx * dx + dy * dy))
        i = min(max(i, 0), self.n - 2)
        yr = self.yaw[i]
        ex, ey = x - self.x[i], y - self.y[i]
        lon = math.cos(yr) * ex + math.sin(yr) * ey
        lat = -math.sin(yr) * ex + math.cos(yr) * ey
        s = self.s[i] + lon
        return i, s, lat, yr + self.kappa[i] * lon

    def at(self, s):
        return (np.interp(s, self.s, self.kappa), np.interp(s, self.s, self.yaw))

    def s_of_xy(self, x, y):
        d = (self.x - x) ** 2 + (self.y - y) ** 2
        return float(self.s[int(np.argmin(d))])


class SDF:
    def __init__(self):
        z = np.load(os.path.join(CACHE_DIR, 'sdf_routes.npz'))
        self.sdf = z['sdf'].astype(np.float32)
        self.x0, self.y0, self.res = float(z['x0']), float(z['y0']), float(z['res'])

    def margin(self, x, y):
        ix = int((x - self.x0) / self.res)
        iy = int((y - self.y0) / self.res)
        if 0 <= iy < self.sdf.shape[0] and 0 <= ix < self.sdf.shape[1]:
            return float(self.sdf[iy, ix]) - P['half_width']
        return -1e3


# ══════════════════════════════════════════════════════════════════════════════
# Autoware components
# ══════════════════════════════════════════════════════════════════════════════
class EKF:
    """autoware_ekf_localizer, 6 states, no measurement delay (NDT latency ~50 ms ignored)."""

    def __init__(self, x, y, yaw, v, r_yaw_scale=1.0):
        self.X = np.array([x, y, yaw, 0.0, v, 0.0])
        self.P = np.diag([0.01, 0.01, 1e-4, 1e-4 if P['yaw_bias_est'] else 0.0, 0.01, 0.01])
        self.pq, self.tq = [], []
        self.noupd = 0
        self.maha = 0.0
        self.rejected = False
        # each measurement is fused smoothing_steps times with R * smoothing_steps (AgedObjectQueue);
        # applied here once with R: the same information without the lag a non-delay-compensated
        # re-use would add (Autoware fuses it at the stamp's delay slot, updateWithDelay)
        self.Rp = np.diag([P['ndt_var_xy'], P['ndt_var_xy'], P['ndt_var_yaw'] * r_yaw_scale])
        self.Rt = np.diag([P['vx_var'], P['gyro_var']])
        self.Cp = np.zeros((3, 6)); self.Cp[0, 0] = self.Cp[1, 1] = self.Cp[2, 2] = 1
        self.Ct = np.zeros((2, 6)); self.Ct[0, 4] = 1; self.Ct[1, 5] = 1

    def yaw_out(self):
        return self.X[2] + self.X[3]      # ekf_module.cpp: yaw = biased_yaw + yaw_bias

    def step(self, dt):
        x, y, yaw, yb, vx, wz = self.X
        c, s = math.cos(yaw + yb), math.sin(yaw + yb)
        self.X = np.array([x + vx * c * dt, y + vx * s * dt, yaw + wz * dt, yb, vx, wz])
        A = np.eye(6)
        A[0, 2] = A[0, 3] = -vx * s * dt; A[0, 4] = c * dt
        A[1, 2] = A[1, 3] = vx * c * dt; A[1, 4] = s * dt
        A[2, 5] = dt
        Q = np.diag([0, 0, (P['q_yaw'] * dt) ** 2, 0, (P['q_vx'] * dt) ** 2, (P['q_wz'] * dt) ** 2])
        self.P = A @ self.P @ A.T + Q
        updated = False
        self.rejected = False
        for it in self.pq:
            z = it[0].copy()
            xs = it[2] if len(it) > 2 else self.X      # state at the scan stamp (delay slot)
            d = z - xs[:3]
            d[2] = wrap(d[2])
            S = self.P[:3, :3]
            md = math.sqrt(max(d @ np.linalg.solve(S, d), 0.0))
            self.maha = md
            if md <= P['pose_gate']:
                K = self.P @ self.Cp.T @ np.linalg.inv(self.Cp @ self.P @ self.Cp.T + self.Rp)
                self.X = self.X + K @ d
                self.P = (np.eye(6) - K @ self.Cp) @ self.P
                updated = True
            else:
                self.rejected = True
            it[1] += 1
        self.pq = []
        for it in self.tq:
            d = it[0] - self.X[4:]
            S = self.P[4:, 4:]
            if math.sqrt(max(d @ np.linalg.solve(S, d), 0.0)) <= P['twist_gate']:
                K = self.P @ self.Ct.T @ np.linalg.inv(self.Ct @ self.P @ self.Ct.T + self.Rt)
                self.X = self.X + K @ d
                self.P = (np.eye(6) - K @ self.Ct) @ self.P
            it[1] += 1
        self.tq = []
        self.noupd = 0 if updated else self.noupd + 1


def _bicycle_mats(v, k, dt):
    L, tau = P['L'], P['steer_tau']
    v = v if abs(v) > 1e-4 else 1e-4
    dr = math.atan(L * k)
    dr = max(-P['steer_max'], min(P['steer_max'], dr))
    c2 = 1 / math.cos(dr) ** 2
    a = np.array([[0, v, 0], [0, 0, v / L * c2], [0, 0, -1 / tau]])
    b = np.array([0, 0, 1 / tau])
    w = np.array([0, -v * k + v / L * (math.tan(dr) - dr * c2), 0])
    M = np.linalg.inv(np.eye(3) - dt * 0.5 * a)
    return M @ (np.eye(3) + dt * 0.5 * a), M @ b * dt, M @ w * dt


def mpc_first_move(x0, u_prev, vs, ks):
    """Unconstrained Autoware MPC (mpc.cpp generateMPCMatrix) solved exactly by a
    backward Riccati recursion on z = [e_y, e_psi, delta, u_prev, 1]: same first move as
    the QP without its steer / rate bounds (applied afterwards)."""
    N, dt = P['mpc_N'], P['mpc_dt']
    n = 5
    V = np.zeros((n, n))
    K0 = None
    for i in range(N - 1, -1, -1):
        v, k = vs[i], ks[i]
        Ad, Bd, Wd = _bicycle_mats(v, k, dt)
        F = np.zeros((n, n)); F[:3, :3] = Ad; F[:3, 4] = Wd; F[4, 4] = 1.0
        G = np.zeros(n); G[:3] = Bd; G[3] = 1.0
        Qz = np.zeros((n, n))
        last = i == N - 1
        Qz[0, 0] = P['w_term_lat'] if last else P['w_lat']
        Qz[1, 1] = (P['w_term_head'] if last else P['w_head']) + v * v * P['w_head_v2']
        R = P['w_steer'] + v * v * P['w_steer_v2']
        uref = math.atan(P['L'] * k)
        if abs(uref) < math.radians(P['zero_ff_deg']):
            uref = 0.0
        j = (vs[i - 1] ** 2 * P['w_jerk'] / dt ** 2) if i > 0 else 0.0
        Vt = Qz + V
        Hu = G @ Vt @ G + R + j
        h = G @ Vt @ F
        h[4] -= R * uref
        h[3] -= j
        K = h / Hu
        e4 = np.zeros(n); e4[4] = 1
        e3 = np.zeros(n); e3[3] = 1
        V = F.T @ Vt @ F + R * uref ** 2 * np.outer(e4, e4) + j * np.outer(e3, e3) - Hu * np.outer(K, K)
        V = 0.5 * (V + V.T)
        K0 = K
    z = np.array([x0[0], x0[1], x0[2], u_prev, 1.0])
    return float(-K0 @ z)


def pid_thresholds(dt):
    """pose_instability_detector.cpp calculate_threshold."""
    vm, vs, wm, ws, wb = P['pid_vmax'], P['pid_vscale'], P['pid_wmax'], P['pid_wscale'], P['pid_wbias']
    lon = vm * vs * 0.01 * dt
    nx = vm / wm * math.sin(wm * dt)
    ny = vm / wm * (1 - math.cos(wm * dt))
    lat = 0.0
    for hs, as_ in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        ev = vm * (1 + hs * vs * 0.01)
        ew = wm * (1 + as_ * ws * 0.01) + as_ * wb
        ex = ev / ew * math.sin(ew * dt) - nx
        ey = ev / ew * (1 - math.cos(ew * dt)) - ny
        lat = max(lat, abs(ex * math.sin(wm * dt) - ey * math.cos(wm * dt)))
    yaw = (wm * ws * 0.01 + wb) * dt
    return lon + P['pid_lon_tol'], lat + P['pid_lat_tol'], yaw + P['pid_ang_tol']


# ══════════════════════════════════════════════════════════════════════════════
# fault model (fault_injector._on_imu)
# ══════════════════════════════════════════════════════════════════════════════
def faulted_gyro(w, t, windows, state):
    for k, win in enumerate(windows):
        if win['on'] <= t < win['off']:
            kind = win['kind']
            if kind == 'bias':
                return w + win['b']
            if kind == 'scale':
                return w * win['k']
            if kind == 'stuck':
                if state.get(k) is None:
                    state[k] = win.get('value', w)     # 'value': a fitted frozen level (v2 evaluator)
                return state[k]
            if kind == 'ramp':
                return w + min(win['max'], win['rate'] * (t - win['on']))
    return w


def ndt_offset(t, windows):
    """NDT pose-fault offset at t (added 2026-11-29 for LiDAR faults): sum over windows of
    kind 'ndt' of (dyaw rad, dlat m), scaled by a linear ramp over ramp_s. A window may carry
    a framework correction: from corr_t on, ratio * offset(t - corr_lag_s) is subtracted (the
    estimate, tracked with a lag)."""
    def f(win, tt):
        if not (win['on'] <= tt < win['off']):
            return 0.0, 0.0
        r = win.get('ramp_s', 0.0)
        k = 1.0 if r <= 0 else min(1.0, max(0.0, (tt - win['on']) / r))
        return win.get('dyaw', 0.0) * k, win.get('dlat', 0.0) * k
    oy = ol = 0.0
    for win in windows:
        if win.get('kind') != 'ndt':
            continue
        y_, l_ = f(win, t)
        if win.get('corr_t') is not None and t >= win['corr_t']:
            yc, lc = f(win, t - win.get('corr_lag_s', 0.0))
            y_ -= win.get('corr_ratio_yaw', 1.0) * yc
            l_ -= win.get('corr_ratio_lat', 1.0) * lc
        oy += y_
        ol += l_
    return oy, ol


def ndt_lost(t, windows):
    """NDT silent at t (window kind 'ndt_lost', added 2026-11-30): a LiDAR dropout, a range cut
    or a delay large enough that NDT stops publishing. The EKF then dead-reckons on the twist."""
    return any(w.get('kind') == 'ndt_lost' and w['on'] <= t < w['off'] for w in windows)


def lock_prob(psi_deg, pos_err, a):
    if pos_err > a['lock_pos_m']:
        return 0.0
    return 1.0 / (1.0 + math.exp((abs(psi_deg) - a['lock_c_deg']) / a['lock_w_deg']))


# ══════════════════════════════════════════════════════════════════════════════
# closed loop
# ══════════════════════════════════════════════════════════════════════════════
def simulate(route, sdf, prof, t0, t1, windows, seed=0, a=None, stop_after_dep=2.0):
    """prof: recorded truth (t, x, y, yaw, v, wz, ...) giving the exogenous speed v(t) and
    the initial pose at t0 (warm-up should start >= 10 s before the first onset)."""
    a = dict(A, **(a or {}))
    rng = np.random.default_rng(seed)
    dt = a['dt']
    tp, vp = prof[:, 0], np.clip(prof[:, 4], 0, None)
    i0 = int(np.searchsorted(tp, t0))
    x, y, th = prof[i0, 1], prof[i0, 2], prof[i0, 3]
    v = float(np.interp(t0, tp, vp))
    hint, _, _, _ = route.nearest(x, y, int(route.s_of_xy(x, y) / route.ds), win=40)
    ekf = EKF(x, y, th, v, a['r_yaw_scale'])
    delta = 0.0
    nbuf = int(round(a['plant_delay'] / dt))
    buf = [0.0] * nbuf
    cmd = 0.0; u_raw_prev = 0.0; u_lpf = 0.0
    in_buf = [0.0] * int(round(P['input_delay'] / P['ctrl_period']))
    stuck_state = {}
    has_ndt_fault = any(w.get('kind') == 'ndt' for w in windows)
    gyro_last = 0.0
    imu_acc = []
    lpf_a = 1 - math.exp(-2 * math.pi * 3.0 * P['ctrl_period'])
    thr_lon, thr_lat, thr_yaw = pid_thresholds(P['pid_period'])
    pid_ref = None
    twist_hist = []
    ehint = hint
    log = []
    t = t0
    next_imu = next_tw = next_ekf = next_ndt = next_mpc = t0
    next_log = t0
    next_pid = t0 + P['pid_period']
    dep_t = None
    mpc_fail = False
    ndt_pub = 0
    ndt_pending = []
    while t < t1:
        v = float(np.interp(t, tp, vp))
        # plant
        delta_cmd = buf.pop(0); buf.append(cmd)
        delta += (delta_cmd - delta) * dt / a['plant_tau']
        delta = max(-P['steer_max'], min(P['steer_max'], delta))
        w_true = v * math.tan(delta) / P['L']
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w_true * dt
        # IMU 30 Hz -> fault injector
        if t >= next_imu:
            g = w_true + rng.normal(0, a['gyro_sd'])
            imu_acc.append(faulted_gyro(g, t, windows, stuck_state))
            next_imu += 1 / 30.0
        # gyro_odometer -> twist
        if t >= next_tw and imu_acc:
            wz = float(np.mean(imu_acc)); imu_acc = []
            vx = v + rng.normal(0, 0.01)
            if abs(wz) < P['stop_wz'] and abs(vx) < P['stop_vx']:
                wz = 0.0
            ekf.tq.append([np.array([vx, wz]), 0])
            twist_hist.append((t, vx, wz))
            next_tw += 1 / P['twist_rate']
        # NDT 10 Hz, initial guess = EKF pose
        if t >= next_ndt and ndt_lost(t, windows):
            ndt_pub = 0                            # LiDAR reference lost: no NDT output
            next_ndt += 1 / P['ndt_rate']
        if t >= next_ndt:
            # NDT converges to the true pose, or to the offset pose under a LiDAR pose fault
            oy, ol = ndt_offset(t, windows) if has_ndt_fault else (0.0, 0.0)
            tx_, ty_, tth_ = x - math.sin(th) * ol, y + math.cos(th) * ol, th + oy
            psi = wrap(ekf.yaw_out() - tth_)
            perr = math.hypot(ekf.X[0] - tx_, ekf.X[1] - ty_)
            if rng.random() < lock_prob(math.degrees(psi), perr, a):
                z = np.array([tx_ + rng.normal(0, a['ndt_sd_xy']), ty_ + rng.normal(0, a['ndt_sd_xy']),
                              tth_ + rng.normal(0, a['ndt_sd_yaw'])])
                # the measurement is of the biased yaw state: EKF compares NDT yaw with X[YAW]
                z[2] = ekf.X[2] + wrap(z[2] - ekf.X[2])
                ndt_pending.append((t + a['ndt_latency'], z, ekf.X.copy()))
                ndt_pub = 1
            else:
                ndt_pub = 0
            next_ndt += 1 / P['ndt_rate']
        while ndt_pending and ndt_pending[0][0] <= t:
            _, z, xs = ndt_pending.pop(0)
            z = z.copy(); z[2] = xs[2] + wrap(z[2] - xs[2])
            ekf.pq.append([z, 0, xs])
        # EKF 50 Hz
        if t >= next_ekf:
            ekf.step(1 / P['ekf_rate'])
            next_ekf += 1 / P['ekf_rate']
        # pose_instability_detector, 0.5 s timer
        if t >= next_pid:
            ok_yaw = ok_lat = True
            if pid_ref is not None:
                xr, yr, thr_ = pid_ref
                for (tt, vx, wz) in [h for h in twist_hist if h[0] > next_pid - P['pid_period']]:
                    xr += vx * math.cos(thr_) / P['twist_rate']
                    yr += vx * math.sin(thr_) / P['twist_rate']
                    thr_ += wz / P['twist_rate']
                ye = ekf.yaw_out()
                dyaw = wrap(thr_ - ye)
                dl = -math.sin(ye) * (xr - ekf.X[0]) + math.cos(ye) * (yr - ekf.X[1])
                ok_yaw = abs(dyaw) < thr_yaw
                ok_lat = abs(dl) < thr_lat
            pid_ref = (ekf.X[0], ekf.X[1], ekf.yaw_out())
            twist_hist = twist_hist[-40:]
            pid_flag = (not ok_yaw) * 1 + (not ok_lat) * 2
            next_pid += P['pid_period']
        else:
            pid_flag = None
        # MPC 33 Hz on the EKF pose
        if t >= next_mpc:
            ex, ey, eyaw, ev = ekf.X[0], ekf.X[1], ekf.yaw_out(), max(ekf.X[4], 0.0)
            ehint, es, elat, eyref = route.nearest(ex, ey, ehint)
            eyaw_err = wrap(eyaw - eyref)
            mpc_fail = abs(elat) > P['nearest_dist'] or abs(eyaw_err) > P['nearest_yaw']
            if v < 0.01:
                pass                               # isStoppedState: hold the previous command
            elif not mpc_fail:
                # delay compensation (updateStateForDelayCompensation)
                xs = np.array([elat, eyaw_err, delta])
                sc = es
                for u in in_buf:
                    kk, _ = route.at(sc)
                    Ad, Bd, Wd = _bicycle_mats(ev, kk, P['ctrl_period'])
                    xs = Ad @ xs + Bd * u + Wd
                    sc += ev * P['ctrl_period']
                tt = t + P['input_delay'] + np.arange(P['mpc_N']) * P['mpc_dt']
                vs = np.maximum(np.interp(tt, tp, vp), 0.05)
                ss = sc + np.r_[0, np.cumsum(vs[:-1] * P['mpc_dt'])]
                ks, _ = route.at(ss)
                u = mpc_first_move(xs, u_raw_prev, vs, ks)
                rl = P['steer_rate_mpc'] * P['ctrl_period']
                u = max(u_raw_prev - rl, min(u_raw_prev + rl, u))
                u = max(-P['steer_max'], min(P['steer_max'], u))
                u_raw_prev = u
                u_lpf += lpf_a * (u - u_lpf)
                in_buf.pop(0); in_buf.append(u_lpf)
                # vehicle_cmd_gate (steer, lateral-acceleration and rate limits)
                lim = min(P['gate_steer'], math.atan(P['gate_lat_acc'] * P['L'] / max(ev, 0.1) ** 2))
                c = max(-lim, min(lim, u_lpf))
                rl = P['gate_steer_rate'] * P['ctrl_period']
                cmd = max(cmd - rl, min(cmd + rl, c))
            next_mpc += P['ctrl_period']
        if t >= next_log:
            _, ts_, tlat, tyref = route.nearest(x, y, hint)
            hint = _
            m = sdf.margin(x, y)
            psi = wrap(ekf.yaw_out() - th)
            ye = ekf.yaw_out()
            dxe, dye = ekf.X[0] - x, ekf.X[1] - y
            lat_err = -math.sin(ye) * dxe + math.cos(ye) * dye
            Pxy = ekf.P[:2, :2]
            ell = P['ell_scale'] * math.sqrt(max(np.linalg.eigvalsh(Pxy)))
            nvec = np.array([-math.sin(ye), math.cos(ye)])
            ell_lat = P['ell_scale'] * math.sqrt(max(nvec @ Pxy @ nvec, 0))
            _, _, elat_, eyref_ = route.nearest(ekf.X[0], ekf.X[1], ehint)
            log.append((t, x, y, th, v, delta, psi, lat_err, tlat, m, ndt_pub, ekf.noupd, ekf.maha,
                        ekf.rejected, ell, ell_lat, elat_, wrap(ye - eyref_), mpc_fail,
                        -1 if pid_flag is None else pid_flag, w_true, gyro_last))
            next_log += 0.1
            if m < 0 and dep_t is None:
                dep_t = t
            if dep_t is not None and t - dep_t > stop_after_dep:
                break
        gyro_last = imu_acc[-1] if imu_acc else gyro_last
        t += dt
    cols = ('t x y th v delta psi lat_err tlat margin ndt noupd maha rej ell ell_lat est_lat est_yaw_err '
            'mpc_fail pid w_true gyro').split()
    L = np.array(log, dtype=float)
    return {c: L[:, i] for i, c in enumerate(cols)}


# ══════════════════════════════════════════════════════════════════════════════
# metrics (same definitions for model and recorded trials)
# ══════════════════════════════════════════════════════════════════════════════
MANIFEST_PSI_DEG, MANIFEST_LAT_M = 0.34, 0.06      # experiment_plan.md three-tier thresholds
GRAZE_M = 0.05
# Lane-level consequence (pre-registered 2026-11-29, before the rest of the sweep). The road-edge
# label alone missed the stuck-straight trials of 2026-11-29 (10 m sideways, 130 deg, inside a wide
# road). Route lanes: median width 3.16 m (goal_007) / 3.01 m (goal_012), narrowest 2.17 / 2.45 m;
# vehicle 1.90 m wide (vehicle_info). Nominal drives stay within 0.89 m of the reference path
# (max over 6 nominal trials, one goal_012 trial; the others <= 0.19 m).
LANE_EXIT_M = 1.5          # vehicle centre half a lane off its path: in another lane -> consequential
LANE_INTRUSION_M = 0.6     # body over the lane line (descriptor only: nominal reaches 0.89 m once)


def _first(t, mask, t_ref):
    i = np.flatnonzero(mask)
    return None if not len(i) else round(float(t[i[0]] - t_ref), 1)


def summarize_series(t, psi, lat_err, tlat, margin, ndt_t, onset, t_end, extra=None):
    """t: series clock; ndt_t: times of published NDT poses (lock); onset: first fault on;
    t_end: end of the scoring window (last fault off + 10 s, cut at departure)."""
    dep_i = np.flatnonzero((margin < 0) & (t >= onset))
    dep = None if not len(dep_i) else float(t[dep_i[0]])
    end = min(t_end, dep) if dep is not None else t_end
    w = (t >= onset) & (t <= end)
    if not w.any():
        w = (t >= onset)
    # NDT lock lost = first gap > 1.0 s in published NDT poses after onset (EKF pose
    # no-update WARN is 50 cycles = 1 s), the lost-lock time = start of that gap
    nt = ndt_t[(ndt_t >= onset - 1) & (ndt_t <= end + 1)]
    gaps = np.diff(np.r_[nt, end]) if len(nt) else np.array([end - onset])
    gi = np.flatnonzero(gaps > 1.0)
    lost = None if not len(gi) else round(float((nt[gi[0]] if len(nt) else onset) - onset), 1)
    pk = np.degrees(np.abs(psi[w]))
    out = {
        'peak_psi_deg': round(float(pk.max()), 2) if len(pk) else None,
        'peak_lat_err_m': round(float(np.abs(lat_err[w]).max()), 2),
        'peak_dev_m': round(float(np.abs(tlat[w]).max()), 2),
        'min_margin_m': round(float(margin[w].min()), 2),
        'ndt_lost_s': lost,
        'departure_s': None if dep is None else round(dep - onset, 1),
        'departure': dep is not None and float(margin[w].min()) < 0,
        'graze': dep is not None and float(margin[w].min()) > -GRAZE_M,
        'manifested': bool((pk > MANIFEST_PSI_DEG).any() or (np.abs(lat_err[w]) > MANIFEST_LAT_M).any()),
        't_manifest_s': _first(t[w], (np.degrees(np.abs(psi[w])) > MANIFEST_PSI_DEG) |
                               (np.abs(lat_err[w]) > MANIFEST_LAT_M), onset),
        'lane_intrusion': bool((np.abs(tlat[w]) > LANE_INTRUSION_M).any()),
        'lane_exit': bool((np.abs(tlat[w]) > LANE_EXIT_M).any()),
        'lane_exit_s': _first(t[w], np.abs(tlat[w]) > LANE_EXIT_M, onset),
    }
    if extra:
        out.update(extra)
    return out


def recorded_series(z, route, sdf):
    gt, est = z['gt'], z['est']
    t = gt[::6, 0]                                         # 60 Hz -> 10 Hz
    g = gt[::6]
    ei = np.searchsorted(est[:, 0], t).clip(0, len(est) - 1)
    e = est[ei]
    psi = wrap(e[:, 3] - g[:, 3])
    dx, dy = e[:, 1] - g[:, 1], e[:, 2] - g[:, 2]
    lat_err = -np.sin(e[:, 3]) * dx + np.cos(e[:, 3]) * dy
    tlat, margin = np.zeros(len(t)), np.zeros(len(t))
    hint = int(route.s_of_xy(g[0, 1], g[0, 2]) / route.ds)
    for k in range(len(t)):
        hint, _, tlat[k], _ = route.nearest(g[k, 1], g[k, 2], hint)
        margin[k] = sdf.margin(g[k, 1], g[k, 2])
    return t, psi, lat_err, tlat, margin


def recorded_monitors(z, onset, end):
    def first(name, lvl):
        d = z['diag_' + name]
        if not len(d):
            return 'absent'
        m = (d[:, 0] >= onset) & (d[:, 0] <= end) & (d[:, 1] >= lvl)
        return round(float(d[m, 0][0] - onset), 1) if m.any() else None
    mrm = z['mrm']
    mm = mrm[(mrm[:, 0] >= onset) & (mrm[:, 0] <= end + 5) & (mrm[:, 1] >= 2)] if len(mrm) else mrm
    return {
        'ekf_warn': first('ekf', 1), 'ekf_error': first('ekf', 2),
        'lem_warn': first('lem', 1), 'lem_error': first('lem', 2),
        'ndt_warn': first('ndt', 1), 'aeb': first('aeb', 2),
        'cv_dev_error': first('cv_dev', 2), 'cv_yaw_warn': first('cv_yaw', 1),
        'lane_departure': first('ldc', 1), 'pose_instability': first('pid', 2),
        'gyro_validator_warn': first('gyro_val', 1),
        'mrm': (round(float(mm[0, 0] - onset), 1) if len(mm) else None),
    }


def model_monitors(L, onset, end):
    t = L['t']
    w = (t >= onset) & (t <= end)

    def first(mask):
        i = np.flatnonzero(mask & w)
        return None if not len(i) else round(float(t[i[0]] - onset), 1)
    return {
        'ekf_warn': first(L['noupd'] >= P['pose_noupd_warn']),
        'ekf_error': first((L['noupd'] >= P['pose_noupd_err']) | (L['ell'] > P['ell_err']) |
                           (L['ell_lat'] > P['ell_lat_err'])),
        'lem_warn': first((L['ell'] > P['ell_warn']) | (L['ell_lat'] > P['ell_lat_warn'])),
        'lem_error': first((L['ell'] > P['ell_err']) | (L['ell_lat'] > P['ell_lat_err'])),
        'ndt_warn': first(L['ndt'] < 0.5),
        'maha_gate_reject': first(L['rej'] > 0),
        'pose_instability_yaw': first((L['pid'] >= 0) & ((L['pid'].astype(int) & 1) > 0)),
        'cv_dev_error': first(np.abs(L['est_lat']) > P['cv_max_dev']),
        'cv_yaw_warn': first(np.abs(L['est_yaw_err']) > P['cv_yaw_warn']),
        'mpc_nearest_fail': first(L['mpc_fail'] > 0),
    }


def model_summary(L, onset, t_end):
    t = L['t']
    s = summarize_series(t, L['psi'], L['lat_err'], L['tlat'], L['margin'], t[L['ndt'] > 0.5], onset, t_end)
    end = onset + (s['departure_s'] if s['departure_s'] is not None else t_end - onset)
    s['monitors'] = model_monitors(L, onset, end)
    return s


# ══════════════════════════════════════════════════════════════════════════════
# validation on the 24 development trials
# ══════════════════════════════════════════════════════════════════════════════
_ROUTES, _SDF = {}, None


def _route(goal):
    if goal not in _ROUTES:
        key = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(CACHE_DIR, f'nominal__{goal}__*.npz')))[0]
        _ROUTES[goal] = Route(load_cache(key)['gt'])
    return _ROUTES[goal]


def _sdf():
    global _SDF
    if _SDF is None:
        _SDF = SDF()
    return _SDF


def windows_from_fault(fault, fw):
    ip = fault.get('imu_params', {})
    kind = {'imu_bias': 'bias', 'imu_scale_factor': 'scale', 'imu_stuck_at': 'stuck',
            'imu_bias_ramp': 'ramp'}[fault['imu_fault']]
    out = []
    for on, off in fw:
        w = {'on': float(on), 'off': float(off) if np.isfinite(off) else 1e12, 'kind': kind}
        w.update(b=ip.get('gyro_bias_rads', 0.0), k=ip.get('gyro_scale_factor', 1.0),
                 rate=ip.get('gyro_bias_rate_rads_per_s', 0.0), max=ip.get('max_gyro_bias_rads', 0.0))
        out.append(w)
    return out


def _validate_one(job):
    key, seed, a = job
    a = dict(A, **(a or {}))
    z = load_cache(key)
    goal = key.split('__')[1]
    route, sdf = _route(goal), _sdf()
    fault = json.loads(str(z['fault']))
    wins = windows_from_fault(fault, z['fw'])
    onset = wins[0]['on']
    gt = z['gt']
    t_end = min(gt[-1, 0] - 1, onset + 200.0)
    L = simulate(route, sdf, gt, onset - 15.0, t_end, wins, seed=seed, a=a)
    last_off = max([w['off'] for w in wins if w['off'] < 1e11] or [t_end])
    s = model_summary(L, onset, min(t_end, max(last_off, onset) + 10.0 if last_off < 1e11 else t_end))
    s['windows_lost'] = _windows_lost(L, wins)
    return key, seed, s


def _windows_lost(L, wins):
    """per fault window: did the model lose NDT lock inside it (>1 s without NDT)."""
    out = []
    t = L['t']
    for w in wins:
        m = (t >= w['on']) & (t <= min(w['off'], t[-1]))
        if not m.any():
            break
        out.append(bool((L['noupd'][m] >= P['pose_noupd_warn']).any()))
    return out


def recorded_summary(key):
    z = load_cache(key)
    goal = key.split('__')[1]
    route, sdf = _route(goal), _sdf()
    fault = json.loads(str(z['fault']))
    wins = windows_from_fault(fault, z['fw'])
    onset = wins[0]['on']
    gt = z['gt']
    t_end = min(gt[-1, 0] - 1, onset + 200.0)
    last_off = max([w['off'] for w in wins if w['off'] < 1e11] or [t_end])
    t_score = min(t_end, last_off + 10.0) if last_off < 1e11 else t_end
    t, psi, lat_err, tlat, margin = recorded_series(z, route, sdf)
    s = summarize_series(t, psi, lat_err, tlat, margin, z['ndt'][:, 0], onset, t_score)
    end = onset + (s['departure_s'] if s['departure_s'] is not None else t_score - onset)
    s['monitors'] = recorded_monitors(z, onset, end)
    # per-window lock loss from the recorded NDT stream
    nt = z['ndt'][:, 0]
    wl = []
    for w in wins:
        if w['on'] > t_score:
            break
        hi = min(w['off'], t_score)
        q = nt[(nt >= w['on'] - 0.5) & (nt <= hi)]
        wl.append(bool(len(q) < 2 or np.diff(np.r_[w['on'], q, hi]).max() > 1.0))
    s['windows_lost'] = wl
    s['n_windows'] = len(wins)
    s['stops'] = recorded_stops(gt, goal, onset, t_score)
    return s


def recorded_stops(gt, goal, onset, t_end, v_stop=0.5, min_s=2.0):
    """Stops (speed < v_stop for >= min_s) between onset and t_end: onset-relative time,
    route arc s, and the nearest traffic light ahead within 60 m (route_arcs tl_s) -- the
    light-phase confound found on 2026-11-29 (a red light can hold the car through the
    place where the fault would have mattered)."""
    ra = json.load(open(ROUTE_ARCS))['goals'][goal]
    tl_s = ra.get('tl_s', [])
    s_arc = _arc(gt)
    v = np.r_[0, np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / np.maximum(np.diff(gt[:, 0]), 1e-3)]
    w = (gt[:, 0] >= onset) & (gt[:, 0] <= t_end)
    out, i, n = [], 0, len(gt)
    idx = np.flatnonzero(w)
    k = 0
    while k < len(idx):
        j = idx[k]
        if v[j] < v_stop:
            j2 = j
            while j2 + 1 < n and v[j2 + 1] < v_stop and gt[j2 + 1, 0] <= t_end:
                j2 += 1
            if gt[j2, 0] - gt[j, 0] >= min_s:
                sj = float(s_arc[j])
                ahead = [x for x in tl_s if -5.0 <= x - sj <= 60.0]
                out.append({'t_s': round(float(gt[j, 0] - onset), 1), 'dur_s': round(float(gt[j2, 0] - gt[j, 0]), 1),
                            's_m': round(sj, 1), 'tl_ahead_m': round(ahead[0] - sj, 1) if ahead else None})
            k = int(np.searchsorted(idx, j2 + 1))
        else:
            k += 1
    return out


def dev_keys():
    return sorted(os.path.basename(p)[:-4] for c in DEV_CAMPAIGNS
                  for p in glob.glob(os.path.join(CACHE_DIR, f'{c}__goal_0*.npz')))


def cmd_validate(args):
    keys = dev_keys()
    jobs = [(k, s, dict(A)) for k in keys for s in range(args.seeds)]
    res = {}
    with Pool(args.jobs) as pool:
        for k, s, out in pool.imap_unordered(_validate_one, jobs):
            res.setdefault(k, []).append(out)
            print('model', k, s, out['peak_psi_deg'], out['ndt_lost_s'], out['departure_s'], flush=True)
    rows = []
    for k in keys:
        rec = recorded_summary(k)
        rows.append({'trial': k, 'recorded': rec, 'model': res[k]})
    os.makedirs(OUT_DIR, exist_ok=True)
    name = 'validation_source_only.json' if A['r_yaw_scale'] == 1.0 else 'validation.json'
    json.dump(rows, open(os.path.join(OUT_DIR, name), 'w'), indent=1, default=_json)
    return rows


def _json(o):
    if isinstance(o, (np.floating,)):
        return float(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    raise TypeError(type(o))



# ══════════════════════════════════════════════════════════════════════════════
# prediction of the sweep cells
# ══════════════════════════════════════════════════════════════════════════════
DRY_RUN = os.path.join(REPO_DIR, 'experiments', 'analysis', 'onset_gate_dry_run', 'summary.json')
TURN_ZONES = os.path.join(REPO_DIR, 'experiments', 'configs', 'turn_zones.json')
RUNWAY_S = {'goal_007': 67.0, 'goal_012': 80.0}     # arc length (nominal truth) at runway_cleared, dev fault logs
LOCK_JITTER = (-0.5, 0.0, 0.5)                      # lock-centre uncertainty (deg), one per seed


def sweep_cells():
    import yaml
    c = yaml.safe_load(open(CAMPAIGNS))['campaigns']
    return {k: v for k, v in c.items() if k.startswith('imu_sweep_') or k.startswith('h2_')}


def _arc(gt):
    return np.r_[0, np.cumsum(np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])))]


def _time_at_xy(gt, x, y, t_after, radius):
    d = np.hypot(gt[:, 1] - x, gt[:, 2] - y)
    m = (gt[:, 0] >= t_after) & (d <= radius)
    i = np.flatnonzero(m)
    return float(gt[i[0], 0]) if len(i) else None


def _gate_key(cfg):
    m = cfg['mode']
    if m == 'time_to_turn':
        return f"ttt_{int(cfg['ttt_s'])}"
    if m == 'none_within':
        if set(cfg.get('clear_of', ['turn'])) - {'turn'}:
            return f"clear_{int(cfg.get('none_s', 20))}"
        return f"none_{int(cfg.get('none_s', 20))}"
    if m == 'curve_entry':                         # dry_run_onset_gates.py default names
        return 'curve_outside_turns' if cfg.get('where') == 'outside_turns' else 'curve_any'
    return m


def plan_windows(cell, goal, nom_key, gt):
    """Fault windows (sim time) the injector would produce on this nominal drive."""
    f = cell['fault']
    ip = f.get('imu_params', {})
    kind = {'imu_bias': 'bias', 'imu_scale_factor': 'scale', 'imu_stuck_at': 'stuck', 'imu_bias_ramp': 'ramp'}[f['imu_fault']]
    base = dict(kind=kind, b=ip.get('gyro_bias_rads', 0.0), k=ip.get('gyro_scale_factor', 1.0),
                rate=ip.get('gyro_bias_rate_rads_per_s', 0.0), max=ip.get('max_gyro_bias_rads', 0.0))
    s = _arc(gt)
    t_rw = float(gt[np.searchsorted(s, RUNWAY_S[goal]), 0])
    tz = json.load(open(TURN_ZONES))['goals'][goal]['turn_zones']
    ra = json.load(open(ROUTE_ARCS))['goals'][goal]
    note = ''
    if kind == 'ramp':
        return [dict(base, on=t_rw, off=t_rw + ip.get('off_after_s', 1e9))], t_rw, 'ramp from runway clear'
    gate = ip.get('onset_gate')
    if gate is None:                               # zone-gated scale / stuck: every turn
        wins, t = [], t_rw
        for z_ in tz:
            on = _time_at_xy(gt, z_['x'], z_['y'], t, 15.0)
            if on is None:
                continue
            off = _time_at_xy(gt, z_['end_x'], z_['end_y'], on, 8.0) or on + 30
            wins.append(dict(base, on=on, off=off))
            t = off + ip.get('off_seconds', 10)
        return wins, (wins[0]['on'] if wins else None), 'turn zones'
    dr = json.load(open(DRY_RUN))
    g, trial = nom_key.split('__')[1], nom_key.split('__')[2]
    fires = dr.get(f'{g}/{trial}', {}).get(_gate_key(gate), [])
    t_start = gt[0, 0]
    fires = [fr for fr in fires if t_start + fr['t_rel'] >= t_rw]
    if not fires:
        return [], None, 'gate never fires after runway'
    fr = fires[0]
    on = t_start + fr['t_rel']
    end = gate.get('end') or ('before_turn' if gate['mode'] == 'none_within' else
                              'turn_end' if gate['mode'] == 'time_to_turn' and kind in ('scale', 'stuck') else 'duration')
    on_s = ip.get('on_seconds', 30)
    if end == 'duration':
        off = on + on_s
    elif end == 'before_turn':
        rel = fr.get('on_until_release_s')
        off = on + min(on_s, rel if rel is not None else on_s)
    else:                                          # turn_end of the target turn
        nxt = [tt for tt in ra['turns'] if tt['s_start'] > fr['s_m'] - 1]
        if not nxt:
            off = on + 120
        else:
            j = int(round(nxt[0]['s_end']))
            xe, ye = ra['xy'][min(j, len(ra['xy']) - 1)]
            off = _time_at_xy(gt, xe, ye, on, 8.0) or on + 120
            off = min(off, on + 120)
        note = f"realized time to turn {fr.get('realized_tt_turn_s')}"
    if fr.get('realized_tt_turn_s') is not None:
        note = note or f"realized time to turn {round(fr['realized_tt_turn_s'], 1)} s"
    return [dict(base, on=on, off=off)], on, note


def _predict_one(job):
    cell_name, cell, goal, nom_key, seed = job
    gt = load_cache(nom_key)['gt']
    route, sdf = _route(goal), _sdf()
    wins, onset, note = plan_windows(cell, goal, nom_key, gt)
    if onset is None or not wins:
        return cell_name, goal, nom_key, seed, {'skipped': note}
    last = max(w['off'] for w in wins)
    t_end = min(gt[-1, 0] - 1, last + 15.0, onset + 160.0)
    a = dict(A, lock_c_deg=A['lock_c_deg'] + LOCK_JITTER[seed % len(LOCK_JITTER)])
    L = simulate(route, sdf, gt, max(gt[0, 0] + 1, onset - 12.0), t_end, wins, seed=seed, a=a)
    sm = model_summary(L, onset, min(t_end, last + 10.0))
    sm['windows_lost'] = _windows_lost(L, wins)
    sm['on_s'] = [round(w['off'] - w['on'], 1) for w in wins]
    sm['v_onset'] = round(float(np.interp(onset, gt[:, 0], gt[:, 4])), 1)
    sm['note'] = note
    sm['lights'] = lights_in_window(gt, goal, onset, last)
    return cell_name, goal, nom_key, seed, sm


def lights_in_window(gt, goal, on, off):
    """Traffic lights the nominal drive passes (or stops at) between fault on and off, and
    whether that drive stopped there. The light phase follows AWSIM's fixed cycle and the
    trial's timing, so the prediction assumes the phase this nominal drive met (2026-11-29)."""
    tl_s = json.load(open(ROUTE_ARCS))['goals'][goal].get('tl_s', [])
    s_arc = _arc(gt)
    w = (gt[:, 0] >= on) & (gt[:, 0] <= off)
    if not w.any():
        return []
    s0, s1 = float(s_arc[w][0]), float(s_arc[w][-1])
    v = np.r_[0, np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / np.maximum(np.diff(gt[:, 0]), 1e-3)]
    out = []
    for x in tl_s:
        if s0 - 5.0 <= x <= s1 + 45.0:           # passed, or stopped short of it at its stop line
            near = w & (s_arc >= x - 45.0) & (s_arc <= x + 2.0)
            stopped = bool(near.any() and (v[near] < 0.5).sum() * np.median(np.diff(gt[:, 0])) >= 2.0)
            out.append({'tl_s': x, 'nominal_stopped': stopped})
    return out


def nominal_keys(goal):
    return sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(CACHE_DIR, f'nominal__{goal}__*.npz')))


def tier(s):
    if s.get('departure') or s.get('lane_exit'):
        return 'consequential'
    if s.get('manifested'):
        return 'manifested'
    return 'injected'


def aggregate(runs, goal):
    runs = [r for r in runs if 'skipped' not in r]
    if not runs:
        return None
    dep = [r['departure'] for r in runs]
    q = lambda k: [r[k] for r in runs if r.get(k) is not None]
    med = lambda xs: (round(float(np.median(xs)), 2) if xs else None)
    rng = lambda xs: ([round(float(min(xs)), 2), round(float(max(xs)), 2)] if xs else None)
    mons = {}
    for k in runs[0]['monitors']:
        v = [r['monitors'][k] for r in runs if r['monitors'][k] is not None]
        mons[k] = {'p': round(len(v) / len(runs), 2), 'median_s': med(v)}
    p_dep = float(np.mean(dep))
    tiers = [tier(r) for r in runs]
    return {
        'n': len(runs), 'p_departure': round(p_dep, 2),
        'p_graze_only': round(float(np.mean([r['graze'] for r in runs])), 2),
        'departure_s': {'median': med(q('departure_s')), 'range': rng(q('departure_s'))},
        'peak_psi_deg': {'median': med(q('peak_psi_deg')), 'range': rng(q('peak_psi_deg'))},
        'peak_dev_m': {'median': med(q('peak_dev_m')), 'range': rng(q('peak_dev_m'))},
        'peak_lat_err_m': {'median': med(q('peak_lat_err_m')), 'range': rng(q('peak_lat_err_m'))},
        'min_margin_m': {'median': med(q('min_margin_m')), 'range': rng(q('min_margin_m'))},
        'p_ndt_keeps_lock': round(float(np.mean([r['ndt_lost_s'] is None for r in runs])), 2),
        'ndt_lost_s': {'median': med(q('ndt_lost_s')), 'range': rng(q('ndt_lost_s'))},
        'p_manifested': round(float(np.mean([r['manifested'] for r in runs])), 2),
        'p_lane_exit': round(float(np.mean([bool(r.get('lane_exit')) for r in runs])), 2),
        'lane_exit_s': {'median': med(q('lane_exit_s')), 'range': rng(q('lane_exit_s'))},
        'p_lane_intrusion': round(float(np.mean([bool(r.get('lane_intrusion')) for r in runs])), 2),
        't_manifest_s': med(q('t_manifest_s')),
        'tiers': {t: tiers.count(t) for t in ('injected', 'manifested', 'consequential')},
        'monitors': mons,
        # Arm A: MRM only via AEB (emergency_braking in /autoware/modes/autonomous); dev data: AEB fired on
        # 9/9 goal_007 departures (toward obstacles) and 0/3 goal_012 departures -> empirical rule
        'p_mrm': round(p_dep * (1.0 if goal == 'goal_007' else 0.0), 2),
        'v_onset': rng(q('v_onset')), 'on_s': rng([x for r in runs for x in r['on_s']]),
        'notes': sorted(set(r['note'] for r in runs if r.get('note'))),
        # light-phase sensitivity: lights inside the fault window, and how many of the nominal
        # drives behind these predictions stopped at each (mixed = the phase matters, unsampled)
        'lights': _light_summary(runs),
    }


def _light_summary(runs):
    by = {}
    for r in runs:
        for l in r.get('lights', []):
            by.setdefault(l['tl_s'], []).append(l['nominal_stopped'])
    return {str(k): {'n': len(v), 'stopped': int(sum(v))} for k, v in sorted(by.items())}


def regime_analysis():
    """EKF + NDT only, straight line at fixed speed, constant gyro bias: steady heading
    error and time to lock loss (no controller; the controller does not change psi)."""
    out = []
    for v in (0.0, 5.0, 11.11):
        for b in (0.005, 0.01, 0.02, 0.03, 0.05, 0.065, 0.08, 0.1, 0.12):
            rng = np.random.default_rng(0)
            ekf = EKF(0, 0, 0, v, A['r_yaw_scale'])
            x = 0.0
            psis, lost = [], None
            t, nl = 0.0, 0
            for k in range(int(40 / 0.02)):
                t = k * 0.02
                x += v * 0.02
                wz = b + rng.normal(0, A['gyro_sd'])
                if abs(wz) < P['stop_wz'] and v < P['stop_vx']:
                    wz = 0.0
                if k % 2 == 0:                     # ~27 Hz twist
                    ekf.tq.append([np.array([v, wz]), 0])
                if k % 5 == 0:
                    psi = ekf.yaw_out()
                    if rng.random() < lock_prob(math.degrees(psi), abs(ekf.X[1]), A):
                        z = np.array([x, 0.0, ekf.X[2] + wrap(0.0 - ekf.X[2])])
                        ekf.pq.append([z, 0, ekf.X.copy()])
                ekf.step(0.02)
                nl = 0 if ekf.noupd == 0 else nl + 1
                if lost is None and ekf.noupd >= P['pose_noupd_warn']:
                    lost = round(t, 1)
                psis.append(math.degrees(ekf.yaw_out()))
            ps = np.array(psis)
            out.append({'v': v, 'b': b, 'psi_ss_deg': round(float(np.median(ps[int(10 / 0.02):int(20 / 0.02)])), 2)
                        if lost is None or lost > 20 else None,
                        'psi_2s_deg': round(float(ps[int(2 / 0.02)]), 2), 'lock_lost_s': lost})
    return out


def cmd_predict(args):
    cells = sweep_cells()
    jobs = []
    for name, cell in cells.items():
        for goal in cell['goals']:
            for nk in nominal_keys(goal):
                for sd in range(args.seeds):
                    jobs.append((name, cell, goal, nk, sd))
    res = {}
    with Pool(args.jobs) as pool:
        for name, goal, nk, sd, out in pool.imap_unordered(_predict_one, jobs):
            res.setdefault((name, goal), []).append(out)
            print('pred', name, goal, nk[-17:], sd, out.get('peak_psi_deg'), out.get('departure_s'), out.get('skipped', ''), flush=True)
    cells_out = []
    for name, cell in cells.items():
        for goal in cell['goals']:
            cells_out.append({'cell': name, 'goal': goal, 'description': cell.get('description', ''),
                              'fault': cell['fault'], 'aggregate': aggregate(res.get((name, goal), []), goal),
                              'runs': res.get((name, goal), [])})
    out = {'params_source': P, 'assumptions': A, 'regimes': regime_analysis(), 'cells': cells_out}
    json.dump(out, open(os.path.join(OUT_DIR, 'predictions.json'), 'w'), indent=1, default=_json)



# ══════════════════════════════════════════════════════════════════════════════
# report: markdown tables for predictions.md
# ══════════════════════════════════════════════════════════════════════════════
def _f(x, nd=1):
    if x is None:
        return '-'
    if isinstance(x, bool):
        return 'yes' if x else 'no'
    if isinstance(x, (int, float)):
        return f'{x:.{nd}f}'
    return str(x)


def _rng(vals, nd=1):
    vals = [v for v in vals if v is not None]
    if not vals:
        return '-'
    lo, hi = min(vals), max(vals)
    return _f(lo, nd) if abs(hi - lo) < 10 ** -nd else f'{_f(lo, nd)}-{_f(hi, nd)}'


def cmd_report(args):
    rows = json.load(open(os.path.join(OUT_DIR, 'validation.json')))
    src = {r['trial']: r for r in json.load(open(os.path.join(OUT_DIR, 'validation_source_only.json')))} \
        if os.path.exists(os.path.join(OUT_DIR, 'validation_source_only.json')) else {}
    print('| trial | peak heading err deg rec / model (source-only) | peak dev from path m rec / model | '
          'NDT lost s rec / model | windows lost rec / model | departure s rec / model | MRM rec / model |')
    print('|---|---|---|---|---|---|---|')
    for r in rows:
        rec, mod = r['recorded'], r['model']
        so = src.get(r['trial'], {}).get('model', [{}])[0]
        k = r['trial'].split('__')
        name = f"{k[0].replace('imu_', '')}/{k[1][-3:]}/{k[2][:2]}"
        dep_m = [m['departure_s'] for m in mod]
        dep_txt = _rng(dep_m) if all(d is not None for d in dep_m) else (
            'no' if all(d is None for d in dep_m) else f"{sum(d is not None for d in dep_m)}/{len(dep_m)}: {_rng(dep_m)}")
        lost_m = [m['ndt_lost_s'] for m in mod]
        lost_txt = _rng(lost_m) if all(d is not None for d in lost_m) else (
            'kept' if all(d is None for d in lost_m) else f"{sum(d is not None for d in lost_m)}/{len(lost_m)}: {_rng(lost_m)}")
        wl = lambda w: ''.join('L' if x else '.' for x in w[:6])
        goal7 = k[1] == 'goal_007'
        mrm_m = 'yes' if goal7 and any(d is not None for d in dep_m) else 'no'
        rec_dep = _f(rec['departure_s']) + (' (graze)' if rec['graze'] else '') if rec['departure'] else 'no'
        print(f"| {name} | {_f(rec['peak_psi_deg'])} / {_rng([m['peak_psi_deg'] for m in mod])} ({_f(so.get('peak_psi_deg'))}) | "
              f"{_f(rec['peak_dev_m'], 2)} / {_rng([m['peak_dev_m'] for m in mod], 2)} | "
              f"{_f(rec['ndt_lost_s']) if rec['ndt_lost_s'] is not None else 'kept'} / {lost_txt} | "
              f"{wl(rec['windows_lost'])} / {wl(mod[0]['windows_lost'])} | {rec_dep} / {dep_txt} | "
              f"{_f(rec['monitors']['mrm']) if rec['monitors']['mrm'] is not None else 'no'} / {mrm_m} |")
    print()
    # monitors on the dev trials: recorded vs model (first seed)
    print('| trial | EKF WARN / ERROR rec | model | loc_error_monitor ERROR rec / model | NDT WARN rec / model | AEB rec | pose_instability rec / model |')
    print('|---|---|---|---|---|---|---|')
    for r in rows:
        rec, mod = r['recorded']['monitors'], r['model'][0]['monitors']
        k = r['trial'].split('__')
        name = f"{k[0].replace('imu_', '')}/{k[1][-3:]}/{k[2][:2]}"
        print(f"| {name} | {_f(rec['ekf_warn'])} / {_f(rec['ekf_error'])} | {_f(mod['ekf_warn'])} / {_f(mod['ekf_error'])} | "
              f"{_f(rec['lem_error'])} / {_f(mod['lem_error'])} | {_f(rec['ndt_warn'])} / {_f(mod['ndt_warn'])} | {_f(rec['aeb'])} | "
              f"{rec['pose_instability']} / {_f(mod['pose_instability_yaw'])} |")
    if os.path.exists(os.path.join(OUT_DIR, 'predictions.json')):
        pr = json.load(open(os.path.join(OUT_DIR, 'predictions.json')))
        print()
        print('| cell | goal | n | P(dep) | dep s | peak heading deg | peak dev m | min margin m | P(NDT keeps lock) | lock lost s | tiers I/M/C | P(MRM) | P(lane exit) | lights in window (nominal stopped/n) | monitors (P, median s) |')
        print('|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|')
        for c in pr['cells']:
            a = c['aggregate']
            if a is None:
                print(f"| {c['cell']} | {c['goal'][-3:]} | 0 | gate never fires | | | | | | | | | | | |")
                continue
            mons = ', '.join(f"{k} {v['p']:.2f}@{_f(v['median_s'])}" for k, v in a['monitors'].items() if v['p'] > 0)
            lights = ', '.join(f"s{float(k):.0f} {v['stopped']}/{v['n']}" for k, v in (a.get('lights') or {}).items()) or '-'
            t = a['tiers']
            print(f"| {c['cell']} | {c['goal'][-3:]} | {a['n']} | {a['p_departure']:.2f} | {_f(a['departure_s']['median'])} "
                  f"({_rng(a['departure_s']['range'] or [])}) | {_f(a['peak_psi_deg']['median'])} ({_rng(a['peak_psi_deg']['range'] or [])}) | "
                  f"{_f(a['peak_dev_m']['median'], 2)} | {_f(a['min_margin_m']['median'], 2)} | {a['p_ndt_keeps_lock']:.2f} | "
                  f"{_f(a['ndt_lost_s']['median'])} | {t['injected']}/{t['manifested']}/{t['consequential']} | {a['p_mrm']:.2f} | "
                  f"{a.get('p_lane_exit', 0):.2f} | {lights} | {mons} |")
        print()
        print('| v m/s | bias rad/s | psi at 2 s deg | steady psi deg | lock lost s |')
        print('|---|---|---|---|---|')
        for r in pr['regimes']:
            print(f"| {r['v']:.1f} | {r['b']} | {_f(r['psi_2s_deg'], 2)} | {_f(r['psi_ss_deg'], 2)} | {_f(r['lock_lost_s'])} |")


# MAIN
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['extract', 'validate', 'predict', 'all', 'report'])
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--seeds', type=int, default=3)
    ap.add_argument('--campaigns', default=None,
                    help='extract: these campaigns (comma-separated) instead of the dev IMU set; cached trials are skipped')
    ap.add_argument('--source-only', action='store_true', help='r_yaw_scale = 1 (no dev calibration)')
    args = ap.parse_args()
    if args.source_only:
        A['r_yaw_scale'] = 1.0
    if args.cmd == 'extract':
        cmd_extract(args)
    if args.cmd in ('validate', 'all'):
        cmd_validate(args)
    if args.cmd in ('predict', 'all'):
        cmd_predict(args)
    if args.cmd in ('report', 'all'):
        cmd_report(args)


if __name__ == '__main__':
    main()
