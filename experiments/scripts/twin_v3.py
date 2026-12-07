#!/usr/bin/env python3
"""Twin v3 (2026-12-05): predict_imu_sweep.simulate with an identified vehicle plant.

predict_imu_sweep.py is part of the frozen framework_eval_v2 (configs/framework_eval_v2_freeze.json),
so it is not edited. This module is a copy of its closed loop (EKF, NDT lock, Autoware MPC, gate)
with two changes:

1. Plant. The frozen twin drives the car with the MPC's own kinematic bicycle and the MPC's own
   steering model (0.24 s delay + 0.27 s lag). AWSIM's steering follows the gate's command within
   0.03 s delay + 0.02 s lag (fitted on the recorded command vs steering report, 0.02 deg rms). AWSIM's ego runs on
   Vehicle Physics Pro (tyres, suspension), and fault-free drives show it (review notes section 2):
     yaw rate      r = v tan(delta) / L / (1 + A + B v^2)     A: steering scale, B: understeer
     sideslip      beta = s * v * r                           at base_link (rear axle), a_lat = v r
   A, B, s are identified on the 6 nominal drives only (configs/twin_plant_v3.json,
   twin_fidelity_v3.py identify) and tested on the 7 relay-nominal drives. A real car would be
   identified the same way, from its own driving logs; nothing is copied from AWSIM's code.
   The controller is unchanged: Autoware's MPC still plans with the kinematic bicycle.

3. Control reference. The frozen twin's MPC tracks the nominal drive's driven path, which runs
   ~0.1 m wide of the planned path in curves (up to 0.5 m): the real car's understeer is already in
   it. With an understeering plant that counts it twice, so CTRL = 'planned' makes the MPC track
   Autoware's recorded planned trajectory instead (scoring still uses the driven path).

2. Gyro substitution. A window {'kind': 'subst', 'on', 'off'} replaces the gyro by the slip-aware
   kinematic yaw rate (steering and speed reports), the signal the live response relay publishes
   while the gyro is held out or corrected by substitution. With the kinematic plant the substitute
   is exact, as the frozen twin assumed; with the identified plant its error is modelled.

plant=None and PLANT=None give KINEMATIC: identical output to predict_imu_sweep.simulate
(checked by `twin_fidelity_v3.py selftest`).
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import predict_imu_sweep as PS  # noqa: E402

P, A, wrap = PS.P, PS.A, PS.wrap
EKF, lock_prob, pid_thresholds = PS.EKF, PS.lock_prob, PS.pid_thresholds
mpc_first_move, _bicycle_mats = PS.mpc_first_move, PS._bicycle_mats

# ── fast MPC (numba): same arithmetic as predict_imu_sweep.mpc_first_move / _bicycle_mats ──
FAST = True
try:
    from numba import njit
except ImportError:            # pragma: no cover
    FAST = False
    njit = None

if FAST:
    @njit(cache=True)
    def _bic_nb(v, k, dt, L, tau, steer_max):
        v = v if abs(v) > 1e-4 else 1e-4
        dr = math.atan(L * k)
        dr = max(-steer_max, min(steer_max, dr))
        c2 = 1 / math.cos(dr) ** 2
        a = np.zeros((3, 3))
        a[0, 1] = v
        a[1, 2] = v / L * c2
        a[2, 2] = -1 / tau
        b = np.array([0.0, 0.0, 1 / tau])
        w = np.array([0.0, -v * k + v / L * (math.tan(dr) - dr * c2), 0.0])
        M = np.linalg.inv(np.eye(3) - dt * 0.5 * a)
        return M @ (np.eye(3) + dt * 0.5 * a), (M @ b) * dt, (M @ w) * dt

    @njit(cache=True)
    def _mpc_nb(x0, u_prev, vs, ks, L, tau, steer_max, N, dt, w_lat, w_term_lat, w_head, w_term_head,
                w_head_v2, w_steer, w_steer_v2, w_jerk, zero_ff):
        n = 5
        Vm = np.zeros((n, n))
        K0 = np.zeros(n)
        for i in range(N - 1, -1, -1):
            v, k = vs[i], ks[i]
            Ad, Bd, Wd = _bic_nb(v, k, dt, L, tau, steer_max)
            Fm = np.zeros((n, n))
            Fm[:3, :3] = Ad
            Fm[:3, 4] = Wd
            Fm[4, 4] = 1.0
            G = np.zeros(n)
            G[:3] = Bd
            G[3] = 1.0
            Qz = np.zeros((n, n))
            last = i == N - 1
            Qz[0, 0] = w_term_lat if last else w_lat
            Qz[1, 1] = (w_term_head if last else w_head) + v * v * w_head_v2
            R = w_steer + v * v * w_steer_v2
            uref = math.atan(L * k)
            if abs(uref) < zero_ff:
                uref = 0.0
            j = (vs[i - 1] ** 2 * w_jerk / dt ** 2) if i > 0 else 0.0
            Vt = Qz + Vm
            GV = G @ Vt
            Hu = GV @ G + R + j
            h = GV @ Fm
            h[4] -= R * uref
            h[3] -= j
            K = h / Hu
            Vm = np.ascontiguousarray(Fm.T) @ Vt @ Fm - Hu * np.outer(K, K)
            Vm[4, 4] += R * uref ** 2
            Vm[3, 3] += j
            Vm = 0.5 * (Vm + Vm.T)
            K0 = K
        z = np.array([x0[0], x0[1], x0[2], u_prev, 1.0])
        return -(K0 @ z)

    def _bicycle_mats_fast(v, k, dt):
        return _bic_nb(float(v), float(k), float(dt), P['L'], P['steer_tau'], P['steer_max'])

    def mpc_first_move_fast(x0, u_prev, vs, ks):
        return float(_mpc_nb(np.asarray(x0, dtype=np.float64), float(u_prev), np.asarray(vs, dtype=np.float64),
                             np.asarray(ks, dtype=np.float64), P['L'], P['steer_tau'], P['steer_max'],
                             P['mpc_N'], P['mpc_dt'], P['w_lat'], P['w_term_lat'], P['w_head'], P['w_term_head'],
                             P['w_head_v2'], P['w_steer'], P['w_steer_v2'], P['w_jerk'],
                             math.radians(P['zero_ff_deg'])))

    mpc_first_move, _bicycle_mats = mpc_first_move_fast, _bicycle_mats_fast


def set_fast(on):
    """FAST (default): the numba MPC, ~float-level differences from the frozen Python one."""
    global mpc_first_move, _bicycle_mats
    if on and FAST:
        mpc_first_move, _bicycle_mats = mpc_first_move_fast, _bicycle_mats_fast
    else:
        mpc_first_move, _bicycle_mats = PS.mpc_first_move, PS._bicycle_mats


PLANT_FILE = os.path.join(PS.REPO_DIR, 'experiments', 'configs', 'twin_plant_v3.json')
KINEMATIC = dict(A=0.0, B=0.0, s=0.0, A_sub=0.0, B_sub=0.0, delay=None, tau=None)   # None: A['plant_*']
PLANT = None        # module default; set by use_plant()
CTRL = 'driven'     # what the MPC tracks: 'driven' (the frozen twin: the nominal drive's truth path,
                    # which already contains the real car's understeer) or 'planned' (Autoware's
                    # planned trajectory from the same drive's bag, twin_fidelity_v3.py planned)
PLANNED_DIR = os.path.join(PS.REPO_DIR, 'experiments', 'analysis', 'twin_fidelity_v3')
_CTRL_ROUTES = {}


def ctrl_route_for(route):
    if CTRL == 'driven':
        return route
    goal = next((g for g, r in PS._ROUTES.items() if r is route), None)
    if goal is None:
        return route
    if goal not in _CTRL_ROUTES:
        z = np.load(os.path.join(PLANNED_DIR, f'planned_path_{goal}.npz'))
        _CTRL_ROUTES[goal] = PS.Route(np.c_[np.zeros(len(z['x'])), z['x'], z['y']])
    return _CTRL_ROUTES[goal]


def identified():
    """The identified plant; its substitute uses the same A, B (the live relay's correction)."""
    d = json.load(open(PLANT_FILE))
    return dict(A=d['A'], B=d['B'], s=d['s_rad_per_mps2'], A_sub=d['A'], B_sub=d['B'],
                delay=d['steer_delay_s'], tau=d['steer_tau_s'])


def use_plant(name):
    """Install this simulate in place of predict_imu_sweep.simulate (in this process only), with
    plant 'kinematic' or 'identified', optionally suffixed '_planned' (the MPC tracks the planned
    path; consequences are still scored against the driven reference path). Everything that calls P.simulate (framework_offline_eval
    .sim_outcome, framework_eval_v2/v3) then runs on it."""
    global PLANT, CTRL
    CTRL = 'planned' if name.endswith('_planned') else 'driven'
    PLANT = KINEMATIC if name.startswith('kinematic') else identified()
    PS.simulate = simulate
    return PLANT


def simulate(route, sdf, prof, t0, t1, windows, seed=0, a=None, stop_after_dep=2.0, plant=None):
    """prof: recorded truth (t, x, y, yaw, v, wz, ...) giving the exogenous speed v(t) and
    the initial pose at t0 (warm-up should start >= 10 s before the first onset)."""
    a = dict(A, **(a or {}))
    pl = dict(KINEMATIC, **(plant or PLANT or {}))
    subst = [w for w in windows if w.get('kind') == 'subst']
    if pl.get('delay') is not None:
        a['plant_delay'], a['plant_tau'] = pl['delay'], pl['tau']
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
    ctrl = ctrl_route_for(route)              # the path the MPC tracks
    ehint = int(ctrl.s_of_xy(x, y) / ctrl.ds)
    log = []
    t = t0
    next_imu = next_tw = next_ekf = next_ndt = next_mpc = t0
    next_log = t0
    next_pid = t0 + P['pid_period']
    dep_t = None
    mpc_fail = False
    ndt_pub = 0
    ndt_pending = []
    # the exogenous speed at every plant step, interpolated once (bit-identical to the per-step
    # np.interp: same times, accumulated the same way, same routine)
    ts_ = []
    tt_ = t0
    while tt_ < t1:
        ts_.append(tt_)
        tt_ += dt
    v_all = np.interp(np.array(ts_), tp, vp).tolist()
    k_ = 0
    while t < t1:
        v = v_all[k_]
        k_ += 1
        # plant
        if nbuf:
            delta_cmd = buf.pop(0); buf.append(cmd)
        else:
            delta_cmd = cmd
        delta += (delta_cmd - delta) * dt / max(a['plant_tau'], dt)
        delta = max(-P['steer_max'], min(P['steer_max'], delta))
        w_kin = v * math.tan(delta) / P['L']
        w_true = w_kin / (1.0 + pl['A'] + pl['B'] * v * v)          # understeer (identified)
        beta = pl['s'] * v * w_true                                  # rear-axle sideslip (identified)
        x += v * math.cos(th + beta) * dt
        y += v * math.sin(th + beta) * dt
        th += w_true * dt
        # IMU 30 Hz -> fault injector
        if t >= next_imu:
            if subst and any(w['on'] <= t < w['off'] for w in subst):
                # gyro held out: the substitute is the slip-aware kinematic yaw rate from the
                # steering and speed reports (what the live response relay publishes)
                g = w_kin / (1.0 + pl['A_sub'] + pl['B_sub'] * v * v) + rng.normal(0, a['gyro_sd'])
            else:
                g = w_true + rng.normal(0, a['gyro_sd'])
            imu_acc.append(PS.faulted_gyro(g, t, windows, stuck_state))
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
        if t >= next_ndt and PS.ndt_lost(t, windows):
            ndt_pub = 0                            # LiDAR reference lost: no NDT output
            next_ndt += 1 / P['ndt_rate']
        if t >= next_ndt:
            # NDT converges to the true pose, or to the offset pose under a LiDAR pose fault
            oy, ol = PS.ndt_offset(t, windows) if has_ndt_fault else (0.0, 0.0)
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
            ehint, es, elat, eyref = ctrl.nearest(ex, ey, ehint)
            eyaw_err = wrap(eyaw - eyref)
            mpc_fail = abs(elat) > P['nearest_dist'] or abs(eyaw_err) > P['nearest_yaw']
            if v < 0.01:
                pass                               # isStoppedState: hold the previous command
            elif not mpc_fail:
                # delay compensation (updateStateForDelayCompensation)
                xs = np.array([elat, eyaw_err, delta])
                sc = es
                for u in in_buf:
                    kk, _ = ctrl.at(sc)
                    Ad, Bd, Wd = _bicycle_mats(ev, kk, P['ctrl_period'])
                    xs = Ad @ xs + Bd * u + Wd
                    sc += ev * P['ctrl_period']
                tt = t + P['input_delay'] + np.arange(P['mpc_N']) * P['mpc_dt']
                vs = np.maximum(np.interp(tt, tp, vp), 0.05)
                ss = sc + np.r_[0, np.cumsum(vs[:-1] * P['mpc_dt'])]
                ks, _ = ctrl.at(ss)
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
            _, _, elat_, eyref_ = ctrl.nearest(ekf.X[0], ekf.X[1], ehint)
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
