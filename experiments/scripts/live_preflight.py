#!/usr/bin/env python3
"""Preflight for live-supervisor sessions (2026-12-05). Run it before ./collect.sh live_*.

  python3 experiments/scripts/live_preflight.py            offline checks only (no ROS needed)
  python3 experiments/scripts/live_preflight.py --ros      + checks against the running AWSIM/Autoware
  python3 experiments/scripts/live_preflight.py --ros --expect active|shadow

Offline
  plant / planned paths   configs/twin_plant_v3.json, analysis/twin_fidelity_v3/planned_path_<goal>.npz
  twin                    numba MPC compiles; one 75 s rollout's wall time
  core                    supervisor_core imports; noise, floors and K floor load
  launch switches         the two Autoware launch files read RAC_IMU_INPUT_TOPIC / RAC_NDT_POSE_TOPIC
  campaigns               every live_* campaign loads; fault blocks equal their control arm's
With --ros (AWSIM + Autoware up; collect.sh not yet running)
  mode                    who subscribes to the supervised topics: gyro_odometer and ekf_localizer
                          (active launch) or nobody (normal launch); must match --expect
  services                the gate's external_emergency_stop and clear services exist
  inputs                  rates of the four streams the supervisor reads (the faulted IMU only appears
                          once collect.sh starts the fault injector: reported, not failed)
  clock                   sim time / wall time over 5 s (the rollout budget assumes ~1x)
  CPU                     load average and the wall time of --pool rollouts in parallel, with the
                          simulator running: the decision latency to expect
Exit status 1 if any check FAILs.
"""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
AW = os.path.join(os.path.dirname(REPO), 'autoware', 'src')
LAUNCH = {
    'RAC_IMU_INPUT_TOPIC': 'core/autoware_core/localization/autoware_gyro_odometer/launch/gyro_odometer.launch.xml',
    'RAC_NDT_POSE_TOPIC': 'launcher/autoware_launch/tier4_universe_launch/tier4_localization_launch/launch/'
                          'pose_twist_fusion_filter/pose_twist_fusion_filter.launch.xml',
}
RESULTS = []


def check(name, ok, detail='', warn=False):
    tag = 'PASS' if ok else ('WARN' if warn else 'FAIL')
    RESULTS.append((tag, name, detail))
    print(f'[{tag}] {name}: {detail}', flush=True)


def _rollout_job(i):
    import supervisor_core as SC
    import predict_imu_sweep as P
    key = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(P.CACHE_DIR, 'nominal__goal_007__*.npz')))[1]
    gt = P.load_cache(key)['gt']
    t = gt[len(gt) // 2, 0]
    w0 = time.time()
    SC.rollout(('goal_007', [{'kind': 'bias', 'b': 0.02, 'on': t, 'off': 1e12}], t, t + 60.0, gt))
    return time.time() - w0


def offline(a):
    import twin_v3 as TW
    ok = os.path.exists(TW.PLANT_FILE)
    pl = json.load(open(TW.PLANT_FILE)) if ok else {}
    check('identified plant', ok and 'steer_tau_s' in pl,
          f"A {pl.get('A', 0):+.4f}, B {pl.get('B', 0):+.5f}, s {pl.get('s_deg_per_mps2', 0):+.2f} deg/(m/s2), "
          f"steer {pl.get('steer_delay_s')} s + {pl.get('steer_tau_s')} s" if ok else 'missing: twin_fidelity_v3.py identify')
    for g in ('goal_007', 'goal_012'):
        f = os.path.join(TW.PLANNED_DIR, f'planned_path_{g}.npz')
        check(f'planned path {g}', os.path.exists(f), f if os.path.exists(f) else 'missing: twin_fidelity_v3.py planned')
    import supervisor_core as SC
    SC.init_worker(a.plant)
    TW.mpc_first_move(np.zeros(3), 0.0, np.full(50, 5.0), np.zeros(50))
    dt = _rollout_job(0)
    check('twin rollout (75 s simulated)', dt < 3.0, f'{dt:.2f} s wall, numba MPC {"on" if TW.FAST else "OFF"}',
          warn=dt < 6.0)
    try:
        SC.XS.sig(); SC.E.floors(); SC.X.floor_k()
        check('supervisor core', True, f'arms after {SC.ARM_S:.0f} s of driving, re-arms {SC.REARM_S:.0f} s after a monitor')
    except Exception as e:
        check('supervisor core', False, repr(e))
    for var, rel in LAUNCH.items():
        p = os.path.join(AW, rel)
        txt = open(p).read() if os.path.exists(p) else ''
        check(f'launch switch {var}', var in txt, rel if var in txt else f'not in {p}: re-apply (README, supervisor patch)')
    from config import load_campaigns
    c = load_campaigns()
    live = [k for k in c if k.startswith('live_')]
    bad = [k for k in live if k[5:] in c and c[k].fault != c[k[5:]].fault]
    check('live campaigns', live and not bad, f'{len(live)} campaigns' + (f'; fault differs from control: {bad}' if bad else ''))


def online(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import Imu
    from autoware_vehicle_msgs.msg import SteeringReport
    from rosgraph_msgs.msg import Clock
    rclpy.init()
    n = Node('live_preflight')
    time.sleep(2.0)
    subs = {}
    for t in ('/sensing/imu/imu_data_supervised', '/localization/pose_estimator/pose_with_covariance_supervised',
              '/sensing/imu/imu_data_faulted', '/localization/pose_estimator/pose_with_covariance'):
        subs[t] = [i.node_name for i in n.get_subscriptions_info_by_topic(t)]
    active = any('gyro_odometer' in x for x in subs['/sensing/imu/imu_data_supervised']) and \
        any('ekf' in x for x in subs['/localization/pose_estimator/pose_with_covariance_supervised'])
    normal = any('gyro_odometer' in x for x in subs['/sensing/imu/imu_data_faulted']) and \
        any('ekf' in x for x in subs['/localization/pose_estimator/pose_with_covariance'])
    mode = 'active' if active and not normal else 'normal' if normal and not active else 'MIXED'
    want = {'active': 'active', 'shadow': 'normal', None: mode}[a.expect]
    check('Autoware wiring', mode == want, f'{mode} launch (gyro_odometer / ekf_localizer subscriptions: '
                                            f'{json.dumps({k.split("/")[-1]: v for k, v in subs.items()})})')
    names = dict(n.get_service_names_and_types())
    for s in ('/control/vehicle_cmd_gate/external_emergency_stop',
              '/control/vehicle_cmd_gate/clear_external_emergency_stop'):
        check(f'service {s.split("/")[-1]}', s in names, 'available' if s in names else 'missing')
    cnt = {k: [] for k in ('est', 'ndt', 'steer', 'imu_f', 'clock')}
    n.create_subscription(Odometry, '/localization/kinematic_state', lambda m: cnt['est'].append(time.time()), qos_profile_sensor_data)
    n.create_subscription(PoseWithCovarianceStamped, '/localization/pose_estimator/pose_with_covariance',
                          lambda m: cnt['ndt'].append(time.time()), 10)
    n.create_subscription(SteeringReport, '/vehicle/status/steering_status', lambda m: cnt['steer'].append(time.time()),
                          qos_profile_sensor_data)
    n.create_subscription(Imu, '/sensing/imu/imu_data_faulted', lambda m: cnt['imu_f'].append(time.time()),
                          qos_profile_sensor_data)
    n.create_subscription(Clock, '/clock', lambda m: cnt['clock'].append((time.time(), m.clock.sec + m.clock.nanosec * 1e-9)),
                          qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < 5.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    hz = {k: len(v) / 5.0 for k, v in cnt.items() if k != 'clock'}
    # --lidar-relay launch: NDT reads the relay's *_faulted clouds, which exist only while collect.sh
    # runs the LiDAR relay, so NDT is silent between campaigns (2026-12-09)
    lidar_relay = bool(n.get_subscriptions_info_by_topic('/sensing/lidar/top/pointcloud_raw_ex_faulted')) and \
        not n.get_publishers_info_by_topic('/sensing/lidar/top/pointcloud_raw_ex_faulted')
    for k, lo in (('est', 30), ('ndt', 5), ('steer', 20)):
        if k == 'ndt' and hz[k] < lo and lidar_relay:
            check('input ndt', False, f'{hz[k]:.1f} Hz (normal with --lidar-relay before collect.sh starts '
                                      'the LiDAR relay)', warn=True)
            continue
        check(f'input {k}', hz[k] >= lo, f'{hz[k]:.1f} Hz')
    check('input imu_f (faulted IMU)', hz['imu_f'] >= 20, f"{hz['imu_f']:.1f} Hz" +
          ('' if hz['imu_f'] >= 20 else ' (normal before collect.sh starts the fault injector)'), warn=True)
    c = cnt['clock']
    if len(c) > 10:
        r = (c[-1][1] - c[0][1]) / max(c[-1][0] - c[0][0], 1e-3)
        check('sim clock', r > 0.8, f'{r:.2f}x real time', warn=r > 0.5)
    else:
        check('sim clock', False, 'no /clock')
    n.destroy_node()
    rclpy.shutdown()
    la = os.getloadavg()
    from concurrent.futures import ProcessPoolExecutor
    import multiprocessing as mp
    import supervisor_core as SC
    with ProcessPoolExecutor(a.pool, mp_context=mp.get_context('spawn'), initializer=SC.init_worker,
                             initargs=(a.plant,)) as ex:
        list(ex.map(_rollout_job, range(a.pool)))           # warm (JIT, caches)
        w0 = time.time()
        ts = list(ex.map(_rollout_job, range(a.pool)))
        wall = time.time() - w0
    check('CPU under load', wall < 6.0, f'load avg {la[0]:.1f}/{os.cpu_count()} cores; {a.pool} rollouts in parallel '
                                        f'{wall:.1f} s wall (each {np.median(ts):.1f} s): one decision stage of up to '
                                        f'{a.pool} hypotheses', warn=wall < 12.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ros', action='store_true')
    ap.add_argument('--expect', choices=('active', 'shadow'), default=None)
    ap.add_argument('--plant', default='identified_planned')
    ap.add_argument('--pool', type=int, default=6)
    a = ap.parse_args()
    offline(a)
    if a.ros:
        online(a)
    n_fail = sum(1 for r in RESULTS if r[0] == 'FAIL')
    print(f"\n{len(RESULTS)} checks: {sum(1 for r in RESULTS if r[0] == 'PASS')} pass, "
          f"{sum(1 for r in RESULTS if r[0] == 'WARN')} warn, {n_fail} fail")
    sys.exit(1 if n_fail else 0)


if __name__ == '__main__':
    main()
