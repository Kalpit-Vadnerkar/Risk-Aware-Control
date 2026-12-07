#!/usr/bin/env python3
"""LiDAR screen report: three-tier labels + localization/monitor response per trial (2026-11-29).

Reuses predict_imu_sweep's extraction (cached .npz per trial, same topics) and
its scoring helpers, with the fault window taken from the LiDAR relay's own
log: on = lidar_fault_on, off = last lidar_fault_off (per-sensor schedules).
Adds what matters for a reference fault:

  ndt_err_*   NDT pose vs AWSIM truth (the reference itself lying): peak, and
              median over the last 20 s of the window ("late")
  est_err_*   EKF output vs truth (what the planner/controller acted on)
  nvtl_*      NDT match quality (silent fault = high NVTL with a wrong pose)
  ndt_lost_s  first gap > 1 s in published NDT poses
  relay p99   per-sensor processing time, from the trial's last lidar_stats

Tiers are scored against the nominal trials of the same goal over the SAME
route arc as the fault window (+10 s), not with the IMU-sweep absolute
thresholds (0.34 deg / 0.06 m). These windows cover ~500 m with turns and
stops, where nominal itself reaches ~0.63 deg EKF heading error, so the
absolute rule labels the no-fault control trial "manifested". Rule (post hoc,
set on the 2026-11-29 screen, not preregistered):
  consequential  departure (min drivable margin < 0 in the window) or lane exit
  manifested     path dev or lateral estimate error > nominal max + 0.10 m,
                 or EKF heading error > nominal max + 0.5 deg
  injected       otherwise
  uninformative  the whole fault ran with the car parked
`parked_onset` flags a fault that began with the car stopped. The screen's
time-based onset (150 m runway + onset_delay_s) lands at the s~224 light on
goal_007, so about 40 % of trials start parked at a red light.

Run only when no collection is running (bag reads):
  python3 experiments/scripts/lidar_screen_report.py [--jobs 4] [--campaigns 'lidar_*']
Writes experiments/analysis/lidar_screen/{screen.json,screen.md}.
"""
import argparse
import glob
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import predict_imu_sweep as P  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
DATA = os.path.join(REPO, 'experiments', 'data')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'lidar_screen')


def lidar_window(run_dir):
    on, offs, stats = None, [], None
    for line in open(os.path.join(run_dir, 'fault_log.jsonl')):
        e = json.loads(line)
        ev = e.get('event')
        if ev == 'lidar_fault_on':
            on = e['sim_time_sec']
        elif ev == 'lidar_fault_off':
            offs.append(e['sim_time_sec'])
        elif ev == 'lidar_stats':
            stats = e
    return on, (max(offs) if offs else None), stats


def _at(src, t):
    return src[np.searchsorted(src[:, 0], t).clip(0, len(src) - 1)]


def _arc_series(key, route, sdf):
    z = P.load_cache(key)
    t, psi, lat, tlat, mg = P.recorded_series(z, route, sdf)
    g = z['gt'][::6]
    n = min(len(t), len(g))
    s = np.array([route.s_of_xy(x, y) for x, y in g[:n, 1:3]])
    return t[:n], psi[:n], lat[:n], tlat[:n], mg[:n], s


_NOM = {}


def nominal_series(goal, route, sdf):
    if goal not in _NOM:
        keys = sorted(os.path.basename(p)[:-4]
                      for p in glob.glob(os.path.join(P.CACHE_DIR, f'nominal__{goal}__*.npz')))
        _NOM[goal] = [_arc_series(k, route, sdf) for k in keys]
    return _NOM[goal]


def nominal_baseline(goal, route, sdf, s0, s1):
    rows = []
    for t, psi, lat, tlat, mg, s in nominal_series(goal, route, sdf):
        m = (s >= s0) & (s <= s1) & (t > t[0] + 5)
        if m.any():
            rows.append((np.degrees(np.abs(psi[m])).max(), np.abs(lat[m]).max(),
                         np.abs(tlat[m]).max(), mg[m].min()))
    a = np.array(rows)
    return {'n': len(a), 'psi_max_deg': round(float(a[:, 0].max()), 2),
            'lat_err_max_m': round(float(a[:, 1].max()), 2),
            'dev_max_m': round(float(a[:, 2].max()), 2), 'margin_min_m': round(float(a[:, 3].min()), 2)}


def screen_tier(r):
    b = r['nominal_arc']
    if r['parked_whole_fault']:
        return 'uninformative'
    if r['full_min_margin_m'] < 0 or r.get('lane_exit'):
        return 'consequential'
    if (r['full_peak_dev_m'] > b['dev_max_m'] + 0.10 or r['full_peak_lat_err_m'] > b['lat_err_max_m'] + 0.10
            or r['full_peak_psi_deg'] > b['psi_max_deg'] + 0.5):
        return 'manifested'
    return 'injected'


def summarize(run_dir):
    P.extract_one(run_dir)
    key = f"{run_dir.split(os.sep)[-3]}__{run_dir.split(os.sep)[-2]}__{os.path.basename(run_dir)}"
    z = P.load_cache(key)
    camp, goal = key.split('__')[0], key.split('__')[1]
    meta = json.load(open(os.path.join(run_dir, 'metadata.json')))
    res = json.load(open(os.path.join(run_dir, 'result.json')))
    on, off, stats = lidar_window(run_dir)
    gt = z['gt']
    out = {'campaign': camp, 'goal': goal, 'trial': key, 'status': res['status'], 'valid': res['valid'],
           'mrm_count': res['mrm_trigger_count'], 'fault': meta.get('fault', {}), 'control': on is None}
    if on is None:                       # control trial: score a 90 s span starting 60 s in
        on, off = gt[0, 0] + 60.0, gt[0, 0] + 150.0
    t_end = min(gt[-1, 0] - 1, off + 10.0)
    route, sdf = P._route(goal), P._sdf()
    t, psi, lat_err, tlat, margin = P.recorded_series(z, route, sdf)
    s = P.summarize_series(t, psi, lat_err, tlat, margin, z['ndt'][:, 0], on, t_end)
    end = on + (s['departure_s'] if s['departure_s'] is not None else t_end - on)
    s['monitors'] = P.recorded_monitors(z, on, end)
    for name, src in (('ndt', z['ndt']), ('est', z['est'])):
        q = src[(src[:, 0] >= on) & (src[:, 0] <= t_end)]
        if not len(q):
            for f in ('yaw_deg', 'lat_m', 'pos_m', 'yaw_late_deg'):
                s[f'{name}_err_{f}'] = None
            continue
        g = _at(gt, q[:, 0])
        dyaw = np.degrees(P.wrap(q[:, 3] - g[:, 3]))
        dx, dy = q[:, 1] - g[:, 1], q[:, 2] - g[:, 2]
        lat = -np.sin(g[:, 3]) * dx + np.cos(g[:, 3]) * dy
        s[f'{name}_err_yaw_deg'] = round(float(dyaw[int(np.abs(dyaw).argmax())]), 2)
        s[f'{name}_err_lat_m'] = round(float(lat[int(np.abs(lat).argmax())]), 2)
        s[f'{name}_err_pos_m'] = round(float(np.hypot(dx, dy).max()), 2)
        late = q[:, 0] >= off - 20
        s[f'{name}_err_yaw_late_deg'] = round(float(np.median(dyaw[late])), 2) if late.any() else None
    nv = z['nvtl']
    w = nv[(nv[:, 0] >= on) & (nv[:, 0] <= t_end)]
    pre = nv[(nv[:, 0] >= on - 30) & (nv[:, 0] < on)]
    s['nvtl_n'] = int(len(w))
    s['nvtl_min'] = round(float(w[:, 1].min()), 2) if len(w) else None
    s['nvtl_pre_median'] = round(float(np.median(pre[:, 1])), 2) if len(pre) else None
    s['nvtl_below_2p3_frac'] = round(float((w[:, 1] < 2.3).mean()), 3) if len(w) else None
    s['stops'] = P.recorded_stops(gt, goal, on, t_end)
    s['window_s'] = round(float(off - on), 1)
    if stats:
        s['relay_p99_ms'] = {k: v.get('proc_ms_p99') for k, v in stats.items() if isinstance(v, dict)}
        s['relay_dropped'] = sum(v.get('dropped', 0) for v in stats.values() if isinstance(v, dict))
    # whole window (not cut at departure), and nominal over the same route arc
    ta, psi_a, lat_a, tlat_a, mg_a, s_a = _arc_series(key, route, sdf)
    wa = (ta >= on) & (ta <= t_end)
    s['full_peak_psi_deg'] = round(float(np.degrees(np.abs(psi_a[wa])).max()), 2)
    s['full_peak_lat_err_m'] = round(float(np.abs(lat_a[wa]).max()), 2)
    s['full_peak_dev_m'] = round(float(np.abs(tlat_a[wa]).max()), 2)
    s['full_min_margin_m'] = round(float(mg_a[wa].min()), 2)
    s['arc_m'] = [round(float(s_a[wa].min())), round(float(s_a[wa].max()))]
    s['nominal_arc'] = nominal_baseline(goal, route, sdf, *s['arc_m'])
    s['onset_speed_mps'] = round(float(_at(gt, on)[4]), 2)
    s['parked_onset'] = abs(s['onset_speed_mps']) < 0.3
    stop0 = [x for x in s['stops'] if x.get('t_s', 99) <= 0.5]
    s['parked_s'] = round(float(stop0[0]['dur_s']), 1) if stop0 else 0.0
    s['parked_whole_fault'] = bool(s['parked_onset'] and s['parked_s'] >= s['window_s'] - 1)
    out.update(s)
    out['tier_imu_rule'] = P.tier(s)
    out['tier'] = screen_tier(out)
    return out


def fmt(x, nd=2):
    if x is None:
        return '–'
    return f'{x:.{nd}f}' if isinstance(x, float) else str(x)


def table(rows):
    hdr = ('| cell | tier | onset | NDT yaw err pk / late (°) | NDT lat err (m) | EKF yaw err pk / late (°) | '
           'path dev (m) [nom] | min margin (m) [nom] | NVTL min / pre | NDT lost (s) | '
           'monitors (s after onset) | MRM |')
    lines = [hdr, '|' + '---|' * 12]
    for r in rows:
        mon = ', '.join(f'{k}={v}' for k, v in r['monitors'].items() if v not in (None, 'absent'))
        onset = f"parked {r['parked_s']} s" if r['parked_onset'] else 'moving'
        b = r['nominal_arc']
        lines.append(
            f"| {r['campaign'].replace('lidar_', '')} | {r['tier']} | {onset} | "
            f"{fmt(r['ndt_err_yaw_deg'])} / {fmt(r['ndt_err_yaw_late_deg'])} | {fmt(r['ndt_err_lat_m'])} | "
            f"{fmt(r['est_err_yaw_deg'])} / {fmt(r['est_err_yaw_late_deg'])} | "
            f"{fmt(r['full_peak_dev_m'])} [{fmt(b['dev_max_m'])}] | "
            f"{fmt(r['full_min_margin_m'])} [{fmt(b['margin_min_m'])}] | "
            f"{fmt(r['nvtl_min'])} / {fmt(r['nvtl_pre_median'])} | {fmt(r['ndt_lost_s'])} | {mon or '–'} | "
            f"{r['mrm_count']} |")
    return '\n'.join(lines) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=4)
    ap.add_argument('--campaigns', default='lidar_*')
    a = ap.parse_args()
    runs = sorted(r for r in glob.glob(os.path.join(DATA, a.campaigns, 'goal_0*', 't*'))
                  if os.path.exists(os.path.join(r, 'result.json')))
    P._sdf()
    with Pool(a.jobs) as pool:
        for p in pool.imap_unordered(P.extract_one, runs):
            print('cached', os.path.basename(p), flush=True)
    rows = [summarize(r) for r in runs]
    os.makedirs(OUT, exist_ok=True)
    json.dump(rows, open(os.path.join(OUT, 'screen.json'), 'w'), indent=1, default=P._json)
    md = table(rows)
    open(os.path.join(OUT, 'screen.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
