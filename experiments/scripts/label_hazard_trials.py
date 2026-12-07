#!/usr/bin/env python3
"""Consequence labels for step-2 hazard trials, from their bags (2026-12-07).

Reads per trial (topic-filtered, nominal-bags rules): the ego's ground truth, the actor's
ground truth (/rac/hazard/ground_truth, hazard_director.py), AEB (/diagnostics
'autonomous_emergency_braking: aeb_emergency_stop' at ERROR) and MRM (mrm_state not NORMAL),
and scores them with experiments/lib/hazard_metrics.py. Writes `hazard_label.json` into each
trial directory and a table to experiments/analysis/step2/labels/<campaign>.md.

  python3 experiments/scripts/label_hazard_trials.py --campaign s2_h3_stalled_c00

--proxy-nominal: validation without step-2 data. Every vehicle the tracker followed for >= 3 s
in the nominal drives of the given goals is scored as if it were the actor (its tracked pose
and size stand in for the commanded ground truth). Fault-free driving with real traffic must
give no collision, and gaps / TTCs in the range of normal car following.

  python3 experiments/scripts/label_hazard_trials.py --proxy-nominal goal_007,goal_012
"""
import argparse
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [SCRIPT_DIR, os.path.join(REPO, 'experiments', 'lib')]
import hazard_metrics as HM  # noqa: E402

OUT = os.path.join(REPO, 'experiments', 'analysis', 'step2', 'labels')
EGO = '/awsim/ground_truth/localization/kinematic_state'
ACTOR = '/rac/hazard/ground_truth'
DIAG = '/diagnostics'
MRM = '/system/fail_safe/mrm_state'
TRACKS = '/perception/object_recognition/tracking/objects'
AEB_NAME = 'autonomous_emergency_braking: aeb_emergency_stop'


def _t(st):
    return st.sec + st.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_trial(bag, with_tracks=False):
    import bag_access as BA
    ego, actor, aeb, mrm = [], [], [], []
    shape = None
    tracks = defaultdict(list)
    topics = [EGO, ACTOR, DIAG, MRM] + ([TRACKS] if with_tracks else [])
    for topic, m, _ in BA.iter_messages(bag, topics=topics):
        if topic == EGO:
            p = m.pose.pose
            ego.append((_t(m.header.stamp), p.position.x, p.position.y, _yaw(p.orientation), m.twist.twist.linear.x))
        elif topic == ACTOR:
            for o in m.objects[:1]:
                k = o.kinematics
                yaw = _yaw(k.pose_with_covariance.pose.orientation)
                vl, vt = k.twist_with_covariance.twist.linear.x, k.twist_with_covariance.twist.linear.y
                actor.append((_t(m.header.stamp), k.pose_with_covariance.pose.position.x,
                              k.pose_with_covariance.pose.position.y, yaw,
                              vl * math.cos(yaw) - vt * math.sin(yaw), vl * math.sin(yaw) + vt * math.cos(yaw)))
                shape = (o.shape.dimensions.x, o.shape.dimensions.y)
        elif topic == DIAG:
            for s in m.status:
                lvl = s.level if isinstance(s.level, int) else ord(s.level)
                if s.name == AEB_NAME and lvl >= 2:
                    aeb.append(_t(m.header.stamp))
        elif topic == MRM:
            if m.state not in (0, 1):
                mrm.append(_t(m.stamp))
        elif topic == TRACKS:
            t = _t(m.header.stamp)
            for o in m.objects:
                if not o.classification or o.classification[0].label not in (1, 2, 3, 4):
                    continue
                k = o.kinematics
                yaw = _yaw(k.pose_with_covariance.pose.orientation)
                vl, vt = k.twist_with_covariance.twist.linear.x, k.twist_with_covariance.twist.linear.y
                tracks[bytes(o.object_id.uuid)].append(
                    (t, k.pose_with_covariance.pose.position.x, k.pose_with_covariance.pose.position.y, yaw,
                     vl * math.cos(yaw) - vt * math.sin(yaw), vl * math.sin(yaw) + vt * math.cos(yaw),
                     o.shape.dimensions.x, o.shape.dimensions.y))
    return np.array(ego), np.array(actor), shape, aeb, mrm, tracks


def label_campaign(name):
    import trials as TR
    rows = []
    for td in TR.trial_dirs(name):
        bag = os.path.join(td, 'rosbag')
        if not os.path.exists(os.path.join(bag, 'metadata.yaml')):
            continue
        ego, actor, shape, aeb, mrm, _ = read_trial(bag)
        lab = HM.label_trial(ego, actor, shape or (4.5, 1.8), aeb_times=aeb, mrm_times=mrm)
        lab['trial'] = os.path.relpath(td, REPO)
        json.dump(lab, open(os.path.join(td, 'hazard_label.json'), 'w'), indent=1)
        rows.append(lab)
    os.makedirs(OUT, exist_ok=True)
    lines = [f'# {name}: hazard consequence labels', '',
             '| trial | tier | collision | min gap m | min TTC s | peak decel | hard brake s | blocked s | AEB | MRM | passed |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(f"| {r['trial']} | {r['tier']} | {r['collision']} | {r['min_gap_m']} | {r['min_ttc_s']} | "
                     f"{r['peak_decel_mps2']:.1f} | {r['hard_brake_s']:.1f} | {r['blocked_s']:.1f} | {r['aeb']} | "
                     f"{r['mrm']} | {r['passed']} |")
    open(os.path.join(OUT, f'{name}.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


def proxy_nominal(goals, n_trials):
    import trials as TR
    res = []
    for g in goals:
        base = os.path.join(REPO, 'experiments', 'data', 'nominal', g)
        tds = sorted(d for d in os.listdir(base) if d.startswith('t'))[:n_trials]
        for d in tds:
            bag = os.path.join(base, d, 'rosbag')
            ego, _, _, aeb, mrm, tracks = read_trial(bag, with_tracks=True)
            mv = np.r_[True, np.hypot(np.diff(ego[:, 1]), np.diff(ego[:, 2])) > 0.0]
            ego = ego[mv]
            n_used = 0
            for uid, rows in tracks.items():
                a = np.array(rows)
                if a[-1, 0] - a[0, 0] < 3.0:
                    continue
                # only objects that came within 15 m of the ego (the rest cannot matter)
                ei = np.searchsorted(ego[:, 0], a[:, 0]).clip(0, len(ego) - 1)
                if np.min(np.hypot(a[:, 1] - ego[ei, 1], a[:, 2] - ego[ei, 2])) > 15.0:
                    continue
                shape = (float(np.median(a[:, 6])), float(np.median(a[:, 7])))
                # MRM left out: goal_011-026 t2 come from MRM-flapping launches (CLAUDE.md)
                lab = HM.label_trial(ego, a[:, :6], shape, aeb_times=aeb)
                if lab.get('min_gap_m') is None:
                    continue
                lab.update({'goal': g, 'trial': d[:2], 'len_s': float(a[-1, 0] - a[0, 0]), 'shape': shape})
                res.append(lab)
                n_used += 1
            print(f'{g} {d[:2]}: {len(tracks)} vehicle tracks, {n_used} scored; AEB {len(aeb)}, MRM {len(mrm)}')
    os.makedirs(OUT, exist_ok=True)
    tiers = defaultdict(int)
    for r in res:
        tiers[r['tier']] += 1
    gaps = np.array([r['min_gap_m'] for r in res])
    ttcs = np.array([r['min_ttc_s'] for r in res if r['min_ttc_s'] is not None])
    lines = ['# Hazard labeller on nominal traffic (proxy actors)', '',
             'Each vehicle the tracker followed >= 3 s and that came within 15 m of the ego, scored as if it '
             'were the scripted actor (tracked pose + size). Fault-free drives: no collision is expected; '
             '"manifested" here is ordinary car following (stopped behind a car at a light counts as blocked).', '',
             f'- proxy actors: {len(res)}; tiers: {dict(tiers)}',
             f'- collisions: {sum(r["collision"] for r in res)}',
             f'- min gap: min {gaps.min():.2f} m, p5 {np.percentile(gaps, 5):.2f}, median {np.median(gaps):.2f}' if len(gaps) else '',
             f'- min TTC (closing, in corridor): n {len(ttcs)}, min {ttcs.min():.2f} s, p5 {np.percentile(ttcs, 5):.2f}, '
             f'median {np.median(ttcs):.2f}' if len(ttcs) else '- min TTC: none',
             f'- blocked > {HM.BLOCKED_MANIFEST_S:.0f} s: {sum(r["blocked_s"] > HM.BLOCKED_MANIFEST_S for r in res)}', '',
             f'- min front gap (ahead in corridor): '
             + (lambda fg: f'n {len(fg)}, min {min(fg):.2f} m' if fg else 'none')([r['min_front_gap_m'] for r in res if r['min_front_gap_m'] is not None]),
             f'- peak ego decel while a proxy was near: max {max(r["peak_decel_mps2"] for r in res):.1f} m/s^2', '',
             '| goal | trial | track s | shape | tier | min gap m | min front gap m | min TTC s | blocked s | peak decel |',
             '|---|---|---|---|---|---|---|---|---|---|']
    for r in sorted(res, key=lambda r: r['min_gap_m'])[:25]:
        lines.append(f"| {r['goal']} | {r['trial']} | {r['len_s']:.0f} | {r['shape'][0]:.1f}x{r['shape'][1]:.1f} | "
                     f"{r['tier']} | {r['min_gap_m']:.2f} | {r['min_front_gap_m']} | {r['min_ttc_s'] if r['min_ttc_s'] is None else round(r['min_ttc_s'], 2)} | "
                     f"{r['blocked_s']:.1f} | {r['peak_decel_mps2']:.1f} |")
    out = os.path.join(OUT, 'proxy_nominal.md')
    open(out, 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines[:14]))
    print(f'wrote {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaign')
    ap.add_argument('--proxy-nominal', default=None)
    ap.add_argument('--trials', type=int, default=3)
    a = ap.parse_args()
    if a.proxy_nominal:
        proxy_nominal(a.proxy_nominal.split(','), a.trials)
    elif a.campaign:
        label_campaign(a.campaign)
    else:
        ap.error('--campaign or --proxy-nominal')


if __name__ == '__main__':
    main()
