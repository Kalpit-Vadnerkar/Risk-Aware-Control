#!/usr/bin/env python3
"""
Comprehensive experiment analysis script for RISE validation.

Reads all experiment data (result.json + metrics.json + metadata.json) from
one or more campaign directories and produces:
  1. Per-trial summary: reliability, MRM rates, safety clearances
  3. Sanity checks: vehicle never moved, implausible velocity, MRM-flapping
     Autoware launch (pre_drive_mrm_triggers > 1)
  4. Cross-campaign comparison

Usage:
  # Analyse a single campaign
  python3 analyse_experiments.py --campaign nominal

  # Analyse and compare baseline vs scenario
  python3 analyse_experiments.py --campaign nominal --campaign imu_scale

  # Save output to a file
  python3 analyse_experiments.py --campaign imu_scale --out report.txt

  # Full auto: analyse all campaigns in the data directory
  python3 analyse_experiments.py --all
"""

import argparse
import json
import math
import os
import sys
from typing import Dict, List, Optional

# --------------------------------------------------------------------------- #
# Paths
# --------------------------------------------------------------------------- #
SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
LIB_DIR     = os.path.join(SCRIPT_DIR, '..', 'lib')
DATA_DIR    = os.path.join(SCRIPT_DIR, '..', 'data')
sys.path.insert(0, LIB_DIR)


# --------------------------------------------------------------------------- #
# Data loading
# --------------------------------------------------------------------------- #

def load_experiment(exp_dir: str) -> Optional[dict]:
    """Load result + metrics + metadata for one experiment directory."""
    rf  = os.path.join(exp_dir, 'result.json')
    mf  = os.path.join(exp_dir, 'metrics.json')
    mdf = os.path.join(exp_dir, 'metadata.json')
    if not all(os.path.exists(f) for f in [rf, mf, mdf]):
        return None
    r   = json.load(open(rf))
    m   = json.load(open(mf))
    md  = json.load(open(mdf))
    return {'result': r, 'metrics': m, 'metadata': md, 'dir': exp_dir}


def load_campaign(campaign_name: str) -> List[dict]:
    """data/<campaign>/<goal_id>/<trial_dirname>/ — nested by goal (not the old
    flat data/<campaign>/<goal_id>_<campaign>_t<N>_<timestamp>/). `_meta/` (batch
    summaries, fault logs) is skipped since it's not a goal directory."""
    campaign_dir = os.path.join(DATA_DIR, campaign_name)
    if not os.path.isdir(campaign_dir):
        print(f'[WARN] Campaign directory not found: {campaign_dir}')
        return []
    exps = []
    for goal_id in sorted(os.listdir(campaign_dir)):
        if not goal_id.startswith('goal_'):
            continue
        goal_dir = os.path.join(campaign_dir, goal_id)
        if not os.path.isdir(goal_dir):
            continue
        for trial_dirname in sorted(os.listdir(goal_dir)):
            e = load_experiment(os.path.join(goal_dir, trial_dirname))
            if e:
                e['name'] = f'{goal_id}_{trial_dirname}'  # reconstructs the old
                # "goal_XXX_tN_timestamp"-style label so _goal_id()/trial parsing
                # below keep working unchanged.
                e['campaign'] = campaign_name
                exps.append(e)
    return exps


# --------------------------------------------------------------------------- #
# Helpers
# --------------------------------------------------------------------------- #

def _dist(x1, y1, x2, y2):
    return math.sqrt((x2-x1)**2 + (y2-y1)**2)


def _safe(d, *keys, default=None):
    """Safe nested dict get."""
    for k in keys:
        if not isinstance(d, dict):
            return default
        d = d.get(k, None)
        if d is None:
            return default
    return d


def _fmt(v, fmt='.2f', na='—'):
    if v is None or (isinstance(v, float) and (math.isinf(v) or math.isnan(v))):
        return na
    return format(v, fmt)


def _goal_id(name: str) -> str:
    parts = name.split('_')
    return f'{parts[0]}_{parts[1]}'


# --------------------------------------------------------------------------- #
# Section 1 – Per-trial summary
# --------------------------------------------------------------------------- #

def analyse_baseline(exps: List[dict], out: List[str]):
    out.append('\n' + '='*90)
    out.append('SECTION 1 — Per-Trial Summary')
    out.append('='*90)

    success_count = 0
    goals_data = []

    for e in exps:
        r   = e['result']
        m   = e['metrics']
        md  = e['metadata']
        goal = _goal_id(e['name'])

        status     = r.get('status', '?')
        success    = status == 'goal_reached'
        if success: success_count += 1

        dt         = _safe(m, 'reliability', 'driving_time', default=0)
        dist_km    = _safe(m, 'reliability', 'distance_km', default=0)
        mean_vel   = _safe(m, 'reliability', 'mean_velocity', default=0)
        mrm_cnt    = _safe(m, 'fail_operational', 'mrm_trigger_count', default=0)
        mrm_rate   = _safe(m, 'fail_operational', 'mrm_rate', default=0)
        mrm_dur    = _safe(m, 'fail_operational', 'avg_mrm_duration', default=0)
        min_obj    = _safe(m, 'safety', 'min_object_distance', default=float('inf'))
        clr_p5     = _safe(m, 'safety', 'clearance_p5', default=float('inf'))
        est_dist   = md.get('goal', {}).get('estimated_distance', None) if 'goal' not in md else None
        # try alternative path
        if est_dist is None:
            est_dist = _safe(md, 'goal', 'estimated_distance')

        goals_data.append({
            'goal': goal, 'status': status, 'success': success,
            'dt': dt, 'dist_km': dist_km, 'mean_vel': mean_vel,
            'mrm_cnt': mrm_cnt, 'mrm_rate': mrm_rate, 'mrm_dur': mrm_dur,
            'min_obj': min_obj, 'clr_p5': clr_p5, 'est_dist': est_dist,
        })

    total = len(goals_data)
    out.append(f'\nTotal goals: {total}  |  Successful: {success_count}/{total}  '
               f'({100*success_count/total:.0f}%)')

    hdr = (f"{'Goal':<12} {'Status':<22} {'Dist(km)':>9} {'Vel(m/s)':>9} "
           f"{'Time(s)':>8} {'MRM#':>5} {'MRM/km':>7} {'AvgMRM(ms)':>11} "
           f"{'MinObj(m)':>10} {'Clr_P5(m)':>10}")
    out.append('\n' + hdr)
    out.append('-'*105)

    for g in goals_data:
        vel_str  = _fmt(g['mean_vel'])
        mrm_r    = _fmt(g['mrm_rate'], '.0f')
        mrm_d    = _fmt(g['mrm_dur']*1000 if g['mrm_dur'] else None, '.0f')
        min_o    = _fmt(g['min_obj'] if g['min_obj'] < 1e6 else None)
        clr      = _fmt(g['clr_p5'] if g['clr_p5'] < 1e6 else None)
        flag     = ' ← FAIL' if not g['success'] else ''
        out.append(
            f"{g['goal']:<12} {g['status']:<22} {g['dist_km']:>9.3f} {vel_str:>9} "
            f"{g['dt']:>8.0f} {g['mrm_cnt']:>5} {mrm_r:>7} {mrm_d:>11} "
            f"{min_o:>10} {clr:>10}{flag}"
        )

    # Aggregate stats over successful runs
    ok = [g for g in goals_data if g['success']]
    if ok:
        out.append('\nAggregate (successful runs only):')
        out.append(f"  Mean velocity:      {sum(g['mean_vel'] for g in ok)/len(ok):.2f} m/s")
        out.append(f"  Mean MRM/km:        {sum(g['mrm_rate'] for g in ok)/len(ok):.1f}")
        mrm_durs = [g['mrm_dur']*1000 for g in ok if g['mrm_dur']]
        if mrm_durs:
            out.append(f"  Mean MRM duration:  {sum(mrm_durs)/len(mrm_durs):.0f} ms (avg transient)")
        min_objs = [g['min_obj'] for g in ok if g['min_obj'] < 1e6]
        if min_objs:
            out.append(f"  Min object dist:    {min(min_objs):.2f} m (worst case, incl. NPC traffic)")

    # Flag problematic goals
    fails = [g for g in goals_data if not g['success']]
    if fails:
        out.append('\nFailed goals:')
        for g in fails:
            out.append(f"  {g['goal']}: {g['status']}")

    out.append('')


def sanity_checks(all_exps: List[dict], out: List[str]):
    out.append('\n' + '='*90)
    out.append('SECTION 3 — SANITY CHECKS')
    out.append('='*90)

    issues = []

    for e in all_exps:
        name   = e['name']
        r      = e['result']
        m      = e['metrics']
        goal   = _goal_id(name)

        dist_km  = _safe(m, 'reliability', 'distance_km', default=0)
        mean_vel = _safe(m, 'reliability', 'mean_velocity', default=0)
        dt       = _safe(m, 'reliability', 'driving_time', default=0)
        mrm_cnt  = _safe(m, 'fail_operational', 'mrm_trigger_count', default=0)
        status   = r.get('status', '?')

        # Check 1: stationary vehicle masquerading as distance (localization drift)
        # Signature: dist_km < 0.05 but driving_time > 100s  → real movement = 0
        if dist_km * 1000 < 50 and dt > 100:
            issues.append(f'  DRIFT: {goal} ({name[-15:]}) — '
                          f'dist={dist_km*1000:.0f}m in {dt:.0f}s (={mean_vel:.2f}m/s) → '
                          f'localization drift only, vehicle never moved')

        # Check 2: implausible velocity for a "successful" run
        if status == 'goal_reached' and mean_vel < 0.5:
            issues.append(f'  VEL:   {goal} — goal_reached but mean_vel={mean_vel:.2f}m/s (suspicious)')

        # Check 3: MRM-flapping Autoware launch (README §5): MRM counts unusable
        if (r.get('pre_drive_mrm_triggers') or 0) > 1:
            issues.append(f'  FLAP:  {goal} ({name[-15:]}) — {r["pre_drive_mrm_triggers"]} MRM '
                          f'triggers before driving: flapping launch, MRM count {mrm_cnt} unusable')

    if issues:
        out.append('\nIssues found:')
        for iss in issues:
            out.append(iss)
    else:
        out.append('\nNo issues found. All sanity checks passed.')

    out.append('')


# --------------------------------------------------------------------------- #
# Section 4 – Cross-campaign comparison
# --------------------------------------------------------------------------- #

def compare_campaigns(campaigns: Dict[str, List[dict]], out: List[str]):
    if len(campaigns) < 2:
        return

    out.append('\n' + '='*90)
    out.append('SECTION 4 — CROSS-CAMPAIGN COMPARISON')
    out.append('='*90)

    for name, exps in campaigns.items():
        ok = sum(1 for e in exps if e['result']['status'] == 'goal_reached')
        n  = len(exps)
        avg_mrm = (sum(_safe(e['metrics'],'fail_operational','mrm_trigger_count',default=0)
                       for e in exps) / n) if n else 0
        avg_vel = (sum(_safe(e['metrics'],'reliability','mean_velocity',default=0)
                       for e in exps) / n) if n else 0
        out.append(f'\n  {name}:  {ok}/{n} goal_reached  '
                   f'avg_mrm={avg_mrm:.0f}  avg_vel={avg_vel:.2f}m/s')

    out.append('')


# --------------------------------------------------------------------------- #
# Main
# --------------------------------------------------------------------------- #

def main():
    parser = argparse.ArgumentParser(description='RISE experiment analyser')
    parser.add_argument('--campaign', action='append', dest='campaigns',
                        metavar='NAME', help='Campaign directory name (repeatable)')
    parser.add_argument('--all', action='store_true',
                        help='Analyse all campaigns in the data directory')
    parser.add_argument('--out', type=str, default=None,
                        help='Write report to this file instead of stdout')
    args = parser.parse_args()

    if args.all:
        if os.path.isdir(DATA_DIR):
            campaign_names = sorted(
                d for d in os.listdir(DATA_DIR)
                if os.path.isdir(os.path.join(DATA_DIR, d))
            )
        else:
            campaign_names = []
    elif args.campaigns:
        campaign_names = args.campaigns
    else:
        parser.print_help()
        sys.exit(1)

    if not campaign_names:
        print('No campaigns found.')
        sys.exit(1)

    # Load all data
    loaded: Dict[str, List[dict]] = {}
    for camp in campaign_names:
        exps = load_campaign(camp)
        if exps:
            loaded[camp] = exps
            print(f'Loaded {len(exps)} experiments from "{camp}"')

    if not loaded:
        print('No experiment data found.')
        sys.exit(1)

    all_exps = [e for exps in loaded.values() for e in exps]

    lines = []
    lines.append('=' * 90)
    lines.append('RISE EXPERIMENT ANALYSIS REPORT')
    lines.append(f'Campaigns: {", ".join(loaded.keys())}')
    lines.append(f'Total experiments: {len(all_exps)}')
    lines.append('=' * 90)

    # Run analyses based on what's loaded
    for camp, exps in loaded.items():
        lines.append(f'\n>>> Campaign: {camp}  ({len(exps)} trials)')
        analyse_baseline(exps, lines)

    sanity_checks(all_exps, lines)
    compare_campaigns(loaded, lines)

    report = '\n'.join(lines)

    if args.out:
        with open(args.out, 'w') as f:
            f.write(report)
        print(f'\nReport saved to: {args.out}')
    else:
        print(report)


if __name__ == '__main__':
    main()
