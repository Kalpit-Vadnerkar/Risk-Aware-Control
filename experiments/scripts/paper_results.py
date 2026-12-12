#!/usr/bin/env python3
"""Paper results for the live (closed-loop) v3 supervisor campaigns vs their stock control arms.

Reads only result.json, metrics.json, metadata.json and fault_log.jsonl (no bags), so it is safe
to run alongside bag compression or collection. Every live campaign found is reported (never
silently dropped); a campaign with no trials yet is listed as such.

Per live campaign (control arm = the name without `live_`; live_nominal -> nominal on the same
goals):
  outcomes      goal reached / MRM / stuck, live vs stock; lateral RMSE; time ratio
  detection     per fault episode: detected?, delay (alarm det - fault on), isolated side right?
  decision      choice (correct / stop / monitor), best model family vs the injected fault,
                twin verdicts (monitor predicted consequential, correction predicted safe),
                decision compute time (wall_s)
  release       release delay after the fault ends, premature releases (during the fault),
                episodes held to the end of the trial, stops and stops cleared
  nominal       alarms / stops per trial and per km on fault-free drives

Usage:
  python3 experiments/scripts/paper_results.py                    # all live campaigns
  python3 experiments/scripts/paper_results.py --campaigns live_imu_stuck live_lidar_extr_dy_all_10
  python3 experiments/scripts/paper_results.py --trials            # also a per-trial table
Outputs experiments/analysis/paper_results/{results.json, results.md, trials.csv}.
"""
import argparse
import csv
import glob
import json
import os
import statistics as st

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
DATA = os.path.join(REPO, 'experiments', 'data')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'paper_results')

# which supervisor side / model family is right for each injected fault
SIDE = {'imu': 'gyro', 'lidar': 'ndt'}
FAMILY = {  # fault key -> model-name prefixes that count as the right explanation
    'imu_bias': ('gyro',), 'imu_scale_factor': ('gyro',), 'imu_stuck_at': ('gyro',),
    'lidar_extrinsic_yaw': ('ndt_yaw', 'ndt_both'), 'lidar_extrinsic_lat': ('ndt_lat', 'ndt_both'),
    'lidar_dropout': ('ndt',), 'lidar_range': ('ndt',),
}
MERGE_S = 1.0       # LiDAR per-sensor on/off events within this many seconds are one episode
DETECT_LATE_S = 5.0  # an alarm up to this long after the fault ends still counts for the episode


def load_jsonl(p):
    out = []
    if not os.path.exists(p):
        return out
    for line in open(p):
        try:
            out.append(json.loads(line))
        except json.JSONDecodeError:
            pass
    return out


def jload(p):
    try:
        return json.load(open(p))
    except (OSError, json.JSONDecodeError):
        return {}


def trial_dirs(campaign):
    """Valid trial dirs (goal_*/t*/ with a result.json); _invalid/_superseded are excluded."""
    return sorted(d for d in glob.glob(os.path.join(DATA, campaign, 'goal_*', 't*'))
                  if os.path.exists(os.path.join(d, 'result.json')))


def fault_key(meta):
    f = meta.get('fault') or {}
    if f.get('imu_fault'):
        return f['imu_fault'], 'imu'
    lf = f.get('lidar_fault')
    if lf:
        p = f.get('lidar_params') or {}
        if lf == 'extrinsic':
            return ('lidar_extrinsic_yaw' if p.get('dyaw_deg') else 'lidar_extrinsic_lat'), 'lidar'
        return f'lidar_{lf}', 'lidar'
    return None, None


def episodes(ev):
    """Fault episodes [(on, off)] in sim time from imu_*_on/off and lidar_fault_on/off events."""
    ons = sorted(e['sim_time_sec'] for e in ev if e.get('event', '').endswith('_on')
                 and e['event'].startswith(('imu_', 'lidar_fault')) and 'sim_time_sec' in e)
    offs = sorted(e['sim_time_sec'] for e in ev if e.get('event', '').endswith('_off')
                  and e['event'].startswith(('imu_', 'lidar_fault')) and 'sim_time_sec' in e)

    def merge(ts):
        m = []
        for t in ts:
            if not m or t - m[-1] > MERGE_S:
                m.append(t)
        return m
    ons, offs = merge(ons), merge(offs)
    eps = []
    for i, on in enumerate(ons):
        nxt = ons[i + 1] if i + 1 < len(ons) else float('inf')
        off = next((o for o in offs if on < o <= nxt), None)
        eps.append((on, off))
    return eps


def analyse_trial(d):
    meta, res, met = (jload(os.path.join(d, f)) for f in ('metadata.json', 'result.json', 'metrics.json'))
    ev = load_jsonl(os.path.join(d, 'fault_log.jsonl'))
    fkey, sensor = fault_key(meta)
    rel = met.get('reliability', {})
    row = dict(trial=os.path.relpath(d, DATA), campaign=meta.get('campaign') or d.split(os.sep)[-3],
               goal=os.path.basename(os.path.dirname(d)), fault=fkey,
               status=res.get('status'), goal_reached=bool(res.get('goal_reached')),
               mrm=int(res.get('mrm_trigger_count') or 0), lat_rmse=rel.get('lateral_rmse'),
               time_ratio=rel.get('time_ratio'), km=rel.get('distance_km'))
    sup = [e for e in ev if e.get('event', '').startswith('supervisor_')]
    alarms = [e for e in sup if e['event'] == 'supervisor_alarm']
    sides = [e for e in sup if e['event'] == 'supervisor_side']
    decs = [e for e in sup if e['event'] == 'supervisor_decision']
    rels = [e for e in sup if e['event'] == 'supervisor_release']
    stops = [e for e in sup if e['event'] == 'supervisor_command' and e.get('kind') == 'stop']
    cleared = [e for e in sup if e['event'] == 'supervisor_service_result'
               and e.get('service') == 'clear_external_emergency_stop' and e.get('success')]
    mon_holds = [e for e in sup if e['event'] == 'supervisor_monitor_hold']
    row.update(alarms=len(alarms), decisions=len(decs), stops=len(stops), stops_cleared=len(cleared),
               monitor_holds=len(mon_holds), choices=[e.get('choice') for e in decs],
               decision_wall_s=[e.get('wall_s') for e in decs if e.get('wall_s') is not None])
    # twin verdicts per decision: did monitor look consequential for the best model, correction safe?
    tv = []
    for e in decs:
        p = (e.get('preds') or {}).get(e.get('best')) or {}
        m, c = p.get('monitor') or {}, p.get('correct') or {}
        tv.append(dict(choice=e.get('choice'), best=e.get('best'),
                       mon_cons=m.get('consequential'), cor_cons=c.get('consequential'),
                       mon_peak=m.get('peak_dev_m'), cor_peak=c.get('peak_dev_m'),
                       mon_dep_s=m.get('departure_s')))
    row['twin'] = tv
    row['preds0'] = decs[0].get('preds') if decs else None     # first decision, every hypothesis
    eps = episodes(ev) if fkey else []
    end_t = max((e.get('sim_time_sec', 0) for e in ev), default=0)
    out = []
    for i, (on, off) in enumerate(eps):
        nxt = eps[i + 1][0] if i + 1 < len(eps) else float('inf')
        hi = (off if off is not None else end_t) + DETECT_LATE_S
        a = next((x for x in alarms if on - 0.5 <= x['det'] < min(hi, nxt)), None)
        epi = dict(on=on, off=off, detected=a is not None)
        if a:
            epi['delay_s'] = a['det'] - on
            epi['channel'] = a.get('channel')
            # alarm issued late = the supervisor's clock did not advance between detection and alarm
            epi['alarm_lag_s'] = a['t'] - a['det']
            if a.get('channel') == 'lost':
                epi['side'] = 'ndt'      # the NDT-lost channel names its side; it emits no side event
            else:
                s = next((x for x in sides if abs(x['t'] - a['t']) <= 0.5), None)
                epi['side'] = s.get('side') if s else None
            epi['side_ok'] = (epi['side'] == SIDE.get(sensor)) if epi['side'] else None
            ep_decs = [x for x in decs if a['t'] - 0.01 <= x['t'] < nxt
                       and (off is None or x['t'] <= off + DETECT_LATE_S)]
            if ep_decs:
                dd = ep_decs[-1]            # the decision in force for the episode (after re-alarms)
                epi['choices'] = [x.get('choice') for x in ep_decs]
                epi['choice'], epi['best'] = dd.get('choice'), dd.get('best')
                fam = FAMILY.get(fkey, ())
                epi['family_ok'] = bool(dd.get('best')) and dd['best'].startswith(fam)
            epi['stop_after_fault'] = any(x['t'] >= (off or end_t) for x in stops if x['t'] >= a['t'] - 0.01 and x['t'] < nxt)
            epi['stopped'] = any(a['t'] - 0.01 <= x['t'] < nxt for x in stops)
            epi['premature_n'] = sum(1 for x in rels if a['t'] <= x['t'] < (off if off is not None else -1))
            r = next((x for x in rels if a['t'] <= x['t'] < nxt), None)
            if r:
                epi['release_t'] = r['t']
                epi['premature'] = off is not None and r['t'] < off
                last = [x for x in rels if a['t'] <= x['t'] < nxt and (off is None or x['t'] >= off)]
                if off is not None and last:
                    epi['release_delay_s'] = last[0]['t'] - off      # the release that ended the episode
            else:
                epi['held_to_end'] = True
        out.append(epi)
    row['episodes'] = out
    return row


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(st.median(xs), 2) if xs else None


def rng(xs):
    xs = [x for x in xs if x is not None]
    return f'{min(xs):.2f}-{max(xs):.2f}' if xs else ''


def arm_summary(rows):
    n = len(rows)
    return dict(n=n, goal=sum(r['goal_reached'] for r in rows),
                mrm=sum(r['status'].startswith('mrm') for r in rows if r['status']),
                stuck=sum(r['status'] == 'stuck' for r in rows),
                lat_rmse_med=med([r['lat_rmse'] for r in rows]), lat_rmse_rng=rng([r['lat_rmse'] for r in rows]),
                time_ratio_med=med([r['time_ratio'] for r in rows]))


def live_summary(rows):
    s = arm_summary(rows)
    eps = [e for r in rows for e in r['episodes']]
    det = [e for e in eps if e['detected']]
    s.update(episodes=len(eps), detected=len(det), delay_med=med([e.get('delay_s') for e in det]),
             delay_rng=rng([e.get('delay_s') for e in det]),
             side_ok=sum(bool(e.get('side_ok')) for e in det),
             family_ok=sum(bool(e.get('family_ok')) for e in det if 'family_ok' in e),
             with_decision=sum('choice' in e for e in det),
             released=sum('release_t' in e for e in det),
             premature=sum(bool(e.get('premature')) for e in det),
             held_to_end=sum(bool(e.get('held_to_end')) for e in det),
             late_alarm=sum((e.get('alarm_lag_s') or 0) > 2.0 for e in det),
             stopped_eps=sum(bool(e.get('stopped')) for e in det),
             stop_after_fault=sum(bool(e.get('stop_after_fault')) for e in det),
             release_delay_med=med([e.get('release_delay_s') for e in det]),
             release_delay_rng=rng([e.get('release_delay_s') for e in det]),
             alarms=sum(r['alarms'] for r in rows), stops=sum(r['stops'] for r in rows),
             stops_cleared=sum(r['stops_cleared'] for r in rows),
             monitor_holds=sum(r['monitor_holds'] for r in rows),
             km=round(sum(r['km'] or 0 for r in rows), 2))
    ch = [c for r in rows for c in r['choices']]
    s['choices'] = {c: ch.count(c) for c in sorted(set(ch))}
    tv = [t for r in rows for t in r['twin']]
    s['twin_monitor_consequential'] = sum(bool(t['mon_cons']) for t in tv)
    s['twin_correct_safe'] = sum(t['cor_cons'] is False for t in tv)
    s['twin_n'] = len(tv)
    s['decision_wall_s_med'] = med([w for r in rows for w in r['decision_wall_s']])
    s['decision_wall_s_max'] = max([w for r in rows for w in r['decision_wall_s']], default=None)
    return s


def control_rows(campaign, goals):
    ctrl = campaign[len('live_'):]
    if not os.path.isdir(os.path.join(DATA, ctrl)):
        return ctrl, []
    rows = []
    for d in trial_dirs(ctrl):
        if goals and os.path.basename(os.path.dirname(d)) not in goals:
            continue
        rows.append(analyse_trial(d))
    return ctrl, rows


def fmt(v):
    return '' if v is None else (f'{v:.2f}' if isinstance(v, float) else str(v))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--campaigns', nargs='*', help='live campaigns (default: every live_* except live_shadow*)')
    ap.add_argument('--trials', action='store_true', help='print the per-trial table too')
    a = ap.parse_args()
    camps = a.campaigns or sorted(os.path.basename(p) for p in glob.glob(os.path.join(DATA, 'live_*'))
                                  if not os.path.basename(p).startswith('live_shadow'))
    os.makedirs(OUT, exist_ok=True)
    res, all_rows = {}, []
    for c in camps:
        rows = [analyse_trial(d) for d in trial_dirs(c)]
        goals = sorted({r['goal'] for r in rows})
        ctrl, crow = control_rows(c, goals)
        res[c] = dict(control=ctrl, live=live_summary(rows) if rows else dict(n=0),
                      stock=arm_summary(crow) if crow else dict(n=0))
        all_rows += [dict(r, arm='live') for r in rows] + [dict(r, arm='stock') for r in crow]

    json.dump(dict(campaigns=res), open(os.path.join(OUT, 'results.json'), 'w'), indent=1, default=str)
    with open(os.path.join(OUT, 'trials.csv'), 'w', newline='') as f:
        cols = ['arm', 'campaign', 'trial', 'goal', 'fault', 'status', 'goal_reached', 'mrm', 'lat_rmse',
                'time_ratio', 'alarms', 'decisions', 'stops', 'stops_cleared', 'monitor_holds', 'choices',
                'n_episodes', 'detected', 'delays', 'release_delays', 'premature', 'held_to_end']
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in all_rows:
            e = r['episodes']
            w.writerow({**{k: r.get(k) for k in cols if k in r}, 'choices': ' '.join(map(str, r['choices'])),
                        'n_episodes': len(e), 'detected': sum(x['detected'] for x in e),
                        'delays': ' '.join(f"{x['delay_s']:.2f}" for x in e if 'delay_s' in x),
                        'release_delays': ' '.join(f"{x['release_delay_s']:.2f}" for x in e if 'release_delay_s' in x),
                        'premature': sum(bool(x.get('premature')) for x in e),
                        'held_to_end': sum(bool(x.get('held_to_end')) for x in e)})

    L = ['# Live v3 supervisor vs stock Autoware', '',
         'Generated by `experiments/scripts/paper_results.py` from trial logs (no bags).', '',
         '## Outcomes', '',
         '| campaign | live n | goal | MRM | stuck | lat RMSE med (range) | stock n | goal | MRM | stuck | lat RMSE med (range) |',
         '|---|---|---|---|---|---|---|---|---|---|---|']
    for c, r in res.items():
        lv, sk = r['live'], r['stock']
        L.append(f"| {c} | {lv['n']} | {lv.get('goal', '')} | {lv.get('mrm', '')} | {lv.get('stuck', '')} | "
                 f"{fmt(lv.get('lat_rmse_med'))} ({lv.get('lat_rmse_rng', '')}) | {sk['n']} | {sk.get('goal', '')} | "
                 f"{sk.get('mrm', '')} | {sk.get('stuck', '')} | {fmt(sk.get('lat_rmse_med'))} ({sk.get('lat_rmse_rng', '')}) |")
    L += ['', '## Detection, decision, release (live)', '',
          '| campaign | episodes | detected | delay s med (range) | side ok | model family ok | choices | '
          'released | premature | held to end | release delay s med (range) | stops (cleared) | decision s med/max | '
          'alarm issued >2 s late | stop issued after fault end |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for c, r in res.items():
        lv = r['live']
        if not lv['n'] or c == 'live_nominal':
            continue
        L.append(f"| {c} | {lv['episodes']} | {lv['detected']} | {fmt(lv['delay_med'])} ({lv['delay_rng']}) | "
                 f"{lv['side_ok']}/{lv['detected']} | {lv['family_ok']}/{lv['with_decision']} | "
                 f"{' '.join(f'{k} {v}' for k, v in lv['choices'].items())} | {lv['released']} | {lv['premature']} | "
                 f"{lv['held_to_end']} | {fmt(lv['release_delay_med'])} ({lv['release_delay_rng']}) | "
                 f"{lv['stops']} ({lv['stops_cleared']}) | {fmt(lv['decision_wall_s_med'])}/{fmt(lv['decision_wall_s_max'])} | "
                 f"{lv['late_alarm']} | {lv['stop_after_fault']} |")
    L += ['', '## Twin verdicts at the decision (best model)', '',
          '| campaign | decisions | monitor predicted consequential | correction predicted safe |', '|---|---|---|---|']
    for c, r in res.items():
        lv = r['live']
        if lv['n'] and lv.get('twin_n'):
            L.append(f"| {c} | {lv['twin_n']} | {lv['twin_monitor_consequential']} | {lv['twin_correct_safe']} |")
    if 'live_nominal' in res and res['live_nominal']['live']['n']:
        nv = res['live_nominal']['live']
        L += ['', '## Nominal (fault-free) drives', '',
              f"{nv['n']} drives, {nv['km']} km: {nv['alarms']} alarms, {nv['stops']} stops, "
              f"goal {nv['goal']}/{nv['n']}, MRM {nv['mrm']}."]
    missing = [c for c, r in res.items() if not r['live']['n']]
    if missing:
        L += ['', f"Not yet collected (no valid trials): {', '.join(missing)}."]
    md = '\n'.join(L) + '\n'
    open(os.path.join(OUT, 'results.md'), 'w').write(md)
    print(md)
    if a.trials:
        for r in all_rows:
            e = r['episodes']
            print(f"{r['arm']:5} {r['trial']:60} {r['status']:20} rmse {fmt(r['lat_rmse']):5} "
                  f"alarms {r['alarms']} choices {','.join(map(str, r['choices']))} "
                  f"det {sum(x['detected'] for x in e)}/{len(e)} "
                  f"rel {' '.join(fmt(x.get('release_delay_s')) for x in e)}")
    print(f'Wrote {OUT}/results.md, results.json, trials.csv')


if __name__ == '__main__':
    main()
