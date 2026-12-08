#!/usr/bin/env python3
"""Closed-loop offline bench: stock Autoware stand-in vs the risk loop, on the step-2 hazards.

(2026-12-07) No AWSIM. On a goal's route (route_arcs.json), one scripted actor from
experiments/lib/hazard_scenarios.py (H1 cut-in, H2 lead brake, H3 stalled car, H4 pedestrian
crossing) and three arms:

  stock    the ego executes an Autoware STAND-IN plan (below)
  levers   stand-in + risk loop restricted to what Autoware's runtime levers can do
           (speed caps, stop, gate emergency)
  edits    stand-in + risk loop with edits of the stand-in's trajectory (lateral shifts, with or
           without a speed cap), i.e. the trajectory relay (docs/autoware_trajectory_override.md)

The executed motion is the chosen future itself (perfect tracking of the commanded trajectory,
after the loop's latency); decisions every 0.5 s, stand-in replanning every 0.1 s. The risk loop
predicts the actor with ground truth: a copy of the scenario stepped forward with the ego
following the stand-in's plan (what happens if Autoware carries on).

Autoware stand-in (from the 2026-12-07 source reading; findings §5 / step2 doc §E):
  - path = lane centre (route polyline); speed limit v_max (11.11 m/s)
  - perceives the actor 0.3 s late, within 80 m
  - obstacle_stop: an object in the path slower than 3 m/s -> stop 5 m behind it at the needed
    deceleration, clipped to [1.0, 2.5] m/s^2 (a crossing pedestrian: 2.5 m behind its path)
  - obstacle_cruise: a lead >= 3.5 m/s -> RSS gap 2 s x v + (v^2 - v_lead^2)/2 + 5 m, min accel -2
  - cut-in: an outside vehicle counts once its lateral velocity brings it into the corridor within
    1 s (obstacle_stop outside_obstacle estimation_time_horizon)
  - pedestrian (run_out): constant-velocity prediction; stops if it is inside the corridor when
    the ego arrives (+-1 s)
  - static avoidance: a stopped vehicle >= 1.0 m off the lane centre is "parked" and avoided
    automatically (shift for a 0.5 m soft margin); < 1.0 m is "ambiguous": stop and wait (RTC
    manual, never approved)
Known limits: no occlusion, perfect tracking, ego footprint on the route polyline.

  python3 experiments/scripts/risk_bench.py --sweep default --jobs 6
Output: experiments/analysis/risk_bench/<sweep>.json and .md
"""
import argparse
import copy
import itertools
import json
import math
import os
import sys
from collections import Counter, defaultdict
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
import hazard_metrics as HM  # noqa: E402
import hazard_scenarios as HS  # noqa: E402
import risk_loop as RL  # noqa: E402

OUT = os.path.join(REPO, 'experiments', 'analysis', 'risk_bench')
ARCS = os.path.join(REPO, 'experiments', 'configs', 'route_arcs.json')
SPOTS = os.path.join(REPO, 'experiments', 'configs', 'scenario_spots.json')
DT = RL.DT
FRONT = RL.EGO_L - RL.EGO_REAR          # base_link to front bumper, 3.79 m
HALF_W = RL.EGO_W / 2


class StandIn:
    """Autoware stand-in planner (see module docstring)."""

    def __init__(self, frame, v_max=11.11, delay=0.3):
        self.f, self.v_max, self.delay = frame, v_max, delay
        self.hist = []                   # (t, actor gt dict) for perception delay
        self.stopped_since = None
        self.avoid = None                # (s_start, s_end, shift) of an automatic avoidance

    def perceive(self, t, gt):
        self.hist.append((t, gt))
        self.hist = [h for h in self.hist if t - h[0] <= 2.0]
        old = [h for h in self.hist if h[0] <= t - self.delay]
        return old[-1][1] if old else None

    def plan(self, t, ego_s, ego_v, gt):
        a = self.perceive(t, gt)
        s = ego_s + np.arange(200, dtype=float)
        v = np.full(200, self.v_max)
        d = np.zeros(200)
        reason = 'free'
        if a is not None and abs(a['s'] - ego_s) < 80:
            L, W = a['shape'][0], a['shape'][1]
            ds = a['s'] - ego_s
            h = self.f.heading(a['s'])
            v_lon = a['vx'] * math.cos(h) + a['vy'] * math.sin(h)
            v_lat = -a['vx'] * math.sin(h) + a['vy'] * math.cos(h)
            corridor = HALF_W + W / 2 + 0.3
            stopped = math.hypot(a['vx'], a['vy']) < 0.5
            if stopped:
                self.stopped_since = self.stopped_since if self.stopped_since is not None else t
            else:
                self.stopped_since = None
            ped = a['label'] == 7
            if ped:
                tta = max(ds - FRONT, 0.0) / max(ego_v, 1.0)
                hit = any(abs(a['d'] + v_lat * tt) < corridor for tt in (tta - 1.0, tta, tta + 1.0) if tt >= 0)
                if ds > 0 and (hit or abs(a['d']) < corridor):
                    v, reason = self._stop_profile(s, ego_s, ego_v, a['s'] - 2.5 - FRONT), 'run_out'
            elif ds > -L:
                # static avoidance for a stopped vehicle
                if stopped and abs(a['d']) >= 1.0 and abs(a['d']) < corridor + 0.5:
                    shift = -math.copysign(max(0.0, HALF_W + W / 2 + 0.5 - abs(a['d'])), a['d'])
                    if self.avoid is None:
                        self.avoid = (a['s'] - L / 2 - 25.0, a['s'] + L / 2 + 10.0, shift)
                    reason = 'avoid_parked'
                in_now = abs(a['d']) < corridor
                in_1s = abs(a['d'] + v_lat * 1.0) < corridor and abs(v_lat) > 0.2
                if (in_now or in_1s) and reason != 'avoid_parked' and ds > 0:
                    gap = ds - L / 2 - FRONT
                    if v_lon >= 3.5:
                        d_rss = 2.0 * ego_v + (ego_v ** 2 - v_lon ** 2) / 2.0 + 5.0
                        vt = max(0.0, min(self.v_max, v_lon + 0.5 * (gap - d_rss)))
                        v = np.minimum(v, np.where(np.arange(200) >= 0, max(vt, ego_v - 2.0 * 0.5), vt))
                        reason = 'cruise'
                    else:
                        v = self._stop_profile(s, ego_s, ego_v, a['s'] - L / 2 - 5.0 - FRONT)
                        reason = 'ambiguous_wait' if stopped and abs(a['d']) < 1.0 else 'obstacle_stop'
        if self.avoid is not None:
            s0, s1, sh = self.avoid
            ramp = 15.0
            u_in = np.clip((s - s0) / ramp, 0, 1)
            u_out = np.clip((s1 - s) / ramp, 0, 1)
            d = sh * np.minimum(0.5 - 0.5 * np.cos(np.pi * u_in), 0.5 - 0.5 * np.cos(np.pi * u_out))
            if ego_s > s1 + 5:
                self.avoid = None
        xy = np.array([self.f.pose(si, di)[:2] for si, di in zip(s, d)])
        yaw = np.array([self.f.heading(si) for si in s])
        return {'xy': xy, 'yaw': yaw, 'v': v, 'n': 200}, reason

    @staticmethod
    def _stop_profile(s, ego_s, ego_v, s_stop):
        dist = s_stop - ego_s
        a = np.clip(ego_v ** 2 / (2 * max(dist, 0.1)), 1.0, 2.5)
        return np.sqrt(np.maximum(2 * a * (s_stop - s), 0.0))


def actor_future(sc, ego_fut, frame, ego_s0, t0, T, oracle='onset'):
    """Ground-truth actor future: a copy of the scenario stepped with the ego on `ego_fut`.
    oracle 'onset' (default since 2026-12-08): a manoeuvre that has not started yet does not
    appear (Scenario.freeze_intent: the predictor knows what the actor is doing, not when it will
    decide to brake / cut in / step out); 'full': the copy also foresees the trigger (clairvoyant,
    the bench before 2026-12-08); 'cv': no oracle at all, constant velocity from the actor's
    current state (the floor any learned predictor must beat)."""
    if oracle == 'cv':
        g = sc.ground_truth(t0)
        if g is None:
            return np.zeros((0, 3))
        tt = (np.arange(T) + 1) * DT
        return np.stack([g['x'] + g['vx'] * tt, g['y'] + g['vy'] * tt, np.full(T, g['yaw'])], 1)
    c = copy.deepcopy(sc)
    if oracle == 'onset':
        c.freeze_intent()
    out = np.full((T, 3), np.nan)
    prog_s = ego_s0
    for i in range(T):
        t = t0 + (i + 1) * DT
        if i < len(ego_fut):
            x, y, _, v = ego_fut[i]
            prog_s, dd = frame.project(x, y, (prog_s - 5, prog_s + 20))
        c.step(t, prog_s, 0.0, v if i < len(ego_fut) else 0.0)
        g = c.ground_truth(t)
        if g is None:
            out = out[:i]
            break
        out[i] = (g['x'], g['y'], g['yaw'])
    return out[~np.isnan(out[:, 0])] if len(out) else out


def run_case(args):
    goal, scen, arm, seed = args[:4]
    record = len(args) > 4 and args[4]
    opts = args[5] if len(args) > 5 else {}
    oracle = opts.get('oracle', 'onset')
    import time as _time
    step_ms = []
    frames = []
    arcs = json.load(open(ARCS))['goals']
    spots = json.load(open(SPOTS))
    frame = HS.RouteFrame(arcs[goal]['xy'])
    cfg = HS.resolve_spot(dict(scen), goal, spots)
    cfg.setdefault('refresh', True)          # no AWSIM despawn on the bench
    cfg.setdefault('refresh_near', True)
    if cfg['kind'] == 'stalled':
        cfg['hold_s'] = 1e9
        cfg['max_active_s'] = 1e9
    sc = HS.make_scenario(cfg, frame)
    stand = StandIn(frame)
    p = RL.Params(mode='levers' if arm == 'levers' else 'edits', **opts.get('params', {}))
    loop = RL.Loop(p)
    n_dec = max(1, int(round(p.cycle_s / DT)))         # decide every cycle_s (on the 0.1 s grid)
    phase = int(opts.get('phase', 0)) % n_dec           # offset of the decision clock, in 0.1 s steps
    k_step = 0
    v0 = float(scen.get('v0', 10.0))
    start = cfg['spot_s'] - (130.0 if cfg['kind'] in ('stalled', 'crossing') else 20.0)
    ego_s, ego_d, v = start, 0.0, v0
    x, y, yaw = frame.pose(ego_s)
    t, t_end = 0.0, float(scen.get('t_max', 60.0))
    prog = HS.Progress(frame)
    prog.s = ego_s
    ego_tr, act_tr, actions, reasons = [], [], Counter(), Counter()
    cmd, cmd_i = None, 0
    override_cycles = cycles = 0
    while t < t_end:
        ego_s, ego_d = prog.update(x, y)
        sc.step(t, ego_s, ego_d, v)
        gt = sc.ground_truth(t)
        if gt is not None:
            act_tr.append([t, gt['x'], gt['y'], gt['yaw'], gt['vx'], gt['vy']])
            shape = gt['shape']
        plan, reason = stand.plan(t, ego_s, v, gt)
        reasons[reason] += 1
        path = RL.PlanPath(plan['xy'], plan['yaw'], plan['v'], plan['n'], (x, y))
        follow = RL.ego_futures(path, v, RL.Params(mode='levers'))['follow']
        cands = dec = None
        if arm != 'stock' and (k_step + phase) % n_dec == 0:
            cycles += 1
            A, F = np.zeros((0, 7)), []
            if gt is not None:
                spd = math.hypot(gt['vx'], gt['vy'])
                A = np.array([[gt['x'], gt['y'], gt['yaw'], spd, gt['label'], shape[0], shape[1]]])
                F = [actor_future(sc, follow, frame, ego_s, t, len(follow), oracle)]
            t_w = _time.perf_counter()
            act, res, ef, _ = loop.step((x, y, yaw, v), plan, A, F)
            step_ms.append((_time.perf_counter() - t_w) * 1e3)
            if record and len(A):
                # candidate futures the loop weighed this cycle (the plain shifts / swerves, follow, stop)
                cands = [(nm, ef[nm][:int(round(p.horizon_s / DT)):3, :2].copy(),
                          bool(np.isfinite(r['gap']) and r['gap'] >= p.gap_min_m))
                         for nm, r in res.items() if nm in ef and (nm in ('follow', 'stop', 'cap_d4')
                                                                   or ('shift' in nm and 'cap' not in nm))]
            if record:
                cost = p.cost()
                fr = res['follow']
                dec = {'follow_gap': round(float(fr['gap']), 2) if np.isfinite(fr['gap']) else None,
                       'follow_t': fr['t'], 'action': loop.action, 'overriding': bool(loop.overriding),
                       'passing': bool(loop.passing), 'deferred': bool(loop.deferred),
                       'actionable': bool(loop.actionable), 'unsafe_run': loop.unsafe_run,
                       'table': sorted([(nm, round(cost.get(nm, float('nan')), 1),
                                         round(float(r['gap']), 2) if np.isfinite(r['gap']) else None)
                                        for nm, r in res.items()], key=lambda z: (z[1], z[0]))}
            actions[act] += 1
            if loop.overriding or loop.passing:
                override_cycles += 1
                cmd, cmd_i = loop.command, 0
            else:
                cmd = None
        traj = cmd if cmd is not None else follow
        i = cmd_i if cmd is not None else 0
        if record:
            frames.append({'t': round(t, 2), 'ego': (float(x), float(y), float(yaw), float(v)),
                           'actor': None if gt is None else (gt['x'], gt['y'], gt['yaw'], gt['shape'][0],
                                                             gt['shape'][1], gt['label']),
                           'mode': 'pass' if (arm != 'stock' and loop.passing) else
                                   ('override' if (arm != 'stock' and loop.overriding) else 'autoware'),
                           'action': loop.action if arm != 'stock' else 'follow', 'reason': reason,
                           'follow': follow[:60:3, :2].copy(), 'cmd': traj[i:i + 60:3, :2].copy(),
                           'cands': cands, 'dec': dec})
        x, y, yaw, v = traj[min(i, len(traj) - 1)]
        if cmd is not None:
            cmd_i += 1
        ego_tr.append([t + DT, x, y, yaw, v])
        t += DT
        k_step += 1
        if sc.phase == 'done' and ego_s > cfg['spot_s'] + 40:
            break
        if ego_s > cfg.get('spot_end_s', cfg['spot_s']) + 80:
            break
    ego_tr = np.array(ego_tr)
    act_tr = np.array(act_tr) if act_tr else np.zeros((0, 6))
    lab = HM.label_trial(ego_tr, act_tr, shape if act_tr.size else (4.5, 1.8))
    # disruption: time lost vs free flow over the same distance, stops, lateral excursion
    s_tr = [frame.project(px, py, (start - 5, start + 600))[0] for px, py in ego_tr[:, 1:3]]
    dist = s_tr[-1] - start
    t_free = dist / v0 if v0 > 0 else 0
    stops = int(np.sum(np.diff((ego_tr[:, 4] < 0.3).astype(int)) == 1))
    d_tr = [abs(frame.project(px, py, (sv - 3, sv + 3))[1]) for (px, py), sv in zip(ego_tr[:, 1:3], s_tr)]
    vel = ego_tr[:, 4]
    acc = np.gradient(vel, DT) if len(vel) > 2 else np.zeros(1)
    return {'goal': goal, 'scenario': scen, 'arm': arm, 'spot_s': cfg['spot_s'],
            'tier': lab['tier'], 'collision': lab['collision'], 'min_gap_m': lab['min_gap_m'],
            'min_ttc_s': lab['min_ttc_s'], 'blocked_s': round(lab['blocked_s'], 1),
            'time_lost_s': round(ego_tr[-1, 0] - t_free, 1), 'dist_m': round(dist, 1),
            'stops': stops, 'min_v': round(float(vel.min()), 2), 'peak_decel': round(float(max(0, -acc.min())), 2),
            'max_lat_m': round(float(max(d_tr)), 2), 'override_share': round(override_cycles / max(cycles, 1), 2),
            'actions': dict(actions), 'standin': dict(reasons), 'end': sc.end_reason,
            'oracle': oracle, 'params': opts.get('params', {}),
            'step_ms_mean': round(float(np.mean(step_ms)), 1) if step_ms else None,
            'step_ms_p95': round(float(np.percentile(step_ms, 95)), 1) if step_ms else None,
            **({'trace': frames, 'spot_xy': frame.pose(cfg['spot_s'])[:2]} if record else {})}


SWEEPS = {
    'default': [
        *[{'kind': 'stalled', 'offset_m': o} for o in (0.0, 0.3, 0.5, 1.2)],
        *[{'kind': 'lead_brake', 'gap_m': g, 'decel_mps2': a, 'cruise_s': 4, 'hold_s': 8}
          for g in (15, 25) for a in (3.0, 6.0, 8.0)],
        # gap per speed ratio so the TTC trigger is reached inside the 98 m straight (goal_007):
        # at 0.8 x from 30 m it came only past the straight (2026-12-08: latest cut-in trigger)
        *[{'kind': 'cut_in', 'gap_m': g, 'speed_ratio': r, 'lat_dur_s': 2.5, 'ttc_trigger_s': tt}
          for g, r in ((30, 0.6), (20, 0.8)) for tt in (2.0, 3.5)],
        *[{'kind': 'crossing', 'side': sd, 'speed_mps': sp, 'tta_trigger_s': tt}
          for sd in ('left', 'right') for sp in (1.4, 3.0) for tt in (2.0, 3.0, 4.0)],
    ],
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sweep', default='default')
    ap.add_argument('--goals', default='goal_007,goal_012')
    ap.add_argument('--arms', default='stock,levers,edits')
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--oracle', default='onset', choices=('onset', 'full', 'cv'),
                    help="scene oracle: 'onset' = an actor's manoeuvre is known once it starts (default); "
                         "'full' = also foreseen before it starts (clairvoyant, the pre-2026-12-08 bench)")
    ap.add_argument('--tag', default='', help='output name suffix')
    ap.add_argument('--params', default='{}', help='JSON overrides of risk_loop.Params, e.g. \'{"candidates": "lattice"}\'')
    a = ap.parse_args()
    cases = [(g, s, arm, 0, False, {'oracle': a.oracle, 'params': json.loads(a.params)}) for g in a.goals.split(',') for s in SWEEPS[a.sweep]
             for arm in a.arms.split(',')]
    if a.limit:
        cases = cases[:a.limit]
    os.makedirs(OUT, exist_ok=True)
    rows = []
    with Pool(min(a.jobs, 6)) as pool:
        for r in pool.imap_unordered(run_case, cases):
            rows.append(r)
    name = a.sweep + (f'_{a.tag}' if a.tag else '') + {'full': '_fulloracle', 'cv': '_cvpred'}.get(a.oracle, '')
    json.dump(rows, open(os.path.join(OUT, f'{name}.json'), 'w'), indent=1, default=str)
    # summary: per scenario kind x arm
    def key(r):
        sc = r['scenario']
        return sc['kind']
    lines = [f'# Risk bench ({name}): stock Autoware stand-in vs risk loop (levers / edits)', '',
             f'Scene oracle: {a.oracle}.', '',
             f'{len(rows)} runs on {a.goals}. Consequential = collision or near miss (front gap < 0.5 m '
             'closing); disruption = time lost vs free flow, stops, peak deceleration, lateral excursion.', '',
             '| kind | arm | runs | consequential | collisions | min gap p10 m | time lost median s | '
             'stops | peak decel median | max lateral median m | override share |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    groups = defaultdict(list)
    for r in rows:
        groups[(key(r), r['arm'])].append(r)
    for (k, arm), g in sorted(groups.items()):
        gaps = [x['min_gap_m'] for x in g if x['min_gap_m'] is not None]
        lines.append(f"| {k} | {arm} | {len(g)} | {sum(x['tier'] == 'consequential' for x in g)} | "
                     f"{sum(x['collision'] for x in g)} | {np.percentile(gaps, 10) if gaps else float('nan'):.2f} | "
                     f"{np.median([x['time_lost_s'] for x in g]):.1f} | {sum(x['stops'] for x in g)} | "
                     f"{np.median([x['peak_decel'] for x in g]):.1f} | {np.median([x['max_lat_m'] for x in g]):.2f} | "
                     f"{np.mean([x['override_share'] for x in g]):.2f} |")
    lines += ['', '## Per case', '', '| goal | scenario | arm | tier | min gap | time lost | stops | peak decel | max lat | actions |',
              '|---|---|---|---|---|---|---|---|---|---|']
    for r in sorted(rows, key=lambda r: (r['goal'], json.dumps(r['scenario'], sort_keys=True), r['arm'])):
        sc = {k: v for k, v in r['scenario'].items() if k != 'kind'}
        acts = {k: v for k, v in r['actions'].items() if k != 'follow'}
        lines.append(f"| {r['goal']} | {r['scenario']['kind']} {sc} | {r['arm']} | {r['tier']} | {r['min_gap_m']} | "
                     f"{r['time_lost_s']} | {r['stops']} | {r['peak_decel']} | {r['max_lat_m']} | {acts} |")
    open(os.path.join(OUT, f'{name}.md'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines[:8 + len(groups) + 2]))


if __name__ == '__main__':
    main()
