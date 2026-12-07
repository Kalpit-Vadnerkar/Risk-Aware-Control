#!/usr/bin/env python3
"""Live supervisor core (2026-12-05): framework v3 as a streaming state machine, no ROS.

The live node (experiments/lib/live_supervisor.py) and the shadow replay (live_shadow_replay.py)
both drive this class, so what runs live is exactly what is replayed offline. Every decision uses
framework_eval_v3's own functions (detect, fit, select, hypotheses, plan_windows, live profile);
only the bookkeeping that the offline evaluator does with hindsight is made causal here:

  data        each stream is used up to t_avail = the oldest of the streams' newest stamps
  DETECT      XS.detect on the buffers, armed after ARM_S of driving above 1 m/s
  EXPLAIN     explain_v3.explain's loop, one evidence step at a time as data arrives
              (h_ref = alarm + 10 s, as offline when the trial outlasts it)
  HOLD        at the side decision: the suspected source is held out (gyro: substitute; NDT: drop)
  EARLY       at the hold-out: one-term models; if correcting already fails -> stop
  DECIDE      when explain settles (or MAX_EVID_S): hypotheses (+ futures) -> twin rollouts, staged
              (monitor for all hypotheses, then correct, as framework_eval_v3.choose's rule) in a
              process pool. Predictions use only live information (framework_eval_v3.live_prof).
  ACT         monitor: release the hold-out; correct: gyro keeps the substitute, NDT comes back
              with the estimate subtracted; stop: the gate's emergency stop (2.4 m/s^2)
  TRACK       after an NDT correction the error model is re-fitted every TRACK_EVERY_S and the
              relay's correction table updated (the twin assumed a 2 s tracking lag)

Commands are dicts, consumed by the node (-> /rac/supervisor/command and the stop service) or by
the replay (logged). Each carries 't' (when it was issued, data time) and the compute wall time.
"""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v3 as F  # noqa: E402

XS, X, V, E, P, TW = F.XS, F.X, F.V, F.E, F.P, F.TW

ARM_S = 20.0            # driving (> 1 m/s) before the detector arms: initial localization settles
STEP_S = V.STEP_S       # 0.1 s
TRACK_EVERY_S = 0.5
SILENT_S = 0.5          # a stream this far behind the newest one is silent (E.floors lost_s) and no
                        # longer holds the data clock back (NDT losing lock must not freeze the core)
REARM_S = 10.0          # after a monitor / unconfirmed outcome the detector re-arms this much later
                        # (faults that come and go, e.g. the IMU campaigns' 15 s on / 10 s off)


# ── rollouts (process pool) ──────────────────────────────────────────────────
_WORKER_PLANT = None


def init_worker(plant):
    global _WORKER_PLANT
    _WORKER_PLANT = plant
    TW.use_plant(plant)
    for g in P.GOALS:
        P._route(g)
        TW.ctrl_route_for(P._route(g))
    P._sdf()


def rollout(job):
    """job = (goal, windows, start_ref, t_end, prof): the twin outcome, as framework_offline_eval.
    sim_outcome but from a profile instead of a cached trial."""
    goal, wins, onset, t_end, prof = job[:5]
    guard = job[5] if len(job) > 5 else 0.0          # framework_eval_v3.GUARD_M: road edge this much closer
    route, sdf = P._route(goal), P._sdf()
    hw = P.P['half_width']
    P.P['half_width'] = hw + guard
    t0 = max(prof[0, 0] + 1, onset - 15.0)
    try:
        L = P.simulate(route, sdf, prof, t0, t_end, F._with_flag(wins), seed=0)
    finally:
        P.P['half_width'] = hw
    s = P.summarize_series(L['t'], L['psi'], L['lat_err'], L['tlat'], L['margin'],
                           L['t'][L['ndt'] > 0.5], onset, t_end)
    return {'consequential': bool(s['departure'] or s['lane_exit']), 'departure_s': s['departure_s'],
            'lane_exit_s': s['lane_exit_s'], 'peak_dev_m': s['peak_dev_m'], 'peak_psi_deg': s['peak_psi_deg']}


def schedule_latency(stages, workers):
    """Wall time a pool of `workers` would take for a decision the replay ran serially: every
    rollout queued at once (monitor first), list-scheduled in order; monitor rollouts not yet
    started when an unsafe monitor result is known are skipped; the decision is taken when the
    result that settles it arrives (see SupervisorCore._choose). Old-format stages (no per-job
    times) fall back to whole rounds of the stage's mean rollout time."""
    if not stages:
        return 0.0
    if any('jobs' not in s for s in stages):
        return sum(math.ceil(s['n'] / workers) * (s['wall_s'] / max(s['n'], 1)) for s in stages)
    mon = [tuple(j) for s in stages if s['stage'] != 'correct' for j in s['jobs']]
    cor = [tuple(j) for s in stages if s['stage'] == 'correct' for j in s['jobs']]
    free = [0.0] * workers
    fin = {'m': [], 'c': []}            # (finish time, consequential)
    for kind, (d, c) in [('m', j) for j in mon] + [('c', j) for j in cor]:
        k = min(range(workers), key=lambda i: free[i])
        st = free[k]
        if kind == 'm' and any(cc and f <= st for f, cc in fin['m']):
            continue                     # monitor already rejected: cancelled before it started
        free[k] = st + d
        fin[kind].append((st + d, c))
    m_bad = [f for f, c in fin['m'] if c]
    if mon and not m_bad:
        return max(f for f, _ in fin['m'])
    t_rej = min(m_bad) if mon else 0.0
    c_bad = [f for f, c in fin['c'] if c]
    if c_bad:
        return max(t_rej, min(c_bad))
    return max(t_rej, max(f for f, _ in fin['c'])) if fin['c'] else t_rej


class SerialPool:
    def map(self, fn, jobs):
        return [fn(j) for j in jobs]


# ── streaming explain (explain_v3.explain, one step at a time) ───────────────
class ExplainStream:
    def __init__(self, det):
        self.det, self.ws = det, det - V.WIN_PRE_S
        S = X.sig()
        self.sv = np.array([S['C'], S['K'], S['Y']])
        self.h_ref = det + 10.0
        self.te = det
        self.side_t = self.side = None
        self.hist, self.last, self.done = [], None, False

    def advance(self, ch, t_avail, ndt_last=None, ndt_silent=False):
        """Run every evidence step te <= t_avail. Returns True if the side was just decided.
        h_ref is alarm + 10 s, or NDT's last stamp once NDT is silent (offline uses the end of the
        NDT record, min(alarm + 10, last NDT time)); the stored fits are re-evaluated against it."""
        if ndt_silent and ndt_last is not None:
            self.h_ref = min(self.det + 10.0, ndt_last)
        new_side = False
        t_max = self.det + V.MAX_EVID_S
        while not self.done and self.te <= min(t_max, t_avail) + 1e-9:
            te = self.te
            fits, N = X.fit_all(ch, self.ws, te, self.det)
            self.te += V.STEP_S
            if fits is None:
                continue
            sel = X.select(fits, N)
            self.last = (te, sel, fits)
            if self.side is None and sel['side_ok']:
                self.side_t, self.side = te, sel['side']
                new_side = True
                if self.side == 'none':
                    self.done = True
                    break
            if self.side is not None and sel['side_ok'] and sel['side'] != 'none':
                eff = X.effect(ch, fits[sel['best']], self.ws, te, [self.h_ref])[0] / self.sv
                self.hist.append((te, sel['best'], fits[sel['best']]))
                old = [h for h in self.hist if h[0] <= te - V.SETTLE_S + 1e-9]
                one_side = {X.SIDE[fits[q]['sensor']] for q in sel['plausible']} == {sel['side']}
                if old and one_side:
                    o = old[-1]
                    eff_o = X.effect(ch, o[2], self.ws, o[0], [self.h_ref])[0] / self.sv
                    if X.SIDE[o[2]['sensor']] == sel['side'] and \
                            np.linalg.norm(eff - eff_o) <= V.SETTLE_REL * np.linalg.norm(eff) + 1.0:
                        self.done = True
        if not self.done and self.te > t_max + 1e-9:
            self.done = True
        return new_side


# ── the core ─────────────────────────────────────────────────────────────────
class SupervisorCore:
    STREAMS = ('est', 'ndt', 'steer', 'imu_f')

    def __init__(self, goal, plant='identified_planned', futures=True, pool=None, log=None, guard=0.0):
        F.LIVE_INFO = True
        F.FUTURES = futures
        TW.use_plant(plant)
        self.goal, self.plant, self.futures, self.guard = goal, plant, futures, guard
        self.key = f'live__{goal}__0'           # framework_eval_v3.live_prof reads the goal from it
        self.pool = pool or SerialPool()
        self.log = log or (lambda ev, d: None)
        self.buf = {k: [] for k in self.STREAMS}
        self.state = 'arming'
        self.t_moving = 0.0
        self.t_last_step = None
        self.det = self.chan = None
        self.xs = None
        self.hold_side = self.t_hold = None
        self.hold_corr = []
        self.track_next = 0.0
        self.decision = None
        self.track_next = None
        self.corr_model = None
        self.seq = 0
        self.timings = []
        self.stages = []
        self.episode = 0
        self._released = False
        self._done_t = None

    # inputs (stamps in seconds, sim time)
    def add(self, stream, row):
        self.buf[stream].append(row)

    def t_avail(self):
        if any(len(self.buf[k]) < 2 for k in self.STREAMS):
            return None
        last = [self.buf[k][-1][0] for k in self.STREAMS]
        return max(min(last), max(last) - SILENT_S)

    def ndt_state(self, ta):
        t_ndt = self.buf['ndt'][-1][0]
        return t_ndt, t_ndt < ta - 1e-9

    def z(self, keep_s=None):
        """Buffers as arrays; keep_s: only the last keep_s seconds (channels are relative and the
        fits start 3 s before the alarm, so older data changes nothing but constants)."""
        z = {}
        for k, v in self.buf.items():
            a = np.array(v, dtype=float)
            if keep_s is not None:
                a = a[a[:, 0] >= self._t0_keep(keep_s)]
            z[k] = a
        z['imu'] = z['imu_f']
        return z

    def _t0_keep(self, keep_s):
        ref = self.det if self.det is not None else self.t_last_step
        return ref - keep_s

    def _cmd(self, t, **kw):
        self.seq += 1
        c = dict(kw, t=round(float(t), 3), seq=self.seq)
        self.log('supervisor_command', c)
        return c

    # main entry: call at ~10 Hz; returns a list of commands
    def step(self):
        ta = self.t_avail()
        if ta is None or (self.t_last_step is not None and ta < self.t_last_step + STEP_S - 1e-9):
            return []
        dt = 0.0 if self.t_last_step is None else ta - self.t_last_step
        self.t_last_step = ta
        if self.state == 'arming':
            v = self.buf['est'][-1][4]
            self.t_moving = self.t_moving + dt if abs(v) > 1.0 else self.t_moving
            if self.t_moving >= ARM_S:
                self.t_arm = ta
                self.state = 'watching'
                self.log('supervisor_armed', {'t': ta})
            return []
        if self._released and self.state in ('done', 'monitoring_steer'):
            if ta >= self._done_t + REARM_S:
                self.log('supervisor_rearm', {'t': ta, 'episode': self.episode + 1})
                self.episode += 1
                self.t_arm, self.state = ta, 'watching'
                self.det = self.chan = self.xs = None
                self.hold_side = self.t_hold = self.decision = None
                self.hold_corr = []
                self._released = False
            return []
        if self.state in ('done', 'stopped', 'monitoring_steer'):
            return []
        if self.state == 'tracking' and ta > self.t_h:
            self.state = 'done'
            return []
        z = self.z(keep_s=90.0)
        ch = XS.channels(z)
        if self.state == 'watching':
            det, chan, _ = XS.detect(ch, self.t_arm + 0.2, ta)
            if det is None:
                return []
            self.det, self.chan = det, chan
            self.t_h = det + E.HORIZON_S
            self.log('supervisor_alarm', {'t': ta, 'det': det, 'channel': chan})
            if chan == 'lost':
                return self._decide_lost(z, ch, ta)
            self.xs = ExplainStream(det)
            self.state = 'explaining'
        out = []
        if self.state == 'explaining':
            if self.hold_side == 'ndt' and F.HOLD_NDT == 'correct' and self.hold_corr and ta >= self.track_next:
                self.track_next = ta + TRACK_EVERY_S
                out += self._track(ch, ta)
            new_side = self.xs.advance(ch, ta, *self.ndt_state(ta))
            if new_side:
                out += self._on_side(z, ch, ta)
                if self.state != 'explaining':
                    return out
            if self.xs.done:
                out += self._decide(z, ch, ta)
            return out
        if self.state == 'tracking' and ta >= self.track_next:
            self.track_next = ta + TRACK_EVERY_S
            out += self._track(ch, ta)
        return out

    # side decided: hold out, early check
    def _on_side(self, z, ch, ta):
        side = self.xs.side
        self.log('supervisor_side', {'t': ta, 'side': side, 'side_t': self.xs.side_t})
        if side in (None, 'none'):
            self._end(ta, 'done', True)
            return []
        if side == 'steer':
            self._end(ta, 'monitoring_steer', True)   # the steering witness is dropped: nothing to actuate
            return [self._cmd(ta, kind='monitor', reason='steering side: not used by localization')]
        self.hold_side, self.t_hold = side, self.xs.side_t + F.ACT_S
        ws = self.det - V.WIN_PRE_S
        w0 = time.time()
        fits0, N0 = X.fit_all(ch, ws, self.xs.side_t, self.det)
        h0, c0 = {}, None
        if fits0 is not None:
            sel0 = X.select(fits0, N0)
            h0, c0 = F.hypotheses(ch, fits0, sel0, ws, self.xs.side_t, side, self.t_h + 1, False, simple=True)
        self.hold_corr = [w for w in (c0 or []) if w] if side == 'ndt' else []
        if side == 'gyro':
            hold = {'gyro': 'subst'}
        elif F.HOLD_NDT == 'correct' and self.hold_corr:
            # act first, verify after: NDT comes back corrected by the estimate at the side decision
            hold = {'ndt': 'correct', **self._table(self.hold_corr[0])}
            self.track_next = ta + TRACK_EVERY_S
        else:
            hold = {'ndt': 'drop'}
        out = [self._cmd(ta, kind='hold', **hold)]
        if h0:
            prof = F.live_prof(self.key, z, self.xs.side_t)
            choice, preds = self._choose(h0, side, self.t_hold, self.t_hold, prof, allow_monitor=False)
            wall = time.time() - w0
            self.timings.append(('early', wall))
            self.log('supervisor_early', {'t': ta, 'choice': choice, 'wall_s': round(wall, 2),
                                          'hyps': sorted(h0), 'preds': preds, 'stages': self.stages})
            if choice == 'stop':
                self.state = 'stopped'
                self.decision = {'choice': 'stop', 'early': True, 't': ta, 'wall_s': wall}
                out.append(self._cmd(ta, kind='stop', stop=True, reason='early check'))
        return out

    # final decision
    def _decide(self, z, ch, ta):
        side_t, side, last = self.xs.side_t, self.xs.side, self.xs.last
        if last is None or side in (None, 'none') or last[1]['side'] == 'none':
            self._end(ta, 'done', True)
            out = []
            if self.hold_side:
                out.append(self._cmd(ta, kind='release', reason='unconfirmed',
                                     **({'gyro': 'pass'} if self.hold_side == 'gyro' else {'ndt': 'pass'})))
            self.decision = {'choice': 'monitor', 'reason': 'unconfirmed', 't': ta}
            return out
        te, sel, fits = last
        ws = self.det - V.WIN_PRE_S
        w0 = time.time()
        hyps, corr = F.hypotheses(ch, fits, sel, ws, te, side, self.t_h + 1, self.futures)
        if not hyps:
            self._end(ta, 'done', True)
            self.decision = {'choice': 'monitor', 'reason': 'no hypotheses', 't': ta}
            return [self._cmd(ta, kind='release', **({'gyro': 'pass'} if side == 'gyro' else {'ndt': 'pass'}))]
        t_r = te + F.ACT_S
        prof = F.live_prof(self.key, z, te)
        choice, preds = self._choose(hyps, side, self.t_hold, t_r, prof)
        wall = time.time() - w0
        self.timings.append(('decide', wall))
        self.decision = {'choice': choice, 'te': te, 't': ta, 'wall_s': wall, 'best': sel['best'],
                         'hyps': sorted(hyps)}
        self.log('supervisor_decision', {'t': ta, 'te': te, 'choice': choice, 'best': sel['best'],
                                         'wall_s': round(wall, 2), 'preds': preds, 'stages': self.stages})
        if choice == 'monitor':
            self._end(ta, 'done', True)
            return [self._cmd(ta, kind='release', **({'gyro': 'pass'} if side == 'gyro' else {'ndt': 'pass'}))]
        if choice == 'stop':
            self.state = 'stopped'
            return [self._cmd(ta, kind='stop', stop=True)]
        if side == 'gyro':
            self._end(ta, 'done', False)              # the gyro stays substituted
            return [self._cmd(ta, kind='correct', gyro='subst')]
        self.corr_model = sel['best']
        self.state = 'tracking'
        self.track_next = ta + TRACK_EVERY_S
        return [self._cmd(ta, kind='correct', ndt='correct', **self._table(corr[0]))]

    def _decide_lost(self, z, ch, ta):
        hyps = {'ndt_lost': [{'kind': 'ndt_lost', 'on': self.det - 0.5, 'off': self.t_h + 1}]}
        w0 = time.time()
        prof = F.live_prof(self.key, z, self.det)
        choice, preds = self._choose(hyps, None, None, self.det + F.ACT_S, prof)
        wall = time.time() - w0
        self.timings.append(('decide', wall))
        self.decision = {'choice': choice, 'te': self.det, 't': ta, 'wall_s': wall, 'best': 'ndt_lost'}
        self.log('supervisor_decision', {'t': ta, 'choice': choice, 'best': 'ndt_lost', 'wall_s': round(wall, 2),
                                         'preds': preds})
        if choice == 'stop':
            self.state = 'stopped'
            return [self._cmd(ta, kind='stop', stop=True, reason='NDT lost')]
        self._end(ta, 'done', True)
        return []

    def _end(self, ta, state, released):
        self.state, self._done_t, self._released = state, ta, released

    def _choose(self, hyps, hold_side, t_hold, t_r, prof, allow_monitor=True):
        """framework_eval_v3.choose's rule: monitor if every hypothesis is safe under monitor, else
        correct if every hypothesis is safe corrected, else stop. Run as early as the answer is
        known: with a concurrent pool (live) the monitor and correct rollouts are all queued at
        once, monitor first, and the decision is taken at the first result that settles it (one
        unsafe monitor rollout rejects monitor; one unsafe correct rollout then means stop); the
        rest are cancelled. Serially (replay) every needed rollout is run and timed, and
        schedule_latency() gives the time the concurrent pool would have taken."""
        g, on, th = self.goal, self.det, self.t_h
        preds = {n: {} for n in hyps}
        mon = 'monitor' if hold_side else 'none'
        mjobs = [(n, (g, F.plan_windows(w, hold_side, t_hold, 'monitor', t_r) if hold_side else w, on, th, prof,
                      max(self.guard, F.GUARD_RELEASE_M))) for n, w in hyps.items()] if allow_monitor else []
        cjobs = [(n, (g, F.plan_windows(w, hold_side, t_hold, 'correct', t_r, w, track=True), on, th, prof,
                      self.guard)) for n, w in hyps.items()]
        if hasattr(self.pool, 'submit'):
            choice, stages = self._run_concurrent(mjobs, cjobs, mon, preds)
        else:
            choice, stages = self._run_serial(mjobs, cjobs, mon, preds)
        self.stages = stages
        return choice, preds

    def _run_serial(self, mjobs, cjobs, mon, preds):
        stages = []

        def stage(name, jobs):
            jt = []
            for n, j in jobs:
                w0 = time.time()
                o = rollout(j)
                jt.append([round(time.time() - w0, 3), bool(o['consequential'])])
                preds[n][name] = o
            stages.append({'stage': name, 'n': len(jobs), 'wall_s': round(sum(d for d, _ in jt), 2), 'jobs': jt})
            return any(c for _, c in jt)
        if mjobs and not stage(mon, mjobs):
            return 'monitor', stages
        return ('stop' if stage('correct', cjobs) else 'correct'), stages

    def _run_concurrent(self, mjobs, cjobs, mon, preds):
        import concurrent.futures as cf
        w0 = time.time()
        futs = {}
        for n, j in mjobs:
            futs[self.pool.submit(rollout, j)] = (mon, n)
        for n, j in cjobs:
            futs[self.pool.submit(rollout, j)] = ('correct', n)
        left = {mon: len(mjobs), 'correct': len(cjobs)}
        bad = {mon: False, 'correct': False}
        done_n = {mon: 0, 'correct': 0}
        pending, choice = set(futs), None
        while pending and choice is None:
            done, pending = cf.wait(pending, return_when=cf.FIRST_COMPLETED)
            for f in done:
                st, n = futs[f]
                o = f.result()
                preds[n][st] = o
                left[st] -= 1
                done_n[st] += 1
                bad[st] = bad[st] or bool(o['consequential'])
            mon_rejected = not mjobs or bad[mon]
            if mjobs and not bad[mon] and left[mon] == 0:
                choice = 'monitor'
            elif mon_rejected and bad['correct']:
                choice = 'stop'
            elif mon_rejected and left['correct'] == 0:
                choice = 'correct'
        for f in pending:
            f.cancel()
        wall = round(time.time() - w0, 2)
        return choice, [{'stage': 'concurrent', 'n': len(futs), 'done': dict(done_n), 'wall_s': wall}]

    def _table(self, w):
        return {'table': {'t': [round(x, 3) for x in w['tg']], 'yaw': [float(x) for x in w['yy']],
                          'lat': [float(x) for x in w['ll']]}, 'rate': [w['sy'], w['sl']]}

    def _track(self, ch, ta):
        ws = self.det - V.WIN_PRE_S
        fits, N = X.fit_all(ch, ws, ta, self.det)
        if fits is None:
            return []
        sel = X.select(fits, N)
        cands = [m for m in fits if m != 'none' and X.SIDE[fits[m]['sensor']] == 'ndt']
        if not cands:
            return []
        best = min(cands, key=lambda m: sel['bic'][m])
        w = F.model_window(ch, fits[best], ws, ta, self.t_h + 1)
        if w is None:
            return []
        return [self._cmd(ta, kind='track', ndt='correct', model=best, **self._table(w))]
