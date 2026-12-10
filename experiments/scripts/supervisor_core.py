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
              relay's correction table updated (the twin assumed a 2 s tracking lag), until the
              horizon; then the last table is held
  RELEASE     (2026-12-09) a held correction is released when the fault goes away, judged by the same
              residuals and band (the nominal floors R1_deg / L1_m) that raised the alarm:
              gyro  the raw gyro's 1 s residual R1 is back inside the band for RELEASE_S while the
                    held error model says the fault would have shown in it (a scale or stuck gyro
                    on a straight road shows nothing, so is not released there);
              NDT   the same rule where the held error shows in the residuals: a heading error
                    moves NDT sideways against its own heading (L1 ~ v sin e_yaw), so while moving
                    L1 is out of the band for as long as the fault lasts (live LiDAR pilot: 0.6-0.9
                    m/s against a 0.14 m band, back inside at the fault's end). A pure lateral step
                    shows only when it changes: its end is a new excursion (a rising edge in R1 or
                    L1), as its onset was; END_EVID_S after it the error model is fitted on that
                    window, and the held error is released when every held component larger than
                    the band is cancelled by the change (to within the band or 30 %). A change that
                    does not cancel it is logged and ignored: re-sizing a held correction is a new
                    fault, outside v3. Excursions within CMD_GUARD_S of a correction command are
                    ignored (the switch to corrected clouds glitches one NDT sample).
              MONITOR (2026-12-10): a monitor verdict while a hold is in place does not release it;
              the hold continues as a correction from the best model until the rule above says
              the fault has gone (supervisor_monitor_hold). Fault detected -> correct; fault gone
              -> release; the twin decides whether correcting is enough (else stop).
              A release re-arms the detector REARM_S later. Before 2026-12-09 nothing was released:
              the live LiDAR pilot kept correcting clean clouds by 5 deg after the fault ended.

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
REARM_RELEASE_S = 2.0   # after a release the detector re-arms this soon, for every fault: long enough
                        # that the release's own effects have left the 1 s residual window and the
                        # fault is confirmed gone (live LiDAR pilot 2: at 1 s NDT's jump back on the
                        # clean clouds raised an alarm and an 8 s spurious correction), short enough
                        # that a fault coming back is caught (was REARM_S = 10 s: the gyro bias
                        # returned before it)
RELEASE_S = 2.0         # gyro: residual inside the band this long (and the fault observable) -> release
END_EVID_S = 3.0        # NDT: evidence after an end excursion before the change is fitted
END_GUARD_S = 2.0       # NDT: excursions this soon after the onset belong to the onset
CMD_GUARD_S = 2.0       # NDT: ignore excursions this soon after a correction command
RECENT_S = 40.0         # data kept for the release checks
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
    if not np.any(np.asarray(L['t']) >= onset):
        if len(L['margin']) and float(np.min(L['margin'])) < 0:
            # (2026-12-10) the twin left the road while replaying the drive BEFORE the fault window
            # (live imu_stuck goal_007 t3: the 0.08 m guard and the live estimate's start; the sim
            # stops 2 s after a departure): the twin cannot judge this episode. Not 'no
            # consequence': _choose counts it as unsafe for monitor and as no evidence against
            # correct (consequential None).
            return {'consequential': None, 'departure_s': None, 'lane_exit_s': None, 'peak_dev_m': None,
                    'peak_psi_deg': None, 'empty': True, 'twin_failed': True}
        # the twin reached the end of the route before the window starts (an episode at the very end
        # of a drive): no future left to put at risk
        return {'consequential': False, 'departure_s': None, 'lane_exit_s': None, 'peak_dev_m': None,
                'peak_psi_deg': None, 'empty': True}
    s = P.summarize_series(L['t'], L['psi'], L['lat_err'], L['tlat'], L['margin'],
                           L['t'][L['ndt'] > 0.5], onset, t_end)
    return {'consequential': bool(s['departure'] or s['lane_exit']), 'departure_s': s['departure_s'],
            'lane_exit_s': s['lane_exit_s'], 'peak_dev_m': s['peak_dev_m'], 'peak_psi_deg': s['peak_psi_deg']}


def _unsafe(o, monitor_stage, name=''):
    """A rollout's verdict for _choose. consequential None = the twin could not judge (it left the
    road before the fault window): unsafe for monitor (no evidence the fault is harmless), not
    unsafe for correct (no evidence the correction fails, so it does not escalate to stop).
    STOP NEEDS EVIDENCE (2026-12-10): a future ('fut:*', the best model extended at its recent
    rate for the whole horizon) can reject monitor but never escalates to stop; only a model the
    data supports (the BIC-plausible set) can. Live LiDAR yaw_all_50 goal_012 t1: 3.3 s after a 5
    deg step the spline's end slope was 1.9 deg/s; 'up' extended it to +108 deg at 60 s, its
    tracked correction drifted 1.22 m, and the car was stopped while every fitted model's
    correction stayed within 0.2 m."""
    c = o['consequential']
    if c is None:
        return bool(monitor_stage)
    if not monitor_stage and str(name).startswith('fut:'):
        return False
    return bool(c)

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
        self.emit = None            # live node: publish a command immediately (the hold, act first)
        self.held = None            # NDT: the correction command in force
        self.held_gyro = None       # gyro: the fitted error model behind the substitute
        self.watch_from = None
        self.end_det = None
        self.obs_since = None
        self._fault_gone = False
        self._lost_wait, self._ndt_back = False, None
        self._stopped = False       # a stop is in force (cleared by the release)
        self._frozen = False

    # inputs (stamps in seconds, sim time)
    def add(self, stream, row):
        self.buf[stream].append(row)

    def t_avail(self):
        if any(len(self.buf[k]) < 2 for k in self.STREAMS):
            return None
        last = [self.buf[k][-1][0] for k in self.STREAMS]
        return max(min(last), max(last) - SILENT_S)

    def _open_ndt_gap(self, ta):
        """Reference lost while NDT is still silent (2026-12-10). E.lost_alarms finds a gap between
        two NDT stamps, so live a total outage was seen only when NDT returned (range_all_08: every
        alarm 60 s late). Same rule, same alarm time (last NDT stamp + lost_s, car moving), without
        waiting for the gap's end."""
        t_ndt = self.buf['ndt'][-1][0]
        t_a = t_ndt + E.floors()['lost_s']
        if ta < t_a or t_a < self.t_arm + 0.2:
            return None
        v = [r[4] for r in self.buf['est'] if r[0] <= t_a + 1e-9]
        return float(t_a) if v and abs(v[-1]) > 1.0 else None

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
        if c.get('ndt') is not None and c.get('kind') not in ('track', 'freeze'):
            # (a freeze holds the level already applied: the clouds do not change, no glitch; it
            # fires at the horizon, which the 60 s LiDAR schedules end on, so it must not mask that end)
            # the switch to (or between) corrected clouds glitches the residuals for ~1 s. Guard from
            # the data time at which the command is ISSUED: live, data keep arriving while the
            # decision's rollouts run, so a decision taken at data time t goes out seconds later
            # (2026-12-10, live LiDAR yaw_all_50 goal_012 t1: decision 3.3 s, the guard from t had
            # expired, the switch read as an error change and froze tracking 3 s after the start).
            # In the serial replay no data arrive meanwhile, so this is t.
            t_now = self.t_avail()
            t_iss = max(float(t), t_now if t_now is not None else float(t))
            self.watch_from = max(self.watch_from or 0.0, t_iss + CMD_GUARD_S)
        if self.emit is not None and c.get('kind') == 'hold':
            self.emit(c)                 # act first: publish now, before the early check runs
            c = dict(c, emitted=True)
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
        if self._released and self.state in ('done', 'monitoring_steer') and self._lost_wait:
            t_ndt = self.buf['ndt'][-1][0]
            if ta - t_ndt > SILENT_S:
                self._ndt_back = None                # still lost (or lost again)
            elif self._ndt_back is None:
                self._ndt_back = t_ndt
            rearm_at = None if self._ndt_back is None else self._ndt_back + REARM_RELEASE_S
        else:
            rearm_at = None if self._done_t is None else \
                self._done_t + (REARM_RELEASE_S if self._fault_gone else REARM_S)
        if self._released and self.state in ('done', 'monitoring_steer'):
            if rearm_at is not None and ta >= rearm_at:
                self.log('supervisor_rearm', {'t': ta, 'episode': self.episode + 1})
                self.episode += 1
                self.t_arm, self.state = ta, 'watching'
                self.det = self.chan = self.xs = None
                self.hold_side = self.t_hold = self.decision = None
                self.hold_corr = []
                self.held = self.held_gyro = self.watch_from = self.end_det = self.obs_since = None
                self._fault_gone = False
                self._lost_wait, self._ndt_back = False, None
                self._stopped = False
                self._frozen = False
                self._released = False
            return []
        if self.state == 'stopped':
            return self._watch_end(ta)    # stop and recover: released (stop cleared) when the fault ends
        if self.state in ('done', 'monitoring_steer'):
            return []
        if self.state == 'tracking' and ta > self.t_h:
            return self._freeze(ta, 'horizon')   # keep the last level, keep watching for the fault's end
        if self.state == 'holding':
            return self._watch_end(ta)
        z = self.z(keep_s=90.0)
        ch = XS.channels(z)
        if self.state == 'watching':
            det, chan, _ = XS.detect(ch, self.t_arm + 0.2, ta)
            g = self._open_ndt_gap(ta)
            if g is not None and (det is None or g < det):
                det, chan = g, 'lost'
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
        if self.state == 'tracking':
            out += self._watch_end(ta)
            if self.state == 'tracking' and self.end_det is None and ta >= self.track_next:
                self.track_next = ta + TRACK_EVERY_S
                out += self._track(ch, ta)
        return out

    # ── release: has the fault gone away? ─────────────────────────────────
    def _recent(self, ta):
        z = {}
        for k, v in self.buf.items():
            a = np.array(v, dtype=float)
            z[k] = a[a[:, 0] >= ta - RECENT_S]
        z['imu'] = z['imu_f']
        return z

    def _release(self, ta, reason, **info):
        side = self.hold_side
        stopped = self._stopped
        self.log('supervisor_release', {'t': ta, 'side': side, 'reason': reason, 'clear_stop': stopped, **info})
        self._end(ta, 'done', True)
        self._fault_gone = True
        self._stopped = False
        return [self._cmd(ta, kind='release', reason=reason, **({'clear_stop': True} if stopped else {}),
                          **({'gyro': 'pass'} if side == 'gyro' else {'ndt': 'pass'}))]

    def _watch_end(self, ta):
        self.watch_from = max(self.watch_from or 0.0, self.det + END_GUARD_S)
        if ta < self.watch_from + 0.5:
            return []
        zr = self._recent(ta)
        if any(len(zr[k]) < 10 for k in self.STREAMS):
            return []                    # a stream silent (e.g. NDT lost): nothing to judge release on
        ch = XS.channels(zr)
        s, Fl = ch['s'], E.floors()
        t = s['t']
        if len(t) < 10:
            return []
        if self.hold_side == 'gyro':
            m = t >= max(ta - RELEASE_S, self.watch_from, t[0] + 2.5)
            if m.sum() < 5 or t[m][0] > ta - 0.8 * RELEASE_S:
                return []
            inband = bool(np.all(np.abs(s['R1'][m]) <= Fl['R1_deg']))
            # a frozen gyro agrees with NDT whenever the true rate equals the frozen value (a
            # straight): back in the band only counts if the raw gyro is alive (release check: a
            # stuck gyro released after 3 s)
            g = zr['imu_f']
            gw = g[g[:, 0] >= t[m][0], 1]
            # stuck: exactly constant (sd ~1e-19 in every imu_stuck trial); a healthy gyro at a
            # standstill still varies (~1e-6 rad/s), so the line is 0.1 x the frozen floor (5.5e-8)
            if len(gw) < 10 or float(np.std(gw)) < 0.1 * Fl['frozen_sd']:
                return []
            if not inband:
                self.obs_since = None
                return []
            # would the held fault have shown in this window? (predicted 1 s residual)
            f = self.held_gyro
            if f is not None and f['terms'] != 'spline':
                d = dict(zip(f['terms'], f['theta']))
                tt = np.minimum(t[m], ta) - f['tau']
                eg = d.get('b', 0.0) + d.get('d', 0.0) * tt + d.get('c', 0.0) * s['w_ndt'][m]
                if np.degrees(np.abs(eg)).max() < 2 * Fl['R1_deg']:
                    return []          # unobservable here (e.g. a scale fault on a straight)
            return self._release(ta, 'gyro residual back inside the band', window_s=RELEASE_S)
        if self.held is None:
            # NDT held out (dropped), no correction: release when its residuals are back in the band
            m = t >= max(ta - RELEASE_S, self.watch_from, t[0] + 2.5)
            if m.sum() >= 5 and t[m][0] <= ta - 0.8 * RELEASE_S and \
                    np.all(np.abs(s['R1'][m]) <= Fl['R1_deg']) and np.all(np.abs(s['L1'][m]) <= Fl['L1_m']):
                return self._release(ta, 'held-out NDT residuals back inside the band')
            return []
        # NDT (a): residuals inside the band while the held heading error would show in L1
        m = t >= max(ta - RELEASE_S, self.watch_from, t[0] + 2.5)
        if self.end_det is None and m.sum() >= 5 and t[m][0] <= ta - 0.8 * RELEASE_S:
            hy, hl = self._held_at(ta)
            l1_pred = s['v'][m] * abs(math.sin(hy))          # m per 1 s
            inband = bool(np.all(np.abs(s['R1'][m]) <= Fl['R1_deg']) and np.all(np.abs(s['L1'][m]) <= Fl['L1_m']))
            if inband and l1_pred.min() > 2 * Fl['L1_m']:
                return self._release(ta, 'NDT residuals back inside the band', held=[hy, hl],
                                     l1_pred_min=float(l1_pred.min()))
        # NDT (b): a new excursion (a rising edge in either residual) after the onset's
        ok = t >= max(self.watch_from, t[0] + 2.5)       # residuals with their full history in the window
        if self.end_det is None:
            i = []
            for hit in (np.abs(s['R1']) > Fl['R1_deg'], np.abs(s['L1']) > Fl['L1_m']):
                i += list(np.flatnonzero(hit[1:] & ~hit[:-1] & ok[1:]) + 1)
            if len(i):
                i = [min(i)]
                self.end_det = float(t[i[0]])
                self.log('supervisor_change', {'t': ta, 'det': self.end_det})
            return []
        if ta < self.end_det + END_EVID_S:
            return []
        ws = self.end_det - V.WIN_PRE_S
        fits, N = X.fit_all(ch, ws, ta, self.end_det)
        end_det, self.end_det, self.watch_from = self.end_det, None, ta
        if fits is None:
            return []
        sel = X.select(fits, N)
        cands = [m for m in fits if m != 'none' and X.SIDE[fits[m]['sensor']] == 'ndt']
        if not cands or X.SIDE[fits[sel['best']]['sensor']] != 'ndt':
            self.log('supervisor_change_ignored', {'t': ta, 'det': end_det, 'best': sel['best']})
            return []
        best = min(cands, key=lambda m: sel['bic'][m])
        w = F.model_window(ch, fits[best], ws, ta, ta + 1)
        if w is None:
            return []
        dy, dl = float(w['yy'][-1]), float(w['ll'][-1])
        hy, hl = self._held_at(end_det)
        ny, nl = hy + dy, hl + dl
        info = {'det': end_det, 'model': best, 'held': [hy, hl], 'change': [dy, dl], 'new': [ny, nl]}
        sig_y = abs(math.degrees(hy)) > Fl['R1_deg']
        sig_l = abs(hl) > Fl['L1_m']
        # cancels = back toward zero by at least half the held size (the tracked level can be off:
        # release check, lateral 1 m shift held as -0.49 m, change at the fault's end +1.04 m)
        ok_y = abs(math.degrees(ny)) <= Fl['R1_deg'] or (dy * hy < 0 and abs(dy) >= 0.5 * abs(hy))
        ok_l = abs(nl) <= Fl['L1_m'] or (dl * hl < 0 and abs(dl) >= 0.5 * abs(hl))
        if (sig_y or sig_l) and (ok_y or not sig_y) and (ok_l or not sig_l):
            return self._release(ta, 'NDT error change cancels the held error', **info)
        self.log('supervisor_change_ignored', {'t': ta, **info})
        # the error changed in a way that does not end it: data from here on no longer fit the
        # onset's single-change model, so tracking stops at the level held before the change
        return self._freeze(end_det, 'change not explained')

    def _freeze(self, ta, why):
        """Stop tracking: hold the current NDT correction constant (rate 0), so neither a refit on
        data spanning a change nor the relay's extrapolation of the last rate can move it."""
        self.state = 'holding'
        if self.held is None or self._frozen:
            return []
        y, l = self._held_at(ta)
        self._frozen = True
        cmd = self._cmd(ta, kind='freeze', ndt='correct', reason=why,
                        table={'t': [round(ta - 0.1, 3), round(ta, 3)], 'yaw': [y, y], 'lat': [l, l]}, rate=[0.0, 0.0])
        self.held = cmd
        return [cmd]

    def _held_at(self, tq):
        c = self.held
        if c is None or 'table' not in c:
            return 0.0, 0.0
        tb = c['table']
        tt = np.asarray(tb['t'], float)
        y = float(np.interp(tq, tt, tb['yaw']))
        l = float(np.interp(tq, tt, tb['lat']))
        if tq > tt[-1]:
            r = c.get('rate') or [0.0, 0.0]
            y += r[0] * (tq - tt[-1])
            l += r[1] * (tq - tt[-1])
        return y, l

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
        if hold.get('ndt') == 'correct':
            self.held = out[0]
        if h0:
            prof = F.live_prof(self.key, z, self.xs.side_t)
            choice, preds = self._choose(h0, side, self.t_hold, self.t_hold, prof, allow_monitor=False)
            wall = time.time() - w0
            self.timings.append(('early', wall))
            self.log('supervisor_early', {'t': ta, 'choice': choice, 'wall_s': round(wall, 2),
                                          'hyps': sorted(h0), 'preds': preds, 'stages': self.stages})
            if choice == 'stop':
                self.decision = {'choice': 'stop', 'early': True, 't': ta, 'wall_s': wall}
                out += self._stop(ta, side, fits0.get(sel0['best']), reason='early check')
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
        mon = ''
        if choice == 'monitor':
            if not self.hold_side:
                self._end(ta, 'done', True)
                return [self._cmd(ta, kind='release', **({'gyro': 'pass'} if side == 'gyro' else {'ndt': 'pass'}))]
            # MONITOR-HOLD (2026-12-10): a hold is released only on evidence that the fault has gone
            # (the release rule), never on a no-consequence verdict: the twin judges only the models
            # the data supports so far, and a scale / stuck gyro is not identifiable before a turn
            # (live imu_scale goal_012 t3: no scale fit at the decision, released mid-turn, the EKF
            # lost 21 deg, the car stuck). The hold continues as a correction from the best model;
            # the twin's verdict stays in supervisor_decision.
            mon = 'monitor: held until the fault clears'
            self.log('supervisor_monitor_hold', {'t': ta, 'side': side, 'best': sel['best']})
        if choice == 'stop':
            return self._stop(ta, side, fits.get(sel['best']))
        if side == 'gyro':
            # the gyro stays substituted until its residual is back inside the band (_watch_end)
            fb = fits.get(sel['best'])
            self.held_gyro = fb if fb is not None and fb['sensor'] == 'gyro' else None
            self.state, self.watch_from = 'holding', ta
            return [self._cmd(ta, kind='correct', gyro='subst', **({'reason': mon} if mon else {}))]
        self.corr_model = sel['best']
        if not corr or corr[0] is None:
            # 'correct' chosen but no correction window from the model: hold NDT out instead and
            # release when its residuals are back inside the band (2026-12-09; crashed the step before)
            self.log('supervisor_no_correction', {'t': ta, 'best': sel['best']})
            self.state, self.held = 'holding', None
            return [self._cmd(ta, kind='correct', ndt='drop', reason=mon or 'no correction model')]
        self.state = 'tracking'
        self.track_next = ta + TRACK_EVERY_S
        cmd = self._cmd(ta, kind='correct', ndt='correct', **self._table(corr[0]), **({'reason': mon} if mon else {}))
        self.held = cmd
        return [cmd]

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
            return self._stop(ta, None, None, reason='NDT lost')
        # no action for the outage itself: watch again as soon as NDT is back (REARM_RELEASE_S after
        # its return), not REARM_S. A LiDAR fault often shows first as a short NDT loss, then as an
        # NDT error once NDT re-converges on the faulty clouds (live yaw_top_50 goal_007: lost at
        # 1.6 s, re-armed at 11.6 s by REARM_S, road-edge departure at ~6 s in all 3 trials).
        self._lost_wait, self._ndt_back = True, None
        self._end(ta, 'done', True)
        return []

    def _stop(self, ta, side, fb, reason=None):
        """STOP AND RECOVER (2026-12-10): the stop is held while the hold stays in force, and
        released by the same release rule as a correction: when the fault is seen to have gone the
        hold is released and the emergency stop cleared ('clear_stop' on the release command), so
        the vehicle drives on. The NDT correction is frozen at its current level first (the relay
        would otherwise extrapolate the last tracking rate for the whole stop). A fault whose end
        cannot be seen at a standstill (a stuck / scale gyro) keeps the vehicle stopped."""
        out = []
        self._stopped = True
        if side == 'gyro':
            self.held_gyro = fb if fb is not None and fb['sensor'] == 'gyro' else None
        elif side == 'ndt' and self.held is not None:
            out += self._freeze(ta, 'stop')
        out.append(self._cmd(ta, kind='stop', stop=True, **({'reason': reason} if reason else {})))
        self.state = 'stopped'
        self.watch_from = max(self.watch_from or 0.0, ta)
        return out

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
                jt.append([round(time.time() - w0, 3), _unsafe(o, name == mon, n)])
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
                bad[st] = bad[st] or _unsafe(o, st == mon, n)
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
        cmd = self._cmd(ta, kind='track', ndt='correct', model=best, **self._table(w))
        self.held = cmd
        return [cmd]
