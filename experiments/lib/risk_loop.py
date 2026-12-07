"""Risk loop core: continuous prediction -> least disruptive safe response (2026-12-07).

Risk-to-response instead of fault-to-response: every cycle (default 0.5 s) the loop predicts
the ego and the other road users over a short horizon (default 8 s, about what Autoware itself
plans: its trajectory is ~35 m + 5 s x speed long) for each candidate response, and picks the
least disruptive response whose futures all keep a safe gap. "Follow Autoware" is the first
rung; the loop overrides only when that one is predicted unsafe. Sensor-fault hypotheses
(framework v3) enter later as extra ego-state hypotheses; this core is the fault-free case.

Pure numpy, no ROS. Inputs per cycle (offline: experiments/analysis/scene_cache + plan_cache):
  ego    (x, y, yaw, v) at time t              rear-axle point (base_link), map frame
  plan   Autoware's /planning/trajectory: xy (S, 2) every 1 m, v (S,), yaw (S,)
  agents (n, 9) [x, y, yaw, v, label, length, width, ...] perceived objects at t, and
         Autoware's own prediction for each (n, 16, 2) at 0.5 s steps (map_based_prediction).
         No separate scene model: Autoware's scene estimate is the I/O, perturbed by hypotheses.

Candidate responses (least -> most disruptive), all longitudinal along Autoware's path, i.e. what
Autoware's existing levers can do (velocity limit topic, gate emergency); lateral options come
with the trajectory relay:
  follow        Autoware's plan as is
  cap_d<k>      speed cap at (current speed - k) m/s, reached at <= CAP_DECEL (1.0 m/s^2)
  stop          comfortable stop: velocity limit 0 at <= 1.0 m/s^2 (jerk-limited smoother)
  estop         gate external emergency: -2.4 m/s^2 within 0.1 s (findings §5, interfaces)
Each response starts after LATENCY_S (decision + actuation). Every future ends with a terminal
tail: after the horizon the ego brakes at 1.0 m/s^2 to a stop while the agents keep their last
velocity, so "cap now, crash after the horizon" is not judged safe (a receding-horizon
recoverability condition).

Hypotheses for the other road users (each car, the plausible set):
  aw        Autoware's predicted path at Autoware's predicted speed
  cv        constant velocity along the current heading (a prediction that lags a manoeuvre)
  brake     along Autoware's path, braking at BRAKE_MPS2 to a stop (only vehicles ahead of the
            ego, roughly same direction)
  react     a vehicle behind the ego in the same direction follows Autoware's prediction, and
            REACT_S after the ego starts braking harder than 0.5 m/s^2 brakes at up to
            REAR_BRAKE_MPS2 to not exceed the ego's speed (rear-end risk of a hard stop)
Risk of a response = the smallest footprint gap over the horizon over all agents and the
hypotheses in the set. Safe = gap >= GAP_MIN_M. The gap is a separating-axis lower bound of the
true box distance (conservative at corners).

Choice with hysteresis: override only after `on_cycles` consecutive cycles in which "follow" is
unsafe AND some response helps (is safe, or beats follow by improve_m); release after
`off_cycles` cycles without that. If no response is safe, the one with the largest gap, if it
gains improve_m over following Autoware.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

DT = 0.1
EGO_L, EGO_W, EGO_REAR = 4.89, 1.90, 1.1          # awsim_labs_vehicle_description
VEHICLE_LABELS = (1, 2, 3, 4, 5, 6)
PLAN_MAX_OFFSET_M = 3.0               # car truck bus trailer motorcycle bicycle


@dataclass
class Params:
    horizon_s: float = 8.0
    latency_s: float = 0.3
    gap_min_m: float = 0.3
    hypotheses: Tuple[str, ...] = ('aw', 'cv', 'react')
    brake_mps2: float = 4.0
    react_s: float = 1.0
    rear_brake_mps2: float = 4.0
    cap_decel: float = 1.0
    stop_decel: float = 1.0
    estop_decel: float = 2.4
    accel_max: float = 1.0
    track_decel_max: float = 2.5          # Autoware's own limit when following its plan
    caps: Tuple[float, ...] = (2.0, 4.0)  # cap_d<k>: current speed - k
    agent_range_m: float = 80.0
    tail: bool = True                     # terminal can-still-stop tail after the horizon
    tail_decel: float = 1.0
    improve_m: float = 0.5                # an unsafe-anyway override must gain at least this
    on_cycles: int = 2
    off_cycles: int = 2

    def actions(self) -> List[str]:
        return ['follow'] + [f'cap_d{int(k)}' for k in self.caps] + ['stop', 'estop']


# ── geometry ──────────────────────────────────────────────────────────────────────────

def _boxes(x, y, yaw, length, width, rear=None):
    """Corners (..., 4, 2). rear None = centred box, else (x, y) is the rear axle."""
    c, s = np.cos(yaw), np.sin(yaw)
    if rear is None:
        lo, hi = -length / 2, length / 2
    else:
        lo, hi = -rear, length - rear
    u = np.stack([hi, hi, lo, lo], -1) * np.ones_like(np.asarray(x))[..., None]
    v = np.stack([width / 2, -width / 2, -width / 2, width / 2], -1) * np.ones_like(np.asarray(x))[..., None]
    X = np.asarray(x)[..., None] + c[..., None] * u - s[..., None] * v
    Y = np.asarray(y)[..., None] + s[..., None] * u + c[..., None] * v
    return np.stack([X, Y], -1)


def sat_gap(A, B):
    """Separating-axis gap between box arrays A, B (..., 4, 2): max over the 4 edge normals of
    the projection separation; <= 0 means overlap. A lower bound of the true distance."""
    best = None
    for P in (A, B):
        for i in (0, 1):
            e = P[..., i + 1, :] - P[..., i, :]
            n = np.stack([-e[..., 1], e[..., 0]], -1)
            n = n / np.linalg.norm(n, axis=-1, keepdims=True)
            pa = np.einsum('...kj,...j->...k', A, n)
            pb = np.einsum('...kj,...j->...k', B, n)
            sep = np.maximum(pb.min(-1) - pa.max(-1), pa.min(-1) - pb.max(-1))
            best = sep if best is None else np.maximum(best, sep)
    return best


# ── ego futures ───────────────────────────────────────────────────────────────────────

class PlanPath:
    """Autoware's path from the ego onward, extended straight past its end."""

    def __init__(self, xy, yaw, v, n, ego_xy):
        n = int(n)
        if n < 2:
            raise ValueError('plan too short')
        xy, yaw, v = xy[:n], yaw[:n], v[:n]
        dist = np.hypot(xy[:, 0] - ego_xy[0], xy[:, 1] - ego_xy[1])
        i = int(np.argmin(dist))
        if dist[i] > PLAN_MAX_OFFSET_M:
            raise ValueError(f'plan does not pass the ego ({dist[i]:.1f} m): stale or other route')
        self.xy, self.yaw, self.v = xy[i:], yaw[i:], v[i:]
        if len(self.xy) < 2:
            self.xy, self.yaw, self.v = xy[-2:], yaw[-2:], v[-2:]
        self.s = np.r_[0, np.cumsum(np.hypot(*np.diff(self.xy, axis=0).T))]
        self.end_v = float(self.v[-1])

    def at(self, s):
        s = np.asarray(s, float)
        L = self.s[-1]
        sc = np.clip(s, 0, L)
        x = np.interp(sc, self.s, self.xy[:, 0])
        y = np.interp(sc, self.s, self.xy[:, 1])
        yaw = np.interp(sc, self.s, np.unwrap(self.yaw))
        ext = np.maximum(s - L, 0)
        x = x + ext * np.cos(self.yaw[-1])
        y = y + ext * np.sin(self.yaw[-1])
        return x, y, yaw

    def v_plan(self, s):
        return np.where(np.asarray(s) <= self.s[-1], np.interp(s, self.s, self.v), self.end_v)


def ego_futures(path: PlanPath, v0: float, p: Params):
    """Speed and position along the plan for every response. Returns dict action ->
    (T, 4) [x, y, yaw, v] at DT steps, t = DT .. horizon."""
    acts = p.actions()
    T = int(round(p.horizon_s / DT))
    na = len(acts)
    s = np.zeros(na)
    v = np.full(na, max(v0, 0.0))
    caps = np.full(na, np.inf)
    dec = np.full(na, p.track_decel_max)
    for k, a in enumerate(acts):
        if a.startswith('cap_d'):
            caps[k] = max(v0 - float(a[5:]), 0.0)
            dec[k] = p.cap_decel
        elif a == 'stop':
            caps[k], dec[k] = 0.0, p.stop_decel
        elif a == 'estop':
            caps[k], dec[k] = 0.0, p.estop_decel
    out = np.zeros((na, T, 2))
    for i in range(T):
        t = (i + 1) * DT
        # look-ahead of ~1 s on the plan's speed (Autoware decelerates ahead of its stops)
        vref = path.v_plan(s + np.maximum(v, 1.0) * 1.0)
        active = t > p.latency_s
        vtgt = np.where(active, np.minimum(vref, caps), vref)
        # an active cap / stop brakes at its own rate; otherwise Autoware's plan (up to its limit)
        dmax = np.where(active & (caps < np.inf), np.maximum(dec, 0.0), p.track_decel_max)
        # but the plan's own stops still apply under a cap (min of the two targets): allow the
        # plan's rate when the plan asks for more than the cap does
        dmax = np.where(active & (vref < caps), p.track_decel_max, dmax)
        dv = np.clip(vtgt - v, -dmax * DT, p.accel_max * DT)
        vn = np.maximum(v + dv, 0.0)
        s = s + 0.5 * (v + vn) * DT
        v = vn
        out[:, i, 0], out[:, i, 1] = s, v
    # terminal "can still stop" tail: after the horizon every response brakes at the
    # comfortable rate to a stop, so a collision that a short horizon would hide (cap now,
    # crash at 9 s) still counts. Agents continue at their last velocity during the tail.
    n_tail = int(math.ceil(max(float(v.max()), 0.0) / max(p.tail_decel, 0.1) / DT)) + 1 if p.tail else 0
    tail = np.zeros((na, n_tail, 2))
    for i in range(n_tail):
        vn = np.maximum(v - p.tail_decel * DT, 0.0)
        s = s + 0.5 * (v + vn) * DT
        v = vn
        tail[:, i, 0], tail[:, i, 1] = s, v
    out = np.concatenate([out, tail], axis=1)
    res = {}
    for k, a in enumerate(acts):
        x, y, yaw = path.at(out[k, :, 0])
        res[a] = np.stack([x, y, yaw, out[k, :, 1]], -1)
    return res


# ── agent futures ─────────────────────────────────────────────────────────────────────

def _polyline_at(xy, s_query):
    seg = np.hypot(*np.diff(xy, axis=0).T)
    s = np.r_[0, np.cumsum(seg)]
    sq = np.clip(s_query, 0, s[-1])
    x = np.interp(sq, s, xy[:, 0])
    y = np.interp(sq, s, xy[:, 1])
    h = np.arctan2(np.diff(xy[:, 1]), np.diff(xy[:, 0])) if len(xy) > 1 else np.zeros(1)
    mid = s[:-1] + seg / 2 if len(seg) else np.zeros(1)
    yaw = np.interp(sq, mid, np.unwrap(h)) if len(seg) else np.zeros_like(sq)
    ext = np.maximum(s_query - s[-1], 0)
    x = x + ext * np.cos(h[-1])
    y = y + ext * np.sin(h[-1])
    return x, y, yaw


def agent_paths(agent, pred, T):
    """Autoware's predicted path (0.5 s steps) as a polyline starting at the agent, and its
    implied speed profile resampled at DT."""
    x0, y0, yaw0, v0 = agent[:4]
    P = np.vstack([[x0, y0], pred[~np.isnan(pred[:, 0])]])
    if len(P) < 2 or np.hypot(*(P[-1] - P[0])) < 0.2:
        # stationary or no prediction: hold position along heading
        P = np.array([[x0, y0], [x0 + math.cos(yaw0), y0 + math.sin(yaw0)]])
        s_aw = np.zeros(T)
        return P, s_aw
    seg = np.hypot(*np.diff(P, axis=0).T)
    s_nodes = np.r_[0, np.cumsum(seg)]
    t_nodes = np.arange(len(P)) * 0.5
    tq = (np.arange(T) + 1) * DT
    s_aw = np.interp(tq, t_nodes, s_nodes, right=np.nan)
    last_v = seg[-1] / 0.5 if len(seg) else 0.0
    nan = np.isnan(s_aw)
    s_aw[nan] = s_nodes[-1] + last_v * (tq[nan] - t_nodes[-1])
    return P, s_aw


@dataclass
class AgentFuture:
    idx: int
    hyp: str
    traj: np.ndarray            # (T, 3) or (n_actions, T, 3) for 'react'
    per_action: bool = False
    tail_ok: bool = True        # checked in the terminal tail too (stationary, or same-direction ahead)


def agent_futures(agents, preds, ego_xy, ego_yaw, ego_v, ego_fut: Dict[str, np.ndarray], p: Params):
    T = next(iter(ego_fut.values())).shape[0]        # horizon + terminal tail
    tq = (np.arange(T) + 1) * DT
    out: List[AgentFuture] = []
    acts = p.actions()
    for i, a in enumerate(agents):
        x0, y0, yaw0, v0 = a[:4]
        rel = np.array([x0 - ego_xy[0], y0 - ego_xy[1]])
        if np.hypot(*rel) > p.agent_range_m:
            continue
        lon = rel[0] * math.cos(ego_yaw) + rel[1] * math.sin(ego_yaw)
        dh = abs((yaw0 - ego_yaw + math.pi) % (2 * math.pi) - math.pi)
        same_dir = dh < math.radians(45)
        P, s_aw = agent_paths(a, preds[i], T)
        is_vehicle = int(a[4]) in VEHICLE_LABELS
        behind = is_vehicle and same_dir and lon < 0 and v0 > 0.5
        tail_ok = v0 < 0.5 or (same_dir and lon > 0)
        n0 = len(out)
        if behind and 'react' in p.hypotheses:
            # a follower reacts to the ego: only the 'react' hypothesis (a non-reacting follower
            # would make every brake a rear-end collision)
            pass
        elif 'aw' in p.hypotheses:
            x, y, yaw = _polyline_at(P, s_aw)
            out.append(AgentFuture(i, 'aw', np.stack([x, y, yaw], -1)))
        if 'cv' in p.hypotheses and not (behind and 'react' in p.hypotheses):
            d = v0 * tq
            out.append(AgentFuture(i, 'cv', np.stack([x0 + d * math.cos(yaw0), y0 + d * math.sin(yaw0),
                                                      np.full(T, yaw0)], -1)))
        if 'brake' in p.hypotheses and is_vehicle and same_dir and lon > 0 and v0 > 0.5:
            tb = v0 / p.brake_mps2
            sb = np.where(tq < tb, v0 * tq - 0.5 * p.brake_mps2 * tq ** 2, v0 * tb / 2)
            x, y, yaw = _polyline_at(P, sb)
            out.append(AgentFuture(i, 'brake', np.stack([x, y, yaw], -1)))
        if 'react' in p.hypotheses and is_vehicle and same_dir and lon < 0 and v0 > 0.5:
            trajs = np.zeros((len(acts), T, 3))
            for k, an in enumerate(acts):
                ve = ego_fut[an][:, 3]
                ae = np.diff(np.r_[ego_v, ve]) / DT
                hard = np.where(ae < -0.5)[0]
                # reaction starts react_s after the ego is (or becomes) slower than the follower:
                # it reacts to a stopped / slow ego ahead as well as to the ego braking
                slower = np.where(ve < v0 - 0.5)[0]
                t_ev = min(tq[hard[0]] if len(hard) else np.inf,
                           0.0 if ego_v < v0 - 0.5 else (tq[slower[0]] if len(slower) else np.inf))
                t_r = t_ev + p.react_s
                va = np.empty(T)
                v = v0
                for j in range(T):
                    if tq[j] >= t_r and v > ve[j]:
                        v = max(ve[j], v - p.rear_brake_mps2 * DT)
                    va[j] = v
                s = np.cumsum(va) * DT
                x, y, yaw = _polyline_at(P, s)
                trajs[k] = np.stack([x, y, yaw], -1)
            out.append(AgentFuture(i, 'react', trajs, per_action=True))
        for af in out[n0:]:
            af.tail_ok = tail_ok or af.hyp == 'react'
    return out


# ── evaluation and choice ─────────────────────────────────────────────────────────────

def evaluate(ego_fut: Dict[str, np.ndarray], agents, afuts: Sequence[AgentFuture], p: Params):
    """Per action: min gap over agents/hypotheses/time, and the culprit (agent, hyp, t)."""
    acts = p.actions()
    res = {}
    for k, an in enumerate(acts):
        e = ego_fut[an]
        EB = _boxes(e[:, 0], e[:, 1], e[:, 2], EGO_L, EGO_W, EGO_REAR)
        best = (np.inf, None, None, None)
        for af in afuts:
            tr = af.traj[k] if af.per_action else af.traj
            L, W = agents[af.idx][5], agents[af.idx][6]
            n = len(tr) if af.tail_ok else min(len(tr), int(round(p.horizon_s / DT)))
            AB = _boxes(tr[:n, 0], tr[:n, 1], tr[:n, 2], L, W)
            g = sat_gap(EB[:n], AB)
            j = int(np.argmin(g))
            if g[j] < best[0]:
                best = (float(g[j]), af.idx, af.hyp, (j + 1) * DT)
        res[an] = {'gap': best[0], 'agent': best[1], 'hyp': best[2], 't': best[3]}
    return res


def choose(res, p: Params, exclude_follow=False) -> str:
    """Least disruptive safe response. If none is safe, the one with the largest gap, but only
    if it beats following Autoware by improve_m (an override that does not reduce the risk only
    adds disruption)."""
    acts = [a for a in p.actions() if not (exclude_follow and a == 'follow')]
    for an in acts:
        if res[an]['gap'] >= p.gap_min_m:
            return an
    best = max(acts, key=lambda a: res[a]['gap'])
    if res[best]['gap'] >= res['follow']['gap'] + p.improve_m:
        return best
    return 'follow'


def helps(res, p: Params) -> bool:
    """True if some response is safe, or beats following Autoware by improve_m."""
    alts = [a for a in p.actions() if a != 'follow']
    return any(res[a]['gap'] >= p.gap_min_m for a in alts) or \
        max(res[a]['gap'] for a in alts) >= res['follow']['gap'] + p.improve_m


@dataclass
class Loop:
    """Stateful loop with hysteresis on overriding Autoware."""
    p: Params = field(default_factory=Params)
    unsafe_run: int = 0
    safe_run: int = 0
    overriding: bool = False
    action: str = 'follow'

    def step(self, ego, plan, agents, preds):
        x, y, yaw, v = ego
        path = PlanPath(plan['xy'], plan['yaw'], plan['v'], plan['n'], (x, y))
        ef = ego_futures(path, v, self.p)
        af = agent_futures(agents, preds, (x, y), yaw, v, ef, self.p)
        res = evaluate(ef, agents, af, self.p)
        follow_safe = res['follow']['gap'] >= self.p.gap_min_m
        # "follow" counts as unsafe for overriding only if some response would help
        actionable = (not follow_safe) and helps(res, self.p)
        self.follow_safe, self.actionable = follow_safe, actionable
        self.unsafe_run = self.unsafe_run + 1 if actionable else 0
        self.safe_run = 0 if actionable else self.safe_run + 1
        if not self.overriding and self.unsafe_run >= self.p.on_cycles:
            self.overriding = True
        elif self.overriding and self.safe_run >= self.p.off_cycles:
            self.overriding = False
        if self.overriding:
            # keep overriding (least disruptive non-follow response) until follow has been safe
            # for off_cycles
            self.action = choose(res, self.p, exclude_follow=True)
        else:
            self.action = 'follow'
        return self.action, res, ef, af
