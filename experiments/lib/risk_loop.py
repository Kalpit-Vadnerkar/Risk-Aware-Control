"""Risk loop: continuous prediction -> least disruptive safe edit of Autoware's trajectory.

Risk-to-response (2026-12-07). Autoware stays the planner. Every cycle (default 0.5 s) the loop
predicts the ego and the other road users over a short horizon (default 8 s; Autoware's own
trajectory is ~35 m + 5 s x speed long) for each candidate response and, only when following
Autoware is predicted unsafe, hands Autoware's controller the least disruptive *edit of
Autoware's own trajectory* that is predicted safe. An edit always starts from Autoware's plan
and the loop hands back as soon as the plan itself is safe again (a minimal-intervention safety
filter; the mechanism is the trajectory relay, docs/autoware_trajectory_override.md). Sensor-fault
hypotheses (framework v3) enter later as extra ego-state hypotheses; this is the fault-free case.

Pure numpy, no ROS.

Inputs per cycle:
  ego     (x, y, yaw, v)                 rear-axle point (base_link), map frame
  plan    Autoware's /planning/trajectory: xy (S, 2) every 1 m, yaw (S,), v (S,), n
  agents  (n, 7) [x, y, yaw, v, label, length, width] at t
  futures (n, T, 3) [x, y, yaw] of each agent at DT steps from t+DT: the scene prediction.
          Offline it is ground truth (the recorded track's actual future, or the scripted
          actor's commanded path); NOT Autoware's prediction (the supervisor must not check
          Autoware against Autoware's own belief). A learned scene predictor replaces it later;
          its compute can be emulated by a delay.
          Rows past the end of a known future are extrapolated at constant velocity.

Responses (`mode`):
  levers  what Autoware's runtime levers can do, along Autoware's path:
          follow; cap_d<k> (speed cap at current - k m/s, at <= 1 m/s^2); stop (1 m/s^2);
          estop (gate emergency, 2.4 m/s^2)
  edits   levers + lateral edits of Autoware's path: shift<+/-d> (offset d m, entered with a
          cosine profile at <= lat_accel, held; + = left), shift<+/-d>_cap_d2, and emergency
          swerves swerve<+/-d> (entered at <= swerve_lat_accel, 4 m/s^2; also with the gate
          emergency stop: swerve<+/-d>_stop). Each shifted
          footprint must stay >= edge_margin_m inside the drivable area (all road lanelets).
Every response starts from the ego's current lateral offset AND lateral rate relative to the plan
(cubic Hermite blend to its target; follow and the speed responses: back to Autoware's path), so
switching responses keeps the motion continuous. A response in progress is kept while its
remainder is predicted safe (stability; no flip-flopping between near-equal responses). Each starts after latency_s. Every future ends with a terminal can-still-stop tail
(1 m/s^2 to a stop; agents continue at constant velocity), so "edit now, crash after the
horizon" is not judged safe.

Disruption cost (lower = less disruptive; the loop takes the cheapest safe response):
  follow 0; cap_d<k>: k; stop 8; swerve 12 + 1.5 |d|; estop 20; swerve with the stop 21 + 1.5 |d|;
  shift d: shift_cost * |d| (+ the cap's cost); pass (keep going) 10 + 1.5 |d|.

Other road users: the given futures ('gt'), optionally 'cv' (constant velocity) and 'brake'
(the given path at a hard deceleration) as plausible variations. Vehicles behind the ego in the
same direction are not evaluated (a follower's recorded future cannot react to our edit).

Defer: before overriding, the same evaluation one cycle later; if a response of no higher cost is
still safe then with a 0.5 m margin to spare, wait (Autoware replans and may handle it; the current plan is not Autoware's
last word). Keep going: when following Autoware is safe but it is blocked (covers < 30 % of
v_ref x horizon) behind a stationary obstacle for blocked_s (3 s, as Autoware's own ambiguous-
vehicle threshold) and no stop factor (red light, stop line, crosswalk) is ahead, offer the
cheapest safe pass edit (shift >= 1 m at pass_speed) that gains >= progress_gain_m.

Proportionality: a marginal side-by-side conflict (follow's gap better than -0.5 m with the
agent alongside: tracked-box noise for a car passing in the next lane) only justifies mild responses (caps, lane-keeping shifts); stops, swerves and the gate
emergency need a clear conflict.

Choice with hysteresis: override after on_cycles consecutive cycles in which follow is unsafe
AND some response helps (is safe, or beats follow by improve_m), or at once when the conflict is
predicted within urgent_s (3 s; 2026-12-08); release after off_cycles without.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

DT = 0.1
EGO_L, EGO_W, EGO_REAR = 4.89, 1.90, 1.1          # awsim_labs_vehicle_description
VEHICLE_LABELS = (1, 2, 3, 4, 5, 6)
PEDESTRIAN = 7
PLAN_MAX_OFFSET_M = 5.0               # > the largest edit (3 m); stale plans were off by 100s of m
SDF_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                        'experiments', 'analysis', 'risk_loop', 'sdf_full.npz')


@dataclass
class Params:
    mode: str = 'edits'                   # 'levers' | 'edits'
    horizon_s: float = 8.0
    latency_s: float = 0.3
    gap_min_m: float = 0.3
    hypotheses: Tuple[str, ...] = ('gt',)
    brake_mps2: float = 4.0
    cap_decel: float = 1.0
    stop_decel: float = 1.0
    estop_decel: float = 2.4
    accel_max: float = 1.0
    track_decel_max: float = 2.5          # Autoware's own limit when following its plan
    caps: Tuple[float, ...] = (2.0, 4.0)
    shifts: Tuple[float, ...] = (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
    lat_accel: float = 1.5                # m/s^2, entering a lateral edit
    swerve_lat_accel: float = 4.0         # m/s^2, emergency swerve (gate filter limit: 5)
    swerve_cost: float = 12.0             # above a comfortable stop (8), below the gate emergency (20)
    marginal_m: float = 0.5               # follow gap better than -marginal_m = within perception
    severe_cost: float = 8.0              # noise: then only responses cheaper than this (caps, shifts)
    edge_margin_m: float = 0.2
    shift_cost: float = 1.5               # cost per metre of lateral edit
    agent_range_m: float = 80.0
    tail: bool = True
    tail_decel: float = 1.0
    improve_m: float = 0.5
    on_cycles: int = 4                    # confirmation ~0.6 s at the 0.2 s cycle (0.5 s at 0.5 s / 2)
    urgent_s: float = 3.0                 # a conflict predicted within this time engages at once
                                          # (no on_cycles confirmation: by the next cycle the
                                          # helpful responses may be gone; deferral already asked
                                          # whether waiting is safe)
    off_cycles: int = 4
    cycle_s: float = 0.2                  # 2026-12-08 Pareto sweep (risk_sweep.py --param pareto): 0.5 s
                                          # with 0.25 m was dominated; 0.2 s / 0 m is on the front and
                                          # within the live compute budget
    defer_margin_m: float = 0.0           # ... and only while that later response keeps this margin
                                          # (the margin never changed collisions; 0.25 m tripled
                                          # fault-free overrides)
    defer: bool = True                    # let Autoware react first: wait while a response of no
                                          # higher cost will still be available one cycle later
    progress: bool = True                 # keep going: offer a pass when Autoware is blocked
    blocked_s: float = 3.0                # ... behind a stationary obstacle for this long
    blocked_frac: float = 0.3             # follow covers < this share of v_ref x horizon
    v_ref: float = 8.33
    # candidate set (2026-12-08): 'templates' = the hand-named family below (shift at the comfort
    # limit, swerve at the emergency limit, a few speed variants); 'lattice' = the full product
    # lateral target d x lateral-acceleration level x speed profile, every member priced by one
    # separable formula (cost_of): a swerve is then just the high-lateral-acceleration row of the
    # lattice, chosen only when every cheaper member is predicted unsafe
    candidates: str = 'templates'
    lat_levels: Tuple[float, ...] = (1.5, 2.5, 4.0)
    lon_levels: Tuple[str, ...] = ('keep', 'cap_d2', 'cap_d4', 'stop', 'estop')
    pass_speed: float = 5.0               # m/s, speed of a pass edit
    progress_gain_m: float = 10.0

    LON = {'keep': (None, 0.0), 'cap_d2': (2.0, 2.0), 'cap_d4': (4.0, 4.0),
           'stop': ('stop', 8.0), 'estop': ('estop', 20.0)}

    def lat_cost(self, a: float) -> float:
        """Severity of a lateral entry at peak lateral acceleration a: 0 at the comfort limit
        (lat_accel), swerve_cost at the emergency limit (swerve_lat_accel), linear between."""
        lo, hi = self.lat_accel, self.swerve_lat_accel
        return self.swerve_cost * min(max((a - lo) / (hi - lo), 0.0), 1.0)

    def cost_of(self, d: float, a: float, lon: str) -> float:
        """Lattice cost = offset term + lateral severity + longitudinal severity."""
        return (self.shift_cost * abs(d) + (self.lat_cost(a) if abs(d) > 0 else 0.0)
                + self.LON[lon][1])

    def lattice(self) -> List[tuple]:
        out = []
        for lon in self.lon_levels:
            cap = self.LON[lon][0]
            sfx = '' if lon == 'keep' else '_' + lon
            out.append((('follow' if lon == 'keep' else lon), 0.0, cap, self.cost_of(0, 0, lon),
                        self.lat_accel))
            if self.mode != 'edits':
                continue
            for d in self.shifts:
                for sgn in (1, -1):
                    dd = sgn * d
                    for a in self.lat_levels:
                        kind = 'shift' if a <= self.lat_accel else 'swerve'
                        tag = f'{kind}{dd:+.1f}' + ('' if a in (self.lat_accel, self.swerve_lat_accel)
                                                    else f'_a{a:g}') + sfx
                        out.append((tag, dd, cap, self.cost_of(dd, a, lon), a))
        return sorted(out, key=lambda r: r[3])

    def responses(self) -> List[tuple]:
        """(name, lateral offset, cap (None | m/s delta | 'stop' | 'estop' | 'pass'), cost,
        lateral acceleration of the entry), sorted by cost."""
        if self.candidates == 'lattice':
            return self.lattice()
        out = [('follow', 0.0, None, 0.0)]
        out += [(f'cap_d{int(k)}', 0.0, k, k) for k in self.caps]
        out += [('stop', 0.0, 'stop', 8.0), ('estop', 0.0, 'estop', 20.0)]
        out = [r + (self.lat_accel,) for r in out]
        if self.mode == 'edits':
            for d in self.shifts:
                for sgn in (1, -1):
                    dd = sgn * d
                    tag = f'shift{dd:+.1f}'
                    out.append((tag, dd, None, self.shift_cost * d, self.lat_accel))
                    out.append((tag + '_cap_d2', dd, 2.0, self.shift_cost * d + 2.0, self.lat_accel))
                    out.append((f'swerve{dd:+.1f}', dd, None, self.swerve_cost + self.shift_cost * d,
                                self.swerve_lat_accel))
                    out.append((f'swerve{dd:+.1f}_stop', dd, 'estop', 21.0 + self.shift_cost * d,
                                self.swerve_lat_accel))
        return sorted(out, key=lambda r: r[3])

    def pass_responses(self) -> List[tuple]:
        """Keep-going edits, offered only when Autoware is blocked (see Loop): shift d and drive at
        pass_speed past what Autoware stopped for."""
        return [(f'pass{sg * d:+.1f}', sg * d, 'pass', 10.0 + self.shift_cost * d, self.lat_accel)
                for d in self.shifts if d >= 1.0 for sg in (1, -1)]

    def actions(self) -> List[str]:
        return [r[0] for r in self.responses()]

    def cost(self) -> Dict[str, float]:
        return {r[0]: r[3] for r in self.responses() + self.pass_responses()}


# ── map ───────────────────────────────────────────────────────────────────────────────

class SDF:
    """Signed distance to the drivable-area edge (all road lanelets; margin.DrivableArea, cached
    by experiments/scripts/risk_loop_offline.py --build-sdf)."""
    _inst = None

    def __init__(self, path=SDF_FILE):
        z = np.load(path)
        self.sdf = z['sdf'].astype(np.float32)
        self.x0, self.y0, self.res = float(z['x0']), float(z['y0']), float(z['res'])

    @classmethod
    def get(cls):
        if cls._inst is None:
            cls._inst = cls()
        return cls._inst

    def __call__(self, x, y):
        ix = np.floor((np.asarray(x) - self.x0) / self.res).astype(int)
        iy = np.floor((np.asarray(y) - self.y0) / self.res).astype(int)
        ok = (ix >= 0) & (ix < self.sdf.shape[1]) & (iy >= 0) & (iy < self.sdf.shape[0])
        out = np.full(ix.shape, -1e3, dtype=np.float32)
        out[ok] = self.sdf[iy[ok], ix[ok]]
        return out


# ── geometry ──────────────────────────────────────────────────────────────────────────

def _boxes(x, y, yaw, length, width, rear=None):
    """Corners (..., 4, 2). rear None = centred box, else (x, y) is the rear axle."""
    x, y, yaw = np.asarray(x, float), np.asarray(y, float), np.asarray(yaw, float)
    c, s = np.cos(yaw), np.sin(yaw)
    lo, hi = (-length / 2, length / 2) if rear is None else (-rear, length - rear)
    u = np.array([hi, hi, lo, lo])
    v = np.array([width / 2, -width / 2, -width / 2, width / 2])
    X = x[..., None] + c[..., None] * u - s[..., None] * v
    Y = y[..., None] + s[..., None] * u + c[..., None] * v
    return np.stack([X, Y], -1)


def sat_gap(A, B):
    """Separating-axis gap between box arrays A, B (..., 4, 2): max over the 4 edge normals of
    the projection separation; <= 0 means overlap. A lower bound of the true distance."""
    best = None
    for P in (A, B):
        for i in (0, 1):
            e = P[..., i + 1, :] - P[..., i, :]
            n = np.stack([-e[..., 1], e[..., 0]], -1)
            n = n / np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9)
            pa = np.einsum('...kj,...j->...k', A, n)
            pb = np.einsum('...kj,...j->...k', B, n)
            sep = np.maximum(pb.min(-1) - pa.max(-1), pa.min(-1) - pb.max(-1))
            best = sep if best is None else np.maximum(best, sep)
    return best


# ── ego futures ───────────────────────────────────────────────────────────────────────

class PlanPath:
    """Autoware's path from the ego onward, extended straight past its end."""

    def __init__(self, xy, yaw, v, n, ego_xy, ego_yaw=None):
        n = int(n)
        if n < 2:
            raise ValueError('plan too short')
        xy, yaw, v = np.asarray(xy)[:n], np.asarray(yaw)[:n], np.asarray(v)[:n]
        dist = np.hypot(xy[:, 0] - ego_xy[0], xy[:, 1] - ego_xy[1])
        i = int(np.argmin(dist))
        if dist[i] > PLAN_MAX_OFFSET_M:
            raise ValueError(f'plan does not pass the ego ({dist[i]:.1f} m): stale or other route')
        i = min(i, n - 2)
        # the ego's signed lateral offset from the plan (+ left): every response starts from it
        h = yaw[i]
        self.d0 = float(-math.sin(h) * (ego_xy[0] - xy[i, 0]) + math.cos(h) * (ego_xy[1] - xy[i, 1]))
        # the ego's current lateral slope dd/ds relative to the plan (from its heading)
        self.m0 = 0.0 if ego_yaw is None else \
            float(np.clip(math.tan((ego_yaw - h + math.pi) % (2 * math.pi) - math.pi), -0.6, 0.6))
        self.xy, self.yaw, self.v = xy[i:], np.unwrap(yaw[i:]), v[i:]
        self.s = np.r_[0, np.cumsum(np.hypot(*np.diff(self.xy, axis=0).T))]
        self.end_v = float(self.v[-1])

    def at(self, s, d=0.0, dd_ds=0.0):
        """(x, y, yaw) at arc length s with lateral offset d (+ left) and offset slope dd/ds."""
        s = np.asarray(s, float)
        L = self.s[-1]
        sc = np.clip(s, 0, L)
        x = np.interp(sc, self.s, self.xy[:, 0])
        y = np.interp(sc, self.s, self.xy[:, 1])
        h = np.interp(sc, self.s, self.yaw)
        ext = np.maximum(s - L, 0)
        x = x + ext * np.cos(self.yaw[-1])
        y = y + ext * np.sin(self.yaw[-1])
        x = x - np.sin(h) * d
        y = y + np.cos(h) * d
        return x, y, h + np.arctan(dd_ds)

    def v_plan(self, s):
        return np.where(np.asarray(s) <= self.s[-1], np.interp(s, self.s, self.v), self.end_v)


def ego_futures(path: PlanPath, v0: float, p: Params, extra_latency: float = 0.0,
                resp: Optional[List[tuple]] = None) -> Dict[str, np.ndarray]:
    """dict response -> (T, 4) [x, y, yaw, v] at DT steps (horizon + terminal tail).
    extra_latency delays every response (the 'decide one cycle later' futures)."""
    resp = p.responses() if resp is None else resp
    lat = p.latency_s + extra_latency
    T = int(round(p.horizon_s / DT))
    na = len(resp)
    s = np.zeros(na)
    v = np.full(na, max(v0, 0.0))
    caps = np.full(na, np.inf)
    dec = np.full(na, p.track_decel_max)
    passing = np.zeros(na, bool)
    for k, (name, d, cap, _, _la) in enumerate(resp):
        if cap == 'pass':
            passing[k] = True
        elif cap == 'stop':
            caps[k], dec[k] = 0.0, p.stop_decel
        elif cap == 'estop':
            caps[k], dec[k] = 0.0, p.estop_decel
        elif cap is not None:
            caps[k], dec[k] = max(v0 - cap, 0.0), p.cap_decel
    sv = np.zeros((na, T, 2))
    for i in range(T):
        t = (i + 1) * DT
        vref = path.v_plan(s + np.maximum(v, 1.0) * 1.0)
        active = t > lat
        vref = np.where(passing & active, p.pass_speed, vref)
        capped = active & (caps < np.inf)
        vtgt = np.where(capped, np.minimum(vref, caps), vref)
        dmax = np.where(capped & (vref >= caps), dec, p.track_decel_max)
        dv = np.clip(vtgt - v, -dmax * DT, p.accel_max * DT)
        vn = np.maximum(v + dv, 0.0)
        s = s + 0.5 * (v + vn) * DT
        v = vn
        sv[:, i, 0], sv[:, i, 1] = s, v
    n_tail = int(math.ceil(float(v.max()) / max(p.tail_decel, 0.1) / DT)) + 1 if p.tail else 0
    tail = np.zeros((na, n_tail, 2))
    for i in range(n_tail):
        vn = np.maximum(v - p.tail_decel * DT, 0.0)
        s = s + 0.5 * (v + vn) * DT
        v = vn
        tail[:, i, 0], tail[:, i, 1] = s, v
    sv = np.concatenate([sv, tail], axis=1)
    out = {}
    s_lat = max(v0, 1.0) * lat                             # an edit starts after the latency
    d0 = getattr(path, 'd0', 0.0)
    m0 = getattr(path, 'm0', 0.0)
    for k, (name, d, cap, _, la) in enumerate(resp):
        sk = sv[k, :, 0]
        delta = d - d0                                   # from the current offset to the target
        if abs(delta) < 0.05 and abs(d0) < 0.05 and abs(m0) < 0.01:
            x, y, yaw = path.at(sk)
        else:
            # cubic Hermite d0 (slope m0, the current lateral rate) -> d (slope 0) over Lr, sized so
            # the peak lateral acceleration ~ 6 |delta| v^2 / Lr^2 <= the entry's limit. Before the
            # response starts (latency) the ego keeps its current lateral slope. 'follow' and the
            # speed responses blend back to Autoware's path (d = 0).
            vv = max(v0, 2.0)
            Lr = max(3.0, vv * math.sqrt(6 * max(abs(delta), 1e-3) / la))
            pre = np.minimum(sk, s_lat)
            d_start = d0 + m0 * s_lat
            u = np.clip((sk - s_lat) / Lr, 0, 1)
            h00, h10, h01 = 2 * u ** 3 - 3 * u ** 2 + 1, u ** 3 - 2 * u ** 2 + u, -2 * u ** 3 + 3 * u ** 2
            g00, g10, g01 = 6 * u ** 2 - 6 * u, 3 * u ** 2 - 4 * u + 1, -6 * u ** 2 + 6 * u
            dl = np.where(sk <= s_lat, d0 + m0 * pre, h00 * d_start + h10 * Lr * m0 + h01 * d)
            slope = np.where(sk <= s_lat, m0, np.where(u < 1, (g00 * d_start + g10 * Lr * m0 + g01 * d) / Lr, 0.0))
            x, y, yaw = path.at(sk, dl, slope)
        out[name] = np.stack([x, y, yaw, sv[k, :, 1]], -1)
    return out


def offroad(fut: np.ndarray, p: Params, sdf: Optional[SDF] = None) -> bool:
    """True if any footprint corner comes closer than edge_margin_m to the drivable edge."""
    sdf = sdf or SDF.get()
    B = _boxes(fut[::2, 0], fut[::2, 1], fut[::2, 2], EGO_L, EGO_W, EGO_REAR)
    return bool((sdf(B[..., 0], B[..., 1]) < p.edge_margin_m).any())


# ── agent futures ─────────────────────────────────────────────────────────────────────

@dataclass
class AgentFuture:
    idx: int
    hyp: str
    traj: np.ndarray            # (T, 3)


def _extend(fut, agent, T):
    """Pad a (k, 3) future to T rows at constant velocity from its last two rows (or the agent's
    current velocity)."""
    fut = np.asarray(fut, float).reshape(-1, 3)
    if len(fut) >= T:
        return fut[:T]
    if len(fut) >= 2:
        vx, vy = (fut[-1, :2] - fut[-2, :2]) / DT
        last, yaw = fut[-1, :2], fut[-1, 2]
    else:
        vx, vy = agent[3] * math.cos(agent[2]), agent[3] * math.sin(agent[2])
        last = fut[-1, :2] if len(fut) else np.array(agent[:2], float)
        yaw = fut[-1, 2] if len(fut) else agent[2]
    n = T - len(fut)
    k = np.arange(1, n + 1)[:, None] * DT
    ext = np.hstack([last + k * np.array([vx, vy]), np.full((n, 1), yaw)])
    return np.vstack([fut, ext]) if len(fut) else ext


def agent_futures(agents, futures, ego_xy, ego_yaw, T, p: Params) -> List[AgentFuture]:
    out = []
    tq = (np.arange(T) + 1) * DT
    for i, a in enumerate(agents):
        x0, y0, yaw0, v0 = a[:4]
        rel = np.array([x0 - ego_xy[0], y0 - ego_xy[1]])
        if np.hypot(*rel) > p.agent_range_m:
            continue
        lon = rel[0] * math.cos(ego_yaw) + rel[1] * math.sin(ego_yaw)
        lat = -rel[0] * math.sin(ego_yaw) + rel[1] * math.cos(ego_yaw)
        dh = abs((yaw0 - ego_yaw + math.pi) % (2 * math.pi) - math.pi)
        same_dir = dh < math.radians(45)
        is_vehicle = int(a[4]) in VEHICLE_LABELS
        if is_vehicle and same_dir and lon < 0 and abs(lat) < 2.5:
            continue                     # a follower: its future cannot react to our edit
        g = _extend(futures[i] if futures is not None else np.zeros((0, 3)), a, T)
        if 'gt' in p.hypotheses:
            out.append(AgentFuture(i, 'gt', g))
        if 'cv' in p.hypotheses:
            d = v0 * tq
            out.append(AgentFuture(i, 'cv', np.stack([x0 + d * math.cos(yaw0), y0 + d * math.sin(yaw0),
                                                      np.full(T, yaw0)], -1)))
        if 'brake' in p.hypotheses and is_vehicle and same_dir and lon > 0 and v0 > 0.5:
            P = np.vstack([[x0, y0], g[:, :2]])
            sP = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
            tb = v0 / p.brake_mps2
            sb = np.where(tq < tb, v0 * tq - 0.5 * p.brake_mps2 * tq ** 2, v0 * tb / 2)
            x = np.interp(sb, sP, P[:, 0])
            y = np.interp(sb, sP, P[:, 1])
            out.append(AgentFuture(i, 'brake', np.stack([x, y, np.interp(sb, sP[1:], g[:, 2])], -1)))
    return out


# ── evaluation and choice ─────────────────────────────────────────────────────────────

def evaluate(ego_fut: Dict[str, np.ndarray], agents, afuts: Sequence[AgentFuture], p: Params,
             sdf: Optional[SDF] = None) -> Dict[str, dict]:
    res = {}
    for name, e in ego_fut.items():
        if name.startswith(('shift', 'swerve', 'pass', 'committed')) and offroad(e, p, sdf):
            res[name] = {'gap': -np.inf, 'agent': None, 'hyp': 'offroad', 't': None}
            continue
        EB = _boxes(e[:, 0], e[:, 1], e[:, 2], EGO_L, EGO_W, EGO_REAR)
        best = (np.inf, None, None, None, False)
        for af in afuts:
            tr = af.traj
            n = min(len(tr), len(e))
            L, W = agents[af.idx][5], agents[af.idx][6]
            dc = np.hypot(tr[:n, 0] - e[:n, 0], tr[:n, 1] - e[:n, 1])
            if dc.min() > 0.5 * math.hypot(EGO_L, EGO_W) + 0.5 * math.hypot(L, W) + EGO_L + 5.0:
                continue                 # never close: skip the box test
            g = sat_gap(EB[:n], _boxes(tr[:n, 0], tr[:n, 1], tr[:n, 2], L, W))
            j = int(np.argmin(g))
            if g[j] < best[0]:
                # where is the agent at the closest approach: alongside the ego or ahead / behind?
                c, s_ = math.cos(e[j, 2]), math.sin(e[j, 2])
                cx, cy = e[j, 0] + c * (EGO_L / 2 - EGO_REAR), e[j, 1] + s_ * (EGO_L / 2 - EGO_REAR)
                lon = (tr[j, 0] - cx) * c + (tr[j, 1] - cy) * s_
                # side-by-side = a VEHICLE moving parallel to the ego (same or opposite direction):
                # where tracked-box noise lives; a crossing agent alongside is a real conflict
                dh = abs((tr[j, 2] - e[j, 2] + math.pi) % (2 * math.pi) - math.pi)
                parallel = dh < math.radians(30) or dh > math.radians(150)
                side = (abs(lon) < 0.5 * (EGO_L + L) - 0.5 and parallel
                        and int(agents[af.idx][4]) in VEHICLE_LABELS)
                best = (float(g[j]), af.idx, af.hyp, round((j + 1) * DT, 1), side)
        res[name] = {'gap': best[0], 'agent': best[1], 'hyp': best[2], 't': best[3],
                     'side': best[4] if len(best) > 4 else False}
    return res


def _allowed(res, p: Params, acts):
    """Proportionality: a marginal side-by-side conflict (follow's gap > -marginal_m with the agent
    alongside: the size of tracked-box noise for a car passing in the next lane) justifies only mild responses (cost < severe_cost); stops, swerves and the
    emergency stop need a clear one."""
    if res['follow']['gap'] > -p.marginal_m and res['follow'].get('side'):
        cost = p.cost()
        return [a for a in acts if cost[a] < p.severe_cost]
    return acts


def choose(res, p: Params, exclude_follow=False) -> str:
    """Cheapest safe response. If none is safe, the largest gap, only if it beats following
    Autoware by improve_m (an override that does not reduce the risk only adds disruption)."""
    acts = _allowed(res, p, [a for a in p.actions() if not (exclude_follow and a == 'follow')])
    if not acts:
        return 'follow'
    for a in acts:                                  # sorted by cost
        if res[a]['gap'] >= p.gap_min_m:
            return a
    best = max(acts, key=lambda a: res[a]['gap'])
    if exclude_follow or res[best]['gap'] >= res['follow']['gap'] + p.improve_m:
        # while an override is in progress, never drop to an unsafe Autoware plan mid-manoeuvre
        return best
    return 'follow'


def helps(res, p: Params) -> bool:
    alts = _allowed(res, p, [a for a in p.actions() if a != 'follow'])
    if not alts:
        return False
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
    follow_safe: bool = True
    actionable: bool = False
    sdf: Optional[object] = None          # drivable-area SDF callable (default: SDF.get())

    blocked_run: int = 0
    deferred: bool = False
    passing: bool = False
    command: Optional[np.ndarray] = None   # the trajectory to execute from now (None = Autoware's)
    _ego_xy: Optional[tuple] = None
    _committed: Optional[tuple] = None     # (action, future, steps executed since issue)

    def _eval(self, path, v, agents, futures, x, y, yaw, extra=0.0, resp=None):
        ef = ego_futures(path, v, self.p, extra, resp)
        T = next(iter(ef.values())).shape[0]
        af = agent_futures(agents, futures, (x, y), yaw, T, self.p)
        return ef, af, evaluate(ef, agents, af, self.p, self.sdf)

    def step(self, ego, plan, agents, futures, stop_factor_ahead: bool = False):
        """One cycle. stop_factor_ahead: a red light / stop line / crosswalk is what Autoware stops
        for (then a pass is never offered: Autoware's stop is legitimate)."""
        p = self.p
        x, y, yaw, v = ego
        self._ego_xy = (x, y)
        path = PlanPath(plan['xy'], plan['yaw'], plan['v'], plan['n'], (x, y), yaw)
        # the latency applies to engaging an override. Once the relay is engaged, a re-issued or
        # switched edit starts from the current state at once (2026-12-08: it used to spend its
        # first 0.1 s on Autoware's plan, which at a 0.1 s cycle held a stopped car stopped forever)
        eng = -p.latency_s if (self.overriding or self.passing) else 0.0
        ef, af, res = self._eval(path, v, agents, futures, x, y, yaw, extra=eng)
        self.follow_safe = res['follow']['gap'] >= p.gap_min_m
        # a pass in progress is not pre-empted by an override: following Autoware is unsafe
        # mid-pass by construction (its plan steers back into what we are passing), and the pass
        # carries its own safety check below; if no pass is safe any more it ends, and the
        # override can engage on the next cycle (2026-12-08, with the urgent rule they fought)
        self.actionable = (not self.follow_safe) and helps(res, p) and not self.passing
        # defer: if deciding one cycle later still leaves a response of no higher cost, let
        # Autoware react first (only before an override has started)
        self.deferred = False
        if self.actionable and p.defer and not self.overriding:
            _, _, res_late = self._eval(path, v, agents, futures, x, y, yaw, extra=p.cycle_s)
            a_now, a_late = choose(res, p, exclude_follow=True), choose(res_late, p, exclude_follow=True)
            cost = p.cost()
            if res_late[a_late]['gap'] >= p.gap_min_m + p.defer_margin_m and cost[a_late] <= cost[a_now]:
                self.actionable, self.deferred = False, True
        self.unsafe_run = self.unsafe_run + 1 if self.actionable else 0
        self.safe_run = 0 if self.actionable else self.safe_run + 1
        t_conf = res['follow']['t']
        need = 1 if (t_conf is not None and t_conf <= p.urgent_s) else p.on_cycles
        if not self.overriding and self.unsafe_run >= need:
            self.overriding = True
        elif self.overriding and self.safe_run >= p.off_cycles:
            self.overriding = False
        self.action = choose(res, p, exclude_follow=True) if self.overriding else 'follow'
        # keep going: Autoware safe but blocked behind a stationary obstacle (not a stop factor)
        T = int(round(p.horizon_s / DT))
        prog_follow = float(np.sum(ef['follow'][:T, 3]) * DT)
        blocked = (p.progress and p.mode == 'edits' and self.follow_safe and not stop_factor_ahead
                   and prog_follow < p.blocked_frac * p.v_ref * p.horizon_s and self._static_ahead(agents, x, y, yaw))
        self.blocked_run = self.blocked_run + 1 if blocked else 0
        was_passing = self.passing
        self.passing = False
        # a pass ends as soon as Autoware's own plan is no longer blocked (it then hands back)
        still_blocked = prog_follow < p.blocked_frac * p.v_ref * p.horizon_s
        if not self.overriding and (self.blocked_run * p.cycle_s >= p.blocked_s or (was_passing and still_blocked)):
            pr = p.pass_responses()
            efp, afp, resp_ = self._eval(path, v, agents, futures, x, y, yaw, resp=pr, extra=eng)
            ok = [r[0] for r in sorted(pr, key=lambda r: r[3]) if resp_[r[0]]['gap'] >= p.gap_min_m
                  and np.sum(efp[r[0]][:T, 3]) * DT >= prog_follow + p.progress_gain_m]
            if was_passing:
                # a pass in progress continues while some pass is safe (no new progress test)
                ok = ok or [r[0] for r in sorted(pr, key=lambda r: r[3]) if resp_[r[0]]['gap'] >= p.gap_min_m]
            if ok:
                self.action, self.passing = ok[0], True
                ef = {**ef, **efp}
                res = {**res, **resp_}
        if was_passing and not self.passing and not self.follow_safe and helps(res, p):
            # a pass that ends with Autoware's plan unsafe hands over to an override at once
            self.overriding, self.unsafe_run, self.safe_run = True, max(self.unsafe_run, 1), 0
            self.actionable = True
            self.action = choose(res, p, exclude_follow=True)
        self._commit(ef, agents, af)
        return self.action, res, ef, af

    def _anchor(self, fut, start):
        """Index in an issued future nearest the ego now (re-anchoring: live cycles are not exactly
        cycle_s of sim time apart, and the ego does not track the plan perfectly)."""
        if self._ego_xy is None:
            return start
        lo, hi = max(0, start - 10), min(len(fut), start + 30)
        d = np.hypot(fut[lo:hi, 0] - self._ego_xy[0], fut[lo:hi, 1] - self._ego_xy[1])
        # ties (a stopped car: many points at one place) go to the LAST of them, where the motion
        # starts: the first one pulled a pass from standstill back to its stationary start every
        # cycle, and the car never moved (live ROS test, 2026-12-08)
        d = d - 1e-4 * np.arange(hi - lo)
        return lo + int(np.argmin(d)) if len(d) else start

    def _commit(self, ef, agents, af):
        """Keep executing the previously issued trajectory while the same response is chosen and
        its remainder is still predicted safe: re-planning a lateral edit from scratch every cycle
        restarts its (flat) cosine entry and the edit never completes."""
        steps = int(round(self.p.cycle_s / DT))
        if self.action == 'follow':
            self.command, self._committed = None, None
            return
        prev = self._committed
        if prev is not None:
            # the ego is AT the anchor point now; the remainder starts at the next one (2026-12-08:
            # starting at the anchor repeated one 0.1 s step per cycle, so a committed edit ran at
            # 80 % of its speed at 0.5 s cycles and froze a stopped car at 0.1 s)
            prev = (prev[0], prev[1], self._anchor(prev[1], prev[2] + steps - 1) + 1 - steps)
        if prev is not None and prev[0] != self.action and self.action != 'follow':
            # stability: keep the response in progress while its remainder is predicted safe
            rem = prev[1][prev[2] + steps:]
            if len(rem) > int(round(self.p.horizon_s / DT)) // 2 and \
                    evaluate({'committed': rem}, agents, af, self.p, self.sdf)['committed']['gap'] >= self.p.gap_min_m:
                self._committed = (prev[0], prev[1], prev[2] + steps)
                self.action, self.command = prev[0], rem
                return
        if prev is not None and prev[0] == self.action:
            rem = prev[1][prev[2] + steps:]
            if len(rem) > int(round(self.p.horizon_s / DT)) // 2:
                # continue the issued trajectory unless a fresh one of the same response is
                # clearly better: restarting an edit restarts its entry and loses its lateral rate
                ev = evaluate({'committed': rem, 'fresh': ef[self.action]}, agents, af, self.p, self.sdf)
                if ev['committed']['gap'] >= min(ev['fresh']['gap'], self.p.gap_min_m) or \
                        ev['committed']['gap'] >= ev['fresh']['gap'] - 0.1:
                    self._committed = (prev[0], prev[1], prev[2] + steps)
                    self.command = rem
                    return
        self._committed = (self.action, ef[self.action], 0)
        self.command = ef[self.action]

    @staticmethod
    def _static_ahead(agents, x, y, yaw, rng=40.0):
        for a in agents:
            lon = (a[0] - x) * math.cos(yaw) + (a[1] - y) * math.sin(yaw)
            lat = -(a[0] - x) * math.sin(yaw) + (a[1] - y) * math.cos(yaw)
            if 0 < lon < rng and abs(lat) < 2.5 and a[3] < 0.5:
                return True
        return False
