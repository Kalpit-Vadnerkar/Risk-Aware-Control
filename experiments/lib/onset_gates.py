"""Causal onset gates for fault campaigns (H2 strata, 2026-11-28).

Pure Python + numpy, no ROS: `fault_injector.py` (IMU) and
`lidar_fault_injector.py` feed them live, `experiments/scripts/
dry_run_onset_gates.py` feeds them recorded nominal bags, and
`test_onset_gates.py` feeds them synthetic drives. The same code decides
when to arm in all three.

Every input is something the vehicle has at that instant (ground-truth
position for route progress, as the existing zone gating already uses;
`/vehicle/status/velocity_status` and `steering_status` for speed,
deceleration and steering). Nothing looks ahead in time; only the static
route geometry (`route_arcs.json`, from the planned route and the same
turn_zones.json the injector already gates on) is known in advance.

Gate modes (the `onset_gate` dict in a campaign's imu_params / lidar_params):

  time_to_turn  {"mode": "time_to_turn", "ttt_s": 6, "tol_s": 1.5}
      Fires once per turn when the time to that turn's entry at the current
      speed, (s_turn - s) / v, first falls inside [ttt_s - tol_s, ttt_s].
      A turn whose window is skipped (e.g. the car pulls away from a stop
      already closer than ttt_s - tol_s) is not used; the gate waits for the
      next turn. Default end: the fault type's own (turn end for
      scale/stuck, on_seconds for bias).
  none_within   {"mode": "none_within", "none_s": 20, "min_speed_mps": 6,
                 "speed_floor_mps": 11.11}
      Fires on a straight: no turn entry within none_s at max(current speed,
      speed_floor_mps) (or no turn left on the route), cruising at >=
      min_speed_mps, not inside a turn. The floor (the map speed limit) keeps
      the estimate conservative while the car is still accelerating: without
      it the 2026-11-28 dry run armed once with only 15 s to the turn. Default end: before_turn (release when the next turn is
      < release_ttt_s away at current speed or < release_m along the route),
      so the "harmless" arm is released before the road curves.
      clear_of (added 2026-11-29): which route features count, default
      ["turn"] (the original behaviour, used by the cells collected on
      2026-11-29). ["turn", "curve", "tl"] also treats the gentle
      curved-road zones (s .. s+20 m, from 10 m before) and each traffic
      light's approach (TL_APPROACH_M before the light to 5 m past it) as
      features: the gate fires only with none of them within none_s, and
      before_turn releases before whichever comes first (reason
      before_turn / before_curve / before_tl, in_<kind> if inside one).
      Why: on goal_007 the 2026-11-29 straight arm met a red light and the
      s~615 curve 14-18 s after onset; the light phase, not the fault,
      decided the outcome. The longest clear stretch is then 152 m on
      goal_007 (about 14 s at 11 m/s, so the gate never fires there with
      none_s 20) and 235 m on goal_012.
  braking       {"mode": "braking", "decel_mps2": 0.8, "hold_s": 0.5,
                 "min_speed_mps": 3, "turn_exclusion_m": 40,
                 "require_planned_stop": true, "stop_within_m": 40}
      Fires when the vehicle-status deceleration has been <= -decel_mps2 for
      hold_s at a speed >= min_speed_mps, with no turn entry within
      turn_exclusion_m ahead (slowing for a turn is the time_to_turn
      stratum, not this one). With require_planned_stop (default), Autoware's
      own /planning/trajectory must also hold a stop (v < 0.1 m/s) within
      stop_within_m: vehicle status alone cannot tell "braking to a stop"
      from "slowing for traffic" (dry run: 31/54 status-only firings were
      followed by a stop; with a planned stop <= 40 m, 23/25 were, <= 80 m
      only 29/50 because stops planned for a light that then turns green
      count too). The caller supplies `planned_stop` (a callable
      returning the distance to the planned stop, or None). Default end:
      on_seconds.
  curve_entry   {"mode": "curve_entry", "steer_rad": 0.04, "rate_rad_s": 0.02,
                 "min_speed_mps": 2, "where": "any"}
      Fires on the rising edge of |steering_tire_angle| through steer_rad
      while it is still growing faster than rate_rad_s, at >= min_speed_mps.
      where: "any" | "outside_turns" (excludes turn_zones, i.e. gentle
      curves and lane changes only). Default end: on_seconds. On the test
      routes (dry run 2026-11-28) it fires almost only at intersection turn
      entries, which these sharp turns start at 2-3 m/s (hence the 2 m/s
      floor); gentle curves / lane changes need ~0.012 rad and are then
      mixed with lane-keeping corrections, so "outside_turns" is rare.

Common keys: max_cycles (default 1: one onset per trial), end
("duration" | "turn_end" | "before_turn"), release_ttt_s (8), release_m (30),
max_on_seconds (120, cap for turn_end / before_turn).
"""
import json
import math
import os
from typing import Dict, List, Optional

import numpy as np

_REPO_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DEFAULT_ROUTE_ARCS_FILE = os.path.join(_REPO_DIR, 'experiments', 'configs', 'route_arcs.json')
GATE_MODES = ('time_to_turn', 'none_within', 'braking', 'curve_entry')
HAZARD_KINDS = ('turn', 'curve', 'tl')
TL_APPROACH_M = 45.0     # stop line ~33 m before the light position on goal_007 (s 595 vs 628) + margin
CURVE_BEFORE_M, CURVE_AFTER_M = 10.0, 20.0

GATE_DEFAULTS = {
    'time_to_turn': {'ttt_s': 6.0, 'tol_s': 1.5, 'min_speed_mps': 1.0},
    'none_within': {'none_s': 20.0, 'min_speed_mps': 6.0, 'speed_floor_mps': 11.11, 'clear_of': ['turn']},
    'braking': {'decel_mps2': 0.8, 'hold_s': 0.5, 'min_speed_mps': 3.0, 'turn_exclusion_m': 40.0,
                'require_planned_stop': True, 'stop_within_m': 40.0},
    'curve_entry': {'steer_rad': 0.04, 'rate_rad_s': 0.02, 'min_speed_mps': 2.0, 'where': 'any'},
}
COMMON_DEFAULTS = {'max_cycles': 1, 'release_ttt_s': 8.0, 'release_m': 30.0, 'max_on_seconds': 120.0}


def gate_config(cfg: dict) -> dict:
    """cfg with defaults filled in (raises on an unknown mode)."""
    mode = cfg.get('mode')
    if mode not in GATE_MODES:
        raise ValueError(f'onset_gate mode {mode!r} not in {GATE_MODES}')
    out = {**COMMON_DEFAULTS, **GATE_DEFAULTS[mode], **cfg}
    bad = set(out.get('clear_of', ())) - set(HAZARD_KINDS)
    if bad or (mode == 'none_within' and 'turn' not in out['clear_of']):
        raise ValueError(f'onset_gate clear_of {out.get("clear_of")!r}: kinds from {HAZARD_KINDS}, must include "turn"')
    return out


def default_end(mode: str, fault: str) -> str:
    if mode == 'none_within':
        return 'before_turn'
    if mode == 'time_to_turn' and fault in ('imu_scale_factor', 'imu_stuck_at'):
        return 'turn_end'
    return 'duration'


def needs_vehicle_status(cfg: dict) -> bool:
    return cfg.get('mode') in ('braking', 'curve_entry')


def needs_trajectory(cfg: dict) -> bool:
    return cfg.get('mode') == 'braking' and gate_config(cfg).get('require_planned_stop', False)


def planned_stop_distance(points_xyv, ego_xy, max_m: float = 200.0) -> Optional[float]:
    """Distance along a planned trajectory [(x, y, v), ...] from the point
    nearest ego to the first point with v < 0.1 m/s, or None."""
    if not points_xyv:
        return None
    P = np.asarray(points_xyv, dtype=float)
    i0 = int(np.argmin(np.hypot(P[:, 0] - ego_xy[0], P[:, 1] - ego_xy[1])))
    seg = np.hypot(np.diff(P[i0:, 0]), np.diff(P[i0:, 1]))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    stop = np.where(P[i0:, 2] < 0.1)[0]
    if not len(stop) or s[stop[0]] > max_m:
        return None
    return float(s[stop[0]])


# ── Route geometry ───────────────────────────────────────────────────────────

class RouteGeometry:
    """Arc-length polyline of one goal's planned route plus its turns."""

    def __init__(self, xy, step_m: float, turns: List[dict], curved_s=(), tl_s=()):
        self.xy = np.asarray(xy, dtype=float)
        self.step_m = float(step_m)
        self.turns = sorted(turns, key=lambda t: t['s_start'])
        self.length_m = (len(self.xy) - 1) * self.step_m
        hz = [{'kind': 'turn', 'idx': t['idx'], 's_start': t['s_start'], 's_end': t['s_end']} for t in self.turns]
        hz += [{'kind': 'curve', 's': s, 's_start': s - CURVE_BEFORE_M, 's_end': s + CURVE_AFTER_M} for s in curved_s]
        hz += [{'kind': 'tl', 's': s, 's_start': s - TL_APPROACH_M, 's_end': s + 5.0} for s in tl_s]
        self.hazards = sorted(hz, key=lambda h: h['s_start'])

    def next_hazard(self, s: float, kinds=('turn',)) -> Optional[dict]:
        for h in self.hazards:
            if h['kind'] in kinds and h['s_start'] > s:
                return h
        return None

    def in_hazard(self, s: float, kinds=('turn',)) -> Optional[dict]:
        for h in self.hazards:
            if h['kind'] in kinds and h['s_start'] <= s <= h['s_end']:
                return h
        return None

    def next_turn(self, s: float) -> Optional[dict]:
        for t in self.turns:
            if t['s_start'] > s:
                return t
        return None

    def in_turn(self, s: float) -> Optional[dict]:
        for t in self.turns:
            if t['s_start'] <= s <= t['s_end']:
                return t
        return None


def load_route_arcs(goal_ids: Optional[List[str]] = None,
                    path: str = DEFAULT_ROUTE_ARCS_FILE) -> Dict[str, RouteGeometry]:
    """{goal_id: RouteGeometry}; {} if the file is missing (callers log it)."""
    try:
        with open(path) as f:
            data = json.load(f)
    except (OSError, json.JSONDecodeError):
        return {}
    out = {}
    for gid, g in data.get('goals', {}).items():
        if goal_ids and gid not in goal_ids:
            continue
        out[gid] = RouteGeometry(g['xy'], data.get('step_m', 1.0), g['turns'],
                                 g.get('curved_road_s', ()), g.get('tl_s', ()))
    return out


class RouteProgress:
    """Causal arc-length tracker: windowed nearest-segment projection around
    the last estimate, so a route that passes the same place twice (or a
    parallel road) cannot make s jump. Re-initialised on a trial reset."""
    BACK_M, AHEAD_M, INIT_M, OFF_ROUTE_M = 5.0, 40.0, 80.0, 12.0

    def __init__(self, geom: RouteGeometry):
        self.g = geom
        self.reset()

    def reset(self):
        self.s: Optional[float] = None
        self.lateral_m = float('nan')
        self.off_route = False

    def _project(self, x, y, i0, i1):
        P = self.g.xy[i0:i1 + 1]
        if len(P) < 2:
            return None, float('inf')
        A, B = P[:-1], P[1:]
        AB = B - A
        L2 = np.maximum((AB * AB).sum(1), 1e-12)
        q = np.array([x, y])
        u = np.clip(((q - A) * AB).sum(1) / L2, 0.0, 1.0)
        C = A + AB * u[:, None]
        d = np.hypot(C[:, 0] - x, C[:, 1] - y)
        j = int(np.argmin(d))
        return (i0 + j + u[j]) * self.g.step_m, float(d[j])

    def update(self, x: float, y: float) -> Optional[float]:
        n = len(self.g.xy)
        st = self.g.step_m
        if self.s is None:
            s, d = self._project(x, y, 0, min(n - 1, int(self.INIT_M / st)))
            if d > self.OFF_ROUTE_M:      # not at the route start: global search
                s, d = self._project(x, y, 0, n - 1)
        else:
            i0 = max(0, int((self.s - self.BACK_M) / st))
            i1 = min(n - 1, int((self.s + self.AHEAD_M) / st) + 1)
            s, d = self._project(x, y, i0, i1)
        self.lateral_m = d
        self.off_route = d > self.OFF_ROUTE_M
        if s is not None and not self.off_route:
            self.s = s if self.s is None else max(s, self.s - self.BACK_M)
        return self.s


# ── Gate ─────────────────────────────────────────────────────────────────────

class OnsetGate:
    """Evaluated on every pose / vehicle-status update. `fired` counts
    firings (edge events); `snapshot` holds the quantities at the last one.
    `state()` is the live picture for end conditions and logging."""

    def __init__(self, cfg: dict, geom: Optional[RouteGeometry]):
        self.cfg = gate_config(cfg)
        self.mode = self.cfg['mode']
        self.geom = geom
        self.planned_stop = None        # callable -> distance to planned stop (m) or None
        self.progress = RouteProgress(geom) if geom is not None else None
        self.reset()

    def reset(self):
        if self.progress:
            self.progress.reset()
        self.fired = 0
        self.snapshot: dict = {}
        self.v = 0.0                    # speed used for ttt (vehicle status if fed, else GT)
        self._v_status_t: Optional[float] = None
        self.accel = 0.0
        self._v_hist: List[tuple] = []  # (t, v) for the finite-difference accel
        self._decel_since: Optional[float] = None
        self._braking_latched = False
        self.steer = 0.0
        self._steer_prev: Optional[tuple] = None
        self.steer_rate = 0.0
        self._steer_latched = False
        self._used_turns = set()
        self._straight_latched = False

    # inputs ------------------------------------------------------------------
    def update_speed_gt(self, t: float, v: float):
        """Fallback speed (GT position deltas) when no vehicle status arrives."""
        if self._v_status_t is None or t - self._v_status_t > 1.0:
            self.v = 0.8 * self.v + 0.2 * v

    def update_velocity_status(self, t: float, v: float):
        self._v_status_t = t
        self.v = v
        self._v_hist.append((t, v))
        while self._v_hist and t - self._v_hist[0][0] > 0.3:
            self._v_hist.pop(0)
        if len(self._v_hist) >= 2 and self._v_hist[-1][0] - self._v_hist[0][0] > 0.15:
            (t0, v0), (t1, v1) = self._v_hist[0], self._v_hist[-1]
            self.accel = (v1 - v0) / (t1 - t0)
        if self.mode == 'braking':
            self._eval_braking(t)

    def update_steering(self, t: float, steer: float):
        if self._steer_prev is not None and t - self._steer_prev[0] > 1e-3:
            raw = (abs(steer) - abs(self._steer_prev[1])) / (t - self._steer_prev[0])
            self.steer_rate = 0.7 * self.steer_rate + 0.3 * raw
        self._steer_prev = (t, steer)
        self.steer = steer
        if self.mode == 'curve_entry':
            self._eval_curve(t)

    def update_pose(self, t: float, x: float, y: float):
        if self.progress:
            self.progress.update(x, y)
        if self.mode == 'time_to_turn':
            self._eval_ttt(t)
        elif self.mode == 'none_within':
            self._eval_straight(t)

    # live state ----------------------------------------------------------------
    def state(self) -> dict:
        s = self.progress.s if self.progress else None
        nt = self.geom.next_turn(s) if (self.geom and s is not None) else None
        d = (nt['s_start'] - s) if nt else None
        ttt = (d / self.v) if (d is not None and self.v > 0.3) else (None if d is None else float('inf'))
        cur = self.geom.in_turn(s) if (self.geom and s is not None) else None
        kinds = tuple(self.cfg.get('clear_of', ('turn',)))
        nh = self.geom.next_hazard(s, kinds) if (self.geom and s is not None) else None
        ih = self.geom.in_hazard(s, kinds) if (self.geom and s is not None) else None
        dh = (nh['s_start'] - s) if nh else None
        return {'s_m': s, 'dist_to_turn_m': d, 'ttt_s': ttt, 'speed_mps': self.v,
                'next_turn': nt['idx'] if nt else None, 'in_turn': cur['idx'] if cur else None,
                'dist_to_hazard_m': dh, 'next_hazard': nh['kind'] if nh else None,
                'in_hazard': ih['kind'] if ih else None,
                'accel_mps2': self.accel, 'steer_rad': self.steer, 'steer_rate_rad_s': self.steer_rate,
                'off_route': bool(self.progress.off_route) if self.progress else None}

    def _fire(self, t: float, **extra):
        self.fired += 1
        st = self.state()
        st.update(extra)
        st['t'] = t
        self.snapshot = {k: (round(v, 3) if isinstance(v, float) and math.isfinite(v) else
                             (None if isinstance(v, float) else v)) for k, v in st.items()}

    # evaluators ----------------------------------------------------------------
    def _eval_ttt(self, t):
        st = self.state()
        nt_idx, ttt = st['next_turn'], st['ttt_s']
        if nt_idx is None or ttt is None or nt_idx in self._used_turns or st['off_route']:
            return
        c = self.cfg
        if self.v < c['min_speed_mps'] or not math.isfinite(ttt):
            return
        if ttt < c['ttt_s'] - c['tol_s']:
            self._used_turns.add(nt_idx)          # window missed for this turn
            return
        if ttt <= c['ttt_s']:
            self._used_turns.add(nt_idx)
            self._fire(t, target_turn=nt_idx)

    def _eval_straight(self, t):
        st = self.state()
        c = self.cfg
        d = st['dist_to_hazard_m']
        ok = (st['s_m'] is not None and not st['off_route'] and st['in_hazard'] is None
              and self.v >= c['min_speed_mps']
              and (d is None or d / max(self.v, c['speed_floor_mps']) >= c['none_s']))
        if ok and not self._straight_latched:
            self._straight_latched = True
            self._fire(t, target_turn=st['next_turn'])
        elif not ok:
            self._straight_latched = False

    def _eval_braking(self, t):
        c = self.cfg
        if self.accel <= -c['decel_mps2'] and self.v >= c['min_speed_mps']:
            if self._decel_since is None:
                self._decel_since = t
        else:
            self._decel_since = None
            self._braking_latched = False
            return
        if self._braking_latched or t - self._decel_since < c['hold_s']:
            return
        st = self.state()
        d = st['dist_to_turn_m']
        if st['in_turn'] is not None or (d is not None and d < c['turn_exclusion_m']):
            return
        stop_d = None
        if c.get('require_planned_stop'):
            stop_d = self.planned_stop() if self.planned_stop else None
            if stop_d is None or stop_d > c['stop_within_m']:
                return                           # not braking to a stop (yet); re-checked next update
        self._braking_latched = True
        self._fire(t, planned_stop_m=stop_d)

    def _eval_curve(self, t):
        c = self.cfg
        a = abs(self.steer)
        if a < 0.5 * c['steer_rad']:
            self._steer_latched = False          # hysteresis: re-arm once straight again
            return
        if self._steer_latched or a < c['steer_rad'] or self.steer_rate < c['rate_rad_s']:
            return
        if self.v < c['min_speed_mps']:
            return
        st = self.state()
        if c['where'] == 'outside_turns' and st['in_turn'] is not None:
            return
        self._steer_latched = True
        self._fire(t)

    # end conditions ------------------------------------------------------------
    def end_reached(self, end: str, target_turn: Optional[int]) -> Optional[str]:
        """Reason string once the on-window should end, else None (duration
        ends are timed by the caller)."""
        st = self.state()
        if end == 'turn_end':
            if self.geom is None or st['s_m'] is None:
                return None
            tgt = target_turn if target_turn is not None else st['in_turn']
            if tgt is None:
                tgt = st['next_turn']
            if tgt is None:
                return 'no_turn_left'
            turn = next(tt for tt in self.geom.turns if tt['idx'] == tgt)
            return 'turn_end' if st['s_m'] >= turn['s_end'] else None
        if end == 'before_turn':
            # the next route feature in clear_of (default: turns only, as before)
            d = st['dist_to_hazard_m']
            ttt = (d / self.v) if (d is not None and self.v > 0.3) else (None if d is None else float('inf'))
            if st['in_hazard'] is not None:
                return f"in_{st['in_hazard']}"
            if d is not None and (d <= self.cfg['release_m'] or (ttt is not None and ttt <= self.cfg['release_ttt_s'])):
                return f"before_{st['next_hazard']}"
        return None
