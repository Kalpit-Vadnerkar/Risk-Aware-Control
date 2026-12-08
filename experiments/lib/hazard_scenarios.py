"""Step-2 hazard scenarios: geometry, causal triggers and actor motion (2026-12-07).

Pure Python + numpy, no ROS. `hazard_director.py` runs it live,
`experiments/scripts/dry_run_hazards.py` runs it on recorded drives, and
`experiments/scripts/test_hazard_scenarios.py` on synthetic ones. The same code decides
when and where the actor appears in all three (the pattern of `onset_gates.py`).

Design: docs/step2_perception_scenarios.md. One scripted actor per trial (a "puppet"),
spawned through AWSIM's RVIZNPCSpawner and moved frame by frame.

Scenario kinds (the `scenario:` block of a campaign in campaigns.yaml):

  stalled     H3. A vehicle stopped in the ego's lane at route arc length `spot_s`,
              lateral offset `offset_m` from the lane centre (+ = left). Spawned when the
              ego is `spawn_ahead_m` before it along the route (or, with `spawn_tta_s`,
              when the time to arrive at the current speed first falls below it).
              {kind: stalled, spot_s: 412, offset_m: 0.0, label: car,
               spawn_ahead_m: 70, max_tta_s: 15, hold_s: 20}
              (re-spawned before AWSIM's 30 s despawn while the ego is > 50 m away; see Stalled)
  lead_brake  H2. A vehicle `gap_m` ahead in the ego's lane, driving at the ego's speed at
              spawn for `cruise_s`, then braking at `decel_mps2` to a stop, held `hold_s`.
              Triggered on a straight (`spot_s` = start of the straight, `min_speed_mps`).
              {kind: lead_brake, spot_s: 120, gap_m: 20, decel_mps2: 5, cruise_s: 6,
               hold_s: 8, min_speed_mps: 6}
  cut_in      H1. A vehicle in the adjacent lane (`lane_offset_m`, + = left), `gap_m`
              ahead, at `speed_ratio` x the ego's speed; when its time gap to the ego falls
              below `ttc_trigger_s` (or right after `cruise_s`), it moves into the ego's lane
              over `lat_dur_s` (cosine profile, peak lateral speed pi/2 * offset / dur).
              {kind: cut_in, spot_s: 300, lane_offset_m: 3.2, gap_m: 12, speed_ratio: 0.8,
               lat_dur_s: 2.5, cruise_s: 3, min_speed_mps: 6}
  crossing    H4. A pedestrian standing at the kerb (`side`, `kerb_offset_m`) at `spot_s` steps out
              and crosses the ego's lane at `speed_mps` when the ego's time to arrive falls to
              `tta_trigger_s` (jaywalking: no crosswalk).
              {kind: crossing, side: left, kerb_offset_m: 2.6, speed_mps: 1.4, tta_trigger_s: 3.0}

The ground truth of the actor is what the director commands; there is no AWSIM
ground-truth object topic in this build. All poses are map frame (= AWSIM's MGRS frame:
`ROS2Utility.RosMGRSToUnityPosition` subtracts the scene's MGRS offset).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

# ── AWSIM RVIZNPCSpawner semantics (AWSIM-Labs 1.6.1, RVIZNPCSpawner.cs) ──────────────
# The spawner does NOT follow the DummyObject.ADD/MODIFY/DELETE enum:
#   action 0, label != 0  -> spawn (label 7 pedestrian, label 3 bus, any other a random car)
#                            moving straight at initial_state.twist.linear.x (NPCMovement)
#   action 0, label 0     -> delete every NPC this spawner made
#   action 1              -> move the LAST spawned NPC to the pose (applied in FixedUpdate
#                            only once the target is >= 0.1 m from the last applied one in
#                            x or y; yaw alone is not applied)
#   action 2              -> delete NPCs that were moved at least once
# Every spawned NPC is destroyed 30 s after spawning (despawnTime). The spawn position's
# height comes from a ray cast down from Unity y = 1.33 m: ground higher than that (map
# z > MGRS offset z + 1.33) and the spawn silently fails. One message is handled per
# physics frame, and the latest message wins, so the director leaves >= SPAWNER_GAP_S
# between a spawn / delete and the next message.
AWSIM_ACTION_SPAWN = 0
AWSIM_ACTION_MOVE = 1
AWSIM_ACTION_DELETE_MOVED = 2
AWSIM_DESPAWN_S = 30.0
AWSIM_MOVE_MIN_M = 0.1
AWSIM_RAY_START_Y = 1.33
NISHISHINJUKU_MGRS_OFFSET = (81655.73, 50137.434, 42.49998)   # Nishishinjuku.prefab
SPAWNER_GAP_S = 0.2

# Autoware ObjectClassification labels
LABELS = {'unknown': 0, 'car': 1, 'truck': 2, 'bus': 3, 'trailer': 4, 'motorcycle': 5,
          'bicycle': 6, 'pedestrian': 7}
# Nominal footprints (length, width, height) for the ground truth. The real prefab sizes
# are measured in the pilot from centerpoint shapes; override with `shape: [l, w, h]`.
# label 3 spawns a bus in AWSIM, not a truck.
SHAPES = {'car': (4.5, 1.8, 1.5), 'bus': (11.0, 2.5, 3.2), 'pedestrian': (0.6, 0.6, 1.7)}
SPAWN_LABEL = {'car': 1, 'bus': 3, 'pedestrian': 7}


def spawn_ground_ok(map_z: float, offset_z: float = NISHISHINJUKU_MGRS_OFFSET[2]) -> bool:
    """True if AWSIM's spawn ray (from Unity y = 1.33 m down) can hit ground at map height z."""
    return (map_z - offset_z) < AWSIM_RAY_START_Y - 0.05


# ── Route frame ───────────────────────────────────────────────────────────────────────

class RouteFrame:
    """Arc length / lateral offset along a route polyline (route_arcs.json `xy`, which is
    the concatenated lanelet centrelines of the planned route). d > 0 is left of travel."""

    def __init__(self, xy):
        xy = np.asarray(xy, float)
        keep = np.r_[True, np.hypot(*np.diff(xy, axis=0).T) > 1e-6]
        self.xy = xy[keep]
        seg = np.diff(self.xy, axis=0)
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.s = np.r_[0.0, np.cumsum(self.seg_len)]
        self.t = seg / self.seg_len[:, None]
        self.length = float(self.s[-1])
        self._last = 0

    def _seg(self, s: float) -> int:
        return int(np.clip(np.searchsorted(self.s, s, side='right') - 1, 0, len(self.seg_len) - 1))

    def heading(self, s: float) -> float:
        tx, ty = self.t[self._seg(s)]
        return math.atan2(ty, tx)

    def pose(self, s: float, d: float = 0.0) -> Tuple[float, float, float]:
        """(x, y, yaw) at arc length s and lateral offset d. Past the ends it extrapolates."""
        i = self._seg(s)
        tx, ty = self.t[i]
        ds = s - self.s[i]
        x = self.xy[i, 0] + tx * ds - ty * d
        y = self.xy[i, 1] + ty * ds + tx * d
        return float(x), float(y), math.atan2(ty, tx)

    def project(self, x: float, y: float, window: Optional[Tuple[float, float]] = None
                ) -> Tuple[float, float]:
        """(s, d) of the nearest point on the route; `window` limits the search in s."""
        lo, hi = 0, len(self.seg_len)
        if window is not None:
            lo = max(0, self._seg(window[0]))
            hi = min(len(self.seg_len), self._seg(window[1]) + 1)
        p = np.array([x, y]) - self.xy[lo:hi]
        u = np.clip(np.einsum('ij,ij->i', p, self.t[lo:hi]), 0.0, self.seg_len[lo:hi])
        foot = self.xy[lo:hi] + u[:, None] * self.t[lo:hi]
        dist = np.hypot(*(np.array([x, y]) - foot).T)
        k = int(np.argmin(dist))
        tx, ty = self.t[lo + k]
        dx, dy = x - foot[k, 0], y - foot[k, 1]
        return float(self.s[lo + k] + u[k]), float(tx * dy - ty * dx)


class Progress:
    """Causal ego progress along the route: a windowed projection that never jumps back
    more than `back_m` (a route that passes near itself would otherwise alias)."""

    def __init__(self, frame: RouteFrame, back_m: float = 5.0, ahead_m: float = 60.0):
        self.f, self.back, self.ahead = frame, back_m, ahead_m
        self.s: Optional[float] = None
        self.d: Optional[float] = None

    def update(self, x: float, y: float) -> Tuple[float, float]:
        if self.s is None:
            s, d = self.f.project(x, y)
        else:
            s, d = self.f.project(x, y, (self.s - self.back, self.s + self.ahead))
        self.s, self.d = s, d
        return s, d


# ── Actor state ───────────────────────────────────────────────────────────────────────

@dataclass
class ActorState:
    """Commanded (= ground-truth) state of the puppet in the route frame."""
    s: float
    d: float
    v: float = 0.0          # along-route speed, m/s
    vd: float = 0.0         # lateral speed, m/s (+ left)
    a: float = 0.0          # along-route acceleration


@dataclass
class Event:
    kind: str                # 'spawn' | 'move' | 'delete' | 'refresh' | 'phase'
    t: float
    data: Dict = field(default_factory=dict)


def _cos_blend(u: float) -> Tuple[float, float]:
    """Smooth 0 -> 1 over u in [0, 1]: value and derivative wrt u."""
    u = min(max(u, 0.0), 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * u), 0.5 * math.pi * math.sin(math.pi * u)


# ── Scenarios ─────────────────────────────────────────────────────────────────────────

class Scenario:
    """Base class. Call `step(t, ego_s, ego_d, ego_v)` at the ego-pose rate (>= 10 Hz);
    it returns the events to send (spawn / move / delete) and keeps `actor` current.
    Phases: 'wait' -> 'active' -> 'done'. `end_reason` says why it finished."""

    kind = 'base'

    def __init__(self, cfg: dict, frame: RouteFrame):
        self.cfg = dict(cfg)
        self.f = frame
        self.label_name = cfg.get('label', 'car')
        if self.label_name not in SPAWN_LABEL:
            raise ValueError(f'label {self.label_name!r}: AWSIM can spawn {sorted(SPAWN_LABEL)}')
        self.shape = tuple(cfg.get('shape', SHAPES[self.label_name]))
        self.phase = 'wait'
        self.actor: Optional[ActorState] = None
        self.t_spawn: Optional[float] = None
        self.t_last_spawn: Optional[float] = None
        self.end_reason: Optional[str] = None
        self.trigger: Dict = {}
        self.max_s = float(cfg.get('max_wait_after_spot_m', 30.0))

    # helpers
    def actor_pose(self) -> Tuple[float, float, float]:
        a = self.actor
        x, y, yaw = self.f.pose(a.s, a.d)
        if a.v > 0.05:
            yaw += math.atan2(a.vd, a.v)
        return x, y, yaw

    def actor_velocity_xy(self) -> Tuple[float, float]:
        a = self.actor
        h = self.f.heading(a.s)
        return (a.v * math.cos(h) - a.vd * math.sin(h), a.v * math.sin(h) + a.vd * math.cos(h))

    def ground_truth(self, t: float) -> Optional[dict]:
        if self.actor is None or self.phase != 'active':
            return None
        x, y, yaw = self.actor_pose()
        vx, vy = self.actor_velocity_xy()
        return {'t': t, 'x': x, 'y': y, 'yaw': yaw, 'vx': vx, 'vy': vy, 's': self.actor.s,
                'd': self.actor.d, 'v': self.actor.v, 'a': self.actor.a,
                'label': LABELS[self.label_name], 'shape': list(self.shape)}

    def _spawn(self, t: float, ev: List[Event], refresh=False):
        x, y, yaw = self.actor_pose()
        ev.append(Event('refresh' if refresh else 'spawn', t,
                        {'x': x, 'y': y, 'yaw': yaw, 'label': SPAWN_LABEL[self.label_name],
                         'v': 0.0, 's': self.actor.s, 'd': self.actor.d}))
        self.t_last_spawn = t
        if not refresh:
            self.t_spawn = t
            self.phase = 'active'

    def _finish(self, t: float, reason: str, ev: List[Event]):
        if self.phase == 'active':
            ev.append(Event('delete', t, {'reason': reason}))
        self.phase, self.end_reason = 'done', reason

    def _despawn_guard(self, t: float, ev: List[Event]) -> bool:
        """AWSIM destroys the NPC 30 s after it spawned. Refresh (delete + respawn at the
        same pose) if configured, else finish with reason 'despawn'. True if finished."""
        if self.t_last_spawn is None or t - self.t_last_spawn < AWSIM_DESPAWN_S - 1.5:
            return False
        if self.cfg.get('refresh'):
            ev.append(Event('delete', t, {'reason': 'refresh'}))
            self._spawn(t + SPAWNER_GAP_S, ev, refresh=True)
            return False
        self._finish(t, 'despawn', ev)
        return True

    def step(self, t: float, ego_s: float, ego_d: float, ego_v: float) -> List[Event]:
        raise NotImplementedError

    def freeze_intent(self) -> 'Scenario':
        """For a COPY used as the scene oracle (2026-12-08): a manoeuvre that has not started yet
        never starts (the lead keeps cruising, the cut-in car keeps its lane, the pedestrian keeps
        standing). Once it has started, the copy plays it out exactly. A predictor can know what
        an actor is doing, not when it will decide to do it; without this the oracle foresaw the
        trigger, which no learned predictor could. Returns self."""
        return self


class Stalled(Scenario):
    """H3: a stopped vehicle in the ego's lane.

    Spawn: when the ego is within spawn_ahead_m of the spot AND its time to arrive at the
    current speed is <= max_tta_s (so a car waiting at a red light does not start the clock).
    Lifetime: AWSIM deletes an NPC 30 s after spawning. While the ego is farther than
    refresh_far_m the actor is re-spawned at the same pose before that (out of sensor range,
    so the gap is invisible); within it, the despawn ends the trial's interaction
    ('despawn', blocked time censored), unless refresh_near is set.
    hold_s counts from the ego's arrival (first within arrive_m); max_active_s caps the
    whole episode."""
    kind = 'stalled'

    def __init__(self, cfg, frame):
        super().__init__(cfg, frame)
        self.spot_s = float(cfg['spot_s'])
        self.offset = float(cfg.get('offset_m', 0.0))
        self.ahead = float(cfg.get('spawn_ahead_m', 70.0))
        self.tta = cfg.get('spawn_tta_s')                     # legacy: tta-only trigger
        self.max_tta = float(cfg.get('max_tta_s', 15.0))
        self.min_ahead = float(cfg.get('min_spawn_ahead_m', 25.0))
        self.hold = float(cfg.get('hold_s', 20.0))
        self.arrive_m = float(cfg.get('arrive_m', 40.0))
        self.far_m = float(cfg.get('refresh_far_m', 50.0))
        self.refresh_near = bool(cfg.get('refresh_near', False))
        self.max_active = float(cfg.get('max_active_s', 150.0))
        self.pass_m = float(cfg.get('pass_m', 8.0))
        self.t_arrive = None

    def step(self, t, ego_s, ego_d, ego_v):
        ev: List[Event] = []
        dist = self.spot_s - ego_s
        if self.phase == 'wait':
            if dist < self.min_ahead:
                self._finish(t, 'missed_spawn_window', ev)       # e.g. started past the spot
                return ev
            if self.tta is not None:
                fire = ego_v > 1.0 and dist / ego_v <= float(self.tta)
            else:
                fire = dist <= self.ahead and ego_v > 0.5 and dist / ego_v <= self.max_tta
            if fire:
                self.actor = ActorState(self.spot_s, self.offset)
                self.trigger = {'ego_s': ego_s, 'ego_v': ego_v, 'dist_m': dist,
                                'tta_s': dist / ego_v if ego_v > 0.1 else None}
                self._spawn(t, ev)
            return ev
        if self.phase != 'active':
            return ev
        if self.t_arrive is None and dist <= self.arrive_m:
            self.t_arrive = t
            ev.append(Event('phase', t, {'phase': 'arrived', 'dist_m': dist, 'ego_v': ego_v}))
        if ego_s > self.spot_s + self.shape[0] / 2 + self.pass_m:
            self._finish(t, 'passed', ev)
        elif self.t_arrive is not None and t - self.t_arrive >= self.hold:
            self._finish(t, 'hold_elapsed', ev)
        elif t - self.t_spawn >= self.max_active:
            self._finish(t, 'max_active', ev)
        elif self._refresh_early(t, dist, ego_v):
            ev.append(Event('delete', t, {'reason': 'refresh'}))
            self._spawn(t + SPAWNER_GAP_S, ev, refresh=True)
        elif t - self.t_last_spawn >= AWSIM_DESPAWN_S - 1.5:
            if dist > self.far_m or self.refresh_near or self.cfg.get('refresh'):
                ev.append(Event('delete', t, {'reason': 'refresh'}))
                self._spawn(t + SPAWNER_GAP_S, ev, refresh=True)
            else:
                self._finish(t, 'despawn', ev)
        return ev


    def _refresh_early(self, t, dist, ego_v) -> bool:
        """While the ego is still far, re-spawn early if the actor would otherwise reach AWSIM's
        30 s limit before the ego can arrive and spend ~10 s with it (a red light between the
        spawn and the spot): age + dist / max(v, 2) + 10 > 28.5 s, and age >= 8 s so a stopped
        ego does not cause a refresh every step."""
        age = t - self.t_last_spawn
        if dist <= self.far_m or age < 8.0:
            return False
        return age + dist / max(ego_v, 2.0) + 10.0 > AWSIM_DESPAWN_S - 1.5


class LeadBrake(Scenario):
    """H2: a lead vehicle that brakes hard to a stop."""
    kind = 'lead_brake'

    def __init__(self, cfg, frame):
        super().__init__(cfg, frame)
        self.spot_s = float(cfg['spot_s'])
        self.spot_end = float(cfg.get('spot_end_s', self.spot_s + 150.0))
        self.gap = float(cfg.get('gap_m', 20.0))
        self.decel = float(cfg.get('decel_mps2', 5.0))
        self.cruise = float(cfg.get('cruise_s', 6.0))
        self.hold = float(cfg.get('hold_s', 8.0))
        self.vmin = float(cfg.get('min_speed_mps', 6.0))
        self.v0 = 0.0
        self.t_brake: Optional[float] = None
        self._t = None

    def step(self, t, ego_s, ego_d, ego_v):
        ev: List[Event] = []
        if self.phase == 'wait':
            if ego_s > self.spot_end - self.gap - 20:
                self._finish(t, 'missed_spawn_window', ev)
                return ev
            if ego_s >= self.spot_s and ego_v >= self.vmin:
                self.v0 = ego_v
                self.actor = ActorState(ego_s + self.gap + self.shape[0] / 2, 0.0, ego_v)
                self.trigger = {'ego_s': ego_s, 'ego_v': ego_v, 'gap_m': self.gap}
                self._spawn(t, ev)
                self._t = t
            return ev
        if self.phase != 'active':
            return ev
        dt = max(0.0, t - self._t)
        self._t = t
        a = self.actor
        el = t - self.t_spawn
        if el < self.cruise:
            a.a = 0.0
        else:
            if self.t_brake is None:
                self.t_brake = t
                ev.append(Event('phase', t, {'phase': 'brake', 'v': a.v, 's': a.s, 'ego_s': ego_s,
                                             'ego_v': ego_v, 'gap_m': a.s - self.shape[0] / 2 - ego_s}))
            a.a = -self.decel if a.v > 0 else 0.0
        v_new = max(0.0, a.v + a.a * dt)
        a.s += 0.5 * (a.v + v_new) * dt
        a.v = v_new
        if a.v == 0.0:
            a.a = 0.0
        ev.append(Event('move', t, self._move_data()))
        stop_t = (self.t_brake + self.v0 / self.decel) if self.t_brake is not None else None
        if ego_s > a.s + self.shape[0] / 2 + 8.0:
            self._finish(t, 'passed', ev)
        elif stop_t is not None and t > stop_t + self.hold:
            self._finish(t, 'hold_elapsed', ev)
        else:
            self._despawn_guard(t, ev)
        return ev

    def freeze_intent(self):
        if self.t_brake is None:
            self.cruise = math.inf
        return self

    def _move_data(self):
        x, y, yaw = self.actor_pose()
        return {'x': x, 'y': y, 'yaw': yaw, 'label': SPAWN_LABEL[self.label_name],
                's': self.actor.s, 'd': self.actor.d, 'v': self.actor.v}


class CutIn(Scenario):
    """H1: a vehicle from the adjacent lane cuts in ahead of the ego."""
    kind = 'cut_in'

    def __init__(self, cfg, frame):
        super().__init__(cfg, frame)
        self.spot_s = float(cfg['spot_s'])
        self.spot_end = float(cfg.get('spot_end_s', self.spot_s + 150.0))
        self.lane = float(cfg.get('lane_offset_m', 3.2))
        self.gap = float(cfg.get('gap_m', 12.0))
        self.ratio = float(cfg.get('speed_ratio', 0.8))
        self.lat_dur = float(cfg.get('lat_dur_s', 2.5))
        self.cruise = float(cfg.get('cruise_s', 3.0))
        self.ttc_trigger = cfg.get('ttc_trigger_s')
        self.vmin = float(cfg.get('min_speed_mps', 6.0))
        self.hold = float(cfg.get('hold_s', 10.0))
        self.v_lead = 0.0
        self.t_lat: Optional[float] = None
        self._t = None
        # latest cut-in (2026-12-08): the manoeuvre must finish inside the straight; a slow ego
        # never brings the TTC down to the trigger and the actor otherwise drove on at the lane
        # offset into the next turn (off the road)
        self.latest_s = self.spot_end - 5.0

    def freeze_intent(self):
        if self.t_lat is None:
            self.ttc_trigger, self.cruise, self.latest_s = None, math.inf, math.inf
        return self

    def step(self, t, ego_s, ego_d, ego_v):
        ev: List[Event] = []
        if self.phase == 'wait':
            if ego_s > self.spot_end - self.gap - 30:
                self._finish(t, 'missed_spawn_window', ev)
                return ev
            if ego_s >= self.spot_s and ego_v >= self.vmin:
                self.v_lead = self.ratio * ego_v
                self.actor = ActorState(ego_s + self.gap + self.shape[0] / 2, self.lane, self.v_lead)
                self.trigger = {'ego_s': ego_s, 'ego_v': ego_v, 'gap_m': self.gap, 'v_lead': self.v_lead}
                self._spawn(t, ev)
                self._t = t
            return ev
        if self.phase != 'active':
            return ev
        dt = max(0.0, t - self._t)
        self._t = t
        a = self.actor
        a.s += a.v * dt
        if self.t_lat is None:
            gap = a.s - self.shape[0] / 2 - ego_s
            closing = ego_v - a.v
            ttc = gap / closing if closing > 0.1 else math.inf
            go = (t - self.t_spawn >= self.cruise) if self.ttc_trigger is None else \
                (t - self.t_spawn >= 0.5 and ttc <= float(self.ttc_trigger))
            go = go or a.s + a.v * self.lat_dur >= self.latest_s
            if go:
                self.t_lat = t
                ev.append(Event('phase', t, {'phase': 'cut_in', 'gap_m': gap, 'ttc_s': ttc,
                                             'ego_v': ego_v, 'v_lead': a.v}))
        if self.t_lat is not None:
            u = (t - self.t_lat) / self.lat_dur
            b, db = _cos_blend(u)
            a.d = self.lane * (1.0 - b)
            a.vd = -self.lane * db / self.lat_dur if u < 1.0 else 0.0
        ev.append(Event('move', t, {'x': self.actor_pose()[0], 'y': self.actor_pose()[1],
                                    'yaw': self.actor_pose()[2], 'label': SPAWN_LABEL[self.label_name],
                                    's': a.s, 'd': a.d, 'v': a.v}))
        if ego_s > a.s + self.shape[0] / 2 + 8.0:
            self._finish(t, 'passed', ev)
        elif self.t_lat is not None and t - self.t_lat > self.lat_dur + self.hold:
            self._finish(t, 'hold_elapsed', ev)
        else:
            self._despawn_guard(t, ev)
        return ev


class Crossing(Scenario):
    """H4: a pedestrian steps off the kerb and crosses the ego's path.

    Spawned standing at the kerb (`side` left | right of the ego's lane, `kerb_offset_m` from the
    lane centre) at `spot_s` when the ego is `spawn_ahead_m` away. It starts walking straight across
    (perpendicular to the lane) at `speed_mps` when the ego's time to arrive at the crossing line
    first falls to `tta_trigger_s` (or the ego is within `trigger_dist_m`, or at the latest
    `max_wait_s` (8 s) after appearing: it does not wait for a car that stopped), and walks `cross_m`
    (default: kerb to the far side of the lane plus 1 m), then stands. AWSIM label 7; the spawner's
    own walker script is removed by the first move."""
    kind = 'crossing'

    def __init__(self, cfg, frame):
        cfg = dict(cfg)
        cfg.setdefault('label', 'pedestrian')
        super().__init__(cfg, frame)
        self.spot_s = float(cfg['spot_s'])
        self.side = 1.0 if cfg.get('side', 'left') == 'left' else -1.0
        self.kerb = float(cfg.get('kerb_offset_m', 2.6))
        self.speed = float(cfg.get('speed_mps', 1.4))
        self.tta = float(cfg.get('tta_trigger_s', 3.0))
        self.trigger_dist = float(cfg.get('trigger_dist_m', 8.0))
        self.max_wait = float(cfg.get('max_wait_s', 8.0))     # crosses anyway this long after appearing
        self.cross = float(cfg.get('cross_m', 2 * self.kerb + 1.0))
        self.ahead = float(cfg.get('spawn_ahead_m', 60.0))
        self.min_ahead = float(cfg.get('min_spawn_ahead_m', 20.0))
        self.hold = float(cfg.get('hold_s', 6.0))
        self.t_walk: Optional[float] = None
        self.t_done: Optional[float] = None
        self._t = None

    def freeze_intent(self):
        if self.t_walk is None:
            self.tta, self.trigger_dist, self.max_wait = -math.inf, -math.inf, math.inf
        return self

    def _pose(self):
        a = self.actor
        x, y, h = self.f.pose(a.s, a.d)
        walk_dir = -self.side                      # from the kerb towards and across the lane
        return x, y, h + walk_dir * math.pi / 2

    def actor_pose(self):
        return self._pose()

    def actor_velocity_xy(self):
        h = self.f.heading(self.actor.s)
        return (-self.actor.vd * math.sin(h), self.actor.vd * math.cos(h))

    def step(self, t, ego_s, ego_d, ego_v):
        ev: List[Event] = []
        dist = self.spot_s - ego_s
        if self.phase == 'wait':
            if dist < self.min_ahead:
                self._finish(t, 'missed_spawn_window', ev)
                return ev
            if dist <= self.ahead:
                self.actor = ActorState(self.spot_s, self.side * self.kerb, 0.0)
                self.trigger = {'ego_s': ego_s, 'ego_v': ego_v, 'dist_m': dist}
                self._spawn(t, ev)
                self._t = t
            return ev
        if self.phase != 'active':
            return ev
        dt = max(0.0, t - self._t)
        self._t = t
        a = self.actor
        if self.t_walk is None:
            tta = dist / ego_v if ego_v > 0.3 else math.inf
            if tta <= self.tta or dist <= self.trigger_dist or t - self.t_spawn >= self.max_wait:
                self.t_walk = t
                ev.append(Event('phase', t, {'phase': 'walk', 'tta_s': tta, 'dist_m': dist,
                                             'ego_v': ego_v, 'speed_mps': self.speed}))
        if self.t_walk is not None and self.t_done is None:
            walked = min(self.cross, self.speed * (t - self.t_walk))
            a.d = self.side * (self.kerb - walked)
            a.vd = -self.side * self.speed
            if walked >= self.cross:
                a.vd = 0.0
                self.t_done = t
            ev.append(Event('move', t, {'x': self._pose()[0], 'y': self._pose()[1], 'yaw': self._pose()[2],
                                        'label': SPAWN_LABEL[self.label_name], 's': a.s, 'd': a.d, 'v': 0.0}))
        if ego_s > self.spot_s + 8.0 and (self.t_done is not None or self.t_walk is None):
            self._finish(t, 'passed', ev)
        elif self.t_done is not None and t - self.t_done > self.hold:
            self._finish(t, 'hold_elapsed', ev)
        else:
            self._despawn_guard(t, ev)
        return ev


KINDS = {c.kind: c for c in (Stalled, LeadBrake, CutIn, Crossing)}


def make_scenario(cfg: dict, frame: RouteFrame) -> Scenario:
    if cfg.get('kind') not in KINDS:
        raise ValueError(f"scenario kind {cfg.get('kind')!r}; known: {sorted(KINDS)}")
    return KINDS[cfg['kind']](cfg, frame)


def resolve_spot(cfg: dict, goal_id: str, spots: Optional[dict]) -> dict:
    """A campaign may give `spot: <name>` instead of spot_s; look it up in
    scenario_spots.json (per goal). Returns a copy with spot_s (and spot_end_s,
    lane_offset_m when the spot has them)."""
    cfg = dict(cfg)
    if 'spot_s' in cfg and cfg.get('spot_s') is not None:
        return cfg
    name = cfg.get('spot')
    if not spots or goal_id not in spots.get('goals', {}):
        raise ValueError(f'no scenario spots for {goal_id}')
    want = {'crossing': 'lead_brake'}.get(cfg['kind'], cfg['kind'])   # crossing: on a clear straight
    cands = [s for s in spots['goals'][goal_id]['spots'] if s['kind'] == want
             and (name is None or s['name'] == name)]
    if not cands:
        raise ValueError(f'{goal_id}: no {cfg["kind"]} spot named {name!r}')
    sp = cands[0]
    cfg['spot_s'] = sp['s'] + (min(60.0, 0.6 * sp.get('length_m', 100.0)) if cfg['kind'] == 'crossing' else 0.0)
    cfg.setdefault('spot_end_s', sp.get('s_end', sp['s'] + 150.0))
    if cfg['kind'] == 'cut_in' and 'lane_offset_m' not in cfg and sp.get('adjacent_offset_m'):
        cfg['lane_offset_m'] = sp['adjacent_offset_m']
    cfg['spot_name'] = sp['name']
    return cfg


def footprint(x: float, y: float, yaw: float, length: float, width: float,
              rear_overhang: Optional[float] = None) -> np.ndarray:
    """4x2 corners of a box. With rear_overhang None the box is centred on (x, y); else
    (x, y) is the rear-axle point (the ego's base_link) and the box spans
    [-rear_overhang, length - rear_overhang] along the heading."""
    c, s = math.cos(yaw), math.sin(yaw)
    if rear_overhang is None:
        xs = (-length / 2, length / 2)
    else:
        xs = (-rear_overhang, length - rear_overhang)
    pts = [(xs[1], width / 2), (xs[1], -width / 2), (xs[0], -width / 2), (xs[0], width / 2)]
    return np.array([(x + c * u - s * v, y + s * u + c * v) for u, v in pts])
