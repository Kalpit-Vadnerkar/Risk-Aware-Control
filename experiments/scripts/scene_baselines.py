#!/usr/bin/env python3
"""Non-learned prediction baselines for other road agents on the nominal scene cache (2026-11-29).

Purpose: the honest models a learned scene-centric predictor (SMART / QCNet / SIMPL class) has to
beat before it is used as the supervisor's world model, and how good they already are on AWSIM's
rule-based NPC traffic. Reads experiments/analysis/scene_cache/nominal__*.npz (format in
extract_scene_tracks.py) plus the recorded traffic-light state; never launches AWSIM/Autoware.

Predictors (0.5 s steps, 8 s horizon, output (n_agents, 16, 2) map-frame xy):
  cv        constant velocity along the perceived heading
  ctrv      constant turn rate and velocity, yaw rate fitted over the last 1 s of the track
  cv_fd     (extra) constant velocity from the finite-differenced track position (last 0.5 s)
  autoware  the recorded map_based_prediction path (highest confidence), held at its last point
            past its end (NaN steps counted in the report)
  lane      rule model: matched lanelet centreline (lateral offset decays over ~8 m), forks resolved
            by the successor whose heading best matches the CTRV-extrapolated heading (top-2 kept
            as modes -> lane_top2 = min over the two), IDM car-following on the lead in the path
            (another perceived vehicle or the ego, both simulated jointly with the same rule model),
            and a virtual stopped lead at a traffic-light stop line when the recorded light is
            red/amber and the stop is feasible (<= 3.5 m/s^2). Non-vehicles fall back to cv.
  lane_ego  as lane, but the ego is the recorded ego truth future (an oracle ego plan), projected
            onto each agent's path every 0.1 s, so the agent reacts (IDM) to the ego as a lead,
            including cut-ins. Same IDM parameters as lane.
IDM parameters (free-road mode, v0, T, s0, a, b) are fitted by coordinate descent on the train goals
of experiments/configs/goal_split_manifest.json ('train') and evaluated on the held-out ('cal') goals.

Supervisor-facing API:
  ctx = MapCtx(); params = load_params()
  predict(model, scene_state, ego_future=None, params=params, ctx=ctx) -> (n_agents, 16, 2)
  scene_state = {'agents': (n, 7) [x, y, yaw, v, label, length, width] (object centres),
                 'ego': (x, y, yaw, v) ego base_link (rear axle) pose,
                 'history': optional list of (m_i, 4) [t, x, y, yaw] per agent, last row = now,
                 'tl': optional {traffic_light_group_id: [(color, shape), ...]},
                 'aw_pred': optional (n, 16, 2) for model 'autoware'}
  ego_future: (80, >=3) [x, y, yaw(, v)] rear-axle pose at t+0.1 .. t+8.0 s (required for lane_ego).

CLI (source ROS + autoware + .venv first; see CLAUDE.md):
  python3 experiments/scripts/scene_baselines.py tl     [--jobs 6]   # traffic-light state from bags -> cache
  python3 experiments/scripts/scene_baselines.py prep   [--jobs 6]   # per-trial geometry/situations -> cache
  python3 experiments/scripts/scene_baselines.py fit                 # IDM coordinate descent on train goals
  python3 experiments/scripts/scene_baselines.py eval                # metrics -> results.json + report.md
  python3 experiments/scripts/scene_baselines.py spot  [--key ...]   # plot/print one real scene
  python3 experiments/scripts/scene_baselines.py all   [--jobs 6]
Outputs: experiments/analysis/scene_baselines/{cache/, idm_fit.json, results.json, report.md, spot_*.png}
Caches are keyed by trial and CACHE_VERSION; pass --force to rebuild.
"""
import argparse
import glob
import json
import math
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
WORKSPACE = os.path.dirname(REPO)
sys.path.insert(0, os.path.join(REPO, 'experiments', 'lib'))
SCENE_CACHE = os.path.join(REPO, 'experiments', 'analysis', 'scene_cache')
OUT = os.path.join(REPO, 'experiments', 'analysis', 'scene_baselines')
CACHE = os.path.join(OUT, 'cache')
DATA = os.path.join(REPO, 'experiments', 'data')
MAP_FILE = os.path.join(WORKSPACE, 'Map', 'nishishinjuku_autoware_map', 'lanelet2_map.osm')
SPLIT_FILE = os.path.join(REPO, 'experiments', 'configs', 'goal_split_manifest.json')
TL_TOPIC = '/perception/traffic_light_recognition/traffic_signals'
CACHE_VERSION = 5

DT_OUT, H_STEPS = 0.5, 16          # output: 0.5 s x 16 = 8 s
DT_SIM, K_SIM = 0.1, 80
SUB = int(round(DT_OUT / DT_SIM))
HORIZONS = (2, 4, 6, 8)
MISS_M = 2.0
GAP_MAX = 0.5                      # track gap that breaks a future / history
PATH_RES, PATH_P = 1.0, 240        # rule-model path: 1 m spacing, 240 m
LAT_TOL = 1.75                     # "in my lane" lateral tolerance (m)
HEAD_TOL = math.radians(60)
MATCH_HEAD = 0.8                   # rad, lanelet heading match
MATCH_R = 3.0
STOP_DECEL_MAX = 3.5               # a red/amber stop is attempted only if feasible below this decel
OFFSET_DECAY_M = 8.0
VEHICLE_LABELS = (1, 2, 3, 4, 5, 6)
LABEL_NAMES = {0: 'UNKNOWN', 1: 'CAR', 2: 'TRUCK', 3: 'BUS', 4: 'TRAILER', 5: 'MOTORCYCLE', 6: 'BICYCLE',
               7: 'PEDESTRIAN'}
# AWSIM Lexus (awsim_labs_vehicle_description/vehicle_info.param.yaml): base_link = rear axle
EGO_LEN, EGO_WID = 1.1 + 2.79 + 1.0, 1.64 + 2 * 0.128
EGO_CENTER_OFF = (2.79 + 1.0 - 1.1) / 2
# TrafficLightElement
RED, AMBER, GREEN = 1, 2, 3
CIRCLE, LEFT_A, RIGHT_A, UP_A, UPLEFT_A, UPRIGHT_A = 1, 2, 3, 4, 5, 6
SITS = ('a_follower', 'b_leader', 'c_adjacent', 'd_signal', 'e_stationary', 'f_other')
STATIONARY_V = 0.5
MODELS = ('cv', 'ctrv', 'cv_fd', 'autoware', 'lane', 'lane_top2', 'lane_ego')
DEFAULT_PARAMS = {'v0_mode': 'cruise', 'v0': 10.0, 'v0_factor': 0.8, 'T': 1.2, 's0': 2.5, 'a': 1.0, 'b': 2.0,
                  'hold_stopped': False, 'infer_red': False}


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ───────────────────────────── simple kinematic predictors ─────────────────────────────
def _tq():
    return (np.arange(H_STEPS) + 1) * DT_OUT


def cv_predict(x, y, yaw, v):
    """(n,) arrays -> (n, 16, 2) constant velocity along heading."""
    x, y, yaw, v = (np.atleast_1d(np.asarray(z, float)) for z in (x, y, yaw, v))
    t = _tq()[None, :]
    return np.stack([x[:, None] + v[:, None] * np.cos(yaw)[:, None] * t,
                     y[:, None] + v[:, None] * np.sin(yaw)[:, None] * t], -1)


def ctrv_predict(x, y, yaw, v, w):
    """Constant turn rate & velocity; |w| < 1e-3 reduces to CV."""
    x, y, yaw, v, w = (np.atleast_1d(np.asarray(z, float)) for z in (x, y, yaw, v, w))
    t = _tq()[None, :]
    small = np.abs(w) < 1e-3
    ws = np.where(small, 1.0, w)[:, None]
    th = yaw[:, None] + ws * t
    px = x[:, None] + v[:, None] / ws * (np.sin(th) - np.sin(yaw)[:, None])
    py = y[:, None] + v[:, None] / ws * (np.cos(yaw)[:, None] - np.cos(th))
    out = np.stack([px, py], -1)
    cv = cv_predict(x, y, yaw, v)
    out[small] = cv[small]
    return out


def yaw_rate_from_history(hist, window=1.0, w_max=0.8):
    """hist (m, 4) t, x, y, yaw (last row = now). Least-squares slope of the unwrapped yaw over the
    last `window` s; heading flips of ~pi (perception box ambiguity) are folded out."""
    if hist is None or len(hist) < 3:
        return 0.0
    h = hist[hist[:, 0] >= hist[-1, 0] - window]
    if len(h) < 3 or h[-1, 0] - h[0, 0] < 0.3:
        return 0.0
    d = np.diff(h[:, 3])
    d = (d + np.pi / 2) % np.pi - np.pi / 2           # fold pi flips
    yw = np.concatenate([[0.0], np.cumsum(d)])
    tt = h[:, 0] - h[0, 0]
    w = np.polyfit(tt, yw, 1)[0]
    return float(np.clip(w, -w_max, w_max))


def fd_velocity(hist, window=0.5):
    if hist is None or len(hist) < 2:
        return None
    h = hist[hist[:, 0] >= hist[-1, 0] - window]
    if len(h) < 2 or h[-1, 0] - h[0, 0] < 0.2:
        return None
    dt = h[-1, 0] - h[0, 0]
    return (h[-1, 1] - h[0, 1]) / dt, (h[-1, 2] - h[0, 2]) / dt


# ───────────────────────────── map context ─────────────────────────────
class MapCtx:
    """Lanelet2 map (MGRSProjector(Origin(0,0)), the only projector that matches the AWSIM map frame),
    road-lanelet centrelines at 0.5 m, successor/predecessor/adjacent graph, traffic-light stop lines."""

    def __init__(self, map_file=MAP_FILE):
        import lanelet2
        import lanelet2.geometry as lg
        from autoware_lanelet2_extension_python.projection import MGRSProjector
        from scipy.spatial import cKDTree
        self.map, _ = lanelet2.io.loadRobust(map_file, MGRSProjector(lanelet2.io.Origin(0.0, 0.0)))
        rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                              lanelet2.traffic_rules.Participants.Vehicle)
        rg = lanelet2.routing.RoutingGraph(self.map, rules)
        lls = [ll for ll in self.map.laneletLayer
               if ('subtype' in ll.attributes and ll.attributes['subtype'] in ('road', 'road_shoulder'))]
        self.ids = [ll.id for ll in lls]
        self.idx = {i: k for k, i in enumerate(self.ids)}
        self.pts, self.arc, self.head, self.length, self.width = [], [], [], [], []
        self.speed_lim, self.turn = [], []
        for ll in lls:
            c = np.array([(p.x, p.y) for p in ll.centerline], float)
            seg = np.hypot(*np.diff(c, axis=0).T)
            cum = np.concatenate([[0], np.cumsum(seg)])
            L = cum[-1]
            q = np.linspace(0, L, max(2, int(math.ceil(L / 0.5)) + 1))
            p = np.stack([np.interp(q, cum, c[:, 0]), np.interp(q, cum, c[:, 1])], -1)
            d = np.gradient(p, axis=0)
            self.pts.append(p)
            self.arc.append(q)
            self.head.append(np.arctan2(d[:, 1], d[:, 0]))
            self.length.append(L)
            mid = ll.centerline[len(ll.centerline) // 2]
            self.width.append(2 * lg.distance(lg.to2D(ll.leftBound), lanelet2.core.BasicPoint2d(mid.x, mid.y)))
            sl = float(ll.attributes['speed_limit']) / 3.6 if 'speed_limit' in ll.attributes else 13.9
            self.speed_lim.append(sl)
            self.turn.append(ll.attributes['turn_direction'] if 'turn_direction' in ll.attributes else 'straight')
        self.length = np.array(self.length)
        self.width = np.array(self.width)
        self.speed_lim = np.array(self.speed_lim)
        n = len(lls)
        self.succ = [[] for _ in range(n)]
        self.prev = [[] for _ in range(n)]
        self.adj = [set() for _ in range(n)]
        for k, ll in enumerate(lls):
            for f in rg.following(ll):
                if f.id in self.idx:
                    self.succ[k].append(self.idx[f.id])
            for f in rg.previous(ll):
                if f.id in self.idx:
                    self.prev[k].append(self.idx[f.id])
            for fn in (rg.left, rg.right, rg.adjacentLeft, rg.adjacentRight):
                f = fn(ll)
                if f is not None and f.id in self.idx:
                    self.adj[k].add(self.idx[f.id])
        # traffic-light stop lines: (reg id == traffic_light_group_id, arc within this lanelet, turn dir)
        self.tl = [[] for _ in range(n)]
        for k, ll in enumerate(lls):
            for r in ll.regulatoryElements:
                if 'subtype' not in r.attributes or r.attributes['subtype'] != 'traffic_light':
                    continue
                try:
                    rl = r.parameters['ref_line']
                except Exception:
                    continue
                if not len(rl):
                    continue
                m = np.mean([(p.x, p.y) for p in rl[0]], axis=0)
                j = int(np.argmin(np.hypot(*(self.pts[k] - m).T)))
                self.tl[k].append((int(r.id), float(self.arc[k][j]), self.turn[k]))
        allp = np.concatenate(self.pts)
        self.g_lane = np.concatenate([np.full(len(p), k) for k, p in enumerate(self.pts)])
        self.g_arc = np.concatenate(self.arc)
        self.g_head = np.concatenate(self.head)
        self.g_pts = allp
        self.kd = cKDTree(allp)

    # -- matching
    def match(self, x, y, yaw):
        """Best road lanelet for a pose: (lane, arc, signed lateral, dyaw) or None. Cost = |lat| + 3|dyaw|,
        |dyaw| < 0.8 rad, |lat| < max(width/2 + 0.5, 1.5)."""
        cand = self.kd.query_ball_point((x, y), MATCH_R)
        if not cand:
            return None
        cand = np.asarray(cand)
        dx = x - self.g_pts[cand, 0]
        dy = y - self.g_pts[cand, 1]
        h = self.g_head[cand]
        lat = np.cos(h) * dy - np.sin(h) * dx
        lon = np.cos(h) * dx + np.sin(h) * dy
        dyaw = np.abs(wrap(yaw - h))
        lane = self.g_lane[cand]
        ok = (dyaw < MATCH_HEAD) & (np.abs(lat) < np.maximum(self.width[lane] / 2 + 0.5, 1.5)) & (np.abs(lon) < 0.6)
        if not ok.any():
            return None
        cost = np.where(ok, np.abs(lat) + 3 * dyaw, np.inf)
        j = int(np.argmin(cost))
        k = int(lane[j])
        arc = float(np.clip(self.g_arc[cand[j]] + lon[j], 0, self.length[k]))
        return k, arc, float(lat[j]), float(wrap(yaw - h[j]))

    # -- path enumeration
    def lane_sequences(self, k, arc0, need, max_leaves=16):
        out = []
        stack = [([k], self.length[k] - arc0)]
        while stack and len(out) < max_leaves:
            seq, L = stack.pop()
            nxt = self.succ[seq[-1]]
            if L >= need or not nxt or len(seq) > 25:
                out.append(seq)
                continue
            for s in nxt:
                if s not in seq:
                    stack.append((seq + [s], L + self.length[s]))
        return out

    def build_path(self, seq, arc0):
        """Centreline polyline from (seq[0], arc0) resampled at PATH_RES to PATH_P points (straight
        extension past the end) + stop lines [(arc, reg_id, turn)] with arcs relative to the start."""
        pts, cum0, tls = [], 0.0, []
        start = -arc0
        for n, k in enumerate(seq):
            p, a = self.pts[k], self.arc[k]
            if n == 0:
                sel = a > arc0
                p = np.vstack([[np.interp(arc0, a, self.pts[k][:, 0]), np.interp(arc0, a, self.pts[k][:, 1])],
                               self.pts[k][sel]])
            pts.append(p if n == 0 else p[1:])
            for rid, ta, turn in self.tl[k]:
                tls.append((start + ta, rid, turn))
            start += self.length[k]
        P = np.vstack(pts)
        seg = np.hypot(*np.diff(P, axis=0).T)
        keep = np.concatenate([[True], seg > 1e-6])
        P = P[keep]
        cum = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
        q = np.arange(PATH_P) * PATH_RES
        out = np.empty((PATH_P, 2))
        if len(P) < 2:
            return None, tls
        inside = q <= cum[-1]
        out[inside, 0] = np.interp(q[inside], cum, P[:, 0])
        out[inside, 1] = np.interp(q[inside], cum, P[:, 1])
        if (~inside).any():
            tvec = P[-1] - P[max(0, len(P) - 4)]
            tvec = tvec / (np.hypot(*tvec) + 1e-9)
            ext = q[~inside] - cum[-1]
            out[~inside] = P[-1] + ext[:, None] * tvec
        return out, tls


def path_heading(path):
    d = np.gradient(path, axis=0)
    return np.arctan2(d[:, 1], d[:, 0])


def project_on_path(path, ph, pts, yaws=None):
    """Project points (m, 2) on a PATH_RES polyline: arc, lateral, |dyaw| (nan if yaws None)."""
    d = np.hypot(path[None, :, 0] - pts[:, None, 0], path[None, :, 1] - pts[:, None, 1])
    j = np.argmin(d, axis=1)
    h = ph[j]
    dx = pts[:, 0] - path[j, 0]
    dy = pts[:, 1] - path[j, 1]
    arc = j * PATH_RES + np.cos(h) * dx + np.sin(h) * dy
    lat = np.cos(h) * dy - np.sin(h) * dx
    dyaw = np.abs(wrap(yaws - h)) if yaws is not None else np.full(len(pts), np.nan)
    # a projection onto the very first/last point is outside the path
    edge = (j == 0) & (arc < -1.0) | (j == PATH_P - 1)
    lat = np.where(edge, np.inf, lat)
    return arc, lat, dyaw


# ───────────────────────────── traffic lights ─────────────────────────────
def tl_decision(elems, turn):
    """elems [(color, shape)] of one group -> 'go' / 'stop' / 'unknown' for a lanelet turn direction."""
    if not elems:
        return 'unknown'
    greens = {s for c, s in elems if c == GREEN}
    if CIRCLE in greens:
        return 'go'
    want = {'left': {LEFT_A, UPLEFT_A}, 'right': {RIGHT_A, UPRIGHT_A}}.get(turn, {UP_A, UPLEFT_A, UPRIGHT_A})
    if greens & want:
        return 'go'
    if any(c in (RED, AMBER) for c, _ in elems):
        return 'stop'
    return 'unknown'


class TLTimeline:
    """Recorded /perception/traffic_light_recognition/traffic_signals (only groups the ego's camera
    pipeline tracks, i.e. on the ego's route)."""

    def __init__(self, arr):
        # arr (n, 4): stamp, group_id, color, shape  (one row per element; a msg with no groups -> gid -1)
        self.arr = arr
        self.stamps = np.unique(arr[:, 0]) if len(arr) else np.zeros(0)

    def at(self, t, max_age=1.0):
        if not len(self.stamps):
            return {}
        i = np.searchsorted(self.stamps, t, side='right') - 1
        if i < 0 or t - self.stamps[i] > max_age:
            return {}
        rows = self.arr[self.arr[:, 0] == self.stamps[i]]
        out = {}
        for _, g, c, s in rows:
            if g >= 0:
                out.setdefault(int(g), []).append((int(c), int(s)))
        return out


def _tl_extract(run_dir):
    import bag_access as BA
    parts = run_dir.rstrip('/').split(os.sep)
    key = f'{parts[-3]}__{parts[-2]}__{parts[-1]}'
    path = os.path.join(CACHE, f'tl__{key}.npz')
    if os.path.exists(path):
        return key, 'cached'
    rows = []
    for _topic, m, _t in BA.iter_messages(os.path.join(run_dir, 'rosbag'), [TL_TOPIC]):
        st = m.stamp.sec + m.stamp.nanosec * 1e-9
        if not m.traffic_light_groups:
            rows.append((st, -1, 0, 0))
        for g in m.traffic_light_groups:
            for e in g.elements:
                rows.append((st, g.traffic_light_group_id, e.color, e.shape))
    np.savez_compressed(path, tl=np.array(rows, float).reshape(-1, 4))
    return key, len(rows)


def load_tl(key):
    p = os.path.join(CACHE, f'tl__{key}.npz')
    if not os.path.exists(p):
        return TLTimeline(np.zeros((0, 4)))
    return TLTimeline(np.load(p)['tl'])


# ───────────────────────────── scene construction ─────────────────────────────
def _empty_entry():
    return dict(path=None, v0=0.0, L=4.5, vlim=13.9, idm=False, matched=False, lane=-1, lat0=0.0,
                stops=[], stop_arc=np.inf, stop_arc_inf=np.inf, lead=-1, lead_off=np.nan, lead_cos=1.0, ego_off=np.nan, is_ego=False, agent=-1, mode=0)


def _straight_path(x, y, yaw):
    q = np.arange(PATH_P) * PATH_RES
    return np.stack([x + q * math.cos(yaw), y + q * math.sin(yaw)], -1)


def build_scene(ctx, agents, ego, hists=None, tl=None, stop_decel=STOP_DECEL_MAX):
    """agents (n, 7) x, y, yaw, v, label, length, width; ego (x, y, yaw, v) rear-axle.
    Returns (entries list, info dict). Entry 0..: agent modes; last entry is the ego (rule-simulated in
    model 'lane'). Leads (static, at t0) are searched among vehicle mode-0 entries and the ego."""
    tl = tl or {}
    n = len(agents)
    entries, agent_modes, agent_match, yaw_corr = [], [], [], []
    ex = ego[0] + EGO_CENTER_OFF * math.cos(ego[2])
    ey = ego[1] + EGO_CENTER_OFF * math.sin(ego[2])
    allstate = [tuple(a[:4]) + (int(a[4]), a[5]) for a in agents] + [(ex, ey, ego[2], ego[3], 1, EGO_LEN)]
    for i, (x, y, yaw, v, lab, L) in enumerate(allstate):
        is_ego = i == n
        veh = lab in VEHICLE_LABELS
        mm = ctx.match(x, y, yaw) if veh else None
        if veh and mm is None:
            # perceived box heading of (mostly stopped) vehicles is sometimes pi-flipped: match the lane
            # direction instead and drive along it
            mm = ctx.match(x, y, yaw + np.pi)
            if mm is not None:
                mm = mm + (True,)
        elif mm is not None:
            mm = mm + (False,)
        agent_match.append(mm)
        modes = []
        if mm is None:
            e = _empty_entry()
            e.update(path=_straight_path(x, y, yaw), v0=float(v), L=float(L), idm=veh, is_ego=is_ego, agent=i)
            modes.append(e)
        else:
            k, arc0, lat0, _, flipped = mm
            if flipped:
                yaw = float(wrap(yaw + np.pi))
            h = hists[i] if (hists is not None and i < n) else None
            w = yaw_rate_from_history(h) if h is not None else 0.0
            need = min(PATH_P * PATH_RES - 1, max(40.0, 1.3 * v * 8 + 20))
            seqs = ctx.lane_sequences(k, arc0, need)
            look = max(5.0, min(2.0 * v, 30.0))
            target = yaw + float(np.clip(w * 2.0, -np.pi / 2, np.pi / 2))
            cands = []
            for seq in seqs:
                path, tls = ctx.build_path(seq, arc0)
                if path is None:
                    continue
                ph = path_heading(path)
                q = np.arange(PATH_P) * PATH_RES
                nrm = np.stack([-np.sin(ph), np.cos(ph)], -1)
                path = path + (lat0 * np.exp(-q / OFFSET_DECAY_M))[:, None] * nrm
                j = int(min(PATH_P - 1, round(look / PATH_RES)))
                cands.append((abs(float(wrap(ph[j] - target))), path, tls, seq))
            cands.sort(key=lambda c: c[0])
            chosen = cands[:1]
            for c in cands[1:]:
                jv = int(min(PATH_P - 1, max(10, 8 * v) / PATH_RES))
                if np.hypot(*(c[1][jv] - chosen[0][1][jv])) > 2.0:
                    chosen.append(c)
                    break
            for mi, (_sc, path, tls, seq) in enumerate(chosen):
                e = _empty_entry()
                e.update(path=path, v0=float(v), L=float(L), vlim=float(ctx.speed_lim[seq[0]]), idm=True,
                         matched=True, lane=k, lat0=lat0, stops=tls, is_ego=is_ego, agent=i, mode=mi)
                modes.append(e)
            if not modes:
                e = _empty_entry()
                e.update(path=_straight_path(x, y, yaw), v0=float(v), L=float(L), idm=True, is_ego=is_ego, agent=i)
                modes.append(e)
        yaw_corr.append(yaw)
        agent_modes.append(list(range(len(entries), len(entries) + len(modes))))
        entries.extend(modes)
    # stop lines: virtual stopped lead at the first red/amber line ahead that is feasible to stop at
    for e in entries:
        e['stop_arc'] = np.inf       # recorded red/amber only
        e['stop_arc_inf'] = np.inf   # + inferred red: light state unknown, agent (nearly) stopped <= 30 m before it
        e['tl_near'] = None          # (arc, decision, group) of first signalised stop line in [-2, 40] m
        for arc, rid, turn in sorted(e['stops']):
            if arc < -2.0:
                continue
            dec = tl_decision(tl.get(rid, []), turn)
            if e['tl_near'] is None and arc <= 40.0:
                e['tl_near'] = (arc, dec, rid)
            if arc < 0.0:
                continue
            dist = arc - e['L'] / 2
            if dec == 'stop':
                if e['v0'] < 1.0 or (dist > 0 and e['v0'] ** 2 / (2 * dist) <= stop_decel):
                    e['stop_arc'] = arc
                    if not np.isfinite(e['stop_arc_inf']):
                        e['stop_arc_inf'] = arc
                    break
            elif dec == 'unknown' and e['v0'] < 1.0 and dist <= 30.0 and not np.isfinite(e['stop_arc_inf']):
                e['stop_arc_inf'] = arc
    # static leads (vehicles' mode-0 entries + ego entry)
    lead_ids = [agent_modes[i][0] for i in range(n + 1) if allstate[i][4] in VEHICLE_LABELS]
    lp = np.array([[allstate[entries[j]['agent']][0], allstate[entries[j]['agent']][1]] for j in lead_ids])
    ly = np.array([yaw_corr[entries[j]['agent']] for j in lead_ids])
    for ei, e in enumerate(entries):
        if not e['idm'] or not len(lead_ids):
            continue
        ph = path_heading(e['path'])
        e['ph'] = ph
        arc, lat, dyaw = project_on_path(e['path'], ph, lp, ly)
        best = (np.inf, -1)
        for jj, j in enumerate(lead_ids):
            if entries[j]['agent'] == e['agent']:
                continue
            if 0.5 < arc[jj] < 150 and abs(lat[jj]) < LAT_TOL and dyaw[jj] < HEAD_TOL:
                if entries[j]['is_ego']:
                    e['ego_off'] = float(arc[jj])
                elif arc[jj] < best[0]:
                    best = (float(arc[jj]), j, math.cos(dyaw[jj]))
        if best[1] >= 0:
            e['lead'], e['lead_off'], e['lead_cos'] = best[1], best[0], best[2]
    info = dict(agent_modes=agent_modes, agent_match=agent_match, ego_entry=agent_modes[n][0], ego_center=(ex, ey))
    return entries, info


def ego_track_on_paths(entries, ego_future_c):
    """ego_future_c (K+1, 4) ego CENTRE x, y, yaw, v at t0, t0+0.1, ... Returns egoS, egoV (E, K+1),
    NaN where the ego is not in that entry's path corridor (lat < LAT_TOL, heading < 60 deg)."""
    E, K1 = len(entries), len(ego_future_c)
    S = np.full((E, K1), np.nan, np.float32)
    V = np.full((E, K1), np.nan, np.float32)
    lo = ego_future_c[:, :2].min(0) - 5
    hi = ego_future_c[:, :2].max(0) + 5
    for i, e in enumerate(entries):
        if not e['idm'] or e['is_ego']:
            continue
        p = e['path']
        inb = (p[:, 0] > lo[0]) & (p[:, 0] < hi[0]) & (p[:, 1] > lo[1]) & (p[:, 1] < hi[1])
        if not inb.any():
            continue
        ph = e.get('ph')
        if ph is None:
            ph = path_heading(p)
        arc, lat, dyaw = project_on_path(p, ph, ego_future_c[:, :2], ego_future_c[:, 2])
        ok = (np.abs(lat) < LAT_TOL) & (dyaw < HEAD_TOL) & (arc > -10)
        S[i, ok] = arc[ok]
        V[i, ok] = (ego_future_c[ok, 3] * np.cos(dyaw[ok]))
    return S, V


def ego_center_traj(ego_now, ego_future):
    """ego_now (x, y, yaw, v) + ego_future (K, >=3) rear-axle -> (K+1, 4) centre trajectory."""
    f = np.asarray(ego_future, float)
    if f.shape[1] < 4:
        p = np.vstack([np.asarray(ego_now[:2])[None], f[:, :2]])
        v = np.hypot(*np.diff(p, axis=0).T) / DT_SIM
        f = np.column_stack([f[:, :3], v])
    tr = np.vstack([np.asarray(ego_now, float)[None, :4], f[:, :4]])
    tr = tr.copy()
    tr[:, 0] += EGO_CENTER_OFF * np.cos(tr[:, 2])
    tr[:, 1] += EGO_CENTER_OFF * np.sin(tr[:, 2])
    return tr


# ───────────────────────────── batched IDM simulation ─────────────────────────────
def pack(entries_list, egoS_list=None, egoV_list=None):
    """Concatenate per-scene entries into flat arrays (lead indices re-based)."""
    keys = dict(v0=[], L=[], vlim=[], idm=[], lead=[], lead_off=[], lead_cos=[], ego_off=[], ego_idx=[],
                stop_arc=[], stop_arc_inf=[], is_ego=[])
    paths = []
    base = 0
    for si, ents in enumerate(entries_list):
        eidx = [i for i, e in enumerate(ents) if e['is_ego'] and e['mode'] == 0]
        eidx = base + eidx[0] if eidx else -1
        for e in ents:
            paths.append(e['path'].astype(np.float32))
            for k in ('v0', 'L', 'vlim', 'idm', 'lead_off', 'lead_cos', 'ego_off', 'stop_arc', 'stop_arc_inf',
                      'is_ego'):
                keys[k].append(e[k])
            keys['lead'].append(base + e['lead'] if e['lead'] >= 0 else -1)
            keys['ego_idx'].append(eidx)
        base += len(ents)
    out = {k: np.array(v) for k, v in keys.items()}
    out['path'] = np.stack(paths) if paths else np.zeros((0, PATH_P, 2), np.float32)
    if egoS_list is not None:
        out['egoS'] = np.concatenate(egoS_list) if egoS_list else np.zeros((0, K_SIM + 1), np.float32)
        out['egoV'] = np.concatenate(egoV_list) if egoV_list else np.zeros((0, K_SIM + 1), np.float32)
    return out


def _idm_acc(v, v0d, gap, dv, p):
    sstar = p['s0'] + np.maximum(0.0, v * p['T'] + v * dv / (2 * math.sqrt(p['a'] * p['b'])))
    gap = np.maximum(gap, 0.1)
    return p['a'] * (1 - (v / v0d) ** 4 - (sstar / gap) ** 2)


def simulate(pk, params, ego_mode='rule'):
    """Joint 1-D IDM along each entry's path. ego_mode 'rule' (model lane: ego = its own rule-model
    entry as a static lead) or 'oracle' (model lane_ego: ego = recorded future via egoS/egoV).
    Returns xy (E, 16, 2)."""
    p = params
    E = len(pk['v0'])
    v = pk['v0'].astype(float).copy()
    s = np.zeros(E)
    if p['v0_mode'] == 'cruise':
        v0d = np.maximum(v, 1e-3)
    elif p['v0_mode'] == 'max':
        v0d = np.maximum(v, p['v0'])
    else:   # 'limit'
        v0d = np.maximum(p['v0_factor'] * pk['vlim'], 0.3)
    if p.get('hold_stopped'):
        v0d = np.where(v < STATIONARY_V, 1e-3, v0d)   # stopped agents stay stopped unless pushed
    idm = pk['idm'].astype(bool)
    lead = pk['lead']
    hl = lead >= 0
    eg = pk['ego_idx']
    he = (~np.isnan(pk['ego_off'])) & (eg >= 0)
    stop = pk['stop_arc_inf'] if p.get('infer_red') else pk['stop_arc']
    hs = np.isfinite(stop)
    L = pk['L']
    out_s = np.zeros((E, H_STEPS))
    ego_len = EGO_LEN
    for k in range(1, K_SIM + 1):
        acc = p['a'] * (1 - (v / v0d) ** 4)
        if hl.any():
            li = lead[hl]
            gap = pk['lead_off'][hl] + s[li] * pk['lead_cos'][hl] - s[hl] - (L[hl] + L[li]) / 2
            acc[hl] = np.minimum(acc[hl], _idm_acc(v[hl], v0d[hl], gap, v[hl] - v[li] * pk['lead_cos'][hl], p))
        if ego_mode == 'rule' and he.any():
            ei = eg[he]
            gap = pk['ego_off'][he] + s[ei] - s[he] - (L[he] + ego_len) / 2
            acc[he] = np.minimum(acc[he], _idm_acc(v[he], v0d[he], gap, v[he] - v[ei], p))
        if ego_mode == 'oracle':
            es = pk['egoS'][:, k - 1]
            ok = ~np.isnan(es)
            ok[ok] &= (es[ok] > s[ok]) & (~pk['is_ego'][ok].astype(bool))
            if ok.any():
                gap = es[ok] - s[ok] - (L[ok] + ego_len) / 2
                acc[ok] = np.minimum(acc[ok], _idm_acc(v[ok], v0d[ok], gap, v[ok] - pk['egoV'][ok, k - 1], p))
        if hs.any():
            gap = stop[hs] - s[hs] - L[hs] / 2
            acc[hs] = np.minimum(acc[hs], _idm_acc(v[hs], v0d[hs], gap, v[hs], p))
        acc = np.clip(acc, -9.0, p['a'] * 1.0 + 1e-9)
        acc[~idm] = 0.0
        v = np.maximum(v + acc * DT_SIM, 0.0)
        s = s + v * DT_SIM
        if k % SUB == 0:
            out_s[:, k // SUB - 1] = s
    return path_points(pk['path'], out_s)


def path_points(paths, s):
    """paths (E, P, 2), s (E, H) arcs -> (E, H, 2)."""
    q = np.clip(s / PATH_RES, 0, PATH_P - 1 - 1e-6)
    i0 = np.floor(q).astype(int)
    f = (q - i0)[..., None]
    E = paths.shape[0]
    r = np.arange(E)[:, None]
    return paths[r, i0] * (1 - f) + paths[r, i0 + 1] * f


# ───────────────────────────── supervisor API ─────────────────────────────
_CTX = None


def get_ctx():
    global _CTX
    if _CTX is None:
        _CTX = MapCtx()
    return _CTX


def load_params(path=None):
    path = path or os.path.join(OUT, 'idm_fit.json')
    if os.path.exists(path):
        return json.load(open(path))['params']
    return dict(DEFAULT_PARAMS)


def predict(model, scene_state, ego_future=None, params=None, ctx=None, return_modes=False):
    """Predict every agent in one scene. model in cv / ctrv / cv_fd / autoware / lane / lane_ego.
    Returns (n_agents, 16, 2) map-frame xy at t+0.5 .. t+8.0 s (mode 0); with return_modes and model
    lane/lane_ego, also a (n_agents, 2, 16, 2) array of the top-2 modes (mode 1 NaN if no fork)."""
    ag = np.asarray(scene_state['agents'], float).reshape(-1, 7)
    hists = scene_state.get('history')
    n = len(ag)
    if model == 'cv':
        return cv_predict(ag[:, 0], ag[:, 1], ag[:, 2], ag[:, 3])
    if model == 'ctrv':
        w = [yaw_rate_from_history(hists[i]) if hists is not None else 0.0 for i in range(n)]
        return ctrv_predict(ag[:, 0], ag[:, 1], ag[:, 2], ag[:, 3], w)
    if model == 'cv_fd':
        out = cv_predict(ag[:, 0], ag[:, 1], ag[:, 2], ag[:, 3])
        for i in range(n):
            vel = fd_velocity(hists[i]) if hists is not None else None
            if vel is not None:
                out[i] = ag[i, :2] + np.outer(_tq(), vel)
        return out
    if model == 'autoware':
        aw = np.asarray(scene_state['aw_pred'], float).copy()
        return fill_hold(aw, ag[:, :2])
    if model not in ('lane', 'lane_ego'):
        raise ValueError(model)
    ctx = ctx or get_ctx()
    params = params or load_params()
    ego = np.asarray(scene_state['ego'], float)
    ents, info = build_scene(ctx, ag, ego, hists, scene_state.get('tl'))
    if model == 'lane_ego':
        if ego_future is None:
            raise ValueError('lane_ego needs ego_future (80, >=3) rear-axle x, y, yaw(, v)')
        S, V = ego_track_on_paths(ents, ego_center_traj(ego, ego_future))
        pk = pack([ents], [S], [V])
        xy = simulate(pk, params, 'oracle')
    else:
        pk = pack([ents])
        xy = simulate(pk, params, 'rule')
    out = np.stack([xy[info['agent_modes'][i][0]] for i in range(n)]) if n else np.zeros((0, H_STEPS, 2))
    if not return_modes:
        return out
    modes = np.full((n, 2, H_STEPS, 2), np.nan)
    for i in range(n):
        for m, j in enumerate(info['agent_modes'][i][:2]):
            modes[i, m] = xy[j]
    return out, modes


def fill_hold(aw, xy0):
    """Autoware path: NaN steps after the path end held at the last valid point (or current pos)."""
    aw = aw.copy()
    for i in range(len(aw)):
        last = xy0[i]
        for h in range(aw.shape[1]):
            if np.isnan(aw[i, h, 0]):
                aw[i, h] = last
            else:
                last = aw[i, h]
    return aw


# ───────────────────────────── per-trial preparation ─────────────────────────────
def trial_keys():
    return sorted(os.path.basename(f)[:-4] for f in glob.glob(os.path.join(SCENE_CACHE, 'nominal__*.npz')))


def key_goal(key):
    return key.split('__')[1]


def _track_segments(t):
    """Indices where a new contiguous segment starts (gap >= GAP_MAX)."""
    seg = np.zeros(len(t), int)
    seg[1:] = np.cumsum(np.diff(t) >= GAP_MAX)
    return seg


def _ego_interp(ego, tq):
    t = ego[:, 0]
    tq = np.clip(tq, t[0], t[-1])
    yaw = np.unwrap(ego[:, 3])
    return np.stack([np.interp(tq, t, ego[:, 1]), np.interp(tq, t, ego[:, 2]),
                     wrap(np.interp(tq, t, yaw)), np.interp(tq, t, ego[:, 4])], -1)


def _ego_lane_offsets(ctx, k, arc, horizon=70.0):
    """BFS along successors (+) and predecessors (-): lane -> offset of the lanelet START relative to
    the ego centre arc."""
    off = {k: -arc}
    stack = [(k, -arc)]
    while stack:
        c, o = stack.pop()
        for s in ctx.succ[c]:
            no = o + ctx.length[c]
            if s not in off and no < horizon:
                off[s] = no
                stack.append((s, no))
    stack = [(k, -arc)]
    while stack:
        c, o = stack.pop()
        for s in ctx.prev[c]:
            no = o - ctx.length[s]
            if s not in off and no + ctx.length[s] > -horizon:
                off[s] = no
                stack.append((s, no))
    return off


def prep_trial(key, force=False):
    out_path = os.path.join(CACHE, f'prep__{key}.npz')
    if os.path.exists(out_path) and not force:
        z = np.load(out_path, allow_pickle=True)
        if int(z['version']) == CACHE_VERSION:
            return key, 'cached'
    ctx = get_ctx()
    d = np.load(os.path.join(SCENE_CACHE, key + '.npz'))
    ego, obj, pred = d['ego'], d['obj'], d['pred']
    tlt = load_tl(key)
    M = len(obj)
    # ego kinematics
    ev = ego[:, 4]
    k5 = np.ones(5) / 5
    ev_s = np.convolve(np.pad(ev, 2, mode='edge'), k5, 'valid')
    eacc = np.gradient(ev_s, ego[:, 0])
    # per track: sorted rows, segments, history & future
    gt = np.full((M, H_STEPS, 2), np.nan)
    hist_of = [None] * M
    order = np.lexsort((obj[:, 0], obj[:, 1]))
    for tr in np.unique(obj[:, 1]):
        idx = order[obj[order, 1] == tr]
        t = obj[idx, 0]
        seg = _track_segments(t)
        for sgi in np.unique(seg):
            ii = idx[seg == sgi]
            ts = obj[ii, 0]
            if len(ii) < 1:
                continue
            for n_, r in enumerate(ii):
                tq = obj[r, 0] + _tq()
                ok = tq <= ts[-1] + 1e-6
                if ok.any():
                    gt[r, ok, 0] = np.interp(tq[ok], ts, obj[ii, 2])
                    gt[r, ok, 1] = np.interp(tq[ok], ts, obj[ii, 3])
                lo = max(0, n_ - 15)
                hist_of[r] = obj[ii[lo:n_ + 1]][:, [0, 2, 3, 4]]
    n_valid = np.sum(np.cumprod(~np.isnan(gt[:, :, 0]), axis=1), axis=1)
    # kinematic predictors
    x, y, yaw, v = obj[:, 2], obj[:, 3], obj[:, 4], obj[:, 5]
    cv = cv_predict(x, y, yaw, v)
    w = np.array([yaw_rate_from_history(h) for h in hist_of])
    ctrv = ctrv_predict(x, y, yaw, v, w)
    cvfd = cv.copy()
    for r in range(M):
        vel = fd_velocity(hist_of[r])
        if vel is not None:
            cvfd[r] = obj[r, 2:4] + np.outer(_tq(), vel)
    aw_nan = np.isnan(pred[:, :, 0]).sum(1)
    aw = fill_hold(pred, obj[:, 2:4])
    # scenes
    scene_t, scene_of = np.unique(obj[:, 0], return_inverse=True)
    lane_xy = np.full((M, 2, H_STEPS, 2), np.nan, np.float32)
    lane_ego_xy = np.full((M, H_STEPS, 2), np.nan, np.float32)
    sit = np.full(M, 5, int)
    flags = np.zeros((M, 5), bool)
    gap_ego = np.full(M, np.nan)
    matched = np.zeros(M, bool)
    lat0 = np.full(M, np.nan)
    flipped = np.zeros(M, bool)
    tl_dec = np.full(M, '', dtype=object)
    ego_acc = np.interp(obj[:, 0], ego[:, 0], eacc)
    ego_acc_fmin = np.zeros(M)
    ego_tl_stop = np.zeros(M, bool)
    ego_tl_dist = np.full(M, np.nan)
    ego_v = np.interp(obj[:, 0], ego[:, 0], ev)
    ents_all, S_all, V_all, emap = [], [], [], []
    base = 0
    for si, t0 in enumerate(scene_t):
        rows = np.where(scene_of == si)[0]
        ag = obj[rows][:, [2, 3, 4, 5, 6, 7, 8]]
        e_now = _ego_interp(ego, np.array([t0]))[0]
        e_fut = _ego_interp(ego, t0 + (np.arange(K_SIM) + 1) * DT_SIM)
        tl = tlt.at(t0)
        ents, info = build_scene(ctx, ag, e_now, [hist_of[r] for r in rows], tl)
        S, V = ego_track_on_paths(ents, ego_center_traj(e_now, e_fut))
        ents_all.append(ents)
        S_all.append(S)
        V_all.append(V)
        for li, r in enumerate(rows):
            am = info['agent_modes'][li]
            emap.append((r, base + am[0], base + am[1] if len(am) > 1 else -1))
        # ego situation context
        fut_t = t0 + np.arange(0, 41) * DT_SIM
        ego_acc_fmin[rows] = np.interp(fut_t, ego[:, 0], eacc).min()
        ee = ents[info['ego_entry']]
        if ee['tl_near'] is not None:
            ego_tl_dist[rows] = ee['tl_near'][0]
            ego_tl_stop[rows] = ee['tl_near'][1] == 'stop'
        em = info['agent_match'][-1]
        ex, ey = info['ego_center']
        off = _ego_lane_offsets(ctx, em[0], em[1]) if em is not None else {}
        adj = set()
        for ln in off:
            adj |= ctx.adj[ln]
        adj -= set(off)
        for li, r in enumerate(rows):
            mm = info['agent_match'][li]
            e0 = ents[info['agent_modes'][li][0]]
            f = np.zeros(5, bool)
            if mm is not None:
                matched[r] = True
                lat0[r] = mm[2]
                flipped[r] = mm[4]
                ln, arc = mm[0], mm[1]
                dist = math.hypot(obj[r, 2] - ex, obj[r, 3] - ey)
                if ln in off:
                    rel = off[ln] + arc
                    g = abs(rel) - (obj[r, 7] + EGO_LEN) / 2
                    if g < 40.0:
                        if rel < 0:
                            f[0] = True
                        else:
                            f[1] = True
                        gap_ego[r] = g
                elif ln in adj and dist < 20.0:
                    f[2] = True
                if e0['tl_near'] is not None:
                    f[3] = True
                    tl_dec[r] = e0['tl_near'][1]
            f[4] = obj[r, 5] < STATIONARY_V
            flags[r] = f
            sit[r] = int(np.argmax(f)) if f.any() else 5
        base += len(ents)
    pk = pack(ents_all, S_all, V_all)
    emap = np.array(emap, int).reshape(-1, 3)
    np.savez_compressed(out_path, version=CACHE_VERSION, key=key, t=obj[:, 0], track=obj[:, 1],
                        label=obj[:, 6], v=obj[:, 5], gt=gt, n_valid=n_valid,
                        cv=cv, ctrv=ctrv, cv_fd=cvfd, autoware=aw, aw_nan=aw_nan, pred_n=d['pred_n'],
                        sit=sit, flags=flags, gap_ego=gap_ego, matched=matched, lat0=lat0, flipped=flipped,
                        tl_dec=tl_dec.astype(str), ego_acc=ego_acc, ego_acc_fmin=ego_acc_fmin,
                        ego_tl_stop=ego_tl_stop, ego_tl_dist=ego_tl_dist, ego_v=ego_v, scene=scene_of,
                        emap=emap, **{'pk_' + k: v_ for k, v_ in pk.items()})
    return key, M


def load_prep(key):
    z = np.load(os.path.join(CACHE, f'prep__{key}.npz'), allow_pickle=True)
    d = {k: z[k] for k in z.files}
    d['pk'] = {k[3:]: d.pop(k) for k in list(d) if k.startswith('pk_')}
    return d


def rule_predictions(d, params):
    """lane (mode0), lane modes (M, 2, 16, 2), lane_ego (M, 16, 2) for one prepared trial."""
    pk = d['pk']
    xy4 = simulate(pk, params, 'rule')
    xy5 = simulate(pk, params, 'oracle')
    em = d['emap']
    M = len(d['t'])
    lane = np.full((M, H_STEPS, 2), np.nan)
    modes = np.full((M, 2, H_STEPS, 2), np.nan)
    lane_ego = np.full((M, H_STEPS, 2), np.nan)
    lane[em[:, 0]] = xy4[em[:, 1]]
    lane_ego[em[:, 0]] = xy5[em[:, 1]]
    modes[em[:, 0], 0] = xy4[em[:, 1]]
    has2 = em[:, 2] >= 0
    modes[em[has2, 0], 1] = xy4[em[has2, 2]]
    return lane, modes, lane_ego


# ───────────────────────────── metrics ─────────────────────────────
def errors(pred, gt):
    """(M, 16) L2 error per step."""
    return np.hypot(pred[..., 0] - gt[..., 0], pred[..., 1] - gt[..., 1])


def min_mode_errors(modes, gt):
    e = np.hypot(modes[..., 0] - gt[:, None, :, 0], modes[..., 1] - gt[:, None, :, 1])  # (M, 2, 16)
    return e


def metric_block(err_by_h, n_valid, mask):
    """err (M, 16) -> {H: {n, ade, fde, mr}}."""
    out = {}
    for H in HORIZONS:
        st = int(H / DT_OUT)
        m = mask & (n_valid >= st)
        if not m.any():
            out[H] = dict(n=0)
            continue
        e = err_by_h[m, :st]
        r = dict(n=int(m.sum()), ade=float(e.mean()), fde=float(e[:, -1].mean()))
        if H in (4, 8):
            r['mr'] = float((e[:, -1] > MISS_M).mean())
        out[H] = r
    return out


def top2_errors(modes, gt):
    """minADE/minFDE per row over 2 modes, picking the mode per horizon (standard min-of-K)."""
    e = min_mode_errors(modes, gt)
    return e   # (M, 2, 16)


def metric_block_top2(e2, n_valid, mask):
    out = {}
    for H in HORIZONS:
        st = int(H / DT_OUT)
        m = mask & (n_valid >= st)
        if not m.any():
            out[H] = dict(n=0)
            continue
        e = e2[m, :, :st]
        e = np.where(np.isnan(e), np.inf, e)
        ade = e.mean(2).min(1)
        fde = e[:, :, -1].min(1)
        r = dict(n=int(m.sum()), ade=float(ade.mean()), fde=float(fde.mean()))
        if H in (4, 8):
            r['mr'] = float((fde > MISS_M).mean())
        out[H] = r
    return out


def objective(d_list, params, ego_mode='oracle'):
    tot, n = 0.0, 0
    for d in d_list:
        xy = simulate(d['pk'], params, ego_mode)
        em = d['emap']
        l5 = np.full((len(d['t']), H_STEPS, 2), np.nan)
        l5[em[:, 0]] = xy[em[:, 1]]
        mask = (d['n_valid'] >= 8) & np.isin(d['label'], VEHICLE_LABELS) & d['matched']
        if not mask.any():
            continue
        e = errors(l5[mask], d['gt'][mask])
        nv = d['n_valid'][mask]
        stepmask = np.arange(H_STEPS)[None, :] < nv[:, None]
        tot += float(np.where(stepmask, e, 0).sum())
        n += int(stepmask.sum())
    return tot / max(n, 1)


def split_keys():
    sp = json.load(open(SPLIT_FILE))['nominal']
    keys = trial_keys()
    train = [k for k in keys if sp.get(key_goal(k)) == 'train']
    test = [k for k in keys if sp.get(key_goal(k)) != 'train']
    return train, test


def cmd_fit(args):
    train, _ = split_keys()
    d_list = [load_prep(k) for k in train]
    grid = {'infer_red': [False, True], 'hold_stopped': [False, True], 'v0_mode': ['cruise', 'max', 'limit'], 'v0': [6.0, 8.0, 10.0, 12.0, 14.0],
            'v0_factor': [0.6, 0.8, 1.0, 1.2], 'T': [0.6, 1.0, 1.5, 2.0, 2.5, 3.0],
            's0': [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0], 'a': [0.15, 0.2, 0.3, 0.5, 1.0, 1.5, 2.5], 'b': [0.5, 1.0, 2.0, 3.0, 4.5]}
    p = dict(DEFAULT_PARAMS)
    best = objective(d_list, p)
    hist = [dict(params=dict(p), obj=best)]
    print('start', p, round(best, 4))
    for sweep in range(6):
        changed = False
        for name, vals in grid.items():
            if name == 'v0' and p['v0_mode'] != 'max':
                continue
            if name == 'v0_factor' and p['v0_mode'] != 'limit':
                continue
            for val in vals:
                if val == p[name]:
                    continue
                q = dict(p)
                q[name] = val
                o = objective(d_list, q)
                hist.append(dict(params=dict(q), obj=o))
                if o < best - 1e-5:
                    best, p, changed = o, q, True
                    print(f'  sweep {sweep} {name}={val} -> {o:.4f}')
        if not changed:
            break
    o4 = objective(d_list, p, 'rule')    # model lane at the same params, for reference
    res = dict(params=p, objective_lane_ego=best, objective_lane=o4, objective_default=hist[0]['obj'],
               objective_def='mean L2 error over 0.5..8 s steps (model lane_ego), train-goal matched vehicle '
                             'rows with >= 4 s of future', train_trials=len(train), n_evals=len(hist),
               history=hist)
    json.dump(res, open(os.path.join(OUT, 'idm_fit.json'), 'w'), indent=1)
    print('best', p, best, 'lane', o4)


# ───────────────────────────── evaluation ─────────────────────────────
def cluster_boot(vals, groups, n_boot=2000, seed=0):
    rng = np.random.default_rng(seed)
    ug = np.unique(groups)
    if len(ug) < 2:
        return [float('nan'), float('nan')]
    sums = np.array([vals[groups == g].sum() for g in ug])
    cnts = np.array([(groups == g).sum() for g in ug])
    bs = []
    for _ in range(n_boot):
        s = rng.integers(0, len(ug), len(ug))
        bs.append(sums[s].sum() / max(cnts[s].sum(), 1))
    return [float(np.percentile(bs, 2.5)), float(np.percentile(bs, 97.5))]


def collect(keys, params):
    cols = {k: [] for k in ('t', 'label', 'v', 'n_valid', 'sit', 'flags', 'gap_ego', 'matched', 'lat0', 'tl_dec',
                            'ego_acc', 'ego_acc_fmin', 'ego_tl_stop', 'ego_tl_dist', 'ego_v', 'aw_nan', 'pred_n',
                            'track', 'gt', 'flipped')}
    preds = {m: [] for m in ('cv', 'ctrv', 'cv_fd', 'autoware', 'lane', 'lane_ego')}
    modes, trial = [], []
    for ti, k in enumerate(keys):
        d = load_prep(k)
        l4, m4, l5 = rule_predictions(d, params)
        for c in cols:
            cols[c].append(d[c])
        for m in ('cv', 'ctrv', 'cv_fd', 'autoware'):
            preds[m].append(d[m])
        preds['lane'].append(l4)
        preds['lane_ego'].append(l5)
        modes.append(m4)
        trial.append(np.full(len(d['t']), ti))
    D = {c: np.concatenate(v) for c, v in cols.items()}
    P = {m: np.concatenate(v) for m, v in preds.items()}
    D['trial'] = np.concatenate(trial)
    D['modes'] = np.concatenate(modes)
    return D, P


def eval_split(D, P):
    gt, nv = D['gt'], D['n_valid']
    E = {m: errors(P[m], gt) for m in P}
    E2 = min_mode_errors(D['modes'], gt)
    veh = np.isin(D['label'], VEHICLE_LABELS)
    ped = D['label'] == 7
    groups = {'all': np.ones(len(nv), bool), 'vehicles': veh, 'pedestrians': ped}
    for si, s in enumerate(SITS):
        groups[s] = D['sit'] == si
    for si, s in enumerate(SITS):
        groups[s + '|veh'] = (D['sit'] == si) & veh
    res = {}
    for g, mask in groups.items():
        res[g] = {}
        for m in ('cv', 'ctrv', 'cv_fd', 'autoware', 'lane', 'lane_ego'):
            res[g][m] = metric_block(E[m], nv, mask)
        res[g]['lane_top2'] = metric_block_top2(E2, nv, mask)
    return res, E


def coverage(D):
    out = {}
    tsc = D['t']
    # nominal per-row duration: median spacing of a track's rows
    dts = []
    for tr in np.unique(D['trial']):
        m = D['trial'] == tr
        for k in np.unique(D['track'][m]):
            t = np.sort(tsc[m & (D['track'] == k)])
            if len(t) > 1:
                dts.append(np.diff(t))
    dtm = float(np.median(np.concatenate(dts))) if dts else 0.1
    N = len(tsc)
    for si, s in enumerate(SITS):
        m = D['sit'] == si
        scene_ids = set(zip(D['trial'][m], np.round(tsc[m], 3)))
        out[s] = dict(rows=int(m.sum()), frac=float(m.mean()), agent_s=float(m.sum() * dtm),
                      scene_s=float(len(scene_ids) * dtm),
                      rows_8s=int((m & (D['n_valid'] >= 16)).sum()),
                      vehicles=int((m & np.isin(D['label'], VEHICLE_LABELS)).sum()),
                      pedestrians=int((m & (D['label'] == 7)).sum()),
                      overlap_flags={SITS[j]: int((m & D['flags'][:, j]).sum()) for j in range(5)})
    out['_total'] = dict(rows=N, agent_s=N * dtm, row_dt_median=dtm,
                         labels={LABEL_NAMES.get(int(k), str(k)): int((D['label'] == k).sum())
                                 for k in np.unique(D['label'])},
                         vehicle_rows_matched=float(D['matched'][np.isin(D['label'], VEHICLE_LABELS)].mean()),
                         rows_with_ge2s=int((D['n_valid'] >= 4).sum()), rows_with_8s=int((D['n_valid'] >= 16).sum()))
    return out


def follower_analysis(D, E):
    """Lane vs lane_ego on follower rows, split by ego braking and its cause."""
    fol = D['sit'] == 0
    res = {}
    br_now = D['ego_acc'] < -1.0
    br_fut = D['ego_acc_fmin'] < -1.0
    light = D['ego_tl_stop'] & (D['ego_tl_dist'] >= -2) & (D['ego_tl_dist'] <= 40)
    subsets = {
        'all_followers': fol,
        'ego_not_braking': fol & ~br_now,
        'ego_braking_now': fol & br_now,
        'ego_braking_now|light': fol & br_now & light,
        'ego_braking_now|other': fol & br_now & ~light,
        'ego_brakes_within_4s': fol & br_fut,
        'ego_brakes_within_4s|light': fol & br_fut & light,
        'ego_brakes_within_4s|other': fol & br_fut & ~light,
        'ego_no_brake_within_4s': fol & ~br_fut,
        'followers_stationary_now': fol & (D['v'] < STATIONARY_V),
        'followers_moving_now': fol & (D['v'] >= STATIONARY_V),
    }
    for name, m in subsets.items():
        r = dict(rows=int(m.sum()), tracks=int(len(set(zip(D['trial'][m], D['track'][m])))),
                 trials=int(len(np.unique(D['trial'][m]))))
        for H in HORIZONS:
            st = int(H / DT_OUT)
            mm = m & (D['n_valid'] >= st)
            if mm.sum() == 0:
                r[H] = dict(n=0)
                continue
            a4 = E['lane'][mm, :st].mean(1)
            a5 = E['lane_ego'][mm, :st].mean(1)
            f4 = E['lane'][mm, st - 1]
            f5 = E['lane_ego'][mm, st - 1]
            cvv = E['cv'][mm, :st].mean(1)
            aw = E['autoware'][mm, :st].mean(1)
            r[H] = dict(n=int(mm.sum()), ade_lane=float(a4.mean()), ade_lane_ego=float(a5.mean()),
                        ade_cv=float(cvv.mean()), ade_autoware=float(aw.mean()),
                        fde_lane=float(f4.mean()), fde_lane_ego=float(f5.mean()),
                        d_ade=float((a5 - a4).mean()), d_ade_ci95=cluster_boot(a5 - a4, D['trial'][mm]),
                        d_fde=float((f5 - f4).mean()), d_fde_ci95=cluster_boot(f5 - f4, D['trial'][mm]),
                        frac_rows_changed=float((np.abs(a5 - a4) > 0.05).mean()),
                        frac_lane_ego_better=float((a5 < a4 - 0.05).mean()),
                        frac_lane_ego_worse=float((a5 > a4 + 0.05).mean()))
        res[name] = r
    return res


def _speed_jumps(D):
    """Rows whose perceived speed exceeds the finite-difference speed over the next 1 s by > 5 m/s."""
    nv = D['n_valid'] >= 2
    fd = np.full(len(nv), np.nan)
    p0 = D['gt'][:, 1] - D['gt'][:, 0]
    fd[nv] = np.hypot(p0[nv, 0], p0[nv, 1]) / DT_OUT
    return np.sum(nv & (D['v'] - fd > 5.0))


def cmd_eval(args):
    params = load_params()
    train, test = split_keys()
    out = dict(params=params, split=dict(train_trials=len(train), test_trials=len(test),
                                         test_goals=sorted({key_goal(k) for k in test}),
                                         train_goals=sorted({key_goal(k) for k in train})),
               horizons=HORIZONS, miss_threshold_m=MISS_M)
    for name, keys in (('test', test), ('all', train + test)):
        D, P = collect(keys, params)
        res, E = eval_split(D, P)
        out[name] = dict(metrics=res, coverage=coverage(D), follower=follower_analysis(D, E),
                         autoware_nan_steps_frac=float(D['aw_nan'].mean() / H_STEPS),
                         autoware_no_path_rows=int((D['pred_n'] == 0).sum()),
                         lat0_abs_median_matched=float(np.nanmedian(np.abs(D['lat0']))),
                         lat0_abs_p95_matched=float(np.nanpercentile(np.abs(D['lat0']), 95)),
                         signal_rows_by_decision={k: int(((D['sit'] == 3) & (D['tl_dec'] == k)).sum())
                                                  for k in ('go', 'stop', 'unknown')},
                         ego_tl_known_frac=float(np.isfinite(D['ego_tl_dist']).mean()),
                         flipped_vehicle_rows_frac=float(D['flipped'][np.isin(D['label'], VEHICLE_LABELS)].mean()),
                         speed_jump_rows=int(_speed_jumps(D)))
        if name == 'all':
            out[name]['per_trial_rows'] = {k: int((D['trial'] == i).sum()) for i, k in enumerate(keys)}
    json.dump(out, open(os.path.join(OUT, 'results.json'), 'w'), indent=1, default=float)
    write_report(out)
    print('wrote', os.path.join(OUT, 'results.json'))


def _fmt(x, nd=2):
    return '-' if x is None or (isinstance(x, float) and math.isnan(x)) else f'{x:.{nd}f}'


def write_report(out):
    fit = json.load(open(os.path.join(OUT, 'idm_fit.json'))) if os.path.exists(os.path.join(OUT, 'idm_fit.json')) else {}
    T = out['test']
    L = []
    A = L.append
    A('# Non-learned scene prediction baselines (AWSIM nominal, Nishishinjuku)\n')
    A(f'Generated by `experiments/scripts/scene_baselines.py` on {time.strftime("%Y-%m-%d")}. Numbers in '
      '`results.json` (same structure: `test` = held-out goals, `all` = every trial).\n')
    A('## Headline (held-out goals)\n')
    Mt = T['metrics']
    for g in ('all', 'vehicles', 'pedestrians', 'a_follower', 'd_signal', 'e_stationary'):
        row = ', '.join(f'{m} {Mt[g][m][8]["ade"]:.2f}' for m in ('cv', 'ctrv', 'autoware', 'lane', 'lane_ego')
                        if Mt[g][m][8].get('n'))
        A(f'- ADE@8 s, {g} (n={Mt[g]["cv"][8].get("n", 0)}): {row}')
    for sp_ in ('test', 'all'):
        F = out[sp_]['follower']
        parts = []
        for k_ in ('all_followers', 'ego_braking_now|light', 'ego_braking_now|other'):
            q = F[k_].get(8, F[k_].get('8', {}))
            if q.get('n'):
                parts.append(f'{k_}: {q["ade_lane"]:.2f} -> {q["ade_lane_ego"]:.2f} m (d {q["d_ade"]:+.2f}, CI '
                             f'[{q["d_ade_ci95"][0]:+.2f}, {q["d_ade_ci95"][1]:+.2f}], {F[k_]["rows"]} rows / '
                             f'{F[k_]["tracks"]} tracks)')
        A(f'- Followers, ADE@8 lane -> lane_ego, {"held-out" if sp_ == "test" else "all trials"}: ' + '; '.join(parts))
    A('')
    A('## Method\n')
    A('- Data: `experiments/analysis/scene_cache/nominal__*.npz` (78 trials). Reference = Autoware\'s perceived '
      'tracks (no NPC ground truth). A row = one perceived object at one perception stamp. Future truth = the '
      'same track id linearly interpolated at t+0.5..8 s; it ends at the first gap >= 0.5 s. A row enters the '
      'H-second metrics only if it has >= H s of such future.')
    A('- Metrics: ADE/FDE (m) at 2/4/6/8 s, miss rate MR = FDE > 2 m at 4 and 8 s.')
    A('- Predictors: `cv` (perceived heading & speed), `ctrv` (yaw rate = LS slope over the last 1 s, pi flips '
      'folded, |w| <= 0.8 rad/s), `cv_fd` (extra: velocity from finite-differenced positions), `autoware` '
      '(recorded map_based_prediction top path, held at its end), `lane` (rule model 4), `lane_top2` (min over the '
      'rule model\'s top-2 fork modes), `lane_ego` (model 5, oracle ego future).')
    A('- Rule model: heading-consistent lanelet match (|dyaw| < 0.8 rad); centreline path with the initial '
      'lateral offset decaying over 8 m; fork = successor whose heading at max(5, 2v) m best matches '
      'yaw + 2 s x CTRV yaw rate; 1-D IDM along the path, jointly for all agents of the scene (leads assigned at '
      't0: nearest vehicle or ego ahead within 1.75 m lateral and 60 deg heading); traffic lights: '
      'regulatory element `ref_line` projected on the path, state from the recorded '
      '`/perception/traffic_light_recognition/traffic_signals` (latest msg <= 1 s old; green circle or matching '
      'green arrow = go, red/amber = stop, held for the whole horizon), stop only if feasible at <= 3.5 m/s^2; fitted switches `infer_red` (stopped agent <= 30 m before an '
      'untracked light = red) and `hold_stopped` (agents < 0.5 m/s keep a ~0 desired speed unless pushed). '
      'Pedestrians/unknown: CV. In `lane` the ego is predicted by the same rule model; in `lane_ego` the ego is '
      'its recorded future, projected onto every agent\'s path each 0.1 s (so cut-ins count).')
    A('- Situations at prediction time (exclusive, priority a > b > c > d > e > f): (a) follower = in the ego\'s '
      'lanelet chain (BFS successors/predecessors, 70 m), behind, bumper gap < 40 m; (b) leader = same, ahead; '
      '(c) same-direction adjacent lanelet (routing graph left/right) within 20 m; (d) a signalised stop line '
      'on its path in [-2, 40] m; (e) speed < 0.5 m/s; (f) other. (a)-(d) need a lanelet match, so they are '
      'vehicles.')
    sp = out['split']
    A(f'- Split: IDM fitted on {sp["train_trials"]} trials of the `train` goals of goal_split_manifest.json, '
      f'evaluated on {sp["test_trials"]} trials of the held-out goals {", ".join(sp["test_goals"])}.\n')
    A('## IDM fit\n')
    if fit:
        p = fit['params']
        A(f'Coordinate descent ({fit["n_evals"]} evaluations) on the mean step error of `lane_ego`, train-goal '
          'matched vehicle rows with >= 4 s future.\n')
        A('| param | value |\n|---|---|')
        for k_, v_ in p.items():
            A(f'| {k_} | {v_} |')
        A(f'\nTrain objective: default params {fit["objective_default"]:.3f} m -> fitted {fit["objective_lane_ego"]:.3f} m '
          f'(`lane` at the same params: {fit["objective_lane"]:.3f} m). v0_mode: cruise = desired speed is the current '
          'speed; max = max(current, v0); limit = v0_factor x lanelet speed limit.\n')
    A('## Coverage (held-out goals)\n')
    cov = T['coverage']
    tot = cov['_total']
    A(f'{tot["rows"]} rows ({tot["agent_s"]:.0f} agent-s at median row spacing {tot["row_dt_median"]:.3f} s); '
      f'{tot["rows_with_ge2s"]} rows with >= 2 s future, {tot["rows_with_8s"]} with 8 s. Labels: {tot["labels"]}. '
      f'Vehicle rows matched to a lanelet: {100 * tot["vehicle_rows_matched"]:.1f}%.\n')
    A('| situation | rows | % rows | agent-s | scene-s | rows w/ 8 s | vehicles | pedestrians |\n|---|---|---|---|---|---|---|---|')
    for s in SITS:
        c = cov[s]
        A(f'| {s} | {c["rows"]} | {100 * c["frac"]:.1f} | {c["agent_s"]:.0f} | {c["scene_s"]:.0f} | {c["rows_8s"]} | '
          f'{c["vehicles"]} | {c["pedestrians"]} |')
    ca = out['all']['coverage']
    A('\nAll 78 trials: ' + ', '.join(f'{s} {ca[s]["rows"]}' for s in SITS) + f' (total {ca["_total"]["rows"]}).\n')
    A(f'Signal rows (d) by recorded light decision at t0: {T["signal_rows_by_decision"]} -- `unknown` = a light the '
      'ego\'s TL pipeline was not tracking (it only tracks lights on the ego route). Unknown = go, except with '
      '`infer_red` (fitted on): an agent at < 1 m/s within 30 m of the line is assumed held by a red.\n')
    A('## Metrics per predictor x situation x horizon (held-out goals)\n')
    A('ADE / FDE in metres, MR = miss rate (FDE > 2 m). n = rows with that much future. Best ADE per cell in bold.\n')
    order = ['all', 'vehicles', 'pedestrians'] + list(SITS)
    models = ['cv', 'ctrv', 'cv_fd', 'autoware', 'lane', 'lane_top2', 'lane_ego']
    for g in order:
        M_ = T['metrics'][g]
        A(f'### {g}\n')
        A('| model | ' + ' | '.join(f'ADE{H} | FDE{H}' + (f' | MR{H}' if H in (4, 8) else '') for H in HORIZONS) + ' |')
        A('|---|' + '|'.join(['---|---' + ('|---' if H in (4, 8) else '') for H in HORIZONS]) + '|')
        best = {H: min((M_[m][H].get('ade', np.inf) for m in models if m != 'lane_top2'), default=np.inf)
                for H in HORIZONS}
        for m in models:
            cells = []
            for H in HORIZONS:
                r = M_[m][H]
                if not r.get('n'):
                    cells += ['-', '-'] + (['-'] if H in (4, 8) else [])
                    continue
                a = _fmt(r['ade'])
                if m != 'lane_top2' and abs(r['ade'] - best[H]) < 1e-9:
                    a = f'**{a}**'
                cells += [a, _fmt(r['fde'])] + ([_fmt(r['mr'])] if H in (4, 8) else [])
            A(f'| {m} | ' + ' | '.join(cells) + ' |')
        A('n: ' + ', '.join(f'{H}s {M_["cv"][H].get("n", 0)}' for H in HORIZONS) + '\n')
    A('## Followers: does the follower react to the ego? (`lane` vs `lane_ego`)\n')
    for split in ('test', 'all'):
        F = out[split]['follower']
        A(f'### {"held-out goals" if split == "test" else "all trials (IDM fitted on train goals; 7 params, so in-sample bias is small)"}\n')
        A('d = lane_ego - lane (negative = knowing the ego future helps); 95% CI = trial-cluster bootstrap. '
          '"light" = ego within [-2, 40] m of a stop line whose recorded light is red/amber.\n')
        A('| subset | rows | tracks | trials | H | n | ADE lane | ADE lane_ego | d ADE [95% CI] | d FDE [95% CI] | ADE cv | ADE autoware | % rows changed |')
        A('|---|---|---|---|---|---|---|---|---|---|---|---|---|')
        for name, r in F.items():
            for H in (4, 8):
                q = r.get(H, {})
                if not q.get('n'):
                    A(f'| {name} | {r["rows"]} | {r["tracks"]} | {r["trials"]} | {H} | 0 | | | | | | | |')
                    continue
                A(f'| {name} | {r["rows"]} | {r["tracks"]} | {r["trials"]} | {H} | {q["n"]} | {_fmt(q["ade_lane"])} | '
                  f'{_fmt(q["ade_lane_ego"])} | {_fmt(q["d_ade"], 3)} [{_fmt(q["d_ade_ci95"][0], 3)}, {_fmt(q["d_ade_ci95"][1], 3)}] | '
                  f'{_fmt(q["d_fde"], 3)} [{_fmt(q["d_fde_ci95"][0], 3)}, {_fmt(q["d_fde_ci95"][1], 3)}] | '
                  f'{_fmt(q["ade_cv"])} | {_fmt(q["ade_autoware"])} | {100 * q["frac_rows_changed"]:.0f} |')
        A('')
    A('## Other diagnostics\n')
    A(f'- Autoware path steps that were NaN (path shorter than 8 s) and held: '
      f'{100 * T["autoware_nan_steps_frac"]:.1f}% of steps; rows with no predicted path: {T["autoware_no_path_rows"]}.')
    A(f'- Lateral offset of matched vehicles from the lanelet centreline: median {T["lat0_abs_median_matched"]:.2f} m, '
      f'p95 {T["lat0_abs_p95_matched"]:.2f} m (frame alignment check).')
    A(f'- Rows where the ego has a signalised stop line on its own path within [-2, 40] m (any state): '
      f'{100 * T["ego_tl_known_frac"]:.1f}%.\n')
    A(f'- Vehicle rows whose perceived heading is pi-flipped against the only lanelet they sit on (matched with '
      f'yaw + pi; mostly stopped vehicles): {100 * T["flipped_vehicle_rows_frac"]:.1f}%. Rows whose perceived speed '
      f'exceeds the next-second displacement speed by > 5 m/s (speed spikes): {T["speed_jump_rows"]}.\n')
    A('## Caveats\n')
    A('- **Perception is the reference.** Track positions, headings and speeds carry Autoware perception noise; '
      'errors here are against perceived futures, not NPC truth, so a floor of roughly the perception noise is '
      'unbeatable and every predictor is scored partly on predicting the tracker. Speed is |twist| (never negative).')
    A('- **Track breaks** truncate futures: long horizons are evaluated on a biased subset (tracks that stay '
      'visible 8 s, i.e. near and slow-moving ones). Compare models within a horizon, not across horizons.')
    A('- **Oracle ego future.** `lane_ego` uses the recorded ego truth future: an upper bound on what a '
      'supervisor\'s candidate ego plan could tell the predictor, and the ego in these trials was Autoware '
      'driving nominally (no hard braking events by design), so the braking subsets are small.')
    A('- **Traffic lights** are only known for groups the ego\'s TL pipeline tracks (its own route); other '
      'approaches are `unknown` (treated as go). The state at t0 is held for 8 s (no phase prediction). '
      'Pedestrians are not used as IDM leads; NPC yielding at crosswalks/intersections is not modelled.')
    A('- **Few distinct followers.** NPC followers stay behind the ego for long stretches, so the follower rows '
      'come from few tracks (see the `tracks` column) and few trials; rows within a track are strongly '
      'correlated. The trial-cluster bootstrap CIs are the honest uncertainty; held-out CIs are wide.')
    A('- The fitted IDM is the best single parameter set for the pooled objective (dominated by follower rows, '
      'which are ~60% of vehicle rows with 8 s of future), not a calibrated driver model: a = 0.5 and b = 1.0 '
      'are sluggish because perception noise and unknown light phases punish sharp responses. '
      'Empirical standstill bumper gap behind the stopped ego: ~8.4 m median (perceived box lengths ~4 m for cars).')
    A('- Situation labels depend on a heading-consistent lanelet match; inside intersections overlapping lanelets '
      'make (a)/(b)/(c) approximate. Opposite-direction neighbours are (f), not (c).')
    open(os.path.join(OUT, 'report.md'), 'w').write('\n'.join(L) + '\n')


# ───────────────────────────── spot check ─────────────────────────────
def cmd_spot(args):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    params = load_params()
    key = args.key or trial_keys()[3]
    d = load_prep(key)
    ctx = get_ctx()
    l4, m4, l5 = rule_predictions(d, params)
    veh = np.isin(d['label'], VEHICLE_LABELS)
    print(f'{key}: vehicle rows matched {d["matched"][veh].mean():.3f}; |lat0| median '
          f'{np.nanmedian(np.abs(d["lat0"][veh])):.2f} m')
    # choose the scene with most matched vehicles having 8 s futures, prefer one with a follower
    sc = d['scene']
    score = np.bincount(sc, weights=(veh & d['matched'] & (d['n_valid'] >= 16)).astype(float)
                        + 3.0 * ((d['sit'] == 0) & (d['ego_v'] > 3.0)))
    si = args.scene if args.scene is not None else int(np.argmax(score))
    rows = np.where(sc == si)[0]
    raw = np.load(os.path.join(SCENE_CACHE, key + '.npz'))
    obj, ego = raw['obj'], raw['ego']
    t0 = d['t'][rows[0]]
    e_now = _ego_interp(ego, np.array([t0]))[0]
    e_fut = _ego_interp(ego, t0 + (np.arange(K_SIM) + 1) * DT_SIM)
    print(f'scene {si} t={t0:.2f} ego=({e_now[0]:.1f},{e_now[1]:.1f}) yaw={e_now[2]:.2f} v={e_now[3]:.2f}')
    for r in rows:
        mm = ctx.match(obj[r, 2], obj[r, 3], obj[r, 4]) or ctx.match(obj[r, 2], obj[r, 3], obj[r, 4] + np.pi)
        lid = ctx.ids[mm[0]] if mm and obj[r, 6] in VEHICLE_LABELS else None
        print(f'  track {int(obj[r, 1])} {LABEL_NAMES.get(int(obj[r, 6]))} ({obj[r, 2]:.1f},{obj[r, 3]:.1f}) v={obj[r, 5]:.2f} '
              f'lanelet={lid} lat={d["lat0"][r]:.2f} flipped={bool(d["flipped"][r])} sit={SITS[d["sit"][r]]} fut={d["n_valid"][r] / 2:.1f}s '
              f'FDE8 cv={_fde(d["cv"][r], d["gt"][r])} aw={_fde(d["autoware"][r], d["gt"][r])} '
              f'lane={_fde(l4[r], d["gt"][r])} lane_ego={_fde(l5[r], d["gt"][r])}')
    fig, ax = plt.subplots(figsize=(10, 10))
    cx, cy = e_now[0], e_now[1]
    R = 70
    for k in range(len(ctx.ids)):
        p = ctx.pts[k]
        if np.hypot(p[:, 0] - cx, p[:, 1] - cy).min() < R * 1.5:
            ax.plot(p[:, 0], p[:, 1], color='0.8', lw=0.8, zorder=1)
            for _rid, ta, _turn in ctx.tl[k]:
                j = int(np.argmin(np.abs(ctx.arc[k] - ta)))
                ax.plot(p[j, 0], p[j, 1], 's', color='orange', ms=4, zorder=2)
    ax.plot(ego[:, 1], ego[:, 2], color='0.6', lw=0.5, ls=':')
    ax.plot(e_fut[:, 0], e_fut[:, 1], 'k-', lw=2, label='ego future (truth)')
    ax.plot(e_now[0], e_now[1], 'k^', ms=10)
    for r in rows:
        c = 'C0' if veh[r] else 'C4'
        ax.plot(obj[r, 2], obj[r, 3], 'o', color=c, ms=7, zorder=5)
        ax.annotate(f'{int(obj[r, 1])}:{SITS[d["sit"][r]][0]}', (obj[r, 2], obj[r, 3]), fontsize=8)
        g = d['gt'][r]
        ax.plot(g[:, 0], g[:, 1], '.-', color='g', lw=1.5, ms=3, zorder=4)
        ax.plot(d['cv'][r][:, 0], d['cv'][r][:, 1], '--', color='C1', lw=0.8)
        ax.plot(d['autoware'][r][:, 0], d['autoware'][r][:, 1], '-', color='C3', lw=0.8)
        ax.plot(l4[r][:, 0], l4[r][:, 1], '-', color='C0', lw=1.2)
        ax.plot(l5[r][:, 0], l5[r][:, 1], ':', color='C9', lw=1.5)
    ax.plot([], [], 'g.-', label='perceived future (reference)')
    ax.plot([], [], '--', color='C1', label='cv')
    ax.plot([], [], '-', color='C3', label='autoware')
    ax.plot([], [], '-', color='C0', label='lane')
    ax.plot([], [], ':', color='C9', label='lane_ego')
    ax.plot([], [], 's', color='orange', label='TL stop line')
    ax.set_xlim(cx - R, cx + R)
    ax.set_ylim(cy - R, cy + R)
    ax.set_aspect('equal')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'{key} scene {si} t={t0:.1f}s (labels track:situation)')
    p = os.path.join(OUT, f'spot_{key}_{si}.png')
    fig.savefig(p, dpi=110, bbox_inches='tight')
    print('wrote', p)


def _fde(p, g):
    n = int(np.sum(np.cumprod(~np.isnan(g[:, 0]))))
    if n == 0:
        return '-'
    return f'{np.hypot(*(p[n - 1] - g[n - 1])):.2f}@{n / 2:.1f}s'


# ───────────────────────────── CLI ─────────────────────────────
def _mem_ok(min_gb=8.0):
    try:
        with open('/proc/meminfo') as f:
            kv = {l.split(':')[0]: float(l.split()[1]) for l in f}
        return kv['MemAvailable'] / 1e6 >= min_gb
    except Exception:
        return True


def cmd_tl(args):
    os.makedirs(CACHE, exist_ok=True)
    runs = []
    for k in trial_keys():
        camp, goal, tr = k.split('__')
        rd = os.path.join(DATA, camp, goal, tr)
        if os.path.isdir(os.path.join(rd, 'rosbag')):
            runs.append(rd)
    with Pool(min(6, args.jobs)) as pool:
        for k, r in pool.imap_unordered(_tl_extract, runs):
            print(k, r, flush=True)


def _prep_worker(a):
    return prep_trial(*a)


def cmd_prep(args):
    os.makedirs(CACHE, exist_ok=True)
    if not _mem_ok():
        sys.exit('less than 8 GB available; refusing')
    keys = trial_keys()
    if args.limit:
        keys = keys[:args.limit]
    t = time.time()
    if args.jobs <= 1:
        for k in keys:
            print(prep_trial(k, args.force), f'{time.time() - t:.0f}s', flush=True)
    else:
        with Pool(min(6, args.jobs), maxtasksperchild=4) as pool:
            for r in pool.imap_unordered(_prep_worker, [(k, args.force) for k in keys]):
                print(r, f'{time.time() - t:.0f}s', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['tl', 'prep', 'fit', 'eval', 'spot', 'all'])
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--limit', type=int, default=None)
    ap.add_argument('--force', action='store_true')
    ap.add_argument('--key', default=None)
    ap.add_argument('--scene', type=int, default=None)
    a = ap.parse_args()
    os.makedirs(CACHE, exist_ok=True)
    if a.cmd in ('tl', 'all'):
        cmd_tl(a)
    if a.cmd in ('prep', 'all'):
        cmd_prep(a)
    if a.cmd in ('fit', 'all'):
        cmd_fit(a)
    if a.cmd in ('eval', 'all'):
        cmd_eval(a)
    if a.cmd in ('spot', 'all'):
        cmd_spot(a)


if __name__ == '__main__':
    main()
