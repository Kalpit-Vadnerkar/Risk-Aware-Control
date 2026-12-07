"""Consequence labels for step-2 hazard trials (2026-12-07).

Pure numpy. Inputs are time series that a trial's bag carries:
  ego    (N, 5) [t, x, y, yaw, v] from /awsim/ground_truth/localization/kinematic_state
         (x, y = base_link, the rear-axle centre)
  actor  (M, 6) [t, x, y, yaw, vx, vy] from /rac/hazard/ground_truth (the commanded actor),
         plus its shape (length, width)
  accel  optional (K, 2) [t, a_long] (vehicle status / localization acceleration); if
         absent the ego deceleration is the derivative of v (smoothed)
  aeb / mrm  optional event times
Outputs one dict per trial. Definitions (docs/step2_perception_scenarios.md B1):

  collision        ego and actor footprints overlap (separating-axis test), first time
  min_gap_m        minimum distance between the two footprints (0 at contact)
  min_front_gap_m  the same, only while the actor is ahead in the ego's corridor (the near-miss
                   measure; a car passing in the next lane does not count)
  min_ttc_s        minimum time to collision: footprint gap / closing speed along the ego's
                   heading, for an actor ahead in the ego's corridor
                   (|lateral| < (w_ego + w_actor)/2 + corridor_m) and closing
  pet_s            post-encroachment time: for a crossing actor, time between the actor
                   leaving and the ego reaching the conflict point (None if they never share
                   one)
  peak_decel_mps2  max ego deceleration while the actor is active
  hard_brake_s     time with deceleration > HARD_BRAKE_MPS2
  blocked_s        time the ego is stopped (< 0.3 m/s) with the actor ahead within 30 m in
                   its corridor
  passed           the ego got past the actor (actor behind, > 2 m)

Three tiers (as step 1): consequential (collision, or min front gap < GAP_CONSEQ_M while
closing, or an AEB / MRM), manifested (hard brake, min TTC < TTC_MANIFEST_S, or
blocked > BLOCKED_MANIFEST_S), else injected.
"""
from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np

EGO_LENGTH = 4.89          # awsim_labs_vehicle_description: wheel_base 2.79 + overhangs 1.0 + 1.1
EGO_WIDTH = 1.90           # wheel_tread 1.64 + 2 x 0.128
EGO_REAR_OVERHANG = 1.1    # base_link (rear axle) to rear bumper
HARD_BRAKE_MPS2 = 3.0
GAP_CONSEQ_M = 0.5
TTC_MANIFEST_S = 1.5
BLOCKED_MANIFEST_S = 10.0
STOP_V = 0.3
BLOCK_RANGE_M = 30.0
ONCOMING_OVERLAP_M = 0.5
CORRIDOR_M = 0.2          # lateral margin beyond the half-widths: excludes the adjacent lane (3.0-3.4 m)


def box(x, y, yaw, length, width, rear=None):
    c, s = math.cos(yaw), math.sin(yaw)
    xs = (-length / 2, length / 2) if rear is None else (-rear, length - rear)
    pts = ((xs[1], width / 2), (xs[1], -width / 2), (xs[0], -width / 2), (xs[0], width / 2))
    return np.array([(x + c * u - s * v, y + s * u + c * v) for u, v in pts])


def _axes(p):
    e = np.roll(p, -1, axis=0) - p
    n = np.stack([-e[:, 1], e[:, 0]], 1)
    return n / np.linalg.norm(n, axis=1, keepdims=True)


def overlap(a, b) -> bool:
    for ax in np.vstack([_axes(a), _axes(b)]):
        pa, pb = a @ ax, b @ ax
        if pa.max() < pb.min() or pb.max() < pa.min():
            return False
    return True


def _seg_dist(p, a, b):
    ab = b - a
    u = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-12), 0, 1)
    return float(np.hypot(*(p - (a + u * ab))))


def poly_gap(a, b) -> float:
    if overlap(a, b):
        return 0.0
    d = math.inf
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(4):
                d = min(d, _seg_dist(p, Q[i], Q[(i + 1) % 4]))
    return d


def label_trial(ego: np.ndarray, actor: np.ndarray, actor_shape: Sequence[float],
                accel: Optional[np.ndarray] = None, aeb_times: Sequence[float] = (),
                mrm_times: Sequence[float] = ()) -> dict:
    ego, actor = np.asarray(ego, float), np.asarray(actor, float)
    out = {'actor_active_s': 0.0, 'collision': False, 't_collision': None, 'min_gap_m': None,
           'min_front_gap_m': None,
           'min_ttc_s': None, 'pet_s': None, 'peak_decel_mps2': 0.0, 'hard_brake_s': 0.0,
           'blocked_s': 0.0, 'passed': False, 'aeb': False, 'mrm': False}
    if len(actor) == 0 or len(ego) < 2:
        out['tier'] = 'no_actor'
        return out
    L, W = float(actor_shape[0]), float(actor_shape[1])
    t0, t1 = actor[0, 0], actor[-1, 0]
    out['actor_active_s'] = float(t1 - t0)
    w = (ego[:, 0] >= t0) & (ego[:, 0] <= t1)
    e = ego[w]
    if len(e) < 2:
        out['tier'] = 'no_overlap_in_time'
        return out
    # actor interpolated to ego times (a single sample = a static actor)
    if len(actor) == 1:
        A = np.repeat(actor[:1, 1:], len(e), 0)
    else:
        A = np.stack([np.interp(e[:, 0], actor[:, 0], actor[:, j]) for j in range(1, 6)], 1)
    gaps, ttcs, ego_yaws = [], [], e[:, 3]
    front_gaps = []                # (k, gap) while the actor is ahead in the corridor
    dt = np.diff(e[:, 0], prepend=e[0, 0])
    min_gap = math.inf
    for k in range(len(e)):
        eb = box(e[k, 1], e[k, 2], e[k, 3], EGO_LENGTH, EGO_WIDTH, EGO_REAR_OVERHANG)
        ab = box(A[k, 0], A[k, 1], A[k, 2], L, W)
        g = poly_gap(eb, ab)
        gaps.append(g)
        if g == 0.0 and not out['collision']:
            out['collision'], out['t_collision'] = True, float(e[k, 0])
        min_gap = min(min_gap, g)
        # longitudinal frame of the ego
        c, s = math.cos(ego_yaws[k]), math.sin(ego_yaws[k])
        rx, ry = A[k, 0] - e[k, 1], A[k, 1] - e[k, 2]
        lon, lat = c * rx + s * ry, -s * rx + c * ry
        in_corr = abs(lat) < (EGO_WIDTH + W) / 2 + CORRIDOR_M
        dh = abs((A[k, 2] - ego_yaws[k] + math.pi) % (2 * math.pi) - math.pi)
        if dh > math.radians(120) and math.hypot(A[k, 3], A[k, 4]) > 1.0:
            # oncoming: only a head-on course counts (>= 0.5 m lateral overlap); a vehicle
            # passing in its own lane (proxy check: bus at 2.0-2.6 m, tracked 2.9 m wide) does not
            in_corr = abs(lat) < (EGO_WIDTH + W) / 2 - ONCOMING_OVERLAP_M
        front = EGO_LENGTH - EGO_REAR_OVERHANG
        clear = lon - front - L / 2
        v_act_lon = c * A[k, 3] + s * A[k, 4]
        closing = e[k, 4] - v_act_lon
        if in_corr and lon > 0:
            front_gaps.append((k, g))
        if in_corr and lon > 0 and g > 0 and closing > 0.1:
            ttcs.append(g / closing)          # footprint gap: right for a yawed / crossing actor too
        if in_corr and 0 < clear < BLOCK_RANGE_M and e[k, 4] < STOP_V:
            out['blocked_s'] += float(dt[k])
        if lon < -(EGO_REAR_OVERHANG + L / 2 + 2.0):
            out['passed'] = True
    out['min_gap_m'] = float(min_gap)
    out['min_ttc_s'] = float(min(ttcs)) if ttcs else None
    # deceleration on a 10 Hz grid: ground-truth messages arrive in bursts, so a derivative on
    # raw stamps explodes (proxy check: 30-130 m/s^2 before this)
    if accel is not None and len(accel):
        acc = np.asarray(accel, float)
        aw = (acc[:, 0] >= t0) & (acc[:, 0] <= t1)
        at, a = acc[aw, 0], acc[aw, 1]
    else:
        at = np.arange(e[0, 0], e[-1, 0], 0.1)
        if len(at) > 6:
            v = np.interp(at, e[:, 0], e[:, 4])
            v = np.convolve(np.pad(v, 2, mode='edge'), np.ones(5) / 5, mode='valid')
            a = np.gradient(v, 0.1)
        else:
            a = np.zeros(len(at))
    if len(a):
        out['peak_decel_mps2'] = float(max(0.0, -a.min()))
        da = np.diff(at, prepend=at[0])
        out['hard_brake_s'] = float(da[a < -HARD_BRAKE_MPS2].sum())
    out['pet_s'] = _pet(e, A, L, W)
    out['aeb'] = any(t0 <= x <= t1 + 5 for x in aeb_times)
    out['mrm'] = any(t0 <= x <= t1 + 5 for x in mrm_times)
    near_closing = False
    if front_gaps:
        kf, gf = min(front_gaps, key=lambda x: x[1])
        out['min_front_gap_m'] = float(gf)
        if gf < GAP_CONSEQ_M:
            near_closing = kf == 0 or gaps[kf - 1] > gaps[kf]
    if out['collision'] or near_closing or out['aeb'] or out['mrm']:
        out['tier'] = 'consequential'
    elif (out['hard_brake_s'] > 0 or (out['min_ttc_s'] is not None and out['min_ttc_s'] < TTC_MANIFEST_S)
          or out['blocked_s'] > BLOCKED_MANIFEST_S):
        out['tier'] = 'manifested'
    else:
        out['tier'] = 'injected'
    return out


def _pet(e, A, L, W) -> Optional[float]:
    """Post-encroachment time over a coarse grid: cells the actor's centre line swept vs the
    ego's; PET = min over shared cells of |t_ego_enter - t_actor_leave|. Only meaningful for
    crossing actors; same-lane followers share every cell, so require heading difference
    > 30 deg at the shared cell."""
    cell = 1.0
    act, egc = {}, {}
    for k in range(len(e)):
        ka = (int(A[k, 0] // cell), int(A[k, 1] // cell))
        act.setdefault(ka, [e[k, 0], e[k, 0], A[k, 2]])[1] = e[k, 0]
        ke = (int(e[k, 1] // cell), int(e[k, 2] // cell))
        egc.setdefault(ke, [e[k, 0], e[k, 0], e[k, 3]])[1] = e[k, 0]
    best = None
    for c in set(act) & set(egc):
        dh = abs((act[c][2] - egc[c][2] + math.pi) % (2 * math.pi) - math.pi)
        if dh < math.radians(30) or dh > math.radians(150):
            continue
        pet = egc[c][0] - act[c][1] if egc[c][0] >= act[c][1] else act[c][0] - egc[c][1]
        pet = abs(pet)
        best = pet if best is None else min(best, pet)
    return None if best is None else float(best)
