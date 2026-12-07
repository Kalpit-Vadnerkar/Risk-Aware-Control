#!/usr/bin/env python3
"""
Layer 2 — the safety envelope as specified in docs/architecture.md
(2026-10-07). Needs a multi-source model (STGAT_GRAPH_FRAME=ego_v6).

Per window (time t, 10 Hz):

  Layer 1 evidence (causal: only already-observed steps of earlier forecasts)
    behavioural   L_recent / H_recent: signed lateral / heading residuals of
                  the most recent observed step of forecasts made in the last
                  1 s (residual_triangle_check.py)        -> WHEN
    consistency   e(t) = observed - predicted cross-source gap, most recent
                  observed step of forecasts made in the last 0.5 s:
                  [EKF - vehicle yaw rate (rad/s), EKF - wheel speed (m/s)]
                                                          -> HOW MUCH, WHICH WAY
    onset         every channel (consistency, lateral, heading, along-track,
                  speed, traffic-light) -> conformal p-value vs nominal;
                  [--ndt-channel: estimate - NDT pose gap, NDT lock score] ->
                  Bonferroni-combined into a bounded score u; capped CUSUM on
                  u (h: 1% of nominal windows distrusted, cap 2h); distrust ends
                  when the last 2 s look nominal (scan-count recovery test)
    carried error the pose error integrated from the change-point is kept
                  after distrust ends, until it is back inside the nominal
                  drift band of the integrator (distribution-free spread)

  2a nominal envelope   K whole-trajectory counterfactuals = forecast + one
                  recorded error trajectory (ego frame), drawn from the 150
                  calibration windows nearest in the model's scene embedding
                  (other trials only). [lane-keeping prior: not yet]

  2b evidence growth    pose-error filter on delta = (Psi, X, Y), estimated
                  minus true pose in the estimate's heading frame: predict
                  with the per-step gaps (pose_gaps.py), update with the
                  absolute reference (--reference: delta = 0 weighted by
                  LiDAR health, or fix A: estimate - NDT pose gated on NVTL).
                  Projection over the horizon (evidence_bundle): while the
                  reference holds the position, shift by the current (X, Y);
                  while it is lost, rotate every step of the path by
                  Psi + rate * tau (rate = the filter's own error rate).
                  P(violation) therefore grows the longer a fault lasts
                  unmitigated; slowing down slows the lateral growth.

  2c safe sets  road departure (drivable-area SDF, footprint) + tracked
                objects (moved by the same pose correction); P = share of
                counterfactuals that violate.

Variants reported: nominal (2a only), evidence (2a+2b, the method),
deadreckon (hand-built bicycle-model consistency, baseline), layer1 (the
distrust flag alone, no map). Thresholds at a 1% nominal false-alarm rate
(leave-one-trial-out on CAL); lead time = onset of the alarm episode still
active at the real (AWSIM ground-truth) road departure.

Outputs (cfg.ANALYSIS_ROOT/layer2_envelope/): nominal_floor.json,
fault_summary.json, per-trial timeseries + filmstrip PNGs, one GIF.

Usage (ROS + venv):
  STGAT_GRAPH_FRAME=ego_v6 python3 experiments/scripts/layer2_envelope.py --model <ckpt> \
      --reference ndt [--ndt-channel] [--projection hybrid] --output-dir <dir> [--mode all]
"""

import argparse
import json
import pickle
import math
import os
import sys

import numpy as np
import torch

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from st_gat.pipeline import config as cfg  # noqa: E402
from st_gat.model import TrajectoryDataset  # noqa: E402
import layer2_consequence_estimation as L2  # noqa: E402  (shared, tested helpers)
import residual_triangle_check as RTC  # noqa: E402
from conformal_horizon_calibration import _trial_ids_for  # noqa: E402
import pose_gaps as PG  # noqa: E402  (experiments/lib)
from trials import fault_campaigns, find_nominal_run  # noqa: E402

DT = 0.1
R_POS = cfg.POSITION_DISPLACEMENT_RANGE_M
K_RECENT_CONS = 5        # consistency evidence: forecasts made in the last 0.5 s
VARIANTS = ['nominal', 'evidence', 'deadreckon']
ALARMS = VARIANTS + ['evidence_dP', 'evidence_local']
# evidence_dP: P(evidence) - P(nominal), the risk attributable to the evidence
# evidence_local: P(evidence) - LOCAL_Q of nominal P(evidence) at the K most similar nominal scenes (model
#   embedding, other trials): risk above what this kind of place normally shows (local_level)
LOCAL_Q = 0.95


def local_level(Hq, Hn, Pn, k, tq=None, tn=None):
    """LOCAL_Q quantile of the nominal P among the k nearest nominal windows
    in the model's scene embedding (excluding the query's own trial when tq
    is given). The nominal high-P windows are forecast error at a few places
    (findings.md 4), not geometry, so the level is conditioned on the scene
    rather than on the map."""
    out = np.zeros(len(Hq))
    for i in range(len(Hq)):
        d = np.linalg.norm(Hn - Hq[i][None], axis=1)
        if tq is not None:
            d[tn == tq[i]] = np.inf
        nn = np.argpartition(d, k)[:k]
        out[i] = np.quantile(Pn[nn], LOCAL_Q)
    return out
OUT_DIR = os.path.join(cfg.ANALYSIS_ROOT, 'layer2_envelope')
FEATURED = ['imu_scale/goal_007', 'imu_stuck/goal_007', 'imu_bias_008/goal_007',
            'imu_stuck/goal_012', 'imu_bias_003/goal_007', 'imu_bias_008/goal_012',
            'tl_conf_070/goal_007/t1']
GIF_TRIAL = 'imu_scale/goal_007'


# ── Layer 1 evidence ────────────────────────────────────────────────────────

def recent_consistency(cons_obs, cons_pred, prev_ok):
    """(N,2) signed consistency residual: mean over forecasts made 1..K steps
    ago of the residual at their most recent observed step (step k-1)."""
    rc = cons_obs - cons_pred
    N, C = rc.shape[0], rc.shape[-1]
    acc, cnt = np.zeros((N, C)), np.zeros(N)
    for k in range(1, K_RECENT_CONS + 1):
        ok = prev_ok[k]
        src = np.arange(N) - k
        acc[ok] += rc[src[ok], k - 1]
        cnt[ok] += 1
    out = acc / np.maximum(cnt, 1)[:, None]
    out[cnt == 0] = np.nan
    return out


def window_locq(seqs):
    """(N,2) localization health at each window's 'now': log1p(EKF gate
    Mahalanobis), LiDAR-map transform probability / 10 (ego_v4+); None if the
    schema has no loc_quality."""
    if 'loc_quality' not in seqs[0]['past'][-1]:
        return None
    return np.array([s['past'][-1]['loc_quality'] for s in seqs], dtype=float)


def window_speed(seqs):
    lo, hi = cfg.VELOCITY_X_RANGE
    return np.array([s['past'][-1]['velocity'][0] * (hi - lo) + lo for s in seqs])


CHANNEL_NAMES = ['cons_ekf_yaw', 'cons_ekf_speed', 'cons_pose_yaw', 'cons_pose_along', 'cons_pose_lat',
                 'lateral', 'heading', 'along', 'speed', 'tl_color', 'tl_confidence']
NDT_CHANNEL_NAMES = ['ndt_gap', 'ndt_lock']
NDT_CHANNEL = False       # --ndt-channel: add NDT_CHANNEL_NAMES to the Layer 1 evidence
NDT_HOLD_S = 0.5          # an NDT pose / score is current for this long (NDT runs at ~10 Hz)
K_RECENT_BEH = 10        # behavioural evidence: forecasts made in the last 1 s
RECOVERY_W_S = 2.0       # recovery test window
POS_WINDOW_S = 3.0       # along/lateral pose error: sliding-window integral (see sliding_position_error)
ALPHA_FLAG = 0.01        # a window is "evidence" when the Bonferroni-combined p < this


def recent_at(X, prev_ok, K):
    """(N,T) per-forecast, per-step array -> (N,) mean over forecasts made
    1..K steps ago of their most recent observed step (k-1). NaN if none."""
    N = X.shape[0]
    acc, cnt = np.zeros(N), np.zeros(N)
    for k in range(1, K + 1):
        ok = prev_ok[k]
        src = np.arange(N) - k
        v = X[src[ok], k - 1]
        good = ~np.isnan(v)
        idx = np.where(ok)[0][good]
        acc[idx] += v[good]
        cnt[idx] += 1
    out = acc / np.maximum(cnt, 1)
    out[cnt == 0] = np.nan
    return out


def evidence_channels(e, comp, series, prev_ok):
    """(N, C) absolute evidence per channel: consistency (recent, signed ->
    abs), behavioural lateral / heading / along-track (recent signed -> abs),
    and the longitudinal-speed and traffic-light heads (recent residual
    magnitude). Channels the model doesn't have are NaN (p = 1)."""
    N = e.shape[0]
    cols = [np.abs(e[:, c]) if c < e.shape[1] else np.full(N, np.nan) for c in range(5)]
    for key in ('lat', 'head', 'along'):
        cols.append(np.abs(recent_at(comp[key], prev_ok, K_RECENT_BEH)))
    for key in ('velocity_longitudinal', 'traffic_light_color', 'traffic_light_confidence'):
        cols.append(recent_at(series[key], prev_ok, K_RECENT_BEH) if key in series else np.full(N, np.nan))
    return np.stack(cols, 1)


def ndt_channels(t, za, nv, cal):
    """(N, 2) Layer 1 evidence from the NDT pose before fusion (fix A data):
      ndt_gap   |estimate - NDT pose| per component over its nominal spread
                (cal['ndt_gap_std']), combined as a root sum of squares; only
                while NDT is locked (NVTL >= its nominal minimum), else NaN
                (p = 1: ndt_lock carries that case)
      ndt_lock  -NVTL (low score = evidence); +inf when NDT has been silent
                for more than NDT_HOLD_S
    Both are held for NDT_HOLD_S between NDT poses."""
    n = len(t)
    gap = np.full(n, np.nan)
    lock = np.full(n, np.inf)
    last_z, last_v, tz, tv = None, None, -np.inf, -np.inf
    for k in range(n):
        if k and t[k] - t[k - 1] > 1.0:
            tz = tv = -np.inf
        if np.isfinite(nv[k]):
            last_v, tv = nv[k], t[k]
        if np.isfinite(za[k]).all():
            last_z, tz = za[k], t[k]
        if t[k] - tv <= NDT_HOLD_S:
            lock[k] = -last_v
            if last_v >= cal['nvtl_min'] and t[k] - tz <= NDT_HOLD_S:
                zz = np.array(last_z, float)
                zz[0] = PG.wrap(zz[0])
                gap[k] = float(np.sqrt(np.sum((zz / cal['ndt_gap_std']) ** 2)))
    return np.stack([gap, lock], 1)


def pvalues(X, nominal_sorted):
    """Conformal p-value per window and channel: (1 + #nominal >= x) / (n + 1).
    NaN -> 1 (no evidence)."""
    P = np.ones_like(X)
    for c, ref in enumerate(nominal_sorted):
        if ref is None or not len(ref):
            continue
        x = X[:, c]
        ok = ~np.isnan(x)
        ge = len(ref) - np.searchsorted(ref, x[ok], side='left')
        P[ok, c] = (1 + ge) / (len(ref) + 1)
    return P


def combined_score(P):
    """Bonferroni across channels (valid under any dependence) -> bounded
    score u = -log(min(1, C * min_c p)) in [0, log(n+1)]; also the combined p."""
    pc = np.minimum(1.0, P.shape[1] * P.min(1))
    return -np.log(pc), pc


def capped_cusum(t, u, kappa, cap, reset_gap=1.0):
    S = np.zeros(len(t))
    for i in range(1, len(t)):
        S[i] = 0.0 if t[i] - t[i - 1] > reset_gap else min(cap, max(0.0, S[i - 1] + u[i] - kappa))
    return S


def scan_count(t, flag, w=RECOVERY_W_S):
    """Number of flagged windows in the last w seconds (causal)."""
    out = np.zeros(len(t))
    j = 0
    run = 0
    for i in range(len(t)):
        run += flag[i]
        while t[i] - t[j] > w:
            run -= flag[j]
            j += 1
        out[i] = run
    return out


def _window_xy(t, e_along, e_lat, v, psi_hist, i, w=POS_WINDOW_S):
    """sliding_position_error evaluated at window i only (causal)."""
    j = i
    while j > 0 and t[i] - t[j - 1] < w:
        j -= 1
    dt = np.r_[DT, np.clip(np.diff(t[j:i + 1]), 0, 0.3)] if i > j else np.array([DT])
    X = float(np.sum(e_along[j:i + 1] * dt))
    Y = float(np.sum((e_lat[j:i + 1] + v[j:i + 1] * np.sin(psi_hist[j:i + 1])) * dt))
    return X, Y


def drift_band(bands, tau, key):
    """Nominal 95% band of the integrator at time-since-onset tau (linear
    extrapolation past the calibrated range)."""
    taus, vals = bands['tau'], bands[key]
    if tau <= taus[-1]:
        return float(np.interp(tau, taus, vals))
    return float(vals[-1] * tau / taus[-1])


def run_integrator(e_int, v, t):
    """Plain integration of the pose-consistency channels from the first
    window: (Psi, X, Y) per window -- used for the nominal drift bands.
    e_int columns: yaw gap, along gap[, lateral gap]; without a measured
    lateral gap, Y falls back to int v sin(Psi)."""
    n = len(t)
    Psi = np.zeros(n); X = np.zeros(n); Y = np.zeros(n)
    for i in range(1, n):
        dt = min(t[i] - t[i - 1], 0.3)
        Psi[i] = Psi[i - 1] + np.nan_to_num(e_int[i, 0]) * dt
        X[i] = X[i - 1] + np.nan_to_num(e_int[i, 1]) * dt
        Y[i] = Y[i - 1] + (np.nan_to_num(e_int[i, 2]) if e_int.shape[1] > 2 else v[i] * math.sin(Psi[i])) * dt
    if e_int.shape[1] > 2:
        X, Y = sliding_position_error(t, np.nan_to_num(e_int[:, 1]), np.nan_to_num(e_int[:, 2]), v, Psi)
    return Psi, X, Y


def sliding_position_error(t, e_along, e_lat, v, Psi, w=POS_WINDOW_S):
    """Along-track / lateral pose error from the measured pose-velocity gaps,
    as a sliding w-second integral (the error accumulated recently).
    Lateral rate = measured lateral gap + v sin(Psi): the LiDAR-corrected
    position tracks the true one, but its displacement is projected on the
    (wrong) estimated heading, so a pure heading error shows up as a lateral
    gap of -v sin(Psi); adding it back leaves the position error. Integrating
    since onset drifts (velocity biases of ~0.1 m/s become metres while LiDAR
    keeps the true position error bounded); a sliding window does not.
    Checked against AWSIM truth (2026-10-08): imu_fault_s1 stays within
    +/-1.3 m (true ~0); stuck +8.9 m (true +7.1), scale -3.2 (-4.2), s3 +1.7 (+3.0)."""
    n = len(t)
    dt = np.r_[DT, np.clip(np.diff(t), 0, 0.3)]
    ra = e_along * dt
    rl = (e_lat + v * np.sin(Psi)) * dt
    X, Y = np.zeros(n), np.zeros(n)
    j = 0
    sa = sl = 0.0
    for i in range(n):
        sa += ra[i]; sl += rl[i]
        while t[i] - t[j] >= w:
            sa -= ra[j]; sl -= rl[j]
            j += 1
        X[i], Y[i] = sa, sl
    return X, Y


def reference_health(lq, D, cal):
    """w in [0, 1]: how far LiDAR-to-map matching can be trusted as a
    measurement of the pose error delta = 0. 1 = as healthy as typical nominal
    driving, 0 = no information (or Layer 1 distrusts the state). Graded
    between the nominal median and the nominal 1% tail of each signal."""
    m50, m99, p01, p50 = cal['lq_ref']
    w_m = np.clip((m99 - lq[:, 0]) / max(m99 - m50, 1e-6), 0, 1)
    w_p = np.clip((lq[:, 1] - p01) / max(p50 - p01, 1e-6), 0, 1)
    return w_m * w_p


def pose_error_filter(t, e_int, v, w, cal, r_hat=None, mid=False, z=None, R=None):
    """The pose-error estimator of docs/architecture.md (Formal model):
    delta = (psi, x, y), estimate minus truth in the estimate's heading frame.
    Predict with the error dynamics driven by the consistency gaps (process
    noise from the nominal drift bands); update with the pseudo-measurement
    delta = 0 from the absolute reference, noise R0 / w (w = 0: no update).
    Replaces onset integration, the sliding position window and the binary
    release with one rule. r_hat: the estimate's own yaw rate, for the
    rotating-frame terms (needed when the estimate spins, e.g. a stopped
    vehicle under a stuck gyro); default g_psi, exact when the vehicle itself
    does not turn. mid: evaluate the dynamics at the step's midpoint (gaps
    that cover the interval (t[k-1], t[k]), i.e. per-step gaps); halves the
    lateral error when the heading error grows fast (stuck gyro).
    z, R: a real measurement of delta instead of delta = 0 (fix A: estimate -
    NDT pose, ndt_delta_check.py), (n, 3) and the (3, 3) noise; rows with
    w = 0 or a NaN in z are not used. Returns delta and its std."""
    n = len(t)
    bands = cal['bands']
    q = np.array([(drift_band(bands, 3, 'Psi') / 1.96) ** 2 / 3,
                  (drift_band(bands, 3, 'Y') / 1.96) ** 2 / 3,
                  (drift_band(bands, 3, 'Y') / 1.96) ** 2 / 3])            # variance per second
    R0 = np.diag([np.radians(0.5) ** 2, 0.1 ** 2, 0.1 ** 2])
    gp, ga = np.nan_to_num(e_int[:, 0]), np.nan_to_num(e_int[:, 1])
    gl = np.nan_to_num(e_int[:, 2]) if e_int.shape[1] > 2 else np.zeros(n)
    rh = gp if r_hat is None else np.nan_to_num(r_hat)
    d = np.zeros(3)
    P = np.diag(q)
    out = np.zeros((n, 3)); sd = np.zeros((n, 3))
    for k in range(n):
        dt = DT if k == 0 else min(max(t[k] - t[k - 1], 0.0), 0.3)
        psi, x, y = d
        r = rh[k]
        if mid:
            psi, x, y = psi + 0.5 * gp[k] * dt, x + 0.5 * (ga[k] + r * y) * dt, y + 0.5 * (gl[k] - r * x) * dt
        d = d + np.array([gp[k], ga[k] + v[k] * (1 - math.cos(psi)) + r * y,
                          gl[k] + v[k] * math.sin(psi) - r * x]) * dt
        F = np.array([[1, 0, 0], [v[k] * math.sin(psi) * dt, 1, r * dt], [v[k] * math.cos(psi) * dt, -r * dt, 1]])
        P = F @ P @ F.T + np.diag(q) * dt
        if z is not None:
            if w[k] > 0 and np.isfinite(z[k]).all():
                K = P @ np.linalg.inv(P + R)
                d = d + K @ (z[k] - d)
                P = (np.eye(3) - K) @ P
        elif w[k] > 0:
            K = P @ np.linalg.inv(P + R0 / w[k])
            d = d - K @ d
            P = (np.eye(3) - K) @ P
        out[k], sd[k] = d, np.sqrt(np.diag(P))
    return out, sd


ESTIMATOR = 'filter'      # 2b pose-error estimate: 'filter' (formal model) or 'legacy' (onset integral + window)
GAP_SOURCE = 'step'       # filter input: 'step' (default; pose_gaps.py: per-step,
                          # lever-arm corrected raw gaps minus their nominal mean; filtered with the
                          # rotating-frame terms (r_hat = the estimate's own yaw rate) and a midpoint step)
                          # or 'head' (the consistency heads' residuals; baseline, layer2_envelope_head/)
STEP_GATE_Q = 0.999       # step: envelope moves when |delta_hat| exceeds this nominal quantile of the estimate
REFERENCE = 'ndt'         # filter update: 'ndt' (default since 2026-11-23) or 'pseudo' (delta = 0, weighted by LiDAR health)
                          # (fix A: z = estimate - NDT pose, R = NDT's nominal error, used while
                          # NVTL >= its nominal minimum; ndt_delta_check.py, findings.md section 4)


def step_cal(cal):
    """cal with the step input's own drift bands (process noise Q)."""
    c = dict(cal)
    c['bands'] = cal['step_bands']
    return c


def step_filter(t, g, v, lq, D, cal, rh, za=None, nv=None):
    """The step-input filter with the configured reference update."""
    if REFERENCE == 'ndt' and za is not None and 'ndt_R' in cal:
        w = (np.isfinite(nv) & (np.nan_to_num(nv, nan=-np.inf) >= cal['nvtl_min'])).astype(float)
        return pose_error_filter(t, g, v, w, step_cal(cal), r_hat=rh, mid=True, z=za, R=cal['ndt_R'])
    return pose_error_filter(t, g, v, reference_health(lq, D, cal), step_cal(cal), r_hat=rh, mid=True)


def reference_locked(t, lq, D, cal, nv=None, w_s=0.5):
    """True while the absolute reference holds the estimate's POSITION: an
    NDT pose with NVTL >= its nominal minimum in the last w_s (REFERENCE
    'ndt'), else LiDAR health >= 0.5. Autoware's EKF fuses that pose, so the
    estimate's path follows the true path and only its heading label is
    wrong (proj_check: rotating the path then adds 0.4-1 m at +3 s)."""
    if REFERENCE == 'ndt' and nv is not None and 'nvtl_min' in cal:
        ok = np.nan_to_num(nv, nan=-np.inf) >= cal['nvtl_min']
    else:
        ok = reference_health(lq, np.zeros(len(t)), cal) >= 0.5
    last = np.full(len(t), -np.inf)
    for k in range(len(t)):
        last[k] = t[k] if ok[k] else (last[k - 1] if k else -np.inf)
    return t - last <= w_s


def apply_estimator(ev, t, e, v, lq, cal, g=None, rh=None, za=None, nv=None):
    """Replace the legacy pose-error estimate in ev with the formal-model
    filter (docs/architecture.md). The envelope moves while Layer 1 distrusts
    the state or the estimate is outside the nominal band (I2).
    g: de-biased per-step gaps (GAP_SOURCE 'step'); default the heads' residuals.
    rh: the estimate's own per-step yaw rate (step: rotating-frame terms).
    za, nv: estimate - NDT measurement and NVTL per window (REFERENCE 'ndt')."""
    if ESTIMATOR != 'filter' or lq is None or 'lq_ref' not in cal:
        return ev
    w = reference_health(lq, ev['D'], cal)
    if GAP_SOURCE == 'step' and g is not None:
        d, sd = step_filter(t, g, v, lq, ev['D'], cal, rh, za, nv)
        bP, bY = cal.get('step_gate', (drift_band(cal['step_bands'], 3, 'Psi'), drift_band(cal['step_bands'], 3, 'Y')))
    else:
        ic = list(cal['int_ch'])
        d, sd = pose_error_filter(t, e[:, ic], v, w, cal, r_hat=np.zeros(len(t)))
        bP, bY = drift_band(cal['bands'], 3, 'Psi'), drift_band(cal['bands'], 3, 'Y')
    moved = (ev['D'] > 0) | (np.abs(d[:, 0]) > bP) | (np.abs(d[:, 2]) > bY)
    ev = dict(ev)
    ev['Psi'], ev['X'], ev['Y'] = d[:, 0], d[:, 1], d[:, 2]
    ev['sPsi'], ev['sX'], ev['sY'] = sd[:, 0], sd[:, 1], sd[:, 2]
    if GAP_SOURCE == 'step' and g is not None:
        # the filter's own error rates (0.5 s mean of the de-biased gaps) drive the projection,
        # not the heads' residuals evidence_state carries
        sm = lambda a: np.convolve(np.nan_to_num(a), np.ones(5) / 5, 'same')
        ev['rate_yaw'], ev['rate_spd'] = sm(g[:, 0]), sm(g[:, 1])
        ev['locked'] = reference_locked(t, lq, ev['D'], cal, nv)
    ev['active'] = moved.astype(float)
    ev['tau'] = np.where(moved, np.maximum(ev['tau'], DT), 0.0)
    return ev


def evidence_state(t, u, flag, e, v, cal, lq=None):
    """Layer-1 WHEN + 2b carried pose error over one trial's windows, causal.
    - distrust ON when the capped CUSUM S of the bounded score u exceeds h;
      onset (change-point) = last time S was 0
    - distrust OFF when the last RECOVERY_W_S look nominal (scan count of
      flagged windows <= n_off) and S < h; S is reset to 0
    - the pose error (Psi, X, Y) is integrated from the onset with the
      pose-consistency channels and CARRIED after distrust ends, until it is
      back inside the nominal drift band (a LiDAR correction shows up in that
      channel with the opposite sign, so the integral comes back by itself)
    - spread = the nominal drift band at time-since-onset (distribution-free)
    - LiDAR-confirmed release: once distrust has ended, the carried error is
      also released when the absolute reference confirms the pose -- LiDAR-
      to-map matching healthy (EKF gate distance <= nominal q95, match
      probability >= nominal q05) for RECOVERY_W_S. A slow correction can
      leave a few degrees in the integral that the band test never clears
      (imu_fault_s1: ~3 deg carried while the true error was ~0).
    The envelope is moved while distrusted or carrying."""
    n = len(t)
    o = {k: np.zeros(n) for k in ('D', 'S', 'N', 'active', 'tau', 'Psi', 'X', 'Y',
                                  'sPsi', 'sX', 'sY', 'rate_yaw', 'rate_spd')}
    iy, isp = cal['int_ch'][:2]
    ey, es = np.nan_to_num(e[:, iy]), np.nan_to_num(e[:, isp])
    elat = np.nan_to_num(e[:, cal['int_ch'][2]]) if len(cal['int_ch']) > 2 else None
    N = scan_count(t, flag)
    o['N'] = N
    S = np.zeros(n)
    distrusted, carrying = False, False
    psi_hist = np.zeros(n)
    healthy_since = None
    healthy = (np.ones(n, bool) if lq is None or 'lq_q' not in cal else
               (lq[:, 0] <= cal['lq_q'][0]) & (lq[:, 1] >= cal['lq_q'][1]))
    last_zero = t[0]
    onset = None
    Psi = X = Y = 0.0
    for i in range(n):
        if i and t[i] - t[i - 1] > 1.0:
            distrusted = carrying = False
            Psi = X = Y = 0.0
        if i:
            S[i] = 0.0 if t[i] - t[i - 1] > 1.0 else min(cal['cap'], max(0.0, S[i - 1] + u[i] - cal['kappa']))
        o['S'][i] = S[i]
        if S[i] <= 0:
            last_zero = t[i]
        if not distrusted and S[i] > cal['h']:
            distrusted = True
            if not carrying:
                onset, Psi, X, Y = last_zero, 0.0, 0.0, 0.0
                # back-fill the integral from the change-point to now
                for j in range(i, -1, -1):
                    if t[j] < last_zero:
                        break
                    dtj = min(t[j] - t[j - 1], 0.3) if j else DT
                    Psi += ey[j] * dtj
                    X += es[j] * dtj
                    if elat is not None:
                        Y += elat[j] * dtj
                if elat is None:
                    Y = v[i] * math.sin(Psi) * (t[i] - onset) / 2.0
            carrying = True
        elif distrusted and N[i] <= cal['n_off'] and S[i] < cal['h']:
            distrusted = False
            S[i] = 0.0          # explicit reset on recovery
        if carrying and i:
            dt = min(t[i] - t[i - 1], 0.3)
            Psi += ey[i] * dt
            X += es[i] * dt
            Y += (elat[i] if elat is not None else v[i] * math.sin(Psi)) * dt
        psi_hist[i] = Psi if carrying else 0.0
        if carrying and elat is not None:
            X, Y = _window_xy(t, es, elat, v, psi_hist, i)
        healthy_since = (healthy_since if healthy_since is not None else t[i]) if healthy[i] else None
        if carrying:
            tau = t[i] - onset + DT
            bP, bY = drift_band(cal['bands'], tau, 'Psi'), drift_band(cal['bands'], tau, 'Y')
            lidar_ok = lq is not None and healthy_since is not None and t[i] - healthy_since >= RECOVERY_W_S
            if not distrusted and ((abs(Psi) <= bP and abs(Y) <= bY) or lidar_ok):
                carrying = False      # back to nominal: release the carried error
                Psi = X = Y = 0.0
                continue
            o['active'][i] = 1.0
            o['D'][i] = float(distrusted)
            o['tau'][i] = tau
            o['Psi'][i], o['X'][i], o['Y'][i] = Psi, X, Y
            o['sPsi'][i] = bP / 1.96
            o['sY'][i] = bY / 1.96
            o['sX'][i] = drift_band(cal['bands'], tau, 'X') / 1.96
            o['rate_yaw'][i], o['rate_spd'][i] = ey[i], es[i]
    return o


# ── 2a + 2b envelope ────────────────────────────────────────────────────────

def nominal_bundle(seq, mu_norm, err_local_draws):
    ref = L2._ref(seq)
    yaw = seq['past'][-1]['yaw']
    return ref + (mu_norm[None] + L2._rot(err_local_draws, yaw)) * R_POS


PROJECTION = 'hybrid'      # 2b projection of the counterfactuals: 'hybrid' (default) or 'rigid' (pre-2026-11-22)
PSI_LOCK = math.radians(5.0)   # NDT holds lock below this heading error: every NDT sample of the 24 IMU
                               # trials with |heading error| < 5 deg had NVTL >= its nominal minimum
                               # (5-6 deg: 95%, 6-8: 44%, > 12: 0%; ndt_delta caches, 2026-11-22)


def evidence_bundle(base, ref, yaw, ev, i, se_rate, rng):
    """2b: move every counterfactual to a sampled true path (estimated - true
    = Psi, X, Y). True future = estimated future - the pose error at each
    future step, so what matters is how the position error evolves:
      reference locked (ev['locked']): Autoware's EKF keeps fusing the NDT
        pose, the path is already right and the position error stays where
        it is -> shift by the current (X, Y) only, until the predicted
        heading error psi(tau) = Psi + rate * tau passes PSI_LOCK (NDT then
        loses lock: the stuck gyro passes 5 deg within the horizon);
      reference lost: the vehicle moves as the estimate thinks, but along a
        heading that is off by psi(tau) -> every step of the path is rotated
        by its own psi(tau) and re-accumulated from the corrected current
        position, plus the along-track drift.
    rate = the filter's own error rate (apply_estimator). 'rigid' (old):
    rotate the whole path about the current point by psi(tau).
    proj_check (model-free, actual estimate future, +3 s endpoint vs truth,
    moving windows with heading error > 2 deg): stuck 5.2-5.9 -> 2.0-2.3 m,
    scale 0.8-1.1 -> 0.2 m, bias 0.4-1.0 -> 0.03-0.3 m. tau == 0 -> unchanged."""
    K, T = base.shape[:2]
    if ev['tau'][i] <= 0:
        return base, np.zeros((K, 2)), np.zeros(K)
    psi0 = ev['Psi'][i] + rng.normal(0, max(ev['sPsi'][i], 1e-6), K)
    rate = ev['rate_yaw'][i] + rng.normal(0, se_rate[0], K)
    lat = ev['Y'][i] + rng.normal(0, max(ev['sY'][i], 1e-6), K)
    alo = ev['X'][i] + rng.normal(0, max(ev['sX'][i], 1e-6), K)
    srate = ev['rate_spd'][i] + rng.normal(0, se_rate[1], K)
    t = (np.arange(1, T + 1) * DT)[None, :]
    dpsi = -(psi0[:, None] + rate[:, None] * t)
    u = np.array([math.cos(yaw), math.sin(yaw)])
    n = np.array([-math.sin(yaw), math.cos(yaw)])
    shift = -lat[:, None] * n[None, :] - alo[:, None] * u[None, :]                 # (K,2)
    hybrid = PROJECTION == 'hybrid' and 'locked' in ev
    rel = base - ref
    c, s_ = np.cos(dpsi), np.sin(dpsi)
    if not hybrid:
        drift = -(srate[:, None] * t)[..., None] * u[None, None, :]               # (K,T,2)
        rot = np.stack([c * rel[..., 0] - s_ * rel[..., 1], s_ * rel[..., 0] + c * rel[..., 1]], -1)
        return ref + shift[:, None, :] + drift + rot, shift, -psi0
    # lost: from now if the reference is lost, else from the first step where the
    # predicted heading error passes the NDT lock limit (NDT then loses lock)
    lost = np.abs(dpsi) >= PSI_LOCK if ev['locked'][i] else np.ones((K, T), bool)
    lost = np.maximum.accumulate(lost, axis=1)
    inc = np.diff(np.concatenate([np.zeros((K, 1, 2)), rel], 1), axis=1)          # per-step motion
    rinc = np.stack([c * inc[..., 0] - s_ * inc[..., 1], s_ * inc[..., 0] + c * inc[..., 1]], -1)
    step = np.where(lost[..., None], rinc - (srate[:, None] * DT)[..., None] * u[None, None, :], inc)
    return ref + shift[:, None, :] + np.cumsum(step, 1), shift, -psi0


def evaluate(seq, mu_norm, h, pool, ev, i, drivable, map_data, rng, args, exclude_trial=None, keep=False):
    ref = L2._ref(seq)
    yaw = seq['past'][-1]['yaw']
    h_past, _v0 = L2._past_heading_and_velocity(seq, map_data)
    objs = L2.window_objects(seq, map_data, cfg.OUTPUT_SEQ_LEN)
    ok = pool['trial'] != exclude_trial if exclude_trial is not None else np.ones(len(pool['trial']), bool)
    base_idx = np.where(ok)[0]
    d = np.linalg.norm(pool['h'][base_idx] - h[None, :], axis=1)
    nn = base_idx[np.argpartition(d, args.k_neighbors)[:args.k_neighbors]]
    j = nn[rng.integers(0, len(nn), args.k_draws)]
    seed = int(rng.integers(1 << 31))
    base = nominal_bundle(seq, mu_norm, pool['err_local'][j])
    bundles = {'nominal': (base, objs)}
    tr, sh, dp = evidence_bundle(base, ref, yaw, ev, i, pool['se_rate'], np.random.default_rng(seed))
    bundles['evidence'] = (tr, L2._move_objects(objs, ref, sh, dp) if ev['tau'][i] > 0 else objs)
    pe = L2.pose_error(seq)
    tr, sh, dp = L2.pose_counterfactuals(base, ref, yaw, pe, pool['pose_sigma'], np.random.default_rng(seed + 1))
    bundles['deadreckon'] = (tr, L2._move_objects(objs, ref, sh, dp))
    out, draws = {}, {}
    for name, (traj, ob) in bundles.items():
        road_v, obj_v, _ = L2.score(traj, ref, h_past, ob, drivable)
        viol = road_v | obj_v
        out[name] = float(viol.mean())
        out[f'{name}_road'] = float(road_v.mean())
        if keep:
            draws[name] = (traj, viol)
    out['psi_dr'] = pe[0]
    return out, draws, objs


# ── calibration pool ────────────────────────────────────────────────────────

def _layer1_raw(inf, seqs, prev_ok, tri_q=None):
    """Raw Layer-1 evidence for a window sequence: signed consistency
    residuals e (N,C) and the absolute channel matrix (N, len(CHANNEL_NAMES))."""
    e = recent_consistency(inf['cons_obs'], inf['cons_pred'], prev_ok)
    lat, along, head = RTC.residual_components(seqs, inf['pos_mean'])
    comp = {'lat': lat, 'along': along, 'head': head}
    series = {k[len('series_'):]: v for k, v in inf.items() if k.startswith('series_')}
    return e, evidence_channels(e, comp, series, prev_ok)


def _flatten_series(inf):
    for k, v in inf.pop('series', {}).items():
        inf[f'series_{k}'] = v
    return inf


def build_pool(model, device, args):
    cache = os.path.join(args.output_dir, f"cal_pool_{int(os.path.getmtime(args.model))}.npz")   # keyed on the checkpoint
    ds = TrajectoryDataset(cfg.CAL_DIR)
    trial, _ = _trial_ids_for(cfg.CAL_DIR)
    if os.path.exists(cache) and not args.no_cache:
        z = np.load(cache, allow_pickle=True)
        inf = {k: z[k] for k in z.files}
    else:
        inf = _flatten_series(L2.infer(model, device, ds, args.batch))
        np.savez(cache, **inf)
    assert 'cons_pred' in inf, "model has no consistency head -- run with STGAT_GRAPH_FRAME=ego_v4/ego_v5"
    seqs = ds.sequences
    yaw = np.array([s['past'][-1]['yaw'] for s in seqs])
    pool = {'trial': trial, 'h': inf['h'], 'pos_mean': inf['pos_mean'],
            'err_local': L2._rot(inf['pos_err'], -yaw), 'seqs': seqs}
    prev_ok = RTC.prev_ok_from_trial(trial)
    e, Xch = _layer1_raw(inf, seqs, prev_ok)
    t_all = np.zeros(len(trial))
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        t_all[m] = np.arange(len(m)) * DT
    cal = {}
    inputs = step_inputs(trial, args) if (GAP_SOURCE == 'step' or NDT_CHANNEL) else None
    if NDT_CHANNEL:
        calibrate_ndt(cal, window_speed(seqs), inputs[2], inputs[3], inputs[4])
        nd = np.zeros((len(trial), 2))
        for tid in np.unique(trial):
            m = trial == tid
            nd[m] = ndt_channels(t_all[m], inputs[2][m], inputs[3][m], cal)
        Xch = np.concatenate([Xch, nd], 1)
        print(f"  Layer 1 NDT channels: ndt_gap nominal q99 {np.nanquantile(nd[:, 0], .99):.2f} (NaN {np.isnan(nd[:, 0]).mean():.1%}), "
              f"NDT silent > {NDT_HOLD_S} s on {np.isinf(nd[:, 1]).mean():.2%} of nominal windows")
    # per-channel nominal references (for fault trials) and leave-one-trial-out
    # p-values for the calibration windows themselves
    ref_all = [np.sort(Xch[~np.isnan(Xch[:, c]), c]) for c in range(Xch.shape[1])]
    Pn = np.ones_like(Xch)
    for tid in np.unique(trial):
        m = trial == tid
        ref_loo = [np.sort(Xch[(~m) & ~np.isnan(Xch[:, c]), c]) for c in range(Xch.shape[1])]
        Pn[m] = pvalues(Xch[m], ref_loo)
    u, pc = combined_score(Pn)
    flag = (pc < ALPHA_FLAG).astype(float)
    int_ch = (2, 3, 4) if e.shape[1] >= 5 else ((2, 3) if e.shape[1] >= 4 else (0, 1))
    cal.update({'ref': ref_all, 'int_ch': int_ch,
           'q90': np.nanquantile(np.abs(e), 0.90, axis=0),
           'q99': np.nanquantile(np.abs(e), 0.99, axis=0),
           'kappa': float(np.quantile(u, args.kappa_q))})
    # (h is calibrated on distrust episodes per hour below; the cap = 2h only acts above h)
    # h: the lowest threshold giving <= args.max_episodes_per_hour distrust
    # episodes on nominal driving (episodes = runs of S > h merged across the
    # recovery window) -- an operational rate rather than a share of windows
    S_by = {tid: capped_cusum(t_all[trial == tid], u[trial == tid], cal['kappa'], np.inf) for tid in np.unique(trial)}
    hours = len(trial) * DT / 3600
    S_unc = np.concatenate(list(S_by.values()))
    cal['h'] = float(np.quantile(S_unc, 0.9999))
    for q in np.linspace(0.95, 0.9999, 200):
        h = float(np.quantile(S_unc, q))
        if h <= 0:
            continue
        eps = sum(len(L2._alarm_episodes(t_all[trial == tid], S_by[tid] > h, RECOVERY_W_S)) for tid in S_by)
        if eps / hours <= args.max_episodes_per_hour:
            cal['h'] = h
            break
    cal['cap'] = 2.0 * cal['h']
    Nall = np.concatenate([scan_count(t_all[trial == tid], flag[trial == tid]) for tid in np.unique(trial)])
    cal['n_off'] = float(np.quantile(Nall, 0.95))
    # nominal drift bands of the 2b integrator: integrate the pose channels
    # from start times every 10 s, up to 60 s, and take the 95% |.| per tau
    v_all = window_speed(seqs)
    grid = np.arange(1, 601) * DT
    acc = {k: [[] for _ in grid] for k in ('Psi', 'X', 'Y')}
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        for s0 in range(0, len(m), 100):
            mm = m[s0:s0 + 600]
            Psi, Xi, Yi = run_integrator(e[mm][:, list(int_ch)], v_all[mm], t_all[mm] - t_all[mm][0])
            for g in range(min(len(mm), len(grid))):
                acc['Psi'][g].append(abs(Psi[g])); acc['X'][g].append(abs(Xi[g])); acc['Y'][g].append(abs(Yi[g]))
    bands = {'tau': grid}
    for k in acc:
        bands[k] = np.array([np.quantile(a, 0.95) if len(a) else np.nan for a in acc[k]])
        bands[k] = np.maximum.accumulate(np.nan_to_num(bands[k], nan=np.nanmax(bands[k])))
    cal['bands'] = bands
    lq_all = window_locq(seqs)
    if lq_all is not None:
        cal['lq_q'] = (float(np.quantile(lq_all[:, 0], 0.95)), float(np.quantile(lq_all[:, 1], 0.05)))
        cal['lq_ref'] = tuple(float(x) for x in (np.quantile(lq_all[:, 0], 0.5), np.quantile(lq_all[:, 0], 0.99),
                                                  np.quantile(lq_all[:, 1], 0.01), np.quantile(lq_all[:, 1], 0.5)))
    pool['cal'] = cal
    pool['se_rate'] = cal['q90'][list(int_ch[:2])] / 1.645
    pe = np.array([L2.pose_error(s) for s in seqs[::5]])
    pool['pose_sigma'] = pe.std(0)
    g_step = calibrate_step_gaps(cal, trial, t_all, v_all, lq_all, u, flag, e, args, inputs) if GAP_SOURCE == 'step' else None
    if g_step is not None:
        # the projection's rate is the 0.5 s mean of the de-biased step gaps: its nominal spread
        sm = np.concatenate([np.stack([np.convolve(np.nan_to_num(g_step[0][m][:, c]), np.ones(5) / 5, 'same')
                                       for c in (0, 1)], -1)
                             for m in (np.where(trial == tid)[0] for tid in np.unique(trial))])
        mv = np.concatenate([v_all[trial == tid] for tid in np.unique(trial)]) > 1.0
        pool['se_rate'] = np.quantile(np.abs(sm[mv]), 0.90, axis=0) / 1.645
        print(f"  projection rate noise: {np.degrees(pool['se_rate'][0]):.3f} deg/s, {pool['se_rate'][1]:.3f} m/s "
              f"(projection: {PROJECTION})")
    ev = None
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        sub = evidence_state(t_all[m], u[m], flag[m], e[m], v_all[m], cal,
                             lq_all[m] if lq_all is not None else None)
        sub = apply_estimator(sub, t_all[m], e[m], v_all[m], lq_all[m] if lq_all is not None else None, cal,
                              g=g_step[0][m] if g_step is not None else None,
                              rh=g_step[1][m] if g_step is not None else None,
                              za=g_step[2][m] if g_step is not None else None,
                              nv=g_step[3][m] if g_step is not None else None)
        if ev is None:
            ev = {k: np.zeros(len(trial)) for k in sub}
        for k in sub:
            ev[k][m] = sub[k]
    ev['u'] = u
    pool['ev'] = ev
    pool['t_all'] = t_all
    pool['e'], pool['v'], pool['lq'], pool['flag'] = e, v_all, lq_all, flag
    eps = sum(len(L2._alarm_episodes(t_all[trial == tid], ev['D'][trial == tid] > 0, 1.0)) for tid in np.unique(trial))
    hours = len(trial) * DT / 3600
    print(f"Calibration: {len(trial)} windows ({hours:.2f} h), {len(np.unique(trial))} trials; integrating channels {int_ch}")
    print(f"  bounded score u: kappa {cal['kappa']:.2f}, h {cal['h']:.2f} (target <= {args.max_episodes_per_hour}/h), "
          f"cap {cal['cap']:.2f}, recovery n_off {cal['n_off']:.0f} "
          f"in {RECOVERY_W_S:.0f} s")
    print(f"  nominal (LOO): distrusted {ev['D'].mean():.2%}, envelope active {ev['active'].mean():.2%}, "
          f"distrust episodes {eps} = {eps / hours:.1f} per hour")
    print(f"  nominal 95% drift band at 3 s / 10 s: heading {np.degrees(drift_band(bands, 3, 'Psi')):.1f} / "
          f"{np.degrees(drift_band(bands, 10, 'Psi')):.1f} deg, lateral {drift_band(bands, 3, 'Y'):.2f} / "
          f"{drift_band(bands, 10, 'Y'):.2f} m")
    return pool


def step_inputs(trial, args):
    """Per-step gaps, the estimate's yaw rate, estimate - NDT and NVTL, and
    the true pose error for every calibration window (raw bags, cached per
    trial in output_dir/step_gaps)."""
    _, files = _trial_ids_for(cfg.CAL_DIR)
    G = np.zeros((len(trial), 3))
    RH = np.zeros(len(trial))
    ZA = np.full((len(trial), 3), np.nan)
    NV = np.full(len(trial), np.nan)
    TRUE = np.zeros((len(trial), 3))
    for tid, fname in enumerate(files):
        m = np.where(trial == tid)[0]
        name = fname[:-4]
        cache = os.path.join(args.output_dir, 'step_gaps', f'{name}.npz')
        if os.path.exists(cache) and not args.no_cache:
            z = np.load(cache)
            if 'za' in z:
                G[m], RH[m], ZA[m], NV[m], TRUE[m] = z['g'], z['rh'], z['za'], z['nv'], z['true']
                continue
        run = find_nominal_run(name)
        assert run is not None, name
        ta = PG.nominal_window_times(run)
        assert len(ta) == len(m), (name, len(ta), len(m))
        B = PG.read_bag(os.path.join(run, 'rosbag'))
        g, true = PG.step_gaps(B, ta)
        rh = PG.step_yaw_rate(B, ta)
        za, nv = PG.ndt_meas_at(os.path.join(run, 'rosbag'), ta)
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        np.savez(cache, g=g, true=true, ta=ta, rh=rh, za=za, nv=nv)
        G[m], RH[m], ZA[m], NV[m], TRUE[m] = g, rh, za, nv, true
    return G, RH, ZA, NV, TRUE


def calibrate_ndt(cal, v_all, ZA, NV, TRUE):
    """fix A: NDT's own error (z - delta_true, from truth on nominal
    calibration trials only) and the NVTL lock gate (its nominal minimum while
    moving); the spread of estimate - NDT itself (scale of the ndt_gap channel)."""
    okz = (v_all > 1.0) & np.isfinite(ZA).all(1)
    if not okz.any():
        return
    err = TRUE[okz] - ZA[okz]
    err[:, 0] = PG.wrap(err[:, 0])
    cal['ndt_R'] = np.diag(err.var(0))
    cal['nvtl_min'] = float(np.nanmin(NV[okz]))
    zz = ZA[okz].copy()
    zz[:, 0] = PG.wrap(zz[:, 0])
    cal['ndt_gap_std'] = zz.std(0)
    print(f"  NDT reference: error std {np.degrees(np.sqrt(cal['ndt_R'][0, 0])):.3f} deg, "
          f"{np.sqrt(cal['ndt_R'][1, 1]):.3f} / {np.sqrt(cal['ndt_R'][2, 2]):.3f} m; NVTL gate {cal['nvtl_min']:.2f}"
          f"{'  (used: --reference ndt)' if REFERENCE == 'ndt' else ''}; estimate - NDT std "
          f"{np.degrees(cal['ndt_gap_std'][0]):.3f} deg, {cal['ndt_gap_std'][1]:.3f} / {cal['ndt_gap_std'][2]:.3f} m")


def calibrate_step_gaps(cal, trial, t_all, v_all, lq_all, u, flag, e, args, inputs=None):
    """GAP_SOURCE 'step': per-step gaps for every calibration window,
    de-biased leave-one-trial-out; the step input's drift bands (Q) and the
    gate for moving the envelope (STEP_GATE_Q nominal quantile of the filter's
    own estimate, LOO). Returns the de-biased gaps, the estimate's per-step
    yaw rate, estimate - NDT and NVTL."""
    G, RH, ZA, NV, TRUE = inputs if inputs is not None else step_inputs(trial, args)
    if 'nvtl_min' not in cal:
        calibrate_ndt(cal, v_all, ZA, NV, TRUE)
    moving = v_all > 1.0
    cal['step_bias'] = G[moving].mean(0)
    Gd = np.zeros_like(G)
    for tid in np.unique(trial):
        m = trial == tid
        Gd[m] = G[m] - G[moving & ~m].mean(0)
    # drift bands of the plain integral (starts every 10 s, up to 60 s): 95% |.| per tau
    grid = np.arange(1, 601) * DT
    acc = {k: [[] for _ in grid] for k in ('Psi', 'X', 'Y')}
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        for s0 in range(0, len(m), 100):
            mm = m[s0:s0 + 600]
            dt = np.r_[0, np.clip(np.diff(t_all[mm]), 0, 0.3)]
            I = np.cumsum(Gd[mm] * dt[:, None], 0)
            for i in range(len(mm)):
                for c, k in enumerate(('Psi', 'X', 'Y')):
                    acc[k][i].append(abs(I[i, c]))
    bands = {'tau': grid}
    for k in acc:
        b = np.array([np.quantile(a, 0.95) if len(a) else np.nan for a in acc[k]])
        bands[k] = np.maximum.accumulate(np.nan_to_num(b, nan=np.nanmax(b)))
    cal['step_bands'] = bands
    # gate: nominal quantile of the filter's estimate (Layer 1 distrust as in deployment)
    mags = []
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        sub = evidence_state(t_all[m], u[m], flag[m], e[m], v_all[m], cal, lq_all[m])
        d, _ = step_filter(t_all[m], Gd[m], v_all[m], lq_all[m], sub['D'], cal, RH[m], ZA[m], NV[m])
        mags.append(np.abs(d[:, [0, 2]]))
    mags = np.concatenate(mags)
    cal['step_gate'] = (float(np.quantile(mags[:, 0], STEP_GATE_Q)), float(np.quantile(mags[:, 1], STEP_GATE_Q)))
    print(f"  step gaps: nominal mean {np.degrees(cal['step_bias'][0]):+.3f} deg/s, {cal['step_bias'][1]:+.3f} / "
          f"{cal['step_bias'][2]:+.3f} m/s; band at 3 s heading {np.degrees(drift_band(bands, 3, 'Psi')):.2f} deg, "
          f"lateral {drift_band(bands, 3, 'Y'):.2f} m; gate (q{STEP_GATE_Q}) {np.degrees(cal['step_gate'][0]):.2f} deg / "
          f"{cal['step_gate'][1]:.2f} m")
    return Gd, RH, ZA, NV


# ── nominal floor ───────────────────────────────────────────────────────────

def mode_nominal(pool, drivable, map_data, args):
    rng = np.random.default_rng(args.seed)
    idx = np.arange(0, len(pool['trial']), args.nominal_stride)
    P = {v: np.zeros(len(idx)) for v in VARIANTS}
    for r, i in enumerate(idx):
        out, _, _ = evaluate(pool['seqs'][i], pool['pos_mean'][i], pool['h'][i], pool, pool['ev'], i,
                             drivable, map_data, rng, args, exclude_trial=pool['trial'][i])
        for v in VARIANTS:
            P[v][r] = out[v]
        if (r + 1) % 1000 == 0:
            print(f"  nominal {r + 1}/{len(idx)}")
    P['evidence_dP'] = P['evidence'] - P['nominal']
    pool['nom_ref'] = (pool['h'][idx], P['evidence'].copy())
    P['evidence_local'] = P['evidence'] - local_level(pool['h'][idx], pool['h'][idx], P['evidence'], args.k_neighbors,
                                                      pool['trial'][idx], pool['trial'][idx])
    thr = {v: max(float(np.quantile(P[v], 1 - args.far)), 0.05 if v == 'evidence_dP' else 0.0) for v in ALARMS}
    res = {'n_windows': int(len(idx)), 'far': args.far, 'thresholds': thr,
           'layer1_flag_rate': float(pool['ev']['D'][idx].mean()),
           'variants': {v: {'mean': float(P[v].mean()), 'p95': float(np.quantile(P[v], .95)),
                            'p99': float(np.quantile(P[v], .99)), 'frac_gt_0.1': float((P[v] > 0.1).mean())}
                        for v in ALARMS}}
    print(f"\n=== Nominal P(violation within 3 s), leave-one-trial-out ({len(idx)} windows) ===")
    for v in ALARMS:
        x = res['variants'][v]
        print(f"  {v:<11} mean {x['mean']:.4f}  p95 {x['p95']:.3f}  p99 {x['p99']:.3f}  threshold@1% {thr[v]:.3f}")
    print(f"  layer1 flag on nominal windows: {res['layer1_flag_rate']:.2%}")
    with open(os.path.join(args.output_dir, 'nominal_floor.json'), 'w') as f:
        json.dump(res, f, indent=2)
    # per-window series, for threshold sweeps (operating curves) offline
    np.savez(os.path.join(args.output_dir, 'series_nominal.npz'), trial=pool['trial'][idx],
             t=pool['t_all'][idx], D=pool['ev']['D'][idx], **{f'P_{v}': P[v] for v in ALARMS})
    return res


# ── fault trials ────────────────────────────────────────────────────────────

def process_trial(run_dir, model, device, pool, builder, args):
    from inspect_fault_predictions import process_trial as pt
    from trials import campaign_kind
    camp = run_dir.split(os.sep)[-3]
    tr = pt(run_dir, camp, builder, campaign_kind(camp))
    if tr is None:
        return None
    seqs, t = tr['sequences'], tr['t_rel']
    inf = _flatten_series(L2.infer(model, device, L2._SeqList(seqs), args.batch))
    prev_ok = RTC.prev_ok_from_time(t)
    e, Xch = _layer1_raw(inf, seqs, prev_ok)
    bag = os.path.join(run_dir, 'rosbag')
    za = nv = None
    if REFERENCE == 'ndt' or NDT_CHANNEL:
        za, nv = PG.ndt_meas_at(bag, t + tr['t0'])
    if NDT_CHANNEL:
        Xch = np.concatenate([Xch, ndt_channels(t, za, nv, pool['cal'])], 1)
    P = pvalues(Xch, pool['cal']['ref'])
    u, pc = combined_score(P)
    v = window_speed(seqs)
    lq = window_locq(seqs)
    ev = evidence_state(t, u, (pc < ALPHA_FLAG).astype(float), e, v, pool['cal'], lq)
    g = rh = None
    if GAP_SOURCE == 'step':
        B = PG.read_bag(bag)
        g = PG.step_gaps(B, t + tr['t0'])[0] - pool['cal']['step_bias']
        rh = PG.step_yaw_rate(B, t + tr['t0'])
    if REFERENCE != 'ndt':
        za = nv = None
    ev = apply_estimator(ev, t, e, v, lq, pool['cal'], g=g, rh=rh, za=za, nv=nv)
    ev['u'] = u
    ev['pchan'] = P
    bag = os.path.join(run_dir, 'rosbag')
    gt, est = RTC.read_pose_yaw(bag, L2.GT_TOPIC), RTC.read_pose_yaw(bag, L2.EST_TOPIC)
    return {'rel': os.path.relpath(run_dir, L2.DATA_DIR), 'seqs': seqs, 't': t, 't0': tr['t0'],
            'fault_windows': tr['fault_windows'], 'inf': inf, 'e': e, 'Xch': Xch,
            'ev': ev, 'v': v, 'gt': gt, 'est': est, 'gap': g}


def ground_truth(tr, drivable):
    gt, est, t0 = tr['gt'], tr['est'], tr['t0']
    rm = L2.margin_lib.road_margin(drivable.signed_distance(gt[:, 1], gt[:, 2]))
    dep = float(gt[np.argmax(rm < 0), 0] - t0) if (rm < 0).any() else None
    ta = tr['t'] + t0
    gi = np.searchsorted(gt[:, 0], ta).clip(0, len(gt) - 1)
    ei = np.searchsorted(est[:, 0], ta).clip(0, len(est) - 1)
    d = est[ei, 1:3] - gt[gi, 1:3]
    n = np.stack([-np.sin(est[ei, 3]), np.cos(est[ei, 3])], -1)
    return {'rm': rm, 'gt_t': gt[:, 0] - t0, 'departure': dep,
            'true_psi': RTC.wrap(est[ei, 3] - gt[gi, 3]),     # estimated - true heading
            'true_lat': (d * n).sum(-1)}                       # estimated - true lateral


def summarize(rel, t, P, D, fault_windows, dep, thr, gap):
    fs = min((w['start'] for w in fault_windows), default=None)
    pre = t < (fs if fs is not None else np.inf)
    inf_ = np.array([any(w['start'] <= x <= w['end'] for w in fault_windows) for x in t])
    s = {'trial': rel, 'fault_start': fs, 'departure': dep}
    alarms = {v: P[v] > thr[v] for v in ALARMS}
    alarms['layer1'] = D > 0
    for name, a in alarms.items():
        eps = L2._alarm_episodes(t, a, gap)
        d = {'pre_fault_alarm_rate': float(a[pre].mean()) if pre.any() else None,
             'in_fault_alarm_rate': float(a[inf_].mean()) if inf_.any() else None}
        if dep is not None and fs is not None:
            live = [(a0, a1) for (a0, a1) in eps if a0 <= dep and a1 >= dep - gap]
            d['lead_time_s'] = float(dep - live[0][0]) if live else None
            d['alarm_start_after_fault_s'] = float(live[0][0] - fs) if live else None
        s[name] = d
    return s


def mode_faults(model, device, pool, drivable, map_data, nominal, args):
    from st_gat.pipeline.State_Estimator.MapProcessor import MapProcessor
    from st_gat.pipeline.sequence_builder import SequenceBuilder
    builder = SequenceBuilder(MapProcessor(cfg.MAP_FILE).map_data, route=[])
    thr = nominal['thresholds']
    summaries, series = [], []
    for run_dir in L2._fault_trials(fault_campaigns()):
        rel = os.path.relpath(run_dir, L2.DATA_DIR)
        if args.trials and not any(rel.startswith(x) for x in args.trials):
            continue
        print(f"\n[{rel}]")
        tr = process_trial(run_dir, model, device, pool, builder, args)
        if tr is None:
            summaries.append({'trial': rel, 'skipped': True})
            continue
        g = ground_truth(tr, drivable)
        rng = np.random.default_rng(args.seed)
        idx = np.arange(0, len(tr['seqs']), args.fault_stride)
        P = {v: np.zeros(len(idx)) for v in VARIANTS}
        for r, i in enumerate(idx):
            out, _, _ = evaluate(tr['seqs'][i], tr['inf']['pos_mean'][i], tr['inf']['h'][i], pool, tr['ev'], i,
                                 drivable, map_data, rng, args)
            for v in VARIANTS:
                P[v][r] = out[v]
        P['evidence_dP'] = P['evidence'] - P['nominal']
        P['evidence_local'] = P['evidence'] - local_level(tr['inf']['h'][idx], *pool['nom_ref'], args.k_neighbors)
        t = tr['t'][idx]
        s = summarize(rel, t, P, tr['ev']['D'][idx], tr['fault_windows'], g['departure'], thr, args.alarm_gap_s)
        summaries.append(s)
        series.append({'trial': rel, 't': t, 'D': tr['ev']['D'][idx], 'fault_windows': tr['fault_windows'],
                       'departure': g['departure'], 'true_psi': g['true_psi'][idx], 'true_lat': g['true_lat'][idx],
                       'Psi': tr['ev']['Psi'][idx], 'Y': tr['ev']['Y'][idx], 'u': tr['ev']['u'][idx],
                       'rm_t': g['gt_t'], 'rm': g['rm'], **{f'P_{v}': P[v] for v in ALARMS}})
        print("  " + "  ".join(f"{k}: {s[k].get('lead_time_s')}" if g['departure'] else
                               f"{k}: {s[k]['in_fault_alarm_rate']}" for k in ALARMS + ['layer1']))
        if args.plot_all or any(rel.startswith(x) for x in FEATURED):
            plot_timeseries(tr, g, t, idx, P, thr, args)
            plot_filmstrip(tr, g, pool, drivable, map_data, args)
            if rel.startswith(GIF_TRIAL):
                make_gif(tr, g, pool, drivable, map_data, args)
        with open(os.path.join(args.output_dir, 'fault_summary.json'), 'w') as f:
            json.dump(summaries, f, indent=2)
    if not args.trials:
        with open(os.path.join(args.output_dir, 'series_faults.pkl'), 'wb') as f:
            pickle.dump(series, f)
    print_table(summaries)
    return summaries


def print_table(summaries):
    cols = ['layer1', 'nominal', 'evidence', 'evidence_dP', 'evidence_local', 'deadreckon']
    print(f"\n{'trial':<46}{'GT dep':>8}" + ''.join(f"{c:>18}" for c in cols))
    for s in summaries:
        if s.get('skipped'):
            print(f"{s['trial']:<46}  skipped")
            continue
        def cell(c):
            d = s[c]
            if s['departure'] is not None:
                if d.get('lead_time_s') is None:
                    return 'MISS'
                return f"{d['lead_time_s']:.1f}s (f+{d['alarm_start_after_fault_s']:.1f})"
            return f"{d['in_fault_alarm_rate'] or 0:.2f}/{d['pre_fault_alarm_rate'] or 0:.2f}"
        dep = f"{s['departure']:.1f}" if s['departure'] is not None else '-'
        print(f"{s['trial'][:45]:<46}{dep:>8}" + ''.join(f"{cell(c):>18}" for c in cols))
    print("(departure trials: lead time before the real departure (alarm start, s after fault onset);"
          " others: in-fault / pre-fault alarm rate)")


# ── plots ───────────────────────────────────────────────────────────────────

def _shade(ax, tr, g):
    for w in tr['fault_windows']:
        ax.axvspan(w['start'], w['end'], color='#ff7f0e', alpha=0.10, lw=0)
    if g['departure'] is not None:
        ax.axvline(g['departure'], color='#d62728', ls='--', lw=1.2)


def plot_timeseries(tr, g, t, idx, P, thr, args):
    """Predictions' evidence, the integrated pose error vs ground truth, and
    P(violation), on one time axis."""
    ev, T = tr['ev'], tr['t']
    cal = args._pool_cal
    fig, ax = plt.subplots(5, 1, figsize=(13, 14), sharex=True,
                           gridspec_kw={'height_ratios': [1.1, 1.1, 1.2, 1.2, 1.6]})
    a = ax[0]
    a.plot(T, ev['u'], color='#7f7f7f', lw=0.7, label='bounded evidence score u (all channels, Bonferroni)')
    a.plot(T, ev['S'] / cal['h'], color='k', lw=1.6, label='capped CUSUM S / threshold h')
    a.fill_between(T, 0, 12, where=ev['D'] > 0, color='#d62728', alpha=0.10, step='mid', label='distrusted')
    a.fill_between(T, 0, 12, where=(ev['active'] > 0) & (ev['D'] == 0), color='#9467bd', alpha=0.10, step='mid',
                   label='carrying pose error')
    a.axhline(1, color='grey', ls=':', lw=0.8)
    a.set_ylim(0, 12)
    a.set_ylabel('evidence')
    a.legend(fontsize=7, loc='upper left', ncol=2)
    a.set_title('Layer 1: WHEN (bounded score, capped CUSUM, recovery test)', fontsize=9, loc='left')
    a = ax[1]
    iy = cal['int_ch'][0]
    if tr.get('gap') is not None:
        # step: the corrected per-step gaps are what 2b integrates (the heads only feed Layer 1)
        gs = tr['gap']
        a.plot(T, np.degrees(gs[:, 0]), color='#9467bd', lw=1.0, label='heading gap: pose - report yaw rate (deg/s)')
        a.plot(T, 10 * gs[:, 2], color='#2ca02c', lw=1.0, label='lateral gap: pose - report lateral velocity (x10 m/s)')
        lim = max(2.0, 1.1 * float(np.nanquantile(np.abs(np.c_[np.degrees(gs[:, 0]), 10 * gs[:, 2]]), 0.999)))
        a.set_ylim(-lim, lim)
        a.set_ylabel('per-step gap')
        a.legend(fontsize=7, loc='upper left')
        a.set_title('Corrected per-step consistency gaps (2b input): HOW MUCH and WHICH WAY', fontsize=9, loc='left')
    elif iy != 0:
        a.plot(T, np.degrees(tr['e'][:, 0]), color='#bcbd22', lw=0.8, label='EKF - vehicle yaw-rate residual (deg/s, WHEN only)')
    if tr.get('gap') is None:
        a.plot(T, np.degrees(tr['e'][:, iy]), color='#9467bd', lw=1.2,
               label=('pose' if iy else 'EKF') + ' - vehicle yaw-rate residual (deg/s, integrated by 2b)')
        a.fill_between(T, -np.degrees(cal['q99'][iy]), np.degrees(cal['q99'][iy]), color='#9467bd', alpha=0.12,
                       label='nominal 99% band')
        a.set_ylim(-60, 60)
        a.set_ylabel('consistency\nresidual')
        a.legend(fontsize=7, loc='upper left')
        a.set_title('Layer 1, consistency head: HOW MUCH and WHICH WAY', fontsize=9, loc='left')
    a = ax[2]
    a.plot(T, np.degrees(ev['Psi']), color='#9467bd', lw=1.6, label='2b integrated heading error Psi')
    a.fill_between(T, np.degrees(ev['Psi'] - ev['sPsi']), np.degrees(ev['Psi'] + ev['sPsi']), color='#9467bd',
                   alpha=0.15, label='+/- integrated band')
    a.plot(T, np.degrees(g['true_psi']), color='k', lw=1, label='TRUE: estimated - AWSIM heading')
    a.set_ylim(-60, 60)
    a.set_ylabel('heading\nerror (deg)')
    a.legend(fontsize=7, loc='upper left')
    a.set_title('2b: integrated evidence vs ground truth', fontsize=9, loc='left')
    a = ax[3]
    a.plot(T, ev['Y'], color='#9467bd', lw=1.6, label='2b integrated lateral offset Y')
    a.plot(T, g['true_lat'], color='k', lw=1, label='TRUE: estimated - AWSIM lateral (m)')
    a.plot(g['gt_t'], g['rm'], color='#d62728', lw=0.8, alpha=0.7, label='true road margin (m)')
    a.axhline(0, color='grey', lw=0.6)
    a.set_ylim(-8, 8)
    a.set_ylabel('metres')
    a.legend(fontsize=7, loc='upper left')
    a = ax[4]
    col = {'nominal': '#7f7f7f', 'evidence': '#9467bd', 'deadreckon': '#e377c2'}
    lab = {'nominal': '2a nominal only', 'evidence': '2a + 2b evidence (method)', 'deadreckon': 'dead-reckoning baseline'}
    for v in VARIANTS:
        a.plot(t, P[v], color=col[v], lw=1.8 if v == 'evidence' else 1, ls='-' if v != 'deadreckon' else '--',
               label=f"{lab[v]} (alarm > {thr[v]:.2f})")
    a.plot(t, P['evidence_dP'], color='#17becf', lw=1.2, label=f"dP = evidence - nominal (alarm > {thr['evidence_dP']:.2f})")
    a.plot(t, P['evidence_local'], color='#9467bd', lw=1.2, ls='--',
           label=f"local = evidence - nominal q95 at similar scenes (alarm > {thr['evidence_local']:.2f})")
    a.fill_between(T, 0, 1.05, where=ev['active'] > 0, color='#9467bd', alpha=0.06, step='mid', label='envelope moved')
    a.set_ylim(-0.02, 1.05)
    a.set_ylabel('P(violation\nwithin 3 s)')
    a.legend(fontsize=7, loc='upper left')
    a.set_xlabel('seconds since trial start  (orange = fault active, red dashed = real road departure)')
    for x in ax:
        _shade(x, tr, g)
    fig.suptitle(f"{tr['rel']} — evidence, envelope growth and P(violation)", fontsize=11)
    fig.tight_layout(rect=[0, 0, 1, 0.98])
    fig.savefig(os.path.join(args.output_dir, f"timeseries_{tr['rel'].replace('/', '__')}.png"), dpi=110)
    plt.close(fig)


def _frame_panel(ax, tr, g, i, pool, drivable, map_data, args, title=True):
    seq = tr['seqs'][i]
    rng = np.random.default_rng(args.seed + i)
    out, draws, objs = evaluate(seq, tr['inf']['pos_mean'][i], tr['inf']['h'][i], pool, tr['ev'], i,
                                drivable, map_data, rng, args, keep=True)
    ref = L2._ref(seq)
    past = L2._past_xy(seq)
    fut = L2._future_xy(seq)
    mu = ref + tr['inf']['pos_mean'][i] * R_POS
    half = 28
    x0, y0 = ref[0] - half, ref[1] - half
    i0, j0 = int((x0 - drivable.x0) / drivable.res), int((y0 - drivable.y0) / drivable.res)
    npx = int(2 * half / drivable.res)
    ax.imshow(drivable.mask[j0:j0 + npx, i0:i0 + npx], origin='lower', extent=[x0, x0 + 2 * half, y0, y0 + 2 * half],
              cmap='Greys', vmin=0, vmax=2.5)
    for traj in draws['nominal'][0][::4]:
        ax.plot(traj[:, 0], traj[:, 1], color='#8c8c8c', lw=0.5, alpha=0.35)
    traj_e, viol_e = draws['evidence']
    for k in range(0, len(viol_e), 2):
        ax.plot(traj_e[k, :, 0], traj_e[k, :, 1], color='#d62728' if viol_e[k] else '#2ca02c', lw=0.6, alpha=0.45)
    ax.plot(past[:, 0], past[:, 1], 'k-', lw=2)
    ax.plot(mu[:, 0], mu[:, 1], color='#1f77b4', lw=2)
    ax.plot(fut[:, 0], fut[:, 1], color='#1f77b4', lw=1, ls=':')
    t_abs = tr['t'][i] + tr['t0']
    gs = (tr['gt'][:, 0] >= t_abs - 3) & (tr['gt'][:, 0] <= t_abs + 3)
    ax.plot(tr['gt'][gs, 1], tr['gt'][gs, 2], color='#ff7f0e', lw=2, ls='--')
    for m in range(len(objs[2])):
        ax.plot(objs[0][m, :, 0], objs[0][m, :, 1], 'm-', lw=1)
    ax.set_xlim(x0, x0 + 2 * half)
    ax.set_ylim(y0, y0 + 2 * half)
    ax.set_aspect('equal')
    ax.set_xticks([])
    ax.set_yticks([])
    if title:
        _frame_title(ax, tr, g, i, out)
    return out


def _frame_legend_handles():
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    return [Line2D([], [], color='k', lw=2, label="past path, as the vehicle's own estimate saw it"),
            Line2D([], [], color='#ff7f0e', lw=2, ls='--', label='TRUE path (AWSIM ground truth), -3 s to +3 s'),
            Line2D([], [], color='#1f77b4', lw=2, label='ST-GAT forecast (next 3 s)'),
            Line2D([], [], color='#1f77b4', lw=1, ls=':', label='what the estimate actually did next'),
            Line2D([], [], color='#8c8c8c', lw=1, label='2a nominal envelope (counterfactual futures, no evidence)'),
            Line2D([], [], color='#2ca02c', lw=1.5, label='2a+2b evidence envelope: future stays on the road'),
            Line2D([], [], color='#d62728', lw=1.5, label='2a+2b evidence envelope: future leaves the road'),
            Line2D([], [], color='m', lw=1, label='other road users (constant-velocity forecast)'),
            Patch(color='#bdbdbd', label='drivable area')]


def _frame_title(ax, tr, g, i, out):
    ev = tr['ev']
    fs = min((w['start'] for w in tr['fault_windows']), default=None)
    rel = f" (fault {tr['t'][i] - fs:+.1f} s)" if fs is not None else ''
    ax.set_title(f"t = {tr['t'][i]:.1f} s{rel}\n"
                 f"heading error: 2b {np.degrees(ev['Psi'][i]):+.1f}°, true {np.degrees(g['true_psi'][i]):+.1f}°\n"
                 f"P(violation): nominal {out['nominal']:.2f} → evidence {out['evidence']:.2f}", fontsize=11)


def _snapshot_times(tr, g):
    t = tr['t']
    fs = min((w['start'] for w in tr['fault_windows']), default=t[len(t) // 2])
    on = t[(tr['ev']['tau'] > 0) & (t >= fs - 1)]
    onset = on[0] if len(on) else fs + 2
    if g['departure'] is not None:
        dep = g['departure']
        times = [fs - 2, onset, (onset + dep) / 2, dep - 2, dep - 1, dep - 0.2]
    else:
        times = [fs - 2, onset, onset + 2, onset + 4, onset + 6, onset + 8]
    out = []
    for x in times:
        i = int(np.argmin(np.abs(t - x)))
        if i not in out:
            out.append(i)
    return sorted(out)


def plot_filmstrip(tr, g, pool, drivable, map_data, args):
    idxs = _snapshot_times(tr, g)
    fig, axes = plt.subplots(1, len(idxs), figsize=(4.4 * len(idxs), 7.6))
    axes = np.atleast_1d(axes)
    for ax, i in zip(axes, idxs):
        _frame_panel(ax, tr, g, i, pool, drivable, map_data, args)
    fig.suptitle(f"{tr['rel']}: the envelope over time (56 m x 56 m around the vehicle)", fontsize=13)
    fig.legend(handles=_frame_legend_handles(), loc='lower center', ncol=3, fontsize=12.5, frameon=False,
               handlelength=3)
    fig.tight_layout(rect=[0, 0.22, 1, 0.95])
    fig.savefig(os.path.join(args.output_dir, f"filmstrip_{tr['rel'].replace('/', '__')}.png"), dpi=110)
    plt.close(fig)


def make_gif(tr, g, pool, drivable, map_data, args):
    from matplotlib.animation import FuncAnimation, PillowWriter
    t = tr['t']
    fs = min((w['start'] for w in tr['fault_windows']), default=t[0])
    end = (g['departure'] + 1.5) if g['departure'] is not None else fs + 12
    frames = [int(np.argmin(np.abs(t - x))) for x in np.arange(fs - 3, end, 0.3)]
    fig = plt.figure(figsize=(6, 8.2))
    ax = fig.add_axes([0.04, 0.27, 0.92, 0.64])
    fig.legend(handles=_frame_legend_handles(), loc='lower center', ncol=1, fontsize=9.5, frameon=False)

    def draw(i):
        ax.clear()
        _frame_panel(ax, tr, g, i, pool, drivable, map_data, args)
    anim = FuncAnimation(fig, draw, frames=frames, interval=150)
    anim.save(os.path.join(args.output_dir, f"envelope_{tr['rel'].replace('/', '__')}.gif"), writer=PillowWriter(fps=6))
    plt.close(fig)


# ── main ────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['nominal', 'faults', 'all'], default='all')
    ap.add_argument('--model', default=cfg.MODEL_CONFIG['model_path'])
    ap.add_argument('--batch', type=int, default=256)
    ap.add_argument('--k-draws', type=int, default=200)
    ap.add_argument('--k-neighbors', type=int, default=150)
    ap.add_argument('--nominal-stride', type=int, default=5)
    ap.add_argument('--fault-stride', type=int, default=2)
    ap.add_argument('--kappa-q', type=float, default=0.99,
                    help='CUSUM reference kappa = this nominal quantile of the combined evidence strength')
    ap.add_argument('--max-episodes-per-hour', type=float, default=6.0,
                    help='onset threshold h = lowest value giving at most this many distrust episodes per hour of nominal driving')
    ap.add_argument('--far', type=float, default=0.01)
    ap.add_argument('--alarm-gap-s', type=float, default=1.0)
    ap.add_argument('--trials', nargs='*', default=None)
    ap.add_argument('--no-cache', action='store_true')
    ap.add_argument('--seed', type=int, default=20261007)
    ap.add_argument('--output-dir', default=OUT_DIR)
    ap.add_argument('--estimator', choices=['filter', 'legacy'], default='filter')
    ap.add_argument('--gap-source', choices=['head', 'step'], default='step',
                    help="2b filter input: corrected per-step gaps (pose_gaps.py, default) or the consistency heads' residuals")
    ap.add_argument('--reference', choices=['pseudo', 'ndt'], default='ndt',
                    help="2b filter update: the estimate - NDT measurement gated on NVTL (fix A, default) or "
                         "delta = 0 weighted by LiDAR health (pre-2026-11-22)")
    ap.add_argument('--projection', choices=['hybrid', 'rigid'], default='hybrid',
                    help="2b projection: per-step rotation while the reference is lost, offset only while it "
                         "holds the position (default), or the old rigid rotation of the whole path")
    ap.add_argument('--plot-all', action='store_true', help='timeseries + filmstrip for every fault trial')
    ap.add_argument('--ndt-channel', action='store_true',
                    help="Layer 1: add the estimate - NDT gap and NDT's lock score (NVTL) as evidence channels")
    args = ap.parse_args()
    global ESTIMATOR, GAP_SOURCE, REFERENCE, PROJECTION, NDT_CHANNEL
    ESTIMATOR, GAP_SOURCE, REFERENCE, PROJECTION = args.estimator, args.gap_source, args.reference, args.projection
    NDT_CHANNEL = args.ndt_channel
    os.makedirs(args.output_dir, exist_ok=True)
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    model = L2._load_model(args.model, device)
    map_data = L2.margin_lib.load_map(cfg.MAP_FILE)
    drivable = L2.margin_lib.DrivableArea(map_data)
    pool = build_pool(model, device, args)
    args._pool_cal = pool['cal']
    if args.mode in ('nominal', 'all'):
        nominal = mode_nominal(pool, drivable, map_data, args)
    else:
        with open(os.path.join(args.output_dir, 'nominal_floor.json')) as f:
            nominal = json.load(f)
        sn = np.load(os.path.join(args.output_dir, 'series_nominal.npz'))
        pool['nom_ref'] = (pool['h'][np.arange(0, len(pool['trial']), args.nominal_stride)], sn['P_evidence'])
    if args.mode in ('faults', 'all'):
        mode_faults(model, device, pool, drivable, map_data, nominal, args)


if __name__ == '__main__':
    main()
