#!/usr/bin/env python3
"""
H1 of docs/preregistration_forecaster.md: forecast-driven error growth.
DEVELOPMENT DATA ONLY (the 24 IMU trials of 2026-11-22). Nothing written by
this script is evidence for or against H1 (pre-registration, "Rules").

Old propagation ('const', layer2_envelope.evidence_bundle, unchanged): the
heading error over the horizon is psi(t) = Psi + rate * t, with rate the 0.5 s
mean of the de-biased per-step yaw gap (a constant rate for every
counterfactual).

New propagation ('h1'): a fault model fitted on the causal past 3 s of the
same evidence, then integrated along EACH counterfactual's own yaw profile:
  per-step yaw gap   g   = estimate's yaw increment - vehicle-report yaw increment (rad/s)
  estimated yaw rate r^  = the estimate's own per-step yaw rate (pose_gaps.step_yaw_rate)
  gyro model         r^ = k * w + b   (w = physical yaw rate)  =>  g = (k-1) w + b
  candidate models on the past FIT_S = 3 s (moving samples only, 0.5 s causal mean):
    bias   g = b                                   1 parameter
    scale  g = a + beta * r^  (OLS on the ESTIMATED rate, as pre-registered);
           k - 1 = beta / (1 - beta), b = a / (1 - beta)      2 parameters,
           identifiable only if std(r^) >= OMEGA_ID
    stuck  r^ = s (constant), so g = s - w        1 parameter (residual = r^ - s),
           identifiable only if std(w) >= OMEGA_ID, w = r^ - g
  choice by residual: BIC = RSS / sigma^2 + p ln n on n_eff = n / 5 (the
  0.5 s mean makes neighbours dependent), sigma = the nominal spread of the
  smoothed gap; a non-bias model is chosen only when its BIC beats bias by
  DBIC = 10 ("very strong" on the Kass-Raftery scale). All constants fixed
  before looking at fault results.
  propagation, counterfactual k with heading change dh_k(t) along its own path
  (path tangent, relative to the past course):
    bias   psi_k(t) = psi0_k + (rate + n_k) t                  (identical to 'const')
    scale  psi_k(t) = psi0_k + (b + n_k) t + (k-1) dh_k(t)
    stuck  psi_k(t) = psi0_k + (s + n_k) t - dh_k(t)
  i.e. psi_k(t) = psi0_k + int_0^t [b + (k-1) w_k(s)] ds with w_k the
  counterfactual's own yaw rate. n_k = the same nominal-sized rate noise as
  'const' (pool se_rate), psi0_k, the position shift and the along-track drift
  use the SAME random numbers as 'const', so 'h1' differs from 'const' only
  through the heading-error profile. The hybrid projection (lock / lost,
  per-step rotation of the increments) is layer2_envelope's, applied with the
  per-trajectory time-varying psi_k(t) instead of the rigid one.

Comparators: every configuration of layer2_forecast_ablation (stgat, plan, cv,
ctrv x key h (embedding) / kin). cv/h = "learned retrieval, simple forecast".

Stages:
  nominal [--shard i --nshards n]  nominal windows (stride 5, same rng as the ablation)
  faults [--trials ...]            fault trials (stride 2)
  report                           all pre-registered metrics + truth-of-error check
Usage: see experiments/analysis/_logs/h1_error_growth_run.sh
"""

import argparse
import glob
import json
import math
import os
import pickle
import sys
import time

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import layer2_forecast_ablation as FA  # noqa: E402
import layer2_envelope as LE  # noqa: E402
from layer2_envelope import L2, cfg, R_POS, DT  # noqa: E402
import pose_gaps as PG  # noqa: E402
from trials import fault_campaigns  # noqa: E402

T = cfg.OUTPUT_SEQ_LEN
CONFIGS = FA.CONFIGS
PROPS = ['const', 'h1', 'h1b']   # h1b: belief-frame scale fix (2026-11-28 follow-up)
VARS = ['nominal'] + PROPS
FORECASTERS = FA.FORECASTERS
OUT_DIR = os.path.join(cfg.ANALYSIS_ROOT, 'h1_error_growth_dev')
FIT_S = 3.0          # fault-model fit window (pre-registered: past 3 s)
SMOOTH = 5           # 0.5 s causal mean of g and r^ before the fit
OMEGA_ID = 0.03      # rad/s: a slope is identifiable only if its regressor varies this much
DBIC = 10.0          # non-bias model needs BIC this much below the bias model
MIN_N = 10           # fewer valid samples in the window -> bias
K_MINUS_1 = (-1.0, 2.0)
MANIFEST_PSI = math.radians(0.34)    # pre-registered tier band (gate ablation)
MANIFEST_LAT = 0.06
TURN_NOW = 0.05      # rad/s: |w(t0)| below this = not turning at the window
TURN_AHEAD = 0.10    # rad/s: a turn begins inside the horizon if max |w| over (t0, t0+3] exceeds this
MATCH_HARMLESS = 0.10
MODEL_NAMES = ['bias', 'scale', 'stuck']


# ── fault-model fit ─────────────────────────────────────────────────────────

def causal_mean(x, w=SMOOTH):
    c = np.r_[0.0, np.cumsum(x)]
    i = np.arange(len(x))
    lo = np.maximum(0, i + 1 - w)
    return (c[i + 1] - c[lo]) / (i + 1 - lo)


def fit_fault_models(t, g, rh, v, sigma):
    """Per window (causal): chosen model (0 bias, 1 scale, 2 stuck), b, k-1, s,
    and the three BICs. g, rh: per-step yaw gap and estimated yaw rate (rad/s)."""
    n = len(t)
    gs, rs = causal_mean(np.nan_to_num(g)), causal_mean(np.nan_to_num(rh))
    valid = (v > 1.0) & ~((g == 0) & (rh == 0))
    out = {'model': np.zeros(n, int), 'b': np.zeros(n), 'km1': np.zeros(n), 's': np.zeros(n),
           'bic': np.full((n, 3), np.nan), 'n': np.zeros(n, int), 'beta': np.zeros(n), 'a': np.zeros(n)}
    s2 = sigma ** 2
    for i in range(n):
        lo = max(0, i - int(round(FIT_S / DT)) + 1)
        j = np.arange(lo, i + 1)
        j = j[(t[i] - t[j] <= FIT_S + 1e-6) & valid[j]]
        out['n'][i] = len(j)
        if len(j) < MIN_N:
            continue
        y, x = gs[j], rs[j]
        w = x - y                                       # physical yaw rate
        neff = len(j) / SMOOTH
        sc = (1.0 / SMOOTH) / s2                         # RSS -> chi2 on n_eff
        rss_b = float(((y - y.mean()) ** 2).sum())
        bic = [rss_b * sc + 1 * math.log(neff), np.inf, np.inf]
        if x.std() >= OMEGA_ID:
            A = np.stack([np.ones_like(x), x], 1)
            coef, *_ = np.linalg.lstsq(A, y, rcond=None)
            rss_s = float(((y - A @ coef) ** 2).sum())
            bic[1] = rss_s * sc + 2 * math.log(neff)
            beta = min(float(coef[1]), 0.95)
            km1 = float(np.clip(beta / (1 - beta), *K_MINUS_1))
            out_b_s, out_km1 = float(coef[0]) / (1 - beta), km1
            out_a, out_beta = float(coef[0]), float(coef[1])
        if w.std() >= OMEGA_ID:
            rss_t = float(((x - x.mean()) ** 2).sum())
            bic[2] = rss_t * sc + 1 * math.log(neff)
        out['bic'][i] = bic
        m = int(np.argmin(bic))
        if m != 0 and bic[m] < bic[0] - DBIC:
            out['model'][i] = m
            if m == 1:
                out['b'][i], out['km1'][i] = out_b_s, out_km1
                out['a'][i], out['beta'][i] = out_a, out_beta
            else:
                out['s'][i] = rs[i]
    return out


def fm_at(fm, i):
    return int(fm['model'][i]), float(fm['b'][i]), float(fm['km1'][i]), float(fm['s'][i])


def fmb_at(fm, i):
    """h1b parameters: (model, a, beta). The forecasts are BELIEF trajectories
    (trained and run on estimated poses), so their heading change is the
    estimated r^, and g = a + beta r^ applies to it directly (beta = 1 - 1/k).
    Only scale is propagated; stuck -> const (a stuck belief cannot turn, so a
    road-following belief forecast is invalid; the physical runaway needs a
    closed-loop rollout), bias -> const."""
    m = int(fm['model'][i])
    return (1 if m == 1 else 0), float(fm['a'][i]), float(fm['beta'][i])


# ── propagation ─────────────────────────────────────────────────────────────

def heading_change(paths, ref, h0):
    """paths (K,T,2) real-metre future positions, ref the current position;
    heading change of the motion along the path, unwrapped, relative to the
    path's OWN first tangent (K,T; 0 at t_1). Not relative to the past course:
    a forecast built in the estimated frame (ST-GAT rotates by the estimated
    yaw) starts off the past course by the heading error itself. h0 seeds
    stopped steps. Tangent = chord over +/- 2 steps; chords shorter than 0.2 m
    (stopped) hold the last heading."""
    K = paths.shape[0]
    Q = np.concatenate([np.broadcast_to(ref, (K, 1, 2)), paths], 1)      # (K,T+1,2)
    j = np.arange(1, T + 1)
    d = Q[:, np.minimum(j + 2, T)] - Q[:, np.maximum(j - 2, 0)]
    h = np.arctan2(d[..., 1], d[..., 0])
    ok = np.linalg.norm(d, axis=-1) > 0.2
    out = np.zeros((K, T))
    prev = np.full(K, float(h0))
    for k in range(T):
        prev = np.where(ok[:, k], prev + LE.PG.wrap(h[:, k] - prev), prev)
        out[:, k] = prev
    return out - out[:, :1]


def psi_profile(model, b, km1, s, psi0, rate_noise, dh, t):
    """(K,T) heading error estimate - truth over the horizon."""
    if model == 1:
        return psi0[:, None] + (b + rate_noise)[:, None] * t + km1 * dh
    if model == 2:
        return psi0[:, None] + (s + rate_noise)[:, None] * t - dh
    return None


def evidence_bundle_h1(base, ref, yaw, h_past, ev, i, se_rate, rng, fm, belief=False):
    """layer2_envelope.evidence_bundle with the heading error of each
    counterfactual integrated along its own yaw profile (same draws, same
    hybrid projection). Bias model -> exactly evidence_bundle.
    belief=True (h1b): fm = (model, a, beta) from fmb_at; scale only,
    psi = psi0 + (a + n) t + beta dh_k."""
    if belief:
        model, a_, beta_ = fm
        b, km1, s = a_, beta_, 0.0
    else:
        model, b, km1, s = fm
    if model == 0 or ev['tau'][i] <= 0:
        return LE.evidence_bundle(base, ref, yaw, ev, i, se_rate, rng)
    K, T_ = base.shape[:2]
    psi0 = ev['Psi'][i] + rng.normal(0, max(ev['sPsi'][i], 1e-6), K)
    rate = ev['rate_yaw'][i] + rng.normal(0, se_rate[0], K)
    lat = ev['Y'][i] + rng.normal(0, max(ev['sY'][i], 1e-6), K)
    alo = ev['X'][i] + rng.normal(0, max(ev['sX'][i], 1e-6), K)
    srate = ev['rate_spd'][i] + rng.normal(0, se_rate[1], K)
    t = (np.arange(1, T_ + 1) * DT)[None, :]
    dh = heading_change(base, ref, h_past)
    dpsi = -psi_profile(model, b, km1, s, psi0, rate - ev['rate_yaw'][i], dh, t)
    u = np.array([math.cos(yaw), math.sin(yaw)])
    n = np.array([-math.sin(yaw), math.cos(yaw)])
    shift = -lat[:, None] * n[None, :] - alo[:, None] * u[None, :]
    hybrid = LE.PROJECTION == 'hybrid' and 'locked' in ev
    rel = base - ref
    c, s_ = np.cos(dpsi), np.sin(dpsi)
    if not hybrid:
        drift = -(srate[:, None] * t)[..., None] * u[None, None, :]
        rot = np.stack([c * rel[..., 0] - s_ * rel[..., 1], s_ * rel[..., 0] + c * rel[..., 1]], -1)
        return ref + shift[:, None, :] + drift + rot, shift, -psi0
    lost = np.abs(dpsi) >= LE.PSI_LOCK if ev['locked'][i] else np.ones((K, T_), bool)
    lost = np.maximum.accumulate(lost, axis=1)
    inc = np.diff(np.concatenate([np.zeros((K, 1, 2)), rel], 1), axis=1)
    rinc = np.stack([c * inc[..., 0] - s_ * inc[..., 1], s_ * inc[..., 0] + c * inc[..., 1]], -1)
    step = np.where(lost[..., None], rinc - (srate[:, None] * DT)[..., None] * u[None, None, :], inc)
    return ref + shift[:, None, :] + np.cumsum(step, 1), shift, -psi0


def energy_score(X, y):
    """X (K,T,2) samples, y (T,2) truth; trajectories flattened."""
    Xf = X.reshape(len(X), -1)
    yf = y.reshape(-1)
    t1 = np.linalg.norm(Xf - yf[None], axis=1).mean()
    sq = (Xf ** 2).sum(1)
    D2 = np.maximum(sq[:, None] + sq[None, :] - 2 * Xf @ Xf.T, 0)
    return float(t1 - 0.5 * np.sqrt(D2).mean())


def evaluate(seq, mus, keys, pool, fpool, ev, i, fm, drivable, map_data, rng, args, exclude_trial=None, truth=None, fmb=None):
    """FA.evaluate_all for nominal / const / h1 (rng consumed exactly as there)."""
    ref = L2._ref(seq)
    yaw = seq['past'][-1]['yaw']
    h_past, _ = L2._past_heading_and_velocity(seq, map_data)
    objs = L2.window_objects(seq, map_data, T)
    ok = pool['trial'] != exclude_trial if exclude_trial is not None else np.ones(len(pool['trial']), bool)
    base_idx = np.where(ok)[0]
    nn = {}
    for key, kv in keys.items():
        P = pool['h'] if key == 'h' else fpool['kin']
        d = np.linalg.norm(P[base_idx] - kv[None, :], axis=1)
        nn[key] = base_idx[np.argpartition(d, args.k_neighbors)[:args.k_neighbors]]
    slots = rng.integers(0, args.k_neighbors, args.k_draws)
    seed = int(rng.integers(1 << 31))
    active = ev['tau'][i] > 0
    out = {}
    for c in CONFIGS:
        f, key = c.split('/')
        j = nn[key][slots]
        base = LE.nominal_bundle(seq, mus[f], fpool['fp'][f]['err_local'][j])
        bundles = {'nominal': (base, objs)}
        if active:
            tr, sh, dp = LE.evidence_bundle(base, ref, yaw, ev, i, pool['se_rate'], np.random.default_rng(seed))
            mo = L2._move_objects(objs, ref, sh, dp)
            bundles['const'] = (tr, mo)
            if fm[0] != 0:
                tr2, _sh, _dp = evidence_bundle_h1(base, ref, yaw, h_past, ev, i, pool['se_rate'],
                                                   np.random.default_rng(seed), fm)
                bundles['h1'] = (tr2, mo)
            if fmb is not None and fmb[0] == 1:
                tr3, _sh, _dp = evidence_bundle_h1(base, ref, yaw, h_past, ev, i, pool['se_rate'],
                                                   np.random.default_rng(seed), fmb, belief=True)
                bundles['h1b'] = (tr3, mo)
        for v in VARS:
            src = v if v in bundles else ('const' if v in ('h1', 'h1b') and 'const' in bundles else 'nominal')
            if src != v:
                for suf in ('', '|road', '|obj', '|es'):
                    if f'{c}|{src}{suf}' in out:
                        out[f'{c}|{v}{suf}'] = out[f'{c}|{src}{suf}']
                continue
            traj, ob = bundles[v]
            road_v, obj_v, _ = L2.score(traj, ref, h_past, ob, drivable)
            out[f'{c}|{v}'] = float((road_v | obj_v).mean())
            out[f'{c}|{v}|road'] = float(road_v.mean())
            out[f'{c}|{v}|obj'] = float(obj_v.mean())
            if truth is not None:
                out[f'{c}|{v}|es'] = energy_score(traj, truth)
    return out


# ── turn stratum ────────────────────────────────────────────────────────────

def turn_stratum(w_now, w_future_absmax):
    """0 straight, 1 turn begins inside the horizon, 2 already turning."""
    return np.where(np.abs(w_now) >= TURN_NOW, 2, np.where(w_future_absmax > TURN_AHEAD, 1, 0))


STRATA = ['straight', 'turn_onset', 'in_turn']


# ── stages ──────────────────────────────────────────────────────────────────

def link_caches(args):
    """Reuse the forecast ablation's caches read-only (symlinks)."""
    for name in [os.path.basename(p) for p in glob.glob(os.path.join(FA.OUT_DIR, 'cal_pool_*.npz'))] + ['step_gaps', 'plan_cache']:
        src, dst = os.path.join(FA.OUT_DIR, name), os.path.join(args.output_dir, name)
        if os.path.exists(src) and not os.path.lexists(dst):
            os.symlink(os.path.realpath(src), dst)


def nominal_fault_models(pool, args):
    """De-biased (LOO) per-step gaps and r^ of every calibration window; the
    nominal sigma of the smoothed gap; fault-model fits per window."""
    trial = pool['trial']
    G, RH, _ZA, _NV, TRUE = LE.step_inputs(trial, args)
    v = pool['v']
    moving = v > 1.0
    Gd = np.zeros_like(G)
    for tid in np.unique(trial):
        m = trial == tid
        Gd[m] = G[m] - G[moving & ~m].mean(0)
    sm = np.concatenate([causal_mean(Gd[trial == tid, 0]) for tid in np.unique(trial)])
    order = np.concatenate([np.where(trial == tid)[0] for tid in np.unique(trial)])
    smg = np.zeros(len(trial))
    smg[order] = sm
    sigma = float(np.std(smg[moving]))
    fm = {k: None for k in ('model', 'b', 'km1', 's', 'bic', 'n', 'beta', 'a')}
    for tid in np.unique(trial):
        m = np.where(trial == tid)[0]
        f = fit_fault_models(pool['t_all'][m], Gd[m, 0], RH[m], v[m], sigma)
        for k in fm:
            if fm[k] is None:
                fm[k] = np.zeros((len(trial),) + f[k].shape[1:], f[k].dtype)
            fm[k][m] = f[k]
    return fm, sigma, Gd, RH, TRUE


def stage_nominal(args, ctx):
    _model, _dev, map_data, drivable, pool, fpool = ctx
    fm, sigma, _Gd, _RH, _TRUE = nominal_fault_models(pool, args)
    with open(os.path.join(args.output_dir, 'nominal_sigma.json'), 'w') as f:
        json.dump({'sigma_gap_smoothed_rad_s': sigma}, f)
    print(f"  nominal sigma of the 0.5 s gap mean: {math.degrees(sigma):.3f} deg/s; model share (all windows) "
          + ', '.join(f"{n} {np.mean(fm['model'] == k):.2%}" for k, n in enumerate(MODEL_NAMES))
          + f"; on envelope-active windows " + ', '.join(
              f"{n} {np.mean(fm['model'][pool['ev']['tau'] > 0] == k):.2%}" for k, n in enumerate(MODEL_NAMES)), flush=True)
    rng = np.random.default_rng(args.seed)
    idx = np.arange(0, len(pool['trial']), args.nominal_stride)
    mine = set(idx[args.shard::args.nshards].tolist())
    res, done = {}, []
    t0 = time.time()
    for i in idx:
        if i not in mine:
            FA.skip_draws(rng, args)
            continue
        seq = pool['seqs'][i]
        mus = FA.window_mus(seq, pool['pos_mean'][i], fpool['fp']['plan']['mu'][i])
        truth = L2._ref(seq) + fpool['fut'][i] * R_POS
        out = evaluate(seq, mus, FA.window_keys(seq, pool['h'][i], fpool), pool, fpool, pool['ev'], i, fm_at(fm, i),
                       drivable, map_data, rng, args, exclude_trial=pool['trial'][i], truth=truth, fmb=fmb_at(fm, i))
        for k, x in out.items():
            res.setdefault(k, []).append(x)
        done.append(i)
        if len(done) % 500 == 0:
            print(f"  nominal shard {args.shard}: {len(done)}/{len(mine)} ({(time.time() - t0) / len(done):.3f} s/window)", flush=True)
    done = np.array(done)
    # nominal turn stratum (estimate = truth on nominal): yaw from the window's own future
    wn, wf = [], []
    for i in done:
        s = pool['seqs'][i]
        y = np.unwrap(np.r_[[p['yaw'] for p in s['past'][-6:]], [p['yaw'] for p in s['future']]])
        w = np.diff(y) / DT
        wn.append(np.mean(w[:5])); wf.append(np.abs(np.convolve(w[5:], np.ones(5) / 5, 'valid')).max())
    np.savez(os.path.join(args.output_dir, f'nominal_{args.shard}.npz'), idx=done, trial=pool['trial'][done],
             tau=pool['ev']['tau'][done], model=fm['model'][done], b=fm['b'][done], km1=fm['km1'][done],
             stratum=turn_stratum(np.array(wn), np.array(wf)),
             **{k: np.array(v) for k, v in res.items()})
    print(f"nominal shard {args.shard} done: {len(done)} windows in {time.time() - t0:.0f} s")


def truth_heading(B, ta):
    """est - truth heading (rad) at absolute times ta (bag receive clock)."""
    est, gt = B[PG.EST_TOPIC], B[PG.GT_TOPIC]
    return PG.wrap(np.interp(ta, est[:, 0], np.unwrap(est[:, 3])) - np.interp(ta, gt[:, 0], np.unwrap(gt[:, 3])))


def stage_faults(args, ctx):
    model, device, map_data, drivable, pool, fpool = ctx
    with open(os.path.join(args.output_dir, 'nominal_sigma.json')) as f:
        sigma = json.load(f)['sigma_gap_smoothed_rad_s']
    from st_gat.pipeline.State_Estimator.MapProcessor import MapProcessor
    from st_gat.pipeline.sequence_builder import SequenceBuilder
    builder = SequenceBuilder(MapProcessor(cfg.MAP_FILE).map_data, route=[])
    os.makedirs(os.path.join(args.output_dir, 'faults'), exist_ok=True)
    tj = np.arange(1, T + 1) * DT
    for run_dir in L2._fault_trials(fault_campaigns()):
        rel = os.path.relpath(run_dir, L2.DATA_DIR)
        if args.trials and not any(rel.startswith(x) for x in args.trials):
            continue
        outp = os.path.join(args.output_dir, 'faults', rel.replace('/', '__') + '.pkl')
        if os.path.exists(outp) and not args.overwrite:
            print(f"[{rel}] exists, skipping")
            continue
        print(f"\n[{rel}]", flush=True)
        t0 = time.time()
        tr = LE.process_trial(run_dir, model, device, pool, builder, args)
        if tr is None:
            with open(outp, 'wb') as f:
                pickle.dump({'trial': rel, 'skipped': True}, f)
            continue
        g = LE.ground_truth(tr, drivable)
        bag = os.path.join(run_dir, 'rosbag')
        B = PG.read_bag(bag)
        ta_all = tr['t'] + tr['t0']
        rh = PG.step_yaw_rate(B, ta_all)
        fm = fit_fault_models(tr['t'], tr['gap'][:, 0], rh, tr['v'], sigma)
        ev = tr['ev']
        rng = np.random.default_rng(args.seed)
        idx = np.arange(0, len(tr['seqs']), args.fault_stride)
        mu_plan, pinfo = FA.plan_series(bag, tr['t'][idx] + tr['t0'], [tr['seqs'][i] for i in idx])
        GT = B[PG.GT_TOPIC]
        wz = GT[:, 6]
        res = {}
        tc = {'true': [], 'const': [], **{f'h1_{f}': [] for f in FORECASTERS + ['oracle']},
              **{f'h1a_{f}': [] for f in FORECASTERS + ['oracle']},
              **{f'h1b_{f}': [] for f in FORECASTERS + ['oracle']}}
        wn, wf = [], []
        for r, i in enumerate(idx):
            seq = tr['seqs'][i]
            ta = ta_all[i]
            mus = FA.window_mus(seq, tr['inf']['pos_mean'][i], mu_plan[r])
            truth = np.stack([np.interp(ta + tj, GT[:, 0], GT[:, c]) for c in (1, 2)], -1)
            out = evaluate(seq, mus, FA.window_keys(seq, tr['inf']['h'][i], fpool), pool, fpool, ev, i, fm_at(fm, i),
                           drivable, map_data, rng, args, truth=truth, fmb=fmb_at(fm, i))
            for k, x in out.items():
                res.setdefault(k, []).append(x)
            # truth-of-error check: mean heading-error profiles, no noise
            mdl, b, km1, s = fm_at(fm, i)
            h_past, _ = L2._past_heading_and_velocity(seq, map_data)
            ref = L2._ref(seq)
            tc['true'].append(truth_heading(B, ta + tj))
            tc['const'].append(ev['Psi'][i] + ev['rate_yaw'][i] * tj)
            gyaw = np.unwrap(np.interp(np.r_[ta, ta + tj], GT[:, 0], np.unwrap(GT[:, 3])))
            dh_true = gyaw[1:] - gyaw[1]
            for f in FORECASTERS + ['oracle']:
                dh = dh_true if f == 'oracle' else heading_change((ref + mus[f] * R_POS)[None], ref, h_past)[0]
                p = psi_profile(mdl, b, km1, s, np.array([ev['Psi'][i]]), np.zeros(1), dh[None], tj[None])
                tc[f'h1_{f}'].append(tc['const'][-1] if p is None else p[0])
                # anchored: the current measured rate + the model applied to the CHANGE of the yaw rate
                w0 = (dh[4] - dh[0]) / (4 * DT)
                cf = km1 if mdl == 1 else (-1.0 if mdl == 2 else 0.0)
                tc[f'h1a_{f}'].append(tc['const'][-1] + cf * (dh - w0 * (tj - tj[0])))
                # h1b: belief forecasts carry r^ -> beta * dh; the true-yaw column is PHYSICAL w -> (k-1) * dh
                if mdl == 1:
                    sl = km1 if f == 'oracle' else fm['beta'][i]
                    ic = b if f == 'oracle' else fm['a'][i]
                    tc[f'h1b_{f}'].append(ev['Psi'][i] + ic * tj + sl * dh)
                elif mdl == 2 and f == 'oracle':
                    tc[f'h1b_{f}'].append(tc['h1_oracle'][-1])      # physical stuck form on the true yaw
                else:
                    tc[f'h1b_{f}'].append(tc['const'][-1])
            w = np.interp(ta + np.arange(-5, T + 1) * DT, GT[:, 0], wz)
            wn.append(w[:6].mean()); wf.append(np.abs(np.convolve(w[6:], np.ones(5) / 5, 'valid')).max())
        t = tr['t'][idx]
        lab = np.array([float(((g['gt_t'] > x) & (g['gt_t'] <= x + T * DT) & (g['rm'] < 0)).any()) for x in t])
        inf_ = np.array([any(w['start'] <= x <= w['end'] for w in tr['fault_windows']) for x in t])
        rec = {'trial': rel, 't': t, 't0': tr['t0'], 'D': ev['D'][idx], 'tau': ev['tau'][idx], 'Psi': ev['Psi'][idx],
               'rate_yaw': ev['rate_yaw'][idx], 'fault_windows': tr['fault_windows'], 'in_fault': inf_,
               'departure': g['departure'], 'label_road': lab, 'plan_info': pinfo,
               'true_psi': g['true_psi'][idx], 'true_lat': g['true_lat'][idx],
               'fm': {k: v[idx] for k, v in fm.items()}, 'stratum': turn_stratum(np.array(wn), np.array(wf)),
               'w_now': np.array(wn), 'w_future_max': np.array(wf),
               'P': {k: np.array(v) for k, v in res.items()}, 'tc': {k: np.array(v) for k, v in tc.items()}}
        with open(outp, 'wb') as f:
            pickle.dump(rec, f)
        act = rec['tau'] > 0
        print(f"  {len(idx)} windows in {time.time() - t0:.0f} s; departure {g['departure']}; active {act.mean():.1%}; "
              f"models on active: " + ', '.join(f"{n} {np.mean(rec['fm']['model'][act] == k):.0%}"
                                               for k, n in enumerate(MODEL_NAMES)) if act.any() else '', flush=True)


# ── stuck: closed-loop rollout check (diagnostic only, not in the pipeline) ──

WHEELBASE = 2.79
KAPPA_MAX = math.tan(0.6) / WHEELBASE


def lookahead(v):
    return float(np.clip(1.5 * v, 4.0, 15.0))


def rollout_stuck(plan_xy, x0, yaw_true0, pos_est0, yaw_est0, s, v_prof, locked, dt=0.01, H=T * DT):
    """Pure-pursuit tracking of the plan (fixed at the window) with a
    frozen-yaw estimator: est heading = yaw_est0 + s t (the stuck gyro), est
    position = the true position (locked: NDT holds position) or dead-reckoned
    along the est heading (lost). Kinematic bicycle at the recorded speed.
    Returns est - true heading at t = 0.1 .. 3.0 s and the true heading change."""
    p, h, pe, he = np.array(x0, float), yaw_true0, np.array(pos_est0, float), yaw_est0
    seg = np.r_[0.0, np.cumsum(np.hypot(*np.diff(plan_xy, axis=0).T))]
    out_psi, out_dh = [], []
    n = int(round(H / dt))
    k_out = int(round(DT / dt))
    for k in range(1, n + 1):
        tk = k * dt
        v = float(np.interp(tk, np.arange(len(v_prof)) * DT, v_prof))
        L = lookahead(v)
        q = pe if not locked else p
        j = int(np.argmin(np.hypot(*(plan_xy - q).T)))
        tgt_s = seg[j] + L
        tx, ty = np.interp(tgt_s, seg, plan_xy[:, 0]), np.interp(tgt_s, seg, plan_xy[:, 1])
        alpha = math.atan2(ty - q[1], tx - q[0]) - he
        kappa = float(np.clip(2 * math.sin(alpha) / L, -KAPPA_MAX, KAPPA_MAX))
        h += v * kappa * dt
        p = p + v * dt * np.array([math.cos(h), math.sin(h)])
        he += s * dt
        if not locked:
            pe = pe + v * dt * np.array([math.cos(he), math.sin(he)])
        if k % k_out == 0:
            out_psi.append(he - h)
            out_dh.append(h - yaw_true0)
    return np.array(out_psi), np.array(out_dh)


def stage_stuck_rollout(args):
    tj = np.arange(1, T + 1) * DT
    res = {'note': 'diagnostic only (development data): does a simple closed loop with a frozen-yaw estimator '
                   'reproduce the true heading-error runaway under a stuck gyro? Not used in the pipeline.',
           'lookahead': 'clip(1.5 v, 4, 15) m', 'kappa_max': KAPPA_MAX, 'trials': {}}
    allp = {k: [] for k in ('true', 'const', 'h1_oracle', 'roll_locked', 'roll_lost')}
    for p in sorted(glob.glob(os.path.join(args.output_dir, 'faults', 'imu_stuck__*.pkl'))):
        with open(p, 'rb') as f:
            r = pickle.load(f)
        if r.get('skipped'):
            continue
        run = os.path.join(L2.DATA_DIR, r['trial'])
        B = PG.read_bag(os.path.join(run, 'rosbag'))
        pts_t, pts = FA.read_plans(os.path.join(run, 'rosbag'))
        est, GT = B[PG.EST_TOPIC], B[PG.GT_TOPIC]
        pre = (r['t'] <= r['departure']) if r['departure'] is not None else np.ones(len(r['t']), bool)
        m = np.where((r['tau'] > 0) & r['in_fault'] & pre)[0]
        rec = {k: [] for k in allp}
        for i in m:
            ta = r['t'][i] + r['t0']
            jp = int(np.searchsorted(pts_t, ta, side='right')) - 1
            if jp < 0 or len(pts[jp]) < 2:
                continue
            g = lambda c, tt: np.interp(tt, GT[:, 0], GT[:, c])
            e = lambda c, tt: np.interp(tt, est[:, 0], est[:, c])
            gy = np.unwrap(GT[:, 3]); ey = np.unwrap(est[:, 3])
            yt0, ye0 = float(np.interp(ta, GT[:, 0], gy)), float(np.interp(ta, est[:, 0], ey))
            s = (ye0 - float(np.interp(ta - 0.5, est[:, 0], ey))) / 0.5
            v_prof = np.hypot(g(4, ta + np.r_[0, tj]), g(5, ta + np.r_[0, tj]))
            for key, lk in (('roll_locked', True), ('roll_lost', False)):
                ps, _dh = rollout_stuck(pts[jp][:, :2], (g(1, ta), g(2, ta)), yt0, (e(1, ta), e(2, ta)), ye0, s, v_prof, lk)
                rec[key].append(ps)
            rec['true'].append(r['tc']['true'][i]); rec['const'].append(r['tc']['const'][i])
            rec['h1_oracle'].append(r['tc']['h1_oracle'][i])
        if not rec['true']:
            continue
        tru = np.array(rec['true'])
        d = {'n': len(tru), 'true_end_abs_median_deg': float(np.degrees(np.median(np.abs(tru[:, -1]))))}
        for k in ('const', 'h1_oracle', 'roll_locked', 'roll_lost'):
            x = np.array(rec[k]); er = PG.wrap(x - tru)
            d[k] = {'rmse_deg': float(np.degrees(np.sqrt(np.mean(er ** 2)))),
                    'end_abs_median_deg': float(np.degrees(np.median(np.abs(er[:, -1])))),
                    'pred_end_median_deg': float(np.degrees(np.median(x[:, -1])))}
            allp[k].append(x)
        d['true_end_median_deg'] = float(np.degrees(np.median(tru[:, -1])))
        allp['true'].append(tru)
        res['trials'][r['trial']] = d
        print(r['trial'], json.dumps(d), flush=True)
    tru = np.concatenate(allp['true'])
    res['ALL'] = {'n': int(len(tru)), 'true_end_abs_median_deg': float(np.degrees(np.median(np.abs(tru[:, -1]))))}
    for k in ('const', 'h1_oracle', 'roll_locked', 'roll_lost'):
        x = np.concatenate(allp[k]); er = PG.wrap(x - tru)
        res['ALL'][k] = {'rmse_deg': float(np.degrees(np.sqrt(np.mean(er ** 2)))),
                         'end_abs_median_deg': float(np.degrees(np.median(np.abs(er[:, -1]))))}
    with open(os.path.join(args.output_dir, 'stuck_rollout.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res['ALL'], indent=1))


def stuck_md(ro):
    L = ["\n## Stuck: requires a closed-loop (controller + faulted estimator) rollout\n",
         "A stuck belief cannot turn (r^ = s), so a road-following belief forecast is invalid under stuck, and h1b "
         "does not propagate stuck with any forecaster. Diagnostic only: pure pursuit on the plan at the window "
         f"(lookahead {ro['lookahead']}), frozen-yaw estimator (est heading = est yaw + s t, s = the estimate's "
         "0.5 s yaw rate), kinematic bicycle at the recorded AWSIM speed; position locked to truth (NDT) or lost "
         "(dead-reckoned on the frozen heading). Active pre-departure in-fault windows of imu_stuck. "
         "RMSE over 3 s / median |error| at +3 s, degrees; pred / true = median signed est - true at +3 s.\n",
         "| trial | n | true +3 s median | const | h1_oracle (true yaw) | rollout locked | rollout lost | pred +3 s: locked / lost / true |",
         "|---|---|---|---|---|---|---|---|"]
    for tr_, d in list(ro['trials'].items()) + [('ALL', ro['ALL'])]:
        c = lambda k: f"{d[k]['rmse_deg']:.1f} / {d[k]['end_abs_median_deg']:.1f}"
        pe = (f"{d['roll_locked']['pred_end_median_deg']:.1f} / {d['roll_lost']['pred_end_median_deg']:.1f} / "
              f"{d['true_end_median_deg']:.1f}") if 'true_end_median_deg' in d else '-'
        L.append(f"| {tr_[:40]} | {d['n']} | {d['true_end_abs_median_deg']:.1f} | {c('const')} | {c('h1_oracle')} | "
                 f"{c('roll_locked')} | {c('roll_lost')} | {pe} |")
    return '\n'.join(L) + '\n'


# ── report ──────────────────────────────────────────────────────────────────

def _med(x):
    return float(np.median(x)) if len(x) else None


def _brier(p, y):
    return float(np.mean((p - y) ** 2)) if len(y) else None


def reliability(p, y, edges=(0, .05, .2, .4, .6, .8, .95, 1.0001)):
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        m = (p >= a) & (p < b)
        if m.any():
            out.append({'bin': [a, min(b, 1.0)], 'n': int(m.sum()), 'mean_p': float(p[m].mean()), 'freq': float(y[m].mean())})
    return out


def score_alarm(t, a, fault_windows, dep, gap):
    fs = min((w['start'] for w in fault_windows), default=None)
    inf_ = np.array([any(w['start'] <= x <= w['end'] for w in fault_windows) for x in t])
    eps = L2._alarm_episodes(t, a, gap)
    d = {'in_fault': float(a[inf_].mean()) if inf_.any() else None, 'lead': None, 'inf': inf_}
    if dep is not None and fs is not None:
        live = [(a0, a1) for (a0, a1) in eps if a0 <= dep and a1 >= dep - gap]
        d['lead'] = float(dep - live[0][0]) if live else None
    return d


def op_metrics(a, thr, nom, faults, gap):
    dep, nodep, man = {}, {}, []
    rec = {k: [] for k in range(3)}
    for r in faults:
        al = r['P'][a] > thr
        s = score_alarm(r['t'], al, r['fault_windows'], r['departure'], gap)
        if r['departure'] is not None:
            dep[r['trial']] = s['lead']
        else:
            nodep[r['trial']] = s['in_fault'] or 0.0
        mf = r['manifested'] & s['inf']
        if mf.any():
            man.append({'hit': bool((al & mf).any()), 'recall': float(al[mf].mean())})
        cons = r['label_road'] > 0.5
        if r['departure'] is not None:
            cons &= r['t'] <= r['departure']
        for k in range(3):
            m = cons & (r['stratum'] == k)
            if m.any():
                rec[k].append(al[m])
    leads = [x for x in dep.values() if x is not None]
    camp = {}
    for tr_, x in dep.items():
        camp.setdefault(tr_.split('/')[0], []).append(x)
    return {'threshold': float(thr), 'nominal_far': float((nom[a] > thr).mean()),
            'caught': len(leads), 'n_dep': len(dep),
            'lead_min': min(leads) if leads else None, 'lead_median': float(np.median(leads)) if leads else None,
            'lead_max': max(leads) if leads else None, 'leads': dep,
            'missed': [k for k, x in dep.items() if x is None],
            'nodep_in_alarm_max': max(nodep.values()) if nodep else None,
            'nodep_in_alarm_mean': float(np.mean(list(nodep.values()))) if nodep else None, 'nodep_in_alarm': nodep,
            'manifested_trials': len(man), 'manifested_hit': sum(m['hit'] for m in man),
            'manifested_recall_win': float(np.mean([m['recall'] for m in man])) if man else None,
            'consequential_recall_by_stratum': {STRATA[k]: (float(np.concatenate(v).mean()) if v else None,
                                                            int(sum(len(x) for x in v))) for k, v in rec.items()},
            'per_campaign_leads': camp}


def matched_threshold(a, faults, target):
    """Lowest threshold whose max in-fault alarm share over the no-departure
    trials is <= target (alarm = P > thr)."""
    nd = [r for r in faults if r['departure'] is None]
    vals = np.unique(np.r_[0.0, np.concatenate([r['P'][a][r['in_fault']] for r in nd])])
    def share(th):
        return max(float((r['P'][a][r['in_fault']] > th).mean()) if r['in_fault'].any() else 0.0 for r in nd)
    lo, hi = 0, len(vals) - 1
    if share(vals[0]) <= target:
        return float(vals[0])
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if share(vals[mid]) <= target:
            hi = mid
        else:
            lo = mid
    return float(vals[hi])


def stage_report(args):
    shards = sorted(glob.glob(os.path.join(args.output_dir, 'nominal_[0-9]*.npz')))
    Z = [np.load(s) for s in shards]
    nom = {k: np.concatenate([z[k] for z in Z]) for k in Z[0].files}
    o = np.argsort(nom['idx'])
    nom = {k: v[o] for k, v in nom.items()}
    A = np.load(os.path.join(FA.OUT_DIR, 'nominal_0.npz'))
    assert np.array_equal(A['idx'], nom['idx']), 'nominal windows differ from the ablation'
    nom['label_road'] = A['label_road']
    faults = []
    for p in sorted(glob.glob(os.path.join(args.output_dir, 'faults', '*.pkl'))):
        with open(p, 'rb') as f:
            r = pickle.load(f)
        if r.get('skipped'):
            continue
        r['manifested'] = (np.abs(r['true_psi']) > MANIFEST_PSI) | (np.abs(r['true_lat']) > MANIFEST_LAT)
        r['camp'] = r['trial'].split('/')[0]
        faults.append(r)
    checks = {}
    # ── reproduction: const (and nominal) vs the ablation caches, P per window
    dev_n, dev_f = {}, {}
    for c in CONFIGS:
        dev_n[c] = max(float(np.abs(nom[f'{c}|const'] - A[f'{c}|evidence']).max()),
                       float(np.abs(nom[f'{c}|nominal'] - A[f'{c}|nominal']).max()))
        df = 0.0
        for r in faults:
            with open(os.path.join(FA.OUT_DIR, 'faults', r['trial'].replace('/', '__') + '.pkl'), 'rb') as f:
                q = pickle.load(f)
            assert np.allclose(q['t'], r['t'])
            df = max(df, float(np.abs(r['P'][f'{c}|const'] - q['P'][f'{c}|evidence']).max()),
                     float(np.abs(r['P'][f'{c}|const|road'] - q['P'][f'{c}|evidence|road']).max()))
        dev_f[c] = df
    checks['const_vs_ablation_max_abs_dP'] = {c: {'nominal': dev_n[c], 'faults': dev_f[c]} for c in CONFIGS}
    # ── summary-level reproduction (ablation_summary.json, evidence rows)
    with open(os.path.join(FA.OUT_DIR, 'ablation_summary.json')) as f:
        AS = json.load(f)['table']
    rows = {}
    for c in CONFIGS:
        for v in VARS:
            a = f'{c}|{v}'
            thr1 = max(float(np.quantile(nom[a], 1 - args.far)), 0.0)
            r1 = op_metrics(a, thr1, nom, faults, args.alarm_gap_s)
            thrm = matched_threshold(a, faults, MATCH_HARMLESS)
            rm = op_metrics(a, thrm, nom, faults, args.alarm_gap_s)
            # Brier / reliability of P_road: fault windows up to the departure (+ nominal for 'all')
            keep = [(r['t'] <= r['departure']) if r['departure'] is not None else np.ones(len(r['t']), bool) for r in faults]
            pf = np.concatenate([r['P'][a + '|road'][k] for r, k in zip(faults, keep)])
            yf = np.concatenate([r['label_road'][k] for r, k in zip(faults, keep)])
            sf = np.concatenate([r['stratum'][k] for r, k in zip(faults, keep)])
            cf = np.concatenate([np.array([r['camp']] * k.sum()) for r, k in zip(faults, keep)])
            esf = np.concatenate([r['P'][a + '|es'] for r in faults])
            esa = np.concatenate([r['P'][a + '|es'][r['tau'] > 0] for r in faults])
            row = {'far1': r1, 'matched': rm,
                   'brier_all': _brier(np.r_[nom[a + '|road'], pf], np.r_[nom['label_road'], yf]),
                   'brier_faults': _brier(pf, yf), 'reliability_faults': reliability(pf, yf),
                   'brier_faults_by_campaign': {cp: _brier(pf[cf == cp], yf[cf == cp]) for cp in sorted(set(cf))},
                   'brier_faults_by_stratum': {STRATA[k]: (_brier(pf[sf == k], yf[sf == k]), int((sf == k).sum()),
                                                           int(yf[sf == k].sum())) for k in range(3)},
                   'es_faults_median': float(np.median(esf)), 'es_faults_active_median': float(np.median(esa)) if len(esa) else None,
                   'es_faults_active_by_campaign': {cp: _med(np.concatenate(
                       [r['P'][a + '|es'][r['tau'] > 0] for r in faults if r['camp'] == cp]))
                       for cp in sorted({r['camp'] for r in faults})},
                   'es_nominal_median': float(np.median(nom[a + '|es'])),
                   'nominal_p99': float(np.quantile(nom[a], .99))}
            rows[a] = row
    rep = {}
    for c in CONFIGS:
        x, y = AS[f'{c}|evidence'], rows[f'{c}|const']['far1']
        ok = (abs(x['threshold'] - y['threshold']) < 1e-12 and x['caught'] == y['caught'] and
              (x['lead_median'] == y['lead_median'] or abs((x['lead_median'] or 0) - (y['lead_median'] or 0)) < 1e-12) and
              abs(x['nodep_in_alarm_max'] - y['nodep_in_alarm_max']) < 1e-12 and
              abs(x['nodep_in_alarm_mean'] - y['nodep_in_alarm_mean']) < 1e-12 and
              abs(x['brier_all'] - rows[f'{c}|const']['brier_all']) < 1e-12 and
              all((x['leads'][k] is None and y['leads'][k] is None) or
                  (x['leads'][k] is not None and y['leads'][k] is not None and abs(x['leads'][k] - y['leads'][k]) < 1e-9)
                  for k in x['leads']))
        rep[c] = bool(ok)
    checks['ablation_summary_reproduced_const'] = rep
    # ── model-selection mix
    mix = {}
    for cp in sorted({r['camp'] for r in faults}):
        mm = np.concatenate([r['fm']['model'][(r['tau'] > 0) & r['in_fault']] for r in faults if r['camp'] == cp])
        km = np.concatenate([r['fm']['km1'][(r['tau'] > 0) & r['in_fault'] & (r['fm']['model'] == 1)] for r in faults if r['camp'] == cp])
        mix[cp] = {'n_active_in_fault': int(len(mm)), **{n: float(np.mean(mm == k)) if len(mm) else None for k, n in enumerate(MODEL_NAMES)},
                   'km1_median_when_scale': float(np.median(km)) if len(km) else None}
    nm = nom['model'][nom['tau'] > 0]
    mix['nominal_active'] = {'n': int(len(nm)), **{n: float(np.mean(nm == k)) if len(nm) else None for k, n in enumerate(MODEL_NAMES)}}
    mix['nominal_all'] = {'n': int(len(nom['model'])), **{n: float(np.mean(nom['model'] == k)) for k, n in enumerate(MODEL_NAMES)}}
    # ── truth-of-error check
    tcr = truth_check(faults)
    strata_counts = {cp: {STRATA[k]: int(sum(((r['stratum'] == k) & r['in_fault']).sum() for r in faults if r['camp'] == cp))
                          for k in range(3)} for cp in sorted({r['camp'] for r in faults})}
    situations = sorted({(r['camp'], r['trial'].split('/')[1]) for r in faults if r['departure'] is not None})
    out = {'DEVELOPMENT_DATA': 'the 24 IMU trials of 2026-11-22: development only, not evidence for H1 '
                               '(docs/preregistration_forecaster.md)',
           'n_nominal_windows': int(len(nom['idx'])), 'n_fault_trials': len(faults), 'far': args.far,
           'constants': {'FIT_S': FIT_S, 'SMOOTH': SMOOTH, 'OMEGA_ID': OMEGA_ID, 'DBIC': DBIC, 'MIN_N': MIN_N,
                         'TURN_NOW': TURN_NOW, 'TURN_AHEAD': TURN_AHEAD, 'MATCH_HARMLESS': MATCH_HARMLESS},
           'checks': checks, 'model_mix': mix, 'fault_window_strata': strata_counts,
           'departure_situations_goal_x_campaign': [list(s) for s in situations],
           'rows': rows, 'truth_check': tcr}
    ro = os.path.join(args.output_dir, 'stuck_rollout.json')
    if os.path.exists(ro):
        with open(ro) as f:
            out['stuck_rollout'] = json.load(f)
    with open(os.path.join(args.output_dir, args.summary_name + '.json'), 'w') as f:
        json.dump(out, f, indent=1, default=float)
    write_md(args, out)


def truth_check(faults):
    """Heading-error prediction over the next 3 s vs AWSIM truth, on in-fault
    windows. Subsets: envelope active (where the propagation is used), and
    all in-fault moving windows."""
    out = {}
    names = ['const'] + [f'h1{x}_{f}' for x in ('', 'a', 'b') for f in FORECASTERS + ['oracle']]
    names = [n for n in names if all(n in r['tc'] for r in faults)]
    camps = sorted({r['camp'] for r in faults})
    for sub in ('active', 'all_in_fault', 'active_turn_onset', 'active_nonbias', 'active_scale_model', 'active_stuck_model'):
        out[sub] = {}
        for cp in camps + ['ALL']:
            rs = [r for r in faults if cp in ('ALL', r['camp'])]
            masks = []
            for r in rs:
                m = r['in_fault'] & ((r['t'] <= r['departure']) if r['departure'] is not None else True)
                if sub.startswith('active'):
                    m &= r['tau'] > 0
                if sub == 'active_turn_onset':
                    m &= r['stratum'] == 1
                if sub == 'active_nonbias':
                    m &= r['fm']['model'] != 0
                if sub == 'active_scale_model':
                    m &= r['fm']['model'] == 1
                if sub == 'active_stuck_model':
                    m &= r['fm']['model'] == 2
                masks.append(m)
            n = int(sum(m.sum() for m in masks))
            if n == 0:
                out[sub][cp] = {'n': 0}
                continue
            tru = np.concatenate([r['tc']['true'][m] for r, m in zip(rs, masks)])
            d = {'n': n, 'n_trials': int(sum(m.any() for m in masks))}
            for nm in names:
                pr = np.concatenate([r['tc'][nm][m] for r, m in zip(rs, masks)])
                e = PG.wrap(pr - tru)
                d[nm] = {'rmse_deg': float(np.degrees(np.sqrt(np.mean(e ** 2)))),
                         'end_abs_median_deg': float(np.degrees(np.median(np.abs(e[:, -1])))),
                         'end_abs_p90_deg': float(np.degrees(np.quantile(np.abs(e[:, -1]), .9)))}
            d['true_end_abs_median_deg'] = float(np.degrees(np.median(np.abs(tru[:, -1]))))
            out[sub][cp] = d
    return out


def _f(x, fmt='{:.2f}'):
    return '-' if x is None else fmt.format(x)


def write_md(args, out):
    L = ["# H1 forecast-driven error growth: DEVELOPMENT run (with the belief-frame fix h1b)\n",
         "**Development data (the 24 IMU trials of 2026-11-22).** Per `docs/preregistration_forecaster.md` these results are "
         "never quoted as evidence for or against H1. Purpose: a correct implementation and a sanity check.\n",
         f"Generated by `experiments/scripts/layer2_error_growth.py`. {out['n_nominal_windows']} nominal windows, "
         f"{out['n_fault_trials']} fault trials. `const` = the existing propagation (psi0 + rate t), `h1` = fault model "
         "fitted on the past 3 s, integrated along each counterfactual's own yaw profile. Thresholds recalibrated on "
         "nominal per configuration and propagation.\n",
         "## Checks\n"]
    ck = out['checks']
    L.append("- const vs ablation caches, max |dP| per window (nominal / faults): " + ', '.join(
        f"{c} {v['nominal']:.2g}/{v['faults']:.2g}" for c, v in ck['const_vs_ablation_max_abs_dP'].items()))
    L.append("- `ablation_summary.json` evidence rows reproduced by const (threshold, caught, every lead, no-dep in-alarm, Brier): "
             + ', '.join(f"{c} {'yes' if v else 'NO'}" for c, v in ck['ablation_summary_reproduced_const'].items()))
    L.append(f"- Departure situations (campaign x goal): {len(out['departure_situations_goal_x_campaign'])}: "
             + ', '.join('/'.join(s) for s in out['departure_situations_goal_x_campaign']) + "\n")
    L.append("## Fault-model choice (in-fault windows with the envelope active)\n")
    L.append("| campaign | n | bias | scale | stuck | median k-1 when scale |\n|---|---|---|---|---|---|")
    for cp, d in out['model_mix'].items():
        if cp.startswith('nominal'):
            continue
        L.append(f"| {cp} | {d['n_active_in_fault']} | {_f(d['bias'])} | {_f(d['scale'])} | {_f(d['stuck'])} | {_f(d['km1_median_when_scale'])} |")
    for k in ('nominal_active', 'nominal_all'):
        d = out['model_mix'][k]
        L.append(f"| {k} | {d['n']} | {_f(d['bias'], '{:.3f}')} | {_f(d['scale'], '{:.3f}')} | {_f(d['stuck'], '{:.3f}')} | - |")
    L.append("\n## Consequence metrics\n")
    for op, title in (('far1', 'At 1% nominal FAR'), ('matched', f'At matched harmless alarm (max in-fault share on no-departure trials <= {MATCH_HARMLESS})')):
        L.append(f"### {title}\n")
        L.append("| config | prop | thr | nominal FAR | caught | lead min/med/max (s) | no-dep in-alarm max / mean | manifested hit | manifested windows in alarm | missed |")
        L.append("|---|---|---|---|---|---|---|---|---|---|")
        for c in CONFIGS:
            for v in VARS:
                x = out['rows'][f'{c}|{v}'][op]
                ld = f"{_f(x['lead_min'], '{:.1f}')} / {_f(x['lead_median'], '{:.1f}')} / {_f(x['lead_max'], '{:.1f}')}"
                ms = ', '.join(m.split('/')[0].replace('imu_', '') + '/' + m.split('/')[1].replace('goal_', '') + '/' + m.split('/')[2][:2]
                               for m in x['missed']) or '-'
                L.append(f"| {c} | {v} | {x['threshold']:.3f} | {x['nominal_far']:.4f} | {x['caught']}/{x['n_dep']} | {ld} | "
                         f"{_f(x['nodep_in_alarm_max'])} / {_f(x['nodep_in_alarm_mean'], '{:.3f}')} | "
                         f"{x['manifested_hit']}/{x['manifested_trials']} | {_f(x['manifested_recall_win'])} | {ms} |")
        L.append("")
        L.append(f"Median lead per campaign ({title.lower()}), caught / departures:\n")
        camps = sorted({k for c in CONFIGS for k in out['rows'][f'{c}|const'][op]['per_campaign_leads']})
        L.append("| config | prop | " + " | ".join(camps) + " |\n|---|---|" + "---|" * len(camps))
        for c in CONFIGS:
            for v in PROPS:
                pc = out['rows'][f'{c}|{v}'][op]['per_campaign_leads']
                cells = []
                for cp in camps:
                    ls = pc.get(cp, [])
                    cg = [x for x in ls if x is not None]
                    cells.append(f"{len(cg)}/{len(ls)}, {np.median(cg):.1f} s" if cg else f"0/{len(ls)}")
                L.append(f"| {c} | {v} | " + " | ".join(cells) + " |")
        L.append("")
        L.append(f"Share of consequential fault windows in alarm, by turn stratum ({title.lower()}; n windows):\n")
        L.append("| config | prop | " + " | ".join(STRATA) + " |\n|---|---|---|---|---|")
        for c in CONFIGS:
            for v in PROPS:
                d = out['rows'][f'{c}|{v}'][op]['consequential_recall_by_stratum']
                L.append(f"| {c} | {v} | " + " | ".join(f"{_f(d[s][0])} (n={d[s][1]})" for s in STRATA) + " |")
        L.append("")
    L.append("## Brier, reliability, energy score\n")
    L.append("Brier of P(road departure) on fault windows (to the departure); ES = energy score of the counterfactual "
             "bundle vs the true 3 s path (m, lower is better; envelope-active fault windows; on inactive windows all "
             "propagations equal the 2a bundle).\n")
    L.append("| config | prop | Brier all | Brier faults | Brier straight / turn_onset / in_turn | ES faults active (median) | ES nominal (median) |")
    L.append("|---|---|---|---|---|---|---|")
    for c in CONFIGS:
        for v in VARS:
            x = out['rows'][f'{c}|{v}']
            bs = ' / '.join(_f(x['brier_faults_by_stratum'][s][0], '{:.4f}') for s in STRATA)
            L.append(f"| {c} | {v} | {_f(x['brier_all'], '{:.4f}')} | {_f(x['brier_faults'], '{:.4f}')} | {bs} | "
                     f"{_f(x['es_faults_active_median'])} | {_f(x['es_nominal_median'])} |")
    L.append("\nBrier on fault windows by campaign:\n")
    camps = sorted(out['rows'][f'{CONFIGS[0]}|const']['brier_faults_by_campaign'])
    L.append("| config | prop | " + " | ".join(camps) + " |\n|---|---|" + "---|" * len(camps))
    for c in CONFIGS:
        for v in PROPS:
            d = out['rows'][f'{c}|{v}']['brier_faults_by_campaign']
            L.append(f"| {c} | {v} | " + " | ".join(_f(d[cp], '{:.4f}') for cp in camps) + " |")
    L.append("\nReliability of P(road) on fault windows, stgat/h and cv/h (bin: n, mean P, observed):\n")
    for c in ('stgat/h', 'cv/h'):
        for v in PROPS:
            rl = out['rows'][f'{c}|{v}']['reliability_faults']
            L.append(f"- {c} {v}: " + '; '.join(f"[{b['bin'][0]:.2f},{b['bin'][1]:.2f}) n={b['n']} {b['mean_p']:.2f}/{b['freq']:.2f}" for b in rl))
    L.append("\n## Truth-of-error check: predicted vs true heading error over the next 3 s\n")
    L.append("In-fault windows. RMSE over the 30 horizon steps / median |error| at +3 s, degrees. `const` = psi0 + rate t; "
             "`h1_<f>` = the fitted fault model integrated along forecaster f's mean path; `h1_oracle` = the same model on "
             "the TRUE future yaw (upper bound for any forecaster). With the bias model chosen, h1 = const.\n")
    names = ['const'] + [f'h1_{f}' for f in FORECASTERS + ['oracle']]
    names_a = [f'h1a_{f}' for f in FORECASTERS + ['oracle']]
    names_b = [f'h1b_{f}' for f in FORECASTERS + ['oracle']]
    L.append("`h1b_<f>` (follow-up fix): the forecasts are BELIEF trajectories, so their heading change is the estimated "
             "rate r^ and the OLS slope applies directly: scale psi = Psi + a t + beta dh_f (beta = 1 - 1/k); stuck and bias "
             "-> const for every forecaster (a stuck belief cannot turn: needs a closed-loop rollout, see below). "
             "`h1b_oracle` = the physical form on the TRUE yaw: (k-1) for scale, s - w for stuck.\n")
    L.append("`h1a_<f>` (truth check only, NOT the pre-registered form): anchored at the current measured rate, the "
             "fitted slope applied only to the CHANGE of f's yaw rate: psi = Psi + rate t + (k-1)(dh_f(t) - w_f(0) t). "
             "Pre-departure windows only (after a departure the vehicle is off the road).\n")
    for sub in ('active', 'active_scale_model', 'active_stuck_model', 'active_nonbias', 'active_turn_onset', 'all_in_fault'):
        for nms, lab in ((names, 'pre-registered h1'), (['const'] + names_a, 'anchored h1a'), (['const'] + names_b, 'belief-frame h1b')):
            L.append(f"### {sub}: {lab}\n")
            L.append("| campaign | n (trials) | true |psi| +3 s median | " + " | ".join(nms) + " |")
            L.append("|---|---|---|" + "---|" * len(nms))
            for cp, d in out['truth_check'][sub].items():
                if d['n'] == 0:
                    L.append(f"| {cp} | 0 | - | " + " | ".join('-' for _ in nms) + " |")
                    continue
                L.append(f"| {cp} | {d['n']} ({d['n_trials']}) | {d['true_end_abs_median_deg']:.2f} | " + " | ".join(
                    f"{d[nm]['rmse_deg']:.2f} / {d[nm]['end_abs_median_deg']:.2f}" for nm in nms) + " |")
            L.append("")
    if 'stuck_rollout' in out:
        L.append(stuck_md(out['stuck_rollout']))
    with open(os.path.join(args.output_dir, args.summary_name + '.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    print('\n'.join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--stage', choices=['nominal', 'faults', 'report', 'stuck-rollout'], required=True)
    ap.add_argument('--model', default=FA.MODEL)
    ap.add_argument('--batch', type=int, default=256)
    ap.add_argument('--k-draws', type=int, default=200)
    ap.add_argument('--k-neighbors', type=int, default=150)
    ap.add_argument('--nominal-stride', type=int, default=5)
    ap.add_argument('--fault-stride', type=int, default=2)
    ap.add_argument('--kappa-q', type=float, default=0.99)
    ap.add_argument('--max-episodes-per-hour', type=float, default=6.0)
    ap.add_argument('--far', type=float, default=0.01)
    ap.add_argument('--alarm-gap-s', type=float, default=1.0)
    ap.add_argument('--trials', nargs='*', default=None)
    ap.add_argument('--shard', type=int, default=0)
    ap.add_argument('--nshards', type=int, default=1)
    ap.add_argument('--overwrite', action='store_true')
    ap.add_argument('--no-cache', action='store_true')
    ap.add_argument('--seed', type=int, default=20261007)
    ap.add_argument('--output-dir', default=OUT_DIR)
    ap.add_argument('--summary-name', default='h1_fix_summary')
    args = ap.parse_args()
    os.makedirs(args.output_dir, exist_ok=True)
    if args.stage == 'report':
        return stage_report(args)
    if args.stage == 'stuck-rollout':
        return stage_stuck_rollout(args)
    link_caches(args)
    ctx = FA.setup(args)
    if args.stage == 'nominal':
        stage_nominal(args, ctx)
    else:
        stage_faults(args, ctx)


if __name__ == '__main__':
    main()
