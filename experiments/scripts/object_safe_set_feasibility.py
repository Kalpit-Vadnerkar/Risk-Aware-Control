#!/usr/bin/env python3
"""
H4 feasibility (docs/preregistration_forecaster.md): object-overlap safe set.
DEVELOPMENT / FEASIBILITY ONLY, nominal data. Not evidence for H4.

How the object part of P works today (layer2_consequence_estimation.py):
  window_objects(): every tracked object in the window's last frame
  (objects_set, from /perception/object_recognition/tracking/objects, the 8
  nearest within +/- 50 m) is extrapolated at CONSTANT VELOCITY over the 3 s
  horizon (direction from a nearest-neighbour match 0.5 s earlier, else the
  lanelet direction), footprint discs per class; score() marks a
  counterfactual as an object violation when its ego disc footprint overlaps
  any object footprint at any step. ST-GAT has NO output head for other
  agents (st_gat/model/model.py: objects are input context only).

This script, on the nominal calibration windows (stride 5, the ablation's
windows and random numbers, 2a bundles only):
  - object futures: 'cv' (as today) vs 'replay' = the objects actually
    perceived in the window's 30 future frames (the recorded "truth" of what
    the NPCs did, as seen by the tracker; there is no AWSIM NPC ground-truth
    topic in the bags);
  - ego bundles from stgat/h, cv/h, cv/kin, plan/h (the ablation's nominal
    variant, same draws);
  - P_obj = share of counterfactuals overlapping an object; the realized
    label = the real ego future (estimate = truth on nominal) overlaps the
    replayed objects (also a near-miss label: clearance < NEAR_M);
  - CV object forecast error vs replay (+3 s, per matched object).
Outputs: experiments/analysis/h30_30_ego6/h4_object_feasibility/
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]

import layer2_forecast_ablation as FA  # noqa: E402
import layer2_envelope as LE  # noqa: E402
from layer2_envelope import L2, cfg, R_POS, DT  # noqa: E402

T = cfg.OUTPUT_SEQ_LEN
EGO = ['stgat/h', 'cv/h', 'cv/kin', 'plan/h']
OUT_DIR = os.path.join(cfg.ANALYSIS_ROOT, 'h4_object_feasibility')
NEAR_M = 0.5
FAR = 1e6


def replay_objects(seq, cv_objs):
    """Objects perceived in each future frame -> (M, T, 2), (M, T), (M,) with
    M = max objects per frame; slot identity across steps is irrelevant for a
    per-step minimum clearance. Missing slots are parked far away. Heading:
    displacement from the nearest same-class object 0.5 s earlier when > 1 m,
    else the nearest CV-forecast object's heading (within 3 m), else 0."""
    fut_ego = L2._future_xy(seq)
    past_ego = L2._past_xy(seq)
    frames = [L2._frame_objects(f, e) for f, e in zip(seq['future'], fut_ego)]
    prevs = [L2._frame_objects(seq['past'][j - 5 + len(seq['past'])], past_ego[j - 5 + len(seq['past'])]) if j < 5 else None
             for j in range(T)]
    M = max([len(f) for f in frames] + [0])
    xy = np.full((M, T, 2), FAR)
    hd = np.zeros((M, T))
    cl = np.full(M, 3, dtype=int)
    cxy, chd, ccl = cv_objs
    for j, fr in enumerate(frames):
        prev = frames[j - 5] if j >= 5 else prevs[j]
        for m, (x, y, _sp, c) in enumerate(fr):
            xy[m, j] = (x, y)
            cl[m] = c if j == 0 or cl[m] == 3 else cl[m]
            h = None
            cand = [(math.hypot(x - px, y - py), px, py) for (px, py, _ps, pc) in prev if pc == c]
            if cand:
                d, px, py = min(cand)
                if 1.0 < d < 8.0:
                    h = math.atan2(y - py, x - px)
            if h is None and len(ccl):
                dd = np.hypot(cxy[:, j, 0] - x, cxy[:, j, 1] - y)
                k = int(np.argmin(dd))
                if dd[k] < 3.0:
                    h = float(chd[k, j])
            hd[m, j] = h if h is not None else 0.0
    return xy, hd, cl, frames


def cv_error(cv_objs, frames):
    """+3 s and +1.5 s error of each CV-forecast object vs the nearest
    same-class replayed object (gated at 10 m: beyond = lost/unmatched)."""
    cxy, _chd, ccl = cv_objs
    out = []
    for m in range(len(ccl)):
        row = []
        for j in (14, T - 1):
            cand = [math.hypot(cxy[m, j, 0] - x, cxy[m, j, 1] - y) for (x, y, _s, c) in frames[j] if c == ccl[m]]
            row.append(min(cand) if cand and min(cand) < 10.0 else np.nan)
        out.append(row)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--model', default=FA.MODEL)
    ap.add_argument('--batch', type=int, default=256)
    ap.add_argument('--k-draws', type=int, default=200)
    ap.add_argument('--k-neighbors', type=int, default=150)
    ap.add_argument('--nominal-stride', type=int, default=5)
    ap.add_argument('--kappa-q', type=float, default=0.99)
    ap.add_argument('--max-episodes-per-hour', type=float, default=6.0)
    ap.add_argument('--no-cache', action='store_true')
    ap.add_argument('--seed', type=int, default=20261007)
    ap.add_argument('--limit', type=int, default=None)
    ap.add_argument('--output-dir', default=OUT_DIR)
    args = ap.parse_args()
    os.makedirs(args.output_dir, exist_ok=True)
    import layer2_error_growth as H1
    H1.link_caches(args)
    _m, _d, map_data, drivable, pool, fpool = FA.setup(args)
    A = np.load(os.path.join(FA.OUT_DIR, 'nominal_0.npz'))
    rng = np.random.default_rng(args.seed)
    idx = np.arange(0, len(pool['trial']), args.nominal_stride)
    if args.limit:
        idx = idx[:args.limit]
    R = {k: [] for k in ['n_obj', 'n_obj_20m', 'n_moving', 'label', 'label_near', 'min_clear_real', 'repro_dev']
         + [f'{e}|{o}' for e in EGO for o in ('cv', 'replay')] + [f'{e}|{o}|near' for e in EGO for o in ('cv', 'replay')]}
    errs = []
    t0 = time.time()
    for n, i in enumerate(idx):
        seq = pool['seqs'][i]
        ref = L2._ref(seq)
        h_past, _ = L2._past_heading_and_velocity(seq, map_data)
        objs = L2.window_objects(seq, map_data, T)
        rxy, rhd, rcl, frames = replay_objects(seq, objs)
        rep = (rxy, rhd, rcl)
        errs += cv_error(objs, frames)
        mus = FA.window_mus(seq, pool['pos_mean'][i], fpool['fp']['plan']['mu'][i])
        keys = FA.window_keys(seq, pool['h'][i], fpool)
        ok = pool['trial'] != pool['trial'][i]
        base_idx = np.where(ok)[0]
        nn = {}
        for key, kv in keys.items():
            P = pool['h'] if key == 'h' else fpool['kin']
            d = np.linalg.norm(P[base_idx] - kv[None, :], axis=1)
            nn[key] = base_idx[np.argpartition(d, args.k_neighbors)[:args.k_neighbors]]
        slots = rng.integers(0, args.k_neighbors, args.k_draws)
        rng.integers(1 << 31)
        fut = (ref + fpool['fut'][i] * R_POS)[None]
        oc = L2.margin_lib.object_clearance_v2(fut, L2.ego_headings(fut, ref, h_past), *rep) if len(rcl) else np.full((1, T), np.inf)
        mc = float(oc.min())
        R['min_clear_real'].append(mc)
        R['label'].append(float(mc < 0))
        R['label_near'].append(float(mc < NEAR_M))
        nowo = frames[0] if frames else []
        R['n_obj'].append(len(objs[2]))
        R['n_obj_20m'].append(int(sum(np.hypot(*(objs[0][m, 0] - ref)) < 20 for m in range(len(objs[2])))))
        R['n_moving'].append(int(sum(1 for o in L2._frame_objects(seq['past'][-1], L2._past_xy(seq)[-1]) if o[2] > 1.0)))
        dev = 0.0
        for e in EGO:
            f, key = e.split('/')
            base = LE.nominal_bundle(seq, mus[f], fpool['fp'][f]['err_local'][nn[key][slots]])
            eh = L2.ego_headings(base, ref, h_past)
            for o, ob in (('cv', objs), ('replay', rep)):
                if len(ob[2]):
                    c = L2.margin_lib.object_clearance_v2(base, eh, *ob).min(1)
                else:
                    c = np.full(len(base), np.inf)
                R[f'{e}|{o}'].append(float((c < 0).mean()))
                R[f'{e}|{o}|near'].append(float((c < NEAR_M).mean()))
            # reproduction: combined P with CV objects = the ablation's nominal variant
            road_v, obj_v, _ = L2.score(base, ref, h_past, objs, drivable)
            dev = max(dev, abs(float((road_v | obj_v).mean()) - float(A[f'{e}|nominal'][n])))
        R['repro_dev'].append(dev)
        if (n + 1) % 1000 == 0:
            print(f"  {n + 1}/{len(idx)} ({(time.time() - t0) / (n + 1):.3f} s/window)", flush=True)
    R = {k: np.array(v) for k, v in R.items()}
    R['trial'] = pool['trial'][idx]
    errs = np.array(errs, float).reshape(-1, 2)
    np.savez(os.path.join(args.output_dir, 'nominal_object_P.npz'), idx=idx, errs=errs, **R)
    summary(R, errs, A, idx, args)


def _brier(p, y):
    return float(np.mean((p - y) ** 2))


def _rel(p, y, edges=(0, .01, .05, .2, .5, 1.0001)):
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        m = (p >= a) & (p < b)
        if m.any():
            out.append((a, min(b, 1.0), int(m.sum()), float(p[m].mean()), float(y[m].mean()), int(y[m].sum())))
    return out


def summary(R, errs, A, idx, args):
    n = len(idx)
    y, yn = R['label'], R['label_near']
    out = {'FEASIBILITY_ONLY': 'nominal development data; not evidence for H4', 'n_windows': int(n),
           'reproduction_max_abs_dP_vs_ablation_nominal_variant': float(R['repro_dev'].max()),
           'objects': {'mean_tracked': float(R['n_obj'].mean()), 'share_any_object': float((R['n_obj'] > 0).mean()),
                       'share_object_within_20m': float((R['n_obj_20m'] > 0).mean()),
                       'share_moving_object_now': float((R['n_moving'] > 0).mean())},
           'realized': {'overlap_windows': int(y.sum()), 'near_windows': int(yn.sum()),
                        'overlap_trials': int(len(set(R['trial'][y > 0].tolist()))) if 'trial' in R else None},
           'cv_object_error_m': {'n_matched_1p5s': int(np.isfinite(errs[:, 0]).sum()), 'n_matched_3s': int(np.isfinite(errs[:, 1]).sum()),
                                 'n_objects': int(len(errs)),
                                 'median_1p5s': float(np.nanmedian(errs[:, 0])) if len(errs) else None,
                                 'p90_1p5s': float(np.nanquantile(errs[:, 0], .9)) if len(errs) else None,
                                 'median_3s': float(np.nanmedian(errs[:, 1])) if len(errs) else None,
                                 'p90_3s': float(np.nanquantile(errs[:, 1], .9)) if len(errs) else None},
           'calibration': {}}
    # the nominal top-1% of combined P: how much is object-driven, and does the replay agree
    for e in EGO:
        p = A[f'{e}|nominal'][:n]
        top = p >= np.quantile(p, .99)
        d = {}
        for o in ('cv', 'replay'):
            po, pn = R[f'{e}|{o}'], R[f'{e}|{o}|near']
            d[o] = {'mean_P_obj': float(po.mean()), 'share_P_obj_gt_0.1': float((po > 0.1).mean()),
                    'brier_overlap': _brier(po, y), 'brier_near': _brier(pn, yn),
                    'reliability_overlap': _rel(po, y), 'reliability_near': _rel(pn, yn),
                    'top1pct_mean_P_obj': float(po[top].mean())}
        d['top1pct_n'] = int(top.sum())
        d['top1pct_realized_overlap'] = int(y[top].sum())
        d['top1pct_realized_near'] = int(yn[top].sum())
        out['calibration'][e] = d
    with open(os.path.join(args.output_dir, 'h4_summary.json'), 'w') as f:
        json.dump(out, f, indent=1, default=float)
    print(json.dumps(out, indent=1, default=float))


if __name__ == '__main__':
    main()
