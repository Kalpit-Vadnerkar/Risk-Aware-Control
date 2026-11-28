#!/usr/bin/env python3
"""
Forecast-horizon ablation: ST-GAT vs constant velocity (CV) vs constant speed
+ turn rate (CTRV) on the held-out calibration nominal windows, per output
horizon (input fixed at 30 steps = 3 s, 10 Hz, ego_v6 schema).

This builds the accuracy-vs-horizon table only. It is NOT an evaluation of
the preregistered H1-H4 (docs/preregistration_forecaster.md lists the
horizon ablation as "not in this round").

Definitions (imported, not re-implemented):
  CV / CTRV  layer2_forecast_ablation.forecast_cv / forecast_ctrv (0.5 s
             displacement velocity; CTRV turn rate from the last two 0.5 s
             displacements, 0 below 1 m/s, clipped to +/-1 rad/s), extended
             to the horizon's T steps.
  regimes    forecast_ablation_regime_strata.label, applied to each window's
             true future over THIS horizon (so 'turn_onset' = the turn starts
             within the horizon, 'braking' = min future 0.5 s speed below
             0.75 x now within the horizon). Priority: slow < 3 m/s, braking,
             turn_onset, in_turn, straight. A second label over the first 2 s
             only (common to every horizon) is kept in the JSON as
             'regime_2s' for like-for-like comparison across horizons.
  ADE@k s    mean over windows of the mean displacement error over steps
             1..10k;  FDE@k s = mean displacement error at step 10k, for k in
             1/2/3/4/6 s up to the horizon. Errors in metres, estimated frame.
  CI         95% bootstrap over calibration trials (2000 resamples) of the
             FDE gap (CV - ST-GAT) at each k, all windows.

Caveats: each horizon has its own window set (a longer horizon drops the
last H steps of every trial) and its own graph radius (config.GRAPH_RADIUS_M
scales with 30+H); within a horizon all forecasters see identical windows.

Usage (ROS + Autoware + venv; STGAT_* env is set from --horizon):
  python3 experiments/scripts/horizon_ablation_eval.py --horizon 30   # h30_30_ego6_nov22
  python3 experiments/scripts/horizon_ablation_eval.py --horizon 20   # st_gat/checkpoints/h30_20_ego6
  python3 experiments/scripts/horizon_ablation_eval.py --report       # combine existing h30_*.json
Writes experiments/analysis/horizon_ablation/h30_<H>.json and summary.{json,md}.
"""

import argparse
import glob
import json
import os
import sys

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_DIR = os.path.dirname(os.path.dirname(SCRIPT_DIR))
OUT_DIR = os.path.join(REPO_DIR, 'experiments', 'analysis', 'horizon_ablation')
DEFAULT_MODEL = {30: os.path.join(REPO_DIR, 'st_gat', 'checkpoints', 'h30_30_ego6_nov22', 'best_model.pth')}
KS = [1, 2, 3, 4, 6]
METHODS = ['stgat', 'cv', 'ctrv']
REGIMES = ['all', 'straight', 'turn_onset', 'braking', 'slow', 'in_turn']


def model_path(h):
    return DEFAULT_MODEL.get(h, os.path.join(REPO_DIR, 'st_gat', 'checkpoints', f'h30_{h}_ego6', 'best_model.pth'))


def evaluate(args):
    # cfg reads the horizon at import: set the env BEFORE importing anything that imports it.
    os.environ['STGAT_GRAPH_FRAME'] = 'ego_v6'
    os.environ['STGAT_INPUT_SEQ_LEN'] = '30'
    os.environ['STGAT_OUTPUT_SEQ_LEN'] = str(args.horizon)
    sys.path[:0] = [REPO_DIR, SCRIPT_DIR, os.path.join(REPO_DIR, 'experiments', 'lib')]
    import pickle
    import numpy as np
    import torch
    from torch.utils.data import DataLoader
    from st_gat.pipeline import config as cfg
    from st_gat.model import STGAT, TrajectoryDataset
    import layer2_forecast_ablation as FA
    import forecast_ablation_regime_strata as RS
    assert cfg.OUTPUT_SEQ_LEN == args.horizon == FA.T, (cfg.OUTPUT_SEQ_LEN, args.horizon, FA.T)
    R_POS, T = cfg.POSITION_DISPLACEMENT_RANGE_M, cfg.OUTPUT_SEQ_LEN

    class _SeqList(TrajectoryDataset):
        def __init__(self, sequences):   # noqa: skips folder loading
            self.sequences = sequences

    mpath = args.model or model_path(args.horizon)
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    model = STGAT(cfg.build_inference_model_cfg(device)).to(device)
    model.load_state_dict(torch.load(mpath, map_location=device, weights_only=True))
    model.eval()
    print(f"horizon {T} steps ({T / 10:.0f} s), model {mpath}, cal dir {cfg.CAL_DIR}", flush=True)

    files = sorted(f for f in os.listdir(cfg.CAL_DIR) if f.endswith('.pkl'))
    E = {m: [] for m in METHODS}            # per-window (T,) displacement error, m
    reg, reg2, trial = [], [], []
    for tid, fn in enumerate(files):
        with open(os.path.join(cfg.CAL_DIR, fn), 'rb') as f:
            seqs = pickle.load(f)[::args.stride]
        mu = []
        with torch.no_grad():
            for past, _f, graph, _b in DataLoader(_SeqList(seqs), batch_size=args.batch, shuffle=False, num_workers=0):
                past = {k: v.to(device) for k, v in past.items()}
                graph = {k: v.to(device) for k, v in graph.items()}
                mu.append(model(past, graph)['position_mean'].cpu().numpy())
        mu = np.concatenate(mu).astype(float)
        assert mu.shape[1] == T
        for j, s in enumerate(seqs):
            fut_n = np.array([q['position'] for q in s['future']], float)
            assert len(fut_n) == T and np.abs(s['past'][-1]['position']).max() < 1e-9
            for m, f in (('stgat', mu[j]), ('cv', FA.forecast_cv(s)), ('ctrv', FA.forecast_ctrv(s))):
                E[m].append(np.linalg.norm((f - fut_n) * R_POS, axis=-1))
            past_xy = RS.L2._past_xy(s)
            fut_xy = RS.L2._ref(s) + fut_n * R_POS
            reg.append(RS.label(past_xy, fut_xy)[0])
            reg2.append(RS.label(past_xy, fut_xy[:20])[0])
            trial.append(tid)
        print(f"  {fn}: {len(seqs)} windows", flush=True)
        del seqs
    E = {m: np.stack(v) for m, v in E.items()}
    reg, reg2, trial = np.array(reg), np.array(reg2), np.array(trial)
    ks = [k for k in KS if 10 * k <= T]

    def metrics(mask):
        d = {'n': int(mask.sum())}
        for m in METHODS:
            e = E[m][mask]
            d[m] = {f'{k}s': {'ade': float(e[:, :10 * k].mean()), 'fde': float(e[:, 10 * k - 1].mean()),
                              'fde_p50': float(np.median(e[:, 10 * k - 1])),
                              'fde_p90': float(np.quantile(e[:, 10 * k - 1], 0.9))} for k in ks} if len(e) else {}
        return d

    rng = np.random.default_rng(0)
    trials = np.unique(trial)
    gap_ci = {}
    for k in ks:
        tot = {m: np.array([E[m][trial == t, 10 * k - 1].sum() for t in trials]) for m in ('stgat', 'cv')}
        cnt = np.array([(trial == t).sum() for t in trials])
        bs = []
        for _ in range(2000):
            i = rng.integers(0, len(trials), len(trials))
            bs.append((tot['cv'][i].sum() - tot['stgat'][i].sum()) / cnt[i].sum())
        gap_ci[f'{k}s'] = {'gap': float((tot['cv'].sum() - tot['stgat'].sum()) / cnt.sum()),
                           'ci95': [float(np.quantile(bs, .025)), float(np.quantile(bs, .975))]}
    res = {'horizon_steps': T, 'horizon_s': T / 10, 'model': mpath, 'cal_dir': cfg.CAL_DIR,
           'n_trials': len(files), 'stride': args.stride, 'graph_radius_m': cfg.GRAPH_RADIUS_M,
           'ks': ks, 'regime': {g: metrics(np.ones(len(reg), bool) if g == 'all' else reg == g) for g in REGIMES},
           'regime_2s': {g: metrics(np.ones(len(reg2), bool) if g == 'all' else reg2 == g) for g in REGIMES},
           'fde_gap_cv_minus_stgat': gap_ci}
    os.makedirs(OUT_DIR, exist_ok=True)
    out = os.path.join(OUT_DIR, f'h30_{T}.json')
    with open(out, 'w') as f:
        json.dump(res, f, indent=2)
    print(f"wrote {out}")


def report():
    rows = {}
    for p in glob.glob(os.path.join(OUT_DIR, 'h30_*.json')):
        r = json.load(open(p))
        rows[r['horizon_steps']] = r
    if not rows:
        print("no h30_*.json yet"); return
    L = ["# Forecast-horizon ablation: ST-GAT vs CV vs CTRV (held-out calibration nominal windows)\n",
         "Generated by `experiments/scripts/horizon_ablation_eval.py --report`. Input 3 s, ego_v6, metres. "
         "Not an H1-H4 test. Regimes labelled over each model's own horizon. Each horizon has its own window "
         "set and graph radius; within a horizon all forecasters see identical windows.\n",
         "| horizon | model | n windows | graph radius (m) |", "|---|---|---|---|"]
    for h in sorted(rows):
        r = rows[h]
        L.append(f"| {h / 10:.0f} s | `{os.path.relpath(r['model'], REPO_DIR)}` | {r['regime']['all']['n']} | {r['graph_radius_m']:.0f} |")
    L += ["\n## ADE / FDE (mean, m), all windows\n",
          "| horizon | eval at | ST-GAT ADE/FDE | CV ADE/FDE | CTRV ADE/FDE | FDE gap CV-STGAT [95% trial CI] |",
          "|---|---|---|---|---|---|"]
    for h in sorted(rows):
        r = rows[h]; a = r['regime']['all']
        for k in r['ks']:
            c = f'{k}s'; g = r['fde_gap_cv_minus_stgat'][c]
            L.append(f"| {h / 10:.0f} s | {c} | " + " | ".join(f"{a[m][c]['ade']:.2f} / {a[m][c]['fde']:.2f}" for m in METHODS)
                     + f" | {g['gap']:+.2f} [{g['ci95'][0]:+.2f}, {g['ci95'][1]:+.2f}] |")
    L += ["\n## FDE at the model's own horizon by regime (mean, m; n windows)\n",
          "| horizon | " + " | ".join(REGIMES) + " |", "|---|" + "---|" * len(REGIMES)]
    for h in sorted(rows):
        r = rows[h]; c = f"{r['ks'][-1]}s"
        cells = []
        for g in REGIMES:
            d = r['regime'][g]
            cells.append('-' if not d['n'] else
                         f"S {d['stgat'][c]['fde']:.2f} / CV {d['cv'][c]['fde']:.2f} / CTRV {d['ctrv'][c]['fde']:.2f} (n={d['n']})")
        L.append(f"| {h / 10:.0f} s (@{c}) | " + " | ".join(cells) + " |")
    with open(os.path.join(OUT_DIR, 'summary.md'), 'w') as f:
        f.write('\n'.join(L) + '\n')
    with open(os.path.join(OUT_DIR, 'summary.json'), 'w') as f:
        json.dump({str(h): rows[h] for h in sorted(rows)}, f, indent=2)
    print('\n'.join(L))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--horizon', type=int, help='output steps (20/30/40/60)')
    ap.add_argument('--model', default=None, help='checkpoint (default: h30_30_ego6_nov22 for 30, else h30_<H>_ego6)')
    ap.add_argument('--stride', type=int, default=1, help='every Nth calibration window')
    ap.add_argument('--batch', type=int, default=256)
    ap.add_argument('--report', action='store_true', help='only combine existing per-horizon JSONs')
    args = ap.parse_args()
    if not args.report:
        if args.horizon is None:
            ap.error('--horizon or --report')
        evaluate(args)
    report()


if __name__ == '__main__':
    main()
