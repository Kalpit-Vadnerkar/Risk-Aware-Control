"""Twin roll-forward paths at a live decision, for the live videos.

The live log keeps only each rollout's summary (harm time, peak offset). This replays the recorded
topics through supervisor_core (replay_core.replay) up to the live decision, captures the path of
every twin rollout of that decision (each plausible explanation x {carry on, correct}), checks that
the replayed summaries match the live ones, and writes them to presentation/media/_twin/<key>.json.

  python3 experiments/scripts/twin_paths.py [--at-live] <live key> [...]

--at-live settles the explanation at the live decision's data time (te) instead of letting the
replay settle on its own (it can settle later: its inputs after the first command differ).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import replay_core as R  # noqa: E402
import supervisor_core as SC  # noqa: E402
import predict_imu_sweep as P  # noqa: E402

OUT = os.path.join(P.REPO_DIR, 'presentation', 'media', '_twin')
_blocks, _labels, _last = [], [], {}
_roll, _serial = SC.rollout, SC.SupervisorCore._run_serial


def _wrap(sim):
    """twin_v3.use_plant reinstalls its own simulate on every replay, so wrap whatever is current."""
    if getattr(sim, '_captures', False):
        return sim

    def f(*a, **k):
        L = sim(*a, **k)
        _last['L'] = L
        return L
    f._captures = True
    return f


def _rollout(job):
    _last.pop('L', None)
    P.simulate = _wrap(P.simulate)
    o = _roll(job)
    n, stage = _labels.pop(0)
    L = _last.get('L')
    path = None if L is None else {c: np.round(L[c][::5], 3).tolist() for c in ('t', 'x', 'y', 'th')}
    _blocks[-1]['runs'].append({'hyp': n, 'stage': stage, 'summary': o, 'path': path})
    return o


def _run_serial(self, mjobs, cjobs, mon, preds):
    _labels[:] = [(n, mon) for n, _ in mjobs] + [(n, 'correct') for n, _ in cjobs]
    _blocks.append({'t_data': self.t_avail(), 'onset_ref': self.det, 'runs': []})
    return _serial(self, mjobs, cjobs, mon, preds)


SC.rollout = _rollout
SC.SupervisorCore._run_serial = _run_serial
_adv = SC.ExplainStream.advance
_force = {}


def _advance(self, ch, t_avail, *a, **k):
    """With --at-live: settle the explanation at the live decision's data time, so the rollouts are
    those of the live decision even when the replay (whose inputs after the first command differ
    from live) would have settled at another time."""
    r = _adv(self, ch, t_avail, *a, **k)
    if _force.get('te') is not None and self.last is not None and self.last[0] >= _force['te'] - 1e-6:
        self.done = True
    return r


SC.ExplainStream.advance = _advance


def capture(key, at_live=False):
    lv = R.live_events(key)
    on = R.onset(lv)
    R.LR_onset[key] = on
    dec = next(e for e in lv if e['event'] == 'supervisor_decision' and e['t'] >= on)
    _blocks.clear()
    _force['te'] = dec.get('te') if at_live else None
    R.replay(key, dec['t'] - on + 4.0)
    blk = [b for b in _blocks if b['runs']]
    if not blk:
        raise SystemExit(f'{key}: no rollouts before the live decision')
    # the decision block: the largest set of rollouts whose data end is nearest the live one (te)
    te = dec.get('te', dec['t'])
    full = [b for b in blk if len(b['runs']) > 1] or blk
    b = min(full, key=lambda b: abs(b['t_data'] - te))
    # live summaries for the same decision
    live = None
    for line in open(os.path.join(R.trial_dir(key), 'fault_log.jsonl')):
        e = json.loads(line)
        if e.get('event') == 'supervisor_decision' and abs(e['t'] - dec['t']) < 1e-6:
            live = e.get('preds')
    agree, total = 0, 0
    for r in b['runs']:
        lp = (live or {}).get(r['hyp'], {}).get(r['stage'])
        if lp is None:
            continue
        total += 1
        agree += int(lp.get('consequential') == r['summary'].get('consequential'))
    os.makedirs(OUT, exist_ok=True)
    out = {'key': key, 'onset': on, 'decision_t': dec['t'], 'choice': dec.get('choice'), 'best': dec.get('best'),
           'replay_t_data': b['t_data'], 'verdicts_agree': [agree, total], 'runs': b['runs']}
    json.dump(out, open(os.path.join(OUT, key + '.json'), 'w'))
    print(key, f"decision live {dec['t'] - on:.1f} s ({dec.get('choice')}, best {dec.get('best')}); "
          f"replay block at {b['t_data'] - on:.1f} s, {len(b['runs'])} rollouts, verdicts agree {agree}/{total}", flush=True)


if __name__ == '__main__':
    at = '--at-live' in sys.argv
    for k in [a for a in sys.argv[1:] if not a.startswith('--')]:
        capture(k, at)
