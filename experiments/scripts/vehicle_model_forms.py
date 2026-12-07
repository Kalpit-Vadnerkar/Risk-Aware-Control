#!/usr/bin/env python3
"""Which steady-state vehicle model does AWSIM's car follow? (2026-12-07, revision notes 1 and 11)

Compares closed forms of the yaw rate r and the base_link sideslip beta against AWSIM ground truth,
fitted on the 6 fault-free 'nominal' drives and tested on the 7 'lidar_relay_nominal' drives (the
same data and rates as twin_fidelity_v3 identify):

  yaw rate  r = v tan(delta) / (L * D(v))
     kinematic        D = 1
     textbook         D = 1 + B v^2           linear tyres (force ~ slip ANGLE): B = K_us / (g L)
     slip-velocity    D = 1 + C v             tyres whose force ~ slip VELOCITY (Vehicle Physics
                                              Pro friction curves are indexed by slip in m/s)
     constant         D = 1 + A               a fixed steering-gain mismatch (e.g. parallel steer)
     current          D = 1 + A + B v^2       twin_v3 / K witness (2 parameters)
     A + C v          D = 1 + A + C v
  sideslip  beta = s * a_lat   (linear tyres: rear slip angle ~ lateral force ~ a_lat)
            beta = s' * r      (slip-velocity tyres: rear lateral slip SPEED ~ a_lat, angle ~ a_lat / v)

All forms are linear in their parameters once multiplied out: w_kin - w_true = w_true * (D - 1).
Reported: rms of the kinematic yaw-rate prediction error (deg/s), all samples and in turns
(|a_lat| >= 0.5 m/s^2), train and test, and BIC on train.

  python3 vehicle_model_forms.py      -> experiments/analysis/vehicle_model/forms.json / .md
"""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import twin_fidelity_v3 as TF  # noqa: E402

OUT = os.path.join(TF.REPO, 'experiments', 'analysis', 'vehicle_model')
YAW_FORMS = {
    'kinematic (D = 1)': [],
    'textbook (1 + B v^2)': ['v2'],
    'slip-velocity (1 + C v)': ['v'],
    'constant (1 + A)': ['1'],
    'current (1 + A + B v^2)': ['1', 'v2'],
    '1 + A + C v': ['1', 'v'],
}
BETA_FORMS = {'s a_lat (linear tyres)': 'alat', "s' r (slip-velocity tyres)": 'r'}


def cols(d, terms):
    w = d['w_true']
    f = {'1': w, 'v': d['v'] * w, 'v2': d['v'] ** 2 * w}
    return np.column_stack([f[t] for t in terms]) if terms else np.zeros((len(w), 0))


def main():
    tr = TF._cat(TF.nominal_keys('nominal'))
    te = TF._cat(TF.nominal_keys('lidar_relay_nominal'))
    rows, out = [], {}
    n = len(tr['v'])
    for name, terms in YAW_FORMS.items():
        y = tr['w_kin'] - tr['w_true']
        Xt = cols(tr, terms)
        th = np.linalg.lstsq(Xt, y, rcond=None)[0] if terms else np.zeros(0)
        res = {}
        for split, d in (('train', tr), ('test', te)):
            e = np.degrees((d['w_kin'] - d['w_true']) - cols(d, terms) @ th)
            m = np.abs(d['alat']) >= TF.TURN_ALAT
            res[split] = (float(np.sqrt(np.mean(e ** 2))), float(np.sqrt(np.mean(e[m] ** 2))))
        J = float(np.sum((y - Xt @ th) ** 2)) if terms else float(np.sum(y ** 2))
        bic = n * math.log(J / n) + len(terms) * math.log(n)
        out[name] = {'terms': terms, 'theta': [float(x) for x in th], 'rms_deg_s': res, 'bic_train': bic}
    b0 = min(v['bic_train'] for v in out.values())
    for v in out.values():
        v['dbic_train'] = v['bic_train'] - b0
    beta = {}
    for name, c in BETA_FORMS.items():
        x = tr['alat'] if c == 'alat' else tr['w_true']
        s = float(np.linalg.lstsq(x[:, None], tr['beta'], rcond=None)[0][0])
        r = {}
        for split, d in (('train', tr), ('test', te)):
            xx = d['alat'] if c == 'alat' else d['w_true']
            e = np.degrees(d['beta'] - s * xx)
            m = np.abs(d['alat']) >= TF.TURN_ALAT
            r[split] = (float(np.sqrt(np.mean(e ** 2))), float(np.sqrt(np.mean(e[m] ** 2))))
        J = float(np.sum((tr['beta'] - s * x) ** 2))
        beta[name] = {'s': s, 'rms_deg': r, 'bic_train': n * math.log(J / n) + math.log(n)}
    nb = min(v['bic_train'] for v in beta.values())
    for v in beta.values():
        v['dbic_train'] = v['bic_train'] - nb
    # speed range the fit sees (where the forms can differ)
    vq = np.percentile(np.r_[tr['v'], te['v']][np.abs(np.r_[tr['alat'], te['alat']]) >= TF.TURN_ALAT], [5, 50, 95])
    os.makedirs(OUT, exist_ok=True)
    json.dump({'yaw': out, 'beta': beta, 'turn_speed_p5_50_95': vq.tolist(), 'n_train': n, 'n_test': len(te['v'])},
              open(os.path.join(OUT, 'forms.json'), 'w'), indent=1)
    L = ['# Vehicle model forms vs AWSIM ground truth', '',
         f'Fit on the 6 nominal drives ({n} samples), tested on the 7 relay-nominal drives ({len(te["v"])}). '
         f'Turn speeds (|a_lat| >= 0.5): p5/p50/p95 = {vq[0]:.1f} / {vq[1]:.1f} / {vq[2]:.1f} m/s.', '',
         '## Yaw rate r = v tan(delta) / (L D(v))', '',
         '| form | parameters | rms train / turns (deg/s) | rms test / turns (deg/s) | dBIC train |', '|---|---|---|---|---|']
    for name, v in out.items():
        L.append(f"| {name} | {', '.join(f'{t}={x:.5g}' for t, x in zip(v['terms'], v['theta'])) or '-'} | "
                 f"{v['rms_deg_s']['train'][0]:.3f} / {v['rms_deg_s']['train'][1]:.3f} | "
                 f"{v['rms_deg_s']['test'][0]:.3f} / {v['rms_deg_s']['test'][1]:.3f} | {v['dbic_train']:.0f} |")
    L += ['', '## Sideslip at base_link', '', '| form | s | rms train / turns (deg) | rms test / turns (deg) | dBIC train |',
          '|---|---|---|---|---|']
    for name, v in beta.items():
        L.append(f"| {name} | {v['s']:.5g} | {v['rms_deg']['train'][0]:.3f} / {v['rms_deg']['train'][1]:.3f} | "
                 f"{v['rms_deg']['test'][0]:.3f} / {v['rms_deg']['test'][1]:.3f} | {v['dbic_train']:.0f} |")
    md = '\n'.join(L) + '\n'
    open(os.path.join(OUT, 'forms.md'), 'w').write(md)
    print(md)


if __name__ == '__main__':
    main()
