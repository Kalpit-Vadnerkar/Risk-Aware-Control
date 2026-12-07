#!/usr/bin/env python3
"""Review check (2026-12-04, notes section 1): do the kinematic witnesses degrade with lateral
acceleration in fault-free driving?

On the 13 cached fault-free drives (6 nominal + 7 lidar_relay_nominal), at NDT times, moving:
  a_lat   = v * wz (AWSIM truth)
  K rate  = kinematic yaw rate v tan(delta)/L - gyro, over 0.5 s (deg/s)
  Y rate  = NDT sideways speed in NDT's own heading, over 0.5 s (m/s), and as an angle
            atan(Y rate / v) (deg)
  slip    = truth sideslip at base_link: direction of travel - truth yaw, over 0.5 s (deg)
  kin-gt  = kinematic yaw rate - truth yaw rate (deg/s): the bicycle model alone, no gyro
and the 3 s offset-only residual rms (what sets sigma) by the window's peak |a_lat|.
Binned by |a_lat|; signed slope against a_lat (understeer shows as a slope in K).
"""
import glob, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import framework_eval_v2 as V  # noqa: E402
P, E, W = V.P, V.E, V.P.wrap
OUT = os.path.join(E.REPO, 'experiments', 'analysis', 'fault_model_review')
BINS = (0, 0.5, 1.0, 1.5, 2.0, 3.0, 9.0)


def per_trial(key):
    z = P.load_cache(key)
    ch = V.channels(z)
    t = ch['t']
    gt = z['gt']
    v = np.interp(t, gt[:, 0], gt[:, 4])
    wz = np.interp(t, gt[:, 0], gt[:, 5])
    i = np.clip(np.searchsorted(t, t - 0.5, side='right') - 1, 0, None)
    dt = np.maximum(t - t[i], 1e-3)
    ok = (t - t[i] > 0.4) & (t - t[i] < 0.7) & (v > 1.0) & (t > t[0] + 5)
    Kr = (ch['K'] - ch['K'][i]) / dt
    Yr = (ch['Y'] - ch['Y'][i]) / dt
    # truth sideslip: direction of travel vs truth yaw at the mid-point
    gx = np.interp(t, gt[:, 0], gt[:, 1]); gy = np.interp(t, gt[:, 0], gt[:, 2])
    gyaw = np.unwrap(np.interp(t, gt[:, 0], np.unwrap(gt[:, 3])))
    trav = np.arctan2(gy - gy[i], gx - gx[i])
    slip = np.degrees(W(trav - 0.5 * (gyaw + gyaw[i])))
    kin = (ch['Wk'] - ch['Wk'][i]) / dt
    kin_gt = np.degrees(kin - (gyaw - gyaw[i]) / dt)
    d = dict(alat=(v * wz)[ok], K=Kr[ok], Y=Yr[ok], Yang=np.degrees(np.arctan2(Yr, v))[ok], slip=slip[ok],
             kin_gt=kin_gt[ok], v=v[ok])
    # 3 s windows: offset-only residual rms vs peak |a_lat| in the window
    win = []
    al = np.abs(v * wz)
    for a in np.arange(t[0] + 5, t[-1] - 3, 1.0):
        m = (t >= a) & (t <= a + 3)
        if m.sum() < 10 or v[m].min() < 1.0:
            continue
        win.append((al[m].max(), *[float(np.sqrt(np.mean((ch[c][m] - ch[c][m].mean()) ** 2))) for c in 'CKY']))
    return d, win


def main():
    keys = sorted(os.path.basename(k)[:-4] for k in glob.glob(os.path.join(P.CACHE_DIR, '*nominal__*.npz')))
    D, Wn = {}, []
    for k in keys:
        d, w = per_trial(k)
        for c in d:
            D.setdefault(c, []).append(d[c])
        Wn += w
    D = {c: np.concatenate(v) for c, v in D.items()}
    Wn = np.array(Wn)
    a = np.abs(D['alat'])
    S = V.sig()
    L = ['# Lateral acceleration check (review notes, section 1)', '',
         f"{len(keys)} fault-free drives (6 nominal + 7 relay-nominal), {len(a)} NDT samples moving > 1 m/s. "
         f"Rates over 0.5 s. |a_lat| max {a.max():.2f} m/s^2, p99 {np.percentile(a, 99):.2f}.", '',
         '| abs(a_lat) bin (m/s^2) | n | K rate mean / rms (deg/s) | kin - truth mean / rms (deg/s) | '
         'Y rate rms (m/s) | Y angle mean / rms (deg) | truth slip mean / rms (deg) |', '|---|---|---|---|---|---|---|']
    for lo, hi in zip(BINS[:-1], BINS[1:]):
        m = (a >= lo) & (a < hi)
        if m.sum() < 5:
            continue
        r = lambda x: f"{x[m].mean():+.3f} / {np.sqrt(np.mean(x[m] ** 2)):.3f}"
        # sign by turn direction so a systematic understeer term does not average out
        sg = np.sign(D['alat'][m])
        L.append(f"| {lo}-{hi} | {m.sum()} | {np.mean(D['K'][m] * sg):+.3f} / {np.sqrt(np.mean(D['K'][m] ** 2)):.3f} | "
                 f"{np.mean(D['kin_gt'][m] * sg):+.3f} / {np.sqrt(np.mean(D['kin_gt'][m] ** 2)):.3f} | "
                 f"{np.sqrt(np.mean(D['Y'][m] ** 2)):.3f} | {np.mean(D['Yang'][m] * sg):+.2f} / {np.sqrt(np.mean(D['Yang'][m] ** 2)):.2f} | "
                 f"{np.mean(D['slip'][m] * sg):+.2f} / {np.sqrt(np.mean(D['slip'][m] ** 2)):.2f} |")
    L += ['', 'Means are signed by turn direction (positive = the same sign as the turn).', '']
    for c in ('K', 'kin_gt', 'Yang', 'slip'):
        s, b = np.polyfit(D['alat'], D[c], 1)
        L.append(f"- slope of {c} against signed a_lat: {s:+.4f} per m/s^2 (intercept {b:+.4f})")
    L += ['', '## 3 s window residual (what sets sigma) by peak abs(a_lat) in the window', '',
          f"sigma used by v2: C {S['C']:.4f} deg, K {S['K']:.4f} deg, Y {S['Y']:.4f} m", '',
          '| peak abs(a_lat) (m/s^2) | windows | C rms (deg) | K rms (deg) | Y rms (m) |', '|---|---|---|---|---|']
    for lo, hi in zip(BINS[:-1], BINS[1:]):
        m = (Wn[:, 0] >= lo) & (Wn[:, 0] < hi)
        if m.sum() < 3:
            continue
        q = lambda j: np.sqrt(np.mean(Wn[m, j] ** 2))
        L.append(f"| {lo}-{hi} | {m.sum()} | {q(1):.4f} | {q(2):.4f} | {q(3):.4f} |")
    md = '\n'.join(L) + '\n'
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'lateral_accel.md'), 'w').write(md)
    print(md)




def calib():
    """Split by campaign: fit on the 6 nominal drives, test on the 7 relay-nominal drives.
    K rate = a * w + b * v^2 * w  (a: steering ratio / scale error, b: understeer gradient term)
    Y angle (sideways speed / v) = s * a_lat                (rear-axle sideslip, linear tyres)"""
    out = {}
    for split in ('nominal__', 'lidar_relay_nominal__'):
        keys = sorted(os.path.basename(k)[:-4] for k in glob.glob(os.path.join(P.CACHE_DIR, split + '*.npz')))
        if split == 'nominal__':
            keys = [k for k in keys if k.startswith('nominal__')]
        D = {}
        for k in keys:
            d, _ = per_trial(k)
            for c in d:
                D.setdefault(c, []).append(d[c])
        out[split] = {c: np.concatenate(v) for c, v in D.items()}
    tr, te = out['nominal__'], out['lidar_relay_nominal__']
    w = lambda d: np.degrees(d['alat'] / np.maximum(d['v'], 1.0))      # truth yaw rate, deg/s
    Xk = lambda d: np.c_[w(d), d['v'] ** 2 * w(d)]
    ck, *_ = np.linalg.lstsq(Xk(tr), tr['K'], rcond=None)
    ca, *_ = np.linalg.lstsq(Xk(tr)[:, :1], tr['K'], rcond=None)
    cs, *_ = np.linalg.lstsq(tr['alat'][:, None], tr['Yang'], rcond=None)
    L = ['', '## Slip-aware correction: fit on 6 nominal drives, test on 7 relay-nominal drives', '',
         f"- K rate = a w + b v^2 w: a = {ck[0]:+.4f} (scale), b = {ck[1]:+.6f} s^2/m^2 (understeer); "
         f"scale-only fit a = {ca[0]:+.4f}",
         f"- Y angle = s a_lat: s = {cs[0]:+.3f} deg per m/s^2", '',
         '| test set, abs(a_lat) bin | n | K rms raw / scale-only / scale+understeer (deg/s) | Y angle rms raw / corrected (deg) |',
         '|---|---|---|---|']
    a = np.abs(te['alat'])
    for lo, hi in ((0, 0.5), (0.5, 1.0), (0, 9)):
        m = (a >= lo) & (a < hi)
        r = lambda x: np.sqrt(np.mean(x[m] ** 2))
        L.append(f"| {lo}-{hi if hi < 9 else 'all'} | {m.sum()} | {r(te['K']):.3f} / {r(te['K'] - Xk(te)[:, :1] @ ca):.3f} / "
                 f"{r(te['K'] - Xk(te) @ ck):.3f} | {r(te['Yang']):.2f} / {r(te['Yang'] - cs[0] * te['alat']):.2f} |")
    md = '\n'.join(L) + '\n'
    open(os.path.join(OUT, 'lateral_accel.md'), 'a').write(md)
    print(md)


if __name__ == '__main__':
    main()
    calib()
