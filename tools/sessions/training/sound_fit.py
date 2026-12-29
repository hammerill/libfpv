#!/usr/bin/env python3
"""Separates the quad's sound from the phone's place on the car's roof (docs/SESSIONS.md).

    sound_fit.py SESSION [--train 5,6,8,9]     reads sound_frames.npz, writes sound_fit.json

Each line and noise band (power, over 1/d^2):
    level + 20 p log10(rpm/27000) + q * load + quad direction(axis) + roof(elevation)  [+ wind, noise only]
load: the current over what this rpm usually draws, in dB. axis: cosine from the rotors' axis
(+1 above the props). roof: the phone lies on the roof, so a quad below its horizon is in shadow;
that and the constant wind floor stay out of the simulator.
"""
import argparse, json, os, sys
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sound_data as S  # noqa: E402

R0 = 27000.0
db = lambda x: 10 * np.log10(np.maximum(x, 1e-16))      # noqa: E731


def basis(v):
    r = np.sqrt((v['rpm'] ** 2).mean(1))
    lr, la = np.log10(r / R0), np.log10(np.maximum(v['amp'], 0.3))
    # the usual current at this rpm, over all logs
    c = np.polyfit(lr, la, 2)
    load = np.clip(20 * (la - np.polyval(c, lr)), -12, 12)
    el, ax = v['el'], v['axis']
    return np.stack([np.ones(len(r)), 20 * lr, load, ax, ax ** 2,
                     np.minimum(el, 0), np.clip(el, 0, 0.3)], 1), c


NAMES = ('level', 'rpm', 'load', 'axis', 'axis2', 'below', 'graze')


def fit_noise(X, d, y, train):
    """robust fit of log power, the floor added in power"""
    use = train & np.isfinite(y)
    A, Y, g = X[use], db(y[use]), -20 * np.log10(d[use])

    def model(p, A, g):
        return db(10 ** ((A @ p[:-1] + g) / 10) + 10 ** (p[-1] / 10))
    prior = np.array([0, 0.02, 0.05, 0.1, 0.1, 0.05, 0.05, 0.02]) * np.sqrt(use.sum()) * 0.1

    def res(p):
        return np.r_[model(p, A, g) - Y, prior * (p - p0) * np.r_[0, np.ones(7)]]
    p0 = np.array([np.median(Y) + 3, 2.0, 0, 0, 0, 0, 0, np.percentile(Y, 5)])
    s = least_squares(res, p0, loss='soft_l1', f_scale=3.0, max_nfev=60)
    return s.x, lambda A, d: model(s.x, A, -20 * np.log10(d))


def fit_line(X, d, a, b, train):
    """the line's power is noisy and can come out negative where the wind hides it: fitted in
    power, each frame weighted by what its background lets it say"""
    use = train & np.isfinite(a) & np.isfinite(b)
    A, y, g, bg = X[use], a[use], 1 / d[use] ** 2, np.maximum(b[use], 1e-12)
    k = [0, 1, 3, 5]                                    # level, rpm, axis, below the roof

    def m(p):
        return 10 ** (np.clip(A[:, k] @ p, -160, 40) / 10) * g
    p = np.array([db(np.array([max(np.median(y / g), 1e-8)]))[0], 3.0, 0, 0])
    for _ in range(6):
        w = 1 / (0.15 * bg + m(p))                      # ~7 bins under the line; its own spread is its power
        s = least_squares(lambda q: np.r_[(m(q) - y) * w, 0.3 * np.r_[0, q[1] - 3, 0.3 * q[2:]]], p, loss='soft_l1', max_nfev=60)
        p = s.x
    J = s.jac[:-4]
    se = np.sqrt(np.diag(np.linalg.pinv(J.T @ J + 1e-9 * np.eye(4))))
    return p, se


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session'); ap.add_argument('--train', default='5,6,8,9')
    a = ap.parse_args()
    v = dict(np.load(os.path.join(S.session_work(a.session), 'sound_frames.npz')))
    tr = np.isin(v['log'], [int(x) for x in a.train.split(',')])
    X, cur = basis(v); d = v['d']
    out = {'r0': R0, 'names': NAMES, 'current': cur.tolist(), 'edges': v['edges'].tolist(), 'lines': {}, 'noise': []}
    print('lines: tone power at 1 m, dB re full scale (se), at 27k rpm')
    for i, k in enumerate(v['orders']):
        p, se = fit_line(X, d, v['line'][:, i], v['bg'][:, i], tr)
        pt, _ = fit_line(X, d, v['line'][:, i], v['bg'][:, i], ~tr)
        out['lines'][int(k)] = dict(level=p[0] + 3.01, rpm=p[1], axis=p[2], below=p[3], se=se.tolist())
        print(f'  order {k:2d}: {p[0] + 3.01:6.1f} ({min(se[0], 99):.1f})  rpm^{p[1]:.2f} ({min(se[1], 9):.2f})  axis {p[2]:+5.1f}  below {p[3]:+5.1f}'
              f'   | held-out logs alone: {pt[0] + 3.01:6.1f} rpm^{pt[1]:.2f}')
    print('noise: dB per 1 Hz at 1 m', NAMES, 'floor; median error on train and held-out logs')
    for i, (lo, hi) in enumerate(zip(v['edges'], v['edges'][1:])):
        p, f = fit_noise(X, d, v['noise'][:, i], tr)
        # one-sided density: |STFT|^2 is the variance spread over SR
        den = p[0] + db(2 / S.SR)
        e = db(v['noise'][:, i]) - f(X, d); ok = np.isfinite(e)
        out['noise'].append(dict(lo=int(lo), hi=int(hi), density=float(den), p=p.tolist()))
        print(f'  {lo:5d}-{hi:5d}: {den:6.1f} ', ' '.join(f'{x:+6.2f}' for x in p[1:]),
              f' train {np.median(e[tr & ok]):+.1f} (|.| {np.median(abs(e[tr & ok])):.1f})',
              ' '.join(f'l{l}:{np.median(e[ok & (v["log"] == l)]):+.1f}' for l in np.unique(v['log'][~tr])))
    json.dump(out, open(os.path.join(S.session_work(a.session), 'sound_fit.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
