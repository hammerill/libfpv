#!/usr/bin/env python3
"""joint_fit.py's left-out scores in detail: every battery flown with the physics the *other*
batteries gave (and the shipped ones), Lava's bins pooled over all of them, and the sideways force
per m/s of airspeed against the accelerometer, which never enters the fit.

  joint_report.py <session> --use VID00033:5,6 ... --fit joint_fit.json [--variance a b c d] [--out FILE.json]

--variance: a third case, the fitted physics with this quad's own four motors.
"""
import argparse
import json
import os
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'scene')]
import locate as L  # noqa: E402
import replay_path as RP  # noqa: E402


def drag_points(boot, F, p, tag):
    """tenths of a second: airspeed and specific force along the body's side and nose, real and simulated"""
    o, win = RP.fly_p(boot, F, p, tag)
    w = np.r_[p['wx'], p['wy'], 0]
    T, A = np.concatenate([f.t for f in boot.flights]), np.concatenate([f.acc for f in boot.flights])
    out = []
    for f, i, j, r0, r1 in win:
        for a in range(i, j - 3, 3):
            m = (T >= f.t[a]) & (T < f.t[a + 3])
            q0 = r0 + int((f.t[a] - f.t[i]) * 1000)
            q1 = min(q0 + 100, r1)
            R, s = Rot.from_quat(f.q[a + 1]).inv(), Rot.from_quat(o[(q0 + q1) // 2, 7:11]).inv()
            out.append(np.r_[R.apply(f.vel[a + 1] - w)[:2], A[m, :2].mean(0) * 9.81, s.apply(o[(q0 + q1) // 2, 4:7] - w)[:2],
                             s.apply((o[q1, 4:7] - o[q0, 4:7]) / ((q1 - q0) / 1000) + [0, 0, 9.81])[:2]])
    return np.array(out)


def slope(x, y):
    G, w = np.c_[x, np.ones(len(x))], np.ones(len(x))
    for _ in range(20):
        c = np.linalg.lstsq(G * w[:, None], y * w, rcond=None)[0]
        r = y - G @ c
        w = 1 / np.sqrt(1 + r * r)
    return round(float(c[0]), 3), round(float(np.std(r) / np.std(x) / np.sqrt(len(x) / 3)), 3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('--use', nargs='+', required=True)
    ap.add_argument('--fit', required=True)
    ap.add_argument('--variance', type=float, nargs=4)
    ap.add_argument('--out')
    a = ap.parse_args()
    fit, boots = json.load(open(a.fit)), L.boots([a.session])
    todo = []
    for u in a.use:
        v, g = u.split(':')
        b = next(b for b in boots if v in b.video['file'])
        F = [RP.Flight(a.session, v, b, int(x)) for x in g.split(',')]
        lo = fit['left_out'][v]
        w0, w1 = (dict(zip(('wx', 'wy'), np.mean(lo[k], 0))) for k in ('wind_before', 'wind_after'))
        todo += [('shipped', v, b, F, {**fit['shipped'], **w0}), ('fitted', v, b, F, {**lo['params'], **w1})]
        if a.variance:
            todo.append(('own motors', v, b, F, {**lo['params'], **w1, 'variance': a.variance}))

    def one(t):
        c, v, b, F, p = t
        tag = f'rep-{v}-{c.split()[0]}'
        return RP.bins(b, F, p, tag), drag_points(b, F, p, tag)
    with ThreadPoolExecutor(6) as ex:
        R = list(ex.map(one, todo))
    cases = list(dict.fromkeys(t[0] for t in todo))
    out = dict(bins={}, drag={})
    for c in cases:
        pool = {}
        for t, (bn, _) in zip(todo, R):
            for r in bn if t[0] == c else []:
                pool.setdefault((r['group'], r['bin'], r['unit']), []).append((r['seconds'], r['real'], r['sim']))
        out['bins'][c] = [dict(group=k[0], bin=k[1], unit=k[2], seconds=round(sum(x[0] for x in q), 1), **{n: round(float(np.average([x[i] for x in q], weights=[x[0] for x in q])), 3)
                                                                                                        for n, i in (('real', 1), ('sim', 2))}) for k, q in pool.items()]
        D = np.concatenate([d for t, (_, d) in zip(todo, R) if t[0] == c])
        out['drag'][c] = {nm: dict(real=slope(D[:, ax], D[:, 2 + ax]), sim=slope(D[:, 4 + ax], D[:, 6 + ax])) for nm, ax in (('sideways', 1), ('forward', 0))}
    off = {c: {(r['group'], r['bin']): (r['sim'] - r['real']) / max(abs(r['real']), 1e-6) * 100 for r in out['bins'][c]} for c in cases}
    print(f"{'':62s}{'real':>9s}" + ''.join(f'{c:>14s}' for c in cases))
    for r in out['bins'][cases[0]]:
        k = r['group'], r['bin']
        print(f"{k[0][:45]:46s}{k[1]:14s}{r['seconds']:6.1f} s {r['real']:9.2f}" + ''.join(f"{off[c][k]:+11.1f} %{'' if abs(off[c][k]) <= 10 else '<'}" for c in cases))
    for c in cases:
        print(c, sum(abs(x) <= 10 for x in off[c].values()), 'of', len(off[c]), 'within 10 %; force per m/s of airspeed:', out['drag'][c])
    if a.out:
        json.dump(out, open(a.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
