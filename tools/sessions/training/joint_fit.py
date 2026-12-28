#!/usr/bin/env python3
"""One set of physics for several batteries whose real path is known (replay_path.py's replay):
frame drag, rotor drag, thrust and prop torque shared by all, one wind per battery, each pack's own
starting charge. Scored on the path together with the motors' rpm and the current, so torque can't
be bought with thrust.

  joint_fit.py <session> --use VID00033:5,6 VID00034:8,9 ... [--free cd rd kz kq] [--out FILE.json]

Then every battery is left out in turn: the others give the physics, the left-out one only its wind
(each half of its seconds is scored with the wind of the other half, for the shipped physics too),
and its drift, rpm and current are compared with the shipped preset's.
"""
import argparse
import json
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'scene')]
import locate as L  # noqa: E402
import replay_path as RP  # noqa: E402

SHARED = dict(cd=(1.2, 0.25), rd=(1.0, 0.3), kz=(0.1506, 0.004), kq=(0.00493, 0.0003), pe=(3.9, 0.6))   # start, step
WIND = 1.0                                                      # step, m/s


class Battery:
    def __init__(self, session, video, logs, boots):
        self.name, self.boot = video, next(b for b in boots if video in b.video['file'])
        self.F = [RP.Flight(session, video, self.boot, lg) for lg in logs]
        self.real = None
        self.cache = {}

    def run(self, p, wind, tag):
        """a row per second flown: replay_path.errors' plus mean rpm and current, real and simulated"""
        key = tuple(round(float(p[k]), 7) for k in SHARED) + tuple(np.round(wind, 5))
        if key in self.cache:
            return self.cache[key]
        o, win = RP.fly(self.boot, self.F, wind=tuple(wind), start_mah=RP.start_of(self.boot), tag=f'joint-{self.name}-{tag}',
                        quad=dict(frameDragConstant=float(p['cd']), rotorDragFactor=float(p['rd']), electronicsPower=float(p['pe'])),
                        propeller=dict(propThrustFactor=dict(x=0.0, y=0.0, z=float(p['kz'])), propTorqueFactor=float(p['kq'])))
        rows = RP.errors(o, win)
        if self.real is None:
            fl = self.boot.flights
            T, rpm, amp = (np.concatenate([getattr(f, k) for f in fl]) for k in ('t', 'rpm', 'amp'))
            real = []
            for f, i, j, r0, r1 in win:
                m = (T >= f.t[i] + 0.15) & (T < f.t[j])            # the motors start each second at rest rpm
                real.append((rpm[m].mean(), amp[m].mean()))
            self.real = real                                       # whole at once: runs share it
        for r, w, (rr, ra) in zip(rows, win, self.real):
            s = o[w[3] + 150:w[4]]
            r.update(rpm_s=float(s[:, 14:18].mean()), amp_s=float(s[:, 27].mean()), rpm_r=float(rr), amp_r=float(ra))
        self.cache[key] = rows
        return rows


def resid(rows):
    """(seconds, 11): the path as replay_path.residuals, then rpm and current"""
    return np.array([np.r_[r['dvh'] / 0.4, r['dv'] / 0.5, r['dp'] / 0.3, (r['rpm_s'] - r['rpm_r']) / 1200, (r['amp_s'] - r['amp_r']) / 0.3] for r in rows])


def robust(r):
    return 1 / np.sqrt(1 + r * r)


def cost(r):
    return float(np.sum(2 * (np.sqrt(1 + r * r) - 1)))


class Joint:
    def __init__(self, bats, free, jobs):
        self.B, self.free, self.jobs = bats, free, jobs

    def linear(self, p, W):
        """every battery's residuals at (p, its wind) and their slopes, runs side by side"""
        todo = []
        for b in self.B:
            todo.append((b, 'r', p, W[b.name]))
            todo += [(b, k, {**p, k: p[k] + SHARED[k][1]}, W[b.name]) for k in self.free]
            todo += [(b, f'w{a}', p, W[b.name] + WIND * np.eye(2)[a]) for a in (0, 1)]
        with ThreadPoolExecutor(self.jobs) as ex:
            R = list(ex.map(lambda a: resid(a[0].run(a[2], a[3], a[1])), todo))
        out, n = {}, len(self.free) + 3
        for i, b in enumerate(self.B):
            r, *d = R[i * n:(i + 1) * n]
            st = [SHARED[k][1] for k in self.free] + [WIND, WIND]
            out[b.name] = r, np.stack([(x - r) / s for x, s in zip(d, st)], -1)
        return out

    def solve(self, lin, names, rounds=30):
        """robust least squares on the slopes: change of the shared values, of each wind, and the errors"""
        ns = len(self.free)
        d = np.zeros(ns + 2 * len(names))
        scale = np.r_[[SHARED[k][1] for k in self.free], np.ones(2 * len(names))]
        for _ in range(rounds):
            H, g, s2, n = np.zeros((len(d),) * 2), np.zeros(len(d)), 0.0, 0
            for i, nm in enumerate(names):
                r, J = lin[nm]
                ix = np.r_[np.arange(ns), ns + 2 * i, ns + 2 * i + 1]
                e = (r + J @ d[ix]).ravel()
                w, j = robust(e), J.reshape(-1, J.shape[-1])
                H[np.ix_(ix, ix)] += (j * w[:, None]).T @ j
                g[ix] += (j * w[:, None]).T @ e
                s2 += float(np.sum(w * e * e))
                n += len(r) * 4                                    # a second's 11 numbers aren't independent
            step = -np.linalg.solve(H * np.outer(scale, scale) + 1e-9 * np.eye(len(d)), g * scale) * scale
            d += step
            if np.all(np.abs(step) < 1e-4 * scale):
                break
        return d, np.sqrt(np.diag(np.linalg.inv(H)) * s2 / n)


def score(rows):
    h = np.array([np.linalg.norm(r['dp']) for r in rows])
    g = {k: np.array([r[k] for r in rows]) for k in ('rpm_s', 'rpm_r', 'amp_s', 'amp_r')}
    return dict(n=len(rows), drift=round(float(np.median(h)), 3), drift90=round(float(np.percentile(h, 90)), 3),
                dv=round(float(np.median([np.linalg.norm(r['dv']) for r in rows])), 3), up=round(float(np.median([r['dp'][2] for r in rows])), 3),
                rpm=round(float((g['rpm_s'] / g['rpm_r']).mean() * 100 - 100), 1), amp=round(float(g['amp_s'].mean() / g['amp_r'].mean() * 100 - 100), 1))


def crossed(J, b, p, tag):
    """the battery's rows with each half flown in the wind the other half gives (blocks of 5 s)"""
    solo = Joint([b], [], J.jobs)
    half = None
    W = [np.zeros(2), np.zeros(2)]
    for _ in range(2):
        new = []
        for h in (0, 1):
            r, d = solo.linear(p, {b.name: W[h]})[b.name]
            half = (np.arange(len(r)) // 5) % 2
            new.append(W[h] + solo.solve({b.name: (r[half != h], d[half != h])}, [b.name])[0])
        W = new
    with ThreadPoolExecutor(2) as ex:
        A = list(ex.map(lambda h: b.run(p, W[h], f'x{h}'), (0, 1)))
    return [A[h][i] for i, h in enumerate(half)], W


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('--use', nargs='+', required=True)
    ap.add_argument('--free', nargs='+', default=['cd', 'rd', 'kz', 'kq'])
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--out')
    a = ap.parse_args()
    t0, boots = time.time(), L.boots([a.session])
    B = [Battery(a.session, v, [int(x) for x in g.split(',')], boots) for v, g in (u.split(':') for u in a.use)]
    names, ns = [b.name for b in B], len(a.free)
    J = Joint(B, a.free, a.jobs)
    shipped = {k: v[0] for k, v in SHARED.items()}

    def fit(names, p, W, rounds):
        sub = Joint([b for b in B if b.name in names], a.free, a.jobs)
        for it in range(rounds):
            lin = sub.linear(p, W)
            d, se = sub.solve(lin, names)
            p = {**p, **{k: max(p[k] + float(x), 0.0) for k, x in zip(a.free, d)}}
            W = {**W, **{nm: W[nm] + d[ns + 2 * i:ns + 2 * i + 2] for i, nm in enumerate(names)}}
        return p, W, dict(zip(a.free, se[:ns])), se[ns:]

    p, W, se, sw = fit(names, shipped, {n: np.zeros(2) for n in names}, a.rounds)
    show = lambda q: ' '.join(f'{k} {q[k]:.4g}' for k in a.free)  # noqa: E731
    print(f'all batteries: {show(p)}\n           +- {show(se)}\n  winds', {k: np.round(v, 2).tolist() for k, v in W.items()}, '%.0f s' % (time.time() - t0), flush=True)
    out = dict(shipped=shipped, fitted=p, se={k: float(v) for k, v in se.items()}, wind={k: v.tolist() for k, v in W.items()}, left_out={})
    if len(B) > 1:
        lin = J.linear(p, W)                                     # near enough to every left-out answer
        for b in B:
            rest = [n for n in names if n != b.name]
            d, s1 = J.solve({n: lin[n] for n in rest}, rest)
            q = {**p, **{k: max(p[k] + float(x), 0.0) for k, x in zip(a.free, d)}}
            r0, w0 = crossed(J, b, shipped, 's')
            r1, w1 = crossed(J, b, q, 'f')
            out['left_out'][b.name] = dict(params=q, se={k: float(x) for k, x in zip(a.free, s1)}, before=score(r0), after=score(r1),
                                           wind_before=np.array(w0).tolist(), wind_after=np.array(w1).tolist())
            print(f'left out {b.name}: {show(q)}\n   shipped {score(r0)}\n   fitted  {score(r1)}  {time.time() - t0:.0f} s', flush=True)
    if a.out:
        json.dump(out, open(a.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
