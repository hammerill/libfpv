#!/usr/bin/env python3
"""Lava-style training on a flight whose real path is known (docs/SESSIONS.md, "The replay on a
known path"): the real sticks are flown in libfpv, and every second the simulated quad is put back
where the real one was, with its speed and attitude. In between it is on its own, so what it gains
or loses against the real one in that second is the physics.

  replay_path.py score <session> <video> [--log 5 6]              the shipped preset against the flight
  replay_path.py bins  <session> <video> [--params FILE:wind]       Lava's binned comparison
  replay_path.py fit   <session> <video> --train 5 --test 6       drag, rotor drag, thrust and wind

The path is car_smooth.py's (<work>/<session>/flight_<video>_l<log>.npz); only seconds where it is
good to 0.15 m and 0.3 m/s at both ends (and seen by the camera most of the way) count.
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
from common import WORK, session_work  # noqa: E402
from presets import BUILTIN, write_trial  # noqa: E402
from replay import body_rates, boot_input, run_harness  # noqa: E402
import locate as L  # noqa: E402

RUNS = os.path.join(WORK, 'training', 'runs')     # a data folder per tag: runs side by side must not share one
WINDOW = 1.0


class Flight:
    """a log's path, levelled: x = the car's nose (made horizontal), z against gravity"""

    def __init__(self, session, video, boot, lg):
        z = np.load(os.path.join(session_work(os.path.abspath(session)), f'flight_{video}_l{lg}.npz'))
        g = {k: z[f'l{lg}_{k}'] for k in ('vt', 'pos', 'vel', 'q', 'sp', 'sv', 'seen', 'tilt')}
        up = np.r_[g['tilt'], 1.0]
        up /= np.linalg.norm(up)
        lv = Rot.align_vectors([[0, 0, 1.0]], [up])[0]      # the car's frame -> level
        self.lv = lv
        self.log, self.t = lg, boot.fc(g['vt'])
        self.pos, self.vel, self.q = lv.apply(g['pos']), lv.apply(g['vel']), (lv * Rot.from_quat(g['q'])).as_quat()
        for i in range(1, len(self.q)):
            if self.q[i] @ self.q[i - 1] < 0:
                self.q[i] = -self.q[i]
        self.sp, self.sv, self.seen = g['sp'], g['sv'], g['seen']
        self.ok = (self.sp < 0.15) & (self.sv < 0.3)
        # moments where the car's outline doesn't sit on the car (scene/car_outline.py check)
        fn = os.path.join(session_work(os.path.abspath(session)), f'outline_{video}_l{lg}.npz')
        if os.path.exists(fn):
            c = np.load(fn)
            off = c['t'][np.isin(c['verdict'], ('off', 'unsure') if os.environ.get('DROP_UNSURE') else ('off',))]
            # a person's word on single frames (car_outline.py review) wins: they saw the worst frame of each
            # 'off' stretch, so 'fits' clears the stretch
            rev = os.path.join(session, 'outline_review.json')
            rev = json.load(open(rev))['frames'].get(video, {}) if os.path.exists(rev) else {}
            for t in (float(k) for k, v in rev.items() if v == 'fits'):
                run = np.split(off, np.flatnonzero(np.diff(off) > 0.35) + 1)
                off = np.concatenate([[]] + [r for r in run if not len(r) or not r[0] - 0.1 <= t <= r[-1] + 0.1])
            for t in off:
                self.ok &= np.abs(g['vt'] - t) > 0.1
            for t in (float(k) for k, v in rev.items() if v == 'wrong'):
                self.ok &= np.abs(g['vt'] - t) > 0.5

    def windows(self):
        """(start, end) frame indices of the seconds that count"""
        n = int(round(WINDOW * 30))
        out, i = [], 0
        while i + n < len(self.t):
            if self.ok[i] and self.ok[i + n] and self.ok[i:i + n + 1].mean() > 0.9 and self.seen[i:i + n + 1].mean() > 0.6:
                out.append((i, i + n))
                i += n
            else:
                i += 1
        return out


def make_input(boot, flights, wind):
    inp = boot_input(boot.flights)
    ex = np.zeros((len(inp), 7), np.float32)
    inp[:, 14] = 0                           # no other resets than the path's
    inp[:, 15:17] = wind
    t = inp[:, 0].astype(float)
    # float32 seconds are too coarse for this: the rows are 1 ms apart
    win = []
    for f in flights:
        for i, j in f.windows():
            r0, r1 = np.searchsorted(t, f.t[i]), np.searchsorted(t, f.t[j]) - 1
            inp[r0, 10:14] = f.q[i]
            ex[r0, :3], ex[r0, 3:6], ex[r0, 6] = f.pos[i], f.vel[i], 1
            inp[r0:r1 + 1, 6] = 0
            win.append((f, i, j, r0, r1))
    return np.hstack([inp, ex]).astype(np.float32), win


def fly(boot, flights, wind=(0, 0), start_mah=0.0, tag='path', **over):
    bat = dict(over.pop('battery', {}), batCapacityCharged=round(320.0 - start_mah, 1))
    data = os.path.join(RUNS, tag)
    os.makedirs(data, exist_ok=True)
    name = write_trial(data, tag, battery=bat, **over)
    # libfpv boots on the last quad flown, and a bigger pack than 1S at that moment moves Betaflight
    # off this quad's 1S profile (auto_profile_cell_count) for good: boot on the trial quad itself
    quad = f'{BUILTIN["quad"]}-{tag}'
    json.dump(dict(preset=quad, version=1), open(os.path.join(data, 'settings.json'), 'w'))
    inp, win = make_input(boot, flights, wind)
    o = run_harness(inp, data, name, None, free=True)
    diff = open(os.path.join(data, 'eeprom', quad + '.diff.txt')).read()
    if 'restore original profile selection\nprofile 0' not in diff.replace('\r', ''):
        raise RuntimeError(f'run {tag} flew another PID profile than the real quad: delete {data}')
    if win and np.median(np.concatenate([o[r0 + 150:r1, 14:18].mean(1) for *_, r0, r1 in win])) < 5000:
        raise RuntimeError(f'the motors never spun in run {tag}')
    return o, win


def errors(o, win):
    """per second flown: end place and speed errors (level world), in the real quad's own axes too"""
    rows = []
    for f, i, j, r0, r1 in win:
        k = np.arange(i, j + 1)
        rr = np.clip(r0 + np.rint((f.t[k] - f.t[i]) * 1000).astype(int), r0, r1)
        s = o[rr]
        dp, dv = s[:, 1:4] - f.pos[k], s[:, 4:7] - f.vel[k]
        qa = Rot.from_quat(s[:, 7:11]).inv() * Rot.from_quat(f.q[k])
        half = len(k) // 2
        rows.append(dict(log=f.log, t=float(f.t[i]), dp=dp[-1], dv=dv[-1], dvh=dv[half], att=float(np.degrees(qa[-1].magnitude())), v=f.vel[k].mean(0),
                         v0=f.vel[i], v1=f.vel[j], up=Rot.from_quat(f.q[k]).as_matrix()[:, :, 2].mean(0),
                         path=float(np.sum(np.linalg.norm(np.diff(f.pos[k], axis=0), axis=1))),
                         rpm=float(s[:, 14:18].mean()), sp=float(np.hypot(f.sp[i], f.sp[j])), sv=float(np.hypot(f.sv[i], f.sv[j]))))
    return rows


def summary(rows):
    A = {k: np.array([r[k] for r in rows]) for k in ('dp', 'dv', 'v', 'att', 'path', 'v0', 'v1')}
    h = np.linalg.norm(A['dp'], axis=1)
    real = np.linalg.norm(A['v1'] - A['v0'], axis=1)
    return dict(n=len(rows), drift=round(float(np.median(h)), 3), drift90=round(float(np.percentile(h, 90)), 3), dv=round(float(np.median(np.linalg.norm(A['dv'], axis=1))), 3),
                up=round(float(np.median(A['dp'][:, 2])), 3), up_v=round(float(np.median(A['dv'][:, 2])), 3), att=round(float(np.median(A['att'])), 1),
                flown=round(float(np.median(A['path'])), 2), real_dv=round(float(np.median(real)), 2))


def start_of(boot):
    return json.load(open(os.path.join(WORK, 'training', 'train.json')))['start_mah'].get(f'{boot.session}/b{boot.boot}', 0.0)


def residuals(rows):
    """per second: speed off at the middle and the end, place off at the end, over what the path itself is worth"""
    return np.concatenate([np.r_[r['dvh'] / 0.4, r['dv'] / 0.5, r['dp'] / 0.3] for r in rows])


FREE = dict(cd=(1.2, 0.3), rd=(1.0, 0.4), wx=(0.0, 1.5), wy=(0.0, 1.5), kz=(0.1506, 0.004))    # start, step


def fly_p(boot, F, p, tag):
    """p: cd frameDragConstant, rd rotorDragFactor, wx/wy the wind (level car frame, m/s), kz the prop's static
    thrust; and if given kq its torque factor, pe electronicsPower, variance each motor's kV against the preset's"""
    quad, prop = {}, {}
    if 'pe' in p:
        quad['electronicsPower'] = p['pe']
    if 'variance' in p:
        quad['motorVariance'] = dict(zip('xyzw', p['variance']))
    if 'kq' in p:
        prop['propTorqueFactor'] = p['kq']
    return fly(boot, F, wind=(p['wx'], p['wy']), start_mah=start_of(boot), tag=tag, quad=dict(quad, frameDragConstant=p['cd'], rotorDragFactor=p['rd']),
               propeller=dict(prop, propThrustFactor=dict(x=0.0, y=0.0, z=p['kz'])))


def fit(boot, F, free, fixed=None, rounds=7, jobs=4, verbose=True, only=None):
    """Gauss-Newton on the real physics parameters, robust; `only` picks the seconds used"""
    p = {k: v[0] for k, v in FREE.items()}
    p.update(fixed or {})

    def run(q, tag):
        rows = errors(*fly_p(boot, F, q, tag))
        return residuals([r for i, r in enumerate(rows) if only is None or only(i)])

    def cost(r):
        return float(np.sum(2 * (np.sqrt(1 + r * r) - 1)))
    r = run(p, 'fit-0')
    c = cost(r)
    J = None
    for it in range(rounds):
        with ThreadPoolExecutor(jobs) as ex:
            R = list(ex.map(lambda k: run({**p, k: p[k] + FREE[k][1]}, f'fit-{k}'), free))
        J = np.stack([(x - r) / FREE[k][1] for x, k in zip(R, free)], 1)
        w = 1 / np.sqrt(1 + r * r)
        H = (J * w[:, None]).T @ J
        d = -np.linalg.solve(H + 1e-3 * np.diag(np.diag(H)), (J * w[:, None]).T @ r)
        best = None
        for s in (1.0, 0.5, 0.2):
            q = {**p, **{k: p[k] + s * float(x) for k, x in zip(free, d)}}
            q['cd'], q['rd'] = max(q['cd'], 0.0), max(q['rd'], 0.0)
            r1 = run(q, 'fit-0')
            if cost(r1) < c:
                best = q, r1, cost(r1)
                break
        if best is None:
            break
        done = c - best[2] < 2e-3 * c
        p, r, c = best
        if verbose:
            print('  ', it, {k: round(v, 4) for k, v in p.items()}, 'cost %.1f' % c, flush=True)
        if done:
            break
    w = 1 / np.sqrt(1 + r * r)
    C = np.linalg.inv((J * w[:, None]).T @ J) * float(np.sum(w * r * r) / (len(r) / 3))     # a second's numbers are not independent
    return p, dict(zip(free, np.sqrt(np.diag(C))))


def bins(boot, F, p, tag='bins'):
    """Lava's comparison: means per bin of the real quad and the simulated one over the same seconds,
    a bin passing within 10 %. Returns rows (group, bin, unit, seconds, real, sim)"""
    o, win = fly_p(boot, F, p, tag)
    gs, _ = body_rates(o)
    fl = boot.flights
    T = np.concatenate([f.t for f in fl])
    col = {k: np.concatenate([getattr(f, k) for f in fl]) for k in ('rpm', 'gyro', 'sp', 'rc', 'vbat', 'amp')}
    A = {k: [] for k in ('thr', 'sp', 'rpm_r', 'rpm_s', 'g_r', 'g_s', 'v_r', 'v_s', 'a_r', 'a_s', 'log')}
    W = []                                    # tenth-of-a-second pieces of the path: speed changes
    for f, i, j, r0, r1 in win:
        rr = np.arange(r0, r1, 5)
        tt = f.t[i] + (rr - r0) / 1000
        k = np.clip(np.searchsorted(T, tt), 0, len(T) - 1)
        A['thr'].append(col['rc'][k, 3]); A['sp'].append(col['sp'][k, :3])
        A['rpm_r'].append(col['rpm'][k].mean(1)); A['rpm_s'].append(o[rr, 14:18].mean(1))
        A['g_r'].append(col['gyro'][k]); A['g_s'].append(gs[rr])
        A['v_r'].append(col['vbat'][k]); A['v_s'].append(o[rr, 26]); A['a_r'].append(col['amp'][k]); A['a_s'].append(o[rr, 27])
        A['log'].append(np.full(len(rr), f.log))
        for a in range(i, j - 9, 10):                              # thirds of a second
            q0, q1 = r0 + int((f.t[a] - f.t[i]) * 1000), min(r0 + int((f.t[a + 10] - f.t[i]) * 1000), r1)
            up = Rot.from_quat(f.q[a:a + 11]).as_matrix()[:, :, 2].mean(0)
            h = up[:2] / max(np.linalg.norm(up[:2]), 1e-6)
            m = (T >= f.t[a]) & (T < f.t[a + 10])
            dt = f.t[a + 10] - f.t[a]
            W.append((np.degrees(np.arccos(np.clip(up[2], -1, 1))), col['rc'][m, 3].mean(), (f.vel[a + 10] - f.vel[a])[:2] @ h / dt, (o[q1, 4:7] - o[q0, 4:7])[:2] @ h / dt,
                      (f.vel[a + 10] - f.vel[a])[2] / dt, (o[q1, 6] - o[q0, 6]) / dt))
    A = {k: np.concatenate(v) for k, v in A.items()}
    W = np.array(W)
    out = []

    def add(g, b, unit, sec, r, s):
        if sec >= 1.0:
            out.append(dict(group=g, bin=b, unit=unit, seconds=round(float(sec), 1), real=round(float(r), 2), sim=round(float(s), 2)))
    for a, b in ((1000, 1250), (1250, 1350), (1350, 1450), (1450, 1600), (1600, 2001)):
        m = (A['thr'] >= a) & (A['thr'] < b)
        if m.any():
            nm = f'{(a - 1000) // 10}-{(b - 1000) // 10} %'
            add('motor rpm by throttle', nm, 'rpm', m.sum() / 200, A['rpm_r'][m].mean(), A['rpm_s'][m].mean())
            add('current by throttle', nm, 'A', m.sum() / 200, A['a_r'][m].mean(), A['a_s'][m].mean())
            add('voltage by throttle', nm, 'V', m.sum() / 200, A['v_r'][m].mean(), A['v_s'][m].mean())
    for ax, nm in enumerate(('roll', 'pitch', 'yaw')):
        for a, b in ((40, 100), (100, 200), (200, 400), (400, 900)):
            m = (np.abs(A['sp'][:, ax]) >= a) & (np.abs(A['sp'][:, ax]) < b)
            if m.any():
                sg = np.sign(A['sp'][m, ax])
                add(f'{nm} rate by asked rate', f'{a}-{b} deg/s', 'deg/s', m.sum() / 200, (A['g_r'][m, ax] * sg).mean(), (A['g_s'][m, ax] * sg).mean())
    for a, b in ((5, 15), (15, 25), (25, 35), (35, 60)):
        m = (W[:, 0] >= a) & (W[:, 0] < b)
        if m.any():
            add('sideways acceleration by tilt', f'{a}-{b} deg', 'm/s2', m.sum() / 3, W[m, 2].mean(), W[m, 3].mean())
    for a, b in ((1000, 1250), (1250, 1350), (1350, 1450), (1450, 1600), (1600, 2001)):
        m = (W[:, 1] >= a) & (W[:, 1] < b)
        if m.any():
            add('thrust (upward, gravity added back) by throttle', f'{(a - 1000) // 10}-{(b - 1000) // 10} %', 'm/s2', m.sum() / 3, W[m, 4].mean() + 9.81, W[m, 5].mean() + 9.81)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['score', 'fit', 'bins'])
    ap.add_argument('session')
    ap.add_argument('video')
    ap.add_argument('--log', type=int, nargs='+', default=[5, 6])
    ap.add_argument('--train', type=int, nargs='+', default=[5])
    ap.add_argument('--test', type=int, nargs='+', default=[6])
    ap.add_argument('--free', nargs='+', default=['cd', 'rd', 'wx', 'wy', 'kz'])
    ap.add_argument('--params', help='FILE:key, a set of an earlier fit --out')
    ap.add_argument('--out')
    a = ap.parse_args()
    boot = next(b for b in L.boots([a.session]) if a.video in b.video['file'])
    logs = a.log if a.cmd != 'fit' else a.train + a.test
    F = {lg: Flight(a.session, a.video, boot, lg) for lg in logs}

    def score(p, tag):
        rows = errors(*fly_p(boot, list(F.values()), p, tag))
        for lg in logs:
            print(f'   log {lg}:', summary([r for r in rows if r['log'] == lg]), flush=True)
        return rows
    p0 = {k: v[0] for k, v in FREE.items()}
    if a.params:
        fn, key = a.params.rsplit(':', 1)
        p0 = json.load(open(fn))[key]
    if a.cmd == 'bins':
        R = bins(boot, list(F.values()), p0)
        for r in R:
            e = (r['sim'] - r['real']) / max(abs(r['real']), 1e-6) * 100
            print(f"{r['group']:48s} {r['bin']:14s} {r['seconds']:5.1f} s  real {r['real']:9.2f}  sim {r['sim']:9.2f}  {e:+6.1f} % {'' if abs(e) <= 10 else '<<'}")
        if a.out:
            json.dump(R, open(a.out, 'w'), indent=1)
        return
    print('as shipped, still air')
    score(p0, 'path')
    if a.cmd == 'score':
        return
    Tr = [F[lg] for lg in a.train]
    print('wind alone')
    pw, ew = fit(boot, Tr, ['wx', 'wy'])
    print('  +-', {k: round(v, 3) for k, v in ew.items()})
    score(pw, 'wind')
    print('fitted:', a.free)
    pf, ef = fit(boot, Tr, a.free, fixed={'wx': pw['wx'], 'wy': pw['wy']})
    print('  +-', {k: round(v, 3) for k, v in ef.items()})
    score(pf, 'fitted')
    if a.out:
        json.dump(dict(shipped=p0, wind=pw, wind_se=ew, fitted=pf, fitted_se=ef, train=a.train, test=a.test), open(a.out, 'w'), indent=1)


if __name__ == '__main__':
    main()
