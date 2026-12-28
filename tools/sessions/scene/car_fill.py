#!/usr/bin/env python3
"""Closes the gaps car_track.py left: solve the path (car_smooth.py), look for the car again where
it says the quad was, follow it both ways, and again.

  car_fill.py <session> <video substring> --scene DIR --parts car_*.npz [--rounds 4]
      -> <work>/<session>/carobs_<video>.npz (every pose found, by which search) and
         <work>/<session>/flight_<video>.npz (the path, car_smooth.py's frame)

The gyro carries the camera's attitude across a gap to a few degrees, so only the place is looked
for: renders of the car from sampled places are scored against the frame's edges, the best is
refined on the full edges and kept only if it passes the tracker's own test, stricter. A frame
found by several searches that disagree by over 0.15 m is dropped.
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import car_smooth as CS  # noqa: E402
import car_track as CT  # noqa: E402
import locate as L  # noqa: E402
from car_view import rays_c  # noqa: E402
from common import session_work  # noqa: E402

HZ = 30


class Finder:
    """how well the car drawn from a place agrees with the frame's edges, coarse and quick"""

    def __init__(self, T):
        self.T, self.v = T, T.V
        self.us = cv2.resize(T.usable.astype(np.uint8), (360, 240), interpolation=cv2.INTER_NEAREST) > 0
        self.us[:, :5] = False

    @staticmethod
    def grad(g):
        return cv2.Sobel(g, cv2.CV_32F, 1, 0) / 8, cv2.Sobel(g, cv2.CV_32F, 0, 1) / 8

    def look(self, grey):
        g = cv2.GaussianBlur(cv2.resize(grey, (360, 240), interpolation=cv2.INTER_AREA), (0, 0), 1.0)
        x, y = self.grad(g)
        m = np.hypot(x, y)
        on = (m > 7) & self.us
        a = np.mod(np.arctan2(y, x), np.pi)
        self.dt = []
        for b in range(4):      # edges by direction: a car's edge must lie on one that runs its way
            d = np.abs(np.mod(a - b * np.pi / 4 + np.pi / 2, np.pi) - np.pi / 2)
            self.dt.append(cv2.distanceTransform(np.uint8(~(on & (d < np.pi / 6))), cv2.DIST_L2, 3))
        self.dt = np.minimum(np.stack(self.dt), 12.0)

    def score(self, rv, t, wide=False):
        lum, cls, _ = self.v.draw(rv, t, self.T.cam, size=(360, 240))
        car = cls > 0
        if car.sum() < 300:
            return 12.0
        lum = np.where(car, lum, 60).astype(np.float32)    # the land is darker than the paint
        lum[cv2.erode(np.uint8(cls == 2), np.ones((3, 3), np.uint8)) > 0] = 20
        x, y = self.grad(cv2.GaussianBlur(lum, (0, 0), 1.0))
        m = np.hypot(x, y)
        e = (m > 9) & self.us
        n = e.sum()
        if n < 80:
            return 12.0
        b = np.rint(np.mod(np.arctan2(y[e], x[e]), np.pi) / (np.pi / 4)).astype(int) % 4
        ij = np.nonzero(e)
        d = self.dt[b, ij[0], ij[1]]
        if not wide:
            return float(d.mean() + 60.0 / n)
        # from anywhere: a small car far away fits any clutter, so matched edges count, missed ones cost
        return float(-(np.maximum(1 - d / 3, 0) - 0.45 * np.minimum(d / 3, 1)).sum() / 100)

    def search(self, R, c, sc, sr, rng, rounds=6, many=160, wide=False):
        """camera rotation R (car -> camera), place c with standard errors sc (m, 3) and sr (rad)"""
        mu, sd = np.zeros(6), np.r_[np.maximum(sc, 0.08), np.full(3, sr)]
        best = (np.inf, None)
        for i in range(rounds):
            Z = mu + sd * rng.standard_normal((many if i else 2 * many, 6))
            Z[0] = mu
            f = np.empty(len(Z))
            for j, z in enumerate(Z):
                p = c + z[:3]
                if p[1] < 0.05:
                    f[j] = 12.0
                    continue
                Rj = Rot.from_rotvec(z[3:]) * R
                f[j] = self.score(Rj.as_rotvec(), -Rj.apply(p), wide)
            o = np.argsort(f)
            if f[o[0]] < best[0]:
                best = (f[o[0]], Z[o[0]])
            el = Z[o[:max(8, len(Z) // 12)]]
            mu, sd = el.mean(0), el.std(0) * 1.15 + np.r_[np.full(3, 0.004), np.full(3, 0.001)]
        z = best[1]
        if z is None:
            return None
        Rj = Rot.from_rotvec(z[3:]) * R
        return best[0], Rj.as_rotvec(), -Rj.apply(c + z[:3])


    def anywhere(self, grey, R, wc, rng, n=3500, tries=10):
        """the car from the attitude alone (good to a few degrees): places along the picture's rays,
        the best looking ones searched closer, the best fit of the full edges"""
        T = self.T
        self.look(grey)
        uv = np.stack([rng.uniform(0, 720, n), rng.uniform(60, 480, n)], 1)
        d = np.exp(rng.uniform(np.log(0.9), np.log(12), n))
        aim = np.stack([rng.uniform(-0.7, 0.7, n), rng.uniform(0.4, 1.3, n), rng.uniform(-1.8, 1.8, n)], 1)
        P = aim - R.inv().apply(rays_c(T.L, uv) * d[:, None])
        P = P[(P[:, 1] > 0.1) & (P[:, 1] < 12)]
        f = np.array([self.score(R.as_rotvec(), -R.apply(p), True) for p in P])
        pick, res = [], []
        for j in np.argsort(f):
            if all(np.linalg.norm(P[j] - P[q]) > 0.15 + 0.08 * np.linalg.norm(P[j]) for q in pick):
                pick.append(j)
            if len(pick) == tries:
                break
        for j in pick:
            r = self.search(R, P[j], np.full(3, 0.12 + 0.07 * np.linalg.norm(P[j])), np.radians(1.5), rng, rounds=5, many=80, wide=True)
            r = r and T.fit(grey, r[1], r[2], wc, reaches=(10, 6, 4))
            if r:
                res.append(r)
        return max(res, key=lambda r: r[2] * min(r[4], 0.7) / (0.4 + r[3])) if res else None


class Obs:
    """every pose found: frame -> [(search, rv, t, n, px, share, H)]"""

    def __init__(self):
        self.d, self.n = {}, 0

    def add(self, found):
        self.n += 1
        for k, r in found.items():
            self.d.setdefault(k, []).append((self.n,) + tuple(r))

    def agreed(self, k, tol=0.15):
        c = [(CT.centre(o[1], o[2]), o) for o in self.d.get(k, [])]
        if not c:
            return []
        P = np.array([x[0] for x in c])
        close = (np.linalg.norm(P[:, None] - P[None], axis=2) < tol).sum(1)
        i = int(np.argmax(close))
        if len(c) > 1 and close[i] * 2 <= len(c):
            return []
        return [o for p, o in c if np.linalg.norm(p - P[i]) < tol]

    def for_solve(self, lo, hi, pick=None):
        out = []
        for k in sorted(self.d):
            if lo <= k <= hi:
                a = [o for o in self.agreed(k) if pick is None or pick(o[0])]
                out += [(k - lo, o[1], o[2], o[6] / len(a)) for o in a]
        return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('video')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--parts', nargs='*', default=[])
    ap.add_argument('--obs', help='go on from this carobs file')
    ap.add_argument('--rounds', type=int, default=4)
    ap.add_argument('--log', type=int, help='only this blackbox log')
    a = ap.parse_args()
    boot, cam, path, scan = CT.load(os.path.abspath(a.session), a.video, a.scene)
    G, M = CT.Gyro(boot), CT.body2cam(cam)
    O = Obs()
    CS.set_ground(a.scene)
    if a.obs:
        z = np.load(a.obs)
        for s in np.unique(z['src']):
            m = np.flatnonzero(z['src'] == s)
            O.add({int(z['k'][i]): (z['rv'][i], z['t'][i], z['n'][i], z['px'][i], z['share'][i], z['H'][i]) for i in m})
    for p in a.parts:
        z = np.load(p)
        kk = np.rint(z['vt'] * HZ).astype(int)
        # one search = one run from one starting frame
        for w in 'fb':
            ok = np.isfinite(z[f'{w}_rv'][:, 0])
            own = np.searchsorted(z['key_vt'], z['vt'] + (1e-6 if w == 'f' else -1e-6))
            for s in np.unique(own[ok]):
                m = np.flatnonzero(ok & (own == s))
                O.add({int(kk[i]): tuple(z[f'{w}_{c}'][i] for c in ('rv', 't', 'n', 'px', 'share', 'H')) for i in m})
    logs = [(f, int(np.ceil(boot.vt(f.t[0]) * HZ)), int(boot.vt(f.t[-1]) * HZ)) for f in boot.flights]
    logs = [x for x in logs if a.log is None or x[0].log == a.log]
    usable = L.osd_mask(path)
    T = CT.Tracker(cam, usable, scan)
    F = Finder(T)
    rng = np.random.default_rng(0)
    lo_all, hi_all = min(x[1] for x in logs), max(x[2] for x in logs)
    cap = cv2.VideoCapture(path)
    step = int(round(cap.get(cv2.CAP_PROP_FPS) / HZ))
    greys = {}
    for i in range(hi_all * step + 1):
        if not cap.grab():
            break
        if i >= lo_all * step and i % step == 0:
            greys[i // step] = np.uint8(np.clip(CT.grey_of(cap.retrieve()[1]), 0, 255))

    def frames(k):
        return (k / HZ, greys[k].astype(np.float32)) if k in greys else (k / HZ, None)
    t0 = time.time()
    solved = {}
    tried = {}
    for rd in range(a.rounds + 1):
        for f, lo, hi in logs:
            ob = O.for_solve(lo, hi)
            if len(ob) < 20:
                continue
            ks = [o[0] + lo for o in ob]
            lo1, hi1 = max(lo, min(ks) - 2 * HZ), min(hi, max(ks) + 2 * HZ)
            vt = np.arange(lo1, hi1 + 1) / HZ
            ob = O.for_solve(lo1, hi1)
            S = CS.solve(f, boot.vt, vt, ob, M, G.rate)
            # a pose the solve throws out is a false lock: forget its frame
            for i, w in zip(S['obs'], S['rob']):
                if w < 0.35 and i + lo1 in O.d:
                    del O.d[i + lo1]
            S['lo'], S['hi'], S['vt'] = lo1, hi1, vt
            solved[f.log] = (f, S)
            seen = np.array([bool(O.agreed(k)) for k in range(lo1, hi1 + 1)])
            ok = (S['sp'] < 0.15) & (S['sv'] < 0.3)
            print(f'round {rd}, log {f.log}: {lo1 / HZ:.1f}-{hi1 / HZ:.1f} s, car placed in {seen.mean():.0%} of the frames, '
                  f'usable {ok.mean():.0%} ({ok.sum() / HZ:.1f} s); {time.time() - t0:.0f} s', flush=True)
            if rd == a.rounds:
                continue
            # the runs without the car, nearest known frames first
            k = lo1
            runs = []
            while k <= hi1:
                if seen[k - lo1]:
                    k += 1
                    continue
                e = k
                while e < hi1 and not seen[e + 1 - lo1]:
                    e += 1
                if e - k >= 2:
                    runs.append((k, e))
                k = e + 1
            for k0, k1 in runs:
                cand = [k for k in range(k0 + 2, k1 + 1, 6)] or [(k0 + k1) // 2]
                # the ends first, then the middle (long gaps are entered from places found on their own)
                cand.sort(key=lambda k: S['sp'][k - lo1])
                if len(cand) > 8:
                    cand = cand[:3] + cand[-1:2:-max(1, len(cand) // 5)]
                left = 8
                for k in cand:
                    if O.d.get(k) or left == 0 or tried.get(k, 9) <= 0.7 * S['sp'][k - lo1] or k not in greys:
                        continue
                    left -= 1
                    i = k - lo1
                    tried[k] = S['sp'][i]
                    vt_, g = frames(k)
                    wc = M @ G.rate(vt_)
                    rv, t = CS.camera_pose(S, i, G.rate(vt_))
                    R = Rot.from_rotvec(rv)
                    c = CT.centre(rv, t)
                    se = np.sqrt(np.abs(np.diagonal(S['C'][i])))
                    got = None
                    if S['sp'][i] < 0.12:
                        got = T.fit(g, rv, t, wc, reaches=(10, 6, 4))
                    if got is None or got[2] < 60 or got[3] > 1.0 or got[4] < 0.45:
                        F.look(g)
                        # se is along nose, left, up; the model's axes are left, up, nose
                        q = F.search(R, c, np.minimum(1.3 * se[[1, 2, 0]], 2.5), np.radians(1.5) + min(se[6:9].max(), 0.05), rng)
                        got = T.fit(g, q[1], q[2], wc, reaches=(10, 6, 4)) if q and q[0] < 4.5 else None
                        if (got is None or got[2] < 60 or got[3] > 1.0 or got[4] < 0.45) and S['sp'][i] > 0.25:
                            got = F.anywhere(g, R, wc, rng)
                            if got and (got[2] < 100 or got[4] < 0.5):       # nothing vouches for the place: be strict
                                got = None
                    if got is None or got[2] < 60 or got[3] > 1.0 or got[4] < 0.45:
                        continue
                    a0 = CT.follow(T, G, M, frames, k, min(k1 + 8, max(greys)), got[0], got[1])
                    b0 = CT.follow(T, G, M, frames, k, max(k0 - 8, min(greys)), got[0], got[1])
                    fd = {**b0, **a0}
                    if len(fd) < 4:
                        continue
                    # where it reaches known frames it must land on them
                    d = [np.linalg.norm(CT.centre(r[0], r[1]) - CT.centre(o[1], o[2])) for q_, r in fd.items() for o in O.agreed(q_)[:1]]
                    if d and np.median(d) > 0.15:
                        continue
                    O.add(fd)
                    print(f'   {k / HZ:.2f} s: found, followed {min(fd) / HZ:.2f}-{max(fd) / HZ:.2f}' + (f', meets known frames {np.median(d) * 100:.1f} cm off' if d else ''), flush=True)
        # save each round
        sw = session_work(os.path.abspath(a.session))
        name = os.path.splitext(os.path.basename(path))[0].split()[-1]
        al = [(k, o) for k in sorted(O.d) for o in O.d[k]]
        np.savez_compressed(os.path.join(sw, f'carobs_{name}{"" if a.log is None else "_l%d" % a.log}.npz'), k=np.array([k for k, _ in al]), src=np.array([o[0] for _, o in al]),
                            **{c: np.array([o[1 + j] for _, o in al], float) for j, c in enumerate(('rv', 't', 'n', 'px', 'share', 'H'))})
        out = {}
        for lg, (f, S) in solved.items():
            for c in ('vt', 'pos', 'vel', 'sp', 'sv', 'sr', 'ba', 'bg', 'tilt', 'td', 'sc'):
                out[f'l{lg}_{c}'] = S[c]
            out[f'l{lg}_q'] = S['R'].as_quat()
            out[f'l{lg}_M'] = S['M'].as_quat()
            out[f'l{lg}_seen'] = np.isin(np.arange(S['lo'], S['hi'] + 1), S['obs'] + S['lo'])
        np.savez_compressed(os.path.join(sw, f'flight_{name}{"" if a.log is None else "_l%d" % a.log}.npz'), **out)


if __name__ == '__main__':
    main()
