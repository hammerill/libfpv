#!/usr/bin/env python3
"""Follows the pilot's car through a battery's DVR: the camera's place at every frame.

  car_track.py track <session> <video substring> [--hz 30]   -> <work>/<session>/car_<video>.npz

Starts at every frame with points read by eye (<session>/car_points.json, solved by
car_solve.py) and goes both ways to the next one, the gyro predicting the turn and the
last speed the move; car_view.CarView.edges then fits the drawn car to the picture. Where the
way forward and the way back meet they were found from different frames: `gap` holds how far
apart they are, in metres. docs/SESSIONS.md "Points on the car".
"""
import argparse
import json
import os
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import locate as L  # noqa: E402
from car_points import brighten  # noqa: E402
from car_view import CarView, lens, project_c  # noqa: E402
from common import session_work  # noqa: E402
from fpv_view import cam_basis  # noqa: E402


def grey_of(frame):
    return cv2.cvtColor(brighten(frame), cv2.COLOR_BGR2GRAY).astype(np.float32)


def body2cam(cam):
    """body (forward, left, up) -> camera (right, down, forward), with the measured mount"""
    return cam_basis([0, 0, 0, 1], cam)[:, [1, 2, 0]].T


def jac_lm(L_, X, uv, nn, wt, rv, t, wc, scan, iters=8, prior=None):
    """the pose that puts the car's points X on the edges found (uv, along nn); robust"""
    R0 = Rot.from_rotvec(rv)
    t = np.array(t, float)
    dt = ((uv[:, 1] / 480 - 0.5) * scan)[:, None]
    lam = 1e-3

    def err(R, t):
        Y = R.apply(X) + t
        Y = Y - np.cross(wc, Y) * dt
        return ((project_c(L_, Y) - uv) * nn).sum(1), Y

    def cost(e, d):
        c = (wt * 2 * (np.sqrt(1 + e * e) - 1)).sum()
        return c if prior is None else c + (prior * d * d).sum()
    d_all = np.zeros(6)
    e, Y = err(R0, t)
    c = cost(e, d_all)
    H = np.eye(6)
    for _ in range(iters):
        # numeric derivative of the projection at each point, then the chain rule
        h = 1e-4
        G = np.stack([((project_c(L_, Y + h * a) - project_c(L_, Y - h * a)) * nn).sum(1) for a in np.eye(3)], 1) / (2 * h)
        RX = Y - t
        J = np.hstack([np.cross(RX, G), G])   # a turn about the camera's axes, a move
        w = wt / np.sqrt(1 + e * e)
        H = (J * w[:, None]).T @ J
        g = (J * w[:, None]).T @ e
        if prior is not None:
            H = H + np.diag(prior)
            g = g + prior * d_all
        ok = False
        for _ in range(5):
            d = -np.linalg.solve(H + lam * np.diag(np.diag(H)), g)
            R1, t1 = Rot.from_rotvec(d[:3]) * R0, t + d[3:]
            e1, Y1 = err(R1, t1)
            c1 = cost(e1, d_all + d)
            if c1 < c:
                ok = True
                break
            lam *= 10
        if not ok:
            break
        R0, t, e, Y, d_all = R1, t1, e1, Y1, d_all + d
        done = c - c1 < 1e-4 * c
        c, lam = c1, max(lam * 0.2, 1e-7)
        if done:
            break
    return R0.as_rotvec(), t, e, H


class Tracker:
    def __init__(self, cam, usable, scan):
        self.V, self.cam, self.usable, self.scan, self.L = CarView(), cam, usable, scan, lens(cam)

    def fit(self, grey, rv, t, wc, reaches=(8, 4)):
        """(rotation vector, translation, edges found, median px, share of the drawn edges found, 6x6 information)"""
        for r in reaches:
            X, uv, nn, wt, off, drawn = self.V.edges(grey, self.usable, rv, t, self.cam, self.scan, wc, reach=r)
            if len(X) < 25:
                return None
            rv, t, e, H = jac_lm(self.L, X, uv, nn, wt, rv, t, wc, self.scan)
        a = np.abs(e)
        good = a < 2.5
        # the shift between the last two rounds is small when it has settled
        return rv, t, int(good.sum()), float(np.median(a)), float(good.sum() / max(drawn, 1)), H


class Anchor:
    """a placed frame's corners on the car, with their 3D points: optical flow carries them on"""

    def __init__(self, T, grey, rv, t, wc):
        lum, cls, xyz = T.V.draw(rv, t, T.cam, T.scan, wc)
        k = T.V.w // 720
        c = cls[::k, ::k]
        body = cv2.erode(((c == 1) | (c == 3)).astype(np.uint8), np.ones((7, 7), np.uint8))
        self.g8 = np.uint8(np.clip(grey, 0, 255))
        m = body * (T.usable > 0).astype(np.uint8)
        m[:, :10] = 0
        p = cv2.goodFeaturesToTrack(self.g8, 250, 0.004, 6, mask=m * 255, blockSize=5)
        self.p = np.zeros((0, 2), np.float32) if p is None else p.reshape(-1, 2)
        ij = np.clip(np.rint((self.p + 0.5) * k - 0.5).astype(int), 0, [T.V.w - 1, T.V.h - 1])
        self.X = xyz[ij[:, 1], ij[:, 0]].astype(float)

    def carry(self, T, grey, rv, t, wc):
        """the pose at a later frame, from the predicted one; None when too few points follow"""
        if len(self.p) < 12:
            return None
        g8 = np.uint8(np.clip(grey, 0, 255))
        q0 = project_c(T.L, Rot.from_rotvec(rv).apply(self.X) + t).astype(np.float32)
        kw = dict(winSize=(17, 17), maxLevel=3, flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        q, st, _ = cv2.calcOpticalFlowPyrLK(self.g8, g8, self.p[:, None], q0[:, None].copy(), **kw)
        b, st2, _ = cv2.calcOpticalFlowPyrLK(g8, self.g8, q, self.p[:, None].copy(), **kw)
        q, b = q[:, 0], b[:, 0]
        ok = (st[:, 0] > 0) & (st2[:, 0] > 0) & (np.linalg.norm(b - self.p, axis=1) < 0.8)
        ok &= (q[:, 0] > 8) & (q[:, 0] < 712) & (q[:, 1] > 2) & (q[:, 1] < 478)
        i = np.rint(np.clip(q, 0, [719, 479])).astype(int)
        ok &= T.usable[i[:, 1], i[:, 0]] > 0
        if ok.sum() < 10:
            return None
        X, q = self.X[ok], q[ok].astype(float)
        n = len(X)
        nn = np.r_[np.tile([1.0, 0.0], (n, 1)), np.tile([0.0, 1.0], (n, 1))]
        for _ in range(2):
            rv, t, e, H = jac_lm(T.L, np.r_[X, X], np.r_[q, q], nn, np.ones(2 * n), rv, t, wc, T.scan, iters=15)
        good = np.hypot(e[:n], e[n:]) < 3
        return (rv, t) if good.sum() >= 10 and good.mean() > 0.4 else None


def centre(rv, t):
    return -Rot.from_rotvec(rv).inv().apply(t)


def follow(T, B, M, frames, k0, k1, rv, t, log=None):
    """from frame k0 (pose known) towards k1; {k: (rv, t, n, px, share, H)}, stopping when lost"""
    step = 1 if k1 >= k0 else -1
    out = {}
    vt0, g0 = frames(k0)
    w0 = M @ B.rate(vt0)
    r = T.fit(g0, rv, t, w0, reaches=(6, 4))
    if r is None:
        return out
    out[k0] = r
    v, prev, good = np.zeros(3), (vt0, r), (vt0, r)
    A = Anchor(T, g0, r[0], r[1], w0)
    bad = 0
    for k in range(k0 + step, k1 + step, step):
        vt, g = frames(k)
        if g is None:
            break
        dt = vt - prev[0]
        # the gyro turns the camera, the last speed moves it
        dq = B.turn(prev[0], vt)            # the body's turn, in its own axes
        Rc = Rot.from_matrix(M) * dq.inv() * Rot.from_matrix(M.T) * Rot.from_rotvec(prev[1][0])
        c = centre(prev[1][0], prev[1][1]) + v * dt
        rv, t = Rc.as_rotvec(), -Rc.apply(c)
        wc = M @ B.rate(vt)
        s0 = A.carry(T, g, rv, t, wc)
        r = T.fit(g, *(s0 or (rv, t)), wc, reaches=(5, 4) if s0 else (9, 5, 4))
        ok = r is not None and r[2] >= 45 and r[3] < 1.3 and r[4] > 0.3
        if ok:
            c1 = centre(r[0], r[1])
            gone = abs(vt - good[0])
            turn = np.degrees((Rot.from_rotvec(r[0]) * Rc.inv()).magnitude())
            ok = np.linalg.norm(c1 - centre(*good[1][:2])) < 0.1 + 12 * gone and turn < 4 + 2 * bad
        if not ok:
            bad += 1
            if log is not None:
                log.append((round(vt, 2), None if r is None else (r[2], round(r[3], 2), round(r[4], 2),
                                                                 round(float(np.linalg.norm(centre(r[0], r[1]) - c)), 2))))
            if bad > 15:
                break
            prev = (vt, (rv, t) + tuple([None] * 4))     # coast on the gyro and the last speed
            continue
        v1 = (centre(r[0], r[1]) - centre(*good[1][:2])) / (vt - good[0])
        v = v1 if k == k0 + step else 0.5 * v + 0.5 * v1
        bad = 0
        out[k] = r
        prev = good = (vt, r)
        A = Anchor(T, g, r[0], r[1], wc)
    return out


class Gyro:
    """a battery's logged turn rate on the video's clock"""

    def __init__(self, boot):
        self.b = boot
        self.t = np.concatenate([boot.vt(f.t) for f in boot.flights])
        self.w = np.radians(np.concatenate([f.gyro for f in boot.flights]))
        self.lim = [(boot.vt(f.t[0]), boot.vt(f.t[-1])) for f in boot.flights]

    def rate(self, vt):
        m = (self.t > vt - 0.006) & (self.t < vt + 0.006)
        return self.w[m].mean(0) if m.any() else np.zeros(3)

    def turn(self, a, b):
        lo, hi = min(a, b), max(a, b)
        n = max(2, int(round((hi - lo) / 0.002)))
        ts = lo + (np.arange(n) + 0.5) * (hi - lo) / n
        q = Rot.identity()
        for x in np.stack([np.interp(ts, self.t, self.w[:, i]) for i in range(3)], 1):
            q = q * Rot.from_rotvec(x * (hi - lo) / n)
        return q if b >= a else q.inv()


def load(session, video, scene):
    boot = next(b for b in L.boots([session]) if video in b.video['file'])
    cam = L.load_camera(scene)
    path = os.path.join(session, boot.video['file'])
    j = json.load(open(os.path.join(scene, 'camera.json')))
    return boot, cam, path, j.get('row_scan_ms', 0) * 1e-3


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['track'])
    ap.add_argument('session')
    ap.add_argument('video')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--keys', required=True, help='car_solve.py\'s npz: t, video, rv, tv')
    ap.add_argument('--hz', type=float, default=30)
    ap.add_argument('--part', default='', help='suffix of the output, to run spans side by side')
    ap.add_argument('--verbose', action='store_true')
    ap.add_argument('--span', type=float, nargs=2)
    a = ap.parse_args()
    boot, cam, path, scan = load(os.path.abspath(a.session), a.video, a.scene)
    usable = L.osd_mask(path)
    G, M = Gyro(boot), body2cam(cam)
    K = np.load(a.keys)
    mine = np.array([v == os.path.basename(path) for v in K['video']]) if 'video' in K else np.ones(len(K['t']), bool)
    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS)
    step = max(1, int(round(fps / a.hz)))
    lo, hi = a.span or (G.lim[0][0], G.lim[-1][1])
    f0, f1 = int(lo * fps), int(hi * fps)
    greys = {}
    for i in range(f1 + 1):         # straight through: seeking this codec isn't exact
        if not cap.grab():
            break
        if i >= f0 and (i - f0) % step == 0:
            greys[(i - f0) // step] = (i / fps, np.uint8(np.clip(grey_of(cap.retrieve()[1]), 0, 255)))
    n = max(greys) + 1
    print(f'{n} frames, {fps:.3f} fps / {step}', flush=True)

    def frames(k):
        return (greys[k][0], greys[k][1].astype(np.float32)) if k in greys else (None, None)
    T = Tracker(cam, usable, scan)
    ks = [(int(np.argmin([abs(greys[k][0] - t) for k in range(n)])), rv, tv) for t, rv, tv in zip(K['t'][mine], K['rv'][mine], K['tv'][mine]) if lo <= t <= hi]
    ks.sort(key=lambda x: x[0])
    fwd, back = {}, {}
    t0 = time.time()
    for i, (k, rv, tv) in enumerate(ks):
        nxt = ks[i + 1][0] if i + 1 < len(ks) else n - 1
        prv = ks[i - 1][0] if i else 0
        why = []
        A = follow(T, G, M, frames, k, nxt, rv, tv, why)
        why.append('|')
        Z = follow(T, G, M, frames, k, prv, rv, tv, why)
        fwd.update({q: r for q, r in A.items() if q != nxt or i + 1 == len(ks)})
        back.update({q: r for q, r in Z.items() if q != prv or i == 0})
        both = [q for q in range(k, nxt) if q in fwd and q in back]
        print(f'{greys[k][0]:7.2f} s: forward to {greys[max(A)][0] if A else 0:.2f} (next {greys[nxt][0]:.2f}), back to '
              f'{greys[min(Z)][0] if Z else 0:.2f}; {time.time() - t0:.0f} s', why if a.verbose else '', flush=True)
    keys = sorted(set(fwd) | set(back))
    out = dict(k=np.array(keys), vt=np.array([greys[k][0] for k in keys]), key_vt=np.array([greys[k][0] for k, _, _ in ks]))
    for nm, d in (('f', fwd), ('b', back)):
        for j, (c, sh) in enumerate((('rv', 3), ('t', 3), ('n', 0), ('px', 0), ('share', 0), ('H', (6, 6)))):
            nan = np.full(sh, np.nan) if sh else np.nan
            out[f'{nm}_{c}'] = np.array([d[k][j] if k in d else nan for k in keys], float)
    cf, cb = [np.array([centre(r, t) if np.isfinite(r).all() else [np.nan] * 3 for r, t in zip(out[x + '_rv'], out[x + '_t'])]) for x in 'fb']
    gap = np.linalg.norm(cf - cb, axis=1)
    out['gap'] = gap
    name = os.path.splitext(os.path.basename(path))[0].split()[-1]
    dst = os.path.join(session_work(os.path.abspath(a.session)), f'car_{name}{a.part}.npz')
    np.savez_compressed(dst, **out)
    m = np.isfinite(gap)
    print(f'{len(keys)} of {n} frames placed ({len(keys) / n:.0%}); both ways {m.sum()}, apart {np.median(gap[m]):.3f} m median, '
          f'{np.percentile(gap[m], 90):.3f} p90; {dst}')


if __name__ == '__main__':
    main()
