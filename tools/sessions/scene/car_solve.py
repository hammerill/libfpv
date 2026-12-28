#!/usr/bin/env python3
"""The camera and its place in every frame whose car points were read by eye
(docs/SESSIONS.md, "Points on the car").

  car_solve.py <session> [--scene DIR] [--fix-lens] --out keys.npz

First the read points alone (<session>/car_points.json): one lens for all frames, a pose per frame,
the row-scan time and millimetre corrections of the 3D points. Then the car drawn from its model,
its edges matched to each picture, solved again with them: this is what takes the outlines from
"nearly" to exact. --fix-lens keeps the scene's camera.json (a session with the same quad and
camera only needs its poses); without it, start from the scene's lens and refine it.
The npz (t, video, rv, tv, and the lens) is what car_track.py --keys takes; the lens is printed, camera.json isn't changed.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import locate as L  # noqa: E402
from car_points import POINTS, read_frames  # noqa: E402
from car_track import body2cam, grey_of  # noqa: E402
from car_view import CarView, lens, project_c, rays_c  # noqa: E402
from fpv_view import Camera  # noqa: E402


def soft(e):
    """a residual whose square grows only linearly once it is large"""
    return np.sign(e) * np.sqrt(2 * (np.sqrt(1 + e * e) - 1))


def readings(session, points='car_points.json'):
    """the points' names, places and tolerances; per frame (video, time, point indices, pixels, body rate)"""
    P = json.load(open(POINTS))['points']
    ix = {n: i for i, n in enumerate(P)}
    boots = {b.video['file']: b for b in L.boots([session])}
    fr = []
    for v, fs in json.load(open(os.path.join(session, points))).items():
        for t, d in fs.items():
            t, b, h = float(t), boots[v], 0.01
            w = (Rot.from_quat(b.q_at(b.fc(t - h))).inv() * Rot.from_quat(b.q_at(b.fc(t + h)))).as_rotvec() / (2 * h)
            fr.append((v, t, np.array([ix[k] for k in d]), np.array(list(d.values()), float), w))
    return np.array([p['xyz'] for p in P.values()]), np.array([p['sigma'] for p in P.values()]), fr


def solve(session, cam0, fix_lens=False, passes=8, points='car_points.json'):
    X0, S0, fr = readings(session, points)
    n = len(fr)
    FI = np.concatenate([np.full(len(f[2]), i) for i, f in enumerate(fr)])
    PI = np.concatenate([f[2] for f in fr])
    UV = np.concatenate([f[3] for f in fr])
    wc = np.array([f[4] for f in fr]) @ body2cam(cam0).T
    c0 = np.array([cam0.f, cam0.k1, cam0.k2, cam0.cx, cam0.cy, cam0.aspect / (4 / 3)])

    def camera(c):
        return Camera(f=c[0], k1=c[1], k2=c[2], cx=c[3], cy=c[4], aspect=4 / 3 * c[5], tilt_deg=cam0.tilt_deg)

    def project(c, Tr, rv, tv, fi, X, v):
        Y = Rot.from_rotvec(rv[fi]).apply(X) + tv[fi]
        return project_c(lens(camera(c)), Rot.from_rotvec(-wc[fi] * ((v / 480 - 0.5) * Tr)[:, None]).apply(Y))

    # a first pose per frame, by PnP on the points in front
    rv, tv = np.zeros((n, 3)), np.zeros((n, 3))
    for i in range(n):
        m = FI == i
        ray = rays_c(lens(camera(c0)), UV[m])
        ok = ray[:, 2] > 0.15
        _, r, t, _ = cv2.solvePnPGeneric(X0[PI[m]][ok], ray[ok, :2] / ray[ok, 2:], np.eye(3), None, flags=cv2.SOLVEPNP_SQPNP)
        rv[i], tv[i] = r[0].ravel(), t[0].ravel()

    def lens_prior(c):
        return (c - c0) * (np.full(6, 1e5) if fix_lens else np.array([0, 0.3, 0.3, 3, 3, 30]))

    def un(x):
        return x[:6], x[6] * 0.01, x[7:7 + 3 * n].reshape(n, 3), x[7 + 3 * n:7 + 6 * n].reshape(n, 3)

    def f_points(x):
        c, Tr, r, t = un(x)
        X = X0 + x[7 + 6 * n:].reshape(-1, 3) * S0[:, None]
        return np.concatenate([soft(((project(c, Tr, r, t, FI, X[PI], UV[:, 1]) - UV) / 1.5).ravel()), lens_prior(c), [(Tr - 0.0049) / (0.001 if fix_lens else 0.02)], x[7 + 6 * n:]])
    x = least_squares(f_points, np.concatenate([c0, [0.], rv.ravel(), tv.ravel(), np.zeros(X0.size)]), x_scale='jac', max_nfev=60).x
    c, Tr, rv, tv = un(x)
    X = X0 + x[7 + 6 * n:].reshape(-1, 3) * S0[:, None]
    e = np.linalg.norm(project(c, Tr, rv, tv, FI, X[PI], UV[:, 1]) - UV, axis=1)
    print(f'points alone: {len(e)} in {n} frames, {np.median(e):.2f} px median', flush=True)

    names = list(json.load(open(POINTS))['points'])
    for i, f in enumerate(fr):           # what to read again
        bad = [(e[j], names[PI[j]]) for j in np.flatnonzero(FI == i) if e[j] > 5]
        if bad:
            print(f'   {f[0][-12:-4]} {f[1]:7.2f}  off: ' + ', '.join(f'{k} {q:.0f} px' for q, k in sorted(bad)[::-1]), flush=True)

    grey, usable = [None] * n, {}
    for v in dict.fromkeys(f[0] for f in fr):
        F = read_frames(os.path.join(session, v), [f[1] for f in fr if f[0] == v])
        usable[v] = L.osd_mask(os.path.join(session, v))
        for i, f in enumerate(fr):
            if f[0] == v:
                grey[i] = grey_of(F[f[1]])
    V = CarView()
    for it in range(passes):
        E = [V.edges(grey[i], usable[fr[i][0]], rv[i], tv[i], camera(c), Tr, wc[i], reach=(9, 9, 6, 6)[it] if it < 4 else 4) for i in range(n)]
        fi = np.concatenate([np.full(len(q[0]), i) for i, q in enumerate(E)])
        EX, uv, nn, wt = (np.concatenate([q[k] for q in E]) for k in range(4))

        def f_edges(x, raw=False):
            c, Tr, r, t = un(x)
            a = ((project(c, Tr, r, t, fi, EX, uv[:, 1]) - uv) * nn).sum(1)
            b = project(c, Tr, r, t, FI, X[PI], UV[:, 1]) - UV
            if raw:
                return a, np.linalg.norm(b, axis=1)
            return np.concatenate([soft(a) * wt * 0.6, soft((b / 2).ravel()), lens_prior(c) if fix_lens else [], [(Tr - 0.0049) / (0.001 if fix_lens else 0.02)]])
        x = least_squares(f_edges, np.concatenate([c, [Tr / 0.01], rv.ravel(), tv.ravel()]), x_scale='jac', max_nfev=15).x
        a, b = f_edges(x, True)
        c, Tr, rv, tv = (np.array(q) for q in un(x))
        Tr = float(Tr)
        print(f'pass {it}: {len(a)} edges, {np.median(abs(a)):.2f} px median; read points {np.median(b):.2f}', flush=True)
    for i, f in enumerate(fr):
        print(f'   {f[0][-12:-4]} {f[1]:7.2f}  {np.median(abs(a[fi == i])):.2f} px')
    return dict(c=c, Tr=Tr, rv=rv, tv=tv, X=X, t=np.array([f[1] for f in fr]), video=np.array([f[0] for f in fr]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--fix-lens', action='store_true')
    ap.add_argument('--points', default='car_points.json', help='car_checks.json: frames read only to check the tracks, never given to them')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    s = solve(os.path.abspath(a.session), L.load_camera(a.scene), a.fix_lens, points=a.points)
    print('lens: f %.4f k1 %.4f k2 %.4f centre %.4f %.4f aspect %.4f' % (*s['c'][:5], s['c'][5] * 4 / 3), 'row scan %.1f ms' % (s['Tr'] * 1e3))
    np.savez(a.out, **s)


if __name__ == '__main__':
    main()
