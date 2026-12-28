#!/usr/bin/env python3
"""One path per log out of the poses car_track.py found: picture, gyro and accelerometer together.

  car_smooth.py <session> <video substring> --scene DIR      -> <work>/<session>/flight_<video>.npz

At every tracked video frame the unknowns are the quad's position, speed, attitude and the slow
offsets of its two sensors; common to a log are the camera's mount, the video/log clock offset and
the car's tilt on the ground. The picture's poses hold it, the sensors carry it across the gaps.
Written in the car's frame turned to z up: x = the car's nose, y = its left, z up, metres, origin
on the ground under the middle of the model. `sp`, `sv`: the standard error of position and speed
at each moment (what the solve itself expects; `--check` measures it on frames it hides).
"""
import argparse
import os
import sys

import numpy as np
from scipy.sparse import coo_matrix
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import car_track as CT  # noqa: E402
from common import session_work  # noqa: E402

G9 = 9.81
C2W = np.array([[0, 0, 1.0], [1, 0, 0], [0, 1, 0]])     # the model's axes (left, up, nose) -> (nose, left, up)
CAM_AT = np.array([0.02, 0.0, 0.012])                   # the lens in the body (forward, left, up), m
TILT = np.zeros(2)    # radians, how far the ground's up leans to the car's nose and left (set_ground: the scene's lidar)
S_ACC, S_GYRO = 4.5, np.radians(1.5)                    # noise per frame step: m/s2 and rad/s (props shake both); set so that frames
                                                        # hidden from the solve miss by what it expects (car_check.py hide)
S_BA, S_BG = 0.7, np.radians(0.3)                      # how fast their offsets drift, per sqrt(s)
FLOOR = np.r_[np.full(3, np.radians(0.5)), np.full(3, 0.02)]     # model and lens error, however sharp the edges


def set_ground(scene_dir):
    """the lean of the ground under the pilot's car, from the lidar: the accelerometer alone gets it
    3 degrees wrong (0.5 m/s2 sideways, which a drag fit would swallow)"""
    import locate as L
    import scene as scene_mod
    cfg = scene_mod.load(scene_dir)
    car = [c for c in cfg['cars'] if 'model' in c][0]
    at, h = scene_mod.feature_points(cfg, car)[0], np.radians(car['heading_deg'])
    a = np.linspace(-2.5, 2.5, 11)
    X, Y = np.meshgrid(at[0] + a, at[1] + a)
    G = L.Ground(scene_dir)
    Z = np.array([G(x, y) for x, y in zip(X.ravel(), Y.ravel())])
    c = np.linalg.lstsq(np.c_[X.ravel(), Y.ravel(), np.ones(X.size)], Z, rcond=None)[0][:2]
    nose = np.array([np.sin(h), np.cos(h)])
    TILT[:] = c @ nose, c @ np.array([-nose[1], nose[0]])
    return TILT


def skew(a):
    a = np.atleast_2d(a)
    z = np.zeros(len(a))
    return np.stack([np.stack([z, -a[:, 2], a[:, 1]], 1), np.stack([a[:, 2], z, -a[:, 0]], 1), np.stack([-a[:, 1], a[:, 0], z], 1)], 1)


def preintegrate(flight, vt_of, vt):
    """between consecutive frames: the turn, and the change of speed and place the accelerometer saw"""
    t, w, a = vt_of(flight.t), np.radians(flight.gyro), flight.acc * G9
    n = len(vt) - 1
    dR, dv, dp = np.zeros((n, 3)), np.zeros((n, 3)), np.zeros((n, 3))
    for k in range(n):
        m = max(4, int((vt[k + 1] - vt[k]) / 0.0012))
        h = (vt[k + 1] - vt[k]) / m
        ts = vt[k] + (np.arange(m) + 0.5) * h
        W = np.stack([np.interp(ts, t, w[:, i]) for i in range(3)], 1)
        A = np.stack([np.interp(ts, t, a[:, i]) for i in range(3)], 1)
        q = Rot.identity()
        v, p = np.zeros(3), np.zeros(3)
        for i in range(m):
            f = q.as_matrix() @ A[i]
            p = p + v * h + 0.5 * f * h * h
            v = v + f * h
            q = q * Rot.from_rotvec(W[i] * h)
        dR[k], dv[k], dp[k] = q.as_rotvec(), v, p
    return dR, dv, dp


def chain_solve(N, g, n, q=15):
    """N d = g for a chain of n blocks of q with a few common unknowns at the end; also each block's
    own covariance (the common ones held)"""
    base = q * n
    T = N[:base, :base].tobsr((q, q))
    diag, up = np.zeros((n, q, q)), np.zeros((n, q, q))
    for a in range(n):
        for i in range(T.indptr[a], T.indptr[a + 1]):
            b = T.indices[i]
            if b == a:
                diag[a] = T.data[i]
            elif b == a + 1:
                up[a] = T.data[i]
    B = N[:base, base:].toarray()
    rhs = np.hstack([g[:base, None], B]).reshape(n, q, -1)
    F, y, K = np.zeros((n, q, q)), rhs.copy(), np.zeros((n, q, q))
    F[0] = np.linalg.inv(diag[0])
    for a in range(1, n):
        K[a - 1] = F[a - 1] @ up[a - 1]
        F[a] = np.linalg.inv(diag[a] - up[a - 1].T @ K[a - 1])
        y[a] = rhs[a] - K[a - 1].T @ y[a - 1]
    z, C = np.zeros_like(rhs), np.zeros((n, q, q))
    z[-1], C[-1] = F[-1] @ y[-1], F[-1]
    for a in range(n - 2, -1, -1):
        z[a] = F[a] @ y[a] - K[a] @ z[a + 1]
        C[a] = F[a] + K[a] @ C[a + 1] @ K[a].T
    z = z.reshape(base, -1)
    G = N[base:, base:].toarray() - B.T @ z[:, 1:]
    c = np.linalg.solve(G, g[base:] - B.T @ z[:, 0])
    return np.r_[z[:, 0] - z[:, 1:] @ c, c], C


_PRE = {}


def solve(flight, vt_of, vt, obs, M0, rate, iters=12, verbose=True, init=None):
    """vt: frame times of one log; obs: [(frame index, rv, t, H)] the picture's poses"""
    n = len(vt)
    dt = np.diff(vt)
    key = (flight.name, n, round(vt[0], 4))
    if key not in _PRE:
        _PRE[key] = preintegrate(flight, vt_of, vt)
    dR, dv, dp = _PRE[key]
    DR = Rot.from_rotvec(dR)
    oi = np.array([o[0] for o in obs])
    Rm = Rot.from_rotvec(np.array([o[1] for o in obs])) * Rot.from_matrix(C2W.T)      # world -> camera
    tm = np.array([o[2] for o in obs], float)
    # weights: the edges' own information, never better than the floor; edges sit close together, so
    # their errors are shared: a tenth of them count
    W = np.zeros((len(obs), 6, 6))
    for i, o in enumerate(obs):
        C = np.linalg.inv(o[3] / 10 + 1e-6 * np.eye(6)) + np.diag(FLOOR ** 2)
        W[i] = np.linalg.cholesky(np.linalg.inv(C)).T
    wo = np.array([rate(vt[i]) for i in oi])
    if init is None:
        M, tilt, td, sc = Rot.from_matrix(M0), TILT.copy(), 0.0, np.ones(3)
        pos = np.stack([np.interp(vt, vt[oi], -(Rm.inv().apply(tm))[:, k]) for k in range(3)], 1)
        
        Rb = [None] * n
        Robs = (Rm.inv() * M)
        for i, o in enumerate(oi):
            Rb[o] = Robs[i]
        fi = oi.min()
        for k in range(fi + 1, n):
            if Rb[k] is None:
                Rb[k] = Rb[k - 1] * DR[k - 1]
        for k in range(fi - 1, -1, -1):
            Rb[k] = Rb[k + 1] * DR[k].inv()
        R = Rot.concatenate(Rb)
        vel = np.gradient(pos, vt, axis=0)
        ba, bg = np.zeros((n, 3)), np.zeros((n, 3))
    else:
        M, tilt, td, sc, pos, R, vel, ba, bg = [init[k] for k in ('M', 'tilt', 'td', 'sc', 'pos', 'R', 'vel', 'ba', 'bg')]
    NG = 9                                             # mount 3, tilt 2, clock 1, accelerometer scale 3
    base = 15 * n
    prev = np.inf
    for it in range(iters):
        ii, jj, vv, rr = [], [], [], []
        row = 0

        def add(block, cols, J, r):
            # block of m rows for each of q items; J: list of (q, m, c)
            nonlocal row
            q, m = r.shape
            rows = row + np.arange(q * m).reshape(q, m)
            for c0, Jk in zip(cols, J):
                c = Jk.shape[2]
                ii.append(np.repeat(rows[:, :, None], c, 2).ravel())
                jj.append(np.broadcast_to((c0[:, None] + np.arange(c))[:, None, :], (q, m, c)).ravel())
                vv.append(Jk.ravel())
            rr.append(r.ravel())
            row += q * m
        k = np.arange(n - 1)
        X = lambda kk, s: 15 * kk + s     # noqa: E731  pos 0, vel 3, rot 6, ba 9, bg 12
        Rk = R[k].as_matrix()
        I = np.broadcast_to(np.eye(3), (n - 1, 3, 3))
        h = dt[:, None, None]
        g = np.array([-tilt[0], -tilt[1], -1.0]) * G9       # gravity: the car stands level but for this
        dgt = np.zeros((3, 2))
        dgt[0, 0] = dgt[1, 1] = -G9
        # turn
        e = ((R[k] * DR * Rot.from_rotvec(-bg[:-1] * dt[:, None])).inv() * R[k + 1]).as_rotvec()
        s = 1 / (S_GYRO * dt)[:, None]
        dRm = DR.as_matrix()
        add(0, [X(k, 6), X(k + 1, 6), X(k, 12)], [-dRm.transpose(0, 2, 1) * s[:, None], I * s[:, None], I * h * s[:, None]], e * s)
        # speed
        f = sc * dv - ba[:-1] * dt[:, None]
        e = vel[1:] - vel[:-1] - g * dt[:, None] - np.einsum('kij,kj->ki', Rk, f)
        s = 1 / (S_ACC * dt)[:, None]
        Gt = np.full(n - 1, base + 3)
        add(0, [X(k + 1, 3), X(k, 3), X(k, 6), X(k, 9), Gt, Gt + 3],
            [I * s[:, None], -I * s[:, None], np.einsum('kij,kjl->kil', Rk, skew(f)) * s[:, None], Rk * h * s[:, None], -dgt[None] * h * s[:, None], -Rk * dv[:, None, :] * s[:, None]], e * s)
        # place
        f = sc * dp - 0.5 * ba[:-1] * dt[:, None] ** 2
        e = pos[1:] - pos[:-1] - vel[:-1] * dt[:, None] - 0.5 * g * dt[:, None] ** 2 - np.einsum('kij,kj->ki', Rk, f)
        s = 1 / (0.6 * S_ACC * dt ** 2 + 5e-4)[:, None]
        add(0, [X(k + 1, 0), X(k, 0), X(k, 3), X(k, 6), X(k, 9), Gt, Gt + 3],
            [I * s[:, None], -I * s[:, None], -I * h * s[:, None], np.einsum('kij,kjl->kil', Rk, skew(f)) * s[:, None],
             0.5 * Rk * h ** 2 * s[:, None], -0.5 * dgt[None] * h ** 2 * s[:, None],
             -Rk * dp[:, None, :] * s[:, None]], e * s)
        # the sensors' offsets wander slowly
        for c, b, sg in ((9, ba, S_BA), (12, bg, S_BG)):
            s = 1 / (sg * np.sqrt(dt))[:, None]
            add(0, [X(k + 1, c), X(k, c)], [I * s[:, None], -I * s[:, None]], (b[1:] - b[:-1]) * s)
            add(0, [np.array([c])], [np.eye(3)[None] / (3.0 if c == 9 else np.radians(3))], b[:1] / (3.0 if c == 9 else np.radians(3)))
        # the picture (shifted by the clock offset)
        R1 = R[oi] * Rot.from_rotvec(wo * td)
        p1 = pos[oi] + vel[oi] * td
        Mm = M.as_matrix()
        Rc = M * R1.inv()
        cam_p = p1 + R1.apply(CAM_AT)
        Y = Rc.apply(cam_p)
        er = np.hstack([(Rc * Rm.inv()).as_rotvec(), -Y - tm])
        Rcm = Rc.as_matrix()
        RcP = Rc.apply(p1)
        q = len(oi)
        z = np.zeros((q, 3, 3))
        MM = np.broadcast_to(Mm, (q, 3, 3))
        Jp = np.concatenate([z, -Rcm], 1)
        Jr = np.concatenate([-MM, -np.einsum('kij,kjl->kil', skew(RcP), MM)], 1)
        Jm = np.concatenate([np.broadcast_to(np.eye(3), (q, 3, 3)), skew(Y)], 1)
        Jv = Jp * td
        Jt = np.einsum('kij,kj->ki', Jr, wo)[:, :, None] + np.einsum('kij,kj->ki', Jp, vel[oi])[:, :, None]
        We = np.einsum('kij,kj->ki', W, er)
        m2 = (We ** 2).sum(1)
        rob = 1 / np.sqrt(1 + m2 / 18.0)                     # a bad frame counts for little
        A = W * rob[:, None, None]
        o = np.ones(q, int)
        add(0, [X(oi, 0), X(oi, 3), X(oi, 6), o * base, o * (base + 5)],
            [A @ Jp, A @ Jv, A @ Jr, A @ Jm, A @ Jt], np.einsum('kij,kj->ki', A, er))
        # weak knowledge of the common ones
        add(0, [np.array([base])], [np.eye(NG)[None] / np.r_[np.full(3, 0.05), np.full(2, 0.004), 0.02, np.full(3, 0.3)][None, :, None]],
            (np.r_[(M * Rot.from_matrix(M0).inv()).as_rotvec(), tilt - TILT, td, sc - 1] / np.r_[np.full(3, 0.05), np.full(2, 0.004), 0.02, np.full(3, 0.3)])[None])
        r = np.concatenate(rr)
        J = coo_matrix((np.concatenate(vv), (np.concatenate(ii), np.concatenate(jj))), shape=(row, base + NG)).tocsc()
        N = (J.T @ J).tocsc()
        d, C = chain_solve(N, -(J.T @ r), n)
        D = d[:base].reshape(n, 15)
        pos, vel, ba, bg = pos + D[:, :3], vel + D[:, 3:6], ba + D[:, 9:12], bg + D[:, 12:15]
        R = R * Rot.from_rotvec(D[:, 6:9])
        M = Rot.from_rotvec(d[base:base + 3]) * M
        tilt, td = tilt + d[base + 3:base + 5], td + d[base + 5]
        sc = sc + d[base + 6:base + 9]
        c = float(r @ r)
        if abs(prev - c) < 1e-4 * c and np.abs(D[:, :3]).max() < 1e-3:
            break
        prev = c
    se = np.sqrt(np.abs(np.diagonal(C, axis1=1, axis2=2)))
    out = dict(M=M, tilt=tilt, td=td, sc=sc, pos=pos, R=R, vel=vel, ba=ba, bg=bg, sp=np.linalg.norm(se[:, :3], axis=1),
               sv=np.linalg.norm(se[:, 3:6], axis=1), sr=np.linalg.norm(se[:, 6:9], axis=1), rob=rob, obs=oi,
               err=er, m2=m2, C=C)
    if verbose:
        rel = (M * Rot.from_matrix(M0).inv()).as_rotvec(degrees=True)
        print(f'   {it + 1} rounds; clock {td * 1e3:+.1f} ms, mount turned {rel.round(2)} deg, ground tilt {np.degrees(tilt).round(2)} deg, '
              f'accelerometer scale {sc.round(2)} offset {np.median(ba, 0).round(2)} m/s2; picture misses median '
              f'{np.median(np.linalg.norm(er[:, 3:], axis=1)) * 100:.1f} cm, {np.degrees(np.median(np.linalg.norm(er[:, :3], axis=1))):.2f} deg', flush=True)
    return out


def camera_pose(S, k, wc_rate=None, td=None):
    """(rv, t) of the model's axes -> camera at frame k of a solve, for drawing and refitting"""
    td = S['td'] if td is None else td
    R1 = S['R'][k] if wc_rate is None else S['R'][k] * Rot.from_rotvec(wc_rate * td)
    p = S['pos'][k] + S['vel'][k] * td + R1.apply(CAM_AT)
    Rc = S['M'] * R1.inv()
    return (Rc * Rot.from_matrix(C2W)).as_rotvec(), -Rc.apply(p)


def observations(parts, vt, lo, hi, which='fb'):
    """the tracker's poses inside one log: [(frame, rv, t, H)], both ways where there are two"""
    out = []
    for z in parts:
        for i, t in enumerate(z['vt']):
            if not lo <= t <= hi:
                continue
            k = int(np.argmin(np.abs(vt - t)))
            two = np.isfinite(z['f_rv'][i, 0]) and np.isfinite(z['b_rv'][i, 0])
            if two and z['gap'][i] > 0.15:
                continue                        # the two ways disagree: neither is believed
            for w in which:
                if np.isfinite(z[f'{w}_rv'][i, 0]):
                    out.append((k, z[f'{w}_rv'][i], z[f'{w}_t'][i], z[f'{w}_H'][i] * (0.5 if two and len(which) == 2 else 1)))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('video')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--parts', nargs='+', required=True)
    a = ap.parse_args()
    boot, cam, path, scan = CT.load(os.path.abspath(a.session), a.video, a.scene)
    G, M = CT.Gyro(boot), CT.body2cam(cam)
    set_ground(a.scene)
    P = [np.load(p) for p in a.parts]
    allv = np.concatenate([p['vt'] for p in P])
    for li, f in enumerate(boot.flights):
        lo, hi = boot.vt(f.t[0]), boot.vt(f.t[-1])
        m = (allv > lo) & (allv < hi)
        if m.sum() < 30:
            continue
        a0, a1 = allv[m].min(), allv[m].max()
        vt = a0 + np.arange(int(round((a1 - a0) * 30)) + 1) / 30
        ob = observations(P, vt, a0 - 1e-3, a1 + 1e-3)
        print(f'log {f.log}: {a0:.1f}-{a1:.1f} s, {len(set(o[0] for o in ob))} of {len(vt)} frames seen')
        S = solve(f, boot.vt, vt, ob, M, G.rate)
        ok = (S['sp'] < 0.15) & (S['sv'] < 0.3)
        print(f'   usable (0.15 m, 0.3 m/s): {ok.mean():.0%}; se median {np.median(S["sp"]):.3f} m, {np.median(S["sv"]):.2f} m/s; '
              f'frames thrown out {np.mean(S["rob"] < 0.5):.1%}; speed median {np.median(np.linalg.norm(S["vel"], axis=1)):.1f} max {np.linalg.norm(S["vel"], axis=1).max():.1f} m/s')
        for w in 'fb':
            S1 = solve(f, boot.vt, vt, observations(P, vt, a0 - 1e-3, a1 + 1e-3, w), M, G.rate, verbose=False)
            S['one_' + w] = S1
        d = np.linalg.norm(S['one_f']['pos'] - S['one_b']['pos'], axis=1)
        print(f'   forward-only against backward-only: {np.median(d[ok]):.3f} m median, {np.percentile(d[ok], 90):.3f} p90 (usable part)')


if __name__ == '__main__':
    main()
