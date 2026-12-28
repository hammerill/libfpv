#!/usr/bin/env python3
"""How good a found path is, on frames it never used; and the path drawn over the DVR.

  car_check.py hide  <session> <video> --scene DIR --log N     15 % of the car's frames hidden, in
        half second blocks, the path solved without them and compared; then odd against even searches
  car_check.py video <session> <video> --scene DIR --log N... --out FILE.mp4   the car's outline at
        every frame of the DVR, from the path alone
  car_check.py points <session> <video> --scene DIR --log N...   the path against frames read by eye
        that the tracker never got: car_solve.py --points car_checks.json --out <work>/.../car_checks.npz
"""
import argparse
import os
import subprocess
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import car_fill as CF  # noqa: E402
import car_smooth as CS  # noqa: E402
import car_track as CT  # noqa: E402
from car_points import brighten  # noqa: E402
from car_view import CarView  # noqa: E402
from common import session_work  # noqa: E402

HZ = CF.HZ


def load_obs(path):
    z, O = np.load(path), CF.Obs()
    for s in np.unique(z['src']):
        m = np.flatnonzero(z['src'] == s)
        O.add({int(z['k'][i]): (z['rv'][i], z['t'][i], z['n'][i], z['px'][i], z['share'][i], z['H'][i]) for i in m})
    return O


def hide(a, boot, cam):
    G, M = CT.Gyro(boot), CT.body2cam(cam)
    sw = session_work(os.path.abspath(a.session))
    rng = np.random.default_rng(3)
    for lg in a.log:
        f = next(x for x in boot.flights if x.log == lg)
        O = load_obs(os.path.join(sw, f'carobs_{a.video}_l{lg}.npz'))
        ks = sorted(k for k in O.d if O.agreed(k))
        lo, hi = ks[0], ks[-1]
        vt = np.arange(lo, hi + 1) / HZ
        full = CS.solve(f, boot.vt, vt, O.for_solve(lo, hi), M, G.rate, verbose=False)
        E, V, Z = [], [], []
        blocks = [b for b in range(lo, hi, 15)]
        for _ in range(5):
            hid = set(k for b in rng.choice(blocks, int(0.15 * len(blocks)), replace=False) for k in range(b, b + 15))
            S = CS.solve(f, boot.vt, vt, [o for o in O.for_solve(lo, hi) if o[0] + lo not in hid], M, G.rate, verbose=False)
            for k in ks:
                if k in hid:
                    i = k - lo
                    o = O.agreed(k)[0]
                    c = CT.centre(o[1], o[2])[[2, 0, 1]]
                    p = S['pos'][i] + S['vel'][i] * S['td'] + S['R'][i].apply(CS.CAM_AT)
                    E.append(np.linalg.norm(c - p))
                    V.append(np.linalg.norm(S['vel'][i] - full['vel'][i]))
                    Z.append(E[-1] / S['sp'][i])
        E, V = np.array(E), np.array(V)
        print(f'log {lg}: frames hidden from the solve ({len(E)}, in half second gaps the sensors alone bridge): {np.median(E):.3f} m median, '
              f'{np.percentile(E, 90):.3f} p90, {np.mean(E > 0.15):.0%} over 0.15 m; speed {np.median(V):.2f} m/s median, {np.percentile(V, 90):.2f} p90; '
              f'error over its own estimate {np.median(Z):.1f}x')
        src = sorted({o[0] for v in O.d.values() for o in v})
        H = [CS.solve(f, boot.vt, vt, [o for j, o in enumerate(O.for_solve(lo, hi)) if o[0] % 2 == p], M, G.rate, verbose=False) for p in (0, 1)]
        ok = (full['sp'] < 0.15) & (full['sv'] < 0.3)
        d, dv = np.linalg.norm(H[0]['pos'] - H[1]['pos'], axis=1)[ok], np.linalg.norm(H[0]['vel'] - H[1]['vel'], axis=1)[ok]
        print(f'   {len(src)} searches; solved from the odd frames and from the even ones: apart {np.median(d):.3f} m median, {np.percentile(d, 90):.3f} p90, '
              f'{np.median(dv):.2f} m/s, {np.percentile(dv, 90):.2f} p90')


class Path:
    """a solved flight at any video time: camera pose of the model's axes, and whether to trust it"""

    def __init__(self, npz, lg, G):
        z = np.load(npz)
        self.vt, self.pos, self.vel = z[f'l{lg}_vt'], z[f'l{lg}_pos'], z[f'l{lg}_vel']
        self.q = Rot.from_quat(z[f'l{lg}_q'])
        self.sl, self.M, self.td, self.G = Slerp(self.vt, self.q), Rot.from_quat(z[f'l{lg}_M']), float(z[f'l{lg}_td']), G
        self.sp, self.sv, self.seen = z[f'l{lg}_sp'], z[f'l{lg}_sv'], z[f'l{lg}_seen']

    def __contains__(self, t):
        return self.vt[0] <= t + self.td <= self.vt[-1] and t >= self.vt[0]

    def body(self, t):
        """place, speed, attitude of the quad at the log's time (already on the video's clock)"""
        i = int(np.clip(np.searchsorted(self.vt, t) - 1, 0, len(self.vt) - 2))
        h = self.vt[i + 1] - self.vt[i]
        u = np.clip((t - self.vt[i]) / h, 0, 1)
        p0, p1, v0, v1 = self.pos[i], self.pos[i + 1], self.vel[i] * h, self.vel[i + 1] * h
        p = (2 * u ** 3 - 3 * u ** 2 + 1) * p0 + (u ** 3 - 2 * u ** 2 + u) * v0 + (3 * u ** 2 - 2 * u ** 3) * p1 + (u ** 3 - u ** 2) * v1
        # between two frames the gyro has the attitude
        return p, (1 - u) * self.vel[i] + u * self.vel[i + 1], self.sl(self.vt[i] + u * h)

    def camera(self, t):
        p, v, R = self.body(min(t + self.td, self.vt[-1]))
        Rc = self.M * R.inv()
        return (Rc * Rot.from_matrix(CS.C2W)).as_rotvec(), -Rc.apply(p + R.apply(CS.CAM_AT))

    def good(self, t):
        i = int(np.clip(np.rint((t - self.vt[0]) * HZ), 0, len(self.vt) - 1))
        return self.sp[i] < 0.15 and self.sv[i] < 0.3, bool(self.seen[i]), self.sp[i]


def outline(V, frame, rv, t, cam, scan, w, scale):
    rgb, cls, xyz = V.draw(rv, t, cam, scan, w, rgb=True)
    f = rgb.astype(int)
    out = cv2.resize(brighten(frame), (V.w, V.h), interpolation=cv2.INTER_CUBIC)
    red = (cls == 1) & (f[..., 0] > 60) & (f[..., 0] > 1.9 * f[..., 1]) & (xyz[..., 2] < -1.4) & (xyz[..., 1] > 0.7) & (xyz[..., 1] < 1.06) & (abs(xyz[..., 0]) > 0.45)
    for m, col, mn in ((cls == 2, (255, 255, 0), 60), (cls == 3, (0, 255, 0), 25), (red, (255, 0, 255), 25), (cls > 0, (0, 140, 255), 60)):
        m = cv2.morphologyEx(np.pad(m.astype(np.uint8), 1), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))[1:-1, 1:-1]
        ct, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(out, [c for c in ct if len(c) > mn], -1, col, scale, cv2.LINE_AA)
    return out


def encoder(path, size, fps, crf=23):
    return subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{size[0]}x{size[1]}', '-r', str(fps),
                             '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', str(crf), '-pix_fmt', 'yuv420p', '-movflags', '+faststart', path],
                            stdin=subprocess.PIPE)


def video(a, boot, cam, path, scan):
    G = CT.Gyro(boot)
    sw = session_work(os.path.abspath(a.session))
    V = CarView(scale=1)
    P = [Path(os.path.join(sw, f'flight_{a.video}_l{lg}.npz'), lg, G) for lg in a.log]
    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS)
    i0, i1 = int(min(p.vt[0] for p in P) * fps), int(max(p.vt[-1] for p in P) * fps)
    enc = encoder(a.out, (V.w, V.h), fps, 24)
    for i in range(i1 + 1):
        if not cap.grab():
            break
        if i < i0:
            continue
        frame, t = cap.retrieve()[1], i / fps
        p = next((p for p in P if t in p), None)
        if p is None:
            im, note, col = brighten(frame), 'no path', (90, 90, 255)
        else:
            rv, tv = p.camera(t)
            im = outline(V, frame, rv, tv, cam, scan, p.M.as_matrix() @ G.rate(t), 1)
            ok, seen, sp = p.good(t + p.td)
            note, col = ('' if ok else 'not usable, ') + ('' if seen else 'from the sensors, ') + f'+-{sp * 100:.0f} cm', (120, 255, 120) if ok else (90, 90, 255)
        for th, c in ((4, (0, 0, 0)), (1, col)):
            cv2.putText(im, f'{t:6.2f} s  {note}', (225, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, th, cv2.LINE_AA)
        enc.stdin.write(np.ascontiguousarray(im).tobytes())
    enc.stdin.close()
    enc.wait()


def points(a, boot, scan):
    sw, G = session_work(os.path.abspath(a.session)), CT.Gyro(boot)
    c = np.load(os.path.join(sw, 'car_checks.npz'))
    P = [Path(os.path.join(sw, f'flight_{a.video}_l{lg}.npz'), lg, G) for lg in a.log]
    for v, t, rv, tv in zip(c['video'], c['t'], c['rv'], c['tv']):
        p = next((p for p in P if t in p), None)
        if a.video not in str(v) or p is None:
            continue
        r, q = p.camera(t)
        print(f'   {t:7.2f} s: camera {np.linalg.norm(CT.centre(r, q) - CT.centre(rv, tv)) * 100:.1f} cm off, '
              f'{np.degrees((Rot.from_rotvec(r) * Rot.from_rotvec(rv).inv()).magnitude()):.1f} deg; the path calls itself {"good" if p.good(t)[0] else "not good"} there')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['hide', 'video', 'points'])
    ap.add_argument('session')
    ap.add_argument('video')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--log', type=int, nargs='+', required=True)
    ap.add_argument('--out')
    a = ap.parse_args()
    boot, cam, path, scan = CT.load(os.path.abspath(a.session), a.video, a.scene)
    CS.set_ground(a.scene)
    if a.cmd == 'hide':
        hide(a, boot, cam)
    elif a.cmd == 'points':
        points(a, boot, scan)
    else:
        video(a, boot, cam, path, scan)


if __name__ == '__main__':
    main()
