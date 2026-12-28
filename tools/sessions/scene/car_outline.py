#!/usr/bin/env python3
"""Does the car's outline sit where the picture changes from car to background? What a person does
looking at the outline video, for every frame of a path (car_fill.py's flight_*.npz).

  car_outline.py check  <session> <video> --scene DIR --log N [--hz 10] [--span A B]
  car_outline.py test   <session> <video> --scene DIR --log N        poses moved on purpose: are they caught?
  car_outline.py review <session> --scene DIR --use VIDEO:LOG... --out FILE.html [--count 24]

From the path alone the virtual scene says what every pixel should be: sky, ground, another car,
or the car's paint, glass, tyres, the wheels' grey disks. What each looks like is learnt from the frame itself, from the
middle of those areas. Then, all along every border, the expected row of colours is slid across the
real pixels: where it fits best is where the border really is. The misses give two numbers:
  px   the borders' median miss
  cm   how far the camera would have to move for them to fit (a robust fit of place and attitude)
A frame is 'off' when both are too large, 'unsure' when too few borders can be told apart (white
paint against a white sky). check writes <work>/<session>/outline_<video>_l<log>.npz, which
replay_path.py uses to leave the 'off' moments out.
"""
import argparse
import base64
import json
import os
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import car_smooth as CS  # noqa: E402
import car_track as CT  # noqa: E402
import locate as L  # noqa: E402
import replay_path as RP  # noqa: E402
import scene as scene_mod  # noqa: E402
from car_check import Path  # noqa: E402
from car_points import brighten  # noqa: E402
from car_view import HUBS, MODEL, CarView, lens, project_c  # noqa: E402
from common import session_work  # noqa: E402
from fpv_view import Renderer, body2cam_q  # noqa: E402

W, H = 720, 480
SKY, GROUND, PAINT, GLASS, WHEEL, OTHER, DISK = range(7)
GLASS_CLS = 2                       # car_view's
DISK_R = 0.21                       # m: the wheels' grey disks end here, measured on 50 of them in the DVR
REACH, HALF = 16, 9                 # how far a border is looked for, and the row compared, px
OFF_PX, OFF_CM = 3.0, 8.0           # 'off' above both (set by `test`)
APART = 0.8                         # how different a border's two sides must look
FEW = 25                            # borders needed to judge


class Expected:
    """what every pixel should be, from the path's pose"""

    def __init__(self, a, video, lg):
        self.boot, self.cam, self.path, self.scan = CT.load(os.path.abspath(a.session), video, a.scene)
        CS.set_ground(a.scene)
        self.G = CT.Gyro(self.boot)
        self.P = Path(os.path.join(session_work(os.path.abspath(a.session)), f'flight_{video}_l{lg}.npz'), lg, self.G)
        self.lv = RP.Flight(a.session, video, self.boot, lg).lv
        name, cfg = os.path.basename(os.path.abspath(a.session)), scene_mod.load(a.scene)
        car = [c for c in cfg['cars'] if 'model' in c][0]
        at, h = scene_mod.feature_points(cfg, car)[0], np.radians(car['heading_deg'])
        nose = np.array([np.sin(h), np.cos(h), 0])
        self.S = np.stack([nose, [-nose[1], nose[0], 0], [0, 0, 1.0]], 1)
        gr = L.Ground(a.scene)
        self.org = np.r_[at, gr(*at)]
        self.R = Renderer(a.scene, W // 2, H // 2, face=512, session=name, leave_out=('car_',) + tuple(c['name'] for c in cfg['cars'] if 'stand_in' in c))
        for i, c in enumerate(cfg['cars']):
            if 'stand_in' in c and c.get('session') == name:
                q = scene_mod.feature_points(cfg, c)[0]
                self.R.add_model(f'c{i}', MODEL)
                self.R.set_model(f'c{i}', q[0], q[1], gr(*q), c['heading_deg'])
        self.V = CarView(scale=1)
        self.usable = L.osd_mask(self.path)

    def labels(self, t, rv, tv):
        w = self.P.M.as_matrix() @ self.G.rate(t)
        with self.V.ctx:
            _, cls, xyz = self.V.draw(rv, tv, self.cam, self.scan, w)
        Rc = Rot.from_rotvec(rv) * Rot.from_matrix(CS.C2W).inv()       # the car's frame (nose, left, up) -> camera
        eye = -Rc.inv().apply(tv)
        pose = (self.org + self.S @ self.lv.apply(eye), (Rot.from_matrix(self.S) * self.lv * Rc.inv() * Rot.from_matrix(body2cam_q(self.cam))).as_quat())
        with self.R.ctx:
            bg = self.R.render_rgb(*pose, self.cam).copy()
            cars = self.R.render_rgb(*pose, self.cam, only_models=True).max(2) > 0.02
        sky = np.abs(bg - np.array(self.R.sky, np.float32)).max(2) < 0.05
        lab = np.where(cars, OTHER, np.where(sky, SKY, GROUND)).astype(np.uint8)
        lab = cv2.resize(lab, (W, H), interpolation=cv2.INTER_NEAREST)
        for c, k in ((1, PAINT), (2, GLASS), (3, WHEEL)):
            lab[cls == c] = k
        hub = np.min([np.hypot(xyz[..., 1] - h[1], xyz[..., 2] - h[2]) for h in HUBS], 0)
        lab[(cls == 3) & (hub < DISK_R)] = DISK
        return lab, xyz


def looks(img, lab, usable):
    """log likelihood of every pixel's colour under each label, learnt from the areas' middles;
    and how different two labels look, 0 (the same colours) to 1"""
    q = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(int)
    code = (q[..., 0] // 16) * 256 + (q[..., 1] // 8 - 8).clip(0, 15) * 16 + (q[..., 2] // 8 - 8).clip(0, 15)
    out, hist = np.full((7, H, W), np.nan, np.float32), {}
    for k in (SKY, GROUND, PAINT, GLASS, WHEEL, DISK):
        m = np.uint8(lab == k)
        for e in (41, 25, 15, 5):            # as deep as the area allows: a misplaced outline mixes the shallow parts
            mid = (cv2.erode(m, np.ones((e, e), np.uint8), borderValue=1) > 0) & usable
            if mid.sum() > 600:
                break
        if mid.sum() < 80:
            continue
        h = np.bincount(code[mid], minlength=4096).astype(np.float32).reshape(16, 16, 16)
        for ax in range(3):
            s = np.apply_along_axis(lambda v: np.convolve(v, (0.25, 0.5, 0.25), 'same'), ax, h) if ax else (0.5 * h + 0.25 * (np.roll(h, 1, 0) + np.roll(h, -1, 0)))
            h = s
        hist[k] = h / h.sum()
        h = 0.93 * h / h.sum() + 0.07 / 1500                          # some of everything: reflections, dirt, noise
        out[k] = np.log(h.ravel())[code]
    apart = np.zeros((7, 7), np.float32)
    for i in hist:
        for j in hist:
            apart[i, j] = 1 - np.minimum(hist[i], hist[j]).sum()
    return out, apart


def misses(img, lab, xyz, usable):
    """(pixel on the border, its normal into the car, 3D point on the car, miss along the normal, clearness)"""
    # the warnings blink, so the OSD's mask misses them: white strokes in their row
    g = cv2.cvtColor(img[285:325], cv2.COLOR_BGR2GRAY)
    text = cv2.morphologyEx(g, cv2.MORPH_TOPHAT, np.ones((9, 9), np.uint8)) > 60
    if text[:, 240:520].mean() > 0.03:
        usable = usable.copy()
        usable[285:325, 240:520] = False
    ll, apart = looks(img, lab, usable)
    car = np.isin(lab, (PAINT, GLASS, WHEEL, DISK))
    sm = cv2.GaussianBlur(car.astype(np.float32), (0, 0), 2.0)
    gx, gy = cv2.Sobel(sm, cv2.CV_32F, 1, 0), cv2.Sobel(sm, cv2.CV_32F, 0, 1)
    rim = car & (cv2.erode(np.uint8(car), np.ones((3, 3), np.uint8), borderValue=1) == 0)
    # windows against the paint, the wheels' grey disks against the tyres, away from the rim
    ins = []
    for k in (GLASS, DISK):
        m = np.uint8(lab == k)
        e = (m > 0) & (cv2.erode(m, np.ones((3, 3), np.uint8), borderValue=1) == 0) & (cv2.distanceTransform(np.uint8(car), cv2.DIST_L2, 3) > 8)
        s2 = cv2.GaussianBlur(m.astype(np.float32), (0, 0), 2.0)
        ins.append((e, cv2.Sobel(s2, cv2.CV_32F, 1, 0), cv2.Sobel(s2, cv2.CV_32F, 0, 1)))
    out = []
    for e, vx, vy in [(rim, gx, gy)] + ins:
        ys, xs = np.nonzero(e & (xyz != 0).any(2))
        if not len(ys):
            continue
        _, first = np.unique((ys // 8) * 1000 + xs // 8, return_index=True)
        ys, xs = ys[first], xs[first]
        n = np.stack([vx[ys, xs], vy[ys, xs]], 1)
        ln = np.linalg.norm(n, axis=1)
        ok = ln > 0.15                                                # a straight enough border
        ys, xs, n = ys[ok], xs[ok], n[ok] / ln[ok, None]
        s = np.arange(-HALF, HALF + 1)
        row = np.arange(-HALF - REACH, HALF + REACH + 1)
        at = lambda d: (np.rint(xs[:, None] + n[:, :1] * d).astype(int), np.rint(ys[:, None] + n[:, 1:] * d).astype(int))  # noqa: E731
        px, py = at(row)
        ok = (px.min(1) > 7) & (px.max(1) < W - 3) & (py.min(1) > 1) & (py.max(1) < H - 2)
        if not ok.any():
            continue
        xs, ys, n, px, py = xs[ok], ys[ok], n[ok], px[ok], py[ok]
        tx, ty = at(s)
        T = lab[ty, tx]                                               # the row of labels expected
        good = usable[py, px].all(1) & (T != OTHER).all(1) & ~(lab[py, px] == OTHER).any(1)
        A = ll[:, py, px]                                             # label, border, place
        N = 2 * REACH + 1
        sc = np.zeros((len(xs), N), np.float32)
        ix = np.arange(len(xs))[:, None]
        for j in range(N):
            sc[:, j] = A[T, ix, j + np.arange(len(s))[None]].mean(1)
        good &= np.isfinite(sc).all(1)
        # both sides must look different in this very frame: white paint on a white sky says nothing
        # (a disk is grey spokes and black gaps, so it shares some of the tyre's black)
        disk = T[:, HALF + 3] == DISK
        good &= apart[T[:, HALF - 3], T[:, HALF + 3]] > np.where(disk, 0.5, APART)
        # under the car the ground is black with shadow, and the wheel arches as black as the tyres;
        # where the car's model is wrong: the mirrors, the front doors' windows
        x3 = xyz[ys, xs]
        tyre = np.isin(T[:, HALF - 6:HALF + 7], (WHEEL, DISK)).all(1)
        good &= np.where(disk, tyre, (x3[:, 1] > 0.45) & ~np.isin(T[:, HALF - 3:HALF + 4], (WHEEL, DISK)).any(1))
        good &= (np.abs(x3[:, 0]) < 0.9) & ~((np.abs(x3[:, 0]) > 0.5) & (x3[:, 1] > 0.95) & (x3[:, 2] > -0.38) & (T[:, HALF + 3] == GLASS))
        sc, xs, ys, n = sc[good], xs[good], ys[good], n[good]
        if not len(xs):
            continue
        best = sc.argmax(1)
        # clear: a border elsewhere would fit much worse, on both sides
        side = np.minimum(sc[np.arange(len(xs)), best] - sc[:, 0], sc[np.arange(len(xs)), best] - sc[:, -1])
        out.append(np.c_[xs, ys, n, xyz[ys, xs], best - REACH, side])
    return np.concatenate(out) if out else np.zeros((0, 9))


def judge(m, rv, tv, cam):
    """borders -> (median miss px, camera move cm, turn deg, borders used)"""
    m = m[(m[:, 8] > 0.35)]
    if len(m) < FEW:
        return np.nan, np.nan, np.nan, len(m)
    n, X, d = m[:, 2:4], m[:, 4:7], m[:, 7]
    K = lens(cam)

    def proj(x):
        return project_c(K, (Rot.from_rotvec(x[:3]) * Rot.from_rotvec(rv)).apply(X) + tv + x[3:])
    p0 = proj(np.zeros(6))
    J = np.stack([((proj(np.eye(6)[k] * 1e-3) - p0) / 1e-3 * n).sum(1) for k in range(6)], 1)
    prior = np.diag(1 / np.r_[np.full(3, np.radians(2.0)), np.full(3, 0.5)] ** 2) * 1.0
    x, w = np.zeros(6), np.ones(len(d))
    for _ in range(25):
        x = np.linalg.solve((J * w[:, None]).T @ J + prior, (J * w[:, None]).T @ d)
        r = d - J @ x
        w = 1 / (1 + (r / 2.0) ** 2)
    c0 = -Rot.from_rotvec(rv).inv().apply(tv)
    c1 = -(Rot.from_rotvec(x[:3]) * Rot.from_rotvec(rv)).inv().apply(tv + x[3:])
    return float(np.median(np.abs(d))), float(np.linalg.norm(c1 - c0) * 100), float(np.degrees(np.linalg.norm(x[:3]))), len(m)


def verdict(px, cm, n):
    return 'unsure' if n < FEW else 'off' if px > OFF_PX and cm > OFF_CM else 'fits'


def smooth(o):
    """verdicts from half a second around each frame: a slipped track stays slipped, noise doesn't"""
    v = []
    for t in o[:, 0]:
        m = np.abs(o[:, 0] - t) < 0.26
        k = m & (o[:, 4] >= FEW)
        v.append(verdict(np.median(o[k, 1]), np.median(o[k, 2]), FEW) if k.sum() * 2 >= m.sum() else 'unsure')
    return np.array(v)


def frames(path, times):
    """the DVR decoded straight through, at the times asked for"""
    cap = cv2.VideoCapture(path)
    fps, want, i = cap.get(cv2.CAP_PROP_FPS), {}, 0
    for t in times:
        want.setdefault(int(round(t * fps)), t)
    while i <= max(want):
        if not cap.grab():
            return
        if i in want:
            yield i / fps, cap.retrieve()[1]
        i += 1


def check(a):
    X = Expected(a, a.video, a.log)
    vt = X.P.vt
    lo, hi = a.span or (vt[0], vt[-1])
    T = [t for t in np.arange(max(vt[0], lo) + 0.02, min(vt[-1], hi) - 0.05, 1 / a.hz) if X.P.good(t + X.P.td)[0]]
    out = []
    for t, im in frames(X.path, T):
        rv, tv = X.P.camera(t)
        lab, xyz = X.labels(t, rv, tv)
        out.append((t,) + judge(misses(im, lab, xyz, X.usable), rv, tv, X.cam))
    o = np.array(out)
    v = smooth(o)
    dst = os.path.join(session_work(os.path.abspath(a.session)), f'outline_{a.video}_l{a.log}.npz')
    if not a.span:
        np.savez(dst, t=o[:, 0], px=o[:, 1], cm=o[:, 2], deg=o[:, 3], n=o[:, 4], verdict=v)
    k = v != 'unsure'
    print(f'{a.video} log {a.log}: {len(o)} frames the path calls good: ' + ', '.join(f'{(v == s).sum()} {s}' for s in ('fits', 'off', 'unsure')) +
          f'; miss {np.nanmedian(o[k, 1]):.1f} px median, {np.nanpercentile(o[k, 1], 95):.1f} p95; camera {np.nanmedian(o[k, 2]):.1f} cm median, {np.nanpercentile(o[k, 2], 95):.1f} p95')
    for p, q in stretches(o[:, 0], v):
        m = (o[:, 0] >= p) & (o[:, 0] <= q)
        print(f'   off {p:7.2f}-{q:7.2f} s: {np.nanmedian(o[m, 1]):.0f} px, {np.nanmedian(o[m, 2]):.0f} cm')
    if a.span:
        for r, x in zip(o, v):
            print('   %7.2f s  %4.1f px %5.1f cm %4.1f deg  %3d borders  %s' % (*r, x))


def test(a):
    """the path's poses moved by a known amount: how many are called off, and what is measured"""
    X = Expected(a, a.video, a.log)
    rng = np.random.default_rng(1)
    T = [t for t in np.arange(X.P.vt[0] + 0.1, X.P.vt[-1] - 0.1, 0.1) if X.P.good(t + X.P.td)[0]]
    T = T[::max(1, len(T) // 40)]
    R = {}
    for t, im in frames(X.path, T):
        rv, tv = X.P.camera(t)
        c, A = CT.centre(rv, tv), Rot.from_rotvec(rv)
        u = rng.standard_normal(3)
        for cm in (0, 5, 10, 15, 25, 40):
            t2 = -A.apply(c + u / np.linalg.norm(u) * cm / 100)
            lab, xyz = X.labels(t, rv, t2)
            R.setdefault(cm, []).append(judge(misses(im, lab, xyz, X.usable), rv, t2, X.cam))
    for cm, r in R.items():
        r = np.array(r)
        k = r[:, 3] >= FEW
        v = [verdict(*x[[0, 1, 3]]) for x in r[k]]
        print(f'moved {cm:2d} cm: {np.mean(np.array(v) == "off"):4.0%} of {k.sum()} called off ({len(r) - k.sum()} unsure); miss {np.median(r[k, 0]):.1f} px, measured {np.median(r[k, 1]):.0f} cm')


def stretches(t, v):
    """the 'off' moments as (start, end)"""
    out = []
    for x in t[v == 'off']:
        if out and x - out[-1][1] < 0.35:
            out[-1][1] = x
        else:
            out.append([x, x])
    return out


def picks(sw, use, count):
    """what a person should look at: the worst frame of every 'off' stretch, longest first, then 'unsure'
    moments spread over the paths: (video, log, time, verdict, px, cm)"""
    off, un = [], []
    for u in use:
        video, lg = u.split(':')
        z = np.load(os.path.join(sw, f'outline_{video}_l{lg}.npz'))
        t, v = z['t'], z['verdict']
        for a, b in stretches(t, v):
            m = np.flatnonzero((t >= a) & (t <= b) & (z['n'] >= FEW))
            i = m[np.argmax(z['px'][m])] if len(m) else int(np.argmin(abs(t - a)))
            off.append((b - a, (video, int(lg), float(t[i]), 'off', float(z['px'][i]), float(z['cm'][i]), float(a), float(b))))
        q, last = np.flatnonzero(v == 'unsure'), -9
        for i in q:
            if t[i] - last > 2.0:
                un.append((video, int(lg), float(t[i]), 'unsure', float('nan'), float('nan'), float(t[i]), float(t[i])))
                last = t[i]
    off = [x for _, x in sorted(off, key=lambda y: -y[0])][:count]
    n = max(0, count + count // 3 - len(off))
    return off + [un[i] for i in np.unique(np.linspace(0, len(un) - 1, min(n, len(un))).astype(int))]


def review(a):
    """single frames, large, the outline switched on and off, with a place for the verdict"""
    sw = session_work(os.path.abspath(a.session))
    P, by = picks(sw, a.use, a.count), {}
    for u in a.also or []:
        v, lg, t = u.split(':')
        P.append((v, int(lg), float(t), 'asked', float('nan'), float('nan'), float(t), float(t)))
    for p in P:
        by.setdefault(p[:2], []).append(p)
    S = 2
    items = []
    for (video, lg), ps in by.items():
        X = Expected(a, video, lg)
        V = CarView(scale=S)
        ps.sort(key=lambda p: p[2])
        for (t, im), p in zip(frames(X.path, [p[2] for p in ps]), ps):
            rv, tv = X.P.camera(t)
            with V.ctx:
                _, cls, xyz = V.draw(rv, tv, X.cam, X.scan, X.P.M.as_matrix() @ X.G.rate(t))
            disk = (cls == 3) & (np.min([np.hypot(xyz[..., 1] - h[1], xyz[..., 2] - h[2]) for h in HUBS], 0) < DISK_R)
            pic = cv2.resize(brighten(im), (960, 720), interpolation=cv2.INTER_CUBIC)     # 4:3, as flown
            svg = []
            for m, c in ((cls == GLASS_CLS, '#19e0ff'), (disk, '#7dff5a'), (cls > 0, '#ff8c00')):
                m = cv2.morphologyEx(np.pad(np.uint8(m), 1), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))[1:-1, 1:-1]
                for ct in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
                    if len(ct) > 30:
                        q = cv2.approxPolyDP(ct, 0.7, True)[:, 0] * [960 / (W * S), 720 / (H * S)]
                        svg.append(f'<polygon points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in q)}" stroke="{c}"/>')
            jpg = base64.b64encode(cv2.imencode('.jpg', pic, [cv2.IMWRITE_JPEG_QUALITY, 82])[1]).decode()
            items.append(dict(id=f'{video[-2:]} {t:.2f}', why=p[3], px=p[4], cm=p[5], a=p[6], b=p[7], jpg=jpg, svg=''.join(svg)))
            if a.dir:
                o = pic.copy()
                for m, c in ((cls == GLASS_CLS, (255, 224, 25)), (disk, (90, 255, 125)), (cls > 0, (0, 140, 255))):
                    m = cv2.resize(np.uint8(m), (960, 720), interpolation=cv2.INTER_NEAREST)
                    cv2.drawContours(o, cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], -1, c, 1, cv2.LINE_AA)
                cv2.imwrite(os.path.join(a.dir, f'{video[-2:]}_{t:07.2f}.jpg'), o)
    page = open(os.path.join(HERE, 'outline_review.html')).read()
    for i in items:
        i.update({k: None if np.isnan(i[k]) else i[k] for k in ('px', 'cm')})
    open(a.out, 'w').write(page.replace('/*ITEMS*/[]', json.dumps(items)))
    print(f'{len(items)} frames in {a.out}: ' + ', '.join(f'{i["id"]} {i["why"]}' for i in items))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['check', 'test', 'review'])
    ap.add_argument('session')
    ap.add_argument('video', nargs='?')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--log', type=int)
    ap.add_argument('--hz', type=float, default=10)
    ap.add_argument('--span', type=float, nargs=2)
    ap.add_argument('--use', nargs='+', help='VIDEO:LOG ...')
    ap.add_argument('--count', type=int, default=24)
    ap.add_argument('--also', nargs='+', help='review: VIDEO:LOG:SECONDS ... to show as well')
    ap.add_argument('--out')
    ap.add_argument('--dir', help='review: the pictures as files too')
    a = ap.parse_args()
    dict(check=check, test=test, review=review)[a.cmd](a)


if __name__ == '__main__':
    main()
