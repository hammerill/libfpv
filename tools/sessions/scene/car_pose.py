#!/usr/bin/env python3
"""The pilot's car as a landmark (docs/SESSIONS.md, "Scene reconstruction").

The car in the DVR is the car of the scene's model (docs/models/clio3: true to size), so seen
from a few metres it fixes the camera's pose by itself, where the field doesn't (low flying:
grass and sky look alike from anywhere).

  car_pose.py heading <scene_dir> <session> [--boot N] [--log L] [--from S --to S]
      the car's place and heading in the scene, from trusted frames (locate.py) that see it:
      writes the overlays to <work>/scene/car_heading/ and prints the scene.json values (the
      file is changed only with --write)

  car_pose.py track <scene_dir> <session> [--boot N] [--from S --to S] [--hz 30]
      the camera's pose wherever the car is in view: fits found from nothing (seeds) are
      followed forward and back through the video; writes <work>/scene/car_track/
      <session>_b<boot>.npz (t, pos, q, score, status 1 seen / 2 coasting / 3 tracks disagree),
      .json (seconds seen, seeds, tracks), .log and .jpg (outlines on the DVR)

  car_pose.py path <scene_dir> <session> [--boot N]
      one path per log from the car's fits and locate.py's trusted berm matches, joined by the
      accelerometer through gaps up to 1 s: <session work>/path_b<boot>.npz (locate.load_path,
      fit_drag.py)
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'training'))
from common import WORK, ROOT as REPO  # noqa: E402
import locate as L  # noqa: E402
import scene as scene_mod  # noqa: E402
from fpv_view import Renderer, project  # noqa: E402

RW, RH = 360, 240          # render size for the car (half the DVR's storage)
CAR_LEN = 4.01             # m, the model's length


def pilot_car(cfg, session):
    cars = [c for c in cfg.get('cars', []) if 'model' in c and c.get('session') in (None, session)]
    if not cars:
        raise SystemExit(f'no car with a model for session {session} in scene.json')
    return cars[0]


def band(g, a=1.0, b=3.0):
    return cv2.GaussianBlur(g, (0, 0), a) - cv2.GaussianBlur(g, (0, 0), b)


def grey(img):
    """BGR uint8 or RGB float -> grey float at RW x RH"""
    if img.dtype == np.uint8:
        img = cv2.cvtColor(cv2.resize(img, (RW, RH), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB).astype(np.float32) / 255
    return img @ np.array([0.299, 0.587, 0.114], np.float32)


def zncc(a, b, m):
    a, b = a[m], b[m]
    a = a - a.mean()
    b = b - b.mean()
    return float((a * b).sum() / np.sqrt((a * a).sum() * (b * b).sum() + 1e-12))


def white_mask(frame, sky=None):
    """the DVR's white paint (bright, unsaturated) at RW x RH, the sky taken out"""
    hsv = cv2.cvtColor(cv2.resize(frame, (RW, RH), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2HSV)
    V, S = hsv[..., 2], hsv[..., 1]
    land = np.ones(V.shape, bool)
    if sky is not None:
        land = ~(cv2.resize(sky.astype(np.uint8), (RW, RH), interpolation=cv2.INTER_NEAREST) > 0)
    # the analog camera's exposure follows the sky: a threshold of its own per frame. The paint
    # is unsaturated (the grass is not); among the unsaturated land, Otsu splits it from the
    # grey of shadows, glass and tyres
    cand = (S < 60) & land
    if cand.sum() < 50:
        return np.zeros(V.shape, bool)
    th, _ = cv2.threshold(V[cand].reshape(-1, 1), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    m = cand & (V > max(th, 70))
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    return m


class CarSil:
    """The camera's pose from the car: its white paint in the DVR against the model's, rendered
    alone, plus the grey pattern inside it (windows, bumpers) and its red tail lights, which
    tell its front from its back. Views are rendered in batches (Renderer.render_batch): a
    render's cost is mostly its round trip, so a search scores dozens of poses at once.

    Only one Renderer per process: each makes its own GL context current, and two break each
    other (so no CarFit beside this)."""

    def __init__(self, scene_dir, session, cam, usable, keep=0.04):
        cfg = json.load(open(os.path.join(scene_dir, 'scene.json')))
        self.car = pilot_car(cfg, session)
        # the other pale cars parked there: in the picture their paint can touch this one's
        self.others = [np.array(p) for c in cfg.get('cars', []) if c.get('session') in (None, session) and c is not self.car
                       and 'box' in c and min(c.get('rgba', [0])[:3]) > (150 if max(c.get('rgba', [0])) > 1 else 0.6)
                       for p in c['en']]
        self.cam = cam
        self.usable = cv2.resize(usable.astype(np.uint8), (RW, RH), interpolation=cv2.INTER_NEAREST) > 0
        self.rend = Renderer(scene_dir, RW, RH, face=256, session=session, leave_out=('car_',))
        # a decimated copy for the searches (silhouette IoU 0.996 against the full model)
        self.rend.add_model('car', os.path.join(REPO, self.car['model']), keep=keep)
        self.ground = L.Ground(scene_dir)
        e, n = self.car['en'][0]
        self.e, self.n, self.hd = e, n, self.car['heading_deg']
        self.z = self.ground(e, n)
        self.rend.set_model('car', e, n, self.z, self.hd)
        self.centre = np.array([e, n, self.z + 0.75])
        a = np.radians(self.hd)
        self.fwd = np.array([np.sin(a), np.cos(a)])
        self.left = np.array([-np.cos(a), np.sin(a)])
        self.k9 = np.ones((9, 9), np.uint8)

    def inside(self, P, margin=0.3):
        d = np.asarray(P)[:2] - self.centre[:2]
        return abs(d @ self.fwd) < 2.0 + margin and abs(d @ self.left) < 1.0 + margin and P[2] < self.z + 1.5 + margin

    # --- the frame ---
    def above_car(self, P, q, margin_deg=6.0):
        """the pixels (RW x RH) looking higher than any part of the car can be from P (by
        margin_deg): there, white is sky or cloud, never paint"""
        if not hasattr(self, 'rays'):
            from fpv_view import unproject
            ys, xs = np.mgrid[0:RH, 0:RW]
            uv = np.stack([xs.ravel(), ys.ravel()], 1).astype(float) * (720 / RW)
            self.rays = unproject(np.zeros(3), np.array([0, 0, 0, 1.0]), self.cam, uv).reshape(RH, RW, 3)
        c = []
        for sx in (-1, 1):
            for sy in (-1, 1):
                xy = self.centre[:2] + sx * 2.05 * self.fwd + sy * 1.05 * self.left
                c.append([xy[0], xy[1], self.z + 1.55])
        d = np.array(c) - np.asarray(P, float)
        el = np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1])).max()
        if np.hypot(*(np.asarray(P)[:2] - self.centre[:2])) < 2.6:
            el = max(el, np.radians(60))                    # over the car: anything goes
        up = Rot.from_quat(q).inv().apply([0, 0, 1.0])
        return (self.rays @ up) > np.sin(min(el + np.radians(margin_deg), np.radians(89)))

    def other_cars(self, P, q):
        """the pixels of the other pale cars seen from P, less what this car covers"""
        out = np.zeros((RH, RW), np.uint8)
        for en in self.others:
            if np.hypot(*(np.asarray(P)[:2] - en)) < 4:
                continue
            z = self.ground(*en)
            a = np.arange(0, 2 * np.pi, np.pi / 6)
            pts = [[en[0] + 1.9 * np.cos(x), en[1] + 1.9 * np.sin(x), z + h] for x in a for h in (0.0, 1.5)]
            uv, front = project(P, q, self.cam, pts, size=(RW, RH))
            if front.all() and np.abs(uv).max() < 4 * RW:
                cv2.fillConvexPoly(out, cv2.convexHull(uv.astype(np.int32)), 1)
        if out.any():
            sil = (self.render_rgb(P, q).max(2) > 2).astype(np.uint8)
            out[cv2.dilate(sil, np.ones((7, 7), np.uint8)) > 0] = 0
        return out > 0

    def prep(self, frame, sky, exclude=None):
        """the frame's white paint (its blobs labelled), grey and red, for scoring; exclude:
        pixels that can't be the car (above_car())"""
        dw = white_mask(frame, sky) & self.usable
        if exclude is not None:
            dw &= ~exclude
        n, lab, st, _ = cv2.connectedComponentsWithStats(dw.astype(np.uint8))
        hsv = cv2.cvtColor(cv2.resize(frame, (RW, RH), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2HSV)
        red = ((hsv[..., 0] < 8) | (hsv[..., 0] > 170)) & (hsv[..., 1] > 110) & (hsv[..., 2] > 70) & self.usable
        if exclude is not None:
            red &= ~exclude
        fd = dict(white=dw, grey=grey(frame), lab=lab, areas=st[:, cv2.CC_STAT_AREA].astype(np.int64),
                  red=red, red_d=cv2.dilate(red.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0, size=(RW, RH),
                  usable=self.usable, sky=cv2.resize(sky.astype(np.uint8), (RW, RH), interpolation=cv2.INTER_NEAREST) > 0)
        # half size, for the searches' first rounds
        hw, hh = RW // 2, RH // 2
        dw2 = cv2.resize(dw.astype(np.uint8), (hw, hh), interpolation=cv2.INTER_AREA) > 0
        n2, lab2, st2, _ = cv2.connectedComponentsWithStats(dw2.astype(np.uint8))
        red2 = cv2.resize(red.astype(np.uint8), (hw, hh), interpolation=cv2.INTER_AREA) > 0
        fd['half'] = dict(sky=cv2.resize(sky.astype(np.uint8), (hw, hh), interpolation=cv2.INTER_NEAREST) > 0, white=dw2, grey=cv2.resize(fd['grey'], (hw, hh), interpolation=cv2.INTER_AREA), lab=lab2,
                          areas=st2[:, cv2.CC_STAT_AREA].astype(np.int64), red=red2,
                          red_d=cv2.dilate(red2.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0, size=(hw, hh),
                          usable=cv2.resize(self.usable.astype(np.uint8), (hw, hh), interpolation=cv2.INTER_NEAREST) > 0)
        return fd

    # --- the views ---
    def views(self, poses, size=None):
        return self.rend.render_batch(poses, self.cam, size=size)

    def score_img(self, fd, img):
        """(score, visible car pixels) of one rendered view against the frame"""
        f = img.astype(np.float32) * (1 / 255)
        lum = f @ np.array([0.299, 0.587, 0.114], np.float32)
        sil = img.max(2) > 2
        u = fd['usable']
        m = sil & u
        scale = (RW * RH) / (fd['size'][0] * fd['size'][1])
        vis = int(m.sum() * scale)
        if vis < 30:
            return -1.0, vis
        a = m & (lum > 0.3)
        # IoU against the DVR's white blobs the render touches, whole: a render smaller than
        # the car can't hide in its middle
        labs = fd['lab'][a]
        hit = labs[labs > 0]
        inter = len(hit)
        B = int(fd['areas'][np.unique(hit)].sum()) if inter else 0
        iou = inter / max(int(a.sum()) + B - inter, 1)
        # the grey pattern only counts where the paint overlaps: alone, a white roof matches a
        # bright sky as well as the car
        sc = iou + 0.5 * max(zncc(lum, fd['grey'], m), 0.0) * min(1.0, iou / 0.4)
        # the car hides the sky: what is plainly sky under the render counts against it
        sc -= float((fd['sky'] & m).sum()) / max(int(m.sum()), 1)
        r, g, b = f[..., 0], f[..., 1], f[..., 2]
        rr = m & (r > 0.25) & (r > 1.8 * g) & (r > 1.8 * b)               # the tail lights
        half = fd['size'][0] < RW
        reach = cv2.dilate(sil.astype(np.uint8), np.ones((5, 5), np.uint8) if half else self.k9) > 0
        rd = fd['red'] & reach
        nr, nd = int(rr.sum()), int(rd.sum())
        if (nr + nd) * scale >= 6:
            got = (cv2.dilate(rr.astype(np.uint8), np.ones((3, 3) if half else (5, 5), np.uint8)) > 0)[rd].mean() if nd else 0.0
            stray = 1.0 - fd['red_d'][rr].mean() if nr else 0.0
            sc += 0.3 * float(got) - 0.3 * float(stray)
        return float(sc), vis

    def check(self, H, frame, P, q):
        """what the score can't tell, for a fitted pose: (the share of the sky's edge that lies on
        the horizon this attitude gives, the share of the car's outline that is plainly sky)"""
        up = Rot.from_quat(q).inv().apply([0, 0, 1.0])
        share, u, _ = H.fit(frame, near=up, within_deg=4)
        sil = (self.render_rgb(P, q).max(2) > 2) & self.usable
        sky = cv2.resize(H.sky_mask(frame, up).astype(np.uint8), (RW, RH), interpolation=cv2.INTER_NEAREST) > 0
        return (float(share) if u is not None else 0.0), float((sky & sil).sum()) / max(int(sil.sum()), 1)

    def scores(self, fd, poses, half=False):
        f = fd['half'] if half else fd
        imgs = self.views(poses, f['size'] if half else None)
        out = [self.score_img(f, im) for im in imgs]
        return np.array([o[0] for o in out]), np.array([o[1] for o in out])

    def score(self, fd, P, q):
        s, v = self.scores(fd, [(P, q)])
        return float(s[0]), int(v[0])

    def render_rgb(self, P, q):
        return self.views([(P, q)])[0]

    # --- searches ---
    @staticmethod
    def with_yaw(q_level, psi):
        return (Rot.from_rotvec([0, 0, psi]) * Rot.from_quat(q_level)).as_quat()

    def aim(self, q_level, blob_uv, P):
        """the yaw that puts the car's centre under blob_uv (RW x RH pixels) from P, and the
        height that matches the blob's elevation"""
        from fpv_view import unproject
        ray = unproject(np.zeros(3), q_level, self.cam, np.array([blob_uv], float) * (720 / RW))[0]
        d = self.centre - P
        el = np.arctan2(ray[2], np.hypot(ray[0], ray[1]))
        z = self.centre[2] - np.hypot(d[0], d[1]) * np.tan(el)
        psi = np.arctan2(d[1], d[0]) - np.arctan2(ray[1], ray[0])
        return psi, z

    def blob_of(self, fd, P=None, q=None):
        """the white blob the car should be: the one a view from (P, q) overlaps most, else the
        largest; its centre in RW x RH pixels, or None"""
        if len(fd['areas']) < 2:
            return None
        k = 1 + int(np.argmax(fd['areas'][1:]))
        if P is not None:
            sil = self.views([(P, q)])[0].max(2) > 2
            labs = fd['lab'][sil & (fd['lab'] > 0)]
            if len(labs):
                k = int(np.bincount(labs).argmax())
        if fd['areas'][k] < 40:
            return None
        ys, xs = np.nonzero(fd['lab'] == k)
        return np.array([xs.mean(), ys.mean()])

    def init(self, fd, q_level, radii=(2, 2.5, 3, 3.5, 4, 5, 6.5, 8, 10, 13, 16, 20), step_deg=6, blob=None, near=None):
        """the camera's place found from nothing but the levelled attitude: range and bearing
        around the car (the height and yaw follow from its white blob); [(score, P, q)] best
        first. near: (P0, radius) keeps only places that close to P0"""
        if blob is None:
            blob = self.blob_of(fd)
        if blob is None:
            return []
        cands = []
        for r in radii:
            for bb in np.radians(np.arange(0, 360, step_deg)):
                P = self.centre + r * np.array([np.sin(bb), np.cos(bb), 0])
                psi, z = self.aim(q_level, blob, P)
                for dpsi in np.radians((-24, -12, 0, 12, 24)) if r < 4 else (0.0,):
                    for dz in (-0.6, 0, 0.6) if r < 4 else (0.0,):
                        P2 = np.array([P[0], P[1], z + dz])
                        zg = self.ground(P2[0], P2[1])
                        if P2[2] < zg + 0.03 or P2[2] > zg + 40 or self.inside(P2):
                            continue
                        if near is not None and np.linalg.norm(P2 - near[0]) > near[1]:
                            continue
                        cands.append((P2, self.with_yaw(q_level, psi + dpsi)))
        out = []
        for i in range(0, len(cands), 64):
            sc, _ = self.scores(fd, cands[i:i + 64], half=True)
            out += [(s, P, q) for s, (P, q) in zip(sc, cands[i:i + 64])]
        out.sort(key=lambda c: -c[0])
        return out

    def reacquire(self, fd, Pp, qp, radius=2.0):
        """a coasting track's search: init()'s places (finer near the car) within radius of the
        prediction, aimed at the blob the predicted view overlaps; [(score, P, q)] best first"""
        blob = self.blob_of(fd, Pp, qp)
        if blob is None:
            return []
        r = np.linalg.norm(Pp[:2] - self.centre[:2])
        radii = np.arange(max(1.6, r - radius), r + radius + 1e-6, 0.4)
        return self.init(fd, qp, radii=tuple(radii), step_deg=4, blob=blob, near=(Pp, radius + 0.6))

    def turned(self, P, q):
        """the pose half a turn about the car: nearly the same outline, the other end in view"""
        Z = Rot.from_rotvec([0, 0, np.pi])
        P2 = self.centre + Z.apply(np.asarray(P, float) - self.centre)
        P2[2] = max(P2[2], self.ground(P2[0], P2[1]) + 0.05)
        return P2, (Z * Rot.from_quat(q)).as_quat()

    def facing(self, H, frame, P, q):
        """how much better the pose fits than its turned twin, both refined: over 0 the car's
        nose is where the pose has it, under 0 it is back to front"""
        up = Rot.from_quat(q).inv().apply([0, 0, 1.0])
        fd = self.prep(frame, H.sky_mask(frame, up), self.above_car(P, q) | self.other_cars(P, q))
        s = [self.refine(fd, P_, q_, prior=(P_, q_, 1.0, 15.0, 2.0))[0] for P_, q_ in ((P, q), self.turned(P, q))]
        return s[0] - s[1]

    def refine(self, fd, P, q, steps=((0.3, 2.0), (0.1, 0.7), (0.04, 0.25)), prior=None, rng=None, extra=12):
        """batched pattern search on the camera's place and attitude (east, north, up; roll,
        pitch, yaw about its own axes), each round the 12 axis steps plus `extra` random ones.
        prior: (P0, q0, sigma_m, sigma_deg) pulls toward a prediction, so a view that hardly
        shows the car doesn't wander. Returns (score, P, q, visible pixels)"""
        rng = rng or np.random.default_rng(0)

        if prior is not None:
            P0, q0, sm, sd = prior[:4]
            st = prior[4] if len(prior) > 4 else sd             # the tilt's own sigma (horizon)
            R0 = Rot.from_quat(q0)
            up0 = R0.inv().apply([0, 0, 1.0])

        def pen(P_, q_):
            if prior is None:
                return 0.0
            R_ = Rot.from_quat(q_)
            tilt = np.degrees(np.arccos(np.clip(R_.inv().apply([0, 0, 1.0]) @ up0, -1, 1)))
            dth = np.degrees((R_ * R0.inv()).magnitude())
            yaw = np.sqrt(max(dth * dth - tilt * tilt, 0.0))
            return 0.02 * (np.sum((P_ - P0) ** 2) / sm ** 2 + tilt ** 2 / st ** 2 + yaw ** 2 / sd ** 2)

        best = None
        for level, (sp, sa) in enumerate(steps):
            half = level < len(steps) - 1
            if best is None or level == len(steps) - 1:
                # (re)score the current best at this round's size
                P0_, q0_ = (P, q) if best is None else (best[1], best[2])
                s0, v0 = self.scores(fd, [(P0_, q0_)], half=half)
                best = (s0[0] - pen(P0_, q0_), P0_, q0_, int(v0[0]))
            for _ in range(6):
                D = np.vstack([np.eye(6), -np.eye(6), rng.normal(0, 0.6, (extra, 6))])
                cands = []
                for d in D:
                    P2 = best[1] + d[:3] * sp
                    if self.inside(P2) or P2[2] < self.ground(P2[0], P2[1]) + 0.02:
                        continue
                    q2 = (Rot.from_quat(best[2]) * Rot.from_rotvec(d[3:] * np.radians(sa))).as_quat()
                    cands.append((P2, q2))
                if not cands:
                    break
                sc, vis = self.scores(fd, cands, half=half)
                tot = np.array([c - pen(P2, q2) for c, (P2, q2) in zip(sc, cands)])
                k = int(np.argmax(tot))
                if tot[k] <= best[0] + 1e-4:
                    break
                best = (tot[k], cands[k][0], cands[k][1], int(vis[k]))
        s, _ = self.score(fd, best[1], best[2])
        return s, best[1], best[2], best[3]


class CarFit:
    """renders of the scene with the car placed anywhere, compared with DVR frames near it"""

    def __init__(self, scene_dir, session, model_path):
        self.cam = L.load_camera(scene_dir)
        self.rend = Renderer(scene_dir, RW, RH, session=session, leave_out=('car_',))
        self.rend.add_model('car', model_path)
        self.ground = L.Ground(scene_dir)

    def car_box(self, pos, q, e, n, hd):
        """the car's 8 corners projected (RW x RH pixels), and whether all are in front"""
        a = np.radians(hd)
        fwd, left = np.array([np.sin(a), np.cos(a), 0]), np.array([-np.cos(a), np.sin(a), 0])
        z = self.ground(e, n)
        pts = [np.array([e, n, z]) + fwd * dl + left * dw + np.array([0, 0, h])
               for dl in (-2.0, 2.0) for dw in (-1.0, 1.0) for h in (0.0, 1.5)]
        uv, front = project(pos, q, self.cam, np.array(pts))
        return uv * [RW / 720, RH / 480], front.all()

    def frame_data(self, frame, usable, pos, q, e, n, hd):
        uv, ok = self.car_box(pos, q, e, n, hd)
        if not ok:
            return None
        c = uv.mean(0)
        size = np.ptp(uv, axis=0).max()
        r = max(16.0, 1.6 * size)
        x0, x1 = int(max(c[0] - r, 0)), int(min(c[0] + r, RW))
        y0, y1 = int(max(c[1] - r, 0)), int(min(c[1] + r, RH))
        if x1 - x0 < 16 or y1 - y0 < 16:
            return None
        m = np.zeros((RH, RW), bool)
        m[y0:y1, x0:x1] = True
        m &= cv2.resize(usable.astype(np.uint8), (RW, RH), interpolation=cv2.INTER_NEAREST) > 0
        return dict(pos=pos, q=q, feat=band(grey(frame)), mask=m, size=size)

    def score(self, fd, e, n, hd, slide=True):
        """the rendered car against the frame. slide: the car's patch is slid over the frame
        (by up to its size) and the best place kept, so a small error of the camera's pose (a
        degree is a metre at 60 m) doesn't count: only the car's own shape and shading do"""
        self.rend.set_model('car', e, n, self.ground(e, n), hd)
        img = band(grey(self.rend.render_rgb(fd['pos'], fd['q'], self.cam)))
        if not slide:
            return zncc(img, fd['feat'], fd['mask'])
        uv, _ = self.car_box(fd['pos'], fd['q'], e, n, hd)
        x0, y0 = np.floor(uv.min(0) - 2).astype(int)
        x1, y1 = np.ceil(uv.max(0) + 2).astype(int)
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, RW), min(y1, RH)
        if x1 - x0 < 6 or y1 - y0 < 6:
            return -1.0
        tpl = img[y0:y1, x0:x1]
        r = int(max(4, 0.6 * max(x1 - x0, y1 - y0)))
        X0, Y0, X1, Y1 = max(x0 - r, 0), max(y0 - r, 0), min(x1 + r, RW), min(y1 + r, RH)
        area = fd['feat'][Y0:Y1, X0:X1]
        if area.shape[0] < tpl.shape[0] or area.shape[1] < tpl.shape[1]:
            return -1.0
        res = cv2.matchTemplate(area.astype(np.float32), tpl.astype(np.float32), cv2.TM_CCOEFF_NORMED)
        return float(np.nan_to_num(res, nan=-1).max())

    def slide_offset(self, fd, e, n, hd):
        """where score()'s slide put the car in this frame, in RW x RH pixels"""
        img = band(grey(self.rend.render_rgb(fd['pos'], fd['q'], self.cam)))
        uv, _ = self.car_box(fd['pos'], fd['q'], e, n, hd)
        x0, y0 = np.floor(uv.min(0) - 2).astype(int)
        x1, y1 = np.ceil(uv.max(0) + 2).astype(int)
        x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, RW), min(y1, RH)
        tpl = img[y0:y1, x0:x1]
        r = int(max(4, 0.6 * max(x1 - x0, y1 - y0)))
        X0, Y0, X1, Y1 = max(x0 - r, 0), max(y0 - r, 0), min(x1 + r, RW), min(y1 + r, RH)
        res = cv2.matchTemplate(fd['feat'][Y0:Y1, X0:X1].astype(np.float32), tpl.astype(np.float32), cv2.TM_CCOEFF_NORMED)
        _, _, _, loc = cv2.minMaxLoc(np.nan_to_num(res, nan=-1))
        return np.array([X0 + loc[0] - x0, Y0 + loc[1] - y0])

    def outline(self, fd, e, n, hd):
        """the car's outline in RW x RH pixels (contours of renders with and without it)"""
        self.rend.hide_model('car')
        none = self.rend.render_rgb(fd['pos'], fd['q'], self.cam).copy()
        self.rend.set_model('car', e, n, self.ground(e, n), hd)
        withc = self.rend.render_rgb(fd['pos'], fd['q'], self.cam)
        m = (np.abs(withc - none).max(2) > 0.02).astype(np.uint8)
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        return cs


def heading(scene_dir, session_dir, boot=None, log=None, t_from=None, t_to=None, write=False):
    session = os.path.basename(os.path.abspath(session_dir))
    cfg = scene_mod.load(scene_dir)
    car = pilot_car(cfg, session)
    e0, n0 = scene_mod.feature_points(cfg, car)[0]
    hd0 = float(car.get('heading_deg', 0))
    fit = CarFit(scene_dir, session, os.path.join(REPO, car['model']))
    frames = []
    for b in L.boots([session_dir]):
        if boot is not None and b.boot != boot or not b.video:
            continue
        tracks = L.load_track(scene_dir, session_dir, b.boot)
        video = os.path.join(b.sess_dir, b.video['file'])
        usable = L.osd_mask(video)
        vid = L.Video(video)
        for lg, tr in tracks.items():
            if log is not None and lg != log:
                continue
            for i in np.flatnonzero(tr['trusted']):
                vt = b.vt(tr['fc'][i])
                if (t_from is not None and vt < t_from) or (t_to is not None and vt > t_to):
                    continue
                if np.linalg.norm(tr['pos'][i][:2] - [e0, n0]) > 60:
                    continue
                fr = vid.get(vt)
                fd = fr is not None and fit.frame_data(fr, usable, tr['pos'][i], tr['q'][i], e0, n0, hd0)
                if fd and fd['size'] >= 15:
                    fd.update(vt=vt, frame=fr)
                    frames.append(fd)
    if not frames:
        raise SystemExit('no trusted frame sees the car')
    print(f'{len(frames)} frames: ' + ', '.join(f"{f['vt']:.1f} s ({f['size']:.0f} px)" for f in frames))

    def total(e, n, hd):
        return float(np.mean([fit.score(f, e, n, hd) for f in frames]))

    # the heading, every 2 degrees then every 0.5 (the car's place is kept: the slide absorbs
    # it, and the frames' poses don't pin it better than the unprojected guess)
    e, n = e0, n0
    scan = [(total(e, n, hd), hd) for hd in np.arange(0, 360, 2.0)]
    s, hd = max(scan)
    for h in np.arange(hd - 2, hd + 2.01, 0.5):
        c = total(e, n, h)
        if c > s:
            s, hd = c, h
    hd %= 360
    e180, n180, hd180 = e, n, (hd + 180) % 360
    s180 = max(total(e, n, h) for h in np.arange(hd180 - 10, hd180 + 10.01, 2.0))
    side = max((c, h) for c, h in scan if min(abs(h - hd) % 360, 360 - abs(h - hd) % 360) > 45 and
               min(abs(h - hd180) % 360, 360 - abs(h - hd180) % 360) > 45)
    print('heading scan (every 10 deg): ' + ' '.join(f'{h:.0f}:{c:.3f}' for c, h in scan[::5]))
    print(f'best away from both ends: {side[0]:.3f} at {side[1]:.0f} deg')
    print(f'car at {e:.2f} E {n:.2f} N, nose {hd:.1f} deg from north: likeness {s:.3f} '
          f'(turned round: {s180:.3f} at {e180:.2f} E {n180:.2f} N; scene.json had {e0:.1f} E {n0:.1f} N, {hd0:.0f} deg)')
    out = os.path.join(WORK, 'scene', 'car_heading')
    os.makedirs(out, exist_ok=True)
    sheet = []
    for f in frames:
        img = cv2.resize(f['frame'], (RW * 2, RH * 2))
        for (ee, nn, hh), col in (((e180, n180, hd180), (0, 140, 255)), ((e, n, hd), (0, 255, 0))):
            # drawn where the slide put it in this frame
            fit.rend.set_model('car', ee, nn, fit.ground(ee, nn), hh)
            sh = fit.slide_offset(f, ee, nn, hh)
            for c in fit.outline(f, ee, nn, hh):
                cv2.drawContours(img, [(c + sh) * 2], -1, col, 1, cv2.LINE_AA)
        uv, _ = fit.car_box(f['pos'], f['q'], e, n, hd)
        cc = (uv.mean(0) * 2).astype(int)
        r = int(max(40, 2.2 * f['size'] * 2))
        crop = img[max(cc[1] - r, 0):cc[1] + r, max(cc[0] - r, 0):cc[0] + r]
        crop = cv2.resize(crop, (300, 300), interpolation=cv2.INTER_CUBIC)
        cv2.putText(crop, f"{f['vt']:.1f} s", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        sheet.append(crop)
    while len(sheet) % 4:
        sheet.append(np.zeros_like(sheet[0]))
    cv2.imwrite(os.path.join(out, f'{session}.jpg'), np.vstack([np.hstack(sheet[i:i + 4]) for i in range(0, len(sheet), 4)]))
    print('overlays (green: the fit, orange: turned round):', os.path.join(out, f'{session}.jpg'))
    res = dict(en=[round(e, 2), round(n, 2)], heading_deg=round(hd, 1), likeness=round(s, 4),
               turned_round=dict(en=[round(e180, 2), round(n180, 2)], heading_deg=round(hd180, 1), likeness=round(s180, 4)),
               frames=[round(f['vt'], 2) for f in frames])
    json.dump(res, open(os.path.join(out, f'{session}.json'), 'w'), indent=1)
    if write:
        raw = json.load(open(os.path.join(scene_dir, 'scene.json')))
        for c in raw['cars']:
            if c.get('name') == car.get('name') and c.get('session') == car.get('session'):
                c['en'] = [[round(e, 2), round(n, 2)]]
                c.pop('px', None)
                c['heading_deg'] = round(hd, 1)
                c['pose_note'] = f"fitted by car_pose.py heading to {len(frames)} DVR frames (likeness {s:.3f}, turned round {s180:.3f})"
        json.dump(raw, open(os.path.join(scene_dir, 'scene.json'), 'w'), indent=1)
        print('scene.json updated: rebuild the scene')
    return res


# --- the tracker -------------------------------------------------------------

SEED_MIN = 0.85      # a fit from nothing this good starts a track
SEED_MARGIN = 0.15   # ...if the best fit elsewhere (> 2 m away) is this much worse
KEEP_MIN = 0.45      # a tracked frame whose car fits this well counts as seen
MIN_VIS = 80         # ...and shows at least this many of its pixels (of RW x RH)
# The score alone believes a car drawn over a bright sky (1.00 at worst). On 26 good and 26 wrong
# fits of 2026-12-27, told apart by eye: the good had at most 2 % of the outline on sky and a
# horizon share of 0.36 up where a horizon was in view; the wrong failed one or the other.
SKY_MAX = 0.03
HORIZON_MIN = 0.35
UNCONFIRMED = 0.5    # s a track may go on without the horizon confirming its attitude (flips)
TRUST_FIT = 0.7      # a fit good enough to use as a measurement (path())
MAX_COAST = 2.0      # s without the car before a track ends
REACQUIRE = 0.2      # s coasting before searching around the prediction (every 5 frames)
RELOCK_MIN = 0.7     # ...and the fit it must reach, showing RELOCK_VIS pixels, to count
RELOCK_VIS = 250


class Frames:
    """video frames, forward as they come and backward in decoded chunks (seeking each frame
    of this codec is slow)"""

    def __init__(self, path, chunk=4.0):
        self.v = L.Video(path)
        self.chunk = chunk
        self.cache = {}

    def get(self, t, backward=False):
        k = int(round(t * self.v.fps))
        if k in self.cache:
            return self.cache[k]
        if not backward:
            return self.v.get(t)
        self.cache = {}
        for kk in range(max(k - int(self.chunk * self.v.fps), 0), k + 1):
            fr = self.v.get(kk / self.v.fps)
            if fr is None:
                break
            self.cache[kk] = fr.copy()
        return self.cache.get(k)


def log_spans(b, t_from=None, t_to=None):
    v = b.video
    out = []
    for f in b.flights:
        lo, hi = f.t[0] * v['slope'] + v['intercept'], f.t[-1] * v['slope'] + v['intercept']
        lo, hi = max(lo, t_from if t_from is not None else lo), min(hi, t_to if t_to is not None else hi)
        if hi > lo + 0.5:
            out.append((lo, hi))
    return out


def seed_at(K, H, b, frames, t):
    """a fit from nothing at t, or None: (score, P, q, runner-up score)"""
    fr = frames.get(t)
    qg = b.q_at(b.fc(t))
    if fr is None or qg is None:
        return None
    share, u, _ = H.fit(fr)
    if u is None or share < 0.7:
        return None
    fd = K.prep(fr, H.sky_mask(fr))
    cands = K.init(fd, L.level_q(qg, u))
    if not cands:
        return None
    res = sorted([K.refine(fd, P, q) for _, P, q in cands[:6]], key=lambda c: -c[0])
    # the six best may all see the car from one end: its turned twin always competes
    res.append(K.refine(fd, *K.turned(res[0][1], res[0][2])))
    res.sort(key=lambda c: -c[0])
    best = res[0]
    others = [r for r in res[1:] if np.linalg.norm(r[1] - best[1]) > 2.0]
    return best, (others[0] if others else None)


def trial(K, H, b, frames, t, hyp, hz):
    """how well a seed's pose keeps fitting 10 frames on (and back): the mean fit"""
    sc = []
    for dt in (1.0 / hz, -1.0 / hz):
        tr = run(K, H, b, frames, t, hyp[1], hyp[2], dt, t + 30 * dt, say=lambda m: None, max_frames=10)
        sc += [e['s'] if e['st'] == 'car' else 0.0 for e in tr] + [0.0] * (10 - len(tr))
    return float(np.mean(sc))


def run(K, H, b, frames, t0, P, q, dt, t_end, say=print, max_frames=None):
    """follow the car from a pose at t0, one frame every |dt| s toward t_end (dt < 0: back in
    time). The gyro carries the attitude, the accelerometer and the last velocity the place;
    the horizon levels it; the car's fit corrects it all. Ends after MAX_COAST s unseen."""
    qg = b.q_at(b.fc(t0))
    Cw = Rot.from_quat(q) * Rot.from_quat(qg).inv()        # the gyro's error, world frame
    V = np.zeros(3)
    lost, n_seen = 0.0, 0
    out = []
    since_ok = 0.0                                         # s since the horizon agreed
    hist = []                                              # (t, fitted P, world accel) when seen
    t = t0
    while True:
        t = t + dt
        if (dt > 0 and t > t_end) or (dt < 0 and t < t_end):
            break
        at = b.at(b.fc(t))
        fr = frames.get(t, backward=dt < 0)
        if at is None or fr is None:
            break
        li, k = at
        qg = b.q[li][k] / np.linalg.norm(b.q[li][k])
        qp = (Cw * Rot.from_quat(qg)).as_quat()
        aw = Rot.from_quat(qp).apply(b.flights[li].acc[k] * 9.81) - np.array([0, 0, 9.81])
        Pp = P + V * dt + 0.5 * aw * dt * dt
        Vp = V + aw * dt
        up = Rot.from_quat(qp).inv().apply([0, 0, 1.0])
        share, uf, _ = H.fit(fr, near=up, within_deg=4)
        level = uf is not None and share > 0.6
        if not level:
            # the tilt may have drifted further than the narrow window: a wide look, trusted
            # only when the horizon is clear
            share, uf, _ = H.fit(fr, near=up, within_deg=25)
            level = uf is not None and share > 0.75
        if level:
            qp = L.level_q(qp, uf)
            up = uf
        sky = H.sky_mask(fr, up)
        tilt_sd = 1.5 if level else 6.0
        fd = K.prep(fr, sky, K.above_car(Pp, qp) | K.other_cars(Pp, qp))
        if lost == 0:
            steps, sm, sd = ((0.1, 1.0), (0.035, 0.35), (0.012, 0.12)), 0.15, 2.0
        else:
            steps, sm, sd = ((0.4, 4.0), (0.12, 1.2), (0.04, 0.4)), 0.15 + lost, 2.0 + 10 * lost
        sc, P2, q2, vis = K.refine(fd, Pp, qp, steps=steps, prior=(Pp, qp, sm, sd, tilt_sd))
        if (sc < KEEP_MIN or vis < MIN_VIS) and lost >= REACQUIRE and int(round(lost / abs(dt))) % 5 == 0:
            for _, Pc, qc in K.reacquire(fd, Pp, qp, radius=min(1.0 + 3 * lost, 5.0))[:4]:
                r = K.refine(fd, Pc, qc, steps=((0.1, 1.0), (0.035, 0.35)), prior=(Pp, qp, sm, sd, tilt_sd))
                if r[0] > sc:
                    sc, P2, q2, vis = r
        need, need_vis = (KEEP_MIN, MIN_VIS) if lost < 0.5 else (RELOCK_MIN, RELOCK_VIS)
        hz = sky_under = 0.0
        seen = sc >= need and vis >= need_vis
        if seen:
            hz, sky_under = K.check(H, fr, P2, q2)
            since_ok = 0.0 if hz >= HORIZON_MIN else since_ok + abs(dt)
            seen = sky_under <= SKY_MAX and since_ok <= UNCONFIRMED
        if seen:
            hist.append((t, P2.copy(), aw))
            hist = [h for h in hist if abs(h[0] - t) <= 0.4][-12:]
            V = velocity(hist, Vp)
            P, q = P2, q2
            lost, st = 0.0, 'car'
            n_seen += 1
        else:
            P, q, V = Pp.copy(), qp, Vp
            floor = K.ground(P[0], P[1]) + 0.03
            if P[2] < floor:                                # not under the ground
                P[2], V = floor, V * np.array([1, 1, 0])
            lost += abs(dt)
            st = 'coast'
        Cw = Rot.from_quat(q) * Rot.from_quat(qg).inv()
        out.append(dict(t=round(t, 4), P=P.copy(), q=np.array(q), s=sc, vis=vis, st=st, hz=hz, sky=sky_under))
        if os.environ.get('CAR_TRACK_DEBUG'):
            say(f'      {t:.3f} {st} {sc:.2f} vis {vis} pred {np.round(Pp, 2)} got {np.round(P2, 2)} V {np.round(V, 1)} a {np.round(aw, 1)}')
        if len(out) % 30 == 0:
            say(f'    {t:7.2f} s {st:5s} fit {sc:.2f} at {P[0]:6.2f} {P[1]:6.2f} {P[2]:5.2f}, '
                f'{np.linalg.norm(V):4.1f} m/s')
        if lost > MAX_COAST or (max_frames and len(out) >= max_frames):
            break
    while out and out[-1]['st'] == 'coast':
        out.pop()
    return out


def velocity(hist, fallback):
    """the velocity now from the last fits: least squares of P = P_now + V tau + a tau^2 / 2
    (tau the time back from now, a their mean measured acceleration). One fit's error no
    longer feeds the next prediction, as a filter's correction did"""
    if len(hist) < 4:
        return fallback
    t_now = hist[-1][0]
    tau = np.array([h[0] - t_now for h in hist])
    if np.ptp(tau) < 0.08:
        return fallback
    a = np.mean([h[2] for h in hist], 0)
    Y = np.array([h[1] for h in hist]) - 0.5 * np.outer(tau * tau, a)
    A = np.stack([np.ones_like(tau), tau], 1)
    sol, *_ = np.linalg.lstsq(A, Y, rcond=None)
    V = sol[1]
    sp = np.linalg.norm(V)
    return V * (35.0 / sp) if sp > 35.0 else V


def trusted_fits(z):
    """the frames of a car_track file fit to use as measurements: a good fit, no sky under the
    car, one track or tracks that agree, and the horizon confirming the attitude within 0.3 s"""
    t = z['t']
    if not len(t):
        return np.zeros(0, bool)
    conf = t[(z['status'] == 1) & (z['horizon'] >= HORIZON_MIN)]
    k = np.searchsorted(conf, t)
    gap = np.full(len(t), np.inf)
    for j in (k - 1, k):
        in_ = (j >= 0) & (j < len(conf))
        gap[in_] = np.minimum(gap[in_], np.abs(conf[j[in_]] - t[in_]))
    return (z['status'] == 1) & (z['score'] >= TRUST_FIT) & (z['sky'] <= SKY_MAX) & (gap <= 0.3)


def merge(tracks, grid):
    """per time of the grid, the best fit of all tracks (a coast only where none saw the car);
    'conflict' where tracks that saw the car disagree by over 0.5 m"""
    by_t = {}
    for i, tr in enumerate(tracks):
        for e in tr:
            by_t.setdefault(round(e['t'], 3), []).append((i, e))
    rows = []
    for t in grid:
        es = by_t.get(round(t, 3))
        if not es:
            continue
        seen = [x for x in es if x[1]['st'] in ('car', 'seed')]
        pool = seen or es
        i, e = max(pool, key=lambda x: x[1]['s'])
        st = e['st']
        if len(seen) > 1 and max(np.linalg.norm(x[1]['P'] - e['P']) for x in seen) > 0.5:
            st = 'conflict'
        rows.append((t, e['P'], e['q'], e['s'], e['vis'], st, i, e.get('hz', 1.0), e.get('sky', 0.0)))
    return rows


def track(scene_dir, session_dir, boots=None, t_from=None, t_to=None, hz=30.0, seed_every=1.0, sheet_every=0.5):
    """the camera's pose wherever the car is in view, per boot: <work>/scene/car_track/"""
    session = os.path.basename(os.path.normpath(session_dir))
    cam = L.load_camera(scene_dir)
    out_dir = os.path.join(WORK, 'scene', 'car_track')
    os.makedirs(out_dir, exist_ok=True)
    K = None
    for b in L.boots([session_dir]):
        if (boots and b.boot not in boots) or not b.video:
            continue
        video = os.path.join(b.sess_dir, b.video['file'])
        usable = L.osd_mask(video)
        if K is None:
            K = CarSil(scene_dir, session, cam, usable)
        K.usable = cv2.resize(usable.astype(np.uint8), (RW, RH), interpolation=cv2.INTER_NEAREST) > 0
        H = L.Horizon(cam, usable)
        frames = Frames(video)
        tag = f'{session}_b{b.boot}' + (f'_{t_from or 0:.0f}-{t_to or 0:.0f}' if t_from is not None or t_to is not None else '')
        logf = open(os.path.join(out_dir, tag + '.log'), 'w')

        def say(m):
            print(m, flush=True)
            logf.write(m + '\n')
            logf.flush()
        tracks, seeds = [], []
        grid_all = []
        # finished tracks are kept as they come: a crash (the GPU driver) loses only the
        # current one; a run with the same settings goes on from there
        import pickle
        ck_path = os.path.join(out_dir, tag + '.partial.pkl')
        ck_key = (t_from, t_to, hz, seed_every)
        done_seeds = set()
        if os.path.exists(ck_path):
            ck = pickle.load(open(ck_path, 'rb'))
            if ck.get('key') == ck_key:
                tracks, seeds, done_seeds = ck['tracks'], ck['seeds'], ck['tried']
                say(f'going on from {len(tracks)} tracks ({len(done_seeds)} seed times tried)')

        def checkpoint():
            pickle.dump(dict(key=ck_key, tracks=tracks, seeds=seeds, tried=done_seeds), open(ck_path + '.tmp', 'wb'))
            os.replace(ck_path + '.tmp', ck_path)
        for lo, hi in log_spans(b, t_from, t_to):
            grid = np.round(np.arange(lo, hi, 1.0 / hz), 4)
            grid_all += grid.tolist()
            say(f'boot {b.boot}: {b.video["file"]} {lo:.1f}-{hi:.1f} s')
            step = max(1, int(round(seed_every * hz)))
            for t in grid[::step]:
                if round(float(t), 4) in done_seeds:
                    continue
                done_seeds.add(round(float(t), 4))
                if any(tr and tr[0]['t'] - 1e-6 <= t <= tr[-1]['t'] + 1e-6 and
                       any(abs(e['t'] - t) < 0.6 / hz and e['st'] != 'coast' for e in tr) for tr in tracks):
                    continue
                r = seed_at(K, H, b, frames, float(t))
                if r is None:
                    continue
                best, alt = r
                sc, P, q = best[0], best[1], best[2]
                other = alt[0] if alt else -1.0
                ok = sc >= SEED_MIN
                how = ''
                if ok and sc - other < SEED_MARGIN:
                    # two places fit alike (often the car seen from its front or its back): the
                    # one that keeps fitting the next frames wins
                    m1, m2 = trial(K, H, b, frames, float(t), best, hz), trial(K, H, b, frames, float(t), alt, hz)
                    how = f', followed: {m1:.2f} against {m2:.2f}'
                    if m2 > m1:
                        sc, P, q, other = alt[0], alt[1], alt[2], sc
                    ok = abs(m1 - m2) >= 0.1 and max(m1, m2) >= KEEP_MIN
                say(f'  seed {t:7.2f} s: fit {sc:.2f} (elsewhere {other:.2f}) at {P[0]:.2f} {P[1]:.2f} {P[2]:.2f}'
                    + how + ('' if ok else ': not used'))
                if not ok:
                    continue
                seeds.append(dict(t=float(t), s=sc, other=other, P=P.tolist()))
                fwd = run(K, H, b, frames, float(t), P, q, 1.0 / hz, hi, say)
                bwd = run(K, H, b, frames, float(t), P, q, -1.0 / hz, lo, say)
                tr = bwd[::-1] + [dict(t=float(t), P=P, q=q, s=sc, vis=0, st='seed')] + fwd
                tracks.append(tr)
                checkpoint()
                n_car = sum(e['st'] != 'coast' for e in tr)
                say(f'  track {len(tracks) - 1}: {tr[0]["t"]:.2f}-{tr[-1]["t"]:.2f} s, car seen in {n_car} of {len(tr)} frames')
        rows = merge(tracks, grid_all)
        st_code = {'seed': 1, 'car': 1, 'coast': 2, 'conflict': 3}
        np.savez(os.path.join(out_dir, tag + '.npz'),
                 t=np.array([r[0] for r in rows]), pos=np.array([r[1] for r in rows]).reshape(-1, 3),
                 q=np.array([r[2] for r in rows]).reshape(-1, 4), score=np.array([r[3] for r in rows]),
                 vis=np.array([r[4] for r in rows]), status=np.array([st_code[r[5]] for r in rows]),
                 track=np.array([r[6] for r in rows]), hz=hz,
                 horizon=np.array([r[7] for r in rows]), sky=np.array([r[8] for r in rows]))
        seen = sum(r[5] in ('car', 'seed') for r in rows)
        z = dict(np.load(os.path.join(out_dir, tag + '.npz')))
        z['trusted'] = trusted_fits(z)
        np.savez(os.path.join(out_dir, tag + '.npz'), **z)
        good = int(z['trusted'].sum())
        total = len(grid_all) / hz
        summary = dict(session=session, boot=b.boot, video=b.video['file'], seconds_logged=round(total, 1),
                       seconds_seen=round(seen / hz, 1), seconds_trusted=round(good / hz, 1), seconds_coast=round(sum(r[5] == 'coast' for r in rows) / hz, 1),
                       conflicts=int(sum(r[5] == 'conflict' for r in rows)), seeds=seeds,
                       tracks=[(tr[0]['t'], tr[-1]['t']) for tr in tracks])
        json.dump(summary, open(os.path.join(out_dir, tag + '.json'), 'w'), indent=1)
        say(f'boot {b.boot}: car seen {seen / hz:.1f} s, trusted {good / hz:.1f} s, of {total:.1f} s logged, {len(tracks)} tracks')
        if os.path.exists(ck_path):
            os.remove(ck_path)
        sheet(K, Frames(video), rows, os.path.join(out_dir, tag + '.jpg'), sheet_every)
        logf.close()


def track_jobs(scene_dir, session_dir, boots, hz, seed_every, jobs):
    """track() over whole batteries, each log cut in windows tracked side by side in their own
    processes (about 1 GB each) and joined into the battery's one file"""
    import subprocess
    session = os.path.basename(os.path.normpath(session_dir))
    out_dir = os.path.join(WORK, 'scene', 'car_track')
    os.makedirs(out_dir, exist_ok=True)
    work = []
    for b in L.boots([session_dir]):
        if (boots and b.boot not in boots) or not b.video:
            continue
        for lo, hi in log_spans(b):
            cuts = np.unique(np.round(np.linspace(np.floor(lo), np.ceil(hi), max(1, round((hi - lo) / 10)) + 1)))
            work += [(b.boot, a, c) for a, c in zip(cuts[:-1], cuts[1:])]
    todo, live, failed = list(work), [], []
    while todo or live:
        while todo and len(live) < jobs:
            w = todo.pop(0)
            log = open(os.path.join(out_dir, f'{session}_b{w[0]}_{w[1]:.0f}-{w[2]:.0f}.out'), 'w')
            live.append((w, subprocess.Popen([sys.executable, os.path.abspath(__file__), 'track', scene_dir, session_dir,
                                              '--boot', str(w[0]), '--from', str(w[1]), '--to', str(w[2]), '--hz', str(hz),
                                              '--seed-every', str(seed_every)], stdout=log, stderr=subprocess.STDOUT)))
        w, pr = live.pop(0)
        try:
            pr.wait(2)
            if pr.returncode:
                failed.append(w)
            print(f'boot {w[0]} {w[1]:.0f}-{w[2]:.0f} s: ' + ('FAILED' if pr.returncode else 'done'), flush=True)
        except subprocess.TimeoutExpired:
            live.append((w, pr))
    for boot in sorted({w[0] for w in work}):
        zs, base = [], 0
        for w in [w for w in work if w[0] == boot and w not in failed]:
            z = dict(np.load(os.path.join(out_dir, f'{session}_b{boot}_{w[1]:.0f}-{w[2]:.0f}.npz')))
            if len(z['t']):
                z['track'] = z['track'] + base
                base = int(z['track'].max()) + 1
                zs.append(z)
        if not zs:
            print(f'boot {boot}: the car was never found')
            continue
        j = {k: (hz if k == 'hz' else np.concatenate([z[k] for z in zs])) for k in zs[0]}
        np.savez(os.path.join(out_dir, f'{session}_b{boot}.npz'), **j)
        total = sum(w[2] - w[1] for w in work if w[0] == boot)
        print(f'boot {boot}: car trusted {j["trusted"].sum() / hz:.1f} s, seen {(j["status"] == 1).sum() / hz:.1f} s, of about {total:.0f} s')
    if failed:
        print('windows that failed (see their .out):', failed)


def sheet(K, frames, rows, path, every=0.5, cols=6, maxrows=40):
    """the DVR with the fitted car's outline: green seen, orange coasting, red conflict"""
    tiles = []
    last = -1e9
    for t, P, q, sc, vis, st, i, hz, sky in rows:
        if t - last < every - 1e-6:
            continue
        last = t
        fr = frames.get(t)
        if fr is None:
            continue
        g = cv2.resize(fr, (RW, RH))
        sil = (K.render_rgb(P, q).max(2) > 2).astype(np.uint8)
        cnt, _ = cv2.findContours(sil, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        col = {'car': (0, 255, 0), 'seed': (255, 255, 0), 'coast': (0, 160, 255), 'conflict': (0, 0, 255)}[st]
        cv2.drawContours(g, cnt, -1, col, 1, cv2.LINE_AA)
        cv2.putText(g, f'{t:.1f} s {st} {sc:.2f} #{i}', (4, RH - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.putText(g, f'{P[0]:.1f} E {P[1]:.1f} N {P[2]:.1f} up', (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        tiles.append(g)
    if not tiles:
        return
    pages = [tiles[i:i + cols * maxrows] for i in range(0, len(tiles), cols * maxrows)]
    for n, pg in enumerate(pages):
        while len(pg) % cols:
            pg.append(np.zeros_like(pg[0]))
        img = np.vstack([np.hstack(pg[i:i + cols]) for i in range(0, len(pg), cols)])
        cv2.imwrite(path if n == 0 else path.replace('.jpg', f'_{n + 1}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 80])


# --- the path ----------------------------------------------------------------

BRIDGE = 1.0         # s: the longest gap between sightings the accelerometer bridges
KEY_HZ = 30.0        # keyframes per second in a bridged gap
TRUST_NEAR = 0.5     # s: a keyframe this close to a sighting is trusted


def car_sigma(pos, score, centre):
    """a car fit's spread (m): it grows with the distance from the car, falls with the fit"""
    r = np.linalg.norm(np.asarray(pos)[:, :2] - centre[:2], axis=1)
    return (0.04 + 0.025 * r) / np.clip(np.asarray(score) / 0.8, 0.5, 1.3)


ACCEL_SIGMA = 2.0    # m/s^2: vibration, and 5 deg of tilt error (0.9) on top
OUTLIER = 2.5        # of a fit's own sigma
ROBUST_ITERS = 8
# The accelerometer can only vouch for a stretch that moves: a wrong pose held for a second beside
# the car agrees with it perfectly. Shorter or stiller stretches are left out.
MIN_FIXES = 10
MIN_TRAVEL = 2.0     # m
# the mean lead over the pose turned back to front. On 2026-12-27: -0.28 for one that was flipped,
# 0.17 and 0.23 for two that saw the wrong side of the car, 0.38 and up for the right ones
FACING_MIN = 0.3
MIN_KEPT = 0.4       # share of the stretch's fits the accelerometer must agree with


def path(scene_dir, session_dir, boots=None):
    """one path per log from every sighting: the car tracker's fits (car_track/) and the berm
    matches locate.py trusts, joined through gaps up to BRIDGE s by the accelerometer
    (locate.smooth). Writes <session work>/path_b<boot>.npz, which locate.load_path() and the
    drag fit read; per log: fc, pos, q, rv, trusted, source (0 bridged, 1 car, 2 berm), sigma"""
    from replay import ground_mask
    session = os.path.basename(os.path.normpath(session_dir))
    cfg = json.load(open(os.path.join(scene_dir, 'scene.json')))
    car = pilot_car(cfg, session)
    ground = L.Ground(scene_dir)
    centre = np.array([car['en'][0][0], car['en'][0][1], ground(*car['en'][0]) + 0.75])
    K = H = None
    for b in L.boots([session_dir]):
        if (boots and b.boot not in boots) or not b.video:
            continue
        cp = os.path.join(WORK, 'scene', 'car_track', f'{session}_b{b.boot}.npz')
        ct = np.load(cp) if os.path.exists(cp) else None
        berm = L.load_track(scene_dir, session_dir, b.boot)
        out, lines = {}, []
        frames = L.Video(os.path.join(session_dir, b.video['file']))
        if K is None:
            cam = L.load_camera(scene_dir)
            usable = L.osd_mask(os.path.join(session_dir, b.video['file']))
            K, H = CarSil(scene_dir, session, cam, usable), L.Horizon(cam, usable)
        t_all = np.arange(0, 3600, 0.1)
        fc_all = b.fc(t_all)
        for li, f in enumerate(b.flights):
            fixes = []                                       # fc, pos, q, sigma, source
            if ct is not None:
                sel = ct['trusted']
                fc = b.fc(ct['t'][sel])
                inl = (fc >= f.t[0]) & (fc <= f.t[-1])
                sig = car_sigma(ct['pos'][sel], ct['score'][sel], centre)
                for k in np.flatnonzero(inl):
                    fixes.append((float(fc[k]), ct['pos'][sel][k], ct['q'][sel][k], float(sig[k]), 1))
            tr = berm.get(f.log)
            if tr is not None:
                agl = np.array([p_[2] - ground(p_[0], p_[1]) for p_ in tr['pos']])
                for k in np.flatnonzero(tr['trusted']):
                    sv = (0.5 + 0.06 * max(agl[k], 0)) / max(min(tr['likeness'][k] / 0.3, 1.5), 0.2)
                    fixes.append((float(tr['fc'][k]), tr['pos'][k], tr['q'][k], float(sv), 2))
            if not fixes:
                continue
            fixes.sort(key=lambda x: x[0])
            # one fix per keyframe time: the tighter one
            uniq = []
            for x in fixes:
                if uniq and x[0] - uniq[-1][0] < 0.5 / KEY_HZ:
                    if x[3] < uniq[-1][3]:
                        uniq[-1] = x
                    continue
                uniq.append(x)
            # segments: runs of fixes no further apart than BRIDGE
            segs, cur = [], [uniq[0]]
            for x in uniq[1:]:
                if x[0] - cur[-1][0] > BRIDGE:
                    segs.append(cur)
                    cur = []
                cur.append(x)
            segs.append(cur)
            rest_all = ground_mask(f)
            dropped = 0
            cols = {k: [] for k in ('fc', 'pos', 'q', 'rv', 'trusted', 'source', 'sigma', 'rest')}
            queue, used = [(sg, False) for sg in segs], 0
            while queue:
                sg, again = queue.pop(0)
                if len(sg) < MIN_FIXES:
                    continue
                grid, meas = [], []
                for i, x in enumerate(sg):
                    grid.append(x[0])
                    meas.append(i)
                    if i + 1 < len(sg):
                        gap = sg[i + 1][0] - x[0]
                        nfill = int(gap * KEY_HZ) - 1
                        for j in range(1, nfill + 1):
                            grid.append(x[0] + gap * j / (nfill + 1))
                            meas.append(-1)
                grid = np.array(grid)
                meas = np.array(meas)
                n = len(grid)
                gk = np.clip(np.searchsorted(f.t, grid), 0, len(f.t) - 1)
                qg = b.q[li][gk] / np.linalg.norm(b.q[li][gk], axis=1, keepdims=True)
                fx = np.flatnonzero(meas >= 0)
                rv_fix = np.array([(Rot.from_quat(sg[meas[k]][2]) * Rot.from_quat(qg[k]).inv()).as_rotvec() for k in fx])
                pos_fix = np.array([sg[meas[k]][1] for k in fx])
                rv = np.stack([np.interp(grid, grid[fx], rv_fix[:, d]) for d in range(3)], 1)
                pos0 = np.stack([np.interp(grid, grid[fx], pos_fix[:, d]) for d in range(3)], 1)
                good = meas >= 0
                sig = np.ones(n)
                sig[fx] = [sg[meas[k]][3] for k in fx]
                rest = rest_all[gk]
                # the accelerometer decides between fits that disagree: a fit far from the path
                # the others and it agree on loses its weight, then its trust
                w = np.ones(n)
                for _ in range(ROBUST_ITERS):
                    X, bias = L.smooth(b, li, grid, np.hstack([pos0, rv]), np.ones(n), good & ~rest, rest,
                                       np.zeros(n), None, sigma=sig / np.sqrt(w), accel_sigma=ACCEL_SIGMA)
                    off = np.linalg.norm(X - pos0, axis=1) / sig
                    w = np.maximum(1 / (1 + (off / OUTLIER) ** 2) ** 2, 1e-4)
                keep = good & (off <= OUTLIER)
                kept = [sg[meas[k]] for k in np.flatnonzero(keep)]
                if not again:
                    dropped += int((good & ~keep).sum())
                    if len(kept) < max(MIN_FIXES, MIN_KEPT * len(sg)):
                        continue
                    # refusing fits can open a gap too long to bridge: split there, solve again
                    cut = [i + 1 for i in range(len(kept) - 1) if kept[i + 1][0] - kept[i][0] > BRIDGE]
                    if cut:                                  # with every fit in the part, refused or not
                        parts = [(kept[i][0], kept[j - 1][0]) for i, j in zip([0] + cut, cut + [len(kept)])]
                        queue[:0] = [([x for x in sg if lo_ <= x[0] <= hi_], True) for lo_, hi_ in parts]
                        continue
                if np.linalg.norm(np.diff(X, axis=0), axis=1).sum() < MIN_TRAVEL:
                    continue
                cars = [x for x in kept if x[4] == 1]
                if len(cars) >= 0.5 * len(kept):
                    lead = []
                    for x in [cars[k] for k in np.unique(np.linspace(0, len(cars) - 1, 7).astype(int))]:
                        fr = frames.get(float(np.interp(x[0], fc_all, t_all)))
                        if fr is not None:
                            lead.append(K.facing(H, fr, x[1], x[2]))
                    if not lead or np.mean(lead) < FACING_MIN:
                        t_ = np.interp([kept[0][0], kept[-1][0]], fc_all, t_all)
                        lines.append(f'  {t_[0]:.1f}-{t_[1]:.1f} s left out: front and back look alike, or it is turned '
                                     f'(lead {np.mean(lead) if lead else float("nan"):.2f})')
                        continue
                used += 1
                fx = np.flatnonzero(keep)
                if len(fx) < 3:
                    continue
                q = (Rot.from_rotvec(rv) * Rot.from_quat(qg)).as_quat()
                near_fix = np.min(np.abs(grid[:, None] - grid[fx][None, :]), 1) <= TRUST_NEAR
                near_fix &= (grid >= grid[fx[0]]) & (grid <= grid[fx[-1]])
                # a bridge through the car is wrong from the fit before it to the fit after it
                hd = np.radians(car['heading_deg'])
                nose = np.array([np.sin(hd), np.cos(hd)])
                rel = X[:, :2] - centre[:2]
                inside = (np.abs(rel @ nose) < 1.9) & (np.abs(rel @ np.array([nose[1], -nose[0]])) < 0.75) & (X[:, 2] < centre[2] + 0.5)
                for k in np.flatnonzero(inside):
                    j = np.searchsorted(fx, k)
                    near_fix[(fx[j - 1] + 1 if j else 0):(fx[j] if j < len(fx) else n)] = False
                    near_fix[k] = False
                src = np.zeros(n, int)
                src[fx] = [sg[meas[k]][4] for k in fx]
                for k_, v_ in (('fc', grid), ('pos', X), ('q', q), ('rv', rv), ('trusted', near_fix),
                               ('source', src), ('sigma', np.where(keep, sig, np.nan)), ('rest', rest)):
                    cols[k_].append(v_)
            if not cols['fc']:
                continue
            for k_, v_ in cols.items():
                out[f'l{f.log}_{k_}'] = np.concatenate(v_)
            fcs = out[f'l{f.log}_fc']
            tru = out[f'l{f.log}_trusted']
            dts = np.diff(fcs)
            secs = float(np.sum(dts[tru[1:] & tru[:-1] & (dts < 0.1)]))
            srcs = out[f'l{f.log}_source']
            lines.append(f'  log {f.log}: {secs:.1f} s trusted in {used} stretches '
                         f'({int((srcs == 1).sum())} car fits, {int((srcs == 2).sum())} berm matches; {dropped} fits the accelerometer refused)')
        if out:
            p = os.path.join(L.session_work(session_dir), f'path_b{b.boot}.npz')
            np.savez(p, **out)
            print(f'boot {b.boot}: {p}')
            print('\n'.join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('heading')
    a.add_argument('scene_dir')
    a.add_argument('session')
    a.add_argument('--boot', type=int)
    a.add_argument('--log', type=int)
    a.add_argument('--from', dest='t_from', type=float, help='video seconds')
    a.add_argument('--to', dest='t_to', type=float)
    a.add_argument('--write', action='store_true', help='put the result in scene.json')
    a = sub.add_parser('track')
    a.add_argument('scene_dir')
    a.add_argument('session')
    a.add_argument('--boot', type=int, action='append', help='only these boots (repeatable)')
    a.add_argument('--from', dest='t_from', type=float, help='video seconds')
    a.add_argument('--to', dest='t_to', type=float)
    a.add_argument('--hz', type=float, default=30.0, help='frames tracked per second')
    a.add_argument('--seed-every', type=float, default=1.0, help='s between tries to find the car from nothing')
    a = sub.add_parser('path')
    a.add_argument('scene_dir')
    a.add_argument('session')
    a.add_argument('--boot', type=int, action='append')
    jobs_help = 'windows tracked side by side (whole batteries; about 1 GB of memory each)'
    sub.choices['track'].add_argument('--jobs', type=int, default=1, help=jobs_help)
    args = ap.parse_args()
    if args.cmd == 'path':
        path(args.scene_dir, args.session, args.boot)
    elif args.cmd == 'track' and args.jobs > 1:
        track_jobs(args.scene_dir, args.session, args.boot, args.hz, args.seed_every, args.jobs)
    elif args.cmd == 'track':
        track(args.scene_dir, args.session, args.boot, args.t_from, args.t_to, args.hz, args.seed_every)
    elif args.cmd == 'heading':
        heading(args.scene_dir, args.session, args.boot, args.log, args.t_from, args.t_to, args.write)


if __name__ == '__main__':
    main()
