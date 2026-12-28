#!/usr/bin/env python3
"""Where the real quad was: its DVR matched against renders of the scene (docs/SESSIONS.md).

The gyro gives the attitude (attitude.py) but not its heading, and nothing gives the position:
the quad has no GPS and no baro. Each DVR frame is compared with the scene as the FPV camera
would see it (fpv_view.py) from a candidate pose; the pose that looks most alike wins.

  locate.py calibrate <scene_dir> <session>...   the camera (lens, uptilt) from views of the field
  locate.py track <scene_dir> <session>...       every flight's path, 5 per second
  locate.py smooth <scene_dir> <session>...      the saved paths smoothed again (no video)
  locate.py ortho <scene_dir> <session>...       the calibration frames laid onto the ground (then rebuild)

Writes <work>/<session>/track_b<boot>.npz, <scene_dir>/camera.json (per craft camera) and
<scene_dir>/src/dvr_ortho.png. side_by_side.py shows frames beside their renders, to check by eye.
"""
import argparse
import json
import math
import os
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'training'))
sys.path.insert(0, os.path.join(HERE, '..'))
from fpv_view import Renderer, Camera  # noqa: E402
from common import session_work  # noqa: E402
import data  # noqa: E402
import attitude  # noqa: E402
from replay import ground_mask  # noqa: E402

W, H = 180, 120          # matching resolution (storage 720x480 / 4)


# --- the real quad ---------------------------------------------------------

class Boot:
    """A battery's logs with its DVR: fc time -> video time, the gyro's attitude per log."""

    def __init__(self, sess, b, fl):
        self.session, self.boot = os.path.basename(sess), b['boot']
        self.sess_dir = sess
        self.video = b.get('video')
        self.flights = [f for f in fl if f.boot == b['boot']]
        self.q = []
        for f in self.flights:
            rest = ground_mask(f)
            k0 = np.flatnonzero(f.rc[:, 3] > 1080)
            rest[:k0[0] if len(k0) else len(rest)] = True
            lvl = np.zeros_like(f.acc)
            lvl[:, 2] = np.where(f.acc[:, 2] < 0, -1.0, 1.0)
            self.q.append(attitude._integrate(f.t, np.radians(f.gyro), lvl, rest))

    @property
    def name(self):
        return f'{self.session}_b{self.boot}'

    def vt(self, fc):
        return self.video['slope'] * fc + self.video['intercept']

    def fc(self, vt):
        return (vt - self.video['intercept']) / self.video['slope']

    def at(self, fc):
        """(log index, sample index) at fc, or None between logs"""
        for i, f in enumerate(self.flights):
            if f.t[0] <= fc <= f.t[-1]:
                return i, int(np.clip(np.searchsorted(f.t, fc), 0, len(f.t) - 1))
        return None

    def q_at(self, fc):
        a = self.at(fc)
        if a is None:
            return None
        i, k = a
        f = self.flights[i]
        # interpolate between the two samples around fc (slerp is overkill at 800 Hz+)
        k1 = min(k, len(f.t) - 1)
        q = self.q[i][k1]
        return q / np.linalg.norm(q)


def boots(sessions):
    out = []
    for s in sessions:
        s = os.path.abspath(s)
        S = json.load(open(os.path.join(session_work(s), 'sync.json')))
        fl = data.flights([s])
        for b in S['boots']:
            if b.get('video') and any(f.boot == b['boot'] for f in fl):
                out.append(Boot(s, b, fl))
    return out


# --- the DVR ---------------------------------------------------------------

class Video:
    def __init__(self, path):
        self.path = path
        self.cap = cv2.VideoCapture(path)
        self.fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.n = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.pos = -1
        self.frame = None

    def get(self, vt):
        """the frame shown at video time vt (seconds); sequential reads are fast"""
        k = int(round(vt * self.fps))
        if k < 0 or k >= self.n:
            return None
        if k < self.pos or k > self.pos + 120:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, k)
            self.pos = k - 1
        while self.pos < k:
            ok, fr = self.cap.read()
            if not ok:
                return None
            self.pos += 1
            self.frame = fr
        return self.frame


def osd_mask(video, samples=240):
    """pixels to ignore: the OSD's white text (in most frames) and the picture's black border"""
    v = Video(video)
    acc = None
    dark = None
    for vt in np.linspace(1, v.n / v.fps - 1, samples):
        fr = v.get(vt)
        if fr is None:
            continue
        g = cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY).astype(np.float32)
        th = g - cv2.morphologyEx(g, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))   # thin bright strokes
        hit = (th > 40).astype(np.float32)
        acc = hit if acc is None else acc + hit
        dk = (g < 12).astype(np.float32)
        dark = dk if dark is None else dark + dk
    m = (acc / samples > 0.30) | (dark / samples > 0.9)
    m = cv2.dilate(m.astype(np.uint8), np.ones((9, 9), np.uint8))
    return m == 0           # True = usable


def prep(frame, usable):
    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
    g = cv2.resize(g, (W, H), interpolation=cv2.INTER_AREA)
    m = cv2.resize(usable.astype(np.uint8), (W, H), interpolation=cv2.INTER_NEAREST) > 0
    return g, m


# --- likeness --------------------------------------------------------------
# Band-passed grey (a difference of Gaussians), compared by normalised correlation: it keeps
# the scene's shapes (the berm's bright gravel, the road, trees) and drops what the season,
# the light and the analog camera change. Checked against a pose fixed by hand-picked berm
# corners: it peaks there in 17 of 18 perturbations, with the widest margins of six measures.
# Level 1 is coarser: a wider basin for the first steps.

LEVELS = ((2.0, 6.0), (4.0, 12.0))


def features(g):
    return [cv2.GaussianBlur(g, (0, 0), a) - cv2.GaussianBlur(g, (0, 0), b) for a, b in LEVELS]


def zncc(a, b, m):
    a, b = a[m], b[m]
    a = a - a.mean()
    b = b - b.mean()
    d = math.sqrt(float((a * a).sum() * (b * b).sum())) + 1e-9
    return float((a * b).sum() / d)


def likeness(render, target_feats, m, level=0):
    a, b = LEVELS[level]
    r = cv2.GaussianBlur(render, (0, 0), a) - cv2.GaussianBlur(render, (0, 0), b)
    return zncc(r, target_feats[level], m)


# --- poses -----------------------------------------------------------------

def pose_q(q_gyro, rv):
    """the gyro's attitude turned by rv (rotation vector, world frame: heading is its z)"""
    return (Rot.from_rotvec(rv) * Rot.from_quat(q_gyro)).as_quat()


class Matcher:
    def __init__(self, scene_dir, cam, session=None):
        self.r = Renderer(scene_dir, W, H, face=160, session=session)
        self.cam = cam
        g = np.load(os.path.join(scene_dir, 'ground.npz'))
        self.gx, self.gy, self.surf, self.terr = g['x'], g['y'], g['surface'], g['terrain']
        self.n = 0

    def ground_z(self, x, y, surface=True):
        a = self.surf if surface else self.terr
        gm = float(self.gx[1] - self.gx[0])
        j = int(np.clip(round((x - self.gx[0]) / gm), 0, len(self.gx) - 1))
        i = int(np.clip(round((self.gy[0] - y) / gm), 0, len(self.gy) - 1))
        return float(a[i, j])

    def score(self, p, qg, tf, m, cam=None, level=0):
        self.n += 1
        img = self.r.render(p[:3], pose_q(qg, p[3:6]), cam or self.cam)
        if self.r.sky_share > 0.85:
            return -1.0          # nothing but sky: says nothing
        return likeness(img, tf, m, level)


def refine(match, p0, qg, tf, m, steps, rounds=3, cam=None, bounds=None, level=0):
    """pattern search: each parameter up and down by its step, halving the steps each round"""
    p = np.array(p0, float)
    best = match.score(p, qg, tf, m, cam, level)
    st = np.array(steps, float)
    for _ in range(rounds):
        improved = True
        while improved:
            improved = False
            for i in range(len(p)):
                if st[i] == 0:
                    continue
                for d in (1, -1):
                    c = p.copy()
                    c[i] += d * st[i]
                    if bounds is not None:
                        c = bounds(c)
                    s = match.score(c, qg, tf, m, cam, level)
                    if s > best:
                        best, p, improved = s, c, True
                        break
        st /= 2
    return p, best


# --- the horizon -------------------------------------------------------------

def _sphere(n):
    i = np.arange(n) + 0.5
    ph = np.arccos(1 - 2 * i / n)
    th = np.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(th) * np.sin(ph), np.sin(th) * np.sin(ph), np.cos(ph)], 1)


class Horizon:
    """The world's up in the body frame from where the sky meets the land (any heading).

    The sky is grown from the frame's top edge through smooth bright pixels, so the white car,
    trees and the ground stop it. Each column's lowest sky pixel is a horizon point unless
    something stands in front of the horizon there (the car's roof, a tree): those points only
    lie higher. The up direction that puts the most columns within TOL of the horizon wins
    (the distant tree line sits about LIFT above the true horizon). Low down the horizon is in
    every frame, and it fixes the roll and pitch the gyro loses in flips; high frames that look
    straight down have none (no fit)."""
    TOL = np.radians(1.5)
    LIFT = np.radians(0.6)

    def __init__(self, cam, usable, cands=4000):
        from fpv_view import unproject
        self.cam, self.usable = cam, usable
        self.cands = _sphere(cands)
        ys, xs = np.mgrid[0:480, 0:720]
        self.rays_all = unproject(np.zeros(3), np.array([0, 0, 0, 1.0]), cam,
                                  np.stack([xs.ravel(), ys.ravel()], 1).astype(float)).reshape(480, 720, 3)

    def sky_mask(self, frame, up=None):
        """the sky: unsaturated, smooth (no edge nearby) and connected to the frame's top, or
        with up (the world's up in the body frame, as a track predicts it) to what lies over
        4 degrees above the horizon: upside down, the sky is at the frame's bottom"""
        g = cv2.resize(frame, (720, 480))
        hsv = cv2.cvtColor(g, cv2.COLOR_BGR2HSV)
        v = cv2.GaussianBlur(hsv[..., 2], (0, 0), 1.2)
        edges = cv2.Canny(v, 12, 36)
        edges = cv2.dilate(edges, np.ones((7, 7), np.uint8))
        sat = cv2.GaussianBlur(hsv[..., 1], (0, 0), 2)
        # the OSD's masked pixels join the sky's pieces across its text; they never count as sky
        allowed = (((sat < 70) & (edges == 0) & (hsv[..., 2] > 50)) | ~self.usable).astype(np.uint8)
        n, lab, st, _ = cv2.connectedComponentsWithStats(allowed, connectivity=4)
        keep = np.zeros(n, bool)
        if up is None:
            seeds = lab[40:70, :]
        else:
            high = (self.rays_all @ (np.asarray(up, float) / np.linalg.norm(up))) > np.sin(np.radians(4))
            seeds = lab[high & self.usable]
        for k in np.unique(seeds):
            if k and st[k, cv2.CC_STAT_AREA] > 2000:
                keep[k] = True
        return keep[lab] & self.usable

    def boundary(self, sky, frame=None, up=None):
        """the sky's edge against the land, as pixels and body-frame rays. Without up: per
        column, the lowest sky pixel (the sky on top). With up (any attitude, upside down too):
        every edge pixel of the sky mask, thinned. A point with white paint on its land side is
        a car's roof or a building, not the land's edge: dropped"""
        white = None
        if frame is not None:
            hsv = cv2.cvtColor(cv2.resize(frame, (720, 480)), cv2.COLOR_BGR2HSV)
            white = (hsv[..., 2] > 150) & (hsv[..., 1] < 60)
        if up is None:
            pts = []
            for x in range(64, 656, 6):
                col = sky[:, x]
                if col[44:60].any():
                    ys = np.flatnonzero(col)
                    y = ys.max()
                    if y < 440 and self.usable[min(y + 3, 479), x]:
                        if white is not None and white[y + 6:y + 16, max(x - 2, 0):x + 3].mean() > 0.5:
                            continue
                        pts.append((x, y))
        else:
            land = (~sky & self.usable).astype(np.uint8)
            edge = sky & (cv2.dilate(land, np.ones((3, 3), np.uint8)) > 0)
            edge[:, :40] = edge[:, 680:] = False
            edge[:30] = edge[460:] = False
            if white is not None:
                paint = cv2.dilate((white & ~sky).astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
                edge &= ~paint
            ys, xs = np.nonzero(edge)
            if len(ys) > 160:
                k = np.linspace(0, len(ys) - 1, 160).astype(int)
                ys, xs = ys[k], xs[k]
            pts = list(zip(xs, ys))
        if len(pts) < 12:
            return None, None
        pts = np.array(pts)
        return pts, self.rays_all[pts[:, 1], pts[:, 0]]

    def fit(self, frame, near=None, within_deg=None):
        """(inlier share, up in body, horizon pixels) or (0, None, None)"""
        up = near if within_deg is not None and within_deg <= 10 else None
        sky = self.sky_mask(frame, up)
        pts, r = self.boundary(sky, frame, up)
        if pts is None:
            return 0.0, None, None
        # hypotheses from pairs of horizon points (a great circle through both, lifted a little),
        # every pair of a thinned set: a grid of directions would be coarser than TOL
        rng = np.random.default_rng(0)
        n = len(r)
        i, j = np.triu_indices(n, 3)
        if len(i) > 3000:
            k = rng.choice(len(i), 3000, replace=False)
            i, j = i[k], j[k]
        C = np.cross(r[i], r[j])
        C /= np.maximum(np.linalg.norm(C, axis=1, keepdims=True), 1e-9)
        C = np.vstack([C, -C])
        C = C[C @ r.mean(0) < 0.95]                       # the points' mean isn't the up
        if near is not None and within_deg is not None:
            C = C[C @ (near / np.linalg.norm(near)) > np.cos(np.radians(within_deg))]
        if not len(C):
            return 0.0, None, None
        # a horizon point's elevation is asin(r.u); the true horizon at LIFT, occluders above
        el = np.arcsin(np.clip(r @ C.T, -1, 1)) - self.LIFT         # points x candidates
        inl = (np.abs(el) < self.TOL).sum(0) - 10 * (el < -self.TOL).sum(0)  # below the horizon: wrong
        k = int(np.argmax(inl))
        u = C[k]
        # refine on the inliers: least squares of r.u = sin(LIFT)
        for _ in range(3):
            e = np.arcsin(np.clip(r @ u, -1, 1)) - self.LIFT
            I = np.abs(e) < self.TOL
            if I.sum() < 8:
                break
            A = r[I]
            # minimise |A u - sin(LIFT)| with |u| = 1: a few Gauss-Newton steps on the sphere
            for _ in range(5):
                res = A @ u - np.sin(self.LIFT)
                J = A - np.outer(A @ u, u)
                du = np.linalg.lstsq(J, -res, rcond=None)[0]
                u = u + du
                u /= np.linalg.norm(u)
        # a line is the same for up and down: the sky is on the up side
        ys, xs = np.nonzero(sky[::8, ::8])
        if len(ys):
            if np.mean(self.rays_all[ys * 8, xs * 8] @ u > 0) < 0.5:
                u = -u
        e = np.arcsin(np.clip(r @ u, -1, 1)) - self.LIFT
        share = float((np.abs(e) < self.TOL).mean())
        return share, u, pts


def level_q(q, up_body):
    """q with its tilt replaced: the world's up becomes up_body in the body frame (heading kept)"""
    R = Rot.from_quat(q)
    cur = R.inv().apply([0, 0, 1.0])
    fix = Rot.align_vectors([cur], [up_body])[0]       # body rotation taking up_body onto cur
    return (R * fix).as_quat()


# --- tracking ----------------------------------------------------------------

# A match counts as a position only well clear of the pilot's car and of the ground: low down
# (grass, the car's flank, the sky fill the frame) a wrong pose renders as alike as the right one,
# and the audio's distance doesn't tell the direction (seen on 2026-12-27's first battery, all
# flown around the car: likeness up to 0.39 at poses 10 m off). Automatic anchors were wrong as
# often as right, so only the run around a clicked anchor counts.
TRUST_LIKENESS = 0.3
TRUST_AGL = 10.0         # m above the ground under the quad
TRUST_GAP = 1.0          # s without a match that still counts as one run from a clicked anchor


class Ground:
    """the scene's bare terrain height (ground.npz), without a renderer"""

    def __init__(self, scene_dir):
        g = np.load(os.path.join(scene_dir, 'ground.npz'))
        self.x, self.y, self.t = g['x'], g['y'], g['terrain']

    def __call__(self, x, y):
        gm = float(self.x[1] - self.x[0])
        j = int(np.clip(round((x - self.x[0]) / gm), 0, len(self.x) - 1))
        i = int(np.clip(round((self.y[0] - y) / gm), 0, len(self.y) - 1))
        return float(self.t[i, j])


def pilot_of(scene_dir, session_name):
    """where the pilot sat: the session's own car (its model), 1 m up"""
    import scene as scene_mod
    cfg = scene_mod.load(scene_dir)
    cars = [c for c in cfg.get('cars', []) if 'model' in c and c.get('session') in (None, session_name)]
    return np.r_[scene_mod.feature_points(cfg, cars[0])[0], 1.0] if cars else np.array([0.0, 0.0, 1.0])


def load_track(scene_dir, sess_dir, boot):
    """locate.py's paths of one battery, per log, each with 'trusted' (see trusted())"""
    p = os.path.join(session_work(sess_dir), f'track_b{boot}.npz')
    if not os.path.exists(p):
        return {}
    z = np.load(p)
    ground = Ground(scene_dir)
    out = {}
    for log in sorted({int(k.split('_')[0][1:]) for k in z.files}):
        r = {k[len(f'l{log}_'):]: z[k] for k in z.files if k.startswith(f'l{log}_')}
        r['trusted'] = trusted(r['fc'], r['pos'], r['likeness'], r['good'], r['rest'], ground,
                               np.atleast_1d(r.get('anchor_fc', [])), np.atleast_1d(r.get('anchor_clicked', [])))
        out[log] = r
    return out


def load_path(scene_dir, sess_dir, boot):
    """the best path of one battery: car_pose.py path's (the car's fits and the trusted berm
    matches, joined by the accelerometer) where it was made, else load_track()'s"""
    p = os.path.join(session_work(sess_dir), f'path_b{boot}.npz')
    if not os.path.exists(p):
        return load_track(scene_dir, sess_dir, boot)
    z = np.load(p)
    out = {}
    for log in sorted({int(k.split('_')[0][1:]) for k in z.files}):
        out[log] = {k[len(f'l{log}_'):]: z[k] for k in z.files if k.startswith(f'l{log}_')}
    return out


def trusted(fc, pos, likeness, good, rest, ground_z, anchor_fc=(), anchor_clicked=()):
    """the keyframes whose found position is believed (see TRUST_*): high enough, alike enough,
    and in an unbroken run of matches (gaps under TRUST_GAP s) that holds a clicked anchor"""
    agl = np.array([p[2] - ground_z(p[0], p[1]) for p in pos])
    ok = good & ~rest & (likeness >= TRUST_LIKENESS) & (agl >= TRUST_AGL)
    run = np.zeros(len(fc), bool)
    for t0, c in zip(anchor_fc, anchor_clicked):
        if not c:
            continue
        k0 = int(np.argmin(np.abs(fc - t0)))
        for step in (-1, 1):
            k, last = k0, k0
            while 0 <= k < len(fc) and abs(fc[k] - fc[last]) <= TRUST_GAP:
                if good[k]:
                    run[k] = True
                    last = k
                k += step
    return ok & run


class Ears:
    """the pilot's audio (tools/sessions/training/audio_track.py): the quad's distance from the
    phone in the car, where the motors' sound is clear"""

    def __init__(self, sess_dir, boot, log, pilot):
        self.pilot = np.asarray(pilot, float)
        p = os.path.join(session_work(sess_dir), 'audio_track.npz')
        self.t = np.zeros(0)
        if os.path.exists(p):
            A = np.load(p)
            sel = (A['boot'] == boot) & (A['log'] == log) & (A['score'] > 2.0)
            self.t, self.d = A['t'][sel], A['dist'][sel]

    def dist(self, fc):
        if not len(self.t):
            return None
        k = int(np.argmin(np.abs(self.t - fc)))
        return float(self.d[k]) if abs(self.t[k] - fc) < 0.2 else None

    def agrees(self, fc, p):
        d = self.dist(fc)
        return d is None or abs(np.linalg.norm(np.asarray(p[:3]) - self.pilot) - d) < max(8.0, 0.2 * d)


HZ = 5.0                 # poses per second
MAX_SPEED = 40.0         # m/s: a faster step is a wrong match
LOST = 0.15              # level-0 likeness under this: the frame says nothing (noise, sky, grass)
MIN_AGL = 6.0            # m: lower, a match is not trusted for position (grass, the car, the sky)


def frames_for(boot, li, video, usable, hz=HZ):
    """every keyframe of a log: fc, the attitude, the frame's features"""
    from replay import ground_mask
    f = boot.flights[li]
    out = []
    v = Video(video)
    # degrees turned since the last rest: the gyro's tilt is good just after one, and drifts
    # most in flips (43 degrees after this pilot's flips, where vision fixed it)
    turn = np.cumsum(np.abs(f.gyro).sum(1) * np.diff(f.t, prepend=f.t[0]))
    rest = ground_mask(f)
    turn_at_rest = np.maximum.accumulate(np.where(rest, turn, 0.0))
    since_rest = turn - turn_at_rest
    for fc in np.arange(f.t[0], f.t[-1], 1.0 / hz):
        fr = v.get(boot.vt(fc))
        if fr is None:
            continue
        g, m = prep(fr, usable)
        k = int(np.clip(np.searchsorted(f.t, fc), 0, len(f.t) - 1))
        out.append(dict(fc=float(fc), qg=boot.q[li][k] / np.linalg.norm(boot.q[li][k]), tf=features(g), m=m, g=g, k=k,
                        turn=float(turn[k]), since_rest=float(since_rest[k])))
    return out


def accel_world(boot, li, k0, k1, rv):
    """the measured acceleration (m/s^2, world) at log samples k0..k1, gravity removed"""
    f = boot.flights[li]
    lo, hi = min(k0, k1), max(k0, k1) + 1
    q = boot.q[li][lo:hi]
    R = Rot.from_rotvec(rv) * Rot.from_quat(q / np.linalg.norm(q, axis=1, keepdims=True))
    a = R.apply(f.acc[lo:hi] * 9.81)
    a[:, 2] -= 9.81
    return f.t[lo:hi], a


def track_from(match, frames, rest, i0, p0, step, rng=None, ears=None):
    """poses from keyframe i0 (pose p0) toward the log's end (step 1) or start (step -1), from the
    video alone: each frame is matched around a constant-velocity prediction from the last good
    poses. A bad match never moves the track; after a second without a good one, a wider random
    search around the prediction looks for the quad again. smooth() then adds the accelerometer."""
    rng = rng or np.random.default_rng(0)
    n = len(frames)
    s0 = match.score(p0, frames[i0]['qg'], frames[i0]['tf'], frames[i0]['m'])
    res = {i0: (np.array(p0, float), s0, True)}
    good = [(frames[i0]['fc'], np.array(p0, float))]
    lost_for = 0.0
    i = i0 + step
    while 0 <= i < n:
        fr = frames[i]
        last_fc, last = good[-1]
        dt = fr['fc'] - last_fc
        pred = last.copy()
        if len(good) >= 3 and not rest[fr['k']]:
            ts = np.array([g[0] for g in good[-4:]])
            ps = np.array([g[1][:3] for g in good[-4:]])
            v = np.polyfit(ts - ts[-1], ps, 1)[0]
            sp = np.linalg.norm(v)
            if sp > MAX_SPEED:
                v *= MAX_SPEED / sp
            pred[:3] += v * dt * math.exp(-max(abs(dt) - 0.2, 0) / 1.5)    # a guess fades
        gz = match.ground_z(pred[0], pred[1])

        # rad: the gyro drifts slowly, faster while the quad turns fast
        tol = 0.03 + 0.03 * lost_for + 0.01 * abs(dt) / 0.2 + 0.0003 * abs(fr['turn'] - frames[i - step]['turn'])

        def keep_above(c):
            c[2] = max(c[2], match.ground_z(c[0], c[1]) + 0.05)
            c[3:6] = np.clip(c[3:6], last[3:6] - tol, last[3:6] + tol)
            return c
        if rest[fr['k']]:
            pred[2] = gz + 0.05
            # on the ground the view is grass and sky: the heading is all it may tell
            q, s = refine(match, pred, fr['qg'], fr['tf'], fr['m'], [0, 0, 0, 0, 0, 0.03], rounds=2, bounds=keep_above)
            ok = True
        else:
            pred = keep_above(pred)
            agl = pred[2] - match.ground_z(pred[0], pred[1])
            st = float(np.clip(0.1 * agl + 0.4, 0.4, 5.0))
            start = pred
            if lost_for >= 1.0:
                spread = min(4.0 + 6.0 * lost_for, 40.0)
                cands = [pred]
                d = ears.dist(fr['fc']) if ears is not None else None
                for j in range(160):
                    c = pred.copy()
                    if d is not None and j % 2:
                        # on the sphere the audio allows around the pilot
                        u = rng.normal(0, 1, 3)
                        u[2] = abs(u[2])
                        c[:3] = ears.pilot + u / np.linalg.norm(u) * (d + rng.normal(0, 3))
                    else:
                        c[:3] += rng.normal(0, spread / 2, 3)
                    c[3:5] += rng.normal(0, min(0.08 + 0.02 * lost_for, 0.3), 2)
                    c[5] += rng.normal(0, 0.25)
                    cands.append(keep_above(c))
                sc = [match.score(c, fr['qg'], fr['tf'], fr['m'], level=1) for c in cands]
                start = cands[int(np.argmax(sc))]
            q, _ = refine(match, start, fr['qg'], fr['tf'], fr['m'], [st, st, st, 0.04, 0.04, 0.06], rounds=2,
                          level=1, bounds=keep_above)
            q, s = refine(match, q, fr['qg'], fr['tf'], fr['m'], [st / 2, st / 2, st / 2, 0.015, 0.015, 0.02],
                          rounds=2, bounds=keep_above)
            jump = np.linalg.norm(q[:3] - last[:3]) / max(abs(dt), 0.05)
            agl = q[2] - match.ground_z(q[0], q[1])
            # low down the view is grass, the car and the sky: a likeness there is not a position
            ok = (s >= LOST and jump < MAX_SPEED * 1.3 and agl >= MIN_AGL
                  and (ears is None or ears.agrees(fr['fc'], q)))
        if ok:
            good.append((fr['fc'], q.copy()))
            good = good[-6:]
            lost_for = 0.0
            res[i] = (q.copy(), s, True)
        else:
            lost_for += abs(fr['fc'] - frames[i - step]['fc'])
            res[i] = (pred.copy(), s, False)
        i += step
    return res


def smooth(boot, li, fc, P, score, good, rest, agl, ears=None, iters=4, anchors=(), sigma=None,
           accel_sigma=None):
    """one log's path from its matched poses, its accelerometer and the pilot's audio, by least
    squares.

    Unknowns: the position at every keyframe and the accelerometer's bias (world frame, one
    per log). The matches pull each position with a weight that falls with height (a frame seen
    from high says less about distance) and grows with the likeness; the accelerometer ties
    every three positions together (second difference = measured acceleration + bias); at a
    rest the quad doesn't move (sigma, if given: each match's own spread in metres, as the car's
    fits give it, in place of the height and likeness rule); the audio sets the distance from the pilot (linearised around
    the current path, solved again a few times; off by default: on 2026-12-27 it read 60 m
    where a clicked pose was 98 m away, and 15 m with the quad beside the car); clicked anchors
    hold their position. accel_sigma: the accelerometer's error in m/s^2 (tilt error included), for
    dense keyframes; without it every step may be off by 1 m/s, which suits keyframes 0.2 s
    apart and lets a 30 Hz path follow any wrong fit."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.linalg import lsqr
    n = len(fc)
    nv = 3 * n + 3
    R, C, V, rhs = [], [], [], []
    r = 0

    def row(cols_vals, y):
        nonlocal r
        for c, v in cols_vals:
            R.append(r)
            C.append(c)
            V.append(v)
        rhs.append(y)
        r += 1
    for k in range(n):
        if not good[k]:
            continue
        if sigma is not None:
            sv = float(sigma[k])
        else:
            sv = (0.5 + 0.06 * max(agl[k], 0)) / max(min(score[k] / 0.3, 1.5), 0.2)
        for d in range(3):
            row([(3 * k + d, 1 / sv)], P[k, d] / sv)
    f = boot.flights[li]
    wa = 1.0
    for k in range(1, n - 1):
        dt0, dt1 = fc[k] - fc[k - 1], fc[k + 1] - fc[k]
        ka = np.searchsorted(f.t, (fc[k - 1] + fc[k]) / 2)
        kb = np.searchsorted(f.t, (fc[k] + fc[k + 1]) / 2)
        if kb <= ka + 1:
            continue
        t, a = accel_world(boot, li, ka, kb, P[k, 3:])
        dv = np.sum(a[1:] * np.diff(t)[:, None], 0)
        T = t[-1] - t[0]
        if accel_sigma is not None:
            wa = 1.0 / (accel_sigma * max(T, 1e-3))
        for d in range(3):
            row([(3 * (k + 1) + d, wa / dt1), (3 * k + d, -wa / dt1 - wa / dt0), (3 * (k - 1) + d, wa / dt0),
                 (3 * n + d, -wa * T)], wa * dv[d])
    for k in range(1, n):
        if rest[k] and rest[k - 1]:
            for d in range(3):
                row([(3 * k + d, 10.0), (3 * (k - 1) + d, -10.0)], 0.0)
    for d in range(3):
        # sparse keyframes: 3 m/s^2 of bias; a short dense stretch would spend it on wrong fits
        row([(3 * n + d, 0.3 if accel_sigma is None else 1.0)], 0.0)
    # clicked anchors: their position is known to a fraction of a metre
    for k, pos in anchors:
        for d in range(3):
            row([(3 * k + d, 1 / 0.3)], pos[d] / 0.3)
    base = (list(R), list(C), list(V), list(rhs), r)
    x = np.concatenate([P[:, :3].ravel(), np.zeros(3)])
    for it in range(iters if ears is not None else 1):
        R, C, V, rhs, r = list(base[0]), list(base[1]), list(base[2]), list(base[3]), base[4]
        if ears is not None:
            X = x[:3 * n].reshape(n, 3)
            for k in range(n):
                d = ears.dist(fc[k])
                if d is None:
                    continue
                u = X[k] - ears.pilot
                nu = np.linalg.norm(u)
                if nu < 1e-3:
                    continue
                u /= nu
                w = 1.0 / 3.0                      # m: the audio's spread where it is clear
                row([(3 * k + j, w * u[j]) for j in range(3)], w * (d + u @ ears.pilot))
        A = coo_matrix((V, (R, C)), shape=(r, nv)).tocsr()
        x = lsqr(A, np.array(rhs), x0=x, atol=1e-10, btol=1e-10, iter_lim=20000)[0]
    return x[:3 * n].reshape(n, 3), x[3 * n:]


# --- the camera ----------------------------------------------------------------

def load_camera(scene_dir):
    p = os.path.join(scene_dir, 'camera.json')
    if not os.path.exists(p):
        raise SystemExit('no camera.json: run locate.py calibrate first')
    c = json.load(open(p))
    return Camera(f=c['f'], k1=c['k1'], tilt_deg=c['tilt_deg'], cx=c['cx'], cy=c['cy'],
                  k2=c.get('k2', 0.0), roll_deg=c.get('roll_deg', 0.0), aspect=c.get('aspect', 4 / 3))


def calibrate(scene_dir, sessions):
    """The lens and the uptilt from scene features clicked in a few DVR frames
    (<scene_dir>/calib_points.json): their pixels against their place in the scene, the frames'
    positions and one attitude correction solved with the camera (least squares). Frames a
    few seconds apart in one log share the correction: the gyro's turn between them is exact,
    which tells the camera's uptilt apart from the quad's attitude."""
    from scipy.optimize import least_squares
    import scene as scene_mod
    from fpv_view import project
    cp = json.load(open(os.path.join(scene_dir, 'calib_points.json')))
    cfg = scene_mod.load(scene_dir)
    named = {}
    for feat in cfg.get('berms', []):
        pts = scene_mod.feature_points(cfg, feat)
        for nm, p in zip(feat.get('corner_names', []), pts):
            named[nm] = np.r_[p, cp.get('corner_height_m', 0.6)]
    bs = {(b.session, b.video['file']): b for b in boots(sessions)}
    obs = []
    cal = [fr for fr in cp['frames'] if not fr.get('anchor_only')]
    for fr in cal:
        b = next(b for (s_, v_), b in bs.items() if v_ == fr['video'])
        obs.append((b.q_at(b.fc(fr['vt'])), fr['points']))
    n = len(obs)

    def unpack(x):
        return Camera(f=x[0], k1=x[1], tilt_deg=x[2], cx=x[3], cy=x[4]), x[5:8], x[8:].reshape(n, 3)

    def resid(x):
        cam, rv, pos = unpack(x)
        out = []
        for (qg, pts), p in zip(obs, pos):
            names = list(pts)
            uv, _ = project(p, pose_q(qg, rv), cam, np.array([named[k] for k in names]))
            out.append((uv - np.array([pts[k] for k in names], float)).ravel())
        return np.concatenate(out)
    best = None
    for f0 in (0.4, 0.55, 0.7):
        for yaw in np.radians(np.arange(0, 360, 30)):
            x0 = np.r_[f0, 0, 20, 0.5, 0.5, 0, 0, yaw, np.tile([0, 0, 60.0], n)]
            lo = np.r_[0.2, -0.6, -20, 0.3, 0.3, [-7] * 3, np.tile([-400, -400, 1], n)]
            hi = np.r_[1.2, 0.6, 60, 0.7, 0.7, [7] * 3, np.tile([400, 400, 400], n)]
            r = least_squares(resid, x0, bounds=(lo, hi))
            rms = float(np.sqrt(np.mean(r.fun ** 2)))
            if best is None or rms < best[0]:
                best = (rms, r.x)
    rms, x = best
    cam, rv, pos = unpack(x)
    out = {'f': cam.f, 'k1': cam.k1, 'tilt_deg': cam.tilt_deg, 'cx': cam.cx, 'cy': cam.cy, 'rms_px': rms,
           'model': 'fisheye: angle = r (1 + k1 r^2), r in units of f * width; 720x480 storage of a 4:3 picture',
           'from': [{'video': f['video'], 'vt': f['vt'], 'pos': p.round(2).tolist(),
                     'q': np.round(pose_q(o[0], rv), 6).tolist()} for f, p, o in zip(cal, pos, obs)],
           'craft': cp.get('craft', '')}
    json.dump(out, open(os.path.join(scene_dir, 'camera.json'), 'w'), indent=1)
    print(f'camera: f {cam.f:.3f} k1 {cam.k1:.3f} uptilt {cam.tilt_deg:.1f} deg, centre {cam.cx:.3f} {cam.cy:.3f}; '
          f'{rms:.1f} px RMS over {sum(len(f["points"]) for f in cal)} points')
    return out


# --- a whole log ---------------------------------------------------------------

def cam_elevation(q, cam):
    from fpv_view import cam_basis
    return math.degrees(math.asin(np.clip(cam_basis(q, cam)[2, 0], -1, 1)))


class GroundMap:
    """the scene's texture as band-passed grey at a coarser scale, for acquire()"""

    def __init__(self, scene_dir, m_per_px=0.5):
        import scene as scene_mod
        cfg = scene_mod.load(scene_dir)
        tex = cv2.imread(os.path.join(scene_dir, 'texture.jpg'), cv2.IMREAD_GRAYSCALE).astype(np.float32) / 255
        tm = float(cfg.get('texture_m_per_px', 0.2))
        k = tm / m_per_px
        self.img = cv2.resize(tex, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
        self.m = m_per_px
        self.half = scene_mod.half(cfg)
        self.feat = self.band(self.img)

    def band(self, g):
        return cv2.GaussianBlur(g, (0, 0), 1.0) - cv2.GaussianBlur(g, (0, 0), 4.0)


def acquire(match, fr, gmap, frame_bgr, usable, center=(0.0, 0.0), radius=150.0, ears=None):
    """the pose of a frame that looks down, with no prior but the scene: for each height and
    heading, the frame is laid onto the ground plane (the gyro's tilt kept) and slid over the
    scene's texture (one template match finds the position); the best few are then refined by
    rendering."""
    from fpv_view import project
    g = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255
    g = cv2.GaussianBlur(g, (0, 0), 1.2)
    cands = []
    for h in (18.0, 28.0, 40.0, 55.0, 75.0, 100.0, 135.0):
        r = min(1.4 * h, 120.0)
        n = int(2 * r / gmap.m)
        c = (np.arange(n) + 0.5) * gmap.m - r
        E, N = np.meshgrid(c, c[::-1])
        pts = np.stack([E.ravel(), N.ravel(), np.zeros(E.size)], 1)
        for yaw in np.radians(np.arange(0, 360, 10)):
            q = pose_q(fr['qg'], [0, 0, yaw])
            uv, front = project(np.array([0, 0, h]), q, match.cam, pts)
            u = uv[:, 0].reshape(n, n).astype(np.float32)
            v = uv[:, 1].reshape(n, n).astype(np.float32)
            patch = cv2.remap(g, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1)
            ok = cv2.remap(usable.astype(np.uint8), u, v, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT) > 0
            ok &= front.reshape(n, n) & (patch >= 0)
            ok = cv2.erode(ok.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
            if ok.mean() < 0.25:
                continue
            feat = gmap.band(np.where(ok, patch, float(patch[ok].mean())).astype(np.float32))
            res = cv2.matchTemplate(gmap.feat, feat * ok, cv2.TM_CCORR_NORMED, mask=ok.astype(np.float32))
            res = np.nan_to_num(res, nan=-1, posinf=-1, neginf=-1)
            # only where the prior allows
            ys, xs = np.mgrid[0:res.shape[0], 0:res.shape[1]]
            px = (xs + n / 2) * gmap.m - gmap.half - center[0]
            py = gmap.half - (ys + n / 2) * gmap.m - center[1]
            res = np.where(px * px + py * py <= radius * radius, res, -1)
            _, sc, _, loc = cv2.minMaxLoc(res)
            # the patch's centre (the point under the camera) on the map
            x = (loc[0] + n / 2) * gmap.m - gmap.half
            y = gmap.half - (loc[1] + n / 2) * gmap.m
            cands.append((sc, np.array([x, y, match.ground_z(x, y) + h, 0, 0, yaw])))
    # low down the ground plane shows too little: render a grid around the prior instead
    low = []
    for z in (1.5, 3.5, 7.0):
        for x in np.arange(center[0] - min(radius, 18), center[0] + min(radius, 18) + 0.1, 3.0):
            for y in np.arange(center[1] - min(radius, 18), center[1] + min(radius, 18) + 0.1, 3.0):
                for yaw in np.radians(np.arange(0, 360, 15)):
                    p = np.array([x, y, match.ground_z(x, y) + z, 0, 0, yaw])
                    low.append((match.score(p, fr['qg'], fr['tf'], fr['m'], level=1), p))
    low.sort(key=lambda c: -c[0])
    cands.sort(key=lambda c: -c[0])
    if ears is not None:
        cands = [c for c in cands if ears.agrees(fr['fc'], c[1])]
        low = [c for c in low if ears.agrees(fr['fc'], c[1])]
    cands = cands[:6] + low[:6]
    best = None
    for s, p in cands:
        p, _ = refine(match, p, fr['qg'], fr['tf'], fr['m'], [4, 4, 4, 0.06, 0.06, 0.06], rounds=3, level=1)
        p, s = refine(match, p, fr['qg'], fr['tf'], fr['m'], [1.5, 1.5, 1.5, 0.02, 0.02, 0.03], rounds=3)
        if (best is None or s > best[0]) and (ears is None or ears.agrees(fr['fc'], p)):
            best = (s, p)
    return best if best is not None else (-1.0, np.zeros(6))


def clicked_poses(scene_dir, cam):
    """the poses of the frames in calib_points.json, each solved from its clicked points with
    the calibrated camera: exact anchors (the gyro's drift doesn't matter), as many as were
    clicked. Returns [dict(video, vt, pos, q, rms_px)]."""
    from scipy.optimize import least_squares
    import scene as scene_mod
    from fpv_view import project
    p = os.path.join(scene_dir, 'calib_points.json')
    if not os.path.exists(p):
        return []
    cp = json.load(open(p))
    cfg = scene_mod.load(scene_dir)
    named = {}
    for feat in cfg.get('berms', []):
        for nm, q in zip(feat.get('corner_names', []), scene_mod.feature_points(cfg, feat)):
            named[nm] = np.r_[q, cp.get('corner_height_m', 0.6)]
    out = []
    for fr in cp['frames']:
        pts = fr['points']
        P = np.array([named[k] for k in pts])
        uv = np.array([pts[k] for k in pts], float)

        def res(x):
            return (project(x[:3], Rot.from_rotvec(x[3:]).as_quat(), cam, P)[0] - uv).ravel()
        best = None
        for r0 in Rot.random(150, random_state=1):
            r = least_squares(res, np.r_[P[:, 0].mean(), P[:, 1].mean(), 80.0, r0.as_rotvec()])
            c = float(np.sqrt(np.mean(r.fun ** 2)))
            if r.x[2] > 0 and (best is None or c < best[0]):
                best = (c, r.x)
        out.append(dict(video=fr['video'], vt=fr['vt'], pos=best[1][:3], q=Rot.from_rotvec(best[1][3:]).as_quat(), rms_px=best[0]))
    return out


def track_log(match, gmap, b, li, video, usable, center=(0.0, 0.0), radius=150.0, log=None, pilot=None, clicked=()):
    log = log or (lambda *a: print(*a, flush=True))
    from replay import ground_mask
    f = b.flights[li]
    frames = frames_for(b, li, video, usable)
    if len(frames) < 5:
        return None
    rest = ground_mask(f)
    k0 = np.flatnonzero(f.rc[:, 3] > 1080)
    rest[:k0[0] if len(k0) else len(rest)] = True
    rate = np.abs(f.gyro).max(1)
    ears = Ears(b.sess_dir, b.boot, f.log, pilot) if pilot is not None else None
    # anchors: the calmest frames that look down the most (the field's shapes fill them)
    el = np.array([cam_elevation(fr['qg'], match.cam) for fr in frames])
    calm = np.array([rate[max(fr['k'] - 40, 0):fr['k'] + 40].max() < 120 for fr in frames])
    # the gyro's tilt is trusted (only the heading is searched): frames not far from a rest
    trusted = np.array([fr['since_rest'] < 1500 for fr in frames])
    order = [i for i in np.argsort(el) if calm[i] and trusted[i] and el[i] < -20 and not rest[frames[i]['k']]]
    # clicked frames of this log first: their pose is known
    known = []
    for c in clicked:
        if c['video'] != b.video['file']:
            continue
        fc = b.fc(c['vt'])
        if not frames[0]['fc'] <= fc <= frames[-1]['fc']:
            continue
        i = int(np.argmin([abs(fr['fc'] - fc) for fr in frames]))
        rv = (Rot.from_quat(c['q']) * Rot.from_quat(frames[i]['qg']).inv()).as_rotvec()
        p0 = np.r_[c['pos'], rv]
        s = match.score(p0, frames[i]['qg'], frames[i]['tf'], frames[i]['m'])
        log(f'  clicked anchor at {frames[i]["fc"] - f.t[0]:.1f} s ({c["rms_px"]:.1f} px): likeness {s:.3f} at {p0[:3].round(1)}')
        known.append((i, p0))
    if known:
        # each frame from its nearest anchor in time
        res = {}
        for i0, p0 in known:
            for i, v in {**track_from(match, frames, rest, i0, p0, -1, ears=ears),
                         **track_from(match, frames, rest, i0, p0, 1, ears=ears)}.items():
                if i not in res or abs(i - i0) < res[i][1]:
                    res[i] = (v, abs(i - i0))
        res = {i: v for i, (v, _) in res.items()}
        return finish(match, b, li, frames, rest, res, [frames[i]['fc'] for i, _ in known], ears,
                      clicked=[(i, p0[:3]) for i, p0 in known])
    picks = []
    for i in order:
        if all(abs(frames[i]['fc'] - frames[j]['fc']) > 4 for j in picks):
            picks.append(i)
        if len(picks) == 3:
            break
    best = None
    vid = Video(video)
    for i in picks:
        s, p = acquire(match, frames[i], gmap, vid.get(b.vt(frames[i]['fc'])), usable, center, radius, ears)
        log(f'  anchor at {frames[i]["fc"] - f.t[0]:.1f} s (camera {el[i]:.0f} deg): likeness {s:.3f} at {p[:3].round(1)}')
        if best is None or s > best[0]:
            best = (s, i, p)
    if best is None or best[0] < 0.2:
        log('  no frame of this log shows enough of the field to start from')
        return None
    _, i0, p0 = best
    res = {**track_from(match, frames, rest, i0, p0, -1, ears=ears), **track_from(match, frames, rest, i0, p0, 1, ears=ears)}
    return finish(match, b, li, frames, rest, res, [frames[i0]['fc']], ears)


def finish(match, b, li, frames, rest, res, anchors, ears, clicked=()):
    """one log's matched poses smoothed into its path (clicked: [(frame index, position)])"""
    idx = sorted(res)
    P = np.array([res[i][0] for i in idx])
    S = np.array([res[i][1] for i in idx])
    G = np.array([res[i][2] for i in idx])
    fc = np.array([frames[i]['fc'] for i in idx])
    R = np.array([rest[frames[i]['k']] for i in idx])
    agl = np.array([p[2] - match.ground_z(p[0], p[1]) for p in P])
    ck = [(idx.index(i), p) for i, p in clicked if i in res]
    X, bias = smooth(b, li, fc, P, S, G & ~R, R, agl, None, anchors=ck)
    q = np.array([pose_q(frames[i]['qg'], res[i][0][3:]) for i in idx])
    return dict(fc=fc, pos=X, matched=P[:, :3], rv=P[:, 3:], q=q, likeness=S, good=G, rest=R,
                anchor_fc=np.array(anchors), anchor_clicked=np.array([bool(clicked)] * len(anchors)), acc_bias=bias)


def track(scene_dir, sessions, only=None):
    cam = load_camera(scene_dir)
    for b in boots(sessions):
        if only and b.name not in only:
            continue
        video = os.path.join(b.sess_dir, b.video['file'])
        usable = osd_mask(video)
        match = Matcher(scene_dir, cam, session=b.session)
        gmap = GroundMap(scene_dir)
        clicked = clicked_poses(scene_dir, cam)
        out = {}
        # a battery's first take-off is by the pilot's car; a later log starts where the last one
        # ended (unless the quad was carried)
        import scene as scene_mod
        cfg = scene_mod.load(scene_dir)
        cars = [c for c in cfg.get('cars', []) if 'model' in c and c.get('session') in (None, b.session)]
        center = tuple(scene_mod.feature_points(cfg, cars[0])[0]) if cars else (0.0, 0.0)
        radius = 40.0
        for li, f in enumerate(b.flights):
            print(f'{b.name} log {f.log}: {f.t[-1] - f.t[0]:.0f} s', flush=True)
            t0 = time.time()
            # the audio's distance is not used (see smooth()): pilot=None
            r = track_log(match, gmap, b, li, video, usable, center, radius, pilot=None, clicked=clicked)
            if r is None:
                continue
            if r['good'][-10:].mean() > 0.5:
                center, radius = tuple(r['pos'][-1, :2]), 40.0
            else:
                radius = 150.0
            print(f'  {r["good"].mean() * 100:.0f} % of frames matched, {time.time() - t0:.0f} s', flush=True)
            for k, v in r.items():
                out[f'l{f.log}_{k}'] = v
        np.savez_compressed(os.path.join(session_work(b.sess_dir), f'track_b{b.boot}.npz'), **out)


def resmooth(scene_dir, sessions):
    """the saved paths smoothed again (after a smoothing change or new clicked anchors near
    frames already matched), without matching the video again"""
    cam = load_camera(scene_dir)
    clicked = clicked_poses(scene_dir, cam)
    ground = Ground(scene_dir)
    for b in boots(sessions):
        p = os.path.join(session_work(b.sess_dir), f'track_b{b.boot}.npz')
        if not os.path.exists(p):
            continue
        z = dict(np.load(p))
        for li, f in enumerate(b.flights):
            k = f'l{f.log}_'
            if k + 'fc' not in z:
                continue
            fc = z[k + 'fc']
            P = np.hstack([z[k + 'matched'], z[k + 'rv']])
            agl = np.array([q[2] - ground(q[0], q[1]) for q in P])
            ck, cfc = [], []
            for c in clicked:
                if c['video'] == b.video['file'] and fc[0] <= b.fc(c['vt']) <= fc[-1]:
                    i = int(np.argmin(np.abs(fc - b.fc(c['vt']))))
                    ck.append((i, c['pos']))
                    cfc.append(fc[i])
            G, R = z[k + 'good'], z[k + 'rest']
            X, bias = smooth(b, li, fc, P, z[k + 'likeness'], G & ~R, R, agl, None, anchors=ck)
            z[k + 'pos'], z[k + 'acc_bias'] = X, bias
            if ck:
                z[k + 'anchor_fc'], z[k + 'anchor_clicked'] = np.array(cfc), np.ones(len(cfc), bool)
            else:
                z[k + 'anchor_clicked'] = np.zeros(len(np.atleast_1d(z[k + 'anchor_fc'])), bool)
            print(f'{b.name} log {f.log}: {len(ck)} clicked anchors')
        np.savez_compressed(p, **z)


def ortho(scene_dir, sessions, half_m=120.0):
    """The calibration's frames (camera.json "from": their poses are solved from clicked points)
    laid onto the ground: an orthophoto in the goggles' own look, for the texture. The aerial
    photos are of another season (and the field changed); matching DVR frames against the DVR's
    own picture of the ground is what makes acquire() find them. Writes
    <scene_dir>/src/dvr_ortho.png (RGBA, alpha where a frame saw the ground well) and its entry
    in scene.json's images (rebuild the scene after)."""
    import scene as scene_mod
    from fpv_view import project
    cam = load_camera(scene_dir)
    cj = json.load(open(os.path.join(scene_dir, 'camera.json')))
    cfg = scene_mod.load(scene_dir)
    tm = float(cfg.get('texture_m_per_px', 0.2))
    g = np.load(os.path.join(scene_dir, 'ground.npz'))
    gm = float(g['x'][1] - g['x'][0])
    n = int(2 * half_m / tm)
    c = (np.arange(n) + 0.5) * tm - half_m
    E, N = np.meshgrid(c, c[::-1])
    Z = cv2.remap(g['surface'].astype(np.float32), ((E - g['x'][0]) / gm).astype(np.float32),
                  ((g['y'][0] - N) / gm).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    pts = np.stack([E.ravel(), N.ravel(), Z.ravel()], 1)
    acc = np.zeros((n, n, 3))
    wsum = np.zeros((n, n))
    videos = {}
    for s in sessions:
        for b in boots([s]):
            if b.video:
                videos[b.video['file']] = os.path.join(b.sess_dir, b.video['file'])
    for fr in cj.get('from', []):
        if 'q' not in fr or fr['video'] not in videos:
            print(f"{fr['video']} {fr['vt']}: no attitude or no video (run calibrate again)")
            continue
        frame = Video(videos[fr['video']]).get(fr['vt'])
        mask = osd_mask(videos[fr["video"]])
        p = np.array(fr['pos'], float)
        uv, front = project(p, np.array(fr['q']), cam, pts)
        d = pts - p
        dist = np.linalg.norm(d, axis=1)
        steep = -d[:, 2] / np.maximum(dist, 1e-6)            # sine of the view's elevation from the point
        u = uv[:, 0].reshape(n, n).astype(np.float32)
        v = uv[:, 1].reshape(n, n).astype(np.float32)
        col = cv2.remap(frame, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT).astype(float)
        ok = cv2.remap(mask.astype(np.uint8), u, v, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT) > 0
        ok &= (front & (steep > 0.5) & (dist < 120)).reshape(n, n)
        ok = cv2.erode(ok.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        w = np.where(ok, steep.reshape(n, n) ** 2, 0)
        acc += col * w[..., None]
        wsum += w
        print(f"{fr['video']} {fr['vt']}: {ok.mean() * 100:.0f} % of the {2 * half_m:.0f} m square")
    seen = wsum > 0
    if not seen.any():
        print('no frame laid down: nothing written')
        return
    rgb = np.where(seen[..., None], acc / np.maximum(wsum, 1e-9)[..., None], 0)
    # the analog link's blue cast and low contrast: matched to the aerial texture's mean and spread
    tex = cv2.imread(os.path.join(scene_dir, 'texture.jpg')).astype(float)
    h = scene_mod.half(cfg)
    k0, k1 = int((h - half_m) / tm), int((h + half_m) / tm)
    ref = tex[k0:k1, k0:k1][seen[:k1 - k0, :k1 - k0]] if k1 - k0 == n else tex.reshape(-1, 3)
    for ch in range(3):
        a = rgb[..., ch][seen]
        rgb[..., ch][seen] = (a - a.mean()) / (a.std() + 1e-6) * ref[:, ch].std() + ref[:, ch].mean()
    alpha = np.where(seen, 255, 0).astype(np.uint8)
    os.makedirs(os.path.join(scene_dir, 'src'), exist_ok=True)
    fn = 'src/dvr_ortho.png'
    cv2.imwrite(os.path.join(scene_dir, fn), np.dstack([np.clip(rgb, 0, 255).astype(np.uint8), alpha]))
    entry = {'file': fn, 'to_en': [[tm, 0.0, -half_m + tm / 2], [0.0, -tm, half_m - tm / 2]],
             'note': "the calibration's DVR frames laid onto the ground (locate.py ortho): the field as the goggles saw it"}
    raw = json.load(open(os.path.join(scene_dir, 'scene.json')))
    raw['images'] = [i for i in raw.get('images', []) if i.get('file') != fn] + [entry]
    json.dump(raw, open(os.path.join(scene_dir, 'scene.json'), 'w'), indent=1)
    print(f'{fn}: {seen.mean() * 100:.0f} % covered; rebuild the scene (scene.py build)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    for c in ('calibrate', 'track', 'ortho', 'smooth'):
        a = sub.add_parser(c)
        a.add_argument('scene_dir')
        a.add_argument('sessions', nargs='+')
        if c == 'track':
            a.add_argument('--only', nargs='*', help='boots, as <session>_b<boot>')
    args = ap.parse_args()
    if args.cmd == 'calibrate':
        calibrate(args.scene_dir, args.sessions)
    elif args.cmd == 'smooth':
        resmooth(args.scene_dir, args.sessions)
    elif args.cmd == 'ortho':
        ortho(args.scene_dir, args.sessions)
    else:
        track(args.scene_dir, args.sessions, args.only)


if __name__ == '__main__':
    main()
