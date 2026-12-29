#!/usr/bin/env python3
"""The roof of the pilot's car seen straight from above, out of the DVR: every frame whose pose
car_smooth.py found is laid onto the model's roof, and each battery's frames are combined by their
median. What lies on the roof (the phone that recorded the sound) comes out sharp, and where.

    roof_view.py SESSION --scene DIR --out DIR [VIDEO...]

Writes roof_<video>.png per video, 200 px per metre. The car's frame: x = its nose, y = its left,
z up, origin on the ground under the middle; in the picture the nose is up and the left is left.
"""
import argparse, glob, os, re, sys
import cv2
import numpy as np
from scipy.interpolate import LinearNDInterpolator
from scipy.spatial.transform import Rotation as Rot

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'scene')]
import car_smooth as CS  # noqa: E402
import car_track as CT  # noqa: E402
import car_view as V  # noqa: E402
from common import session_work  # noqa: E402

PPM = 200
X0, X1, Y0, Y1 = -1.9, 0.9, -0.75, 0.75


FRAMES = 60


def inside(c, uv):
    return (c[:, 2] > 0.15) & (uv[:, 0] > 20) & (uv[:, 0] < V.W - 20) & (uv[:, 1] > 8) & (uv[:, 1] < V.H - 60)


def roof():
    """(n, 3) points of the roof's top on the picture's grid, car frame"""
    import trimesh
    s = trimesh.load(V.MODEL, force='scene').to_geometry()
    v = np.asarray(s.vertices)[:, [2, 0, 1]]                # model (left, up, nose) -> (nose, left, up)
    v = v[(v[:, 2] > 1.2)]
    key = np.round(v[:, :2] / 0.03).astype(int)
    o = np.lexsort((-v[:, 2], key[:, 1], key[:, 0]))
    first = np.r_[True, (np.diff(key[o], axis=0) != 0).any(1)]
    v = v[o][first]
    xs = np.arange(X1, X0, -1 / PPM); ys = np.arange(Y1, Y0, -1 / PPM)
    gx, gy = np.meshgrid(xs, ys, indexing='ij')
    z = LinearNDInterpolator(v[:, :2], v[:, 2])(gx, gy)
    z = np.where(np.isfinite(z), z, 1.4)
    z = cv2.medianBlur(z.astype(np.float32), 5)
    return np.stack([gx, gy, z], -1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session'); ap.add_argument('video', nargs='*')
    ap.add_argument('--scene', required=True); ap.add_argument('--out', required=True)
    ap.add_argument('--each', action='store_true', help='also corner_<video>.jpg: the front left corner frame by frame')
    a = ap.parse_args()
    G = roof(); shape = G.shape[:2]; P = G.reshape(-1, 3)
    work = session_work(a.session)
    vids = a.video or sorted({re.search(r'flight_(\w+?)_l', p)[1] for p in glob.glob(work + '/flight_*.npz')})
    for vid in vids:
        boot, cam, path, scan = CT.load(os.path.abspath(a.session), vid, a.scene)
        L = V.lens(cam)
        poses = {}
        cap = cv2.VideoCapture(path); fps = cap.get(cv2.CAP_PROP_FPS)
        for f in glob.glob(f'{work}/flight_{vid}_l*.npz'):
            z = np.load(f); k = re.search(r'_(l\d+)\.npz', f)[1]
            S = dict(R=Rot.from_quat(z[k + '_q']), pos=z[k + '_pos'], vel=z[k + '_vel'], M=Rot.from_quat(z[k + '_M']), td=float(z[k + '_td']))
            for i, t in enumerate(z[k + '_vt']):
                p = z[k + '_pos'][i]
                if z[k + '_sp'][i] < 0.12 and p[2] > 1.9 and abs(p[0]) < 2.5 and abs(p[1]) < 2:
                    poses[int(round(t * fps))] = CS.camera_pose(S, i) + (k,)
        # the frames that see the most of the roof, spread over the battery: at most 4 per half second
        C = P[::997]
        see = {}
        for i, (rv, t, _) in poses.items():
            c = (Rot.from_rotvec(rv).as_matrix() @ CS.C2W.T @ C.T).T + t
            see[i] = inside(c, V.project_c(L, c)).mean()
        cells = {}
        for i in sorted(see, key=lambda i: -see[i]):
            if see[i] > 0.3 and len(cells.setdefault(int(i / fps * 2), [])) < 4:
                cells[int(i / fps * 2)].append(i)
        best = sorted((i for c in cells.values() for i in c), key=lambda i: -see[i])[:FRAMES]
        poses = {i: poses[i] for i in best}
        got = []
        for i in range(max(poses) + 1):
            if not cap.grab():
                break
            if i not in poses:
                continue
            im = cv2.resize(cap.retrieve()[1], (V.W, V.H))
            rv, t, _ = poses[i]
            Rm = Rot.from_rotvec(rv).as_matrix()
            c = (Rm @ CS.C2W.T @ P.T).T + t                 # car frame -> model axes -> camera
            uv = V.project_c(L, c)
            see = inside(c, uv)
            m = uv.astype(np.float32).reshape(*shape, 2)
            o = cv2.remap(im, m[..., 0], m[..., 1], cv2.INTER_LINEAR).astype(np.float32)
            o[~see.reshape(shape)] = np.nan
            got.append((i / fps, o / np.nanmedian(o) * 170))
        if a.each:                                          # every frame's corner over the driver, with a 10 cm grid
            tiles = []
            for t, o in got:
                c = o[60:260, :200]
                if np.isfinite(c).all(-1).mean() > 0.95:
                    c = cv2.resize(np.clip(np.nan_to_num(c), 0, 255).astype(np.uint8), None, fx=1.5, fy=1.5)
                    cv2.putText(c, f'{t:.2f}', (4, 292), 0, 0.6, (0, 0, 255), 2)
                    for q in range(30, 300, 30):            # labels: x from 0.6 down, y from 0.75 down, 0.1 m a line
                        c[q, ::4] = (255, 160, 0); c[::4, q] = (255, 160, 0)
                    tiles.append(c)
            tiles = tiles[:24]
            tiles += [np.zeros((300, 300, 3), np.uint8)] * (-len(tiles) % 6)
            if tiles:
                cv2.imwrite(os.path.join(a.out, f'corner_{vid}.jpg'), np.vstack([np.hstack(tiles[i:i + 6]) for i in range(0, len(tiles), 6)]))
        with np.errstate(all='ignore'):
            med = np.nan_to_num(np.nanmedian(np.stack([g[1] for g in got]), 0))
        cv2.imwrite(os.path.join(a.out, f'roof_{vid}.png'), np.clip(med, 0, 255).astype(np.uint8))
        print(vid, len(got), 'frames', f'{got[0][0]:.1f}-{got[-1][0]:.1f} s', flush=True)


if __name__ == '__main__':
    main()
