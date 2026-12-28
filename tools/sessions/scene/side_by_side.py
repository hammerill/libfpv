#!/usr/bin/env python3
"""The goggles' DVR next to the rebuilt field seen from where the real quad was found
(locate.py), and from where the simulated quad flew (fit_drag.py's replay).

    side_by_side.py <scene_dir> <session> [--boot N] [--every S] [--out DIR] [--sim TAG] [--all]

Writes <out>/<session>_b<boot>/<fc second>.jpg (DVR | found | simulated, labelled) and
index.json (the frames, their likeness, and how far the simulated quad was from the found one).
The default <out> is <work>/scene/side_by_side; --sim names the replay under
<work>/training/replay (default drag-final), and frames outside its windows get no sim view.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
sys.path.insert(0, os.path.join(HERE, '..', 'training'))
from common import WORK  # noqa: E402
import locate as L  # noqa: E402
from fpv_view import Renderer  # noqa: E402

W, H = 480, 320


def bgr(render):
    """a render (RGB floats 0..1) as an 8-bit BGR picture"""
    return np.ascontiguousarray((np.clip(render, 0, 1) * 255).astype(np.uint8)[:, :, ::-1])


def label(img, text):
    cv2.rectangle(img, (0, 0), (img.shape[1], 22), (0, 0, 0), -1)
    cv2.putText(img, text, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scene_dir')
    ap.add_argument('session')
    ap.add_argument('--boot', type=int)
    ap.add_argument('--every', type=float, default=2.0)
    ap.add_argument('--out')
    ap.add_argument('--sim', default='drag-final')
    ap.add_argument('--all', action='store_true', help='every matched frame, not only the trusted ones')
    a = ap.parse_args()
    sess = os.path.abspath(a.session)
    name = os.path.basename(sess)
    out = a.out or os.path.join(WORK, 'scene', 'side_by_side')
    cam = L.load_camera(a.scene_dir)
    rend = Renderer(a.scene_dir, W, H, session=name)
    for b in L.boots([sess]):
        if a.boot is not None and b.boot != a.boot:
            continue
        tracks = L.load_track(a.scene_dir, sess, b.boot)
        if not tracks or not b.video:
            continue
        sp = os.path.join(WORK, 'training', 'replay', a.sim, f'{name}_b{b.boot}.npz')
        S = np.load(sp) if os.path.exists(sp) else None
        d = os.path.join(out, f'{name}_b{b.boot}')
        os.makedirs(d, exist_ok=True)
        video = L.Video(os.path.join(sess, b.video['file']))
        index = []
        for f in b.flights:
            if f.log not in tracks:
                continue
            tr = tracks[f.log]
            fc, pos, q, lk = tr['fc'], tr['pos'], tr['q'], tr['likeness']
            good = tr['trusted'] if not a.all else tr['good'] & ~tr['rest']
            rest = np.zeros(len(fc), bool)
            last = -1e9
            for i in range(len(fc)):
                if not good[i] or rest[i] or fc[i] - last < a.every:
                    continue
                last = fc[i]
                frame = video.get(b.vt(fc[i]))
                if frame is None:
                    continue
                dvr = cv2.resize(frame, (W, H), interpolation=cv2.INTER_AREA)
                found = bgr(rend.render_rgb(pos[i], q[i], cam))
                row = [label(dvr, f'DVR {b.vt(fc[i]):.1f} s'),
                       label(found, f'found: {pos[i][0]:.0f} E {pos[i][1]:.0f} N {pos[i][2]:.0f} up, likeness {lk[i]:.2f}')]
                rec = dict(trusted=bool(tr['trusted'][i]), fc=round(float(fc[i]), 2), vt=round(float(b.vt(fc[i])), 2), log=int(f.log),
                           pos=np.round(pos[i], 1).tolist(), likeness=round(float(lk[i]), 3))
                if S is not None:
                    inwin = np.any((S['win'][:, 0] <= fc[i]) & (fc[i] <= S['win'][:, 1])) if len(S['win']) else False
                    j = int(np.argmin(np.abs(S['t'] - fc[i])))
                    if inwin and abs(S['t'][j] - fc[i]) < 0.01:
                        sp_, sq = S['pos'][j], S['q'][j]
                        row.append(label(bgr(rend.render_rgb(sp_, sq, cam)),
                                         f'simulated: {np.linalg.norm(sp_ - pos[i]):.1f} m away'))
                        rec['sim_pos'] = np.round(sp_, 1).tolist()
                        rec['sim_off_m'] = round(float(np.linalg.norm(sp_ - pos[i])), 2)
                    else:
                        row.append(label(np.zeros_like(dvr), 'simulated: not in a replay window'))
                fn = f'{fc[i]:.1f}.jpg'
                cv2.imwrite(os.path.join(d, fn), np.hstack(row), [cv2.IMWRITE_JPEG_QUALITY, 80])
                rec['file'] = fn
                index.append(rec)
        json.dump(index, open(os.path.join(d, 'index.json'), 'w'), indent=1)
        print(name, f'b{b.boot}', len(index), 'frames ->', d)


if __name__ == '__main__':
    main()
