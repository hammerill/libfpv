#!/usr/bin/env python3
"""The scene's part of the training report (tools/sessions/training/report.py): into
<work>/training/report/scene/

  map.jpg       the texture (the centre 220 m) with the berm, the gate, the cars, the pilot,
                and every battery's trusted path (where locate.py's position is believed)
  views/*.jpg   side_by_side.py's frames picked for the page (DVR | found | simulated)
  low_map.jpg, low_views.jpg, low.json   (--low, alone) the flying round the pilot's car: its
                paths from above, and one frame per stretch, the DVR with the car's outline
                beside the car as the found pose sees it
  scene.json    the numbers: camera, ground, tracking coverage and checks, the drag fit

    report_scene.py <scene_dir> <session>... [--views N] [--low]
"""
import argparse
import glob
import json
import os
import shutil
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
from common import WORK, session_work  # noqa: E402
import scene as scene_mod  # noqa: E402
import locate as L  # noqa: E402

HALF = 110.0     # m shown around the origin
SIZE = 1100      # px of map.jpg
COLORS = [(66, 135, 245), (245, 166, 35), (80, 200, 120), (230, 80, 80), (170, 110, 240), (240, 220, 60), (60, 210, 230)]


def low_flying(sd, session, out, reach=11.0, size=1100, every=2):
    """car_pose.py path's trusted stretches of one session"""
    import car_pose as C
    cfg = scene_mod.load(sd)
    name = os.path.basename(os.path.abspath(session))
    cam = L.load_camera(sd)
    boots = [b for b in L.boots([session]) if b.video]
    K = C.CarSil(sd, name, cam, L.osd_mask(os.path.join(session, boots[0].video['file'])))
    tex = cv2.imread(os.path.join(sd, 'texture.jpg'))
    m_px, half = cfg['texture_m_per_px'], cfg['half_size_m']
    e0, n0 = K.centre[:2]
    x0, y0, w = int((e0 - reach + half) / m_px), int((half - n0 - reach) / m_px), int(2 * reach / m_px)
    img = (cv2.resize(tex[y0:y0 + w, x0:x0 + w], (size, size), interpolation=cv2.INTER_CUBIC) * 0.6).astype(np.uint8)
    s = size / (2 * reach)

    def px(p):
        return int(round((p[0] - e0 + reach) * s)), int(round((n0 + reach - p[1]) * s))
    # the car: its nose drawn as a wedge
    box = [K.centre[:2] + K.fwd * a + K.left * b for a, b in ((1.5, 1), (2, 0), (1.5, -1), (-2, -1), (-2, 1))]
    cv2.fillPoly(img, [np.array([px(p) for p in box], np.int32)], (235, 235, 235), cv2.LINE_AA)
    tiles, rows = [], []
    for ci, b in enumerate(boots):
        col = COLORS[ci % len(COLORS)]
        video = L.Video(os.path.join(session, b.video['file']))
        tv = np.arange(0, 3600, 0.1)
        fcv = b.fc(tv)
        seconds = 0.0
        n = 0
        for log, tr in L.load_path(sd, session, b.boot).items():
            if 'source' not in tr:
                continue
            for g in np.split(np.arange(len(tr['fc'])), np.flatnonzero(np.diff(tr['fc']) > 0.1) + 1):
                g = g[tr['trusted'][g]]
                if len(g) < 3 or (tr['source'][g] == 2).any():
                    continue
                n += 1
                d = np.diff(tr['fc'][g])
                seconds += float(d[d < 0.1].sum())
                for i, j in zip(g[:-1], g[1:]):
                    if j == i + 1:
                        cv2.line(img, px(tr['pos'][i]), px(tr['pos'][j]), col, 3, cv2.LINE_AA)
                fits = g[tr['source'][g] == 1]
                i = fits[len(fits) // 2]
                t = float(np.interp(tr['fc'][i], fcv, tv))
                fr = cv2.resize(video.get(t), (480, 320), interpolation=cv2.INTER_AREA)
                view = K.render_rgb(tr['pos'][i], tr['q'][i])
                sil = cv2.resize((view.max(2) > 2).astype(np.uint8), (480, 320), interpolation=cv2.INTER_NEAREST)
                cv2.drawContours(fr, cv2.findContours(sil, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], -1, (47, 122, 255), 2)
                pair = np.hstack([fr, cv2.resize(view[..., ::-1].astype(np.uint8), (480, 320))])
                label = f"{b.video['file'].split('.')[0]}  {t:.1f} s"
                cv2.putText(pair, label, (492, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
                tiles.append(pair)
        rows.append(dict(boot=b.boot, video=b.video['file'], seconds=round(seconds, 1), stretches=n, color='#%02x%02x%02x' % col[::-1]))
    tiles = tiles[::every]
    tiles += [np.zeros_like(tiles[0])] * (len(tiles) % 2)
    sheet = np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)])
    os.makedirs(out, exist_ok=True)
    cv2.imwrite(os.path.join(out, 'low_map.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    cv2.imwrite(os.path.join(out, 'low_views.jpg'), sheet, [cv2.IMWRITE_JPEG_QUALITY, 80])
    json.dump(rows, open(os.path.join(out, 'low.json'), 'w'), indent=1)
    print(json.dumps(rows))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('scene_dir')
    ap.add_argument('sessions', nargs='+')
    ap.add_argument('--views', type=int, default=8)
    ap.add_argument('--low', action='store_true', help='only the low flying pictures (first session given)')
    a = ap.parse_args()
    sd = os.path.abspath(a.scene_dir)
    out = os.path.join(WORK, 'training', 'report', 'scene')
    if a.low:
        return low_flying(sd, os.path.abspath(a.sessions[0]), out)
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(os.path.join(out, 'views'))
    cfg = scene_mod.load(sd)
    tex = cv2.imread(os.path.join(sd, 'texture.jpg'))
    m_px = cfg['texture_m_per_px']
    half = cfg['half_size_m']
    # the texture covers [-half, half] east and north, row 0 at north
    c0 = int((half - HALF) / m_px)
    c1 = int((half + HALF) / m_px)
    img = cv2.resize(tex[c0:c1, c0:c1], (SIZE, SIZE), interpolation=cv2.INTER_AREA)
    img = (img * 0.75).astype(np.uint8)
    s = SIZE / (2 * HALF)

    def px(e, n):
        return int(round((e + HALF) * s)), int(round((HALF - n) * s))

    for berm in cfg.get('berms', []):
        P = scene_mod.feature_points(cfg, berm)
        cv2.polylines(img, [np.array([px(*p) for p in P], np.int32)], True, (200, 230, 255), 2, cv2.LINE_AA)
    for gate in cfg.get('gates', []):
        P = scene_mod.feature_points(cfg, gate)
        cv2.line(img, px(*P[0]), px(*P[1]), (60, 60, 255), 4, cv2.LINE_AA)
    for car in cfg.get('cars', []):
        p = scene_mod.feature_points(cfg, car)[0]
        cv2.circle(img, px(*p), 5 if 'model' in car else 3, (255, 255, 255), -1, cv2.LINE_AA)
    summary = dict(camera=json.load(open(os.path.join(sd, 'camera.json'))), half_m=HALF,
                   scene=dict(name=cfg.get('name'), origin=cfg.get('origin'), grid_m=cfg.get('grid_m'),
                              texture_m_per_px=m_px, half_size_m=half), batteries=[])
    ci = 0
    views = []
    for sess in a.sessions:
        sess = os.path.abspath(sess)
        name = os.path.basename(sess)
        checks = {}
        cp = os.path.join(session_work(sess), 'track_check.json')
        if os.path.exists(cp):
            checks = json.load(open(cp))
        for p in sorted(glob.glob(os.path.join(session_work(sess), 'track_b*.npz'))):
            boot = int(os.path.basename(p)[7:-4])
            tracks = L.load_track(sd, sess, boot)
            col = COLORS[ci % len(COLORS)]
            ci += 1
            logs = []
            for log, tr in tracks.items():
                ok = tr['trusted']
                pos = tr['pos']
                # the trusted stretches as lines, the rest of the path faint
                pts = [px(*q[:2]) for q in pos]
                for i in range(1, len(pts)):
                    if ok[i] and ok[i - 1]:
                        cv2.line(img, pts[i - 1], pts[i], col, 2, cv2.LINE_AA)
                logs.append(dict(log=log, seconds=round(float(tr['fc'][-1] - tr['fc'][0]), 1), frames=int(len(ok)),
                                 matched=round(float(tr['good'].mean()), 3), trusted=round(float(ok.mean()), 3),
                                 max_height_m=round(float(pos[ok, 2].max()), 1) if ok.any() else None,
                                 check=checks.get(f'b{boot}/l{log}')))
            summary['batteries'].append(dict(key=f'{name}/b{boot}', color='#%02x%02x%02x' % col[::-1], logs=logs))
            d = os.path.join(WORK, 'scene', 'side_by_side', f'{name}_b{boot}')
            if os.path.exists(os.path.join(d, 'index.json')):
                for r in json.load(open(os.path.join(d, 'index.json'))):
                    views.append(dict(r, key=f'{name}/b{boot}', src=os.path.join(d, r['file'])))
    cv2.imwrite(os.path.join(out, 'map.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    # the views: trusted ones first, best likeness, spread in time
    views.sort(key=lambda r: (-r.get('trusted', False), -r['likeness']))
    picked = []
    for r in views:
        if len(picked) >= a.views:
            break
        if any(p['key'] == r['key'] and abs(p['fc'] - r['fc']) < 0.9 for p in picked):
            continue
        picked.append(r)
    picked.sort(key=lambda r: (r['key'], r['fc']))
    for i, r in enumerate(picked):
        fn = f'{i:02d}.jpg'
        shutil.copy(r['src'], os.path.join(out, 'views', fn))
        r['file'] = f'scene/views/{fn}'
        r.pop('src')
    summary['views'] = picked
    dj = os.path.join(WORK, 'training', 'drag.json')
    if os.path.exists(dj):
        summary['drag'] = json.load(open(dj))
    json.dump(summary, open(os.path.join(out, 'scene.json'), 'w'), indent=1)
    print(out, len(picked), 'views')


if __name__ == '__main__':
    main()
