#!/usr/bin/env python3
"""The real DVR beside the simulated flight, whole and at full rate (docs/SESSIONS.md).

  replay_video.py <session> <video> --scene DIR --log N... --out FILE.mp4 [--params JSON] [--still T... --dir D]

Right: what the simulated quad's camera sees, drawn through the real lens, flying the real sticks.
Every second it is put back where the real quad was (a white frame flashes); the strip below says
how far it has drifted since, and the real and simulated speeds. Where the real quad's place isn't
known well enough nothing is simulated, and the picture says so.
"""
import argparse
import json
import os
import subprocess
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..'), os.path.join(HERE, '..', 'training')]
import car_smooth as CS  # noqa: E402
import car_track as CT  # noqa: E402
import replay_path as RP  # noqa: E402
import scene as scene_mod  # noqa: E402
from car_check import Path  # noqa: E402
from car_view import MODEL, CarView  # noqa: E402
from common import session_work  # noqa: E402
from fpv_view import Renderer, body2cam_q  # noqa: E402

W, H, STRIP = 720, 480, 44


def text(im, s, at, col=(255, 255, 255), size=0.5, bold=1):
    cv2.putText(im, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), bold + 3, cv2.LINE_AA)
    cv2.putText(im, s, at, cv2.FONT_HERSHEY_SIMPLEX, size, col, bold, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session')
    ap.add_argument('video')
    ap.add_argument('--scene', required=True)
    ap.add_argument('--log', type=int, nargs='+', required=True)
    ap.add_argument('--params', help='a set of replay_path.py fit --out: its key, as FILE:wind')
    ap.add_argument('--out')
    ap.add_argument('--still', type=float, nargs='*')
    ap.add_argument('--dir', default='.')
    ap.add_argument('--rate', default='1750k')
    a = ap.parse_args()
    boot, cam, path, scan = CT.load(os.path.abspath(a.session), a.video, a.scene)
    G = CT.Gyro(boot)
    p = {k: v[0] for k, v in RP.FREE.items()}
    if a.params:
        fn, key = a.params.rsplit(':', 1)
        p = json.load(open(fn))[key]
    F = {lg: RP.Flight(a.session, a.video, boot, lg) for lg in a.log}
    o, win = RP.fly_p(boot, list(F.values()), p, f'video_{a.video}')
    sw = session_work(os.path.abspath(a.session))
    P = {lg: Path(os.path.join(sw, f'flight_{a.video}_l{lg}.npz'), lg, G) for lg in a.log}

    # the car's level frame -> the scene (east, north, up)
    cfg = scene_mod.load(a.scene)
    car = [c for c in cfg['cars'] if 'model' in c][0]
    at, h = scene_mod.feature_points(cfg, car)[0], np.radians(car['heading_deg'])
    nose = np.array([np.sin(h), np.cos(h), 0])
    left = np.array([-nose[1], nose[0], 0])
    S = np.stack([nose, left, [0, 0, 1.0]], 1)
    import locate as L
    org = np.r_[at, L.Ground(a.scene)(*at)]
    rend = Renderer(a.scene, W, H, face=1024, session=os.path.basename(os.path.abspath(a.session)), leave_out=('car_',) + tuple(c['name'] for c in cfg['cars'] if 'stand_in' in c))
    for i, c in enumerate(cfg['cars']):
        if 'stand_in' in c and c.get('session') == os.path.basename(os.path.abspath(a.session)):
            q = scene_mod.feature_points(cfg, c)[0]
            rend.add_model(f'c{i}', MODEL)
            rend.set_model(f'c{i}', q[0], q[1], L.Ground(a.scene)(*q), c['heading_deg'])
    V = CarView(scale=2)

    def sim_view(pos, q, Pt, lv):
        """pos, q: the simulated quad in the car's level frame"""
        R = Rot.from_quat(q)
        Rl = lv.inv() * R                                  # back to the car's own frame for its model
        pl = lv.inv().apply(pos)
        eye = pl + Rl.apply(CS.CAM_AT)
        Rc = Pt.M * Rl.inv()                               # the real camera mount
        with rend.ctx:
            back = rend.render_rgb(org + S @ lv.apply(eye), (Rot.from_matrix(S) * lv * Rc.inv() * Rot.from_matrix(body2cam_q(cam))).as_quat(), cam)
        back = (np.clip(back, 0, 1) * 255).astype(np.uint8)[..., ::-1]
        with V.ctx:
            rgb, cls, _ = V.draw((Rc * Rot.from_matrix(CS.C2W)).as_rotvec(), -Rc.apply(eye), cam, 0, rgb=True)
        m = cv2.resize((cls > 0).astype(np.float32), (W, H), interpolation=cv2.INTER_AREA)[..., None]
        fg = cv2.resize(rgb[..., ::-1] * (cls > 0)[..., None].astype(np.uint8), (W, H), interpolation=cv2.INTER_AREA).astype(np.float32)
        return np.uint8(np.clip(back * (1 - m) + fg, 0, 255))

    def sim_at(t):
        """the window a video time falls in: (flight, seconds since the reset, state)"""
        for f, i, j, r0, r1 in win:
            Pt = P[f.log]
            s = boot.fc(t + Pt.td) - f.t[i]
            if 0 <= s < f.t[j] - f.t[i]:
                x = r0 + s * 1000
                k = int(np.clip(x, r0, r1 - 1))
                u = np.clip(x - k, 0, 1)
                A, B = o[k], o[k + 1]
                pos = A[1:4] * (1 - u) + B[1:4] * u
                return f, s, pos.astype(float), B[4:7].astype(float), Slerp([0, 1], Rot.from_quat([A[7:11], B[7:11]]))(u).as_quat()
        return None

    cap = cv2.VideoCapture(path)
    fps = cap.get(cv2.CAP_PROP_FPS)
    t0, t1 = min(x.vt[0] for x in P.values()), max(x.vt[-1] for x in P.values())
    want = None if a.still is None else {int(round(t * fps)): t for t in a.still}
    enc = None
    if want is None:
        enc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{2 * W}x{H + STRIP}', '-r', str(fps), '-i', '-',
                                '-c:v', 'libx264', '-preset', 'slow', '-b:v', a.rate, '-maxrate', '3000k', '-bufsize', '6000k', '-g', '60', '-pix_fmt', 'yuv420p',
                                '-movflags', '+faststart', a.out], stdin=subprocess.PIPE)
    last_note = 0
    for i in range(int(t1 * fps) + 1):
        if not cap.grab():
            break
        if i < t0 * fps or (want is not None and i not in want):
            continue
        t = i / fps
        im = np.zeros((H + STRIP, 2 * W, 3), np.uint8)
        im[:H, :W] = cap.retrieve()[1]
        s = sim_at(t)
        if s is None:
            text(im, 'the real quad was not seen well enough here', (W + 165, H // 2), (170, 170, 170), 0.55)
            text(im, f'{t:6.2f} s', (12, H + 29))
        else:
            f, since, pos, vel, q = s
            Pt = P[f.log]
            im[:H, W:] = sim_view(pos, q, Pt, f.lv)
            if since < 0.05:
                cv2.rectangle(im, (W + 1, 1), (2 * W - 2, H - 2), (255, 255, 255), 3)
            rp, rv, _ = Pt.body(min(t + Pt.td, Pt.vt[-1]))
            rp, rv = f.lv.apply(rp), f.lv.apply(rv)
            d = np.linalg.norm(rp - pos)
            text(im, f'{t:6.2f} s   real {np.linalg.norm(rv):4.1f} m/s', (12, H + 29))
            text(im, f'sim {np.linalg.norm(vel):4.1f} m/s   {since:4.2f} s since put back   drift {d:4.2f} m', (W + 12, H + 29))
            cv2.rectangle(im, (W + 470, H + 17), (W + 470 + int(min(d, 2.0) * 115), H + 29), (90, 200, 255), -1)
        cv2.line(im, (W, 0), (W, H + STRIP), (0, 0, 0), 2)
        text(im, 'DVR', (W // 2 - 16, 22), size=0.6)
        text(im, 'libfpv', (W + W // 2 - 24, 22), size=0.6)
        if want is not None:
            cv2.imwrite(os.path.join(a.dir, f'still_{want[i]:06.2f}.png'), im)
        else:
            enc.stdin.write(im.tobytes())
            if t - last_note > 20:
                last_note = t
                print(f'{t:.0f} s', flush=True)
    if enc:
        enc.stdin.close()
        enc.wait()


if __name__ == '__main__':
    main()
