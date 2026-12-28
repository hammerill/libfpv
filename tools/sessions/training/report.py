#!/usr/bin/env python3
"""Export the training's results for a report page: <work>/training/report/
(data.json, frames/<session>_b<boot>/<second>.jpg, scene.jpg, scene frames).

    python -I report.py [--before TAG] [--after TAG] [--fps 1]
TAGs are replay tags (default cmp-baseline and cmp-final, flown with replay.py --free).
"""
import sys, os, json, argparse, subprocess, shutil, glob
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights, default_sessions, WORK, session_work  # noqa: E402

RATE = 5.0   # samples per second in the report
FW, FH, COLS, ROWS = 320, 214, 6, 6   # DVR frames: size, frames per sheet


def thin(t, x, tt):
    return np.round(np.interp(tt, t, x), 3).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--before', default='cmp-baseline')
    ap.add_argument('--after', default='cmp-final')
    ap.add_argument('--fps', type=float, default=1.0)
    a = ap.parse_args()
    out = os.path.join(WORK, 'training', 'report')
    os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
    rd = lambda tag: os.path.join(WORK, 'training', 'replay', tag)
    sb, sa = (json.load(open(os.path.join(rd(t), 'summary.json'))) for t in (a.before, a.after))
    boots = []
    for s in default_sessions():
        sn = os.path.basename(s)
        S = json.load(open(os.path.join(session_work(s), 'sync.json')))
        F = flights([s], flew_only=False)
        for b in S['boots']:
            key = f"{sn}/b{b['boot']}"
            if key not in sa:
                continue
            zb, za = (np.load(os.path.join(rd(t), f"{sn}_b{b['boot']}.npz")) for t in (a.before, a.after))
            t = za['t']
            # one continuous axis: the logs one after another, gaps cut to 1 s
            br = np.r_[0, np.flatnonzero(np.diff(t) > 0.05) + 1, len(t)]
            axis, logs, x0 = [], [], 0.0
            for i, j in zip(br[:-1], br[1:]):
                tt = np.arange(t[i], t[j - 1], 1 / RATE)
                axis.append((tt, x0 + tt - t[i])); logs.append(dict(x0=round(x0, 2), x1=round(x0 + t[j - 1] - t[i], 2), fc0=float(t[i])))
                x0 += t[j - 1] - t[i] + 1.0
            fc = np.concatenate([p[0] for p in axis]); x = np.concatenate([p[1] for p in axis])
            rpm = lambda z, side: thin(t, z[f'{side}_rpm'].mean(1), fc)
            rec = dict(key=key, session=sn, boot=b['boot'], x=np.round(x, 2).tolist(), fc=np.round(fc, 2).tolist(), logs=logs,
                       thr=thin(t, za['real_thr'], fc),
                       rpm=dict(real=rpm(za, 'real'), before=rpm(zb, 'sim'), after=rpm(za, 'sim')),
                       volt=dict(real=thin(t, za['real_vbat'], fc), before=thin(t, zb['sim_vbat'], fc), after=thin(t, za['sim_vbat'], fc)),
                       amp=dict(real=thin(t, za['real_amp'], fc), before=thin(t, zb['sim_amp'], fc), after=thin(t, za['sim_amp'], fc)),
                       roll=dict(real=thin(t, za['real_gyro'][:, 0], fc), after=thin(t, za['sim_gyro'][:, 0], fc)),
                       alt=dict(before=thin(t, zb['sim_alt'], fc), after=thin(t, za['sim_alt'], fc)),
                       ground=thin(t, za['real_ground'].astype(float), fc),
                       before=sb[key], after=sa[key], video=None, audio=None)
            for k in ('before', 'after'):
                rec[k] = {m: rec[k][m] for m in ('air_seconds', 'rpm_bias', 'rpm_rmse', 'rpm_mean_real', 'rpm_mean_sim', 'vbat_bias',
                                                  'amp_bias', 'gyro_rmse', 'gyro_corr', 'hops')}
            v = b.get('video')
            if v:
                # the frames of the logged span only, as sprite sheets of COLS x ROWS frames
                vid = os.path.join(s, v['file'])
                v0 = max(0.0, v['slope'] * fc[0] + v['intercept'] - 1)
                v1 = v['slope'] * fc[-1] + v['intercept'] + 1
                d = os.path.join(out, 'frames', f"{sn}_b{b['boot']}")
                shutil.rmtree(d, ignore_errors=True); os.makedirs(d)
                subprocess.run(['ffmpeg', '-v', 'error', '-ss', f'{v0:.3f}', '-t', f'{v1 - v0:.3f}', '-i', vid, '-vf',
                                f'fps={a.fps},scale={FW}:{FH},tile={COLS}x{ROWS}', '-q:v', '5', os.path.join(d, 's%03d.jpg')], check=True)
                n = int((v1 - v0) * a.fps)
                rec['video'] = dict(file=v['file'], slope=v['slope'], intercept=v['intercept'], fps=a.fps, start=round(v0, 3),
                                    frames=n, sheets=len(os.listdir(d)), dir=f"frames/{sn}_b{b['boot']}",
                                    w=FW, h=FH, cols=COLS, rows=ROWS)
            boots.append(rec)
        p = os.path.join(session_work(s), 'audio_track.npz')
        if os.path.exists(p):
            A = np.load(p)
            for rec in boots:
                if rec['session'] != sn:
                    continue
                m = A['boot'] == rec['boot']
                if m.sum():
                    rec['audio'] = dict(fc=np.round(A['t'][m], 2).tolist(), dist=np.round(A['dist'][m], 1).tolist(),
                                        score=np.round(A['score'][m], 1).tolist())
    T = os.path.join(WORK, 'training')
    data = dict(boots=boots, motor=json.load(open(os.path.join(T, 'motor_fit.json'))),
                battery=json.load(open(os.path.join(T, 'battery_fit.json'))),
                train=json.load(open(os.path.join(T, 'train.json'))))
    for k in ('before', 'after'):
        for r in data['motor'][k]:
            r.pop('flight_extra', None)
    json.dump(data, open(os.path.join(out, 'data.json'), 'w'), separators=(',', ':'))
    for f in glob.glob(os.path.join(WORK, 'scene', 'frames', '*.jpg')) + [os.path.join(WORK, 'scene', 'mosaic.jpg')]:
        shutil.copy(f, out)
    print(out, os.path.getsize(os.path.join(out, 'data.json')) // 1024, 'KB')


if __name__ == '__main__':
    main()
