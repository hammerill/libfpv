#!/usr/bin/env python3
"""Find stretches worth fitting physics against in a synced session (run sync.py first).

Usage: python -I tools/sessions/markers.py SESSION_DIR [...]
Writes <work>/<session>/markers.json. Times are given on every clock the boot has.

From the blackbox (Betaflight rcCommand ranges: throttle 1000-2000, sticks +-500):
  hover     sticks near centre, quiet gyro, steady throttle, >= 1.5 s
  punch     throttle >= 1900 for >= 0.3 s (peak rpm, current, voltage sag)
  push      sustained fast forward flight: >= 30 deg nose-down for >= 1.5 s, throttle up
  flip      rotation rate >= 700 deg/s
  impact    accelerometer >= 5 g
  low_link  the session's weakest 3 % of the log's rssi channel, >= 1 s
plus the DVR notes from <session>/notes.json ("dvr"), placed on the fc and audio clocks.
See docs/SESSIONS.md.
"""
import sys, os, json
from collections import Counter
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import WORK, session_work, load_notes, safe, to_seconds

FR = 100.0  # analysis rate (Hz)


def quat_mul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return np.array([w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
                     w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2])


def up_in_body(q):
    qw, qx, qy, qz = q
    return np.array([2*(qx*qz - qw*qy), 2*(qy*qz + qw*qx), qw*qw - qx*qx - qy*qy + qz*qz])


def attitude(t, gyro, acc, kp=0.02):
    """Gyro integration with a weak accelerometer pull (Mahony, P only), started from gravity
    at rest. Returns tilt (deg), pitch (deg, sign not checked: use |pitch|) and yaw (deg,
    relative to the log's start). Only as good as the accelerometer's calibration."""
    a0 = acc[:200].mean(0); a0 = a0 / np.linalg.norm(a0)
    q = np.array([1.0, 0, 0, 0])
    v = np.cross(a0, [0, 0, 1.0]); s = np.linalg.norm(v)
    if s > 1e-6:
        ang = np.arctan2(s, a0[2]); q = np.r_[np.cos(ang / 2), -np.sin(ang / 2) * v / s]
    out = np.zeros((len(t), 3))
    for i in range(len(t)):
        dt = t[i] - t[i - 1] if i else 0
        an = acc[i] / max(1e-6, np.linalg.norm(acc[i]))
        w = np.radians(gyro[i]) + kp * np.cross(an, up_in_body(q))
        q = q + 0.5 * quat_mul(q, np.r_[0, w]) * dt; q /= np.linalg.norm(q)
        gb = up_in_body(q)
        out[i] = (np.degrees(np.arccos(np.clip(gb[2], -1, 1))), np.degrees(np.arcsin(np.clip(gb[0], -1, 1))),
                  np.degrees(np.arctan2(2*(q[0]*q[3] + q[1]*q[2]), 1 - 2*(q[2]**2 + q[3]**2))))
    return out


def runs(mask, t, min_len):
    m = np.diff(np.r_[False, mask, False].astype(int))
    s, e = np.nonzero(m == 1)[0], np.nonzero(m == -1)[0] - 1
    return [(t[a], t[b]) for a, b in zip(s, e) if t[b] - t[a] >= min_len]


def smooth(x, n):
    k = np.ones(n) / n
    return np.convolve(x, k, 'same') if x.ndim == 1 else np.stack([np.convolve(x[:, i], k, 'same') for i in range(x.shape[1])], 1)


def image_motion(w, boot, t):
    """Median image shift (px/frame at 360x240) of the DVR at these fc times, NaN without video."""
    v = boot.get('video')
    if not v:
        return np.full(len(t), np.nan)
    z = np.load(os.path.join(w, 'flow', safe(os.path.splitext(v['file'])[0]) + '.npz'))['flow']
    i = np.round((v['slope'] * t + v['intercept']) * v.get('fps', 60.0)).astype(int)
    ok = (i >= 1) & (i < len(z))
    out = np.full(len(t), np.nan); out[ok] = np.hypot(z[i[ok], 0], z[i[ok], 1])
    return out


def on_clocks(boot, a, b, d):
    for k in ('video', 'audio', 'audio_estimate'):
        if k in boot:
            m = boot[k]
            d[k] = [round(m['slope'] * a + m['intercept'], 2), round(m['slope'] * b + m['intercept'], 2)]
            d[k + '_file'] = m['file']
    return d


def analyse(sess):
    sess = os.path.abspath(sess); name = os.path.basename(sess); w = session_work(sess)
    sync = json.load(open(os.path.join(w, 'sync.json')))
    flown = [(b, f) for b in sync['boots'] for f in b['flights'] if f['flew']]
    allr = [np.load(os.path.join(WORK, f['npz']))['rssi'][np.load(os.path.join(WORK, f['npz']))['rc'][:, 3] > 1150] for _, f in flown]
    allr = np.concatenate(allr) if allr else np.array([])
    allr = allr[np.isfinite(allr)]
    rssi_low = float(np.percentile(allr, 3)) if allr.size and allr.max() > 0 else None
    marks = []
    for boot, fl in flown:
        z = np.load(os.path.join(WORK, fl['npz']))
        t0 = z['t']; t = np.arange(t0[0], t0[-1], 1 / FR)
        I = lambda x: np.stack([np.interp(t, t0, np.nan_to_num(x[:, i])) for i in range(x.shape[1])], 1) if x.ndim == 2 else np.interp(t, t0, x)
        gyro, acc, rc = I(z['gyro']), I(z['acc']), I(z['rc'])
        vbat, amp, rssi, mah = I(z['vbat']), I(z['amp']), I(z['rssi']), I(z['mah'])
        rpm = I(np.nan_to_num(z['erpm'])) * 100 / fl['pole_pairs']
        tilt, pitch, yaw = attitude(t, gyro, acc).T
        thr = rc[:, 3]
        airborne = smooth((thr > 1150).astype(float), 50) > 0.99
        gnorm = np.linalg.norm(gyro, axis=1)
        sticks = np.abs(rc[:, :3]).max(1)
        img = image_motion(w, boot, t)
        mah0 = mah[np.isfinite(mah)][0] if np.isfinite(mah).any() else np.nan

        def stats(a, b, extra):
            s = (t >= a) & (t <= b)
            f = lambda x, n=2: round(float(np.nanmean(x[s])), n) if np.isfinite(x[s]).any() else None
            d = dict(kind=extra.pop('kind'), boot=boot['boot'], log=fl['log'], fc=[round(a, 2), round(b, 2)], dur=round(b - a, 2),
                     vbat=f(vbat), amps=f(amp), mah_used=int(mah[s][0] - mah0) if np.isfinite(mah0) else None,
                     throttle=int(thr[s].mean()), rpm=int(rpm[s].mean()), img_motion=f(img))
            d.update(extra)
            return on_clocks(boot, a, b, d)

        # hover: quiet gyro and sticks, steady throttle
        thr_sd = np.sqrt(np.maximum(smooth(thr ** 2, 100) - smooth(thr, 100) ** 2, 0))
        quiet = airborne & (smooth(gnorm, 50) < 60) & (smooth(sticks, 50) < 120) & (thr_sd < 50)
        acc_l = smooth(acc, 50)
        for a, b in runs(quiet, t, 1.5):
            s = (t >= a) & (t <= b)
            m = stats(a, b, dict(kind='hover', acc_g=round(float(np.linalg.norm(acc_l[s], axis=1).mean() / fl['acc_1g']), 2)))
            if m['vbat'] is not None:
                m['battery'] = 'charged' if m['vbat'] >= 3.70 * cells(z) else ('low' if m['vbat'] < 3.45 * cells(z) else 'mid')
            marks.append(m)
        # punch
        for a, b in runs(thr >= 1900, t, 0.3):
            s = (t >= a) & (t <= b + 0.3)
            marks.append(stats(a, b, dict(kind='punch', peak_rpm=int(rpm[s].max()),
                                          min_vbat=round(float(np.nanmin(vbat[s])), 2) if np.isfinite(vbat[s]).any() else None,
                                          peak_amps=round(float(np.nanmax(amp[s])), 1) if np.isfinite(amp[s]).any() else None)))
        # sustained forward flight
        nd = (smooth(np.abs(pitch), 30) >= 30) & (smooth(tilt, 30) <= 80) & (smooth(gnorm, 30) < 250)
        for a, b in runs(nd & airborne & (thr > 1450), t, 1.5):
            s = (t >= a) & (t <= b)
            marks.append(stats(a, b, dict(kind='push', pitch=round(float(np.abs(pitch[s]).mean()), 1),
                                          heading=round(float(np.median(yaw[s])), 0))))
        for a, b in runs(gnorm >= 700, t, 0.05):
            marks.append(stats(a, b, dict(kind='flip', peak_rate=int(gnorm[(t >= a) & (t <= b)].max()))))
        an = np.linalg.norm(acc, axis=1) / fl['acc_1g']
        for a, b in runs(an >= 5, t, 0.0):
            marks.append(stats(a, max(b, a + 0.01), dict(kind='impact', peak_g=round(float(an[(t >= a) & (t <= b + 0.01)].max()), 1))))
        if rssi_low is not None:
            for a, b in runs(airborne & (smooth(rssi, 50) <= rssi_low), t, 1.0):
                marks.append(stats(a, b, dict(kind='low_link', rssi_min=int(rssi[(t >= a) & (t <= b)].min()))))
    # merge flips/impacts a few samples apart
    marks.sort(key=lambda m: (m['boot'], m['log'], m['kind'], m['fc'][0]))
    merged = []
    for m in marks:
        p = merged[-1] if merged else None
        if p and m['kind'] in ('flip', 'impact') and (p['kind'], p['log'], p['boot']) == (m['kind'], m['log'], m['boot']) \
                and m['fc'][0] - p['fc'][1] < 0.3:
            p['fc'][1] = m['fc'][1]; p['dur'] = round(p['fc'][1] - p['fc'][0], 2)
            for k in ('peak_rate', 'peak_g'):
                if k in m:
                    p[k] = max(p[k], m[k])
            continue
        merged.append(m)
    marks = sorted(merged, key=lambda m: (m['boot'], m['fc'][0]))
    # DVR notes (notes.json) onto the fc / audio clocks
    vis = []
    for n in load_notes(sess).get('dvr', []):
        a, b = to_seconds(n['start']), to_seconds(n['end'])
        e = dict(kind=n.get('kind', 'note'), video_file=n['video'], video=[a, b], note=n['note'])
        for boot in sync['boots']:
            v = boot.get('video')
            if v and v['file'] == n['video']:
                fa, fb = (a - v['intercept']) / v['slope'], (b - v['intercept']) / v['slope']
                logs = [f['log'] for f in boot['flights'] if f['flew'] and f['fc'][1] > fa and f['fc'][0] < fb]
                if logs:
                    e.update(boot=boot['boot'], fc=[round(fa, 2), round(fb, 2)], logs=logs)
                    for k in ('audio', 'audio_estimate'):
                        if k in boot:
                            m = boot[k]
                            e[k] = [round(m['slope'] * fa + m['intercept'], 2), round(m['slope'] * fb + m['intercept'], 2)]
        vis.append(e)
    json.dump(dict(session=name, markers=marks, dvr_notes=vis), open(os.path.join(w, 'markers.json'), 'w'), indent=1)
    print(name, dict(Counter(m['kind'] for m in marks)))


def cells(z):
    """Cell count from the pack's resting voltage at the log's start."""
    v = z['vbat'][np.isfinite(z['vbat'])]
    return max(1, int(round(np.median(v[:200]) / 3.9))) if v.size else 1


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    for s in sys.argv[1:]:
        analyse(s)
