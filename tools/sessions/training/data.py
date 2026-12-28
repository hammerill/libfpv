"""Every flight of the synced sessions, as arrays in SI units (docs/SESSIONS.md, "Physics training").

    from data import flights
    for f in flights(['data/sessions/20261226-1', ...]):
        f.t, f.cmd, f.rpm, f.vbat, f.amp, f.gyro, f.acc, f.rc, ...
"""
import os, sys, json
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from common import WORK, session_work  # noqa: E402

DSHOT_MIN, DSHOT_RANGE = 48.0, 1999.0


class Flight:
    """One armed log. Times are fc seconds of its boot; maps give the video/audio clocks."""

    def __init__(self, sess, boot, meta):
        z = np.load(os.path.join(WORK, meta['npz']))
        self.session, self.boot, self.log = os.path.basename(sess), boot['boot'], meta['log']
        self.name = f"{self.session}/b{self.boot}/l{self.log}"
        self.t = z['t'].astype(float)
        m = z['motor']
        # Betaflight's DShot value 48..2047 -> the simulator's motor command 0..1 (SITL target, libfpv)
        self.cmd = np.where(m < DSHOT_MIN, 0.0, (m - DSHOT_MIN) / DSHOT_RANGE).clip(0, 1)
        self.rpm = np.nan_to_num(z['erpm']) * 100.0 / meta['pole_pairs']
        self.vbat, self.amp, self.mah, self.rssi = z['vbat'], z['amp'], z['mah'], z['rssi']
        self.gyro = z['gyro']                     # deg/s, Betaflight axes (roll, pitch, yaw)
        self.acc = z['acc'] / meta['acc_1g']      # g, board axes
        self.rc, self.sp = z['rc'], z['sp']       # rcCommand (sticks +-500, throttle 1000-2000), setpoints (deg/s)
        self.dt = np.diff(self.t, prepend=self.t[0])
        self.clean_end = meta['clean_end']
        self.video = boot.get('video'); self.audio = boot.get('audio') or boot.get('audio_estimate')
        self.mode_flags = meta.get('mode_flags', [])

    def to_clock(self, clock, t):
        m = self.video if clock == 'video' else self.audio
        return None if m is None else m['slope'] * np.asarray(t) + m['intercept']

    @property
    def airborne(self):
        """Throttle up for the last 0.5 s (a rough "flying" mask)."""
        thr = self.rc[:, 3] > 1150
        n = max(1, int(0.5 / np.median(np.diff(self.t))))
        return np.convolve(thr.astype(float), np.ones(n) / n, 'same') > 0.99


def flights(sessions, flew_only=True):
    out = []
    for s in sessions:
        s = os.path.abspath(s)
        S = json.load(open(os.path.join(session_work(s), 'sync.json')))
        for b in S['boots']:
            for f in b['flights']:
                if f['flew'] or not flew_only:
                    out.append(Flight(s, b, f))
    return out


def default_sessions():
    root = os.path.join(os.path.dirname(WORK))
    return sorted(os.path.join(root, d) for d in os.listdir(root)
                  if os.path.exists(os.path.join(WORK, d, 'sync.json')))
