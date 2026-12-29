"""The quad's sound in the pilot's recording, frame by frame, with everything known about it
(docs/SESSIONS.md, "Motor sound"): each motor's rpm and rotor phase from the log, the distance and
both directions from the path (car_smooth.py), as heard by the phone (notes.json "phone").

    for L in logs(session): L.lines(k)  ...

Needs a path in the car's frame (flight_<video>_l<log>.npz) and an audio map per log.
"""
import glob, json, os, re, subprocess, sys
import numpy as np
from scipy.spatial.transform import Rotation as Rot

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from common import load_notes, session_work, files, AUDIO_EXT  # noqa: E402

C = 340.0            # m/s, at about 12 C
SR = 48000
N = 2048             # 43 ms
HOP = 1024
FR = np.fft.rfftfreq(N, 1 / SR)
WIN = np.hanning(N).astype(np.float32)
WIN /= np.sqrt((WIN ** 2).sum())        # |STFT|^2 of white noise = its variance
MAX_SP = 0.3         # m, the path's standard error


def read_audio(path):
    x = np.frombuffer(subprocess.run(['ffmpeg', '-v', 'error', '-i', path, '-ac', '1', '-ar', str(SR), '-f', 's16le', '-'],
                                     capture_output=True, check=True).stdout, np.int16)
    return x.astype(np.float32) / 32768


class Log:
    def __init__(self, f, npz, phone, A):
        self.f, self.log, self.boot = f, f.log, f.boot
        z = np.load(npz); k = f'l{f.log}'
        self.pt = (z[k + '_vt'] - f.video['intercept']) / f.video['slope']      # fc time of the path
        self.pos, self.sp = z[k + '_pos'], z[k + '_sp']
        up = Rot.from_quat(z[k + '_q']).apply([0, 0, 1.0])
        to = np.asarray(phone) - self.pos
        self.d = np.linalg.norm(to, axis=1)
        self.el = -to[:, 2] / self.d                    # sine of the quad's height over the phone's horizon
        self.axis = (up * to).sum(1) / self.d           # cosine from the rotors' axis (+1: the phone over the props)
        self.A, self.offset = A, 0.0
        self.phase = np.vstack([np.zeros(4), np.cumsum(0.5 * (f.rpm[1:] + f.rpm[:-1]) / 60 * np.diff(f.t)[:, None], 0)])   # turns

    def at(self, t, v):
        return np.interp(t, self.pt, v)

    def heard(self, t):
        """audio time of what the quad did at fc time t"""
        m = self.f.audio
        return m['slope'] * t + m['intercept'] + self.offset + self.at(t, self.d) / C

    def frames(self, hop=HOP):
        """audio sample index of every usable frame's start, and the frames' values"""
        g = np.arange(max(self.pt[0], self.f.t[0]) + 0.05, min(self.pt[-1], self.f.t[-1]) - 0.05, 0.002)
        h = self.heard(g)
        i0 = np.arange(int(h[0] * SR) + 1, int(h[-1] * SR) - N, hop)
        te = np.interp((i0 + N / 2) / SR, h, g)
        ok = (self.at(te, self.sp) < MAX_SP) & (self.at(te - 0.02, self.sp) < MAX_SP)
        R = np.stack([np.interp(te, self.f.t, self.f.rpm[:, m]) for m in range(4)], 1)
        ok &= R.min(1) > 7000
        acc = np.linalg.norm(self.f.acc, axis=1)
        ok &= np.interp(te, self.f.t, (acc > 4).astype(float)) < 0.01
        i0, te, R = i0[ok], te[ok], R[ok]
        self._g, self._h = g, h
        return i0, dict(t=te, rpm=R, d=self.at(te, self.d), el=self.at(te, self.el), axis=self.at(te, self.axis),
                        amp=np.interp(te, self.f.t, self.f.amp), log=np.full(len(te), self.log))

    def spec(self, i0):
        X = self.A[i0[:, None] + np.arange(N)] * WIN
        return (np.abs(np.fft.rfft(X, axis=1)) ** 2).astype(np.float32)

    def tone(self, i0, k):
        """the power spectrum of a unit-power tone at order k of every motor's shaft: (frames, 4, bins)"""
        te = np.interp(((i0[:, None] + np.arange(N)) / SR).ravel(), self._h, self._g)
        out = np.zeros((len(i0), 4, len(FR)), np.float32)
        for m in range(4):
            ph = np.interp(te, self.f.t, self.phase[:, m]).reshape(len(i0), N)
            ph = (ph - ph[:, :1]) * k
            out[:, m] = np.abs(np.fft.fft(np.exp(2j * np.pi * ph).astype(np.complex64) * WIN, axis=1)[:, :len(FR)]) ** 2
        return out


def logs(session, only=None):
    session = os.path.abspath(session); work = session_work(session)
    phone = load_notes(session)['phone']['pos']
    A = read_audio(files(session, AUDIO_EXT)[0])
    F = {f.log: f for f in flights([session])}
    out = []
    for p in sorted(glob.glob(work + '/flight_*_l*.npz'), key=lambda p: int(re.search(r'_l(\d+)\.npz', p)[1])):
        lg = int(re.search(r'_l(\d+)\.npz', p)[1])
        if only is None or lg in only:
            out.append(Log(F[lg], p, phone, A))
    off = os.path.join(work, 'sound_clock.json')
    if os.path.exists(off):
        o = json.load(open(off))
        for L in out:
            L.offset = o.get(str(L.log), 0.0)
    return out
