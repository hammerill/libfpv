#!/usr/bin/env python3
"""The quad's distance from the pilot and its radial speed, from the pilot's audio.

The blackbox gives every motor's rpm, so the tone the quad makes is known; the pilot hears
it late by distance / c and shifted in frequency by the radial speed (Doppler). For every
0.25 s of every synced log, every delay (0-1.2 s, 2 ms steps) and every Doppler shift is
scored against the whitened spectrogram; a Viterbi pass then finds the one delay track
whose changes agree with its Doppler shifts (they are the same radial speed), so a far,
faint quad is still followed through its loud moments.

    python -I audio_track.py [SESSION...]
Writes <work>/<session>/audio_track.npz per session (t: fc time, boot, log, delay, dist,
vr from the track, vr_doppler, score) and prints a summary.
"""
import sys, os, json, subprocess
import numpy as np
import scipy.signal as ss
from scipy.ndimage import median_filter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights, default_sessions, WORK  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from common import session_work  # noqa: E402

C = 343.0            # speed of sound, m/s (about 15 C)
ASR = 24000
NPER = 4096          # 0.17 s
HOP = 0.25           # s between frames
DSTEP = 0.002        # delay grid, s
DMAX = 1.2           # s (about 410 m)
LNB = np.log(2) / 600   # log-frequency bin: 1/600 octave (0.4 m/s of radial speed)
FLO, FHI = 400.0, 9000.0
HARM = (1, 2, 3)
VMAX = 30.0          # m/s radial


def read_audio(path):
    return np.frombuffer(subprocess.run(['ffmpeg', '-v', 'error', '-i', path, '-ac', '1', '-ar', str(ASR), '-f', 's16le', '-'],
                                        capture_output=True, check=True).stdout, np.int16).astype(np.float32)


def log_spec(A, centers):
    """Whitened spectra on a log-frequency axis at the given audio times."""
    nb = int(np.log(FHI / FLO) / LNB)
    lf = FLO * np.exp(np.arange(nb) * LNB)
    win = ss.get_window('hann', NPER)
    f = np.fft.rfftfreq(NPER, 1 / ASR)
    out = np.zeros((len(centers), nb), np.float32)
    for k, c in enumerate(centers):
        i = int(c * ASR) - NPER // 2
        if i < 0 or i + NPER > len(A):
            continue
        P = np.log(np.abs(np.fft.rfft(A[i:i + NPER] * win)) ** 2 + 1e-6)
        out[k] = np.interp(lf, f, P)
    out = out - median_filter(out, size=(1, 61))                 # broadband (wind) out
    out = out - np.median(out, 0, keepdims=True)                 # steady tones out
    return np.clip(out, -3, 6) - 0.0, lf


def track(f, amap, A):
    """One log: the delay and Doppler track."""
    tf = np.arange(f.t[0] + 0.5, f.t[-1] - 0.2, HOP)              # fc times of the frames
    if len(tf) < 4:
        return None
    centers = amap['slope'] * tf + amap['intercept']
    O, lf = log_spec(A, centers)
    nb = O.shape[1]
    D = np.arange(0.0, DMAX, DSTEP); nd = len(D)
    vq = C * DSTEP / HOP                                         # m/s per delay step per frame
    jmax = int(VMAX / vq)
    shifts = {j: int(round(-np.log1p(j * vq / C) / LNB)) for j in range(-jmax, jmax + 1)}
    rpm = f.rpm
    on = f.cmd.max(1) > 0
    score = np.full((len(tf), nd), -1e9)
    back = np.zeros((len(tf), nd), np.int16)
    em_best = np.zeros((len(tf), nd)); em_shift = np.zeros((len(tf), nd), np.int16)
    for k, t in enumerate(tf):
        ts = t - D                                               # when the heard sound left the quad
        R = np.stack([np.interp(ts, f.t, rpm[:, m]) for m in range(4)], 1)   # (nd, 4)
        live = np.interp(ts, f.t, on.astype(float)) > 0.5
        f0 = R / 60 * 3                                          # blade pass, Hz
        bins = []
        for h in HARM:
            b = np.log(np.maximum(h * f0, 1) / FLO) / LNB
            bins.append(b)
        b0 = np.round(np.concatenate(bins, 1)).astype(int)       # (nd, 4*len(HARM))
        # emission for every shift: mean of the spectrum at the shifted lines
        em = {}
        for j, s in shifts.items():
            idx = b0 + s
            ok = (idx >= 0) & (idx < nb)
            v = np.where(ok, O[k][np.clip(idx, 0, nb - 1)], 0).sum(1) / np.maximum(ok.sum(1), 1)
            em[j] = np.where(live, v, 0.0)
        if k == 0:
            e = np.max(np.stack(list(em.values())), 0)
            prior = np.where(D < 0.15, 0.0, -2.0)                # take-off beside the pilot
            score[0] = e + prior
            continue
        prev = score[k - 1]
        best = np.full(nd, -1e9); arg = np.zeros(nd, int); bj = np.zeros(nd, int)
        for j in range(-jmax, jmax + 1):
            src = np.arange(nd) - j                              # from delay index i-j to i
            ok = (src >= 0) & (src < nd)
            cand = np.where(ok, prev[np.clip(src, 0, nd - 1)], -1e9) + em[j] - 0.02 * abs(j)
            m = cand > best
            best[m] = cand[m]; arg[m] = src[m]; bj[m] = j
        score[k] = best; back[k] = arg; em_shift[k] = bj
        em_best[k] = np.max(np.stack(list(em.values())), 0)
    # back-trace
    path = np.zeros(len(tf), int); path[-1] = int(np.argmax(score[-1]))
    for k in range(len(tf) - 1, 0, -1):
        path[k - 1] = back[k, path[k]]
    delay = D[path]
    vr = np.r_[0, np.diff(delay)] * C / HOP
    # Doppler alone at the chosen delay: the best shift there, as a radial speed
    vd = np.zeros(len(tf)); sc = np.zeros(len(tf))
    for k in range(len(tf)):
        t = tf[k] - delay[k]
        R = np.array([np.interp(t, f.t, rpm[:, m]) for m in range(4)])
        b0 = np.round(np.concatenate([np.log(np.maximum(h * R / 20, 1) / FLO) / LNB for h in HARM])).astype(int)
        cands = []
        for s in range(-80, 81):
            idx = b0 + s; ok = (idx >= 0) & (idx < nb)
            cands.append(O[k][idx[ok]].mean() if ok.any() else -9)
        cands = np.array(cands); s = np.argmax(cands) - 80
        vd[k] = C * (np.exp(-s * LNB) - 1); sc[k] = (cands.max() - cands.mean()) / (cands.std() + 1e-6)
    return dict(t=tf, delay=delay, dist=delay * C, vr=vr, vr_doppler=vd, score=sc)


def main(sessions):
    for s in sessions:
        S = json.load(open(os.path.join(session_work(s), 'sync.json')))
        if not S.get('audio'):
            continue
        name = os.path.basename(os.path.abspath(s))
        F = flights([s])
        files = {b['audio']['file'] for b in S['boots'] if b.get('audio')}
        out = {k: [] for k in ('t', 'boot', 'log', 'delay', 'dist', 'vr', 'vr_doppler', 'score')}
        for fn in files:
            A = read_audio(os.path.join(os.path.abspath(s), fn))
            for f in F:
                if not f.audio or f.audio.get('file') != fn or f.audio.get('confidence') == 'low':
                    continue
                r = track(f, f.audio, A)
                if r is None:
                    continue
                n = len(r['t'])
                for k in ('t', 'delay', 'dist', 'vr', 'vr_doppler', 'score'):
                    out[k].append(r[k])
                out['boot'].append(np.full(n, f.boot)); out['log'].append(np.full(n, f.log))
                good = r['score'] > 3
                print(f"{f.name:18s} {n:4d} frames, max dist {r['dist'].max():5.0f} m, median {np.median(r['dist']):4.0f} m, "
                      f"|vr track - vr doppler| median {np.median(np.abs(r['vr'] - r['vr_doppler'])[good]) if good.any() else float('nan'):.1f} m/s "
                      f"({good.mean() * 100:.0f} % frames clear)", flush=True)
        np.savez_compressed(os.path.join(session_work(s), 'audio_track.npz'), **{k: np.concatenate(v) for k, v in out.items() if v})


if __name__ == '__main__':
    main(sys.argv[1:] or default_sessions())
