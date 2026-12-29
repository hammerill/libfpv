#!/usr/bin/env python3
"""The same moments of a flight as recorded, with the generic synth and with the measured sound, to
judge by ear (docs/SESSIONS.md, "Motor sound").

    sound_listen.py SESSION OUTDIR name:log:from:to ...      (fc seconds)

One WAV per moment: the recording; the generic synth and the measured sound as the phone would have
heard them (the roof's shadow from sound_fit.json, wind from a stretch without the quad); then the
measured sound clean. Half a second of silence between them. The measured sound's level against
the recording is its real one; the generic one is matched to the blade tone (--generic-db).
"""
import argparse, json, os, sys
import numpy as np
import scipy.signal as ss
from scipy.io import wavfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sound_compare as C  # noqa: E402
import sound_data as S  # noqa: E402
from data import flights  # noqa: E402


def wind(A, session, n):
    """the quietest n samples in the highs with the quad on the ground: wind, no motors, few voices"""
    busy = np.zeros(len(A) // S.SR + 1, bool)
    for f in flights([session], flew_only=False):
        if f.audio:
            a, b = (f.audio['slope'] * t + f.audio['intercept'] for t in (f.t[0], f.t[-1]))
            busy[max(0, int(a) - 2):int(b) + 3] = True
    P = np.array([np.log(np.mean(np.diff(A[i * S.SR:(i + 1) * S.SR]) ** 2) + 1e-12) for i in range(len(busy) - 1)])
    k = n // S.SR + 1
    cost = [np.inf if busy[i:i + k].any() else P[i:i + k].max() for i in range(len(P) - k)]
    i = int(np.argmin(cost))
    print(f'wind from {i} s of the recording')
    return A[i * S.SR:i * S.SR + n]


def on_the_roof(y, L, ta0, fit):
    """the roof's shadow on the highs: what sound_fit.py found below 0.3 of elevation"""
    f, t, Z = ss.stft(y, S.SR, nperseg=1024)
    g = np.interp(ta0 + t, L._h, L._g); el = L.at(g, L.el)
    hz, dbs = [0, 1600], [np.zeros(len(t))] * 2
    for b in fit['noise']:
        if b['lo'] >= 2000:
            hz.append((b['lo'] * b['hi']) ** 0.5)
            dbs.append(b['p'][5] * np.minimum(el, 0) + b['p'][6] * (np.clip(el, 0, 0.3) - 0.3))
    G = np.stack([np.interp(f, hz, d) for d in np.stack(dbs, 1)], 1)
    return ss.istft(Z * 10 ** (np.clip(G, -40, 0) / 20), S.SR, nperseg=1024)[1][:len(y)].astype(np.float32)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session'); ap.add_argument('out'); ap.add_argument('moment', nargs='+')
    ap.add_argument('--prop', default=os.path.join(C.REPO, 'assets/presets/propeller/gemfan-1219s-3.json'))
    ap.add_argument('--generic-db', type=float, default=-27.9)
    a = ap.parse_args()
    exe = C.build(); fit = json.load(open(os.path.join(S.session_work(a.session), 'sound_fit.json')))
    LL = {L.log: L for L in S.logs(a.session)}
    A = next(iter(LL.values())).A
    W = wind(A, a.session, 12 * S.SR)
    txt = C.sound_txt(a.prop, unit=True)
    for m in a.moment:
        name, lg, t0, t1 = m.split(':'); L = LL[int(lg)]; t0, t1 = float(t0), float(t1)
        L.frames()                                          # its clock
        new, ta = C.render(exe, L, txt, t0=t0 - 1, t1=t1)   # a second of run-up for the synth's glides
        old, _ = C.render(exe, L, None, t0=t0 - 1, t1=t1)
        old = old * 10 ** (a.generic_db / 20)
        cut = slice(S.SR, len(new)); i = int(ta * S.SR) + S.SR
        real = A[i:i + len(new) - S.SR]
        w = np.resize(W, len(real))
        parts = [real, on_the_roof(old, L, ta, fit)[cut] + w, on_the_roof(new, L, ta, fit)[cut] + w, new[cut]]
        gap = np.zeros(S.SR // 2, np.float32)
        x = np.concatenate([p for q in parts for p in (q, gap)])
        x *= 0.7 / np.percentile(abs(real), 99.9)
        wavfile.write(os.path.join(a.out, name + '.wav'), S.SR, (np.clip(x, -1, 1) * 32767).astype(np.int16))
        print(name, f'{len(real) / S.SR:.1f} s each: recording, generic + wind, measured + wind, measured clean')


if __name__ == '__main__':
    main()
