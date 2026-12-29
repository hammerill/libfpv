#!/usr/bin/env python3
"""Measures the quad in the pilot's recording: how strong each order of the motors' shafts is and
how loud the noise between them, against rpm, distance and direction (docs/SESSIONS.md).

    sound_measure.py clock SESSION     the audio map's leftover offset per log, from the blade tones
    sound_measure.py frames SESSION    every usable frame's lines and noise bands -> sound_frames.npz
"""
import json, os, sys
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from scipy.ndimage import maximum_filter1d

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sound_data as S  # noqa: E402

ORDERS = (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 15, 18, 1.4, 2.45, 4.45, 7.5)    # the last four: no tone can be there (a check)
EDGES = np.array([400, 560, 800, 1120, 1600, 2240, 3150, 4000, 5000, 6300, 8000, 10000, 12500, 15000])


def clock(session):
    LL = S.logs(session)
    grid = np.arange(-0.04, 0.0405, 0.004)

    def one(L):
        sc = []
        for L.offset in grid:
            i0, _ = L.frames(4096)
            i0 = i0[::max(1, len(i0) // 160)]
            P, s = L.spec(i0), 0
            for k in (3, 6):
                T = L.tone(i0, k)
                w = T / T.sum(2, keepdims=True)
                s += np.log10((P[:, None] * w).sum(2) + 1e-14).mean()
            sc.append(s)
        sc = np.array(sc); j = int(np.clip(sc.argmax(), 1, len(grid) - 2))
        a, b, c = sc[j - 1:j + 2]
        return L.log, grid[j] + 0.5 * (a - c) / (a - 2 * b + c) * 0.004
    with ThreadPoolExecutor(4) as ex:
        o = {str(k): round(float(v), 4) for k, v in ex.map(one, LL)}
    print(o)
    json.dump(o, open(os.path.join(S.session_work(session), 'sound_clock.json'), 'w'))


def line_fit(P, T, own, others):
    """power of the tone T (frames, bins) in P over a flat background, per frame: weighted least
    squares, the weights from a second round (a periodogram's spread is its mean)"""
    use = own & ~others
    a = np.zeros(len(P)); b = np.zeros(len(P))
    W = use.astype(np.float32)
    for _ in range(4):
        s0, s1, s2 = W.sum(1), (W * T).sum(1), (W * T * T).sum(1)
        y0, y1 = (W * P).sum(1), (W * T * P).sum(1)
        D = s0 * s2 - s1 * s1
        D = np.where(D > 1e-20, D, np.nan)
        a, b = (s0 * y1 - s1 * y0) / D, (s2 * y0 - s1 * y1) / D
        V = np.maximum(np.maximum(a, 0)[:, None] * T + np.maximum(b, 1e-14)[:, None], 1e-14)
        W = use / V ** 2
        W /= W.max(1, keepdims=True) + 1e-30
    return a, b, use.sum(1)


def measure(L):
    i0, v = L.frames()
    out = {k: [] for k in ('line', 'bg', 'noise')}
    for s in range(0, len(i0), 256):
        j = i0[s:s + 256]; R = v['rpm'][s:s + 256]
        P = L.spec(j)
        w = (R / R.mean(1, keepdims=True)) ** 5                    # the faster motor is the louder one
        w /= w.sum(1, keepdims=True)
        T = [(L.tone(j, k) * w[..., None]).sum(1) for k in ORDERS]
        pk = [t / t.max(1, keepdims=True) for t in T]
        line, bg = [], []
        for q, k in enumerate(ORDERS):
            core = pk[q] > 0.01
            # the tone and 250 Hz each side of it, but not another order's
            own = maximum_filter1d(core.astype(np.uint8), 23, axis=1) > 0
            oth = np.zeros_like(core)
            for r in range(len(ORDERS)):
                if r != q and ORDERS[r] % 1 == 0:
                    oth |= (pk[r] > 0.03) & ~core
            a, b, _ = line_fit(P, T[q], own, oth)
            line.append(a); bg.append(b)
        by_line = np.zeros(P.shape, bool)
        for q, k in enumerate(ORDERS):
            if k in (3, 6, 9, 12):
                by_line |= pk[q] > 0.003
        nz = []
        for lo, hi in zip(EDGES, EDGES[1:]):
            m = (S.FR >= lo) & (S.FR < hi)
            x = np.where(by_line[:, m], np.nan, P[:, m])
            x = np.where(np.isfinite(x).sum(1, keepdims=True) >= 5, x, np.nan)
            with np.errstate(all='ignore'):
                nz.append(np.nanmedian(x, 1) / np.log(2))
        out['line'].append(np.stack(line, 1)); out['bg'].append(np.stack(bg, 1)); out['noise'].append(np.stack(nz, 1))
    v.update({k: np.concatenate(x) for k, x in out.items()})
    v['slope'] = np.abs(np.stack([np.interp(v['t'] + 0.02, L.f.t, L.f.rpm[:, m]) - np.interp(v['t'] - 0.02, L.f.t, L.f.rpm[:, m])
                                  for m in range(4)], 1)).mean(1) / 0.04      # rpm/s
    v['ta'] = (i0 + S.N / 2) / S.SR
    return v


def frames(session):
    LL = S.logs(session)
    with ThreadPoolExecutor(4) as ex:
        V = list(ex.map(measure, LL))
    d = {k: np.concatenate([v[k] for v in V]) for k in V[0]}
    np.savez_compressed(os.path.join(S.session_work(session), 'sound_frames.npz'), orders=ORDERS, edges=EDGES, **d)
    print(len(d['t']), 'frames of', S.N / S.SR, 's')


if __name__ == '__main__':
    {'clock': clock, 'frames': frames}[sys.argv[1]](sys.argv[2])
