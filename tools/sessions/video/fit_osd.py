"""Fits what the goggles' chain does to the OSD chip's pixels, from a DVR clip with a known OSD
(video_ab.py's CASES): the chip writes known pixels, so the DVR gives its response to them.

    fit_osd.py [CASE]

Luma: y = sky + K * (white W + black B - alpha sky), K a filter along the line (taps in decoder
samples), each field line drawn over the frame's rows by linear interpolation around `top`;
clipped pixels only count where the model is inside the range. Colour: a comb decoder's
cross-colour. It separates colour as the difference between neighbouring lines (the subcarrier
turns half a cycle a line), so only what changes from line to line leaks: the luma less the mean
of the lines above and below, times the subcarrier, low-passed along the line.
"""
import os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from video_ab import CASES, FONT, ROOT, grid, read_dvr, yc  # noqa: E402

np.set_printoptions(linewidth=200, precision=3, suppress=True)


def font():
    t = open(FONT).read().split()[1:]
    g = np.zeros((256, 18, 12, 2), np.float32)  # white, alpha
    for i in range(256):
        b = ''.join(t[i * 64:i * 64 + 54])
        for p in range(216):
            two = b[2 * p:2 * p + 2]
            g[i, p // 12, p % 12] = (1, 1) if two == '10' else (0, 1) if two == '00' else (0, 0)
    return g


def chip(g, rows, left):
    """the chip's picture at the decoder's samples: field lines x 720 x (white, alpha)"""
    f = font()
    o = np.zeros((rows * 18, 760, 2), np.float32)
    for r in range(rows):
        for c in range(30):
            if g[r, c] not in (0, 32):
                o[r * 18:r * 18 + 18, left + c * 24:left + c * 24 + 24] = np.repeat(f[g[r, c]], 2, 1)
    return o[:, :720]


def rows_of(lines, top, n=480):
    """field lines -> frame rows, linear, line i centred on row 2 i + top"""
    p = (np.arange(n) - top) / 2
    i = np.floor(p).astype(int)
    f = (p - i)[:, None]
    q = np.pad(lines, ((2, 260), (0, 0)))
    return q[np.clip(i + 2, 0, len(q) - 1)] * (1 - f) + q[np.clip(i + 3, 0, len(q) - 1)] * f


def main():
    case = CASES[sys.argv[1] if len(sys.argv) > 1 else 'sky']
    v = read_dvr(os.path.join(ROOT, 'data/sessions', case['video']), case['start'], case['fields'])
    y, c = yc(v)
    m = y.mean(0)
    ch = chip(grid(case['text']), 13, 9)
    cells = case['cells']
    use = np.zeros(m.shape, bool)
    for cx, r in cells:
        use[max(1, 36 * r - 4):36 * r + 33, 6 + 24 * cx:36 + 24 * cx] = True
    # the background: the picture away from the cells, flat enough here
    a = rows_of(ch[..., 1], -4)
    wide = np.maximum.reduce([np.roll(np.roll(a, i, 1), j, 0) for i in range(-6, 8, 2) for j in (-3, 0, 3)])
    bgm = (wide < 0.01).astype(np.float32)
    import cv2
    sky = cv2.GaussianBlur(m * bgm, (0, 0), 12) / np.maximum(cv2.GaussianBlur(bgm, (0, 0), 12), 1e-3)
    taps = range(-6, 8)
    best = None
    for top in np.arange(-6, -2, .25):
        for W in (235, 255, 275, 300, 330):
            for B in (0, 8, 16):
                x = rows_of(ch[..., 0], top) * W + (rows_of(ch[..., 1], top) - rows_of(ch[..., 0], top)) * B - rows_of(ch[..., 1], top) * sky
                X = np.stack([np.roll(x, k, 1)[use] for k in taps], 1)
                t = (m - sky)[use]
                hi, lo = m[use] > 247, m[use] < 8
                T = t.copy()
                for _ in range(12):
                    k = np.linalg.lstsq(X.T @ X + 1e3 * np.eye(len(taps)), X.T @ T, rcond=None)[0]
                    p = X @ k
                    T = np.where(hi, np.maximum(p, t), np.where(lo, np.minimum(p, t), t))
                e = np.sqrt(np.mean((np.clip(p + sky[use], 0, 255) - m[use]) ** 2))
                if best is None or e < best[0]:
                    best = (e, top, W, B, k)
    e, top, W, B, k = best
    print('luma: rms %.1f of %d..%d, top %.2f, white %d, black %d' % (e, m[use].min(), m[use].max(), top, W, B))
    print('  taps %d..%d' % (taps[0], taps[-1]), k, 'sum %.3f' % k.sum())

    # colour: the part that follows the + - - + of four fields
    sg = np.array([1, -1, -1, 1] * 40)
    z = [np.abs((c * np.roll(sg, i)[:len(c), None, None]).mean(0))[use].sum() for i in range(4)]
    s = np.roll(sg, int(np.argmax(z)))[:len(c)]
    A = (c * s[:, None, None]).mean(0)
    print('colour: rms of the 4-field part %.1f, of all that varies %.1f' %
          (np.sqrt((abs(A[use]) ** 2).mean()), np.sqrt((abs(c - c.mean(0)) ** 2).mean(0)[use].mean())))
    L = ch[..., 0] * W + (ch[..., 1] - ch[..., 0]) * B - ch[..., 1] * 105.0
    Lp = np.pad(L, ((1, 1), (0, 0)))
    n = np.arange(len(L))
    sign = ((-1.0) ** n)[:, None]
    xs = np.arange(720)[None]
    models = {'comb (2 neighbours)': (L - .5 * (Lp[:-2] + Lp[2:])) * sign, 'comb (line above)': (L - Lp[:-2]) * sign,
              'comb (line below)': (L - Lp[2:]) * sign, 'notch, alternating': L * sign, 'notch, solid (as before)': L}
    for name, D in models.items():
        r = None
        for f in (0.2618, 0.26515, 0.2685):
            w = np.exp(-2j * np.pi * f * xs)
            Dr = D * w
            R = rows_of(Dr.real, top) + 1j * rows_of(Dr.imag, top)
            # the decoder's low-pass: gaussians of a few widths and delays, best one
            for sd in (1, 1.5, 2, 2.5, 3, 4, 5):
                kk = np.exp(-.5 * (np.arange(-12, 13) / sd) ** 2)
                kk /= kk.sum()
                G = cv2.filter2D(R.real, -1, kk[None]) + 1j * cv2.filter2D(R.imag, -1, kk[None])
                for d in range(-3, 5):
                    q = np.roll(G, d, 1)[use]
                    t = A[use]
                    # any 2 x 2 matrix: gain and phase, and the I and Q axes' own gains
                    M = np.stack([q.real, q.imag], 1)
                    sol, *_ = np.linalg.lstsq(M, np.stack([t.real, t.imag], 1), rcond=None)
                    res = np.stack([t.real, t.imag], 1) - M @ sol
                    r2 = 1 - (res ** 2).sum() / (abs(t) ** 2).sum()
                    if r is None or r2 > r[0]:
                        r = (r2, f, sd, d, sol)
        print('  %-26s explains %4.0f %%  (cycles/sample %.4f, sigma %.1f, delay %d, matrix %s)' %
              (name, 100 * r[0], r[1], r[2], r[3], np.round(r[4], 2).ravel()))


main()
