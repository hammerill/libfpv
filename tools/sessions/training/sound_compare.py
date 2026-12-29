#!/usr/bin/env python3
"""libfpv's synth against the recording: the logged flights played through the real synth code and
measured the way sound_measure.py measures the recording (docs/SESSIONS.md, "Motor sound").

    sound_compare.py SESSION [--prop propeller.json | --generic] [--logs 5,6,...]

Prints level differences, synth minus recording, dB. Only frames with the quad above the phone's
horizon count: the roof's shadow isn't the quad's. Volumes don't match by themselves (a phone has no
absolute level), so the generic sound is compared after matching its blade tone.
"""
import argparse, json, os, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
import sound_data as S  # noqa: E402
import sound_measure as M  # noqa: E402
from common import WORK  # noqa: E402

db = lambda x: 10 * np.log10(np.maximum(x, 1e-16))      # noqa: E731
LAG = 0.0175        # the synth glides to new parameters (15 ms) and plays them over the next block


def build():
    exe = os.path.join(WORK, 'training', 'bin', 'sound_render')
    src = [os.path.join(HERE, 'sound_render.cpp'), os.path.join(REPO, 'src/client/audio/synth.cpp')]
    subprocess.run(['c++', '-O2', '-std=c++17', '-I' + REPO + '/src/client', '-I' + REPO + '/src/shared', *src, '-o', exe], check=True)
    return exe


def sound_txt(prop, unit=False):
    s = json.load(open(prop))['sound']; n = s['noise']
    L = [f"{1.0 if unit else s.get('gain', 1.0)} {s['rpm']} {n['rpmPower']} {n.get('axial', 0)}"]
    L += [f"t {t['order']} {t['level']} {t['rpmPower']} {t.get('axial', 0)}" for t in s['tones']]
    L += [f"b {b['hz']} {b['q']} {b['level']}" for b in n['bands']]
    return '\n'.join(L) + '\n'


def render(exe, L, txt, gain=1.0, max_rpm=48000.0, stereo=False, t0=None, t1=None):
    """(the synth's sound of a log, the audio time of its first sample)"""
    m = L.f.audio
    t0 = max(L.pt[0], L.f.t[0]) if t0 is None else t0; t1 = min(L.pt[-1], L.f.t[-1]) if t1 is None else t1
    s = np.arange(0, (t1 - t0) * m['slope'], 0.005); t = t0 + s / m['slope']
    d = np.maximum(L.at(t, L.d), 0.3)
    row = np.stack([np.interp(t, L.f.t, L.f.rpm[:, i]) for i in range(4)] +
                   [np.interp(t, L.f.t, L.f.amp), np.full(len(t), max_rpm), d / S.C, gain / d, L.at(t, L.axis),
                    np.minimum(20000, np.sqrt(3 / (2e-9 * d))), np.zeros(len(t)), np.ones(len(t))], 1).astype('<f4')
    with tempfile.TemporaryDirectory() as tmp:
        p = lambda n: os.path.join(tmp, n)      # noqa: E731
        row.tofile(p('in'))
        if txt:
            open(p('s'), 'w').write(txt)
        subprocess.run([exe, p('s') if txt else '-', p('in'), p('out')] + (['stereo'] if stereo else []), check=True)
        y = np.fromfile(p('out'), '<f4')
    return y, m['slope'] * t0 + m['intercept'] + L.offset


def wmed(x, w):
    o = np.argsort(x); c = np.cumsum(w[o]); return x[o][np.searchsorted(c, c[-1] / 2)]


def level(v, q, i, rng):
    """an order's level at 1 m over the frames q: weighted median over half-second blocks, and its error"""
    g, a, b = 1 / v['d'][q] ** 2, v['line'][q, i], v['bg'][q, i]
    ok = np.isfinite(a) & np.isfinite(b) & (b > 0)
    if ok.sum() < 40:
        return np.nan, np.nan
    g, a, b = g[ok], a[ok], b[ok]
    _, ix = np.unique((v['log'][q][ok] * 1000 + v['t'][q][ok] * 2).astype(int), return_inverse=True)
    w = 1 / (b + 0.3 * np.median(b)) ** 2
    n, m = np.bincount(ix, w * a * g), np.bincount(ix, w * g * g)
    x, W = n / m, np.minimum(np.sqrt(m), 5 * np.median(np.sqrt(m)))
    bs = [(lambda j: wmed(x[j], W[j]))(rng.integers(0, len(x), len(x))) for _ in range(100)]
    return wmed(x, W), np.std(bs)


def compare(real, syn, label, match=False):
    rng = np.random.default_rng(0)
    r = np.sqrt((real['rpm'] ** 2).mean(1)); up = real['el'] > 0
    bins = [(23e3, 29e3), (29e3, 35e3), (35e3, 42e3), (42e3, 56e3)]
    shift = 0.0
    if match:
        shift = np.mean([db(level(real, up & (r >= a) & (r < b), 2, rng)[0]) - db(level(syn, up & (r >= a) & (r < b), 2, rng)[0]) for a, b in bins[1:]])
    print(f'--- {label}' + (f' (raised {shift:.1f} dB to match the blade tone)' if match else ''))
    print('tones, synth - recording, dB (. = hidden by the wind in the recording)')
    print('  order       ' + ''.join(f'{k:7g}' for k in M.ORDERS[:9]))
    for a, b in bins:
        q = up & (r >= a) & (r < b); s = ''
        for i in range(9):
            x, e = level(real, q, i, rng); y, _ = level(syn, q, i, rng)
            s += f'{db(y) + shift - db(x):+7.1f}' if x > 2.5 * e else f"{'.' if db(y) + shift < db(max(x, 0) + 2 * e) else '>' + format(db(y) + shift - db(max(x, 0) + 2 * e), '.0f'):>7s}"
        print(f'  {a / 1e3:.0f}-{b / 1e3:.0f}k rpm  {s}')
    high = real['el'] > 0.3
    print('noise bands, quad well above the roof')
    print('  Hz          ' + ''.join(f'{int(e):7d}' for e in M.EDGES[4:-1]))
    for a, b in [(15e3, 23e3)] + bins:
        q = high & (r >= a) & (r < b)
        if q.sum() < 20:
            continue
        e = db(syn['noise'][q][:, 4:]) + shift - db(real['noise'][q][:, 4:])
        print(f'  {a / 1e3:.0f}-{b / 1e3:.0f}k rpm  ' + ''.join(f'{x:+7.1f}' for x in np.nanmedian(e, 0)))
    e = np.nanmean(db(syn['noise'][:, 6:]) - db(real['noise'][:, 6:]), 1)
    for a, b in ((0, 0.2), (0.2, 0.5), (0.5, 1)):
        q = high & (abs(real['axis']) >= a) & (abs(real['axis']) < b)
        print(f'  3-15 kHz, {a}-{b} of the axis: {np.nanmedian(e[q]) + shift:+.1f} dB (n {q.sum()})')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session'); ap.add_argument('--prop', default=os.path.join(REPO, 'assets/presets/propeller/gemfan-1219s-3.json'))
    ap.add_argument('--generic', action='store_true'); ap.add_argument('--logs')
    a = ap.parse_args()
    exe = build(); LL = S.logs(a.session, a.logs and [int(x) for x in a.logs.split(',')])
    real = dict(np.load(os.path.join(S.session_work(a.session), 'sound_frames.npz')))
    txt = None if a.generic else sound_txt(a.prop, unit=True)

    def one(L):
        y, ta0 = render(exe, L, txt)
        A = np.random.default_rng(1).normal(0, 1e-5, len(y) + int(ta0 * S.SR) + S.SR).astype(np.float32)
        i = int(round(ta0 * S.SR)); A[i:i + len(y)] += y
        L.A = A; keep = L.offset
        i0, _ = L.frames(); L.offset = keep + LAG           # the frames of the recording, the synth's lag in the phases
        v = M.measure(L); L.offset = keep
        return v
    with ThreadPoolExecutor(3) as ex:
        V = list(ex.map(one, LL))
    # the same moments of both
    idx, syn = [], {k: [] for k in ('line', 'bg', 'noise', 'd', 't', 'log')}
    for L, v in zip(LL, V):
        w = np.flatnonzero(real['log'] == L.log)
        j = np.searchsorted(v['t'], real['t'][w]).clip(0, len(v['t']) - 1)
        ok = abs(v['t'][j] - real['t'][w]) < 0.015
        idx.append(w[ok]); [syn[k].append(v[k][j[ok]]) for k in syn]
    idx = np.concatenate(idx); syn = {k: np.concatenate(x) for k, x in syn.items()}
    real = {k: x[idx] for k, x in real.items() if k not in ('orders', 'edges')}
    for name, lg in (('fitted on: logs 5 6 8 9', (5, 6, 8, 9)), ('held out: logs 15 17 20 22', (15, 17, 20, 22))):
        q = np.isin(real['log'], lg)
        if q.any():
            compare({k: x[q] for k, x in real.items()}, {k: x[q] for k, x in syn.items()}, name, a.generic)


if __name__ == '__main__':
    main()
