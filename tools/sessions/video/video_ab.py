"""The analog feed beside a goggles DVR: measures both the same way (docs/SESSIONS.md
"Analog video and OSD").

    video_ab.py build                       # compiles feed_render into the work folder
    video_ab.py ab CASE [--out DIR] [--tag NAME] [--render BINARY] [key=value...]
    video_ab.py grain VIDEO START X Y W H   # the DVR's grain alone, over a flat area

CASE names a stretch below: a DVR clip with a readable OSD. The simulated side draws the same
OSD text over the clip's own first picture (its OSD painted out) with the real renderer.
key=value go to feed_render (rssi=-60, k=10, ...). Writes side-by-sides and prints, for both:

    glyphs  mean luma of the static glyph cells against the DVR's (rms, levels), the edge's
            rise across and down, how far the cells move between fields
    colour  the cross-colour's strength (rms chroma over the cells), how much of it sits on
            lines where the glyph changes, its signs over 8 fields
    grain   its size and its correlation at 1..5 pixels across and down, and from field to field
"""
import argparse, os, subprocess, sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from common import ROOT, WORK  # noqa: E402

OUT = os.path.join(WORK, 'video')
FONT = os.path.join(ROOT, 'assets/fonts/betaflight-default.mcm')
HERE = os.path.dirname(os.path.abspath(__file__))

# text: (column, row, codes); cells: those that hold still through the clip, for the glyph and
# colour figures; flat: x, y, w, h without edges, for the grain
CASES = {
    'sky': dict(video='20261227-1/20261227-1 VID00033.mov', start=40.0, fields=60, flat=(250, 130, 150, 70),
                text=[(0, 0, 'R:5:25'), (1, 1, '\x01-77'), (1, 2, '\x7b7:100'), (1, 3, '\x01 10MW'),
                      (23, 1, '\x943.72\x06'), (23, 2, ' 3.16\x9a'), (24, 3, '  15\x07'), (23, 10, '\x04 37'),
                      (23, 11, 'ACRO'), (23, 12, '\x9c00:19'), (10, 12, 'HAMMERILL')],
                cells=[(0, 0), (2, 0), (4, 0), (5, 0), (2, 2), (4, 2), (5, 2), (6, 2), (3, 3), (4, 3), (5, 3), (6, 3)]),
    # a menu before a flight, at dusk: glyphs that were not used to fit the renderer
    'menu': dict(video='20261226-1/20261226-1 VID00031.mov', start=60.0, fields=60, flat=(250, 20, 150, 50),
                 text=[(2, 5, 'CONFIRM ERASE'), (2, 6, '>NO'), (3, 7, 'YES'), (27, 7, '>')],
                 cells=[(c, 5) for c in range(2, 15) if c != 9] + [(c, 6) for c in (2, 3, 4)] + [(c, 7) for c in (3, 4, 5, 27)],
                 zero=(3, 5), sign=(8, 5)),
}


def read_dvr(path, start, fields):
    r = subprocess.run(['ffmpeg', '-v', 'error', '-ss', str(start), '-i', path, '-frames:v', str(fields), '-f',
                        'rawvideo', '-pix_fmt', 'rgb24', '-'], capture_output=True, check=True).stdout
    return np.frombuffer(r, np.uint8).reshape(-1, 480, 720, 3)


def grid(text):
    g = np.zeros((16, 30), np.uint8)
    for x, y, s in text:
        for i, ch in enumerate(s):
            if x + i < 30:
                g[y, x + i] = ord(ch)
    return g


def without_osd(img, g):
    """the picture with the OSD painted out"""
    m = np.zeros(img.shape[:2], np.uint8)
    for r, c in zip(*np.nonzero((g != 0) & (g != 32))):
        m[max(0, 36 * r - 6):36 * r + 34, 7 + 24 * c:35 + 24 * c] = 255
    y = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
    mark = cv2.dilate((cv2.absdiff(y, cv2.medianBlur(y, 31)) > 12).astype(np.uint8) * 255, np.ones((5, 9)))
    return cv2.inpaint(img, m & mark, 5, cv2.INPAINT_TELEA)


def render(binary, scene, g, w, h, fields, keys):
    os.makedirs(OUT, exist_ok=True)
    a, b, o = (os.path.join(OUT, n) for n in ('scene.rgb', 'osd.bin', 'feed.rgb'))
    scene.tofile(a), g.tofile(b)
    subprocess.run([binary, a, str(scene.shape[1]), str(scene.shape[0]), b, FONT, o, f'w={w}', f'h={h}',
                    f'fields={fields}'] + keys, check=True)
    return np.fromfile(o, np.uint8).reshape(-1, h, w, 3)


def yc(v):
    v = v.astype(np.float32)
    r, g, b = v[..., 0], v[..., 1], v[..., 2]
    return (.299 * r + .587 * g + .114 * b, (.596 * r - .274 * g - .322 * b) + 1j * (.211 * r - .523 * g + .312 * b))


def cell(c, r):
    return slice(max(0, 36 * r - 4), 36 * r + 32), slice(9 + 24 * c, 33 + 24 * c)


def grain(y):
    hp = y - np.stack([cv2.GaussianBlur(s, (0, 0), 6) for s in y])
    v = hp.var() + 1e-9
    ac = lambda a, b: float((a * b).mean() / v)
    return dict(std=float(hp.std()), x=[round(ac(hp[..., :-k], hp[..., k:]), 2) for k in range(1, 6)],
                y=[round(ac(hp[:, :-k], hp[:, k:]), 2) for k in range(1, 6)],
                t=[round(ac(hp[:-k], hp[k:]), 2) for k in (1, 2)])


def measure(v, case):
    y, c = yc(v)
    m = {}
    m['means'] = [y[(slice(None),) + cell(*k)].mean(0) for k in case['cells']]
    # a movement from field to field shows as a part of the luma that alternates; against the
    # vertical gradient it is a distance
    alt = (-1.0) ** np.arange(len(y))
    num = den = 0.0
    for k in case['cells']:
        p = y[(slice(None),) + cell(*k)]
        gy = np.gradient(p.mean(0), axis=0)
        a = (p * alt[:, None, None]).mean(0)
        num += (a * gy).sum()
        den += (gy * gy).sum()
    m['move'] = -2 * num / den
    # a "0" (or an "O"): the profile across its strokes, down its top bar
    z = y[(slice(None),) + cell(*case.get('zero', (5, 2)))].mean(0)
    m['across'], m['down'] = z[12:20].mean(0), z[:, 8:13].mean(1)
    amp, moving, still = [], [], []
    for k in case['cells']:
        p = c[(slice(None),) + cell(*k)]
        d = p - p.mean(0)
        e = (abs(d) ** 2).mean(0)
        amp.append(e.mean())
        gy = abs(np.gradient(y[(slice(None),) + cell(*k)].mean(0), 2, axis=0)) > 15
        moving.append(e[gy].mean()), still.append(e[~gy].mean())
    m['chroma'] = (float(np.sqrt(np.mean(amp))), float(np.sqrt(np.mean(moving))), float(np.sqrt(np.mean(still))))
    # a 7: its strongest pixel's sign, field by field
    p = c[(slice(None),) + cell(*case.get('sign', (2, 2)))]
    d = p - p.mean(0)
    i = np.unravel_index((abs(d) ** 2).mean(0).argmax(), d.shape[1:])
    s = d[:, i[0], i[1]]
    ax = np.exp(-0.5j * np.angle((s * s).sum()))
    m['signs'] = ''.join('+' if q > 0 else '-' for q in (s * ax).real[:12])
    x0, y0, w, h = case['flat']
    m['grain'] = grain(y[:, y0:y0 + h, x0:x0 + w])
    m['cgrain'] = grain(c[:, y0:y0 + h, x0:x0 + w].real)
    return m


def show(name, m, ref=None):
    print(f'== {name}')
    if ref is not None:
        print('  glyph luma against the DVR: rms %.1f levels' %
              np.sqrt(np.mean([((a - b) ** 2).mean() for a, b in zip(m['means'], ref['means'])])))
    print('  moves %.2f px between fields' % m['move'])
    print('  "0" across', np.round(m['across']).astype(int).tolist())
    print('  "0" down  ', np.round(m['down']).astype(int).tolist())
    print('  cross-colour rms %.1f, where the glyph changes down %.1f, elsewhere %.1f; signs %s' % (*m['chroma'], m['signs']))
    print('  grain', m['grain'])
    print('  colour grain', m['cgrain'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('what', choices=['build', 'ab', 'grain'])
    ap.add_argument('args', nargs='*')
    ap.add_argument('--out', default=OUT)
    ap.add_argument('--tag', default='now')
    ap.add_argument('--render', default=os.path.join(OUT, 'feed_render'))
    a = ap.parse_args()
    if a.what == 'build':
        os.makedirs(OUT, exist_ok=True)
        subprocess.run(['g++', '-std=c++17', '-O2', '-Iinclude', '-Isrc/shared', '-Idocs/renderers',
                        os.path.join(HERE, 'feed_render.cpp'), 'src/shared/video/video_link.cpp', '-lEGL', '-lOpenGL',
                        '-o', a.render], check=True, cwd=ROOT)
        return
    if a.what == 'grain':
        x, y, w, h = map(int, a.args[2:6])
        v = read_dvr(a.args[0], float(a.args[1]), 60)[:, y:y + h, x:x + w]
        l, c = yc(v)
        print('luma', round(float(l.mean())), grain(l), '\ncolour', grain(c.real))
        return
    case = CASES[a.args[0]]
    keys = a.args[1:]
    dvr = read_dvr(os.path.join(ROOT, 'data/sessions', case['video']), case['start'], case['fields'])
    g = grid(case['text'])
    clean = without_osd(dvr[0], g)
    clean = cv2.GaussianBlur(clean, (0, 0), 1.5)  # its grain is not part of the scene
    scene = cv2.resize(clean, (1347, 960), interpolation=cv2.INTER_CUBIC)
    sim = render(a.render, scene, g, 720, 480, case['fields'], keys)
    ref = measure(dvr, case)
    show('DVR', ref)
    show(a.tag, measure(sim, case), ref)
    big = render(a.render, scene, g, 1620, 1080, 4, keys)
    os.makedirs(a.out, exist_ok=True)
    # both at the size of a 1080p screen: the DVR as a player shows it (bilinear)
    up = lambda f: cv2.resize(f, (1620, 1080), interpolation=cv2.INTER_LINEAR)
    crop = lambda f: f[0:300, 0:480]
    rows = [np.hstack([crop(up(dvr[i])), np.full((300, 12, 3), 40, np.uint8), crop(big[i])]) for i in range(2)]
    img = np.vstack([rows[0], np.full((12, rows[0].shape[1], 3), 40, np.uint8), rows[1]])
    p = os.path.join(a.out, f'{a.args[0]}-{a.tag}.png')
    cv2.imwrite(p, cv2.resize(img, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)[..., ::-1])
    cv2.imwrite(os.path.join(a.out, f'{a.args[0]}-{a.tag}-full.png'), np.hstack([up(dvr[0]), big[0]])[..., ::-1])
    print(p)


if __name__ == '__main__':
    main()
