#!/usr/bin/env python3
"""Drag and wind from where the real quad went (docs/SESSIONS.md, "Physics training").

Needs the paths found in the DVR: car_pose.py path's (<work>/<session>/path_b<boot>.npz, the car's
fits and the berm matches joined), or locate.py's own track where there is none, and uses only
their trusted stretches.
Every battery is replayed (replay.cpp) with, every WINDOW seconds where the path is trusted,
the simulated quad put where the real one was: its position, velocity and attitude. It then
flies the real sticks on its own (its tilt kept on the real one's, as in the training), and
where it is WINDOW seconds later is compared with where the real quad got to. The frame's drag
(frameDragConstant), the rotor drag (rotorDragFactor) and a mean wind per session are the
values that bring those ends closest.

    fit_drag.py [--scene DIR] [session ...]          writes <work>/training/drag.json, and the last replay (best drag, with the wind) in
    <work>/training/replay/drag-final/<session>_b<boot>.npz
"""
import glob, argparse
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
from common import WORK  # noqa: E402
from data import flights, default_sessions  # noqa: E402
from replay import boot_input, run_harness, STEP  # noqa: E402
from presets import write_trial  # noqa: E402
sys.path.insert(0, os.path.join(HERE, '..', 'scene'))
import locate  # noqa: E402

WINDOW = 2.0
MAX_STEP = 0.5       # s between two points of one stretch
SCENE = next(iter(sorted(glob.glob(os.path.join(os.path.dirname(os.path.dirname(WORK)), 'scenes', '*', '')))), None)
DATA_DIR = os.path.join(WORK, 'training', 'datadir')


def boot_rows(fs, tracks, wind):
    """the harness input (24 columns) and the windows: (row of the reset, row of the end, real end)"""
    inp = boot_input(fs)
    n = len(inp)
    extra = np.zeros((n, 7), np.float32)
    inp[:, 15], inp[:, 16] = wind
    t = inp[:, 0]
    windows = []
    for f in fs:
        tr = tracks.get(f.log)
        if tr is None:
            continue
        fc, pos, q = tr['fc'], tr['pos'], tr['q']
        ok = tr['trusted']
        # stretch by stretch: neither a speed nor a window may span the gap between two
        part = np.concatenate([[0], np.cumsum(np.diff(fc) > MAX_STEP)])
        vel = np.zeros_like(pos)
        for u in np.unique(part):
            g = np.flatnonzero(part == u)
            if len(g) > 2:
                vel[g] = np.gradient(pos[g], fc[g], axis=0)
            else:
                ok = ok & (part != u)
        # the real attitude in the scene's world where the path is known
        sel = (t >= fc[0]) & (t <= fc[-1])
        qi = np.stack([np.interp(t[sel], fc, q[:, k]) for k in range(4)], 1)
        qi /= np.linalg.norm(qi, axis=1, keepdims=True)
        inp[sel, 10:14] = qi
        # consecutive windows over trusted stretches
        t0 = fc[0]
        while t0 + WINDOW <= fc[-1]:
            inw = (fc >= t0) & (fc <= t0 + WINDOW)
            k0, k1 = np.argmin(abs(fc - t0)), np.argmin(abs(fc - t0 - WINDOW))
            if inw.sum() >= 5 and part[k0] == part[k1] and fc[k1] - fc[k0] > 0.9 * WINDOW and ok[inw].mean() >= 0.8 and ok[k0] and ok[k1]:
                r0 = int(np.searchsorted(t, fc[k0]))
                r1 = int(np.searchsorted(t, fc[k1])) - 2
                if 0 <= r0 < r1 < n:
                    extra[r0, :3], extra[r0, 3:6], extra[r0, 6] = pos[k0], vel[k0], 1
                    windows.append((r0, r1, pos[k1], vel[k0], f.name))
                t0 = fc[k1]
            else:
                t0 += 1.0 / 5
    return np.hstack([inp, extra]).astype(np.float32), windows


def run(sessions, preset_for, wind_for, jobs=3, keep=None):
    from concurrent.futures import ThreadPoolExecutor
    F = flights(sessions, flew_only=False)
    items = []
    for key in sorted({(f.session, f.boot) for f in F}):
        fs = sorted([f for f in F if (f.session, f.boot) == key], key=lambda f: f.t[0])
        sess = next(s for s in sessions if os.path.basename(os.path.abspath(s)) == key[0])
        tracks = locate.load_path(SCENE, sess, key[1])
        if tracks:
            items.append((key, fs, tracks))

    def one(item):
        key, fs, tracks = item
        inp, win = boot_rows(fs, tracks, wind_for(key[0]))
        if not win:
            return key, []
        o = run_harness(inp, DATA_DIR, preset_for(*key), None, free=True)
        if keep:
            # the simulated flight, for tools/sessions/scene/side_by_side.py
            os.makedirs(keep, exist_ok=True)
            np.savez_compressed(os.path.join(keep, f'{key[0]}_b{key[1]}.npz'), t=o[:, 0], pos=o[:, 1:4], q=o[:, 7:11],
                                win=np.array([(inp[r0, 0], inp[r1, 0]) for r0, r1, *_ in win]).reshape(-1, 2))
        return key, [(o[r1, 1:4] - end, vel, name) for r0, r1, end, vel, name in win]
    out = {}
    with ThreadPoolExecutor(jobs) as ex:
        for key, errs in ex.map(one, items):
            out[f'{key[0]}/b{key[1]}'] = errs
    return out


def score(res):
    e = np.array([x[0] for v in res.values() for x in v])
    if not len(e):
        return dict(n=0)
    h = np.hypot(e[:, 0], e[:, 1])
    return dict(n=len(e), horiz_rms=float(np.sqrt(np.mean(h ** 2))), horiz_median=float(np.median(h)),
                vert_rms=float(np.sqrt(np.mean(e[:, 2] ** 2))), mean=e.mean(0).round(2).tolist())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('sessions', nargs='*')
    ap.add_argument('--scene', help='the scene the paths were found in (default: the first in data/scenes)')
    ap.add_argument('--window', type=float, default=2.0, help='s flown before comparing (default 2)')
    ap.add_argument('--out', help='the result file (default <work>/training/drag.json)')
    a = ap.parse_args()
    global SCENE, WINDOW
    WINDOW = a.window
    SCENE = os.path.abspath(a.scene) if a.scene else SCENE
    sessions = [os.path.abspath(s) for s in (a.sessions or default_sessions())]
    train = json.load(open(os.path.join(WORK, 'training', 'train.json')))
    start = train['start_mah']

    def presets_for(tag, cd, rd):
        def name_for(session, boot):
            b = dict(batCapacityCharged=round(320.0 - start.get(f'{session}/b{boot}', 0.0), 1))
            return write_trial(DATA_DIR, f'{tag}-{session}-b{boot}', quad=dict(frameDragConstant=cd, rotorDragFactor=rd),
                               battery=b)
        return name_for
    still = lambda s: (0.0, 0.0)  # noqa: E731
    history = []
    best = None
    for cd in (0.6, 1.2, 2.4, 3.6):
        for rd in (0.0, 1.0, 2.0):
            tag = f'drag-c{cd:g}-r{rd:g}'
            res = run(sessions, presets_for(tag, cd, rd), still)
            sc = score(res)
            history.append(dict(cd=cd, rd=rd, **sc, by_battery={k: score({k: v}) for k, v in res.items() if v}))
            print(f'{tag}: {sc}', flush=True)
            if sc['n'] and (best is None or sc['horiz_rms'] < best[0]):
                best = (sc['horiz_rms'], cd, rd, res)
    _, cd, rd, res = best
    # the batteries must agree before a preset changes
    for k in sorted(history[0]['by_battery']):
        b = min(history, key=lambda h: h['by_battery'][k]['horiz_rms'])
        print(f"{k}: best drag {b['cd']} rotor {b['rd']}, {b['by_battery'][k]['horiz_rms']:.2f} m over "
              f"{b['by_battery'][k]['n']} windows (at the overall best: "
              f"{next(h for h in history if (h['cd'], h['rd']) == (cd, rd))['by_battery'][k]['horiz_rms']:.2f} m)", flush=True)
    # wind: the windows' end errors against the wind, by finite differences, then least squares
    names = sorted({os.path.basename(s) for s in sessions})
    J = {}
    for s in names:
        for axis, w in (('x', (1.0, 0.0)), ('y', (0.0, 1.0))):
            tag = f'drag-wind-{s}-{axis}'
            r2 = run(sessions, presets_for(f'drag-c{cd:g}-r{rd:g}', cd, rd), lambda ss, s=s, w=w: w if ss == s else (0.0, 0.0))
            J[(s, axis)] = r2
    wind = {}
    for s in names:
        A, y = [], []
        for key, errs in res.items():
            if not key.startswith(s):
                continue
            ex = J[(s, 'x')][key]
            ey = J[(s, 'y')][key]
            for (e0, _, _), (e1, _, _), (e2, _, _) in zip(errs, ex, ey):
                A.append(np.stack([(e1 - e0)[:2], (e2 - e0)[:2]], 1))
                y.append(-e0[:2])
        if A:
            A = np.concatenate(A)
            y = np.concatenate(y)
            w, *_ = np.linalg.lstsq(A, y, rcond=None)
            wind[s] = w.round(2).tolist()
    res_w = run(sessions, presets_for(f'drag-c{cd:g}-r{rd:g}', cd, rd), lambda s: tuple(wind.get(s, (0.0, 0.0))),
                keep=os.path.join(WORK, 'training', 'replay', 'drag-final'))
    sc_w = score(res_w)
    print(f'best drag {cd} rotor {rd}; wind {wind}: {sc_w}', flush=True)
    json.dump(dict(window_s=WINDOW, frameDragConstant=cd, rotorDragFactor=rd, wind=wind, history=history,
                   with_wind=sc_w, windows=sum(len(v) for v in res.values()),
                   errors={k: [[*np.round(e, 3).tolist(), *np.round(v_, 2).tolist(), n_] for e, v_, n_ in v] for k, v in res_w.items()}),
              open(a.out or os.path.join(WORK, 'training', 'drag.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
