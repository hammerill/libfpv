#!/usr/bin/env python3
"""How right are locate.py's paths? Two checks that don't use the video:

  - the pilot's audio (tools/sessions/training/audio_track.py): the motors' sound took
    distance / 343 s to reach the phone in the car, so it measures the distance from the car;
  - the rests: where the real quad sat still, the path must not move.
The audio isn't used to find the path, so this is an independent comparison; on 2026-12-27 it
disagreed with the clicked poses themselves (60 m heard, 98 m seen), so read it with care.

    check_track.py <scene_dir> <session>...   prints per battery and writes <work>/<session>/track_check.json
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..'))
from common import session_work  # noqa: E402
import scene as scene_mod  # noqa: E402
import locate as L  # noqa: E402


def check(scene_dir, sess):
    sess = os.path.abspath(sess)
    name = os.path.basename(sess)
    w = session_work(sess)
    cfg = scene_mod.load(scene_dir)
    cars = [c for c in cfg.get('cars', []) if 'model' in c and c.get('session') in (None, name)]
    pilot = np.r_[scene_mod.feature_points(cfg, cars[0])[0], 1.0] if cars else np.array([0, 0, 1.0])
    ap = os.path.join(w, 'audio_track.npz')
    A = np.load(ap) if os.path.exists(ap) else None
    out = {}
    for fn in sorted(os.listdir(w)):
        if not (fn.startswith('track_b') and fn.endswith('.npz')):
            continue
        boot = int(fn[7:-4])
        z = np.load(os.path.join(w, fn))
        for log in sorted({int(k.split('_')[0][1:]) for k in z.files}):
            g = lambda k: z[f'l{log}_{k}']  # noqa: E731
            fc, pos, good, rest = g('fc'), g('pos'), g('good'), g('rest')
            r = dict(frames=int(len(fc)), matched=float(good.mean()))
            if rest.sum() > 1:
                # the largest move between two keyframes while resting
                d = np.linalg.norm(np.diff(pos[rest], axis=0), axis=1)
                r['rest_jump_m'] = float(d.max()) if len(d) else 0.0
            if A is not None:
                sel = (A['boot'] == boot) & (A['log'] == log) & (A['score'] > 2.0)
                tr = L.load_track(scene_dir, sess, boot).get(log)
                ta, da = A['t'][sel], A['dist'][sel]
                inside = (ta >= fc[0]) & (ta <= fc[-1])
                ta, da = ta[inside], da[inside]
                if len(ta) > 5:
                    dv = np.linalg.norm(np.stack([np.interp(ta, fc, pos[:, k]) for k in range(3)], 1) - pilot, axis=1)
                    gm = np.interp(ta, fc, tr['trusted'].astype(float)) > 0.5 if tr is not None else np.zeros(len(ta), bool)
                    err = dv - da
                    r['audio_frames'] = int(len(ta))
                    r['audio_median_abs_m'] = float(np.median(np.abs(err)))
                    r['audio_median_abs_trusted_m'] = float(np.median(np.abs(err[gm]))) if gm.sum() > 5 else None
                    r['audio_corr'] = float(np.corrcoef(dv, da)[0, 1])
                    r['audio_dist_range_m'] = [float(da.min()), float(da.max())]
            out[f'b{boot}/l{log}'] = r
            print(name, f'b{boot} l{log}', {k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items()})
    json.dump(out, open(os.path.join(w, 'track_check.json'), 'w'), indent=1)
    return out


if __name__ == '__main__':
    for s in sys.argv[2:]:
        check(sys.argv[1], s)
