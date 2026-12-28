#!/usr/bin/env python3
"""Replay every battery of the synced sessions in libfpv and compare it with the real flight.

Each battery (boot) is flown once, all its logs in order, with the gaps between them spent
disarmed on the ground: the logged sticks go in (rcCommand turned back into the radio's
channels), the real quad's tune is already the preset's, and whenever the real quad rests on
the ground the simulated one is put down there in the same attitude, lava-style, so the two
never drift apart for longer than one hop. Everything else is free flight.

    python -I replay.py [--preset NAME] [--data-dir DIR] [--tag TAG] [SESSION...]

Writes <work>/training/replay/<tag>/<session>_b<boot>.npz (both sides at 100 Hz) and
<tag>/summary.json. Needs build.sh's harness.
"""
import sys, os, json, argparse, subprocess, struct, tempfile
import numpy as np
from scipy.ndimage import minimum_filter1d

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights, default_sessions, WORK  # noqa: E402
import attitude  # noqa: E402

HARNESS = os.path.join(WORK, 'training', 'bin', 'replay')
ALIGN_EVERY = 1.0   # s between attitude alignments (0 = never)
STEP = 0.001
OUT_HZ = 100


def ground_mask(f):
    """The real quad rests on the ground: throttle down, still, 1 g on the accelerometer."""
    still = (np.abs(f.gyro).max(1) < 25) & (np.abs(np.linalg.norm(f.acc, axis=1) - 1) < 0.12) & (f.rc[:, 3] < 1080)
    n = max(1, int(0.3 / np.median(np.diff(f.t))))
    return minimum_filter1d(still.astype(np.uint8), n, mode='nearest') > 0


WIND = {}   # flight name -> (wx, wy) m/s, the air in the simulated quad's world (none fitted: see docs/SESSIONS.md)


def boot_input(fs):
    rows = []
    for f in fs:
        wx, wy = WIND.get(f.name, (0.0, 0.0))
        t = np.arange(f.t[0], f.t[-1], STEP)
        def I(x):
            return np.interp(t, f.t, x)
        g = I(ground_mask(f).astype(float)) > 0.5
        # a log starts at the arm, on the ground: until the throttle comes up
        k = np.flatnonzero(I(f.rc[:, 3]) > 1080)
        g[:k[0] if len(k) else len(g)] = True
        up = np.stack([I(f.acc[:, k]) for k in range(3)], 1)
        # the real attitude: the gyro's, set level (or upside down) at every rest (the
        # accelerometer reads a 10-20 degree offset at rest on this quad: not trusted for tilt)
        rest = ground_mask(f)
        k0 = np.flatnonzero(f.rc[:, 3] > 1080)
        rest[:k0[0] if len(k0) else len(rest)] = True
        lvl = np.zeros_like(f.acc); lvl[:, 2] = np.where(f.acc[:, 2] < 0, -1.0, 1.0)
        q = attitude._integrate(f.t, np.radians(f.gyro), lvl, rest)
        qi = np.stack([I(q[:, k]) for k in range(4)], 1)
        qi /= np.linalg.norm(qi, axis=1, keepdims=True)
        # align once a second, when the real quad is turning slowly (lava: 1 s, 3 s in rotations)
        calm = I(np.abs(f.gyro).max(1)) < 150
        align = np.zeros(len(t))
        if ALIGN_EVERY:
            last = -1e9
            for i in np.flatnonzero(calm & ~g):
                if t[i] - last >= ALIGN_EVERY:
                    align[i] = 1; last = t[i]
        rows.append(np.column_stack([
            t,
            I(f.rc[:, 0]) / 500, I(f.rc[:, 1]) / 500,       # roll, pitch: rcCommand = stick * 500
            (I(f.rc[:, 3]) - 1500) / 500,                     # throttle 1000..2000
            -I(f.rc[:, 2]) / 500,                             # yaw: Betaflight negates rcCommand[yaw]
            np.ones_like(t), g, up, qi, align, np.full(len(t), wx), np.full(len(t), wy)]).astype(np.float32))
    return np.concatenate(rows)


def run_harness(inp, data_dir, preset, cli, free=False):
    with tempfile.TemporaryDirectory(dir=os.path.join(WORK, 'training')) as td:
        pin, pout = os.path.join(td, 'in.bin'), os.path.join(td, 'out.bin')
        with open(pin, 'wb') as fh:
            fh.write(struct.pack('<II', *inp.shape)); fh.write(inp.tobytes())
        r = subprocess.run([HARNESS, data_dir, preset, cli or '-', pin, pout] + (['free'] if free else []),
                           capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(r.stderr[-2000:])
        raw = open(pout, 'rb').read()
        n, c = struct.unpack('<II', raw[:8])
        return np.frombuffer(raw[8:], np.float32).reshape(n, c)


def body_rates(o):
    """World angular velocity -> body (X forward, Y left, Z up), then Betaflight's signs
    (roll right, pitch nose up?, yaw nose right), deg/s; see SIGN, checked on the first run."""
    q = o[:, 7:11].astype(float); w = o[:, 11:14].astype(float)
    x, y, z, s = q.T
    # rotate w by the inverse of q
    R = np.stack([
        np.stack([1 - 2*(y*y + z*z), 2*(x*y - s*z), 2*(x*z + s*y)], 1),
        np.stack([2*(x*y + s*z), 1 - 2*(x*x + z*z), 2*(y*z - s*x)], 1),
        np.stack([2*(x*z - s*y), 2*(y*z + s*x), 1 - 2*(x*x + y*y)], 1)], 1)
    wb = np.einsum('nji,nj->ni', R, w)
    return np.degrees(wb) * SIGN, R


SIGN = np.array([1.0, 1.0, 1.0])   # body X, Y, Z rates -> Betaflight roll, pitch, yaw


def compare(fs, o):
    """Both sides on the real logs' timeline at OUT_HZ."""
    gyro_sim, R = body_rates(o)
    res = dict(t=[], real={}, sim={})
    keys = dict(rpm=(4,), cmd=(4,), vbat=(), amp=(), gyro=(3,), ground=(), sp=(3,), thr=())
    for k in keys:
        res['real'][k] = []; res['sim'][k] = []
    res['sim'].update(pos=[], vel=[], alt=[], tilt=[])
    for f in fs:
        t = np.arange(f.t[0], f.t[-1], 1 / OUT_HZ)
        res['t'].append(t)
        def I(x):
            return np.interp(t, f.t, x) if x.ndim == 1 else np.stack([np.interp(t, f.t, x[:, k]) for k in range(x.shape[1])], 1)
        res['real']['rpm'].append(I(f.rpm)); res['real']['cmd'].append(I(f.cmd))
        res['real']['vbat'].append(I(f.vbat)); res['real']['amp'].append(I(f.amp))
        res['real']['gyro'].append(I(f.gyro)); res['real']['ground'].append(I(ground_mask(f).astype(float)) > 0.5)
        res['real']['sp'].append(I(f.sp[:, :3])); res['real']['thr'].append(I(f.rc[:, 3]))
        # the harness rows of this log
        m = (o[:, 0] >= f.t[0] - 1e-4) & (o[:, 0] <= f.t[-1] + 1e-4)
        ot = o[m, 0]
        def J(x):
            return np.interp(t, ot, x) if x.ndim == 1 else np.stack([np.interp(t, ot, x[:, k]) for k in range(x.shape[1])], 1)
        res['sim']['rpm'].append(J(o[m, 14:18])); res['sim']['cmd'].append(J(o[m, 18:22]))
        res['sim']['vbat'].append(J(o[m, 26])); res['sim']['amp'].append(J(o[m, 27]))
        res['sim']['gyro'].append(J(gyro_sim[m])); res['sim']['ground'].append(J(o[m, 31]) > 0.5)
        res['sim']['sp'].append(np.zeros((len(t), 3))); res['sim']['thr'].append(np.zeros(len(t)))
        res['sim']['pos'].append(J(o[m, 1:4])); res['sim']['vel'].append(J(o[m, 4:7]))
        res['sim']['alt'].append(J(o[m, 3])); res['sim']['tilt'].append(np.degrees(np.arccos(np.clip(J(R[m, 2, 2]), -1, 1))))
    flags = []
    for f, t in zip(fs, res['t']):
        e = np.zeros(len(t), bool)
        if f.clean_end and len(t):
            e[-1] = True
        flags.append(e)
    res['log_end_clean'] = np.concatenate(flags)
    for side in ('real', 'sim'):
        for k in list(res[side]):
            res[side][k] = np.concatenate(res[side][k])
    res['t'] = np.concatenate(res['t'])
    return res


def metrics(r):
    """Lava's binned comparisons plus every sample's error, in the air only."""
    air = (~r['real']['ground']) & (r['real']['thr'] > 1050)
    R, S = r['real'], r['sim']
    out = {'air_seconds': float(air.sum() / OUT_HZ)}
    e = (S['rpm'] - R['rpm'])[air]
    out['rpm_bias'] = float(e.mean()); out['rpm_rmse'] = float(np.sqrt((e ** 2).mean()))
    out['rpm_mean_real'] = float(R['rpm'][air].mean()); out['rpm_mean_sim'] = float(S['rpm'][air].mean())
    out['cmd_mean_real'] = float(R['cmd'][air].mean()); out['cmd_mean_sim'] = float(S['cmd'][air].mean())
    out['vbat_bias'] = float((S['vbat'] - R['vbat'])[air].mean())
    out['amp_bias'] = float((S['amp'] - R['amp'])[air].mean())
    g = (S['gyro'] - R['gyro'])[air]
    out['gyro_rmse'] = np.sqrt((g ** 2).mean(0)).round(1).tolist()
    out['gyro_corr'] = [float(np.corrcoef(S['gyro'][air, k], R['gyro'][air, k])[0, 1]) for k in range(3)]
    # throttle bands: the command the PID asks for per throttle stick, real vs sim
    bands = [1000, 1200, 1300, 1400, 1500, 1600, 1800, 2001]
    tb = []
    for a, b in zip(bands[:-1], bands[1:]):
        m = air & (R['thr'] >= a) & (R['thr'] < b)
        if m.sum() > 50:
            tb.append(dict(band=[a, b], n=int(m.sum()), rpm_real=float(R['rpm'][m].mean()), rpm_sim=float(S['rpm'][m].mean()),
                           amp_real=float(R['amp'][m].mean()), amp_sim=float(S['amp'][m].mean())))
    out['throttle_bands'] = tb
    # roll/pitch rate per setpoint band: does the simulated quad reach the rates the real one did
    rb = []
    for lo, hi in [(100, 300), (300, 600), (600, 1000), (1000, 2000)]:
        for ax in (0, 1, 2):
            m = air & (np.abs(R['sp'][:, ax]) >= lo) & (np.abs(R['sp'][:, ax]) < hi)
            if m.sum() > 30:
                rb.append(dict(axis=ax, band=[lo, hi], n=int(m.sum()),
                               real=float(np.mean(np.abs(R['gyro'][m, ax]))), sim=float(np.mean(np.abs(S['gyro'][m, ax])))))
    out['rate_bands'] = rb
    # altitude where the real quad came down: the simulated one should be on the ground too.
    # Each hop (take-off to landing, within one log) gives its height error and its length.
    g = R['ground'].astype(int)
    up = np.flatnonzero(np.diff(g) == -1); down = np.flatnonzero(np.diff(g) == 1)
    # a log that ends cleanly ends with a disarm on the ground: a landing too
    ends = np.flatnonzero(r['log_end_clean'])
    down = np.unique(np.r_[down, ends[g[ends] == 0]]).astype(int)
    hops = []
    for d in down:
        u = up[up < d]
        if len(u) and np.all(np.diff(r['t'][u[-1]:d + 1]) < 0.05):   # same log
            hops.append(dict(t0=float(r['t'][u[-1]]), t1=float(r['t'][d]), alt=float(S['alt'][d])))
    out['hops'] = hops
    out['touchdown_alt'] = [h['alt'] for h in hops]
    return out


def replay_boots(sessions, preset_for, tag, free=False, data_dir=None, cli=None, jobs=3, only=None, quiet=False):
    """Replay every battery; preset_for(session, boot) names the preset to fly. Returns the
    summary (and writes the npz files and summary.json under replay/<tag>)."""
    from concurrent.futures import ThreadPoolExecutor
    data_dir = data_dir or os.path.join(WORK, 'training', 'datadir')
    outdir = os.path.join(WORK, 'training', 'replay', tag)
    os.makedirs(outdir, exist_ok=True)
    F = flights(sessions or default_sessions(), flew_only=False)
    keys = []
    for key in sorted({(f.session, f.boot) for f in F}):
        fs = sorted([f for f in F if (f.session, f.boot) == key], key=lambda f: f.t[0])
        if any(f.cmd.max() > 0 for f in fs) and (not only or f'{key[0]}/b{key[1]}' in only):
            keys.append((key, fs))

    def one(item):
        key, fs = item
        o = run_harness(boot_input(fs), data_dir, preset_for(*key), cli, free)
        r = compare(fs, o)
        m = metrics(r)
        np.savez_compressed(os.path.join(outdir, f'{key[0]}_b{key[1]}.npz'), t=r['t'],
                            **{f'real_{k}': v for k, v in r['real'].items()}, **{f'sim_{k}': v for k, v in r['sim'].items()})
        return f'{key[0]}/b{key[1]}', m

    summary = {}
    with ThreadPoolExecutor(jobs) as ex:
        for name, m in ex.map(one, keys):
            summary[name] = m
            if not quiet:
                print(f"{name:14s} air {m['air_seconds']:5.0f}s rpm real {m['rpm_mean_real']:6.0f} sim {m['rpm_mean_sim']:6.0f} "
                      f"(rmse {m['rpm_rmse']:5.0f})  cmd {m['cmd_mean_real']:.3f}/{m['cmd_mean_sim']:.3f}  V {m['vbat_bias']:+.2f}  "
                      f"A {m['amp_bias']:+.2f}  gyro corr {np.round(m['gyro_corr'], 2)}  "
                      f"touchdown alt {np.round(m['touchdown_alt'], 1).tolist()}", flush=True)
    json.dump(summary, open(os.path.join(outdir, 'summary.json'), 'w'), indent=1)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--preset', default='BetaFPV Air65 II Freestyle')
    ap.add_argument('--data-dir', default=None)
    ap.add_argument('--cli', default=None)
    ap.add_argument('--tag', default='baseline')
    ap.add_argument('--free', action='store_true', help='no ground: measure the height error of every hop')
    ap.add_argument('--boot', action='append', help='only SESSION/bN (repeatable)')
    ap.add_argument('sessions', nargs='*')
    a = ap.parse_args()
    replay_boots(a.sessions, lambda s, b: a.preset, a.tag, a.free, a.data_dir, a.cli, only=a.boot)


if __name__ == '__main__':
    main()
