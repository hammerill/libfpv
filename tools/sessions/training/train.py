#!/usr/bin/env python3
"""Train the Air65 II preset on every battery of the synced sessions (docs/SESSIONS.md,
"Physics training").

1. fit_motor.py and fit_battery.py must have run (offline fits of the motor, ESC and pack
   against every sample of every log).
2. Their values go into a trial preset; each battery flies with a pack as charged as the real
   one was when it was plugged in (the battery fit's starting charge).
3. The prop's thrust is set from the replays themselves: with no ground in the way, the
   simulated quad must come back to the height the real one landed at. Each hop's height
   error over its length squared is the mean excess of vertical force; the thrust is scaled
   until it is gone (a few rounds, every hop of every battery at once).
4. The inertia is scaled until the simulated motors spread as much as the real ones to fly
   the same rates (the PID's effort, the real quad's own measure of its inertia).

    python -I train.py [--rounds N] [SESSION...]
Writes <work>/training/train.json and replay/<tag>/ for every round.
"""
import sys, os, json, argparse
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import default_sessions, WORK  # noqa: E402
from presets import write_trial, builtin  # noqa: E402
from replay import replay_boots  # noqa: E402

G = 9.81
DATA_DIR = os.path.join(WORK, 'training', 'datadir')


def load(name):
    return json.load(open(os.path.join(WORK, 'training', name)))


def hop_force_error(summary, min_len=3.0):
    """Mean vertical acceleration error (m/s^2, + = too much thrust) over every hop."""
    num = den = 0.0
    rows = []
    for name, m in summary.items():
        for h in m.get('hops', []):
            T = h['t1'] - h['t0']
            if T < min_len:
                continue
            da = 2 * h['alt'] / T ** 2
            rows.append(dict(boot=name, T=T, alt=h['alt'], da=da))
            num += da * T; den += T
    return (num / den if den else 0.0), rows


def spread(summary_dir, names, slow=1.0):
    """How hard the PID works the motors against each other to fly the rates, real/sim: the
    roll, pitch and yaw mixes of the four commands, less their 1 s average (a quad's own
    steady offsets: its centre of mass, its unequal motors and props), RMS in the air."""
    from scipy.ndimage import uniform_filter1d
    mix = np.array([[-1, -1, 1, 1], [1, -1, 1, -1], [-1, 1, 1, -1]]) / 4.0   # roll, pitch, yaw (sign free)
    out = {'real': np.zeros(3), 'sim': np.zeros(3)}
    for n in names:
        z = np.load(os.path.join(summary_dir, n.replace('/', '_') + '.npz'))
        air = (~z['real_ground']) & (z['real_thr'] > 1050)
        for side in out:
            m = z[f'{side}_cmd'] @ mix.T
            m = m - uniform_filter1d(m, int(slow * 100), axis=0)
            out[side] += np.sqrt((m[air] ** 2).mean(0)) / len(names)
    return out['real'], out['sim']


def tracking(S):
    """Rate tracking against the real gyro, RMS deg/s per axis, mean over the good packs."""
    g = [m['gyro_rmse'] for k, m in S.items() if k not in DEFECTIVE]
    return np.mean(g, 0)


DEFECTIVE = {'20261227-1/b2', '20261227-1/b3'}   # filled from the notes in main()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--scan', default='0.5,0.7,1,1.4,2', help='inertia multipliers to try')
    ap.add_argument('sessions', nargs='*')
    a = ap.parse_args()
    sessions = a.sessions or default_sessions()
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
    from common import load_notes
    DEFECTIVE.clear()
    for s_ in sessions:
        for b in load_notes(s_).get('packs', {}).get('defective', []):
            DEFECTIVE.add(f'{os.path.basename(os.path.abspath(s_))}/b{b}')
    motor = load('motor_fit.json')['fit']
    bat = load('battery_fit.json')
    q0 = {p['pack']: p['start_mah'] for p in bat['packs']}
    prop0, quad0 = builtin('propeller'), builtin('quad')
    kq = motor['kq']
    motor_over = dict(motorKV=round(motor['kV']), motorR=round(motor['R'], 4), motorI0=round(motor['I0'], 4))
    bat_over = dict(internalResistance=round(bat['R'], 4), voltageCurve=bat['voltageCurve'], batCapacity=320.0)

    def fly(tag, kz, inertia, quiet=True):
        prop_over = dict(propThrustFactor=dict(x=0.0, y=0.0, z=round(kz, 5)),
                         propTorqueFactor=round(kq / kz, 6), propInertia=float('%.3g' % motor['J']))
        quad_over = dict(electronicsPower=round(motor['Pe'], 2), invInertia=inertia)

        def name_for(session, boot):
            start = q0.get(f'{session}/b{boot}', 0.0)     # unknown (defective pack): full
            b = dict(bat_over, batCapacityCharged=round(bat_over['batCapacity'] - start, 1))
            return write_trial(DATA_DIR, f'{tag}-{session}-b{boot}', quad=quad_over, motor=motor_over,
                               propeller=prop_over, battery=b)
        S = replay_boots(sessions, name_for, tag, free=True, data_dir=DATA_DIR, quiet=quiet)
        return S, dict(prop=prop_over, quad=quad_over)

    history = []
    # 1. thrust: every hop's height error, rounds until it is gone
    kz = prop0['propThrustFactor']['z']
    inertia = dict(quad0['invInertia'])
    for rnd in range(a.rounds):
        tag = f'train-thrust{rnd}'
        S, over = fly(tag, kz, inertia, quiet=False)
        da, hops = hop_force_error(S)
        history.append(dict(step='thrust', tag=tag, kz=kz, da=da, hops=hops, tracking=tracking(S).tolist()))
        print(f'--- {tag}: kz {kz:.4f}: hop force error {da:+.3f} m/s^2 over {len(hops)} hops, '
              f'tracking {np.round(tracking(S), 1)} deg/s', flush=True)
        if abs(da) < 0.01:
            break
        kz *= 1 - da / G
    # 2. inertia: per axis, the value whose replay follows the real gyro best
    scan = [float(x) for x in a.scan.split(',')]
    axes = (('roll', 'z', 0), ('pitch', 'x', 1), ('yaw', 'y', 2))
    for label, key, k in axes:
        best = None
        for mlt in scan:
            trial = dict(inertia, **{key: round(quad0['invInertia'][key] / mlt)})
            tag = f'train-{label}{mlt:g}'
            S, over = fly(tag, kz, trial)
            tr = tracking(S)
            history.append(dict(step='inertia', axis=label, multiplier=mlt, tag=tag, invInertia=trial,
                                tracking=tr.tolist()))
            print(f'--- {tag}: inertia x{mlt:g} ({key} {trial[key]}): tracking {np.round(tr, 1)} deg/s', flush=True)
            if best is None or tr[k] < best[0]:
                best = (tr[k], mlt, trial[key])
        inertia[key] = best[2]
        print(f'    {label}: inertia x{best[1]:g}, invInertia.{key} {best[2]}', flush=True)
    S, over = fly('train-final', kz, inertia, quiet=False)
    da, hops = hop_force_error(S)
    history.append(dict(step='final', tag='train-final', kz=kz, da=da, hops=hops, tracking=tracking(S).tolist(),
                        invInertia=inertia))
    json.dump(dict(motor=motor_over, battery=bat_over, start_mah=q0, final=dict(over, kz=kz, invInertia=inertia),
                   history=history, defective=sorted(DEFECTIVE)),
              open(os.path.join(WORK, 'training', 'train.json'), 'w'), indent=1)
    print(json.dumps(dict(over, kz=kz), indent=1))


if __name__ == '__main__':
    main()
