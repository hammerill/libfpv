#!/usr/bin/env python3
"""Fit the moments of inertia to every airborne sample: angular acceleration (the gyro's
derivative) against the torque the four rotors make (their measured rpm through the prop's
thrust and torque, the same model the simulation uses), as D38 did on flips alone.

    torque_roll  = arm * (T3 + T4 - T1 - T2)        (Betaflight motor order: RR, FR, RL, FL)
    torque_pitch = arm * (T2 + T4 - T1 - T3)
    torque_yaw   = Q1 + Q4 - Q2 - Q3                 (props-in: 1 and 4 spin one way)
    T = kz (1 + duct) (rpm / propMaxRpm)^2,  Q = kz * torqueFactor * (rpm / propMaxRpm)^2

Both sides are band-passed alike (0.5-25 Hz) so the fit sees the manoeuvres, not the steady
offsets or the noise. Writes <work>/training/inertia_fit.json.

    python -I fit_inertia.py [--kz K] [--torque-factor Q] [SESSION...]
"""
import sys, os, json, argparse
import numpy as np
from scipy.signal import butter, sosfiltfilt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights, default_sessions, WORK  # noqa: E402
from presets import builtin  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--kz', type=float, default=None)
    ap.add_argument('--torque-factor', type=float, default=None)
    ap.add_argument('sessions', nargs='*')
    a = ap.parse_args()
    prop, quad = builtin('propeller'), builtin('quad')
    kz = a.kz or prop['propThrustFactor']['z']
    tf = a.torque_factor or prop['propTorqueFactor']
    duct = quad.get('ductThrustGain', 0.0)
    arm = abs(quad['motor1Pos']['x'])
    rmax = prop['propMaxRpm']
    rows = {k: [] for k in ('roll', 'pitch', 'yaw')}
    for f in flights(a.sessions or default_sessions()):
        rate = 1 / np.median(np.diff(f.t))
        sos = butter(2, [0.5, 25], 'bandpass', fs=rate, output='sos')
        air = f.airborne & (f.dt < 2 / rate)
        if air.sum() < rate:
            continue
        T = kz * (1 + duct) * (f.rpm / rmax) ** 2
        Q = kz * tf * (f.rpm / rmax) ** 2
        tau = dict(roll=arm * (T[:, 2] + T[:, 3] - T[:, 0] - T[:, 1]),
                   pitch=arm * (T[:, 1] + T[:, 3] - T[:, 0] - T[:, 2]),
                   yaw=Q[:, 0] + Q[:, 3] - Q[:, 1] - Q[:, 2])
        w = np.radians(f.gyro)
        alpha = np.gradient(w, f.t, axis=0)
        for k, ax in (('roll', 0), ('pitch', 1), ('yaw', 2)):
            x = sosfiltfilt(sos, tau[k]); y = sosfiltfilt(sos, alpha[:, ax])
            step = max(1, int(rate / 400))
            rows[k].append((x[air][::step], y[air][::step], f.name))
    out = {}
    for k, parts in rows.items():
        x = np.concatenate([p[0] for p in parts]); y = np.concatenate([p[1] for p in parts])
        s = (x @ y) / (x @ x)                       # alpha = s * tau  ->  I = 1/|s|
        r = np.corrcoef(x, y)[0, 1]
        per = [float(abs((p[0] @ p[1]) / (p[0] @ p[0]))) for p in parts]
        out[k] = dict(inv_inertia=float(abs(s)), inertia=float(1 / abs(s)), r=float(r), n=int(len(x)),
                      per_flight=dict(zip([p[2] for p in parts], per)))
        print(f'{k:5s} 1/I {abs(s):8.0f}  I {1 / abs(s):.2e} kg m^2  r {r:+.2f}  per flight {np.round(per, -3).tolist()}')
    out['used'] = dict(kz=kz, torque_factor=tf, duct=duct, arm=arm)
    json.dump(out, open(os.path.join(WORK, 'training', 'inertia_fit.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
