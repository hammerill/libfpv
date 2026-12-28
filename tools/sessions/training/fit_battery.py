#!/usr/bin/env python3
"""Fit the pack's open-circuit curve and internal resistance to every pack's whole discharge.

    V_measured = cells * OCV(used / capacity) - I * R * (1 + (1 - remaining/charged)^2)

(the second factor is libfpv's, physics.cpp updateBat). `used` is the current integrated
from the boot's start: across the logs of a boot, and across the unlogged gaps between them
at the disarmed draw seen at the start of each log. Packs marked defective in a session's
notes.json ("packs": {"defective": [boot, ...]}) are left out.

Usage: python -I fit_battery.py [SESSION...]   Writes <work>/training/battery_fit.json.
"""
import sys, os, json
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights, default_sessions, WORK  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from common import load_notes  # noqa: E402

# SimITL's curve (physics.h mBatVoltageCurve), share of capacity used -> volts per cell
SIM_X = [-0.06, 0.0, 0.1, 0.2, 0.5, 0.6, 0.85, 1.0, 1.015, 1.03]
SIM_V = [4.4, 4.2, 4.05, 3.97, 3.85, 3.7, 3.63, 3.49, 3.4, 3.3]
KNOTS = np.array([0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
# past what the logs cover (no pack was flown below ~35 % left): the knee of SimITL's curve,
# hung from the last fitted point, so a pack flown flat still falls the way packs do
TAIL = [(0.8, -0.08), (0.9, -0.16), (1.0, -0.35), (1.05, -0.65)]
CAP = 320.0          # mAh, betafpv-lava-ii-1s-320mah.json
DISARMED_A = 0.55    # draw between logs (FC, receiver, VTX at power): the logs' disarmed start


def packs(sessions):
    out = []
    for s in sessions:
        bad = set(load_notes(s).get('packs', {}).get('defective', []))
        F = flights([s], flew_only=False)
        for boot in sorted({f.boot for f in F}):
            fs = [f for f in F if f.boot == boot]
            if boot in bad or not any(f.cmd.max() > 0 for f in fs):
                continue
            out.append(fs)
    return out


def series(fs, step=0.02):
    """Resample a pack's logs onto one timeline: t, V, I, mAh used since boot."""
    T, V, I, Q = [], [], [], []
    q, tprev = 0.0, 0.0
    for f in fs:
        q += DISARMED_A * max(0.0, f.t[0] - tprev) / 3.6
        t = np.arange(f.t[0], f.t[-1], step)
        v = np.interp(t, f.t, f.vbat); a = np.interp(t, f.t, f.amp)
        qq = q + np.concatenate([[0], np.cumsum(0.5 * (a[1:] + a[:-1]) * step)]) / 3.6
        T.append(t); V.append(v); I.append(a); Q.append(qq)
        q, tprev = qq[-1], f.t[-1]
    return np.concatenate(T), np.concatenate(V), np.concatenate(I), np.concatenate(Q)


def main(sessions):
    P = [(fs[0].session + f'/b{fs[0].boot}', *series(fs)) for fs in packs(sessions)]
    npk = len(P)

    def unpack(x):
        ocv = np.cumsum(np.concatenate([[x[0]], -np.abs(x[1:len(KNOTS)])]))  # falling curve
        R, gain = x[len(KNOTS)], 1.0       # the logged current is taken as it is
        q0 = x[len(KNOTS) + 1:]            # mAh already used at boot (packs not fully charged)
        return ocv, R, gain, q0

    def res(x):
        ocv, R, gain, q0 = unpack(x)
        r = []
        for k, (name, t, v, i, q) in enumerate(P):
            used = (q + q0[k]) * gain / CAP
            rem = 1 - used
            vm = np.interp(used, KNOTS, ocv) - i * R * (1 + (1 - rem) ** 2)
            r.append((vm - v) / 0.02 / np.sqrt(len(t) / 1000))
        # a smooth curve: the slope may change by about 0.1 V per 10 % between knots
        slope = np.diff(ocv) / np.diff(KNOTS)
        r.append(np.diff(slope) / 1.0)
        return np.concatenate(r)

    x0 = np.concatenate([[4.2], np.full(len(KNOTS) - 1, 0.07), [0.08], np.full(npk, 10.0)])
    lo = np.concatenate([[4.0], np.zeros(len(KNOTS) - 1), [0.0], np.full(npk, 0.0)])
    hi = np.concatenate([[4.35], np.full(len(KNOTS) - 1, 0.5), [0.5], np.full(npk, 100.0)])
    r = least_squares(res, x0, bounds=(lo, hi))
    ocv, R, gain, q0 = unpack(r.x)

    # the current preset for comparison: SimITL's curve, R 0.045 with the same charge factor
    rows = []
    for k, (name, t, v, i, q) in enumerate(P):
        used = (q + q0[k]) * gain / CAP
        fit = np.interp(used, KNOTS, ocv) - i * R * (1 + used ** 2)
        sim = np.interp((q + q0[k]) / CAP, SIM_X, SIM_V) - i * 0.045 * (1 + ((q + q0[k]) / 336.0) ** 2)
        rows.append(dict(pack=name, seconds=float(t[-1] - t[0]), mah_used=float(q[-1] * gain), start_mah=float(q0[k]),
                         rmse_fit=float(np.sqrt(((fit - v) ** 2).mean())), rmse_preset=float(np.sqrt(((sim - v) ** 2).mean())),
                         bias_preset=float((sim - v).mean())))
        print(f"{name:14s} {t[-1]-t[0]:6.0f}s used {q[-1]*gain:5.0f} mAh (from {q0[k]:+.0f})  rmse fit {rows[-1]['rmse_fit']:.3f} V"
              f"  preset {rows[-1]['rmse_preset']:.3f} V (bias {rows[-1]['bias_preset']:+.3f})")
    print('OCV', dict(zip(KNOTS.round(2).tolist(), ocv.round(3).tolist())))
    curve = [[float(k), round(float(v), 3)] for k, v in zip(KNOTS, ocv)] + \
            [[u, round(float(ocv[-1] + dv), 3)] for u, dv in TAIL]
    print('voltageCurve', json.dumps(curve))
    print(f'R {R*1000:.0f} mOhm')
    os.makedirs(os.path.join(WORK, 'training'), exist_ok=True)
    # a thinned copy of every pack for plots
    curves = [dict(pack=n, t=t[::25].round(2).tolist(), v=v[::25].round(3).tolist(), i=i[::25].round(2).tolist(),
                   used=((q[::25] + q0[k]) * gain).round(1).tolist()) for k, (n, t, v, i, q) in enumerate(P)]
    json.dump(dict(knots=KNOTS.tolist(), ocv=ocv.tolist(), voltageCurve=curve, R=float(R), current_gain=float(gain), packs=rows,
                   sim_curve=dict(x=SIM_X, v=SIM_V), curves=curves),
              open(os.path.join(WORK, 'training', 'battery_fit.json'), 'w'))


if __name__ == '__main__':
    main(sys.argv[1:] or default_sessions())
