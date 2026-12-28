#!/usr/bin/env python3
"""Fit the motor, ESC and prop-torque model to every flight's rpm and battery current.

The model is SimITL's own (third_party/SimITL/src/sim/physics.cpp, with libfpv's patches):
    volts   = command(t - delay) * vbat_sagged
    Tm      = 8.3/kV * ((volts - rpm/kV)/R - I0)          motorTorque
    Tp      = kz*kq * (rpm/propMaxRpm)^2                    propTorque, static (no inflow)
    J drpm  = (Tm - Tp) dt * 60/2pi, clamped to |volts*kV - rpm| per step
    I0      = motorI0 + I1 * rpm/30000 (I1 = 0 in SimITL; an optional x[11], tried on 2026-12-28 and not adopted)
    Iphase  = Tm*kV/8.3 + I0 ;  Ibat = sum |Iphase| * cmd + electronicsPower / vbat
Inputs are the log's motor command and its measured (sagged) pack voltage, so the battery
model plays no part here. Output: rpm per motor and the pack current, against the log.

Usage: python -I fit_motor.py [SESSION...]   (default: every synced session)
Writes <work>/training/motor_fit.json.
"""
import sys, os, json
import numpy as np
from numba import njit
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from data import flights, default_sessions, WORK  # noqa: E402

PROP_MAX_RPM = 48000.0   # gemfan-1219s-3.json propMaxRpm (only scales kq)


@njit(cache=True)
def simulate(t, cmd, vbat, kv, R, I0, kq, J, delay, scale4, sub, I1=0.0):
    n = len(t)
    rpm = np.zeros((n, 4)); ibat = np.zeros(n)
    r = np.zeros(4)
    j = 0  # index of the delayed command
    for i in range(n):
        if i == 0:
            continue
        dt = t[i] - t[i - 1]
        if dt <= 0 or dt > 0.05:     # a gap in the log: restart from the measurement
            for m in range(4):
                r[m] = rpm[i - 1, m]
            dt = 0.0
        while j + 1 < n and t[j + 1] <= t[i] - delay:
            j += 1
        h = dt / sub
        tot = 0.0
        for m in range(4):
            k = kv * scale4[m]
            c = cmd[j, m]
            v = c * vbat[i]
            iph = 0.0
            for s in range(sub):
                cur = (v - r[m] / k) / R
                i0 = I0 + I1 * abs(r[m]) / 30000.0
                tm = 8.3 / k * cur
                if r[m] > 1.0:
                    tm -= 8.3 / k * i0
                elif tm > 8.3 / k * i0:
                    tm -= 8.3 / k * i0
                else:
                    tm = 0.0
                tp = kq * (r[m] / PROP_MAX_RPM) ** 2
                dr = (tm - tp) / J * h * 60.0 / (2 * np.pi)
                lim = abs(v * k - r[m])
                if dr > lim:
                    dr = lim
                if dr < -lim:
                    dr = -lim
                r[m] += dr
                iph = tm * k / 8.3 + (i0 if r[m] > 1.0 else 0.0)
            if c <= 0.0:
                r[m] = 0.0 if r[m] < 300 else r[m]
            rpm[i, m] = r[m]
            tot += abs(iph) * min(max(c, 0.0), 1.0)
        ibat[i] = tot
    return rpm, ibat


NAMES = ['kV', 'R', 'I0', 'kq', 'J', 'delay', 'Pe', 's1', 's2', 's3', 's4']
X0 = [25000, 0.226, 0.25, 0.1506 * 0.0065, 2.2e-8, 0.0025, 2.0, 0.98, 0.99, 0.985, 1.0]
LO = [15000, 0.05, 0.0, 1e-5, 2e-9, 0.0, 0.0, 0.85, 0.85, 0.85, 0.85]
HI = [40000, 0.8, 1.5, 5e-3, 2e-7, 0.01, 6.0, 1.15, 1.15, 1.15, 1.15]
SC = np.array([1e4, 0.1, 0.1, 1e-3, 1e-8, 1e-3, 1.0, 0.1, 0.1, 0.1, 0.1])


def model(F, x, sub=2):
    kv, R, I0, kq, J, delay, Pe = x[:7]
    s4 = np.array(x[7:11])
    I1 = x[11] if len(x) > 11 else 0.0
    out = []
    for f in F:
        rpm, ib = simulate(f.t, f.cmd, f.vbat, kv, R, I0, kq, J, delay, s4, sub, I1)
        ib = ib + Pe / np.maximum(f.vbat, 1.0)
        out.append((rpm, ib))
    return out


def masks(f):
    # armed with the motors commanded (dynamic idle keeps them running in flight);
    # skip the first 0.3 s of each log (the ESC start from standstill)
    return (f.cmd.max(1) > 0) & (f.t > f.t[0] + 0.3)


def residuals(x, F):
    """Every sample of every flight, weighted by the time it covers (a 3.2 kHz log counts as
    much per second as an 800 Hz one): rpm in units of 1000 rpm, current in units of 0.3 A."""
    res = []
    for f, (rpm, ib) in zip(F, model(F, x)):
        m = masks(f)
        w = np.sqrt(np.clip(f.dt[m], 0, 0.01) / 0.00125)
        res.append(((rpm - f.rpm)[m] * w[:, None]).ravel() / 1000.0)
        res.append((ib - f.amp)[m] * w / 0.3)
    return np.concatenate(res)


def report(F, x, label):
    rows = []
    for f, (rpm, ib) in zip(F, model(F, x)):
        m = masks(f)
        e = (rpm - f.rpm)[m]
        rows.append(dict(flight=f.name, rpm_rmse=float(np.sqrt((e ** 2).mean())), rpm_bias=float(e.mean()),
                         amp_rmse=float(np.sqrt(((ib - f.amp)[m] ** 2).mean())), amp_bias=float((ib - f.amp)[m].mean())))
    print(f"--- {label}")
    for r in rows:
        print(f"  {r['flight']:20s} rpm rmse {r['rpm_rmse']:6.0f} bias {r['rpm_bias']:+6.0f} | amp rmse {r['amp_rmse']:.2f} bias {r['amp_bias']:+.2f}")
    return rows


def main(sessions):
    F = flights(sessions)
    x0 = np.array(X0, float)
    before = report(F, x0, 'current preset (betafpv 0702 25000kV + gemfan 1219S), all flights')
    # first with each motor free (how far apart this quad's four motors and props are),
    # then with the preset's small spread kept: the common values go in the motor preset
    free = least_squares(residuals, x0, args=(F,), bounds=(LO, HI), x_scale=SC, diff_step=1e-3, max_nfev=200)
    lo, hi = np.array(LO, float), np.array(HI, float)
    lo[7:], hi[7:] = x0[7:] - 1e-6, x0[7:] + 1e-6
    r = least_squares(residuals, np.clip(free.x, lo, hi), args=(F,), bounds=(lo, hi), x_scale=SC, diff_step=1e-3, max_nfev=200)
    report(F, free.x, 'fitted, each motor free')
    after = report(F, r.x, 'fitted, preset spread kept')
    fit = dict(zip(NAMES, map(float, r.x)))
    print(json.dumps(fit, indent=1))
    print('each motor free:', dict(zip(NAMES, np.round(free.x, 5).tolist())))
    os.makedirs(os.path.join(WORK, 'training'), exist_ok=True)
    json.dump(dict(fit=fit, free=dict(zip(NAMES, map(float, free.x))), start=dict(zip(NAMES, X0)), before=before, after=after, cost=float(r.cost),
                   flights=[f.name for f in F]), open(os.path.join(WORK, 'training', 'motor_fit.json'), 'w'), indent=1)


if __name__ == '__main__':
    main(sys.argv[1:] or default_sessions())
