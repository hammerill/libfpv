"""The real quad's attitude, from its gyro (docs/SESSIONS.md, "Physics training").

Betaflight's gyro (roll, pitch, yaw) is the body's rotation about X forward, Y left, Z up
(the replay checked the signs against libfpv's own quad). Integrated from the attitude the
accelerometer gives while the quad rests, and set again from it at every rest; yaw starts at
0 at each log's start. The accelerometer flies too high a share of thrust to correct tilt in
flight, so between two rests this is the gyro alone: check_drift() says how far it got.
"""
import numpy as np
from numba import njit

ACC_SIGN = np.array([1.0, 1.0, 1.0])   # board accelerometer axes -> body FLU (checked by check_drift)


@njit(cache=True)
def _integrate(t, w, up, rest):
    n = len(t)
    q = np.zeros((n, 4))   # x, y, z, w (libfpv's order)
    qx, qy, qz, qw = 0.0, 0.0, 0.0, 1.0
    yaw = 0.0
    for i in range(n):
        if rest[i]:
            # tilt from the accelerometer, keeping the current heading
            yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            ux, uy, uz = up[i, 0], up[i, 1], up[i, 2]
            nn = np.sqrt(ux * ux + uy * uy + uz * uz)
            if nn > 1e-3:
                ux /= nn; uy /= nn; uz /= nn
                ax, ay = uy, -ux
                s = np.sqrt(ax * ax + ay * ay)
                tx, ty, tz, tw = 0.0, 0.0, 0.0, 1.0
                if s > 1e-6:
                    ang = np.arctan2(s, uz)
                    tx, ty, tw = ax / s * np.sin(ang / 2), ay / s * np.sin(ang / 2), np.cos(ang / 2)
                elif uz < 0:
                    tx, tw = 1.0, 0.0
                yz, yw = np.sin(yaw / 2), np.cos(yaw / 2)
                # q = yaw * tilt
                qx = yw * tx - yz * ty
                qy = yw * ty + yz * tx
                qz = yz * tw + yw * tz
                qw = yw * tw - yz * tz
        elif i > 0:
            dt = t[i] - t[i - 1]
            if 0 < dt < 0.05:
                wx, wy, wz = w[i, 0] * dt * 0.5, w[i, 1] * dt * 0.5, w[i, 2] * dt * 0.5
                # q = q * (wx, wy, wz, 1)
                nx = qw * wx + qx + qy * wz - qz * wy
                ny = qw * wy - qx * wz + qy + qz * wx
                nz = qw * wz + qx * wy - qy * wx + qz
                nw = qw - qx * wx - qy * wy - qz * wz
                nn = np.sqrt(nx * nx + ny * ny + nz * nz + nw * nw)
                qx, qy, qz, qw = nx / nn, ny / nn, nz / nn, nw / nn
        q[i, 0], q[i, 1], q[i, 2], q[i, 3] = qx, qy, qz, qw
    return q


def attitude(f, rest):
    """Quaternions (x, y, z, w), body FLU -> world (X, Y, Z up), per log sample."""
    return _integrate(f.t, np.radians(f.gyro), f.acc * ACC_SIGN, rest)


def up_in_body(q):
    x, y, z, w = q.T
    return np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1)
