// libfpv - the action camera's electronic stabilization (stabilizer.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "replay/stabilizer.h"

#include <algorithm>
#include <cmath>

namespace fpv {

Quat jelloRotation(double t, const float rpm[4], const float damage[4], float fps) {
    fps = std::max(fps, 10.0f);
    float pitch = 0, yaw = 0;
    for (int m = 0; m < 4; m++) {
        float hz = std::fabs(rpm[m]) / 60.0f;  // once a turn: the prop's imbalance
        if (hz < 1) continue;
        // its alias against the frame rate: what the video shows
        float alias = std::fmod(hz, fps);
        if (alias > fps * 0.5f) alias = fps - alias;
        float load = std::min(std::fabs(rpm[m]) / 30000.0f, 1.5f);
        float amp = 0.0025f * load * load * (1 + 6 * std::clamp(damage[m], 0.0f, 1.0f));  // radians
        double phase = 2 * 3.14159265358979 * alias * t + m * 1.7;
        pitch += amp * (float)std::sin(phase);
        yaw += amp * 0.6f * (float)std::cos(phase * 1.3 + m);
    }
    return normalize(axisAngle({1, 0, 0}, pitch) * axisAngle({0, 1, 0}, yaw));
}

float stabCrop(float aspect, StabMode mode, float crop, float balanceCrop) {
    float c = 1;
    switch (mode) {
    case StabMode::Off: break;
    case StabMode::Smooth: c = std::clamp(crop, 0.3f, 1.0f); break;
    case StabMode::HorizonBalance:
        // the picture turned by the levelling's limit stays on the sensor
        c = std::min(std::clamp(balanceCrop, 0.3f, 1.0f),
                     0.98f / (aspect * std::sin(kHorizonBalanceLimit) + std::cos(kHorizonBalanceLimit)));
        break;
    case StabMode::HorizonLock:
        // the picture's diagonal within the sensor's height (a little margin)
        c = 0.97f / std::sqrt(1 + aspect * aspect);
        break;
    }
    return c;
}

StabLens stabLens(float fovYDeg, float aspect, StabMode mode, float crop, float balanceCrop) {
    StabLens l;
    aspect = aspect > 0.1f ? aspect : 16.0f / 9.0f;
    l.sensorY = std::tan(std::clamp(fovYDeg, 5.0f, 170.0f) * kPi / 360.0f);
    l.sensorX = l.sensorY * aspect;
    float c = stabCrop(aspect, mode, crop, balanceCrop);
    l.outX = l.sensorX * c;
    l.outY = l.sensorY * c;
    return l;
}

StabLens stabLensForOutput(float outTanY, float aspect, StabMode mode, float crop, float balanceCrop) {
    StabLens l;
    aspect = aspect > 0.1f ? aspect : 16.0f / 9.0f;
    float c = stabCrop(aspect, mode, crop, balanceCrop);
    // a sensor wider than about 170 deg isn't a lens: the picture narrows instead
    const float maxSensor = std::tan(85.0f * kPi / 180.0f);
    l.sensorY = std::min(std::max(outTanY, 0.01f) / c, maxSensor);
    l.sensorX = l.sensorY * aspect;
    l.outY = l.sensorY * c;
    l.outX = l.outY * aspect;
    return l;
}

float stabFovY(const StabLens &l) { return std::atan(l.outY) * 360.0f / kPi; }

bool fitsSensor(Quat d, const StabLens &l) {
    // A rotation maps the output's edges to straight lines (a homography):
    // its corners inside the sensor's rectangle, in front, put all of it there.
    for (int sx = -1; sx <= 1; sx += 2)
        for (int sy = -1; sy <= 1; sy += 2) {
            Vec3 c = rotate(d, Vec3{sx * l.outX, sy * l.outY, 1});
            if (c.z <= 1e-4f) return false;
            if (std::fabs(c.x) > l.sensorX * c.z * 1.0001f || std::fabs(c.y) > l.sensorY * c.z * 1.0001f) return false;
        }
    return true;
}

Quat limitToSensor(Quat real, Quat want, const StabLens &l) {
    real = normalize(real);
    want = normalize(want);
    Quat inv = conj(real);
    if (fitsSensor(inv * want, l)) return want;
    float lo = 0, hi = 1;  // lo always fits (no turn at all)
    for (int i = 0; i < 16; i++) {
        float mid = (lo + hi) * 0.5f;
        if (fitsSensor(inv * normalize(slerp(real, want, mid)), l)) lo = mid;
        else hi = mid;
    }
    return normalize(slerp(real, want, lo));
}

// The smoothed forward and up made an orientation, levelled for the horizon modes.
static Quat level(Vec3 f, Vec3 u, Vec3 worldUp, StabMode mode) {
    f = normalize(f, {0, 0, 1});
    Vec3 su = u - f * dot(u, f);
    su = normalize(su, {0, 1, 0});
    if (mode == StabMode::Off || mode == StabMode::Smooth) return lookRotation(f, su);
    // the level up: the world's up across the view; looking straight up or
    // down there is none, so it fades to the smoothed one there
    Vec3 lu = worldUp - f * dot(worldUp, f);
    float across = length(lu);
    lu = normalize(lu, su);
    Vec3 up = lu;
    if (mode == StabMode::HorizonBalance) {
        // the roll left after levelling up to the limit
        float phi = std::atan2(dot(cross(lu, su), f), dot(lu, su));
        float rest = std::copysign(std::max(0.0f, std::fabs(phi) - kHorizonBalanceLimit), phi);
        up = rotate(axisAngle(f, rest), lu);
        // axisAngle's turn direction against the atan2 above: keep whichever
        // lands nearer the smoothed up
        Vec3 other = rotate(axisAngle(f, -rest), lu);
        if (dot(other, su) > dot(up, su)) up = other;
    }
    float w = std::clamp((across - 0.1f) / 0.2f, 0.0f, 1.0f);
    up = normalize(lerp(su, up, w), su);
    return lookRotation(f, up);
}

namespace {
// Two one-pole low-passes in a row (critically damped), over a segment, one way.
void smoothPass(const std::vector<double> &t, std::vector<Vec3> &v, size_t a, size_t b, float tau, bool backwards) {
    if (b - a < 2) return;
    auto step = [&](size_t i, size_t prev, Vec3 &s1, Vec3 &s2) {
        float dt = (float)std::fabs(t[i] - t[prev]);
        float k = 1.0f - std::exp(-dt / tau);
        s1 = s1 + (v[i] - s1) * k;
        s2 = s2 + (s1 - s2) * k;
        v[i] = s2;
    };
    if (!backwards) {
        Vec3 s1 = v[a], s2 = v[a];
        for (size_t i = a + 1; i < b; i++) step(i, i - 1, s1, s2);
    } else {
        Vec3 s1 = v[b - 1], s2 = v[b - 1];
        for (size_t i = b - 1; i-- > a;) step(i, i + 1, s1, s2);
    }
}

void smoothOrientations(const std::vector<double> &t, const std::vector<Quat> &in, size_t a, size_t b, float tau,
                        std::vector<Vec3> &f, std::vector<Vec3> &u) {
    for (size_t i = a; i < b; i++) {
        f[i] = rotate(in[i], {0, 0, 1});
        u[i] = rotate(in[i], {0, 1, 0});
    }
    // zero phase: forward, then backward
    smoothPass(t, f, a, b, tau, false);
    smoothPass(t, f, a, b, tau, true);
    smoothPass(t, u, a, b, tau, false);
    smoothPass(t, u, a, b, tau, true);
}
}  // namespace

void stabilizeTrack(const std::vector<double> &t, const std::vector<Quat> &q, const std::vector<uint32_t> &segment,
                    Vec3 up, StabMode mode, const StabLens &lens, std::vector<Quat> &out) {
    const size_t n = q.size();
    out = q;
    if (mode == StabMode::Off || n == 0) return;
    up = normalize(up, {0, 1, 0});
    std::vector<Vec3> f(n), u(n);
    for (size_t a = 0; a < n;) {
        size_t b = a + 1;
        while (b < n && segment[b] == segment[a]) b++;
        // smoothed and levelled, then kept on the sensor
        smoothOrientations(t, q, a, b, kStabReplayTau, f, u);
        for (size_t i = a; i < b; i++) out[i] = limitToSensor(q[i], level(f[i], u[i], up, mode), lens);
        // The limit bends the path sharply where it starts to hold: a short
        // second smoothing makes that a catch-up, as on a real camera, and
        // the limit holds it on the sensor again (levelled already: only smoothed).
        smoothOrientations(t, out, a, b, kStabReplayTau * 0.25f, f, u);
        for (size_t i = a; i < b; i++) out[i] = limitToSensor(q[i], level(f[i], u[i], up, StabMode::Smooth), lens);
        a = b;
    }
}

Quat LiveStabilizer::update(double t, Quat q, uint32_t segment, Vec3 up, StabMode mode, const StabLens &lens) {
    if (mode == StabMode::Off) {
        m_valid = false;
        return q;
    }
    Vec3 f = rotate(q, {0, 0, 1}), u = rotate(q, {0, 1, 0});
    if (!m_valid || segment != m_segment || t < m_t) {
        m_f[0] = m_f[1] = f;
        m_u[0] = m_u[1] = u;
        m_valid = true;
    } else {
        float k = 1.0f - std::exp(-(float)(t - m_t) / kStabLiveTau);
        m_f[0] = m_f[0] + (f - m_f[0]) * k;
        m_f[1] = m_f[1] + (m_f[0] - m_f[1]) * k;
        m_u[0] = m_u[0] + (u - m_u[0]) * k;
        m_u[1] = m_u[1] + (m_u[0] - m_u[1]) * k;
    }
    m_t = t;
    m_segment = segment;
    Quat want = level(m_f[1], m_u[1], normalize(up, {0, 1, 0}), mode);
    Quat s = limitToSensor(q, want, lens);
    // what the limit held back is lost: the filter goes on from there, as a
    // camera that caught up
    if (std::fabs(qdot(s, want)) < 0.999999f) {
        m_f[0] = m_f[1] = rotate(s, {0, 0, 1});
        m_u[0] = m_u[1] = rotate(s, {0, 1, 0});
    }
    return s;
}

}  // namespace fpv
