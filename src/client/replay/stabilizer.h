// libfpv - the action camera's electronic stabilization (docs/DECISIONS.md,
// D52): what an action camera does with its gyro, on the drone's exact
// orientation. The camera's rotation is smoothed (and its roll levelled in
// the horizon modes); the picture is a crop of a wider one, turned by the
// difference, so the smoothed orientation may only stray from the real one
// as far as the crop allows: past that it is pulled back (the catch-up of a
// real camera after a snap), never a perfect gimbal. Rotation only.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <vector>

#include "fpv_math.h"

namespace fpv {

enum class StabMode { Off = 0, Smooth = 1, HorizonBalance = 2, HorizonLock = 3 };  // fpv_stabilization

// The picture's half angles as tangents: the whole sensor (stabilization
// off) and the part a mode keeps.
struct StabLens {
    float sensorX = 1, sensorY = 1;
    float outX = 1, outY = 1;
};

// The lens a mode keeps of a sensor with this vertical field of view and
// aspect: `crop` (the smooth mode's, 0..1 of the sensor's tangents) and
// `balanceCrop` (horizon balancing's); horizon lock keeps a picture whose
// diagonal fits the sensor's height, so it can turn all the way round.
StabLens stabLens(float fovYDeg, float aspect, StabMode mode, float crop, float balanceCrop);
// A hard-mounted camera's "jello": the motors' vibration, far faster than
// the frame rate, seen on video as a slow wobble at its alias against
// `fps`. Stronger with rpm, much stronger with a damaged prop. A rotation
// to apply after the stabilization (a camera's EIS can't see it either),
// a function of the time only: every replay shows the same.
Quat jelloRotation(double t, const float rpm[4], const float damage[4], float fps);

// The share of the sensor's tangents a mode keeps (1 = Off).
float stabCrop(float aspect, StabMode mode, float crop, float balanceCrop);
// A lens for the picture wanted (tan of half its vertical FOV): the sensor
// behind it as wide as the mode's crop needs, up to about 170 deg.
StabLens stabLensForOutput(float outTanY, float aspect, StabMode mode, float crop, float balanceCrop);
// The output's vertical field of view, degrees.
float stabFovY(const StabLens &l);

// The output picture, turned by `d` (the stabilized orientation in the real
// camera's frame), stays inside the sensor's.
bool fitsSensor(Quat d, const StabLens &l);
// `want`, or as close to it toward `real` as the sensor allows.
Quat limitToSensor(Quat real, Quat want, const StabLens &l);

// The smoothing's time constants, s: the replay's (zero phase, both ways)
// and the live view's (causal: a few frames late, like the camera's own).
constexpr float kStabReplayTau = 0.16f;
constexpr float kStabLiveTau = 0.1f;
// Horizon balancing levels the roll up to this, radians (45 degrees).
constexpr float kHorizonBalanceLimit = 0.7853982f;

// A whole recording (replays): camera orientations (local Z forward, Y up)
// at times `t`, segments (a jump starts a new one: no smoothing across),
// the world's up. `out` gets the stabilized orientations.
void stabilizeTrack(const std::vector<double> &t, const std::vector<Quat> &q, const std::vector<uint32_t> &segment,
                    Vec3 up, StabMode mode, const StabLens &lens, std::vector<Quat> &out);

// The live view: one orientation at a time.
class LiveStabilizer {
public:
    void reset() { m_valid = false; }
    Quat update(double t, Quat q, uint32_t segment, Vec3 up, StabMode mode, const StabLens &lens);

private:
    bool m_valid = false;
    double m_t = 0;
    uint32_t m_segment = 0;
    Vec3 m_f[2], m_u[2];  // the forward and up vectors through two one-pole stages
};

}  // namespace fpv
