// libfpv - action cameras for replays (and the live frame.action_camera):
// presets in <data_dir>/presets/action_camera, docs/DECISIONS.md D52.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>
#include <vector>

#include "fpv_math.h"

namespace fpv {

struct ActionCameraPreset {
    std::string name, fileName, description;
    // the air unit's own recording: the FPV camera's mount and lens, clean
    bool onboard = false;
    float aspect = 16.0f / 9.0f;
    // degrees across the picture as it is seen (lens and stabilization's
    // crop included), as action cameras quote it; the sensor behind is wider
    float fov = 118.0f;
    float k1 = 0, k2 = 0;  // its barrel lens (0 = linear), as fpv_camera's
    float crop = 0.85f;        // the smooth stabilization's crop, of the sensor's tangents
    float balanceCrop = 0.78f; // horizon balancing's
    float mass = 0;            // kg (the real camera's; the replay's is weightless)
    float fps = 60;
    // where it sits by default: metres from the centre of mass, internal
    // axes (X right, Y up, Z forward), and its uptilt
    Vec3 mountOffset{0.0f, 0.04f, 0.0f};
    float mountUptiltDeg = 20.0f;
};

// The presets in <presetDir>/action_camera (sorted by name), or the
// built-in one when there are none. Errors are reported per file.
std::vector<ActionCameraPreset> loadActionCameras(const std::string &presetDir, std::vector<std::string> &errors);
ActionCameraPreset builtinActionCamera();

// The player's mount positions (F8 > Replay): the preset's own, then these.
struct MountPosition {
    const char *name;
    Vec3 offset;  // internal axes, metres
};
constexpr int kMountPositionCount = 4;
const MountPosition &mountPosition(int index);  // 0 = the preset's (offset unused)

}  // namespace fpv
