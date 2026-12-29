// libfpv - physical drone presets (frame, motor, propeller, battery, VTX,
// camera). File format: SimITL's preset JSON, see docs/PRESETS.md.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>
#include <vector>

#include "fpv_math.h"
#include "config/bf_config.h"
#include "config/motor_sound.h"
#include "config/physics.h"

namespace fpv {

struct CameraSettings {
    float uptiltDeg = 25.0f;
    float fovYDeg = 100.0f;     // vertical
    float aspect = 4.0f / 3.0f;
    // The aspect goggles or a DVR show the picture at, 0 = `aspect`: a
    // 720 x 480 DVR shows an NTSC camera's 4:3 picture stretched to 3:2.
    float displayAspect = 0.0f;
    float k1 = 0.0f, k2 = 0.0f; // Brown-Conrady radial distortion, r = 1 at the corners
                                // (used when the player turns the fisheye slider off)
    float zoom = 1.0f;
    // The camera model's own lens, measured on real footage ("lens" in
    // presets/camera). The scene is rendered at lensFovYDeg and drawn with
    // lensK1/K2, zoom = 1 + k1 + k2, at `aspect`. 0 = not measured.
    float lensFovYDeg = 0.0f, lensK1 = 0.0f, lensK2 = 0.0f;
    Vec3 offset{0.0f, 0.02f, 0.03f};  // from the centre of mass, metres
    // the camera model (presets/camera, "model" in the quad's camera object)
    std::string model;
    float tvl = 1000.0f;         // analog horizontal resolution, TV lines
    int system = 0;              // FPV_VIDEO_NTSC or FPV_VIDEO_PAL (analog)
    float sharpening = 0.5f;     // the camera's edge enhancement 0..1
    // The OSD rows the goggles show: 13 sets Betaflight's video system to
    // NTSC (an NTSC camera only, as the Air65 II's DVR shows it), 16 keeps
    // the full grid, fitted into the picture.
    int osdRows = 16;
};

struct VtxSettings {
    std::string name;
    bool digital = false;
    float noiseFloor = 0.014f;   // SimITL's fields, unused by libfpv's link model
    float noiseFactor = 1.4f;
    float rangeM = 1100.0f;      // when powerMw is missing, the power is derived from it
    float powerMw = 25.0f;
    float powerNoise = 0.15f;    // 0..1: motor and ESC noise reaching the video (analog)
    float minVoltage = 0.0f;     // per cell: below it the VTX browns out (1S whoops), 0 = never
    // digital: the transmitted mode, and how the link fails
    int height = 720;
    float fps = 60.0f;
    bool freezes = false;        // most digital systems hold the frame; HDZero breaks up
    float sensitivityDbm = -95.0f;
    // An HD system whose goggles draw the OSD themselves: Betaflight's
    // canvas, columns x rows ("osdCanvas": [53, 20] in the VTX JSON). 0 =
    // the flight controller's analog OSD chip, 30 x 16 (13 rows on NTSC).
    int osdCols = 0, osdRows = 0;
};

// The FPV camera's near plane, metres (fpv_frame.camera.near_plane).
constexpr float kFpvCameraNear = 0.01f;
// How deep inside the collision shape the FPV camera's lens always stays:
// the near plane plus a few millimetres for the contact solver. Closer to a
// surface than the near plane, the game's renderer would clip it and show
// what is behind it (the camera "through the ground").
constexpr float kCameraClearance = kFpvCameraNear + 0.003f;

struct CollisionSettings {
    float bodyRadius = 0.035f;   // sphere at the centre of mass
    float motorRadius = 0.018f;  // sphere per motor bell
    float propRadius = 0.065f;   // propeller disc radius
    float propDurability = 11.0f;// relative-speed budget before a prop breaks
    // The canopy: a sphere around the FPV camera (and the stack under it),
    // what an upside-down quad rests on with the motor tops. "canopy" in the
    // quad JSON's "collision"; without it, a sphere of kCameraClearance
    // centred on the lens. ensureCameraClearance() grows the radius until
    // the lens is kCameraClearance inside it, whatever the preset says.
    Vec3 canopyOffset{0.0f, 0.02f, 0.03f};  // from the centre of mass, metres
    float canopyRadius = 0.0f;
};

// The onboard camera's microphone in the wind ("windNoise" in the quad JSON),
// see docs/DECISIONS.md "Wind noise". The defaults are the reference mic: the
// one on a 7" long-range quad, every preset's unless it sets its own.
struct WindNoiseSettings {
    float level = 1.0f;      // relative to the reference mic, 0..4
    float cutoffHz = 750;    // the mic's top: above it the noise falls off
    float buffetDb = 2.0f;   // how much the level jumps around, dB (standard deviation)
};

struct DronePreset {
    std::string name;       // display name
    std::string fileName;   // without extension
    std::string description;
    PhysicsParams physics;  // the flight model's physical parameters
    // runtime noise inputs from the preset
    float gyroBaseNoiseAmp = 0, gyrobaseNoiseFreq = 0;
    float frameHarmonic1Amp = 0, frameHarmonic1Freq = 0;
    float frameHarmonic2Amp = 0, frameHarmonic2Freq = 0;
    Vec3 motorImbalance{0, 0, 0};
    float maxGroundEffectDist = 0.25f;
    float soundMaxRpm = 30000.0f;
    float propBladeCount = 3;
    WindNoiseSettings windNoise;
    MotorSound motorSound;  // the propeller's "sound", if it was measured
    CameraSettings camera;
    VtxSettings vtx;
    // dB the frame and battery cost the VTX's signal toward the front
    // (txAntennaGainDb); "vtxAntennaShadowDb" in the quad JSON, else from
    // the frame's size
    float vtxShadowDb = 8.0f;
    CollisionSettings collision;
    // Betaflight CLI tune applied when the player first uses this preset.
    std::string betaflightDiff;
    // the warhead this quad carries ("payload" in the quad JSON):
    // kg, and metres below the frame centre; < 0 = automatic
    float payloadMass = -1, payloadDrop = -1;
};

// An analog NTSC camera whose preset asks for 13 OSD rows (`osdRows`):
// Betaflight's video system is NTSC and its OSD shows 13 rows instead of 16.
bool presetNtsc(const DronePreset &p);
// An analog camera shown wider than 4:3 (`displayAspect`, as 3:2 on a
// 720 x 480 DVR): libfpv's default OSD layout is the one made for 3:2.
bool presetOsdWide(const DronePreset &p);
// A VTX preset with an HD OSD canvas (`osdCanvas`): Betaflight's video
// system is HD, its OSD the canvas's size, in the goggles' font.
bool presetOsdHd(const DronePreset &p);
// All three: what Betaflight's video system and libfpv's default OSD layout
// follow.
OsdTarget presetOsdTarget(const DronePreset &p);

// Makes the canopy keep the FPV camera's lens kCameraClearance inside the
// collision shape: an automatic canopy is centred on the lens, a too small
// one grows. Returns false if it had to grow (the preset was wrong).
bool ensureCameraClearance(DronePreset &p);

// Loads every quad preset in <dir>/quad, resolving component references in
// the sibling folders. Errors are reported per file in `errors`.
std::vector<DronePreset> loadPresetDirectory(const std::string &dir, std::vector<std::string> &errors);
DronePreset loadPresetFile(const std::string &quadJsonPath);  // throws std::runtime_error
// The quad preset's JSON and its components' (motor, propeller, battery,
// VTX) as one object {"quad": ..., "motor": ...}: a flight recording's
// self-contained record of what flew (D52). "" if the file can't be read.
std::string presetSourceJson(const std::string &quadJsonPath);

// The Freestyler 5" (the default preset), used when no preset files are found.
DronePreset builtinDefaultPreset();

}  // namespace fpv
