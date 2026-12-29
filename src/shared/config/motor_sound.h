// libfpv - what a quad's motors and propellers sound like, when it was
// measured on a real one ("sound" in the propeller JSON, see
// assets/presets/README.md and docs/DECISIONS.md D66). Without it the synth
// plays its generic drone.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>

namespace fpv {

// Levels are in dB against `gain`, at `rpm`; every part grows with its own
// power of the rpm, and with its square from twice `rpm` on. `axial` is the
// share of the power that is only sent along the rotors' axis (a dipole,
// cos^2 of the angle from it); the rest goes every way.
struct MotorSound {
    static constexpr int kMaxTones = 12;
    static constexpr int kMaxOrder = 24;
    static constexpr int kMaxBands = 6;

    struct Tone {
        int32_t order = 0;     // turns of the shaft: 1 an unbalanced prop, the blade count for the blades' beat
        float level = -120;    // dB, the tone's rms, all four motors together
        float rpmPower = 2;    // amplitude ~ rpm^this
        float axial = 0;       // 0..1
    };
    struct Band {
        float hz = 0, q = 1;   // a band-pass; the bands are independent noises, so their powers add
        float level = -120;    // dB per 1 Hz of bandwidth at its middle, all four motors together
    };

    float gain = 0;            // linear; 0 = not measured: the generic sound
    float rpm = 27000;         // where the levels hold
    int32_t tones = 0, bands = 0;
    Tone tone[kMaxTones];
    Band band[kMaxBands];
    float noiseRpmPower = 2;
    float noiseAxial = 0;

    bool measured() const { return gain > 0 && rpm > 0; }
};

}  // namespace fpv
