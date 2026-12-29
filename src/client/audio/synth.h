// libfpv - procedural drone sound, pulled from the host's audio thread.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <mutex>
#include <vector>

#include "config/motor_sound.h"

namespace fpv {

// How the drone reaches the ear when it is heard from the pilot (see
// docs/DECISIONS.md "Hearing the drone from the pilot"). Computed on the
// host thread from the geometry, a few times a second for the walls and
// echoes, every frame for the rest.
struct Hearing {
    float fromPilot = 0;      // 0 onboard .. 1 from the pilot (glides)
    float delay = 0;          // s, the sound's travel time drone -> ear (Doppler from its change)
    float gain = 1;           // spherical spreading, and the walls' broadband loss
    float airCutoff = 20000;  // Hz, air absorption over the distance
    float wallCutoff = 20000; // Hz, what gets through or around the walls
    float pan = 0;            // -1 left .. 1 right of the ear (the drone's direction, sideways component)
    float front = 1;          // 1 ahead of the ear .. -1 behind it (the direction's forward component)
    float groundDelay = 0;    // s, extra path of the reflection off the ground
    float groundGain = 0;
    float echoDelay = 0;      // s, extra path of a slap echo off walls near the ear
    float echoGain = 0;
    float reverb = 0;         // send into the reverberation
    float reverbTime = 0.5f;  // RT60, s
    float onboardReverb = 0;  // send when heard onboard (a room around the drone)
    float axis = 0;           // cosine of the ear's direction from the rotors' axis: 1 above the drone, 0 edge-on, -1 below
};

// Wind noise: the air flowing over the onboard camera's microphone, heard in
// its recordings and onboard, never from the pilot. Broadband, flat up to
// the mic's cutoff, buffeted at a few hertz (see docs/DECISIONS.md "Wind
// noise").
struct WindNoise {
    float level = 1.0f;       // relative to the reference mic (a 7" long-range quad's)
    float cutoff = 750.0f;    // Hz, above it the noise falls off at 12 dB per octave
    float buffet = 2.0f;      // dB, the standard deviation of the gusty level changes
};

struct AudioParams {
    float rpm[4] = {0, 0, 0, 0};
    float load[4] = {0, 0, 0, 0};      // 0..1, from current draw
    float damage[4] = {0, 0, 0, 0};    // prop damage 0..1
    float pan[4] = {0, 0, 0, 0};       // -1 left .. 1 right, onboard
    float maxRpm = 30000;
    float blades = 3;
    MotorSound sound;        // measured on the real quad, else the generic drone
    bool beeper = false;     // Betaflight's buzzer (arming, low battery, failsafe...)
    bool motorBeep = false;  // the pilot's beeper switch: beeps through the motors (DShot beacon)
    bool paused = false;
    // m/s, the air over the microphone: the airspeed (the drone's velocity
    // through the wind) combined with the props' downwash
    float airflow = 0;
    WindNoise windNoise;
    Hearing hearing;
};

class AudioSynth {
public:
    AudioSynth();
    void configure(uint32_t sampleRate, uint32_t channels);
    void setParams(const AudioParams &p);
    // No drone: the motors spin down, the beeps and the wind stop (their
    // tails and the room's ring fade out as usual), until the next setParams.
    void silence();
    // The motors (with the beeper switch's beeps), the buzzer and the wind noise.
    void setVolume(float motors, float beeps, float wind);
    // Interleaved float samples; always writes `frames` frames.
    uint32_t read(float *out, uint32_t frames);
    // A knock of the drone against something (the impact sound, D59):
    // `strength` 0..1, `pitch` 1 for a 5" quad (higher for smaller ones),
    // `motor` 0..3 for that propeller's strike (its blades chop at the
    // motor's rpm), -1 for the frame. Heard where the drone is, like the
    // motors, at the motors' volume.
    void knock(float strength, float pitch, int motor);

private:
    float delayTap(double delaySamples) const;
    float earTap(float delaySamples) const;

    std::mutex m_mutex;  // short critical sections only (parameter copy)
    // the impact sound: a few voices of a thump, two damped modes, clatter
    // and, for a prop, its chop
    struct Knock {
        bool on = false;
        float amp = 0, size = 1;  // strength, the quad's pitch factor
        int motor = -1;           // a prop strike's motor, -1 for the frame
        uint32_t age = 0;         // samples since it started
        uint32_t seed = 1;        // its noise
        float detune = 1, contact = 0.0025f;
        float rattle[2] = {0, 0};  // s: the loose parts' hits after it
        float phase[2] = {0, 0};
        float chopHz = 0, chop = 0;
        float thumpLp = 0, noiseLp = 0, noiseHp = 0;
    };
    static constexpr int kKnocks = 4;
    Knock m_knocks[kKnocks];
    Knock m_pending[kKnocks];  // knock() hands them over under m_mutex
    int m_pendingCount = 0;
    uint32_t m_knockSeed = 0x2545f491u;
    AudioParams m_target, m_cur;
    uint32_t m_rate = 48000, m_channels = 2;
    float m_volume = 0.1f, m_beepVolume = 0.1f, m_windVolume = 0.1f;
    float m_phase[4] = {0, 0, 0, 0};  // in turns, [0, 1)
    float m_whine[4] = {0, 0, 0, 0};
    float m_wobble[4] = {0, 0, 0, 0};
    float m_noiseLp[4] = {0, 0, 0, 0};
    double m_beepPhase = 0, m_motorBeepPhase = 0;
    float m_beepEnv = 0, m_motorBeepEnv = 0;  // short ramps, so beeps don't click
    uint32_t m_seed = 0x12345678u;
    // a measured sound (MotorSound): each motor's shaft, and the noise
    // bands' band-pass filters with their own generators
    float m_shaft[4] = {0, 0, 0, 0};  // in turns, [0, 1)
    struct Biquad {
        float b0 = 0, a1 = 0, a2 = 0;  // b2 = -b0, b1 = 0
        float x1 = 0, x2 = 0, y1 = 0, y2 = 0;
    };
    Biquad m_band[MotorSound::kMaxBands];
    uint32_t m_bandSeed[MotorSound::kMaxBands] = {};
    // wind noise: its own generator, a 25 Hz high-pass, the mic's two-pole
    // low-pass and the buffeting's slow random level
    uint32_t m_windSeed = 0x9e3779b9u;
    float m_windHp = 0, m_windLp1 = 0, m_windLp2 = 0;
    float m_buffet1 = 0, m_buffet2 = 0;
    float m_windAmp = 0;  // glides to the target per sample

    // from the pilot: the drone's mono signal travels through a delay line
    std::vector<float> m_line;  // power of two
    uint32_t m_write = 0;
    // The read points, in samples, each smoothed per sample by three one-pole
    // stages: the host updates the targets once a frame (a staircase), and
    // following each step within one audio block made the pitch wobble.
    struct Smoothed {
        double stage[2] = {0, 0};
        double value = 0;
    };
    double m_delay = -1;  // the direct sound (Smoothed's value); < 0 = not started
    double m_delayStage[2] = {0, 0};
    Smoothed m_ground, m_echo;  // the extra delays of the ground's reflection and the slap echo
    float m_groundLp = 0;  // the ground keeps the lows of its reflection
    float m_air = 0, m_wall1 = 0, m_wall2 = 0;  // one-pole low-pass states
    float m_mix = 0;      // glides to hearing.fromPilot
    // the two ears: the far one hears the direct sound a little later (the
    // interaural time difference, up to 0.66 ms) and duller (head shadow)
    static constexpr uint32_t kEarLineSize = 256;  // power of two, > 0.66 ms at 192 kHz
    float m_earLine[kEarLineSize] = {};
    uint32_t m_earWrite = 0;
    float m_shadowL = 0, m_shadowR = 0;  // one-pole low-pass states of each ear
    // reverberation: Schroeder/Freeverb, four damped combs and two all-passes
    static constexpr int kCombs = 4, kAllpasses = 2;
    // the all-passes twice, one chain per ear (Freeverb's stereo spread), fed
    // by two orthogonal sums of the combs: equally loud, decorrelated
    std::vector<float> m_comb[kCombs], m_allpass[2][kAllpasses];
    uint32_t m_combLen[kCombs] = {}, m_allpassLen[2][kAllpasses] = {};
    uint32_t m_combPos[kCombs] = {}, m_allpassPos[2][kAllpasses] = {};
    float m_combLp[kCombs] = {};
};

}  // namespace fpv
