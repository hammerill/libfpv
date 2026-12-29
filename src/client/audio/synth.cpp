// libfpv - procedural drone sound.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "audio/synth.h"

#include <algorithm>
#include <cmath>

namespace fpv {

namespace {
constexpr double kTwoPi = 6.283185307179586;
constexpr float kTwoPiF = 6.2831853f;
constexpr int kHarmonics = 6;
constexpr float kPolePairs = 7.0f;  // typical 12N14P FPV motor
constexpr float kBuzzerHz = 2700;   // Betaflight's piezo buzzer
constexpr float kBeaconHz = 1760;   // the ESCs' beacon tone through the motor windings
// The impact sound (D59): a 5" quad's arm bending with its motor at the tip
// (its lowest mode), the contact's length on hard ground, and the level at
// full strength (the motors at full throttle are about 0.5)
constexpr float kKnockHz = 140.0f;
constexpr float kContactS = 0.0025f;
constexpr float kKnockGain = 0.9f;
// 2 s of travel (690 m) at up to 192 kHz; farther away the drone is inaudible
constexpr uint32_t kLineSize = 1u << 19;
constexpr float kMaxDelay = 2.0f;
// Freeverb's comb and all-pass lengths at 44.1 kHz
constexpr uint32_t kCombLen[] = {1116, 1188, 1277, 1356};
constexpr uint32_t kAllpassLen[] = {556, 441};
constexpr uint32_t kStereoSpread = 23;  // the right ear's all-passes are this much longer
// The two ears (heard from the pilot): a head of 8.75 cm radius gives
// Woodworth's interaural time difference (r / c)(theta + sin theta), 0.66 ms
// for a drone straight to one side. The level difference is an equal-power
// pan narrowed a little (the far ear keeps -13 dB of the sound, as a real
// head's does in the lows) plus the far ear's head shadow, a high-shelf cut
// above about 2 kHz. Behind the head the pinnae dull the highs of both ears
// and the level drops by about 2 dB: the front/back cue.
constexpr float kHeadRadius = 0.0875f;
constexpr float kSpeedOfSound = 343.0f;
constexpr float kPanWidth = 0.8f;
constexpr float kShadowHz = 2000.0f;
constexpr float kShadowSide = 0.5f;    // the far ear's share of highs lost, drone to one side
constexpr float kShadowBehind = 0.4f;  // both ears', drone behind
constexpr float kBehindLoss = 0.2f;    // level lost, drone behind
// Wind noise (docs/DECISIONS.md "Wind noise"): measured on an analog DVR
// against the OSD's throttle and GPS speed, its amplitude grows with the
// speed of the air over the mic (6 dB per doubling: no faster than the
// motors' sound, which a steeper law would have outgrown on a fast dive).
// kWindGain puts it, at kWindRefFlow and level 1, where the reference mic
// (a 7" long-range quad's) had it against the motors at cruise (0.222),
// then 50 % louder.
constexpr float kWindRefFlow = 15.0f;  // m/s
constexpr float kWindMaxFlow = 60.0f;
constexpr float kWindGain = 0.333f;
constexpr float kWindHighPass = 25.0f;  // Hz, below it a mic hears nothing
constexpr float kBuffetHz = 5.0f;       // how fast the level wanders (the recordings: 5-11 Hz)

float onePole(float cutoff, uint32_t rate) {
    return 1.0f - std::exp(-(float)kTwoPi * std::min(cutoff, rate * 0.45f) / rate);
}

// A phase in turns, kept in [0, 1).
inline void advancePhase(float &phase, float step) {
    phase += step;
    phase -= (float)(int)phase;  // >= 0: truncation is floor
}
}  // namespace

// Every buffer is allocated once, for the highest rate: configure() may run
// while the host's audio thread reads.
AudioSynth::AudioSynth() {
    m_line.assign(kLineSize, 0.0f);
    for (int i = 0; i < kCombs; i++) m_comb[i].assign(kCombLen[i] * 192000 / 44100 + 1, 0.0f);
    for (int c = 0; c < 2; c++)
        for (int i = 0; i < kAllpasses; i++)
            m_allpass[c][i].assign((kAllpassLen[i] + kStereoSpread) * 192000 / 44100 + 1, 0.0f);
    configure(m_rate, m_channels);
}

void AudioSynth::configure(uint32_t sampleRate, uint32_t channels) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_rate = std::clamp<uint32_t>(sampleRate, 8000, 192000);
    m_channels = std::clamp<uint32_t>(channels, 1, 8);
    for (int i = 0; i < kCombs; i++) {
        m_combLen[i] = std::max<uint32_t>(1, kCombLen[i] * m_rate / 44100);
        m_combPos[i] = 0;
    }
    for (int c = 0; c < 2; c++)
        for (int i = 0; i < kAllpasses; i++) {
            m_allpassLen[c][i] = std::max<uint32_t>(1, (kAllpassLen[i] + c * kStereoSpread) * m_rate / 44100);
            m_allpassPos[c][i] = 0;
        }
    m_delay = -1;
}

void AudioSynth::setParams(const AudioParams &p) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_target = p;
}

void AudioSynth::silence() {
    std::lock_guard<std::mutex> lock(m_mutex);
    for (int m = 0; m < 4; m++) m_target.rpm[m] = m_target.load[m] = m_target.damage[m] = 0;
    m_target.beeper = m_target.motorBeep = m_target.paused = false;
    m_target.airflow = 0;
}

void AudioSynth::knock(float strength, float pitch, int motor) {
    if (!(strength > 0)) return;
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_pendingCount >= kKnocks) return;
    Knock &k = m_pending[m_pendingCount++];
    k = Knock{};
    k.on = true;
    k.amp = std::clamp(strength, 0.0f, 1.0f);
    k.size = std::clamp(std::isfinite(pitch) ? pitch : 1.0f, 0.5f, 3.0f);
    k.motor = motor >= 0 && motor < 4 ? motor : -1;
    // every hit a little different: the modes' tuning, the rattles' times
    m_knockSeed = m_knockSeed * 1664525u + 1013904223u;
    k.seed = m_knockSeed | 1u;
    float r0 = (float)(k.seed >> 8) / 16777216.0f, r1 = (float)((k.seed * 2654435761u) >> 8) / 16777216.0f;
    k.detune = 0.92f + 0.16f * r0;
    // a harder hit is a shorter contact (Hertz: about v^-1/5), so brighter
    k.contact = kContactS / k.size * std::pow(std::max(k.amp, 0.05f), -0.2f) * 0.8f;
    k.rattle[0] = 0.012f + 0.03f * r1;
    k.rattle[1] = k.rattle[0] + 0.015f + 0.04f * r0;
}

void AudioSynth::setVolume(float motors, float beeps, float wind) {
    std::lock_guard<std::mutex> lock(m_mutex);
    m_volume = std::clamp(motors, 0.0f, 2.0f);
    m_beepVolume = std::clamp(beeps, 0.0f, 2.0f);
    m_windVolume = std::clamp(wind, 0.0f, 2.0f);
}

// Linear interpolation between the samples `delaySamples` ago.
float AudioSynth::delayTap(double delaySamples) const {
    double pos = (double)m_write - delaySamples;
    double fl = std::floor(pos);
    float frac = (float)(pos - fl);
    uint32_t i = (uint32_t)(int64_t)fl & (kLineSize - 1);
    return m_line[i] + (m_line[(i + 1) & (kLineSize - 1)] - m_line[i]) * frac;
}

// The direct sound at one ear, `delaySamples` (fractional) after it reached
// the near one.
float AudioSynth::earTap(float delaySamples) const {
    // relative to a wrapped index: the write counter itself outgrows a float's precision
    float pos = (float)(((m_earWrite - 1) & (kEarLineSize - 1)) + kEarLineSize) - delaySamples;
    float fl = std::floor(pos);
    float frac = pos - fl;
    uint32_t i = (uint32_t)fl & (kEarLineSize - 1);
    return m_earLine[i] + (m_earLine[(i + 1) & (kEarLineSize - 1)] - m_earLine[i]) * frac;
}

uint32_t AudioSynth::read(float *out, uint32_t frames) {
    AudioParams target;
    uint32_t rate, channels;
    float volume, beepVolume, windVolume;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        target = m_target;
        rate = m_rate;
        channels = m_channels;
        volume = m_volume;
        beepVolume = m_beepVolume;
        windVolume = m_windVolume;
        // new knocks take the free voices, else the quietest
        for (int i = 0; i < m_pendingCount; i++) {
            int slot = 0;
            for (int v = 0; v < kKnocks; v++) {
                if (!m_knocks[v].on) {
                    slot = v;
                    break;
                }
                if (m_knocks[v].amp < m_knocks[slot].amp) slot = v;
            }
            m_knocks[slot] = m_pending[i];
        }
        m_pendingCount = 0;
    }
    const double dt = 1.0 / rate;
    const float dtf = (float)dt;
    const float harmonicLimit = rate * 0.45f;  // harmonics above it would alias
    // parameters glide over ~15 ms so host frame updates do not click, and
    // the hearing over ~60 ms (it changes a few times a second)
    const float glide = 1.0f - std::exp(-(float)frames / (rate * 0.015f));
    const float slowGlide = 1.0f - std::exp(-(float)frames / (rate * 0.06f));
    AudioParams from = m_cur;
    AudioParams &cur = m_cur;
    for (int m = 0; m < 4; m++) {
        cur.rpm[m] += (target.rpm[m] - cur.rpm[m]) * glide;
        cur.load[m] += (target.load[m] - cur.load[m]) * glide;
        cur.damage[m] = target.damage[m];
        cur.pan[m] = target.pan[m];
    }
    cur.maxRpm = target.maxRpm;
    cur.blades = target.blades;
    cur.sound = target.sound;
    cur.beeper = target.beeper;
    cur.motorBeep = target.motorBeep;
    const Hearing &th = target.hearing;
    Hearing &h = cur.hearing;
    if (m_delay < 0) h = th;  // the first block starts where the drone is
    auto toward = [&](float &v, float t) { v += (t - v) * slowGlide; };
    toward(h.gain, th.gain);
    toward(h.airCutoff, th.airCutoff);
    toward(h.wallCutoff, th.wallCutoff);
    toward(h.pan, th.pan);
    toward(h.front, th.front);
    toward(h.axis, th.axis);
    toward(h.groundGain, th.groundGain);
    toward(h.echoGain, th.echoGain);
    toward(h.reverb, th.reverb);
    toward(h.reverbTime, th.reverbTime);
    toward(h.onboardReverb, th.onboardReverb);
    h.fromPilot = th.fromPilot;
    const Hearing &hf = from.hearing;
    float pausedGain = target.paused ? 0.0f : 1.0f;

    // the travel time, in samples. The host sets it once a frame; the read
    // point follows it smoothly (three one-pole stages of 40 ms, per sample),
    // so its slope is the Doppler shift without the frame rate's staircase in
    // it (25 fps leaves a ripple of 0.05 %), at most half a sample per sample
    // (a drone at half the speed of sound). A jump of 17 m or more between
    // two updates is a teleport (or a new ear), taken at once.
    double maxDelay = std::min<double>(kMaxDelay * rate, kLineSize - 4.0);
    double delayTarget = std::clamp((double)th.delay * rate, 1.0, maxDelay);
    double groundTarget = std::max(0.0, (double)th.groundDelay * rate);
    double echoTarget = std::max(0.0, (double)th.echoDelay * rate);
    if (m_delay < 0 || std::fabs(delayTarget - m_delay) > 0.05 * rate) {
        m_delay = m_delayStage[0] = m_delayStage[1] = delayTarget;
        m_ground = Smoothed{{groundTarget, groundTarget}, groundTarget};
        m_echo = Smoothed{{echoTarget, echoTarget}, echoTarget};
    }
    const double follow = 1.0 - std::exp(-1.0 / (rate * 0.04));
    auto smooth = [&](double &value, double stage[2], double target) {
        stage[0] += (target - stage[0]) * follow;
        stage[1] += (stage[0] - stage[1]) * follow;
        value += std::clamp((stage[1] - value) * follow, -0.5, 0.5);
    };
    const float aGround = onePole(1500.0f, rate);

    const float aAir = onePole(h.airCutoff, rate), aWall = onePole(h.wallCutoff, rate);
    const float aShadow = onePole(kShadowHz, rate);
    // one channel: no sides (the ears' delay would only comb-filter the sum)
    const bool stereo = channels >= 2;
    const float itdScale = kHeadRadius / kSpeedOfSound * rate;  // Woodworth: samples per (theta + sin theta)
    const float beepRamp = 1.0f - std::exp(-(float)dt / 0.002f);
    const float mixRamp = 1.0f - std::exp(-(float)dt / 0.15f);
    float combFb[kCombs];
    for (int i = 0; i < kCombs; i++)
        combFb[i] = std::pow(10.0f, -3.0f * m_combLen[i] / (rate * std::max(0.1f, h.reverbTime)));
    constexpr float kCombDamp = 0.3f, kAllpassFb = 0.5f;
    // wind noise: the level the flow asks for (it glides there per sample),
    // the mic's filters, and the buffeting as a random walk in log level
    // (Ornstein-Uhlenbeck: its standard deviation is the preset's dB; the
    // -s^2 keeps the mean power where the flow put it)
    const WindNoise &wn = target.windNoise;
    const float flow = std::clamp(std::isfinite(target.airflow) ? target.airflow : 0.0f, 0.0f, kWindMaxFlow);
    const float windTarget = kWindGain * std::max(0.0f, wn.level) * flow / kWindRefFlow * windVolume;
    const float windRamp = 1.0f - std::exp(-(float)dt / 0.03f);
    const float aWindHp = onePole(kWindHighPass, rate);
    const float aWindLp = onePole(std::clamp(wn.cutoff, 100.0f, 16000.0f), rate);
    const float buffetS = std::clamp(wn.buffet, 0.0f, 20.0f) / 8.6858896f;  // dB -> natural log of amplitude
    const float buffetTheta = kTwoPiF * kBuffetHz * dtf;
    const float buffetKick = std::sqrt(2.0f * buffetTheta) * 1.7320508f;  // uniform noise has variance 1/3
    const float aBuffet = onePole(4.0f * kBuffetHz, rate);

    // A sound measured on the real quad: each tone's amplitude per motor and
    // the noise's level, at the block's start and end, from the rpm and the
    // ear's angle from the rotors' axis. Onboard there is no such angle (the
    // ear is between the motors): the mean over every direction, cos^2 = 1/3.
    const MotorSound &voice = cur.sound;
    const bool measured = voice.measured();
    int orders = 0;
    float toneFrom[4][MotorSound::kMaxOrder + 1], toneTo[4][MotorSound::kMaxOrder + 1];
    float hissFrom = 0, hissTo = 0;
    if (measured) {
        auto cos2 = [&](float axis) {
            float a = std::clamp(axis, -1.0f, 1.0f);
            return m_mix * a * a + (1 - m_mix) / 3.0f;
        };
        // Measured up to about twice the levels' rpm: from there on every part
        // grows with its square, or the steepest tones would drown the rest.
        auto grow = [](float power, float lx) {
            constexpr float kLog2 = 0.69314718f;
            return power * std::min(lx, kLog2) + 2 * std::max(0.0f, lx - kLog2);
        };
        auto levels = [&](const AudioParams &p, float c2, float tones[4][MotorSound::kMaxOrder + 1], float &hiss) {
            float power = 0;
            for (int m = 0; m < 4; m++) {
                for (int k = 0; k <= MotorSound::kMaxOrder; k++) tones[m][k] = 0;
                float x = std::fabs(p.rpm[m]) / voice.rpm;
                if (x < 0.01f) continue;
                float lx = std::log(x);
                for (int i = 0; i < voice.tones; i++) {
                    const MotorSound::Tone &o = voice.tone[i];
                    // the level is the rms of four motors: a peak of sqrt(2) / 2 of it each
                    tones[m][o.order] += 0.70710678f * voice.gain *
                                         std::exp(0.11512925f * o.level + grow(o.rpmPower, lx)) *
                                         std::sqrt(1 - o.axial + o.axial * c2);
                }
                // a damaged prop hisses more
                float n = std::exp(grow(voice.noiseRpmPower, lx)) * (1 + 1.5f * cur.damage[m]);
                power += 0.25f * n * n;
            }
            hiss = voice.gain * std::sqrt(power * (1 - voice.noiseAxial + voice.noiseAxial * c2));
        };
        levels(from, cos2(hf.axis), toneFrom, hissFrom);
        levels(cur, cos2(h.axis), toneTo, hissTo);
        for (int i = 0; i < voice.tones; i++) orders = std::max(orders, (int)voice.tone[i].order);
        for (int b = 0; b < voice.bands; b++) {
            Biquad &q = m_band[b];
            q.b0 = 0;
            if (!m_bandSeed[b]) m_bandSeed[b] = 0x2f6e2b1u * (uint32_t)(b + 1) + 1u;
            if (voice.band[b].hz >= harmonicLimit) continue;
            float w = kTwoPiF * voice.band[b].hz / rate, al = std::sin(w) / (2 * voice.band[b].q);
            // uniform noise in [-1, 1) has 2/3 / rate of power per Hz
            float g = std::exp(0.11512925f * voice.band[b].level) * std::sqrt(1.5f * rate);
            q.b0 = g * al / (1 + al);
            q.a1 = -2 * std::cos(w) / (1 + al);
            q.a2 = (1 - al) / (1 + al);
        }
    }

    for (uint32_t f = 0; f < frames; f++) {
        float t = frames > 1 ? (float)f / (frames - 1) : 1.0f;
        float left = 0, right = 0;
        if (measured) {
            for (int m = 0; m < 4; m++) {
                float rev = std::fabs(from.rpm[m] + (cur.rpm[m] - from.rpm[m]) * t) / 60.0f;
                if (rev < 1.0f) continue;
                advancePhase(m_shaft[m], rev * dtf);
                // every order of the shaft by the recurrence above
                float x = kTwoPiF * m_shaft[m];
                float sK = std::sin(x), c2 = 2.0f * std::cos(x), sPrev = 0, s = 0;
                for (int k = 1; k <= orders; k++) {
                    if (rev * k >= harmonicLimit) break;
                    s += sK * (toneFrom[m][k] + (toneTo[m][k] - toneFrom[m][k]) * t);
                    float next = c2 * sK - sPrev;
                    sPrev = sK;
                    sK = next;
                }
                float dmg = cur.damage[m];
                if (dmg > 0) s *= 1.0f + dmg * 0.6f * std::sin(x);
                float pan = std::clamp(cur.pan[m], -1.0f, 1.0f);
                left += s * (1.0f - 0.3f * pan);
                right += s * (1.0f + 0.3f * pan);
            }
            float hiss = 0;
            for (int b = 0; b < voice.bands; b++) {
                Biquad &q = m_band[b];
                m_bandSeed[b] = m_bandSeed[b] * 1664525u + 1013904223u;
                float white = (float)(int32_t)m_bandSeed[b] / 2147483648.0f;
                float y = q.b0 * (white - q.x2) - q.a1 * q.y1 - q.a2 * q.y2;
                q.x2 = q.x1, q.x1 = white;
                q.y2 = q.y1, q.y1 = y;
                hiss += y;
            }
            hiss *= hissFrom + (hissTo - hissFrom) * t;
            left += hiss;
            right += hiss;
        }
        for (int m = 0; m < 4 && !measured; m++) {
            float rpm = from.rpm[m] + (cur.rpm[m] - from.rpm[m]) * t;
            float load = from.load[m] + (cur.load[m] - from.load[m]) * t;
            float spin = std::clamp(std::fabs(rpm) / std::max(1000.0f, cur.maxRpm), 0.0f, 1.2f);
            if (spin < 0.002f) continue;
            // Single precision throughout, and one sine and cosine per motor
            // and sample: the harmonics come from them by the recurrence
            // sin(kx) = 2 cos(x) sin((k-1)x) - sin((k-2)x). Phases in
            // [0, 1) keep float's 24 bits for the fraction.
            float rev = std::fabs(rpm) / 60.0f;
            float bpf = rev * cur.blades;  // blade-pass frequency
            advancePhase(m_phase[m], bpf * dtf);
            advancePhase(m_whine[m], rev * kPolePairs * dtf);
            advancePhase(m_wobble[m], rev * dtf);

            // blade-pass buzz: band-limited saw, harmonics above Nyquist dropped
            float x = kTwoPiF * m_phase[m];
            float s1 = std::sin(x), c2 = 2.0f * std::cos(x);
            float buzz = 0, sPrev = 0, sK = s1;
            for (int k = 1; k <= kHarmonics; k++) {
                if (bpf * k >= harmonicLimit) break;
                buzz += sK / (float)k;
                float next = c2 * sK - sPrev;
                sPrev = sK;
                sK = next;
            }
            float whine = (rev * kPolePairs < harmonicLimit) ? std::sin(kTwoPiF * m_whine[m]) : 0.0f;
            // air noise, low-passed with a cutoff that follows the rpm
            m_seed = m_seed * 1664525u + 1013904223u;
            float white = (float)(int32_t)m_seed / 2147483648.0f;
            float a = std::min(0.9f, kTwoPiF * bpf * 2.0f * dtf);
            m_noiseLp[m] += (white - m_noiseLp[m]) * a;

            float dmg = cur.damage[m];
            float wobble = dmg > 0 ? 1.0f + dmg * 0.6f * std::sin(kTwoPiF * m_wobble[m]) : 1.0f;
            float amp = spin * spin * (0.35f + 0.65f * load);
            float s = (buzz * 0.55f + whine * 0.08f * (0.3f + load) + m_noiseLp[m] * (0.6f + dmg * 1.5f)) * amp * wobble;
            // onboard the ear is the drone's own camera, between the motors:
            // a slight width, so one motor's damage is heard on its side,
            // but the drone stays centred (wider, the arms' rpm differences
            // pulled the whole sound a few dB to one side)
            float pan = std::clamp(cur.pan[m], -1.0f, 1.0f);
            left += s * (0.5f - 0.15f * pan);
            right += s * (0.5f + 0.15f * pan);
        }
        // the impact sound (D59): a thump of the quad's mass against the
        // surface, the frame's two lowest modes rung by it (heavily damped:
        // carbon and its screwed joints), the clatter of plates and parts,
        // a couple of rattles after it, and for a prop strike the blades
        // chopping the surface while the motor stalls
        for (Knock &k : m_knocks) {
            if (!k.on) continue;
            float age = k.age * dtf;
            if (age > 0.24f) {
                k.on = false;
                continue;
            }
            float sz = k.size, tc = k.contact;
            bool prop = k.motor >= 0;
            if (k.age == 0 && prop) {
                k.chopHz = cur.blades * cur.rpm[k.motor] / 60.0f;
            }
            auto noise = [&]() {
                k.seed = k.seed * 1664525u + 1013904223u;
                return (float)(int32_t)k.seed / 2147483648.0f;
            };
            float s = 0;
            // the thump: the contact force, a raised-cosine pulse, less its
            // slow part (what an ear hears of a pressure step)
            float pulse = age < tc ? 0.5f - 0.5f * std::cos(kTwoPiF * age / tc) : 0.0f;
            k.thumpLp += (pulse - k.thumpLp) * std::min(1.0f, kTwoPiF * 40.0f * dtf);
            s += (prop ? 0.5f : 1.1f) * (pulse - k.thumpLp);
            // the frame's modes, filtered by the contact's length (a long
            // contact can't ring what is quicker than it)
            static constexpr float kRatio[2] = {1.0f, 2.6f}, kGain[2] = {0.75f, 0.35f}, kDecay[2] = {0.035f, 0.016f};
            float attack = 1.0f - std::exp(-age / (0.3f * tc));
            for (int i = 0; i < 2; i++) {
                float hz = kKnockHz * sz * kRatio[i] * k.detune;
                if (hz >= harmonicLimit) continue;
                advancePhase(k.phase[i], hz * dtf);
                float ft = hz * tc;
                float decay = kDecay[i] / std::sqrt(sz);
                s += (prop ? 0.4f : 1.0f) * kGain[i] / (1.0f + ft * ft) * attack * std::exp(-age / decay) *
                     std::sin(kTwoPiF * k.phase[i]);
            }
            // the clatter: band-passed noise (the plates', the battery's and
            // the camera's own hits), more of it the harder the hit, and two
            // rattles of loose parts after it
            float crunch = (0.4f + 1.0f * k.amp) * std::exp(-age / 0.012f);
            for (float at : k.rattle) {
                if (age >= at) crunch += 0.6f * k.amp * std::exp(-(age - at) / 0.006f);
            }
            // the blades chopping the surface: a click per blade, the motor
            // stalling within tens of ms
            if (prop && k.chopHz > 20.0f) {
                float hz = k.chopHz * std::exp(-age / 0.04f);
                if (hz > 15.0f) {
                    advancePhase(k.chop, hz * dtf);
                    crunch += 0.7f * std::exp(-age / 0.08f) * std::exp(-k.chop * 10.0f);
                }
            } else if (prop) {
                crunch += 0.3f * std::exp(-age / 0.004f);  // a prop standing still: a tick
            }
            float n = noise();
            float lpA = std::min(1.0f, kTwoPiF * 3500.0f * sz * dtf);
            float hpA = std::min(1.0f, kTwoPiF * (prop ? 900.0f : 500.0f) * sz * dtf);
            k.noiseLp += (n - k.noiseLp) * lpA;
            k.noiseHp += (k.noiseLp - k.noiseHp) * hpA;
            s += crunch * (k.noiseLp - k.noiseHp);
            s *= kKnockGain * k.amp;
            left += s * 0.5f;
            right += s * 0.5f;
            k.age++;
        }
        // the beeper switch: the ESCs beep through the windings, so it is
        // part of the motor sound (and its volume)
        m_motorBeepEnv += ((cur.motorBeep ? 1.0f : 0.0f) - m_motorBeepEnv) * beepRamp;
        float beacon = 0;
        if (m_motorBeepEnv > 1e-4f) {
            m_motorBeepPhase += kBeaconHz * dt;
            m_motorBeepPhase -= std::floor(m_motorBeepPhase);
            float ph = (float)(kTwoPi * m_motorBeepPhase);
            beacon = (std::sin(ph) + 0.3f * std::sin(3 * ph)) * 0.14f * m_motorBeepEnv;
        }
        // every other beep: the piezo buzzer
        bool buzzer = cur.beeper && !cur.motorBeep;
        m_beepEnv += ((buzzer ? 1.0f : 0.0f) - m_beepEnv) * beepRamp;
        float buzz = 0;
        if (m_beepEnv > 1e-4f) {
            m_beepPhase += kBuzzerHz * dt;
            m_beepPhase -= std::floor(m_beepPhase);
            buzz = (m_beepPhase < 0.5 ? 0.12f : -0.12f) * m_beepEnv;
        }
        float onL = (left + beacon) * volume + buzz * beepVolume;
        float onR = (right + beacon) * volume + buzz * beepVolume;
        float mono = 0.5f * (onL + onR);
        // the mic's wind noise: onboard only (after `mono`, which is what
        // the pilot hears), the same in both channels (one mic)
        m_windAmp += (windTarget - m_windAmp) * windRamp;
        if (m_windAmp > 1e-6f) {
            m_windSeed = m_windSeed * 1664525u + 1013904223u;
            float white = (float)(int32_t)m_windSeed / 2147483648.0f;
            m_windHp += (white - m_windHp) * aWindHp;
            m_windLp1 += (white - m_windHp - m_windLp1) * aWindLp;
            m_windLp2 += (m_windLp1 - m_windLp2) * aWindLp;
            m_windSeed = m_windSeed * 1664525u + 1013904223u;
            float kick = (float)(int32_t)m_windSeed / 2147483648.0f;
            m_buffet1 += -m_buffet1 * buffetTheta + kick * buffetKick;
            m_buffet2 += (m_buffet1 - m_buffet2) * aBuffet;
            float w = m_windLp2 * m_windAmp * std::exp(buffetS * m_buffet2 - buffetS * buffetS);
            onL += w;
            onR += w;
        }

        // --- from the pilot ---------------------------------------------------
        m_line[m_write & (kLineSize - 1)] = mono;
        m_write++;
        smooth(m_delay, m_delayStage, delayTarget);
        m_delay = std::clamp(m_delay, 1.0, maxDelay);
        smooth(m_ground.value, m_ground.stage, groundTarget);
        smooth(m_echo.value, m_echo.stage, echoTarget);
        float x = delayTap(m_delay);
        // the ground's reflection, low-passed: grass, dirt and asphalt are
        // rough at the highs' wavelengths, so only the lows add up coherently
        // (an unfiltered copy comb-filtered the whole sound into a flanger)
        float gg = hf.groundGain + (h.groundGain - hf.groundGain) * t;
        m_groundLp += (delayTap(std::min(maxDelay, m_delay + m_ground.value)) - m_groundLp) * aGround;
        if (gg > 1e-4f) x += gg * m_groundLp;
        float eg = hf.echoGain + (h.echoGain - hf.echoGain) * t;
        if (eg > 1e-4f) x += eg * delayTap(std::min(maxDelay, m_delay + m_echo.value));
        m_air += (x - m_air) * aAir;
        m_wall1 += (m_air - m_wall1) * aWall;
        m_wall2 += (m_wall1 - m_wall2) * aWall;
        float gain = hf.gain + (h.gain - hf.gain) * t;
        float direct = m_wall2 * gain;
        // the two ears. pan and front glide per block and are interpolated
        // per sample, so the ears' delays and filters move without zipper
        // noise; the delay passes from one ear to the other through zero
        float pan = stereo ? std::clamp(hf.pan + (h.pan - hf.pan) * t, -1.0f, 1.0f) : 0.0f;
        float behind = std::clamp(-(hf.front + (h.front - hf.front) * t), 0.0f, 1.0f);
        direct *= 1.0f - kBehindLoss * behind;
        m_earLine[m_earWrite & (kEarLineSize - 1)] = direct;
        m_earWrite++;
        float itd = itdScale * (std::asin(std::fabs(pan)) + std::fabs(pan));
        float earL = earTap(pan > 0 ? itd : 0.0f);
        float earR = earTap(pan < 0 ? itd : 0.0f);
        m_shadowL += (earL - m_shadowL) * aShadow;
        m_shadowR += (earR - m_shadowR) * aShadow;
        float shadeL = kShadowSide * std::max(0.0f, pan) + kShadowBehind * behind;
        float shadeR = kShadowSide * std::max(0.0f, -pan) + kShadowBehind * behind;
        earL -= std::min(0.8f, shadeL) * (earL - m_shadowL);
        earR -= std::min(0.8f, shadeR) * (earR - m_shadowR);
        float ang = (pan * kPanWidth + 1) * 0.25f * (float)kTwoPi * 0.5f;  // 0 .. pi/2, equal power
        float pilotL = earL * std::cos(ang) * 1.41421356f;
        float pilotR = earR * std::sin(ang) * 1.41421356f;

        // the room, fed by what the ear would hear (or by the drone onboard)
        m_mix += (h.fromPilot - m_mix) * mixRamp;
        float send = m_mix * (hf.reverb + (h.reverb - hf.reverb) * t) +
                     (1 - m_mix) * (hf.onboardReverb + (h.onboardReverb - hf.onboardReverb) * t);
        float wetL = 0, wetR = 0;
        if (send > 1e-4f || std::fabs(m_combLp[0]) > 1e-6f) {
            float in = (m_mix * m_wall2 + (1 - m_mix) * mono) * send * 0.25f;
            // two orthogonal sums of the combs (alternating signs: wider,
            // less coloured), each through its own all-passes. One chain
            // tapped after one and two stages made the room 3-4 dB louder
            // on the right.
            float sum[2] = {0, 0};
            for (int i = 0; i < kCombs; i++) {
                float &cell = m_comb[i][m_combPos[i]];
                float y = cell;
                m_combLp[i] = y * (1 - kCombDamp) + m_combLp[i] * kCombDamp;
                cell = in + m_combLp[i] * combFb[i];
                if (++m_combPos[i] >= m_combLen[i]) m_combPos[i] = 0;
                sum[0] += (i & 1) ? -y : y;
                sum[1] += (i & 2) ? -y : y;
            }
            float wet[2];
            for (int c = 0; c < 2; c++) {
                float y = sum[c];
                for (int i = 0; i < kAllpasses; i++) {
                    float &cell = m_allpass[c][i][m_allpassPos[c][i]];
                    float b = cell;
                    cell = y + b * kAllpassFb;
                    y = b - y;
                    if (++m_allpassPos[c][i] >= m_allpassLen[c][i]) m_allpassPos[c][i] = 0;
                }
                wet[c] = y;
            }
            wetL = wet[0];
            wetR = wet[1];
        }

        left = (onL * (1 - m_mix) + pilotL * m_mix + wetL) * pausedGain;
        right = (onR * (1 - m_mix) + pilotR * m_mix + wetR) * pausedGain;
        left = std::tanh(left);
        right = std::tanh(right);
        float *o = out + (size_t)f * channels;
        if (channels == 1) {
            o[0] = 0.5f * (left + right);
        } else {
            o[0] = left;
            o[1] = right;
            for (uint32_t c = 2; c < channels; c++) o[c] = 0;
        }
    }
    return frames;
}

}  // namespace fpv
