// libfpv - the video link: link budget (simulation thread) and the feed the
// goggles show (host thread), see docs/DECISIONS.md D34.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <algorithm>
#include <cstdint>

#include "fpv_math.h"
#include "libfpv.h"

namespace fpv {

struct DronePreset;

// 5.8 GHz band centre
constexpr float kVideoWavelength = 299792458.0f / 5.8e9f;  // m
// Thermal noise in a video FM receiver's IF bandwidth (~18 MHz) with its
// noise figure: the carrier-to-noise ratio is measured against this.
// ImmersionRC measured first snow at about -94 dBm (the FM threshold, CNR
// ~10 dB) and lost sync at about -106 dBm on a good receiver.
constexpr float kVideoNoiseFloorDbm = -104.0f;
// What a real installation loses against the ideal free-space budget:
// polarisation mismatch, connectors, detuned antennas. The frame and the
// battery in the way are directional, in txAntennaGainDb. Puts a 25 mW VTX's
// first sparkles near 1.4 km in the open with the antenna in clear view
// (flying away), well under 1 km with the frame in between (coming back).
constexpr float kVideoSystemLossDb = 7.0f;
constexpr float kVideoTxGainDbi = 2.1f;   // dipole / lollipop, at its best
constexpr float kVideoRxPatchDbi = 8.0f;  // goggles: a patch facing the drone...
constexpr float kVideoRxOmniDbi = 2.1f;   // ...and an omni, diversity
constexpr float kVideoRxHeight = 1.7f;    // the goggles above the pilot's feet, m
// Multipath distortion: an FM signal whose direct path is cancelled by its
// echoes clicks however strong it is. The distortion sits this far under the
// mean signal, so only deep fades (a low K: near the ground, metal, inside a
// car) reach it, at any range (D34).
constexpr float kVideoMultipathMarginDb = 17.0f;

// The obstruction probe's verdict (D34): the direct ray blocked (centre),
// how many of the four paths through the first Fresnel zone's edge are
// (offsets), and the obstacle's depth along the direct ray. Gives the loss
// over the free-space budget and the Rician K factor.
inline void videoObstruction(bool centre, int offsets, float depth, float &lossDb, float &kFactor) {
    float f = (centre ? 0.5f : 0.0f) + 0.125f * (float)offsets;
    // a wall costs ~12 dB at 5.8 GHz, a building's depth much more
    lossDb = f * std::min(12.0f + 0.6f * std::max(depth, 0.0f), 45.0f);
    kFactor = 0.3f + 9.7f * (1 - f) * (1 - f);  // blocked: only scattered paths remain
}

// What the preset says about the camera and the transmitter.
struct VideoSpec {
    bool digital = false;
    int system = FPV_VIDEO_NTSC;
    float aspect = 4.0f / 3.0f;
    float displayAspect = 4.0f / 3.0f;  // what the goggles or DVR show it at
    int osdRows = FPV_OSD_ROWS;         // the OSD rows the picture shows (13: NTSC's video system)
    int rasterW = 720, rasterH = 480;
    float fieldRate = 59.94f;        // fields (analog) or frames (digital) per second
    float lumaCycles = 250, chromaCycles = 53, subcarrierCycles = 188.5f, sharpening = 0.5f;
    float powerDbm = 14.0f;          // 25 mW
    float powerNoise = 0.15f;        // 0..1: motor/ESC noise on the VTX's power
    float minVoltage = 0;            // V, below it the VTX/camera browns out (0 = never)
    bool freezes = false;            // digital: freezes (most HD systems) or breaks up (HDZero)
    float sensitivityDbm = -95.0f;   // digital: where the picture starts to break up
};
VideoSpec videoSpec(const DronePreset &p);

// --- the link budget (pure, tested) ---------------------------------------
// Shared with the RC link (rc/rc_link.h), which passes its own wavelength.
float freeSpaceLossDb(float distM, float wavelengthM = kVideoWavelength);
// Ground reflection: beyond the two-ray breakpoint (4 h1 h2 / lambda) the
// loss grows at 40 dB/decade instead of 20 (rough ground, 0.7 of it).
float groundLossDb(float distM, float txHeightM, float rxHeightM, float wavelengthM = kVideoWavelength);
// The VTX antenna, on the back of the frame pointing up and back: a dipole's
// doughnut with its null along the antenna (drone-local direction to the
// pilot, X right, Y up, Z forward). Toward the front the carbon frame, the
// stack, the camera and the battery stand between it and the pilot: up to
// `frameShadowDb` less (all of it straight ahead, none behind or high up).
// So the link is best with the pilot behind the drone (flying out) and
// worst with the nose pointed at him (flying back).
float txAntennaGainDb(Vec3 dirToPilotLocal, float frameShadowDb = 0);
// The frame's shadow of a quad with arms (motor to centre) this long, m:
// ~4 dB on a whoop, ~8 dB on a 5", ~10 dB on a 7" (bigger plates, bigger pack).
inline float defaultVtxShadowDb(float armLengthM) { return std::clamp(2.0f + 50.0f * armLengthM, 2.0f, 10.0f); }
// The goggles' diversity: a patch facing the drone's bearing and an omni
// standing up; elevation of the drone seen from the pilot, radians. Right
// overhead both are weak.
float rxAntennaGainDb(float elevationRad);
// What a fully damaged VTX costs the link budget, dB (a tenth of the range).
constexpr float kVtxDamageLossDb = 20.0f;
// The mean power the goggles receive, dBm. `fromRx`: the drone seen from the
// goggles; `heightM`: the drone's over the ground; `lossDb`: obstacles, damage.
float videoRxPowerDbm(float powerMw, Vec3 fromRx, Quat droneRot, Vec3 up, float heightM, float frameShadowDb,
                      float lossDb);
// FM clicks (sparklies) per active line below the threshold, after Rice:
// rate = B / (2 sqrt 3) * erfc(sqrt(CNR)), B the IF bandwidth.
float fmClicksPerLine(float cnrDb);

// Slowly varying link state from the simulation thread.
struct LinkState {
    float rxDbm = -40;     // mean received power (no fast fading)
    float kFactor = 10;    // Rician K: direct path vs. scattered power, linear
    float dopplerHz = 0;   // the drone's speed / wavelength: how fast fades go by
};

// What the host-thread feed needs besides the link.
struct VideoInputs {
    LinkState link;
    bool lost = false;          // no transmitter (destroyed)
    bool noise = false, resolution = false;
    float cellVoltage = 4.0f;
    float throttle = 0;         // mean motor command 0..1
    float motorHz[4] = {0, 0, 0, 0};  // electrical frequency, Hz
    float impact = 0;           // a hit just now, 0..1 (cables and antenna jolted)
};

// Fades, sync and the per-line table, advanced on the host's clock.
class VideoFeed {
public:
    void reset(uint32_t seed = 1);
    // Advances by dt seconds of host time and fills `out`.
    void update(float dt, const VideoSpec &spec, const VideoInputs &in, fpv_video_feed &out);

    // for tests: the fade of each diversity branch at time t of the current field, dB
    float branchFadeDb(int branch, double t, float kFactor) const;
    // The goggles' warning for a digital link that holds the frame
    // (fpv_video_link_warning), as of the last frame; always OK on analog,
    // on a link that breaks up and with the noise effect off.
    uint32_t linkWarning() const { return m_warning; }

private:
    struct Branch {
        float alpha[8];   // arrival angle of each scattered path
        float phase[8];   // its phase at the start of the current field
        float doppler[8]; // f_d cos(alpha) this field, Hz
    };
    uint32_t rnd();
    float uniform() { return (rnd() >> 8) * (1.0f / 16777216.0f); }
    float gauss();
    void analogField(const VideoSpec &s, const VideoInputs &in, float fieldDt, fpv_video_feed &o);
    void digitalFrame(const VideoSpec &s, const VideoInputs &in, float frameDt, fpv_video_feed &o);
    void advanceFades(float dt);

    uint32_t m_rng = 1;
    double m_time = 0;           // host seconds
    uint64_t m_field = 0;        // fields (frames) received
    bool m_started = false, m_haveField = false;
    fpv_video_feed m_last{};     // the current field, repeated until the next
    Branch m_branch[2];
    int m_selected = 0;          // the diversity's chosen antenna
    float m_shadowDb = 0;        // slow log-normal shadowing
    float m_hShift = 0;          // horizontal PLL error carried from line to line
    bool m_colourKilled = false;
    bool m_vLocked = true;
    float m_roll = 0, m_rollSpeed = 0;
    float m_impact = 0;
    float m_hit = 0;             // a hit since the last field
    float m_throttle = 0;        // last field's, for current surges
    // a hit on the colour burst: the decoder's colour is off for a few fields
    float m_upset = 0;           // 0..1: held a few fields, then it locks again
    int m_upHold = 0, m_upWait = 0;
    float m_upHue = 0, m_upHueV = 0, m_upBoost = 0, m_upTint[2] = {0, 0}, m_upSweep = 0;
    float m_brownout = 0;        // seconds left of a VTX reset
    float m_pwmPhase = 0, m_humPhase[4] = {0, 0, 0, 0};
    int m_freezeFrames = 0;
    float m_margin = 0;          // digital: the margin over the fades, dB
    bool m_marginKnown = false;
    bool m_linkLost = false;     // digital: holding the frame until it syncs again
    float m_resync = 0;          // seconds the margin has been good enough to sync
    uint32_t m_warning = FPV_VIDEO_LINK_OK;
    float m_hue = 0;             // NTSC phase drift
};

// The OSD the goggles of a digital system show (D34). Betaflight's canvas
// travels over the video link with the picture and the goggles draw it, so
// it suffers with the link, unlike an analog OSD chip's, which is part of
// the signal. Systems that hold the frame drop updates as the bitrate falls
// (pieces of the OSD lag behind), hold it with the frozen picture and clear
// it once the link has been gone kHideAfterS; one that breaks up (HDZero)
// draws pieces mangled, with glyphs wrong or missing.
class GoggleOsd {
public:
    static constexpr int kChunk = 6;            // cells of a row sent together
    static constexpr float kHideAfterS = 1.0f;  // link lost this long: no OSD
    void reset();
    // Turns Betaflight's canvas (cols x rows, rows of FPV_OSD_MAX_COLS) into
    // what the goggles show, after the feed `feed` of this frame and the
    // link's warning (VideoFeed::linkWarning); dt: host seconds since the
    // last call. Leaves it as it is on analog and with the noise effect off
    // (returns false).
    bool apply(const VideoSpec &s, const fpv_video_feed &feed, uint32_t warning, float dt, uint8_t *canvas, int cols,
               int rows);

private:
    uint8_t garbage();
    float chance();
    uint8_t m_shown[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS] = {};
    bool m_have = false;
    int m_cols = 0, m_rows = 0;
    uint32_t m_field = 0;
    float m_lostFor = 0;
    uint32_t m_rng = 0x2545f491u;
};

}  // namespace fpv
