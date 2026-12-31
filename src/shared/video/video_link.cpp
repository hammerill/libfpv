// libfpv - the video link: link budget and the goggles' feed (D34).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "video/video_link.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "config/preset.h"

namespace fpv {

namespace {

float smoothstep(float e0, float e1, float x) {
    float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3 - 2 * t);
}

uint8_t byteOf(float v) { return (uint8_t)std::lround(std::clamp(v, 0.0f, 1.0f) * 255.0f); }

// Analog timing
struct AnalogTiming {
    int activeLines, totalLines;  // per field
    double lineS, activeS;        // a line, its visible part
    float fieldRate;
    double subcarrierHz;
};
AnalogTiming timing(int system) {
    if (system == FPV_VIDEO_PAL) return {288, 313, 64e-6, 52e-6, 50.0f, 4.43361875e6};
    return {240, 263, 63.556e-6, 52.66e-6, 59.94f, 3.579545e6};
}

// The video baseband an FPV transmitter passes (the audio subcarriers sit at
// 6.0-6.5 MHz) and the colour bandwidth a goggle's decoder keeps.
constexpr double kLumaBandwidthHz = 5.0e6;
constexpr double kChromaBandwidthHz = 1.0e6;
// A goggle's video decoder samples the active line 720 times (BT.601).
constexpr int kAnalogSamples = 720;
// Click cells per line in the shader (fpv_video_gl3.h): a click is about
// two decoder samples wide.
constexpr float kClickCells = 360.0f;
// IF bandwidth for Rice's click rate
constexpr double kIfBandwidthHz = 18e6;

// A digital system that holds the frame (D34): its link margin over the
// receiver's sensitivity, averaged over the fast fades (s), is lost below
// kDigitalLoseDb and found again once it has stayed above kDigitalRegainDb
// for kDigitalResyncS (the goggles sync to the transmitter again). The
// goggles' warning goes yellow under kDigitalWarnOnDb (the bitrate visibly
// down, the picture soft) and back off over kDigitalWarnOffDb.
constexpr float kDigitalMarginTau = 0.15f;
constexpr float kDigitalLoseDb = -3.0f;
constexpr float kDigitalRegainDb = 1.0f;
constexpr float kDigitalResyncS = 0.6f;
constexpr float kDigitalWarnOnDb = 5.0f;
constexpr float kDigitalWarnOffDb = 7.0f;

}  // namespace

VideoSpec videoSpec(const DronePreset &p) {
    VideoSpec s;
    const VtxSettings &v = p.vtx;
    const CameraSettings &c = p.camera;
    s.digital = v.digital;
    s.aspect = c.aspect > 0.5f ? c.aspect : 4.0f / 3.0f;
    s.displayAspect = c.displayAspect > 0.5f ? c.displayAspect : s.aspect;
    // NTSC's 13 rows only where the camera preset asks (as presetNtsc())
    s.osdRows = !v.digital && c.system == FPV_VIDEO_NTSC && c.osdRows < FPV_OSD_ROWS ? 13 : FPV_OSD_ROWS;
    s.powerDbm = 10.0f * std::log10(std::max(v.powerMw, 0.01f));
    s.powerNoise = std::clamp(v.powerNoise, 0.0f, 1.0f);
    s.minVoltage = v.minVoltage;
    s.sharpening = std::clamp(c.sharpening, 0.0f, 1.0f);
    if (s.digital) {
        s.system = FPV_VIDEO_DIGITAL;
        s.rasterH = std::clamp(v.height, 240, 2160);
        s.rasterW = std::max(2, (int)std::lround(s.rasterH * s.aspect / 2.0f) * 2);
        s.fieldRate = std::clamp(v.fps, 10.0f, 240.0f);
        s.freezes = v.freezes;
        s.sensitivityDbm = v.sensitivityDbm;
        s.lumaCycles = s.rasterW * 0.5f;
        s.chromaCycles = s.rasterW * 0.25f;  // 4:2:0
        s.subcarrierCycles = 0;
    } else {
        s.system = c.system == FPV_VIDEO_PAL ? FPV_VIDEO_PAL : FPV_VIDEO_NTSC;
        AnalogTiming t = timing(s.system);
        s.rasterW = kAnalogSamples;
        s.rasterH = t.activeLines * 2;
        s.fieldRate = t.fieldRate;
        // TVL counts lines across a width equal to the picture's height
        float camera = std::max(100.0f, c.tvl) * s.aspect * 0.5f;
        float link = (float)(kLumaBandwidthHz * t.activeS);
        float decoder = kAnalogSamples * 0.5f;
        s.lumaCycles = 1.0f / std::sqrt(1 / (camera * camera) + 1 / (link * link) + 1 / (decoder * decoder));
        s.chromaCycles = (float)(kChromaBandwidthHz * t.activeS);
        s.subcarrierCycles = (float)(t.subcarrierHz * t.activeS);
    }
    return s;
}

// --- link budget -------------------------------------------------------------

float freeSpaceLossDb(float distM, float wavelengthM) {
    float d = std::max(distM, 0.05f);
    return 20.0f * std::log10(4 * kPi * d / wavelengthM);
}

float groundLossDb(float distM, float txHeightM, float rxHeightM, float wavelengthM) {
    float bp = 4.0f * std::max(txHeightM, 0.05f) * std::max(rxHeightM, 0.05f) / wavelengthM;
    if (distM <= bp) return 0.0f;
    return 0.7f * 20.0f * std::log10(distM / bp);
}

float txAntennaGainDb(Vec3 d, float frameShadowDb) {
    d = normalize(d, {0, 0, -1});
    // up and 30 degrees back
    Vec3 axis{0, 0.866f, -0.5f};
    float c = dot(d, axis);
    float s2 = std::max(1 - c * c, 0.0f);
    // The antenna sits at the back: forward it looks through the frame and
    // the battery (carbon and a LiPo block 5.8 GHz), sideways partly past
    // the rear arms; behind it, and well above the top plate, it is clear.
    float ahead = smoothstep(-0.3f, 0.6f, d.z);
    float over = smoothstep(0.2f, 0.6f, d.y);
    float shadow = std::max(frameShadowDb, 0.0f) * ahead * (1 - over);
    return kVideoTxGainDbi + 10.0f * std::log10(std::max(s2, 0.03f)) - shadow;
}

float rxAntennaGainDb(float elevation) {
    float e = std::fabs(elevation);
    // patch: ~65 degree beam, tilted to the horizon
    float patch = kVideoRxPatchDbi - 12.0f * (e / 1.13f) * (e / 1.13f);
    float c = std::cos(e);
    float omni = kVideoRxOmniDbi + 10.0f * std::log10(std::max(c * c, 0.05f));
    return std::max(patch, omni);
}

float videoRxPowerDbm(float powerMw, Vec3 d, Quat rot, Vec3 up, float height, float frameShadowDb, float lossDb) {
    float dist = length(d);
    float elevation = dist > 0.01f ? std::asin(std::clamp(dot(d, up) / dist, -1.0f, 1.0f)) : 0.0f;
    return 10.0f * std::log10(std::max(powerMw, 0.01f)) + txAntennaGainDb(rotate(conj(rot), -d), frameShadowDb) +
           rxAntennaGainDb(elevation) - freeSpaceLossDb(dist) -
           groundLossDb(dist, std::max(height, 0.1f), kVideoRxHeight) - lossDb - kVideoSystemLossDb;
}

float fmClicksPerLine(float cnrDb) {
    double rho = std::pow(10.0, cnrDb / 10.0);
    double rate = kIfBandwidthHz / (2.0 * std::sqrt(3.0)) * std::erfc(std::sqrt(std::max(rho, 0.0)));
    return (float)(rate * timing(FPV_VIDEO_NTSC).activeS);
}

// --- the feed ----------------------------------------------------------------

uint32_t VideoFeed::rnd() {
    // xorshift32
    uint32_t x = m_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return m_rng = x ? x : 0x9e3779b9u;
}

float VideoFeed::gauss() {
    float u1 = std::max(uniform(), 1e-7f), u2 = uniform();
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(2 * kPi * u2);
}

void VideoFeed::reset(uint32_t seed) {
    *this = VideoFeed();
    m_rng = seed ? seed * 2654435761u : 1;
    for (Branch &b : m_branch) {
        for (int n = 0; n < 8; n++) {
            b.alpha[n] = 2 * kPi * (n + uniform()) / 8.0f;
            b.phase[n] = 2 * kPi * uniform();
            b.doppler[n] = 0;
        }
    }
}

// Jakes' sum of sinusoids: eight scattered paths arriving from all around,
// each shifted by the Doppler of its angle; the direct path on top with
// K times their power. Normalised to a mean power of 1.
float VideoFeed::branchFadeDb(int branch, double t, float k) const {
    const Branch &b = m_branch[branch & 1];
    float re = 0, im = 0;
    for (int n = 0; n < 8; n++) {
        float a = b.phase[n] + (float)(t * 2 * kPi) * b.doppler[n];
        re += std::cos(a);
        im += std::sin(a);
    }
    float s = std::sqrt(1.0f / (8.0f * (k + 1)));
    float los = std::sqrt(k / (k + 1));
    re = los + re * s;
    im = im * s;
    return 10.0f * std::log10(std::max(re * re + im * im, 1e-5f));
}

void VideoFeed::advanceFades(float dt) {
    for (Branch &b : m_branch) {
        for (int n = 0; n < 8; n++) b.phase[n] = std::fmod(b.phase[n] + 2 * kPi * b.doppler[n] * dt, 2 * kPi);
    }
}

void VideoFeed::update(float dt, const VideoSpec &s, const VideoInputs &in, fpv_video_feed &o) {
    std::memset(&o, 0, sizeof o);
    if (!m_started) {
        reset(0x51f15eedu);
        m_started = true;
    }
    dt = std::clamp(dt, 0.0f, 0.25f);
    m_time += dt;
    m_impact = std::max(m_impact * std::exp(-dt / 0.15f), std::clamp(in.impact, 0.0f, 1.0f));
    m_hit = std::max(m_hit, std::clamp(in.impact, 0.0f, 1.0f));  // for the next field

    o.flags = (in.noise ? FPV_VIDEO_FEED_NOISE : 0u) | (in.resolution ? FPV_VIDEO_FEED_RESOLUTION : 0u);
    if (o.flags && !s.digital) o.flags |= FPV_VIDEO_FEED_OSD_IN_SIGNAL;
    o.system = (uint32_t)s.system;
    o.picture_aspect = s.aspect;
    o.display_aspect = s.displayAspect;
    o.osd_rows = (uint32_t)s.osdRows;
    o.raster_width = (uint32_t)s.rasterW;
    o.raster_height = (uint32_t)s.rasterH;
    o.luma_cycles = s.lumaCycles;
    o.chroma_cycles = s.chromaCycles;
    o.subcarrier_cycles = s.subcarrierCycles;
    o.sharpening = s.sharpening;
    o.osd_style = FPV_OSD_STYLE_ANALOG;  // the canvas sets the look (fpv_osd_style)
    o.rssi_dbm = in.lost ? -120.0f : in.link.rxDbm;
    o.cnr_db = o.rssi_dbm - kVideoNoiseFloorDbm;

    uint64_t field = (uint64_t)std::floor(m_time * s.fieldRate);
    float fieldDt = 1.0f / s.fieldRate;
    // Doppler of each path for this field
    float fd = std::max(in.link.dopplerHz, 1.0f);  // props and the pilot's head move too
    bool fresh = field != m_field || !m_haveField;
    if (fresh) {
        uint64_t elapsed = m_haveField ? std::min<uint64_t>(field - m_field, 1000) : 1;
        advanceFades(fieldDt * (float)elapsed);  // at the old speed, to this field's start
        for (Branch &b : m_branch)
            for (int n = 0; n < 8; n++) b.doppler[n] = fd * std::cos(b.alpha[n]);
        // slow shadowing: log-normal, 2.5 dB, 0.4 s
        float a = std::exp(-fieldDt * (float)elapsed / 0.4f);
        m_shadowDb = m_shadowDb * a + std::sqrt(1 - a * a) * 2.5f * gauss();
        m_field = field;
        m_haveField = true;
        if (s.digital) {
            digitalFrame(s, in, fieldDt * (float)elapsed, o);
        } else {
            m_warning = FPV_VIDEO_LINK_OK;
            analogField(s, in, fieldDt, o);
        }
        m_last = o;
    } else {
        // same field: same lines, same noise
        uint32_t flags = o.flags;
        o = m_last;
        o.flags = flags;
    }
    o.field = (uint32_t)m_field;
}

// The line's carrier-to-noise ratio with the multipath distortion added in
// power: thermal noise below the FM threshold at range, and close in, the
// distortion of a deep fade (the direct path cancelled by echoes).
static float effectiveCnr(float thermalDb, float fadeDb) {
    float mp = kVideoMultipathMarginDb + fadeDb;
    return -10.0f * std::log10(std::pow(10.0f, -thermalDb / 10.0f) + std::pow(10.0f, -mp / 10.0f));
}

void VideoFeed::analogField(const VideoSpec &s, const VideoInputs &in, float fieldDt, fpv_video_feed &o) {
    const AnalogTiming t = timing(s.system);
    o.field_parity = (uint32_t)(m_field & 1);
    o.seed = (float)(m_field % 4096) * 0.618034f + uniform();
    o.line_count = (uint32_t)t.totalLines;
    const bool noise = in.noise;

    // the VTX resets when the battery sags below what it runs on
    float deficit = s.minVoltage > 0 ? std::clamp((s.minVoltage - in.cellVoltage) / 0.25f, 0.0f, 1.0f) : 0.0f;
    if (m_brownout > 0) {
        m_brownout -= fieldDt;
    } else if (deficit > 0 && uniform() < 0.04f * deficit) {
        m_brownout = 0.4f + 0.6f * uniform();
    }
    bool dark = in.lost || m_brownout > 0;
    float mean = dark ? -40.0f : in.link.rxDbm + m_shadowDb - kVideoNoiseFloorDbm;
    float k = std::max(in.link.kFactor, 0.0f);

    // the field's average, for the colour killer and vertical sync: long,
    // averaged pulses that ride out the multipath distortion's clicks
    float fieldCnr = mean + branchFadeDb(m_selected, 0.5 * fieldDt, k);
    // The goggles keep the colour until the burst is really gone: noise on a
    // weak picture is coloured, not grey.
    if (m_colourKilled ? fieldCnr > -2.0f : fieldCnr < -6.0f) m_colourKilled = !m_colourKilled;
    if (deficit > 0.3f && uniform() < 0.3f * deficit) m_colourKilled = true;  // sagging camera loses its burst
    // vertical sync: lost well below the threshold, the picture rolls until it locks again
    if (m_vLocked && (fieldCnr < -4.0f || dark) && uniform() < 0.3f) {
        m_vLocked = false;
        m_rollSpeed = (uniform() < 0.5f ? -1.0f : 1.0f) * (0.02f + 0.2f * uniform());
    } else if (!m_vLocked && fieldCnr > -1.0f && !dark && uniform() < 0.4f) {
        m_vLocked = true;
    }
    if (!noise) m_vLocked = true;
    if (m_vLocked) {
        m_roll = 0;
    } else {
        m_rollSpeed += 0.01f * gauss();
        m_roll = m_roll + m_rollSpeed;
        m_roll -= std::floor(m_roll);
    }
    o.roll = m_roll;
    // a hard hit jolts the camera cable: the frame jumps for a field
    if (noise && m_vLocked && m_impact > 0.4f && uniform() < m_impact * 0.5f) o.roll = (gauss() * 0.04f);
    if (o.roll < 0) o.roll += 1.0f;
    // NTSC: the decoder's hue drifts on a weak burst
    m_hue = m_hue * 0.95f + 0.05f * gauss() * 0.6f * smoothstep(10.0f, 0.0f, fieldCnr);

    // Motor and ESC noise on the VTX's power. A filtered supply shows none of
    // it; only a VTX with poor filtering (powerNoise well over 0.3) draws the
    // stripes and hum bars.
    float throttle = std::clamp(in.throttle, 0.0f, 1.0f);
    float load = std::pow(throttle, 1.2f);
    float dirty = smoothstep(0.35f, 1.0f, s.powerNoise);
    float esc = noise ? 0.03f * dirty * (0.3f + load) : 0.0f;
    const double pwmHz = 48000.0;
    o.interference[0] = esc;
    o.interference[1] = (float)(pwmHz * t.activeS);
    double step = pwmHz * t.lineS;
    o.interference[2] = (float)(step - std::floor(step));
    m_pwmPhase = std::fmod(m_pwmPhase + (float)(pwmHz * fieldDt) + 0.37f * uniform(), 1.0f);
    o.interference[3] = m_pwmPhase;
    float hum = noise ? 0.02f * dirty * load : 0.0f;

    // Current surges (a punch, the motors stalled in a crash flip, a hit)
    // spike the VTX's and the camera's supply: a band of lines loses sync
    // for a field, the picture jumps sideways, and the colour burst with it.
    float surge = std::max(0.0f, throttle - m_throttle) / std::max(fieldDt, 1e-3f);  // throttle per second
    m_throttle = throttle;
    float surgeChance = s.powerNoise * (0.25f * smoothstep(4.0f, 15.0f, surge) + 0.02f * smoothstep(0.6f, 1.0f, throttle));
    int bandStart = -1, bandEnd = -1;
    float bandShift = 0;
    bool hit = m_hit > 0.3f && uniform() < m_hit;
    m_hit = 0;
    if (noise && !dark && (hit || uniform() < surgeChance)) {
        int len = 6 + (int)(uniform() * uniform() * 120);
        bandStart = (int)(uniform() * (t.activeLines - len / 2)) - len / 2;
        bandEnd = bandStart + len;
        bandShift = (uniform() < 0.5f ? -1.0f : 1.0f) * (0.02f + 0.18f * uniform() * uniform());
    }

    // the lines
    int burstHits = 0;
    for (int l = 0; l < t.totalLines; l++) {
        uint8_t *row = o.lines + l * 8;
        if (!noise) {
            float shift = 0;
            uint16_t sh = (uint16_t)std::lround((shift + 0.25f) / 0.5f * 65535.0f);
            row[0] = 0, row[1] = 0, row[2] = 255, row[3] = 255;
            row[4] = (uint8_t)(sh >> 8), row[5] = (uint8_t)(sh & 255), row[6] = 128, row[7] = 128;
            continue;
        }
        double tl = l * t.lineS;
        // diversity: the stronger antenna, switched with a little hysteresis
        float f0 = branchFadeDb(0, tl, k), f1 = branchFadeDb(1, tl, k);
        float cur = m_selected ? f1 : f0, other = m_selected ? f0 : f1;
        bool switched = false;
        if (other > cur + 2.0f) {
            m_selected ^= 1;
            cur = other;
            switched = true;
        }
        float cTh = mean + cur;  // thermal noise only: the receiver's grain and its antenna switch
        float c = dark ? cTh : effectiveCnr(cTh, cur);
        bool band = l >= bandStart && l < bandEnd;
        if (band) c = std::min(c, 2.0f - 8.0f * uniform());
        float clicks = fmClicksPerLine(c) * (1 + 3 * m_impact);
        float density = std::min(clicks / kClickCells, 0.6f);
        // the link's noise, and under it the camera's and the receiver's own fine grain
        // (fitted to a DVR, D70: it climbs to about 0.32 while the picture holds, no further)
        float grain = std::min(0.010f + 1.5f * std::pow(10.0f, -(cTh + 13.0f) / 20.0f) + 0.32f * smoothstep(14.0f, 2.0f, c),
                               0.32f) + 0.06f * m_impact;
        // the picture holds under the clicks until sync goes; then snow
        float picture = smoothstep(-11.0f, -1.0f, c);
        float chroma = m_colourKilled ? 0.0f : smoothstep(-8.0f, 0.0f, c);
        float hue = m_hue + gauss() * 0.3f * smoothstep(12.0f, 0.0f, c);
        // horizontal sync: a click on the sync pulse or a weak line kicks
        // the line's start; the PLL pulls back over the next lines
        float kick = std::min(1.0f, clicks * 0.09f + 0.25f * smoothstep(3.0f, -6.0f, c) + 0.15f * m_impact);
        // the antenna switch kicks the line sideways, visibly only on a weak signal (it
        // doesn't flash it brighter or darker: no such line on a DVR, D70)
        float glitch = switched ? smoothstep(22.0f, 8.0f, cTh) : 0.0f;
        if (glitch > 0) kick = std::max(kick, 0.6f * glitch);
        if (uniform() < kick) m_hShift += gauss() * (0.006f + 0.05f * smoothstep(4.0f, -8.0f, c));
        if (band) m_hShift = bandShift + gauss() * 0.01f;
        m_hShift *= band ? 0.995f : 0.86f;
        // lines hit hard enough to throw the burst (on the back porch) off
        if (l < t.activeLines && c < 4.0f) burstHits++;
        float shift = m_hShift + gauss() * 0.0012f * smoothstep(14.0f, 2.0f, cTh);
        shift = std::clamp(shift, -0.24f, 0.24f);
        float lumaOffset = 0;
        for (int m = 0; m < 4; m++) {
            double ph = m_humPhase[m] + in.motorHz[m] * tl;
            lumaOffset += hum * 0.5f * (float)std::sin(2 * kPi * (ph - std::floor(ph)));
        }
        if (glitch > 0) uniform();  // unused: keeps the random sequence, so the fading, as it was
        // blanking lines keep the signal's picture value: black with a signal, snow without
        uint16_t sh = (uint16_t)std::lround((shift + 0.25f) / 0.5f * 65535.0f);
        row[0] = byteOf(grain / 0.5f);
        row[1] = byteOf(std::cbrt(density));
        row[2] = byteOf(chroma);
        row[3] = byteOf(picture);
        row[4] = (uint8_t)(sh >> 8);
        row[5] = (uint8_t)(sh & 255);
        row[6] = byteOf(lumaOffset + 0.5f);
        hue = std::remainder(hue, 2 * kPi);
        row[7] = byteOf(hue / (2 * kPi) + 0.5f);
    }
    for (int m = 0; m < 4; m++) {
        double ph = m_humPhase[m] + in.motorHz[m] * fieldDt;
        m_humPhase[m] = (float)(ph - std::floor(ph));
    }

    // The colour decoder locks to the burst on every line's back porch and
    // averages it over many lines. A band of hit lines, or a surge, throws
    // its subcarrier and its colour gain off: the next few fields come out
    // oversaturated, the hue turned and sweeping across the picture, the
    // highlights tinted, until it locks again (~0.1 s).
    if (m_upWait > 0) m_upWait--;
    if (m_upHold > 0) m_upHold--;
    else m_upset *= std::exp(-fieldDt / 0.025f);
    float upsetChance = 1.0f - std::exp(-(float)burstHits / 25.0f);
    if (bandStart >= 0) upsetChance = std::max(upsetChance, 0.7f);
    if (noise && !dark && !m_colourKilled && m_upWait == 0 && uniform() < upsetChance) {
        m_upset = 1.0f;
        m_upHold = 1 + (int)(uniform() * 4);
        m_upWait = 15 + (int)(uniform() * 30);  // fields before it can be thrown again
        m_upHue = (uniform() * 2 - 1) * kPi;
        m_upHueV = gauss() * 0.5f;
        m_upBoost = 0.3f + 1.2f * uniform();
        float a = 2 * kPi * uniform(), r = 0.05f + 0.13f * uniform();
        m_upTint[0] = r * std::cos(a);
        m_upTint[1] = r * std::sin(a);
        m_upSweep = gauss() * 0.25f;
    }
    if (!noise || m_colourKilled) m_upset = 0;
    // its hue off, drifting down the picture
    for (int l = 0; m_upset > 0.01f && l < t.totalLines; l++) {
        uint8_t *row = o.lines + l * 8;
        float hue = ((float)row[7] / 255.0f - 0.5f) * 2 * kPi;
        hue = std::remainder(hue + m_upset * (m_upHue + m_upHueV * (float)l / (float)t.activeLines), 2 * kPi);
        row[7] = byteOf(hue / (2 * kPi) + 0.5f);
    }
    o.chroma_boost = m_upBoost * m_upset;
    o.chroma_tint[0] = m_upTint[0] * m_upset;
    o.chroma_tint[1] = m_upTint[1] * m_upset;
    o.hue_sweep = m_upSweep * m_upset;
}

void VideoFeed::digitalFrame(const VideoSpec &s, const VideoInputs &in, float frameDt, fpv_video_feed &o) {
    o.field_parity = 0;
    o.seed = (float)(m_field % 4096) * 0.618034f + uniform();
    o.line_count = 0;
    m_warning = FPV_VIDEO_LINK_OK;
    if (!in.noise) {
        m_linkLost = m_marginKnown = false;
        return;
    }
    float k = std::max(in.link.kFactor, 0.0f);
    float fade = std::max(branchFadeDb(0, 0, k), branchFadeDb(1, 0, k));  // diversity
    float margin = in.lost ? -60.0f : in.link.rxDbm + m_shadowDb + fade - s.sensitivityDbm;
    float deficit = s.minVoltage > 0 ? std::clamp((s.minVoltage - in.cellVoltage) / 0.25f, 0.0f, 1.0f) : 0.0f;
    if (deficit > 0) margin -= 20.0f * deficit;
    float errors = 1.0f / (1.0f + std::exp(margin / 1.2f));
    if (m_impact > 0.3f) errors = std::max(errors, 0.05f * m_impact);
    if (s.freezes) {
        // An HD system that holds the frame: the bitrate drops first (mush),
        // then frames drop now and then. Its decoder never shows a lost
        // block: a frame with one is dropped, so no corrupted chunks. A hard
        // hit smears it for a moment. Once the link itself is lost the
        // goggles hold the last picture, and hold it, until they have synced
        // to the transmitter again: no frame trickles through meanwhile.
        float a = std::exp(-frameDt / kDigitalMarginTau);
        m_margin = m_marginKnown ? m_margin * a + margin * (1 - a) : margin;
        m_marginKnown = true;
        if (in.lost || m_margin < kDigitalLoseDb) {
            m_linkLost = true;
            m_resync = 0;
        } else if (m_linkLost) {
            m_resync = m_margin > kDigitalRegainDb ? m_resync + frameDt : 0.0f;
            if (m_resync >= kDigitalResyncS) m_linkLost = false;
        }
        o.softness = std::max(smoothstep(10.0f, 0.0f, margin), m_impact > 0.3f ? 0.6f * m_impact : 0.0f);
        o.block_errors = 0;
        if (m_linkLost) {
            m_freezeFrames = 0;
            o.frozen = 1;
            o.softness = 1;
        } else {
            if (m_freezeFrames > 0) {
                m_freezeFrames--;
            } else if (uniform() < 0.5f * smoothstep(2.0f, kDigitalLoseDb, margin)) {
                m_freezeFrames = 1 + (int)(uniform() * 4);
            }
            o.frozen = m_freezeFrames > 0 ? 1u : 0u;
        }
        // the goggles' warning: yellow once the bitrate is visibly down, red when lost
        if (m_linkLost) m_warning = FPV_VIDEO_LINK_LOST;
        else if (m_warning != FPV_VIDEO_LINK_OK ? m_margin < kDigitalWarnOffDb : m_margin < kDigitalWarnOnDb)
            m_warning = FPV_VIDEO_LINK_WEAK;
        else m_warning = FPV_VIDEO_LINK_OK;
    } else {
        // HDZero: no buffering, the picture breaks into blocks, then holds
        o.softness = 0;
        o.block_errors = errors;
        o.frozen = margin < -8.0f ? 1u : 0u;
    }
}

// --- the goggles' OSD --------------------------------------------------------------

void GoggleOsd::reset() { *this = GoggleOsd(); }

uint8_t GoggleOsd::garbage() {
    // xorshift32: any glyph but a blank
    uint32_t x = m_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    m_rng = x ? x : 0x9e3779b9u;
    uint8_t g = (uint8_t)(0x21 + (m_rng >> 8) % (0xFF - 0x21));
    return g;
}

float GoggleOsd::chance() {
    garbage();
    return (m_rng >> 8) * (1.0f / 16777216.0f);
}

bool GoggleOsd::apply(const VideoSpec &s, const fpv_video_feed &feed, uint32_t warning, float dt, uint8_t *canvas,
                      int cols, int rows) {
    cols = std::clamp(cols, 1, (int)FPV_OSD_MAX_COLS);
    rows = std::clamp(rows, 1, (int)FPV_OSD_MAX_ROWS);
    const size_t size = (size_t)FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS;
    // analog: the OSD chip writes it into the picture, the renderers draw
    // that; effects off: the canvas as it is
    if (!s.digital || !(feed.flags & FPV_VIDEO_FEED_NOISE)) {
        m_have = false;
        return false;
    }
    if (!m_have || cols != m_cols || rows != m_rows) {
        std::memcpy(m_shown, canvas, size);
        m_have = true;
        m_cols = cols, m_rows = rows;
        m_field = feed.field;
        m_lostFor = 0;
    }
    bool lost = s.freezes ? warning == FPV_VIDEO_LINK_LOST : feed.frozen != 0;
    m_lostFor = lost ? m_lostFor + std::max(dt, 0.0f) : 0.0f;
    // Betaflight's canvas reaches the goggles with the video, a frame at a
    // time: a frame that does not arrive brings no OSD either
    bool arrived = feed.field != m_field && !feed.frozen;
    m_field = feed.field;
    if (arrived) {
        // the canvas goes over the link in pieces (Betaflight's displayport
        // writes a string at a time): kChunk cells of a row, each lost or not
        float stale, mangle;
        if (s.freezes) {
            // a lost packet is a dropped update: that piece keeps its last
            // value (stale numbers) until a later frame brings it, never garbage
            stale = 0.85f * smoothstep(0.3f, 1.0f, feed.softness);
            mangle = 0;
        } else {
            // no retransmission: what arrives broken is drawn broken
            float e = std::clamp(feed.block_errors, 0.0f, 1.0f);
            stale = std::min(0.8f, 1.5f * e);
            mangle = std::min(0.6f, 0.8f * e);
        }
        for (int r = 0; r < rows; r++) {
            for (int c0 = 0; c0 < cols; c0 += kChunk) {
                if (stale > 0 && chance() < stale) continue;
                int c1 = std::min(cols, c0 + kChunk);
                const uint8_t *src = canvas + r * FPV_OSD_MAX_COLS;
                uint8_t *dst = m_shown + r * FPV_OSD_MAX_COLS;
                bool broken = mangle > 0 && chance() < mangle;
                for (int c = c0; c < c1; c++) {
                    uint8_t g = src[c];
                    // a broken piece: some of its glyphs wrong, a few
                    // dropped, some garbage where there was none
                    if (broken) {
                        float u = chance();
                        bool blank = g == 0 || g == ' ';
                        if (!blank && u < 0.45f) g = garbage();
                        else if (!blank && u < 0.6f) g = ' ';
                        else if (blank && u < 0.08f) g = garbage();
                    }
                    dst[c] = g;
                }
            }
        }
    }
    std::memcpy(canvas, m_shown, size);
    // the link gone a while: goggles that hold the frame drop its OSD
    if (s.freezes && m_lostFor > kHideAfterS) {
        for (int r = 0; r < rows; r++) std::memset(canvas + r * FPV_OSD_MAX_COLS, ' ', cols);
    }
    return true;
}

}  // namespace fpv
