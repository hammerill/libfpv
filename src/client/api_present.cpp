// libfpv - C API: OSD, audio, textures, overlay.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <algorithm>
#include <cstddef>
#include <atomic>
#include <cmath>
#include <cstring>
#include <string>

#include "audio/synth.h"
#include "lib.h"
#include "osd/osd.h"
#include "overlay/overlay.h"

using namespace fpv;

namespace fpv {

// The audio synth is read from the host's audio thread without the API
// mutex, so it lives behind an atomic pointer and is never destroyed.
static std::atomic<AudioSynth *> g_audio{nullptr};
static std::atomic<bool> g_audioPulled{false};

bool audioPulled() { return g_audioPulled.load(std::memory_order_relaxed); }

namespace {
constexpr float kSpeedOfSound = 343.0f;  // m/s, dry air at 20 C
// The onboard sound is the level heard this far from the drone, so the two
// match when the drone flies by the pilot.
constexpr float kReferenceDistance = 2.0f;
// Air absorption grows about with the frequency squared (ISO 9613-1, 20 C,
// 70 % humidity: 4.7, 9.7, 33 and 117 dB/km at 1, 2, 4 and 8 kHz), so the
// highs go first: a low-pass where the loss over the distance is 3 dB.
constexpr float kAirAbsorption = 2.0e-9f;  // dB per metre per Hz^2
// Closer than this to the ear the drone has no side (the game's listener at
// the drone's own camera hears it centred).
constexpr float kNoSideWithin = 1.0f;

// The drone's direction for the ear (unit, the ear's frame: x right, y up, z
// forward). In the LOS view the ear is the LOS camera, the pilot's eyes
// turned to the drone: it is ahead, in the middle as on the screen. Else the
// game's listener (its camera in the pilot view, its pilot character in the
// FPV and chase views), or the pilot standing facing north.
Vec3 earDirection(Vec3 u) {
    Lib &L = lib();
    if (L.view == FPV_VIEW_LOS) return {0, 0, 1};
    if (L.listenerSet) return rotate(conj(L.listenerRot), u);
    Vec3 fwd, right;
    pilotFacing(L.gravityUp(), fwd, right);
    Vec3 up = cross(fwd, right);
    return {dot(u, right), dot(u, up), dot(u, fwd)};
}
}  // namespace

// The way the pilot faces when the game sets no listener: north (the host's
// forward axis), level against gravity. A pilot doesn't turn their head to
// keep the drone in the middle: one to their west is heard on the left.
void pilotFacing(Vec3 up, Vec3 &fwd, Vec3 &right) {
    Vec3 north{0, 0, 1};
    fwd = north - up * dot(north, up);
    if (length2(fwd) < 1e-6f) fwd = Vec3{0, 1, 0} - up * dot(Vec3{0, 1, 0}, up);  // gravity along north
    fwd = normalize(fwd);
    right = normalize(cross(up, fwd));
}

AudioSynth &audioSynth() {
    AudioSynth *a = g_audio.load();
    if (!a) {
        AudioSynth *fresh = new AudioSynth();
        if (g_audio.compare_exchange_strong(a, fresh)) {
            a = fresh;
        } else {
            delete fresh;
        }
    }
    return *a;
}

OsdRenderer &osdRenderer() {
    Lib &L = lib();
    if (!L.osd) L.osd = new OsdRenderer();
    L.osd->setAimDot(L.kamikaze);
    return *L.osd;
}

bool hearsFromPilot() {
    Lib &L = lib();
    switch (L.settings.hearFrom) {
    case HearFrom::Drone: return false;
    case HearFrom::Pilot: return true;
    default: return L.view == FPV_VIEW_LOS || L.view == FPV_VIEW_PILOT;
    }
}

// How the drone sounds at the ear (internal frame, metres). See
// docs/DECISIONS.md "Hearing the drone from the pilot".
static Hearing hearing(Vec3 dronePos, Vec3 droneVel, Quat droneRot) {
    Lib &L = lib();
    const Lib::HearingProbe &pr = L.hearingProbe;
    Hearing h;
    h.fromPilot = hearsFromPilot() ? 1.0f : 0.0f;
    Vec3 ear = earPosition();
    Vec3 d = dronePos - ear;
    float r = length(d);
    float rr = std::max(r, 0.3f);
    // what the ear hears now left the drone when it was where it was then:
    // tau = r(t - tau) / c gives tau = r / (c + dr/dt), and its change the
    // moving source's Doppler shift, f c / (c - v)
    float closing = r > 1e-3f ? dot(droneVel, d / r) : 0.0f;
    h.delay = r / std::max(0.5f * kSpeedOfSound, kSpeedOfSound + closing);
    // spherical spreading: -6 dB per doubling of the distance
    float spread = std::min(1.0f, kReferenceDistance / rr);
    // Walls: a wall's mass law (TL = 20 log10(f m) - 47 dB) lets the lows
    // through and blocks the highs, and the sound that bends around an
    // edge instead (Maekawa: 10 log10(3 + 20 N) dB) also loses its highs
    // first. One wall or building (its two faces count as two) ~6 dB and a
    // cutoff near 5 kHz, each more a little less: a drone behind a house
    // is still clearly heard, duller.
    float walls = pr.valid ? pr.walls : 0.0f;
    float wallDb = 6.0f * std::log2(1.0f + walls);
    h.gain = spread * std::pow(10.0f, -wallDb / 20.0f);
    h.wallCutoff = 20000.0f / (1.0f + 3.0f * std::pow(walls, 1.5f));
    h.airCutoff = std::min(20000.0f, std::sqrt(3.0f / (kAirAbsorption * rr)));
    // where the drone is for the ear (the game's listener, or the pilot
    // facing north): left or right, ahead or behind
    if (r > 1e-3f) {
        Vec3 dir = earDirection(d / r);
        float side = std::min(1.0f, r / kNoSideWithin);
        h.pan = std::clamp(dir.x * side, -1.0f, 1.0f);
        h.front = std::clamp(dir.z * side + (1 - side), -1.0f, 1.0f);
        h.axis = -dot(d / r, rotate(droneRot, {0, 1, 0}));
    }
    // the ground's reflection (an image source under the ground below the
    // ear): a copy that arrives a little later, comb-filtering the direct
    // sound as the drone climbs or comes closer
    float hEar = kPilotEarHeight, hDrone = d.y + hEar;
    if (hDrone > 0 && r > 0.5f) {
        float horiz2 = std::max(0.0f, r * r - d.y * d.y);
        float reflected = std::sqrt(horiz2 + (hDrone + hEar) * (hDrone + hEar));
        h.groundDelay = (reflected - r) / kSpeedOfSound;
        h.groundGain = 0.5f * r / reflected;  // grass and dirt keep about half
    }
    if (pr.valid) {
        // a slap echo off the walls around the ear (urban canyon, a yard),
        // there and back
        if (pr.reflectors > 0 && pr.echoDistance > 0) {
            h.echoDelay = 2 * pr.echoDistance / kSpeedOfSound;
            h.echoGain = 0.35f * pr.reflectors * std::min(1.0f, 10.0f / pr.echoDistance) * (1 - 0.6f * pr.enclosure);
        }
        // reverberation: a room's diffuse sound hardly falls with the
        // distance, the direct sound does, so far drones sound wetter
        float wet = 0.6f * pr.enclosure + 0.15f * pr.reflectors;
        // the walls cost the diffuse sound less than the direct: it reaches
        // the ear from every side, round the obstacle and through openings
        float wallLoss = std::sqrt(h.gain / std::max(spread, 1e-6f));
        h.reverb = wet * wallLoss * std::min(1.0f, std::sqrt(kReferenceDistance / rr));
        h.reverbTime = std::clamp(pr.enclosure > 0.5f ? 0.3f + 0.04f * pr.roomSize : 0.6f, 0.3f, 2.5f);
        h.onboardReverb = 0.25f * wet;
    }
    return h;
}

// The drone heard from an ear that isn't the pilot's: the replay's free
// camera (its position and axes, internal frame). As from the pilot: the
// travel time (and Doppler from its change), spreading, the air, the
// direction; the room's reverberation stays the recorded one, its walls,
// echoes and ground aren't probed from there.
Hearing hearingAt(Vec3 ear, Vec3 earForward, Vec3 earRight, Vec3 dronePos, Vec3 droneVel, Quat droneRot,
                  const Hearing &recorded) {
    Hearing h;
    h.fromPilot = 1;
    Vec3 d = dronePos - ear;
    float r = length(d);
    float rr = std::max(r, 0.3f);
    float closing = r > 1e-3f ? dot(droneVel, d / r) : 0.0f;
    h.delay = r / std::max(0.5f * kSpeedOfSound, kSpeedOfSound + closing);
    h.gain = std::min(1.0f, kReferenceDistance / rr);
    h.airCutoff = std::min(20000.0f, std::sqrt(3.0f / (kAirAbsorption * rr)));
    if (r > 1e-3f) {
        Vec3 u = d / r;
        float side = std::min(1.0f, r / kNoSideWithin);
        h.pan = std::clamp(dot(u, earRight) * side, -1.0f, 1.0f);
        h.front = std::clamp(dot(u, earForward) * side + (1 - side), -1.0f, 1.0f);
        h.axis = -dot(u, rotate(droneRot, {0, 1, 0}));
    }
    h.reverb = recorded.reverb * std::min(1.0f, std::sqrt(kReferenceDistance / rr));
    h.reverbTime = recorded.reverbTime;
    h.onboardReverb = recorded.onboardReverb;
    return h;
}

void silenceAudio() { audioSynth().silence(); }

void knockForImpacts(const fpv_impact *impacts, uint32_t count, double simTime) {
    Lib &L = lib();
    if (!L.impactSound || !audioPulled() || count == 0) return;
    // the strongest: one knock a frame, whatever touched (the frame's spheres
    // and a prop can all report the same hit)
    float speed = 0;
    int motor = -1;
    for (uint32_t i = 0; i < count; i++) {
        float v = L.conv.lenToInternal(impacts[i].speed);
        if (v > speed) {
            speed = v;
            motor = impacts[i].motor_index >= 0 ? impacts[i].motor_index : -1;
        }
    }
    // a touch under 1 m/s is a scrape or a landing on the skids, no knock;
    // full strength from about 7 m/s
    constexpr float kMinSpeed = 1.0f, kFullSpeed = 7.0f;
    if (speed < kMinSpeed) return;
    float strength = std::pow(std::clamp((speed - 0.5f) / (kFullSpeed - 0.5f), 0.0f, 1.0f), 1.2f);
    // a short cooldown, so contact frames don't rattle; a much harder hit
    // right after a graze still knocks
    double since = simTime - L.lastKnock;
    if (since >= 0 && since < 0.08 && strength < 2 * L.lastKnockStrength) return;
    L.lastKnock = simTime;
    L.lastKnockStrength = strength;
    // a lighter quad knocks higher: its lowest mode about 140 Hz for a 600 g
    // 5", twice that for a 30 g whoop (the frame's modes go with its size)
    float mass = currentPreset().physics.quadMass;
    float pitch = mass > 0 ? std::clamp(std::pow(0.6f / mass, 0.25f), 0.7f, 2.5f) : 1.0f;
    audioSynth().knock(strength, pitch, motor);
}

// Called by fpv_drone_tick with the API mutex held.
void updatePresentation(const fpv_frame &f, Vec3 dronePos, Vec3 droneVel, Quat droneRot, Vec3 wind,
                        bool beeperSwitch, AudioParams *out) {
    Lib &L = lib();
    const DronePreset &p = currentPreset();
    AudioParams ap;
    float arm = std::sqrt(p.physics.quadMotorPos[0].x * p.physics.quadMotorPos[0].x +
                          p.physics.quadMotorPos[0].z * p.physics.quadMotorPos[0].z);
    for (int i = 0; i < 4; i++) {
        ap.rpm[i] = f.motors[i].rpm;
        ap.load[i] = std::clamp(std::fabs(f.motors[i].current_amp) / 35.0f, 0.0f, 1.0f);
        ap.damage[i] = f.motors[i].prop_damage;
        ap.pan[i] = arm > 0 ? std::clamp(p.physics.quadMotorPos[i].x / arm, -1.0f, 1.0f) : 0.0f;
    }
    ap.maxRpm = p.soundMaxRpm;
    ap.blades = p.propBladeCount;
    ap.sound = p.motorSound;
    ap.beeper = (f.flags & FPV_DRONE_BEEPER) != 0;
    ap.motorBeep = ap.beeper && beeperSwitch;
    ap.paused = (f.flags & FPV_DRONE_PAUSED) != 0;
    // The wind noise follows the air over the mic: the airspeed (through
    // the simulated wind, its gusts, rotor downwash and blasts; zero with
    // wind off, so then the ground speed) and the props' downwash, the
    // induced velocity of momentum theory, sqrt(T / (2 rho A)), as rms over
    // the four motors.
    float disc = 0.25f * kPi * p.physics.propDiameter * p.physics.propDiameter;
    if (!(disc > 0)) disc = kPi * p.collision.propRadius * p.collision.propRadius;
    float wash2 = 0;
    for (int i = 0; i < 4; i++)
        wash2 += std::max(0.0f, f.motors[i].thrust_newton) / (2.0f * 1.225f * std::max(disc, 1e-4f)) * 0.25f;
    Vec3 air = droneVel - wind;
    ap.airflow = std::sqrt(dot(air, air) + wash2);
    ap.windNoise = {p.windNoise.level, p.windNoise.cutoffHz, p.windNoise.buffetDb};
    ap.hearing = hearing(dronePos, droneVel, droneRot);
    audioSynth().setParams(ap);
    if (out) *out = ap;  // for the recorder
    audioSynth().setVolume(L.settings.audioVolume, L.settings.beepVolume, L.settings.windNoiseVolume);
}

}  // namespace fpv

extern "C" {

FPV_API fpv_result fpv_texture_get(uint64_t id, fpv_texture *out) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!out) return setError(FPV_ERROR_INVALID_ARGUMENT, "out is NULL");
    if (id == FPV_TEXTURE_OSD_FONT) {
        OsdRenderer &r = osdRenderer();
        out->width = OsdRenderer::kAtlasW;
        out->height = OsdRenderer::kAtlasH;
        out->rgba = r.atlas().data();
        out->revision = 2;  // 1: before libfpv 1.10.0, with the bold font beside it
        return FPV_OK;
    }
    if (id == FPV_TEXTURE_OSD_FONT_HD) {
        OsdRenderer &r = osdRenderer();
        if (!r.hdOk()) return setError(FPV_ERROR_INTERNAL, "HD OSD font unavailable");
        r.setHdTextureUsed();  // the host draws with it: HD canvases use it from now on
        out->width = (uint32_t)r.hdAtlasW();
        out->height = (uint32_t)r.hdAtlasH();
        out->rgba = r.hdAtlas().data();
        out->revision = 1;
        return FPV_OK;
    }
    if (id == FPV_TEXTURE_OVERLAY_FONT) {
        Overlay &o = overlay();
        return o.fontTexture(*out) ? FPV_OK : setError(FPV_ERROR_INTERNAL, "overlay font unavailable");
    }
    return setError(FPV_ERROR_NOT_FOUND, "unknown texture id %s", std::to_string(id).c_str());
}

FPV_API float fpv_camera_get_fov(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    return shownFovY();
}

FPV_API fpv_result fpv_camera_set_fov(float degrees) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (degrees != 0 && !(degrees >= 60 && degrees <= 150))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "field of view %.1f outside 60..150", degrees);
    // a chosen field of view turns the camera's measured lens off, 0 back on
    const float fov = degrees == 0 ? -1 : degrees;
    const bool real = degrees == 0 || (usesRealLens() && std::fabs(degrees - shownFovY()) < 0.01f);
    if (real == L.settings.cameraRealLens && (real || fov == L.settings.cameraFov) && (degrees != 0 || L.settings.cameraFov < 0))
        return FPV_OK;
    L.settings.cameraRealLens = real;
    if (!real || degrees == 0) L.settings.cameraFov = fov;
    saveSettings();
    return FPV_OK;
}

// The frame's OSD canvas and how the quad's goggles show it. A host built
// before osd_canvas (a smaller struct_size) gets the canvas of the frame
// libfpv gave it last, while the frame is still that one.
static OsdCanvas frameCanvas(const fpv_frame *frame) {
    const Lib &L = lib();
    OsdCanvas c;
    c.visibleRows = osdVisibleRows();
    c.ntscLines = osdNtscLines();
    c.aspect = osdAspect();
    const size_t need = offsetof(fpv_frame, osd_canvas) + sizeof(frame->osd_canvas);
    const fpv_frame *src = frame->struct_size >= need ? frame
                           : L.lastFrameValid && L.lastFrame.osd_revision == frame->osd_revision ? &L.lastFrame
                                                                                                 : nullptr;
    if (src && src->osd_canvas_cols > FPV_OSD_COLS && src->osd_canvas_cols <= FPV_OSD_MAX_COLS &&
        src->osd_canvas_rows >= 1 && src->osd_canvas_rows <= FPV_OSD_MAX_ROWS) {
        c.cells = src->osd_canvas;
        c.cols = (int)src->osd_canvas_cols;
        c.rows = (int)src->osd_canvas_rows;
        c.stride = FPV_OSD_MAX_COLS;
    } else {
        // analog: `osd`, as before osd_canvas (a host may write into it)
        c.cells = frame->osd;
    }
    // the goggles' link warning: only with the video noise effect on (it is
    // 0 otherwise), from a host that knows the field
    if (frame->struct_size >= offsetof(fpv_frame, video_link_warning) + sizeof(frame->video_link_warning) &&
        (frame->video_feed.flags & FPV_VIDEO_FEED_NOISE))
        c.linkWarning = std::min<uint32_t>(frame->video_link_warning, FPV_VIDEO_LINK_LOST);
    return c;
}

FPV_API const fpv_draw_data *fpv_osd_draw_data(const fpv_frame *frame, float width, float height,
                                              fpv_osd_style style) {
    (void)style;  // the canvas sets the look
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!frame || !(width > 0) || !(height > 0)) {
        setError(FPV_ERROR_INVALID_ARGUMENT, "frame and a positive size are required");
        return nullptr;
    }
    return osdRenderer().drawData(frameCanvas(frame), width, height);
}

FPV_API fpv_result fpv_osd_render_rgba(const fpv_frame *frame, uint8_t *rgba, uint32_t width, uint32_t height,
                                       uint32_t stride, fpv_osd_style style) {
    (void)style;
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!frame || !rgba || !width || !height) return setError(FPV_ERROR_INVALID_ARGUMENT, "frame, buffer and size required");
    if (stride == 0) stride = width * 4;
    if (stride < width * 4) return setError(FPV_ERROR_INVALID_ARGUMENT, "stride smaller than width * 4");
    osdRenderer().rasterize(frameCanvas(frame), rgba, width, height, stride);
    return FPV_OK;
}

FPV_API fpv_result fpv_audio_configure(uint32_t sampleRate, uint32_t channels) {
    if (sampleRate < 8000 || channels < 1) return setError(FPV_ERROR_INVALID_ARGUMENT, "bad audio format");
    audioSynth().configure(sampleRate, channels);
    return FPV_OK;
}

FPV_API uint32_t fpv_audio_read(float *out, uint32_t frames) {
    if (!out || !frames) return 0;
    g_audioPulled.store(true, std::memory_order_relaxed);
    return audioSynth().read(out, frames);
}

FPV_API void fpv_audio_set_volume(float v) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.settings.audioVolume = std::clamp(std::isfinite(v) ? v : 0.1f, 0.0f, 2.0f);
    audioSynth().setVolume(L.settings.audioVolume, L.settings.beepVolume, L.settings.windNoiseVolume);
}

FPV_API void fpv_audio_set_beep_volume(float v) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.settings.beepVolume = std::clamp(std::isfinite(v) ? v : 0.1f, 0.0f, 2.0f);
    audioSynth().setVolume(L.settings.audioVolume, L.settings.beepVolume, L.settings.windNoiseVolume);
}

FPV_API void fpv_audio_set_wind_noise_volume(float v) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.settings.windNoiseVolume = std::clamp(std::isfinite(v) ? v : 0.1f, 0.0f, 2.0f);
    audioSynth().setVolume(L.settings.audioVolume, L.settings.beepVolume, L.settings.windNoiseVolume);
}

FPV_API void fpv_audio_set_impact_sound(int on) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.impactSound = on != 0;
}

FPV_API void fpv_audio_set_listener(const float position[3], const float rotation[4]) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.listenerSet = false;
    if (!position) return;
    Vec3 p = L.conv.posToInternal({position[0], position[1], position[2]});
    if (!finite(p)) return;
    Quat q{0, 0, 0, 1};
    if (rotation) q = L.conv.rotToInternal({rotation[0], rotation[1], rotation[2], rotation[3]});
    if (!std::isfinite(q.w) || qdot(q, q) < 1e-12f) q = Quat{0, 0, 0, 1};
    L.listenerPos = p;
    L.listenerRot = normalize(q);
    L.listenerSet = true;
}

// --- input and overlay ---------------------------------------------------------

FPV_API void fpv_input_key(int key, int down) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!L.initialized && L.runtimeMissing) {  // only the runtime's dialog is up
        if (overlay().wantsInput()) overlay().key(key, down != 0);
        return;
    }
    if (overlay().capturingKey()) {
        overlay().key(key, down != 0);
        return;
    }
    if (key == L.settings.overlayToggleKey && down) {
        overlay().toggle();
        return;
    }
    int fk = freeKey(key);
    if (overlay().wantsInput()) {
        overlay().key(key, down != 0);
        L.input.key(key, false);  // no flying while typing
        if (fk >= 0) L.replay.keys[fk] = false;
        return;
    }
    if (fk >= 0) {
        L.replay.keys[fk] = down != 0;
        // the replay's free camera has them: not the keyboard's sticks
        // (a release still goes, for a key held since before)
        if (down && freeCameraActive()) return;
    }
    L.input.key(key, down != 0);
}

FPV_API void fpv_input_mouse_look(float dx, float dy) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!std::isfinite(dx) || !std::isfinite(dy) || !freeCameraActive() || overlay().wantsInput()) return;
    L.replay.lookX += dx;
    L.replay.lookY += dy;
}

FPV_API void fpv_overlay_set_open(int open) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().setOpen(open != 0);
}
FPV_API int fpv_overlay_is_open(void) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    return overlay().isOpen() ? 1 : 0;
}
FPV_API int fpv_overlay_wants_input(void) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    return overlay().wantsInput() ? 1 : 0;
}
FPV_API int fpv_overlay_wants_text(void) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    return overlay().wantsText() ? 1 : 0;
}
FPV_API void fpv_overlay_set_toggle_key(int key) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.settings.overlayToggleKey = key;
    if (L.initialized) saveSettings();
}
FPV_API void fpv_overlay_set_display(float w, float h, float scale) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().setDisplay(w, h, scale);
}
FPV_API void fpv_overlay_set_embedded(int embedded) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().setEmbedded(embedded != 0);
}
FPV_API void fpv_overlay_mouse_move(float x, float y) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().mouseMove(x, y);
}
FPV_API void fpv_overlay_mouse_button(int b, int down) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().mouseButton(b, down != 0);
}
FPV_API void fpv_overlay_mouse_wheel(float dx, float dy) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().mouseWheel(dx, dy);
}
FPV_API void fpv_overlay_text(const char *utf8) {
    if (!utf8) return;
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().text(utf8);
}
FPV_API void fpv_overlay_set_action(uint32_t id, const char *label) {
    if (!id) return;
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    auto &v = L.hostActions;
    auto it = std::find_if(v.begin(), v.end(), [id](const Lib::HostAction &a) { return a.id == id; });
    if (!label || !label[0]) {
        if (it != v.end()) v.erase(it);
        L.clickedActions.erase(std::remove(L.clickedActions.begin(), L.clickedActions.end(), id),
                               L.clickedActions.end());
    } else if (it != v.end()) {
        it->label = label;
    } else {
        v.push_back({id, label});
    }
}
FPV_API uint32_t fpv_overlay_poll_action(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (L.clickedActions.empty()) return 0;
    uint32_t id = L.clickedActions.front();
    L.clickedActions.erase(L.clickedActions.begin());
    return id;
}
FPV_API const fpv_draw_data *fpv_overlay_render(float dt) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!L.initialized && !L.runtimeMissing) return nullptr;
    if (L.initialized) L.server->pump();  // browsers: the radio wizard reads live sticks with no drone
    return overlay().render(dt);
}
FPV_API void fpv_overlay_preview_notice(int notice) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().previewNotice(notice);
}
FPV_API void fpv_overlay_show_notice(int notice) {
    std::lock_guard<std::recursive_mutex> lock(lib().mutex);
    overlay().showNotice(notice);
}

}  // extern "C"
