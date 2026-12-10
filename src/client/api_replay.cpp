// libfpv - flight recording and replay: fpv_record_*, fpv_recording_*,
// fpv_replay_*, and fpv_drone_tick's recorder and replay (docs/DECISIONS.md,
// D52; docs/INTEGRATION.md#replays).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <deque>
#include <filesystem>
#include <map>

#include "audio/synth.h"
#include "lib.h"
#include "util/clock.h"
#include "util/fs.h"
#include "util/log.h"

struct fpv_recording {
    std::shared_ptr<fpv::Recording> rec;
    // fpv_replay_audio_read's own synth, and where its sound has got to
    std::unique_ptr<fpv::AudioSynth> synth;
    double audioEnd = -1;
    uint32_t audioRate = 0, audioChannels = 0;
};

namespace fpv {

namespace fs = std::filesystem;

AudioSynth &audioSynth();  // api_present.cpp
Hearing hearingAt(Vec3 ear, Vec3 earForward, Vec3 earRight, Vec3 dronePos, Vec3 droneVel, const Hearing &recorded);

// --- settings, folders, the action camera -------------------------------------------

// <data_dir>/recordings/<the game>: each game's own flights, in a folder
// players may share between games.
static std::string recordingsDir() {
    Lib &L = lib();
    std::string name;
    for (char c : L.hostName) {
        unsigned char u = (unsigned char)c;
        if (u >= 0x80 || std::isalnum(u) || c == '-' || c == '_' || c == '.') name += c;
        else if (c == ' ') name += '-';
    }
    while (!name.empty() && (name.back() == '.' || name.back() == '-')) name.pop_back();
    if (name.empty()) name = "libfpv";
    return pathToUtf8(pathFromUtf8(L.dataDir) / "recordings" / pathFromUtf8(name));
}

void applyRecorderSettings() {
    Lib &L = lib();
    RecorderConfig c;
    c.enabled = L.settings.recordFlights;
    c.memorySeconds = L.settings.recordMemoryMinutes * 60.0;
    c.diskLimitBytes = (uint64_t)std::max(1, L.settings.recordDiskMb) << 20;
    c.dir = L.dataDir.empty() ? std::string() : recordingsDir();
    L.recorder.configure(c);
    L.recordingsChanges = 0xffffffffu;  // read the list again
}

void applyControls(const std::vector<ControlDesc> &game) {
    Lib &L = lib();
    std::vector<ControlDesc> all;
    for (const ControlDesc &c : game)
        if (c.id != kSaveFlightControl) all.push_back(c);
    ControlDesc save;
    save.id = kSaveFlightControl;
    save.name = "libfpv.save_flight";
    save.label = "Save flight";
    save.kind = ControlKind::Instant;
    save.key = 0;  // the player's choice (F8 > Controls)
    save.padButton = FPV_GAMEPAD_NONE;
    all.push_back(save);
    L.input.setControls(all);
}

void loadActionCameras() {
    Lib &L = lib();
    std::vector<std::string> errors;
    L.actionCameras = loadActionCameras(L.presetDir, errors);
    for (const std::string &e : errors) FPV_LOGW("action camera preset ignored: %s", e.c_str());
}

// a full-size action camera, wide: what most pilots mount
static const char kDefaultActionCamera[] = "full-size-wide";

static int findActionCamera(const std::string &key) {
    const Lib &L = lib();
    for (size_t i = 0; i < L.actionCameras.size(); i++)
        if (L.actionCameras[i].fileName == key || L.actionCameras[i].name == key) return (int)i;
    return -1;
}

const ActionCameraPreset &currentActionCamera() {
    Lib &L = lib();
    if (L.actionCameras.empty()) L.actionCameras.push_back(builtinActionCamera());
    int i = findActionCamera(L.settings.actionCamera);
    if (i < 0) i = findActionCamera(kDefaultActionCamera);  // the player's not chosen (or gone)
    return L.actionCameras[i >= 0 ? i : 0];
}

ReplayView replayView(const fpv_replay_options *o) {
    Lib &L = lib();
    const Settings &s = L.settings;
    ReplayView v;
    if (!o) {
        v.camera = s.replayCamera;
        v.cam = currentActionCamera();
        v.mode = (StabMode)std::clamp(s.stabilization, 0, 3);
        v.mountOffset = s.actionMount < 0 ? Vec3{s.actionOffset[0], s.actionOffset[1], s.actionOffset[2]}
                        : s.actionMount == 0 ? v.cam.mountOffset
                                             : mountPosition(s.actionMount).offset;
        v.uptiltRad = (s.actionUptilt >= 0 ? s.actionUptilt : v.cam.mountUptiltDeg) * kPi / 180.0f;
        v.fovDeg = s.actionFov >= 40 ? s.actionFov : v.cam.fov;
        v.hardMount = s.actionHardMount;
        v.shutterDeg = s.actionShutter;
        return v;
    }
    v.camera = o->camera == FPV_CAMERA_ACTION || o->camera == FPV_CAMERA_FREE ? (int)o->camera : FPV_CAMERA_FPV;
    int i = o->action_camera ? findActionCamera(o->action_camera) : -1;
    v.cam = i >= 0 ? L.actionCameras[i] : currentActionCamera();
    v.mode = (StabMode)std::clamp((int)o->stabilization, 0, 3);
    const CoordConverter &cv = L.conv;
    v.mountOffset = cv.dirToInternal({o->mount_offset[0], o->mount_offset[1], o->mount_offset[2]}) / cv.unitsPerMeter();
    v.uptiltRad = std::clamp(o->mount_uptilt_deg, -30.0f, 80.0f) * kPi / 180.0f;
    v.fovDeg = o->action_fov_deg >= 40 ? std::min(o->action_fov_deg, 160.0f) : v.cam.fov;
    v.hardMount = o->action_hard_mount != 0;
    v.shutterDeg = std::isfinite(o->action_shutter_deg) ? std::clamp(o->action_shutter_deg, 0.0f, 360.0f) : 180.0f;
    return v;
}

// A camera tilted up by `tilt` on the drone: its orientation in the drone's frame.
static Quat mountRotation(float tilt) {
    return lookRotation({0, std::sin(tilt), std::cos(tilt)}, {0, std::cos(tilt), -std::sin(tilt)});
}

namespace {
// The action camera's picture: the sensor (the FPV camera's for the air
// unit's recording), the crop its stabilization keeps, its lens.
struct ActionLens {
    float fovY = 90, aspect = 16.0f / 9.0f, k1 = 0, k2 = 0, zoom = 1;
    StabLens stab;
};
ActionLens actionLens(const ReplayView &v, float fpvK1, float fpvK2) {
    ActionLens l;
    l.aspect = v.cam.aspect;
    l.k1 = v.cam.onboard ? fpvK1 : v.cam.k1;
    l.k2 = v.cam.onboard ? fpvK2 : v.cam.k2;
    // a barrel lens filling the frame, as the FPV camera's fisheye (frame.cpp)
    l.zoom = 1 + l.k1 + l.k2;
    // The FOV is the picture's as seen: the lens pass shows less than the
    // rendered frustum at the side edges (edge(a), docs/INTEGRATION.md), so
    // render wider by that much; the sensor is wider still by the crop.
    const float a = l.aspect;
    const float r2 = a * a / (1 + a * a);  // squared radius of the side edges' centres
    const float edge = (1 + l.k1 * r2 + l.k2 * r2 * r2) / l.zoom;
    const float outTanX = std::tan(std::clamp(v.fovDeg, 40.0f, 160.0f) * kPi / 360.0f) / edge;
    l.stab = stabLensForOutput(outTanX / a, a, v.mode, v.cam.crop, v.cam.balanceCrop);
    l.fovY = stabFovY(l.stab);
    return l;
}

void fillActionCamera(fpv_camera &c, Vec3 camPos, Quat q, const ActionLens &l) {
    makeCamera(c, camPos, rotate(q, {0, 0, 1}), rotate(q, {0, 1, 0}), l.fovY, l.aspect, 0.02f);
    c.distortion_k1 = l.k1;
    c.distortion_k2 = l.k2;
    c.distortion_zoom = l.zoom;
}

// What a mount and mode are stabilized for (Recording::stabilized's cache).
std::string stabKey(const ReplayView &v, Vec3 offset, float tilt, const ActionLens &l) {
    char buf[200];
    snprintf(buf, sizeof buf, "%s|%d|%.4f|%.4f %.4f %.4f %.4f %.4f", v.cam.fileName.c_str(), (int)v.mode, tilt,
             offset.x, offset.y, offset.z, l.stab.outY, l.stab.sensorY);
    return buf;
}

// The blur's rotation (fpv_frame.action_blur): where a view ray of the
// output picture was at the shutter's open, in the output camera's axes.
// The real camera turned from `open` to `close`; the stabilized output `out`.
void putBlur(float o[4], Quat out, Quat open, Quat close) {
    Quat d = normalize(conj(out) * close * conj(open) * out);
    if (d.w < 0) d = Quat{-d.x, -d.y, -d.z, -d.w};
    o[0] = d.x, o[1] = d.y, o[2] = d.z, o[3] = d.w;
}

// The live camera's recent rotations, for the shutter (a tenth of a second)
std::deque<PoseSample> g_recent;
bool recentRotation(double t, Quat &out) {
    if (g_recent.empty() || t < g_recent.front().simTime) return false;
    for (size_t i = g_recent.size(); i-- > 0;) {
        if (g_recent[i].simTime > t) continue;
        if (i + 1 >= g_recent.size()) {
            out = g_recent[i].rot;
            return true;
        }
        const PoseSample &a = g_recent[i], &b = g_recent[i + 1];
        float k = (float)((t - a.simTime) / std::max(b.simTime - a.simTime, 1e-6));
        out = normalize(slerp(a.rot, b.rot, std::clamp(k, 0.0f, 1.0f)));
        return true;
    }
    return false;
}

Quat g_liveAction;  // the live action camera's last orientation (while paused: no samples)
bool g_liveActionValid = false;

void put3(float out[3], Vec3 v) { out[0] = v.x, out[1] = v.y, out[2] = v.z; }
void put4(float out[4], Quat q) { out[0] = q.x, out[1] = q.y, out[2] = q.z, out[3] = q.w; }
}  // namespace

void liveActionCamera(fpv_frame &f, Vec3 pos, Quat rot) {
    Lib &L = lib();
    ReplayView v = replayView(nullptr);
    const DronePreset &p = currentPreset();
    float fpvTilt = (L.settings.cameraUptilt >= 0 ? L.settings.cameraUptilt : p.camera.uptiltDeg) * kPi / 180.0f;
    Vec3 offset = v.cam.onboard ? p.camera.offset : v.mountOffset;
    float tilt = v.cam.onboard ? fpvTilt : v.uptiltRad;
    Quat mount = mountRotation(tilt);
    ActionLens lens = actionLens(v, f.camera.distortion_k1, f.camera.distortion_k2);
    Quat q = normalize(rot * mount);
    if (v.mode != StabMode::Off) {
        for (const PoseSample &s : L.sampleScratch) {
            g_liveAction = L.liveStab.update(s.simTime, normalize(s.rot * mount), s.teleports, L.gravityUp(), v.mode,
                                             lens.stab);
            g_liveActionValid = true;
        }
        // its latest sample is a step or two ahead of the frame's pose: fine
        // for a view that lags the shake on purpose
        if (g_liveActionValid) q = g_liveAction;
    } else {
        L.liveStab.reset();
        g_liveActionValid = false;
    }
    if (v.hardMount) {
        // the motors as the latest sample has them (frame.motors come later)
        static PoseSample s_last;
        if (!L.sampleScratch.empty()) s_last = L.sampleScratch.back();
        q = normalize(q * jelloRotation(s_last.simTime, s_last.rpm, s_last.propDamage, v.cam.fps));
    }
    fillActionCamera(f.action_camera, pos + rotate(rot, offset), q, lens);
    // the motion blur: the real camera over the shutter, up to the latest sample
    for (const PoseSample &s : L.sampleScratch) {
        if (!g_recent.empty() && s.teleports != g_recent.back().teleports) g_recent.clear();  // no blur across a jump
        g_recent.push_back(s);
    }
    while (g_recent.size() > 2 && g_recent.back().simTime - g_recent.front().simTime > 0.15) g_recent.pop_front();
    f.action_blur[3] = 1;
    Quat open, close;
    double exposure = v.shutterDeg / 360.0 / std::max(v.cam.fps, 10.0f);
    if (exposure > 0 && !g_recent.empty()) {
        double t = g_recent.back().simTime;
        if (recentRotation(t, close) && recentRotation(t - exposure, open))
            putBlur(f.action_blur, q, open * mount, close * mount);
    }
}

// --- the recorder ---------------------------------------------------------------

void recordLiveFrame(const FlightSnapshot &cur, const fpv_frame &f, const AudioParams &audio, Vec3 camOffset,
                     float uptiltRad) {
    Lib &L = lib();
    // the player's "Save flight" key or switch
    uint32_t presses = 0;
    L.input.pollControl(kSaveFlightControl, presses);
    if (!L.settings.recordFlights) return;

    rec::FrameRec r;
    r.simTime = cur.simTime;
    r.flags = f.flags & ~(uint32_t)(FPV_DRONE_PAUSED | FPV_DRONE_REPLAY);
    r.armingDisableFlags = f.arming_disable_flags;
    r.armingText = f.arming_disable_text;
    r.altitude = cur.altitude;
    for (int i = 0; i < 4; i++) {
        const fpv_motor_state &m = f.motors[i];
        r.motors[i] = {m.thrust_newton, m.current_amp, m.temperature_c, m.command, m.flags};
    }
    r.batVoltage = f.battery.voltage;
    r.batCellVoltage = f.battery.cell_voltage;
    r.batCurrent = f.battery.current_amp;
    r.mahDrawn = f.battery.mah_drawn;
    r.capacityMah = f.battery.capacity_mah;
    r.cellCount = f.battery.cell_count;
    r.videoNoise = f.video.noise;
    r.videoBreakup = f.video.breakup;
    r.videoSignal = f.video.signal_strength;
    r.videoDigital = f.video.is_digital;
    r.channels.assign(f.channels, f.channels + FPV_CHANNEL_COUNT);
    r.wind = cur.wind;
    r.portalPasses = f.portal_passes;
    r.lastPortal = f.last_portal;
    r.cargoFlags = f.cargo_flags;
    r.cargoPos = cur.cargoPos;
    r.cargoVel = cur.cargoVel;
    r.fovY = f.camera.fov_y_degrees;
    r.aspect = f.camera.aspect_hint;
    r.k1 = f.camera.distortion_k1;
    r.k2 = f.camera.distortion_k2;
    r.zoom = f.camera.distortion_zoom;
    r.nearM = kFpvCameraNear;
    r.uptiltRad = uptiltRad;
    r.cameraOffset = camOffset;
    r.pilotPos = L.pilotPos;
    r.gravityUp = L.gravityUp();
    r.view = (uint32_t)L.view;

    const DronePreset &p = currentPreset();
    RecordingMeta ctx;
    ctx.libfpvVersion = LIBFPV_VERSION_STRING;
    ctx.hostName = L.hostName;
    ctx.hostBuild = L.hostBuild;
    ctx.level = L.recordLevel;
    ctx.quad = p.name;
    ctx.quadFile = p.fileName;
    // the whole quad as it flies (read once per preset: files, not per frame)
    static std::string s_presetFile, s_presetJson;
    if (s_presetFile != p.fileName) {
        s_presetFile = p.fileName;
        s_presetJson = presetSourceJson(pathToUtf8(pathFromUtf8(L.presetDir) / "quad" / (p.fileName + ".json")));
    }
    ctx.presetJson = s_presetJson;
    ctx.osdRows = osdVisibleRows();
    ctx.osdNtsc = osdNtscLines();
    ctx.osdAspect = osdAspect();
    for (int i = 0; i < 4; i++) ctx.motorPos[i] = p.physics.quadMotorPos[i];

#if defined(LIBFPV_KAMIKAZE)
    static bool s_detonated = false;
    bool detonated = cur.active && cur.warhead.state == WarheadState::Detonated;
    if (detonated && !s_detonated) L.recorder.marker(FPV_MARKER_DETONATION, 0);
    s_detonated = detonated;
#endif

    RecorderFrame rf;
    rf.simTime = cur.simTime;
    rf.active = cur.active;
    rf.armed = cur.armed;
    rf.crashed = cur.crashed;
    rf.samples = &L.sampleScratch;
    rf.frame = &r;
    rf.osd = f.osd;
    rf.osdRevision = f.osd_revision;
    rf.video = f.video_feed.flags ? &f.video_feed : nullptr;
    rf.impacts = &L.impactScratch;
    rf.audio = &audio;
    rf.portalPasses = cur.portalPasses;
    rf.blackbox = &L.blackboxScratch;
    rf.cheats = (L.cheatsFlags & FPV_CHEATS_SUPPORTED) && L.settings.cheats;
    rf.context = &ctx;
    L.recorder.frame(rf);

    if (presses) {
        std::string path = L.recorder.save();
        if (!path.empty()) FPV_LOGI("flight saved: %s", path.c_str());
    }
}

// --- the free camera -----------------------------------------------------------------

// A stick past a small dead band, from 0.
static float stick(float v) {
    constexpr float kDead = 0.06f;
    float a = std::fabs(v);
    return a <= kDead ? 0.0f : std::copysign(std::min(1.0f, (a - kDead) / (1 - kDead)), v);
}

// The replay's free camera, flown with the sticks: the left one moves it
// (throttle forwards and back, from where the throttle was when it started:
// a radio's throttle doesn't spring back, the keyboard's W/S hold theirs;
// yaw sideways), the right one turns it (roll left and right, pitch up and
// down). It starts where the chase camera is, looking at the drone. Its
// clock is the host's: it flies the same at any replay speed, paused too.
bool freeCameraActive() {
    const Lib &L = lib();
    return L.replay.playing && !L.replay.ghost && L.settings.replayCamera == FPV_CAMERA_FREE;
}

int freeKey(int key) {
    switch (key) {
        case 'W': return 0;
        case 'A': return 1;
        case 'S': return 2;
        case 'D': return 3;
        case FPV_KEY_SPACE: return 4;
        case FPV_KEY_LCTRL: case FPV_KEY_RCTRL: return 5;
        case FPV_KEY_LSHIFT: case FPV_KEY_RSHIFT: return 6;
        case FPV_KEY_LALT: case FPV_KEY_RALT: return 7;
        default: return -1;
    }
}

static void freeCamera(fpv_camera &c, Vec3 dronePos, Vec3 chasePos, Vec3 up) {
    Lib &L = lib();
    Lib::Replay &R = L.replay;
    // level axes about gravity's up: "north" and "east"
    auto level = [&](Vec3 d) { return d - up * dot(d, up); };
    Vec3 n = level({0, 0, 1});
    if (length2(n) < 1e-4f) n = level({1, 0, 0});
    n = normalize(n, {0, 0, 1});
    const Vec3 e = cross(up, n);
    if (!R.freeValid) {
        Vec3 d = normalize(dronePos - chasePos, n);
        R.freePos = chasePos;
        R.freeYaw = std::atan2(dot(d, e), dot(d, n));
        R.freePitch = std::asin(std::clamp(dot(d, up), -1.0f, 1.0f));
        R.freeThrottle0 = R.sticks[kThrottle];
        R.freeValid = true;
    }
    float dt = std::clamp(R.frameDt, 0.0f, 0.1f);
    // the sticks turn, and the mouse (right and down: yaw right, look down)
    const float look = 0.003f * L.settings.freeMouse;
    R.freeYaw += stick(R.sticks[kRoll]) * 2.0f * dt + R.lookX * look;
    R.freePitch = std::clamp(R.freePitch + stick(R.sticks[kPitch]) * 1.5f * dt - R.lookY * look, -1.5f, 1.5f);
    R.lookX = R.lookY = 0;
    Vec3 flat = n * std::cos(R.freeYaw) + e * std::sin(R.freeYaw);
    Vec3 dir = flat * std::cos(R.freePitch) + up * std::sin(R.freePitch);
    Vec3 right = cross(up, flat);
    // the sticks move it, and the keys: W S forward and back, A D sideways,
    // Space up, Ctrl down, Shift four times as fast, Alt four times slower
    const bool *k = R.keys;
    float forward = stick(std::clamp(R.sticks[kThrottle] - R.freeThrottle0, -1.0f, 1.0f));
    float side = stick(R.sticks[kYaw]);
    forward = std::clamp(forward + (k[0] ? 1.0f : 0.0f) - (k[2] ? 1.0f : 0.0f), -1.0f, 1.0f);
    side = std::clamp(side + (k[3] ? 1.0f : 0.0f) - (k[1] ? 1.0f : 0.0f), -1.0f, 1.0f);
    float rise = (k[4] ? 1.0f : 0.0f) - (k[5] ? 1.0f : 0.0f);
    float speed = L.settings.freeCameraSpeed * (k[6] ? 4.0f : 1.0f) * (k[7] ? 0.25f : 1.0f);
    R.freePos = R.freePos + (dir * forward + right * side + up * rise) * (speed * dt);
    R.freeForward = dir;
    R.freeRight = normalize(cross(up, dir), right);
    makeCamera(c, R.freePos, dir, up, 75.0f, 16.0f / 9.0f, 0.05f);
}

// --- sampling a recording ----------------------------------------------------------

// The recording's frame at t seconds, through view `v`. `live`: the replay
// fpv_drone_tick plays (the chase camera follows smoothly, impacts since
// the last frame, the sound); otherwise nothing changes.
static void sampleReplay(Recording &rec, double t, const ReplayView &v, bool live, float frameDt, fpv_frame &f) {
    Lib &L = lib();
    const CoordConverter &cv = L.conv;
    memset(&f, 0, sizeof(f));
    f.struct_size = sizeof(f);
    t = std::clamp(t, 0.0, rec.duration());
    const double st = rec.simTime(t);
    ReplayPose pose = rec.poseAt(st);
    static const rec::FrameRec kNoFrame;
    const rec::FrameRec *frp = rec.frameAt(st);
    const rec::FrameRec &fr = frp ? *frp : kNoFrame;
    if (!pose.valid) {
        // no samples (should not happen): stand where the camera was
        pose.rot = Quat{};
        pose.valid = true;
    }
    const RecordingMeta &meta = rec.meta();
    f.sim_time = st;
    f.replay_time = t;
    uint32_t flags = (fr.flags & ~(uint32_t)(FPV_DRONE_PAUSED | FPV_DRONE_HEARD_FROM_PILOT)) | FPV_DRONE_REPLAY;
    if (live && L.replay.paused) flags |= FPV_DRONE_PAUSED;
    // the free camera hears the drone from where it is, never onboard
    const bool freeEar = live && v.camera == FPV_CAMERA_FREE;
    if (hearsFromPilot() || freeEar) flags |= FPV_DRONE_HEARD_FROM_PILOT;
    f.arming_disable_flags = fr.armingDisableFlags;
    snprintf(f.arming_disable_text, sizeof(f.arming_disable_text), "%s", fr.armingText.c_str());

    const Vec3 pos = pose.pos;
    const Quat rot = pose.rot;
    put3(f.position, cv.posToHost(pos));
    put4(f.rotation, cv.rotToHost(rot));
    put3(f.velocity, cv.dirToHost(pose.vel) * cv.unitsPerMeter());
    put3(f.angular_velocity, cv.angVelToHost(pose.angVel));
    f.speed_kmh = length(pose.vel) * 3.6f;
    f.altitude = fr.altitude >= 0 ? cv.lenToHost(fr.altitude) : -1.0f;

    // --- cameras ---
    // the goggles': the FPV camera as it was
    Vec3 fpvPos = pos + rotate(rot, fr.cameraOffset);
    Quat fpvRot = normalize(rot * mountRotation(fr.uptiltRad));
    fpv_camera fpvCam;
    makeCamera(fpvCam, fpvPos, rotate(fpvRot, {0, 0, 1}), rotate(fpvRot, {0, 1, 0}), fr.fovY, fr.aspect, fr.nearM);
    fpvCam.distortion_k1 = fr.k1;
    fpvCam.distortion_k2 = fr.k2;
    fpvCam.distortion_zoom = fr.zoom > 0 ? fr.zoom : 1.0f;
    // the action camera, stabilized over the whole flight
    Vec3 offset = v.cam.onboard ? fr.cameraOffset : v.mountOffset;
    float tilt = v.cam.onboard ? fr.uptiltRad : v.uptiltRad;
    ActionLens lens = actionLens(v, fr.k1, fr.k2);
    Quat mount = mountRotation(tilt);
    Quat aq = normalize(rot * mount);
    if (v.mode != StabMode::Off) {
        const Recording::Stabilized &track = rec.stabilized(stabKey(v, offset, tilt, lens), mount, v.mode, lens.stab);
        aq = rec.stabilizedAt(track, st);
    }
    if (v.hardMount) aq = normalize(aq * jelloRotation(st, pose.rpm, pose.propDamage, v.cam.fps));
    f.action_blur[3] = 1;
    double exposure = v.shutterDeg / 360.0 / std::max(v.cam.fps, 10.0f);
    if (exposure > 0) {
        ReplayPose before = rec.poseAt(std::max(rec.simTime(0), st - exposure));
        if (before.valid) putBlur(f.action_blur, aq, before.rot * mount, rot * mount);
    }
    fillActionCamera(f.action_camera, pos + rotate(rot, offset), aq, lens);
    // the action camera and the free one show a clean picture: no OSD, no feed
    const bool action = v.camera != FPV_CAMERA_FPV;
    f.camera = v.camera == FPV_CAMERA_ACTION ? f.action_camera : fpvCam;
    f.camera_kind = (uint32_t)v.camera;

    // chase: as live (frame.cpp), from the replayed pose
    const Vec3 up = normalize(fr.gravityUp, {0, 1, 0});
    auto level = [&](Vec3 d) { return d - up * dot(d, up); };
    Vec3 heading = level(rotate(rot, {0, 0, 1}));
    if (length2(heading) < 1e-4f) heading = level(rotate(rot, {0, 1, 0}) * -1.0f);
    if (length2(heading) < 1e-4f) heading = level({0, 0, 1});
    if (length2(heading) < 1e-4f) heading = level({1, 0, 0});
    heading = normalize(heading, {0, 0, 1});
    Vec3 desired = pos - heading * L.settings.chaseDistance + up * L.settings.chaseHeight;
    Vec3 chase = desired;
    if (live) {
        if (!L.chaseValid) {
            L.chasePos = desired;
            L.chaseValid = true;
        }
        float k = L.settings.chaseSmoothing ? 1.0f - std::exp(-frameDt * L.settings.chaseFollow) : 1.0f;
        L.chasePos = lerp(L.chasePos, desired, k);
        chase = L.chasePos;
    }
    makeCamera(f.chase_camera, chase, pos - chase, up, 75.0f, 16.0f / 9.0f, 0.05f);
    if (v.camera == FPV_CAMERA_FREE) {
        if (live) freeCamera(f.camera, pos, chase, up);
        else f.camera = f.chase_camera;  // a game sampling has its own free camera
    }
    Vec3 eye = fr.pilotPos + up * kPilotEarHeight;
    makeCamera(f.los_camera, eye, pos - eye, up, 50.0f, 16.0f / 9.0f, 0.1f);

    // --- motors, battery, video ---
    static const float kSpin[4] = {+1.0f, -1.0f, -1.0f, +1.0f};  // as frame.cpp
    for (int i = 0; i < 4; i++) {
        fpv_motor_state &o = f.motors[i];
        const rec::FrameRec::Motor &m = fr.motors[i];
        o.rpm = pose.rpm[i];
        o.thrust_newton = m.thrust;
        o.current_amp = m.current;
        o.temperature_c = m.temperature;
        o.command = m.command;
        o.prop_damage = pose.propDamage[i];
        put3(o.position, cv.dirToHost(meta.motorPos[i]) * cv.unitsPerMeter());
        o.spin_direction = kSpin[i];
        o.flags = m.flags;
    }
    f.battery.voltage = fr.batVoltage;
    f.battery.cell_voltage = fr.batCellVoltage;
    f.battery.current_amp = fr.batCurrent;
    f.battery.mah_drawn = fr.mahDrawn;
    f.battery.capacity_mah = fr.capacityMah;
    f.battery.cell_count = fr.cellCount;
    f.video.noise = fr.videoNoise;
    f.video.breakup = fr.videoBreakup;
    f.video.signal_strength = fr.videoSignal;
    f.video.is_digital = fr.videoDigital;

    // --- impacts since the last frame (a replay moving forward) ---
    if (live) {
        double from = L.replay.lastSim;
        if (from >= 0 && st > from && st - from < 1.0) {
            rec.impactsIn(from, st, [&](const ImpactEvent &e) {
                if (f.impact_count >= FPV_MAX_IMPACTS) return;
                fpv_impact &o = f.impacts[f.impact_count++];
                put3(o.position, cv.posToHost(e.point));
                put3(o.normal, cv.dirToHost(e.normal));
                o.speed = cv.lenToHost(e.speed);
                o.impulse = e.impulse;
                o.material = e.material;
                o.object_id = e.objectId;
                o.motor_index = e.motorIndex;
            });
        }
        L.replay.lastSim = st;
    }

    // --- the OSD and the video feed: the goggles' only ---
    if (action) {
        std::memset(f.osd, ' ', sizeof(f.osd));
        flags |= FPV_DRONE_OSD_DISABLED;  // no UI over an action or free camera's picture
    } else if (const rec::OsdRec *osd = rec.osdAt(st)) {
        std::memcpy(f.osd, osd->grid, sizeof(f.osd));
        f.osd_revision = osd->revision;
    } else {
        std::memset(f.osd, ' ', sizeof(f.osd));
    }
    rec::VideoRec vr;
    if (!action && (L.config.flags & FPV_INIT_VIDEO_FEED) && rec.videoAt(st, vr)) f.video_feed = vr.feed;
    f.flags = flags;

    size_t nch = std::min<size_t>(fr.channels.size(), FPV_CHANNEL_COUNT);
    for (size_t i = 0; i < nch; i++) f.channels[i] = fr.channels[i];
    put3(f.wind, cv.dirToHost(fr.wind) * cv.unitsPerMeter());
    f.portal_passes = fr.portalPasses;
    f.last_portal = fr.lastPortal;
    if (fr.cargoFlags) {
        f.cargo_flags = fr.cargoFlags;
        put3(f.cargo_position, cv.posToHost(fr.cargoPos));
        put3(f.cargo_velocity, cv.dirToHost(fr.cargoVel) * cv.unitsPerMeter());
    }

    // --- the sound ---
    if (live) {
        if (const rec::AudioRec *a = rec.audioAt(st)) {
            AudioParams ap = a->p;
            ap.paused = ap.paused || L.replay.paused;
            // heard as the view now says, not as it was heard in the flight:
            // the free camera's ear; the game's listener (its pilot view) or
            // the recorded pilot's head, facing the drone; else onboard
            if (freeEar && L.replay.freeValid) {
                ap.hearing = hearingAt(L.replay.freePos, L.replay.freeForward, L.replay.freeRight, pose.pos, pose.vel,
                                       a->p.hearing);
            } else if (hearsFromPilot()) {
                Vec3 ear = L.listenerSet ? L.listenerPos : fr.pilotPos + up * kPilotEarHeight;
                Vec3 fwd = L.listenerSet ? rotate(L.listenerRot, Vec3{0, 0, 1}) : normalize(pos - ear, {0, 0, 1});
                Vec3 right = L.listenerSet ? rotate(L.listenerRot, Vec3{1, 0, 0}) : normalize(cross(up, fwd), {1, 0, 0});
                ap.hearing = hearingAt(ear, fwd, right, pose.pos, pose.vel, a->p.hearing);
            } else {
                Hearing onboard;
                onboard.onboardReverb = a->p.hearing.onboardReverb;
                ap.hearing = onboard;
            }
            audioSynth().setParams(ap);
            audioSynth().setVolume(L.settings.audioVolume, L.settings.beepVolume, L.settings.windNoiseVolume);
        }
    }
}

void replayTick(float frameDt, fpv_frame &f) {
    Lib &L = lib();
    Lib::Replay &R = L.replay;
    double dur = R.rec->duration();
    R.frameDt = frameDt;
    if (!R.paused) R.time += (double)frameDt * R.speed;
    if (R.time >= dur) {
        R.time = dur;
        R.paused = true;  // held on its last frame
    }
    sampleReplay(*R.rec, R.time, replayView(nullptr), true, frameDt * R.speed, f);
}

void ghostTick(float frameDt, fpv_frame &f) {
    Lib &L = lib();
    Lib::Replay &R = L.replay;
    memset(&f.ghost, 0, sizeof f.ghost);
    if (!R.playing || !R.ghost) return;
    Recording &rec = *R.rec;
    double dur = rec.duration();
    // its clock is the flight's: held while the game pauses
    if (!R.paused && !L.server->paused()) R.time += (double)frameDt * R.speed;
    if (R.time >= dur) {
        R.time = dur;
        R.paused = true;  // held at its end, until a respawn or a seek
    }
    const double st = rec.simTime(R.time);
    ReplayPose pose = rec.poseAt(st);
    if (!pose.valid) return;
    const CoordConverter &cv = L.conv;
    fpv_ghost &g = f.ghost;
    g.active = 1;
    const rec::FrameRec *fr = rec.frameAt(st);
    g.flags = fr ? fr->flags & ~(uint32_t)(FPV_DRONE_PAUSED | FPV_DRONE_HEARD_FROM_PILOT) : 0;
    g.time = R.time;
    put3(g.position, cv.posToHost(pose.pos));
    put4(g.rotation, cv.rotToHost(pose.rot));
    put3(g.velocity, cv.dirToHost(pose.vel) * cv.unitsPerMeter());
    for (int i = 0; i < 4; i++) {
        g.motor_rpm[i] = pose.rpm[i];
        g.prop_damage[i] = pose.propDamage[i];
        put3(g.motor_position[i], cv.dirToHost(rec.meta().motorPos[i]) * cv.unitsPerMeter());
    }
}

static void startReplay(std::shared_ptr<Recording> rec, bool ghost) {
    Lib &L = lib();
    Lib::Replay &R = L.replay;
    if (R.playing && R.ghost != ghost) stopReplay();  // the other kind: undone first
    R.ghost = ghost;
    if (!R.playing && !ghost) {
        R.simPaused = L.server->paused();
        L.server->setPaused(true);
        L.server->setInputWhilePaused(true);  // the free camera's sticks
    }
    R.freeValid = false;
    R.rec = std::move(rec);
    R.playing = true;
    R.paused = false;
    R.time = 0;
    R.lastSim = -1;
    if (!(R.speed > 0)) R.speed = 1;
    if (!ghost) L.chaseValid = false;  // a ghost: the live view goes on
    FPV_LOGI("%s: %s (%.1f s)", ghost ? "ghost" : "replay", R.rec->meta().path.c_str(), R.rec->duration());
}

void stopReplay() {
    Lib &L = lib();
    Lib::Replay &R = L.replay;
    if (!R.playing) return;
    const bool wasGhost = R.ghost;
    if (!wasGhost) {
        L.server->setInputWhilePaused(false);
        L.server->setPaused(R.simPaused);
    }
    R.ghost = false;
    R.playing = false;
    R.paused = false;
    R.rec.reset();
    R.time = 0;
    if (!wasGhost) {
        L.chaseValid = false;
        L.liveStab.reset();
    }
}

// --- the list -------------------------------------------------------------------

const std::vector<RecordingMeta> &recordingList(bool rescan) {
    Lib &L = lib();
    // the player looks at the flights: a finished one is in the list
    if (L.recorder.settle()) {
        L.recorder.flush();
        rescan = true;
    }
    uint32_t changes = L.recorder.changes();
    double now = wallSeconds();
    if (!rescan && changes == L.recordingsChanges && now - L.recordingsScanned < 5.0) return L.recordings;
    L.recordingsChanges = changes;
    L.recordingsScanned = now;
    // headers already read stay (a file is never rewritten under its name,
    // except a flight saved again as it goes on: its size changes)
    std::map<std::string, RecordingMeta> known;
    for (RecordingMeta &m : L.recordings) known[m.path + "|" + std::to_string(m.fileSize)] = std::move(m);
    L.recordings.clear();
    std::error_code ec;
    for (fs::directory_iterator it(pathFromUtf8(recordingsDir()), ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || pathToUtf8(it->path().extension()) != rec::kExtension) continue;
        std::string path = pathToUtf8(it->path());
        uint64_t size = it->file_size(ec);
        auto k = known.find(path + "|" + std::to_string(size));
        if (k != known.end()) {
            L.recordings.push_back(std::move(k->second));
            continue;
        }
        std::string header, error;
        std::vector<rec::ChunkPtr> none;
        RecordingMeta m;
        if (!rec::readRecording(path, header, none, error, true) || !metaFromJson(header, m)) continue;
        m.path = path;
        m.fileSize = size;
        m.kept = keptFileName(path);
        L.recordings.push_back(std::move(m));
    }
    std::sort(L.recordings.begin(), L.recordings.end(), [](const RecordingMeta &a, const RecordingMeta &b) {
        return a.recordedAt != b.recordedAt ? a.recordedAt > b.recordedAt : a.path > b.path;
    });
    return L.recordings;
}

std::string keepRecording(const std::string &path, std::string &error) {
    Lib &L = lib();
    if (keptFileName(path)) return path;
    L.recorder.flush();
    if (path == L.recorder.lastSaved()) {
        std::string kept = L.recorder.save();
        L.recorder.flush();
        if (!kept.empty()) return kept;
    }
    std::string to = keptPath(path);
    std::error_code ec;
    fs::rename(pathFromUtf8(path), pathFromUtf8(to), ec);
    if (ec) {
        error = ec.message();
        return std::string();
    }
    moveBlackbox(path, to);
    if (L.replay.playing && L.replay.rec->meta().path == path) L.replay.rec->setPath(to);
    L.recordingsChanges = 0xffffffffu;
    return to;
}

std::string renameRecording(const std::string &path, const std::string &title, std::string &error) {
    Lib &L = lib();
    L.recorder.flush();
    std::string header;
    std::vector<rec::ChunkPtr> chunks;
    RecordingMeta m;
    if (!rec::readRecording(path, header, chunks, error, false)) return std::string();
    if (!metaFromJson(header, m)) {
        error = "not a recording's header";
        return std::string();
    }
    // a name of at most 127 bytes, cut at a whole UTF-8 character
    std::string t = title.substr(0, 127);
    while (!t.empty() && t.size() < title.size() && ((unsigned char)title[t.size()] & 0xC0) == 0x80) t.pop_back();
    m.title = t;
    std::string to = keptPath(path);  // named: kept
    if (!rec::writeRecording(to, metaToJson(m), chunks)) {
        error = "cannot write " + to;
        return std::string();
    }
    std::error_code ec;
    if (to != path) {
        fs::remove(pathFromUtf8(path), ec);
        moveBlackbox(path, to);
    }
    L.recorder.retitled(path, to, t);
    if (L.replay.playing && L.replay.rec->meta().path == path) {
        L.replay.rec->setPath(to);
        L.replay.rec->setTitle(t);
    }
    L.recordingsChanges = 0xffffffffu;
    return to;
}

// With cheats off a replay can't pause a flight: it plays only while the
// live drone is disarmed (a replay already playing held a disarmed one).
bool replayLockedByCheats() {
    Lib &L = lib();
    if (!cheatsLocked() || (L.replay.playing && !L.replay.ghost)) return false;
    return L.lastFrameValid && !(L.lastFrame.flags & FPV_DRONE_REPLAY) && (L.lastFrame.flags & FPV_DRONE_ARMED);
}

static std::shared_ptr<Recording> openRecording(const char *path, std::string &error) {
    Lib &L = lib();
    std::string p;
    if (path && path[0]) {
        p = path;
    } else {
        L.recorder.flush();
        const std::vector<RecordingMeta> &list = recordingList(true);
        if (list.empty()) {
            error = "no flight recorded yet";
            return nullptr;
        }
        p = list.front().path;
    }
    auto rec = std::make_shared<Recording>();
    if (!rec->load(p, error)) return nullptr;
    return rec;
}

}  // namespace fpv

using namespace fpv;

#define REPLAY_LOCK()                                     \
    Lib &L = lib();                                       \
    std::lock_guard<std::recursive_mutex> lock(L.mutex)

#define REPLAY_INIT()                                                                   \
    REPLAY_LOCK();                                                                      \
    if (!L.initialized) return setError(FPV_ERROR_NOT_INITIALIZED, "call fpv_global_init first")

extern "C" {

FPV_API fpv_result fpv_record_host_data(uint32_t tag, const void *data, uint32_t size) {
    REPLAY_INIT();
    if (!tag || (size && !data)) return setError(FPV_ERROR_INVALID_ARGUMENT, "a non-zero tag and the data");
    if (size > 65536) return setError(FPV_ERROR_INVALID_ARGUMENT, "host data over 64 KiB (%u bytes)", size);
    if (!L.replay.playing || L.replay.ghost) L.recorder.hostData(tag, data, size);  // a live flight
    return FPV_OK;
}

FPV_API void fpv_record_set_level(const char *level) {
    REPLAY_LOCK();
    L.recordLevel = level ? level : "";
}

FPV_API fpv_result fpv_record_save(char **outPath) {
    REPLAY_INIT();
    if (outPath) *outPath = nullptr;
    std::string path = L.recorder.save();
    if (path.empty()) return setError(FPV_ERROR_NOT_FOUND, "no flight to save");
    L.recorder.flush();
    if (outPath) {
        *outPath = (char *)malloc(path.size() + 1);
        if (*outPath) memcpy(*outPath, path.c_str(), path.size() + 1);
    }
    return FPV_OK;
}

FPV_API const char *fpv_recording_directory(void) {
    REPLAY_LOCK();
    static std::string dir;
    dir = L.initialized ? recordingsDir() : std::string();
    return dir.c_str();
}

FPV_API uint32_t fpv_recording_count(void) {
    REPLAY_LOCK();
    if (!L.initialized) return 0;
    L.recorder.flush();
    return (uint32_t)recordingList(true).size();
}

FPV_API fpv_result fpv_recording_path(uint32_t index, char *out, uint32_t outSize) {
    REPLAY_INIT();
    const std::vector<RecordingMeta> &list = recordingList(false);
    if (index >= list.size()) return setError(FPV_ERROR_NOT_FOUND, "no recording %u", index);
    const std::string &p = list[index].path;
    if (!out || outSize < p.size() + 1) return setError(FPV_ERROR_INVALID_ARGUMENT, "out_size too small");
    memcpy(out, p.c_str(), p.size() + 1);
    return FPV_OK;
}

FPV_API fpv_result fpv_recording_open(const char *path, fpv_recording **out) {
    REPLAY_INIT();
    if (!out) return setError(FPV_ERROR_INVALID_ARGUMENT, "out_recording is NULL");
    *out = nullptr;
    std::string error;
    std::shared_ptr<Recording> rec = openRecording(path, error);
    if (!rec) return setError(path ? FPV_ERROR_PARSE : FPV_ERROR_NOT_FOUND, "%s", error.c_str());
    *out = new fpv_recording{rec};
    return FPV_OK;
}

FPV_API void fpv_recording_close(fpv_recording *r) {
    REPLAY_LOCK();
    delete r;
}

FPV_API fpv_result fpv_recording_get_info(fpv_recording *r, fpv_recording_info *info) {
    REPLAY_LOCK();
    if (!r || !info || info->struct_size < offsetof(fpv_recording_info, path))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "a recording and info with struct_size set");
    const RecordingMeta &m = r->rec->meta();
    fpv_recording_info o;
    memset(&o, 0, sizeof o);
    o.struct_size = sizeof o;
    o.duration = r->rec->duration();
    o.recorded_at = m.recordedAt;
    o.flags = (m.kept ? FPV_RECORDING_KEPT : 0u) | (m.videoFeed ? FPV_RECORDING_VIDEO_FEED : 0u) |
              (m.cheats ? FPV_RECORDING_CHEATS : 0u);
    {
        std::error_code ec;
        if (!m.path.empty() && fs::exists(pathFromUtf8(blackboxPath(m.path)), ec)) o.flags |= FPV_RECORDING_BLACKBOX;
    }
    o.marker_count = (uint32_t)m.markers.size();
    o.file_size = m.fileSize;
    snprintf(o.path, sizeof o.path, "%s", m.path.c_str());
    snprintf(o.quad, sizeof o.quad, "%s", m.quad.c_str());
    snprintf(o.level, sizeof o.level, "%s", m.level.c_str());
    snprintf(o.host_name, sizeof o.host_name, "%s", m.hostName.c_str());
    snprintf(o.libfpv_version, sizeof o.libfpv_version, "%s", m.libfpvVersion.c_str());
    snprintf(o.title, sizeof o.title, "%s", m.title.c_str());
    uint32_t n = std::min<uint32_t>(info->struct_size, sizeof o);
    memcpy(info, &o, n);
    info->struct_size = n;
    return FPV_OK;
}

FPV_API fpv_result fpv_recording_get_marker(fpv_recording *r, uint32_t index, fpv_recording_marker *out) {
    REPLAY_LOCK();
    if (!r || !out) return setError(FPV_ERROR_INVALID_ARGUMENT, "a recording and out");
    const RecordingMeta &m = r->rec->meta();
    if (index >= m.markers.size()) return setError(FPV_ERROR_NOT_FOUND, "no marker %u", index);
    const rec::MarkerRec &k = m.markers[index];
    out->time = std::max(0.0, k.simTime - m.start);
    out->kind = k.kind;
    out->value = k.kind == FPV_MARKER_IMPACT ? L.conv.lenToHost(k.value) : k.value;
    return FPV_OK;
}

FPV_API fpv_result fpv_recording_delete(const char *path) {
    REPLAY_INIT();
    if (!path || !path[0]) return setError(FPV_ERROR_INVALID_ARGUMENT, "path is NULL");
    if (L.replay.playing && L.replay.rec->meta().path == path) stopReplay();
    L.recorder.flush();
    std::error_code ec;
    if (!fs::remove(pathFromUtf8(path), ec)) return setError(FPV_ERROR_NOT_FOUND, "cannot delete %s", path);
    removeBlackbox(path);
    L.recordingsChanges = 0xffffffffu;
    return FPV_OK;
}

FPV_API fpv_result fpv_recording_rename(const char *path, const char *title, char **outPath) {
    REPLAY_INIT();
    if (outPath) *outPath = nullptr;
    if (!path || !path[0]) return setError(FPV_ERROR_INVALID_ARGUMENT, "path is NULL");
    std::string error, to = renameRecording(path, title ? title : "", error);
    if (to.empty()) return setError(FPV_ERROR_NOT_FOUND, "cannot rename %s: %s", path, error.c_str());
    if (outPath) {
        *outPath = (char *)malloc(to.size() + 1);
        if (*outPath) memcpy(*outPath, to.c_str(), to.size() + 1);
    }
    return FPV_OK;
}

FPV_API void fpv_replay_options_defaults(fpv_replay_options *o) {
    if (!o) return;
    REPLAY_LOCK();
    memset(o, 0, sizeof *o);
    o->struct_size = sizeof *o;
    ReplayView v = replayView(nullptr);
    o->camera = (uint32_t)v.camera;
    L.replayOptionsCamera = v.cam.fileName;
    o->action_camera = L.replayOptionsCamera.c_str();
    o->stabilization = (uint32_t)v.mode;
    o->mount_uptilt_deg = v.uptiltRad * 180.0f / kPi;
    o->action_fov_deg = v.fovDeg;
    o->action_hard_mount = v.hardMount ? 1 : 0;
    o->action_shutter_deg = v.shutterDeg;
    put3(o->mount_offset, L.conv.dirToHost(v.mountOffset) * L.conv.unitsPerMeter());
}

FPV_API fpv_result fpv_replay_set_options(const fpv_replay_options *o) {
    REPLAY_INIT();
    if (!o || o->struct_size < sizeof(fpv_replay_options))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "options with struct_size set (fpv_replay_options_defaults)");
    ReplayView v = replayView(o);
    Settings &s = L.settings;
    if (v.camera != s.replayCamera) L.replay.freeValid = false;  // the free camera starts at the chase's
    s.replayCamera = v.camera;
    s.actionCamera = v.cam.fileName;
    s.stabilization = (int)v.mode;
    s.actionUptilt = v.uptiltRad * 180.0f / kPi;
    s.actionFov = std::fabs(v.fovDeg - v.cam.fov) < 0.05f ? -1.0f : v.fovDeg;
    s.actionHardMount = v.hardMount;
    s.actionShutter = v.shutterDeg;
    // one of the overlay's positions if it is one, else the game's own
    s.actionMount = -1;
    if (length(v.mountOffset - v.cam.mountOffset) < 1e-3f) s.actionMount = 0;
    for (int i = 1; i < kMountPositionCount && s.actionMount < 0; i++)
        if (length(v.mountOffset - mountPosition(i).offset) < 1e-3f) s.actionMount = i;
    s.actionOffset[0] = v.mountOffset.x, s.actionOffset[1] = v.mountOffset.y, s.actionOffset[2] = v.mountOffset.z;
    saveSettings();
    return FPV_OK;
}

FPV_API fpv_result fpv_replay_sample(fpv_recording *r, double time, const fpv_replay_options *o, fpv_frame *frame) {
    REPLAY_INIT();
    if (!r) return setError(FPV_ERROR_INVALID_ARGUMENT, "recording is NULL");
    if (!frame || frame->struct_size < offsetof(fpv_frame, channels))
        return setError(FPV_ERROR_ABI_MISMATCH, "set frame->struct_size = sizeof(fpv_frame)");
    if (o && o->struct_size < sizeof(fpv_replay_options))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "options with struct_size set (fpv_replay_options_defaults)");
    fpv_frame f;
    sampleReplay(*r->rec, std::isfinite(time) ? time : 0.0, replayView(o), false, 0, f);
    memcpy(frame, &f, std::min<size_t>(frame->struct_size, sizeof(f)));
    frame->struct_size = std::min<uint32_t>(frame->struct_size, sizeof(f));
    return FPV_OK;
}

FPV_API uint32_t fpv_replay_audio_read(fpv_recording *r, double time, float *out, uint32_t frames, uint32_t rate,
                                       uint32_t channels) {
    REPLAY_LOCK();
    if (!r || !out || !frames || rate < 8000 || rate > 192000 || channels < 1 || channels > 2 || !std::isfinite(time))
        return 0;
    if (!r->synth || rate != r->audioRate || channels != r->audioChannels || std::fabs(time - r->audioEnd) > 1e-4) {
        r->synth = std::make_unique<AudioSynth>();  // afresh: no echo of another moment
        r->synth->configure(rate, channels);
        r->audioRate = rate;
        r->audioChannels = channels;
    }
    AudioSynth &s = *r->synth;
    s.setVolume(L.settings.audioVolume, L.settings.beepVolume, L.settings.windNoiseVolume);
    const Recording &rec = *r->rec;
    // the recorded parameters (100 Hz) every 10 ms of the sound
    const uint32_t block = std::max<uint32_t>(1, rate / 100);
    uint32_t done = 0;
    while (done < frames) {
        double t = time + (double)done / rate;
        const rec::AudioRec *a = rec.audioAt(rec.simTime(t));
        if (a && t <= rec.duration()) s.setParams(a->p);
        else s.silence();
        uint32_t n = std::min(block, frames - done);
        s.read(out + (size_t)done * channels, n);
        done += n;
    }
    r->audioEnd = time + (double)frames / rate;
    return frames;
}

FPV_API uint32_t fpv_replay_host_data(fpv_recording *r, double time, uint32_t tag, void *buffer, uint32_t capacity) {
    REPLAY_LOCK();
    Recording *rec = r ? r->rec.get() : L.replay.playing ? L.replay.rec.get() : nullptr;
    if (!rec) return 0;
    double st = r ? rec->simTime(time) : rec->simTime(L.replay.time);
    const rec::HostRec *h = rec->hostAt(st, tag);
    if (!h) return 0;
    if (buffer && capacity) memcpy(buffer, h->data.data(), std::min<size_t>(capacity, h->data.size()));
    return (uint32_t)h->data.size();
}

FPV_API fpv_result fpv_replay_play(const char *path) {
    REPLAY_INIT();
    if (!L.droneExists) return setError(FPV_ERROR_NOT_FOUND, "a replay plays through fpv_drone_tick: create a drone first");
    if (replayLockedByCheats())
        return setError(FPV_ERROR_BUSY, "cheats are off: a replay can't pause a flight, disarm first");
    std::string error;
    std::shared_ptr<Recording> rec = openRecording(path, error);
    if (!rec) return setError(path ? FPV_ERROR_PARSE : FPV_ERROR_NOT_FOUND, "%s", error.c_str());
    startReplay(rec, false);
    return FPV_OK;
}

FPV_API fpv_result fpv_replay_ghost(const char *path) {
    REPLAY_INIT();
    if (!L.droneExists) return setError(FPV_ERROR_NOT_FOUND, "a ghost flies with the drone: create one first");
    std::string error;
    std::shared_ptr<Recording> rec = openRecording(path, error);
    if (!rec) return setError(path ? FPV_ERROR_PARSE : FPV_ERROR_NOT_FOUND, "%s", error.c_str());
    startReplay(rec, true);
    return FPV_OK;
}

FPV_API void fpv_replay_stop(void) {
    REPLAY_LOCK();
    stopReplay();
}

FPV_API fpv_result fpv_replay_get_state(fpv_replay_state *st) {
    REPLAY_LOCK();
    if (!st || st->struct_size < sizeof(fpv_replay_state))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "state with struct_size = sizeof(fpv_replay_state)");
    st->playing = L.replay.playing ? 1 : 0;
    st->paused = L.replay.paused ? 1 : 0;
    st->speed = L.replay.speed;
    st->time = L.replay.time;
    st->duration = L.replay.rec ? L.replay.rec->duration() : 0;
    st->ghost = L.replay.playing && L.replay.ghost ? 1 : 0;
    return FPV_OK;
}

FPV_API void fpv_replay_set_paused(int paused) {
    REPLAY_LOCK();
    if (!L.replay.playing) return;
    // playing on from the end starts it again
    if (!paused && L.replay.paused && L.replay.time >= L.replay.rec->duration()) {
        L.replay.time = 0;
        L.replay.lastSim = -1;
    }
    L.replay.paused = paused != 0;
}

FPV_API void fpv_replay_set_speed(float speed) {
    REPLAY_LOCK();
    if (std::isfinite(speed)) L.replay.speed = std::clamp(speed, 0.1f, 4.0f);
}

FPV_API void fpv_replay_seek(double time) {
    REPLAY_LOCK();
    if (!L.replay.playing || !std::isfinite(time)) return;
    L.replay.time = std::clamp(time, 0.0, L.replay.rec->duration());
    L.replay.lastSim = -1;  // no impacts from the jump
    if (!L.replay.ghost) L.chaseValid = false;
}

}  // extern "C"
