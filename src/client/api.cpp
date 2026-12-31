// libfpv - C API: init/terminate, world, drone, time, input, configuration.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iterator>
#include <sstream>

#include "config/bf_config.h"
#include "lib.h"
#include "nlohmann/json.hpp"
#include "util/embedded.h"
#include "util/fs.h"
#include "util/log.h"
#include "util/platform.h"
#include "web/web.h"
#include "world/drone_shape.h"

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace fpv {

void silenceAudio();  // api_present.cpp

Lib &lib() {
    // Never destroyed: internal threads may outlive static destruction.
    static Lib *instance = new Lib();
    return *instance;
}

// A plain buffer, never a thread_local with a destructor: with MinGW's
// emulated TLS, a thread's TLS storage is freed when it ends before its
// thread_locals' destructors run, and a std::string here would corrupt the
// game's heap when a thread that hit an error ends.
static thread_local char t_lastError[600];

fpv_result setError(fpv_result r, const char *fmt, ...) {
    char buf[512];
    va_list a;
    va_start(a, fmt);
    vsnprintf(buf, sizeof(buf), fmt, a);
    va_end(a);
    snprintf(t_lastError, sizeof(t_lastError), "%s: %s", fpv_result_string(r), buf);
    FPV_LOGD("%s", t_lastError);
    return r;
}

void clearError() { t_lastError[0] = '\0'; }

// libfpv's own control keys (flight profiles, Save flight) count only with a
// drone out, in its views: in the game's own camera (FPV_VIEW_PILOT) or
// with no drone, those keys are the character's.
static void syncOwnKeys() {
    Lib &L = lib();
    L.input.setOwnKeys(L.droneExists && L.view != FPV_VIEW_PILOT);
}

// --- settings ------------------------------------------------------------

// A flight profile's part of settings.json: the active one's at the top
// level, where versions before the profiles had it.
static void readFlight(const json &j, FlightSettings &s) {
    s.preset = j.value("preset", s.preset);
    s.audioVolume = std::clamp(j.value("audioVolume", s.audioVolume), 0.0f, 2.0f);
    s.beepVolume = std::clamp(j.value("beepVolume", s.beepVolume), 0.0f, 2.0f);
    s.windNoiseVolume = std::clamp(j.value("windNoiseVolume", s.windNoiseVolume), 0.0f, 2.0f);
    s.cameraUptilt = j.value("cameraUptilt", s.cameraUptilt);
    s.cameraFov = j.value("cameraFov", s.cameraFov);
    s.cameraFisheye = std::clamp(j.value("cameraFisheye", s.cameraFisheye), 0.0f, 1.0f);
    s.cameraRealLens = j.value("cameraRealLens", s.cameraRealLens);
    s.videoNoise = j.value("videoNoise", s.videoNoise);
    s.videoResolution = j.value("videoResolution", s.videoResolution);
    s.windEnabled = j.value("windEnabled", s.windEnabled);
    s.windStrength = std::clamp(j.value("windStrength", s.windStrength), 0.0f, 2.0f);
    s.batteryDrain = j.value("batteryDrain", s.batteryDrain);
    s.damage = j.value("damage", s.damage);
    s.rcLink = j.value("rcLink", s.rcLink);
    s.rcLinkMode = std::clamp(j.value("rcLinkMode", s.rcLinkMode), 0, FPV_RC_LINK_MODE_COUNT - 1);
    s.rcLinkMaxPowerMw = std::clamp(j.value("rcLinkMaxPowerMw", s.rcLinkMaxPowerMw), 10, 1000);
    s.rcLinkDynamic = j.value("rcLinkDynamic", s.rcLinkDynamic);
    s.keepPilotInRange = j.value("keepPilotInRange", s.keepPilotInRange);
    std::string hear = j.value("hearFrom", std::string("auto"));
    s.hearFrom = hear == "drone" ? HearFrom::Drone : hear == "pilot" ? HearFrom::Pilot : HearFrom::Auto;
}

static void writeFlight(json &j, const FlightSettings &s) {
    j["preset"] = s.preset;
    j["audioVolume"] = s.audioVolume;
    j["beepVolume"] = s.beepVolume;
    j["windNoiseVolume"] = s.windNoiseVolume;
    j["cameraUptilt"] = s.cameraUptilt;
    j["cameraFov"] = s.cameraFov;
    j["cameraFisheye"] = s.cameraFisheye;
    j["cameraRealLens"] = s.cameraRealLens;
    j["videoNoise"] = s.videoNoise;
    j["videoResolution"] = s.videoResolution;
    j["windEnabled"] = s.windEnabled;
    j["windStrength"] = s.windStrength;
    j["batteryDrain"] = s.batteryDrain;
    j["damage"] = s.damage;
    j["rcLink"] = s.rcLink;
    j["rcLinkMode"] = s.rcLinkMode;
    j["rcLinkMaxPowerMw"] = s.rcLinkMaxPowerMw;
    j["rcLinkDynamic"] = s.rcLinkDynamic;
    j["keepPilotInRange"] = s.keepPilotInRange;
    j["hearFrom"] = s.hearFrom == HearFrom::Drone ? "drone" : s.hearFrom == HearFrom::Pilot ? "pilot" : "auto";
}

static void readProfiles(const json &j, Settings &s) {
    std::vector<FlightProfile> all;
    size_t activeAt = 0;
    const uint32_t active = j.value("flightProfile", 1u);
    auto list = j.find("flightProfiles");
    if (list != j.end() && list->is_array()) {
        for (const json &e : *list) {
            FlightProfile p;
            try {
                p.id = e.value("id", 0u);
                p.name = e.value("name", std::string());
                readFlight(e, p.saved);
            } catch (const std::exception &) {
                continue;  // edited by hand: only this one is lost
            }
            if (p.name.size() >= kFlightProfileName) {
                size_t end = kFlightProfileName - 1;
                while (end > 0 && ((unsigned char)p.name[end] & 0xc0) == 0x80) end--;  // whole UTF-8 characters
                p.name.resize(end);
            }
            bool skip = p.id == 0 || p.id > 0xffff || p.name.empty() || all.size() >= kMaxFlightProfiles;
            for (const FlightProfile &o : all) skip |= o.id == p.id;
            if (skip) continue;
            if (p.id == active) activeAt = all.size();
            all.push_back(std::move(p));
        }
    }
    if (all.empty()) all.push_back(FlightProfile{});
    s.profiles = std::move(all);
    s.profile = activeAt;
}

void loadSettings() {
    Lib &L = lib();
    // Another start in this process: nothing comes along from the last data
    // folder, whatever this one's file leaves out (or if it has none). What
    // the game set before the first start stays, and the overlay's key does
    // always: the overlay must stay reachable with the one the game chose.
    if (L.everInitialized) {
        for (const auto &kv : L.settings.controlKeys) L.input.setControlKey(kv.first, -1);
        const int toggleKey = L.settings.overlayToggleKey;
        L.settings = Settings{};
        L.settings.overlayToggleKey = toggleKey;
    }
    std::string text;
    if (!readTextFile(pathFromUtf8(L.dataDir) / "settings.json", text)) return;
    try {
        json j = json::parse(text);
        Settings &s = L.settings;
        readFlight(j, s);
        readProfiles(j, s);
        s.overlayToggleKey = j.value("overlayToggleKey", s.overlayToggleKey);
        s.chaseSmoothing = j.value("chaseSmoothing", s.chaseSmoothing);
        // the overlay sliders' ranges (overlay.cpp tabCamera)
        s.chaseDistance = std::clamp(j.value("chaseDistance", s.chaseDistance), 0.5f, 6.0f);
        s.chaseHeight = std::clamp(j.value("chaseHeight", s.chaseHeight), 0.0f, 3.0f);
        s.chaseFollow = std::clamp(j.value("chaseFollow", s.chaseFollow), 1.0f, 30.0f);
        // "auto", "on" or "off"; older versions stored a bool (off by default)
        auto hover = j.find("keyboardHover");
        if (hover != j.end() && hover->is_string()) {
            std::string v = hover->get<std::string>();
            s.keyboardHover = v == "on" ? KeyboardHover::On : v == "off" ? KeyboardHover::Off : KeyboardHover::Auto;
        } else if (hover != j.end() && hover->is_boolean() && hover->get<bool>()) {
            s.keyboardHover = KeyboardHover::On;
        }
        s.keyboardThrottleExpo = std::clamp(j.value("keyboardThrottleExpo", s.keyboardThrottleExpo), 0.5f, 10.0f);
        s.keyboardYawExpo = std::clamp(j.value("keyboardYawExpo", s.keyboardYawExpo), 0.5f, 20.0f);
        s.gravityScales.clear();
        auto gravity = j.find("gravityScales");
        if (gravity != j.end()) {
            if (gravity->is_object())
                for (auto it = gravity->begin(); it != gravity->end(); ++it)
                    if (it.value().is_number())
                        s.gravityScales[it.key()] = std::clamp(it.value().get<float>(), kGravityScaleMin, kGravityScaleMax);
        } else {
            // 1.10 to 1.14 had one factor for every drone: they all keep it
            float all = std::clamp(j.value("gravityScale", 1.0f), kGravityScaleMin, kGravityScaleMax);
            if (all != 1.0f)
                for (const DronePreset &p : L.presets) s.gravityScales[p.fileName] = all;
        }
        s.bootLogoOnSpawn = j.value("bootLogoOnSpawn", s.bootLogoOnSpawn);
        s.cheats = j.value("cheats", s.cheats);
        s.pilotStandIn = j.value("pilotStandIn", s.pilotStandIn);
        s.pilotPose = j.value("pilotPose", s.pilotPose);
        s.standInDistance = j.value("standInDistance", s.standInDistance);
        s.standInReturnDistance = j.value("standInReturnDistance", s.standInReturnDistance);
        s.controlKeys.clear();
        auto keys = j.find("controlKeys");
        if (keys != j.end() && keys->is_object())
            for (auto it = keys->begin(); it != keys->end(); ++it)
                if (it.value().is_number_integer()) s.controlKeys[it.key()] = it.value().get<int>();
        s.hintsSeen.clear();
        auto hints = j.find("hintsSeen");
        if (hints != j.end() && hints->is_array())
            for (const auto &h : *hints)
                if (h.is_string()) s.hintsSeen.push_back(h.get<std::string>());
        s.recordFlights = j.value("recordFlights", s.recordFlights);
        s.recordMemoryMinutes = std::clamp(j.value("recordMemoryMinutes", s.recordMemoryMinutes), 1.0f, 30.0f);
        s.recordDiskMb = std::clamp(j.value("recordDiskMb", s.recordDiskMb), 20, 20000);
        s.replayCamera = std::clamp(j.value("replayCamera", s.replayCamera), 0, 2);
        if (s.replayCamera != FPV_CAMERA_FREE) s.replayCamera = FPV_CAMERA_FPV;  // 1 was the action camera
        s.freeCameraSpeed = std::clamp(j.value("freeCameraSpeed", s.freeCameraSpeed), 1.0f, 60.0f);
        s.freeMouse = std::clamp(j.value("freeMouse", s.freeMouse), 0.1f, 5.0f);
        s.kamikazeArmingDelay = std::clamp(j.value("kamikazeArmingDelay", s.kamikazeArmingDelay), 0.0f, 600.0f);
        s.kamikazeMinImpactSpeed = std::clamp(j.value("kamikazeMinImpactSpeed", s.kamikazeMinImpactSpeed), 0.1f, 30.0f);
        s.kamikazePayloadKg = j.value("kamikazePayloadKg", s.kamikazePayloadKg);
        s.kamikazePayloadDrop = j.value("kamikazePayloadDrop", s.kamikazePayloadDrop);
        s.kamikazeEndingDuration = std::clamp(j.value("kamikazeEndingDuration", s.kamikazeEndingDuration), 0.0f, 30.0f);
        s.kamikazeIgnitionDelay = std::clamp(j.value("kamikazeIgnitionDelay", s.kamikazeIgnitionDelay), 0.0f, 1.0f);
        // by name; absent or unknown = the host's default
        std::string view = j.value("kamikazeEndingView", std::string());
        s.kamikazeEndingView = view == "signal_lost" ? FPV_KAMIKAZE_VIEW_SIGNAL_LOST
                               : view == "cutscene"  ? FPV_KAMIKAZE_VIEW_CUTSCENE
                                                     : -1;
        std::string then = j.value("kamikazeEndingThen", std::string());
        s.kamikazeEndingThen = then == "respawn"   ? FPV_KAMIKAZE_THEN_RESPAWN
                               : then == "recall"  ? FPV_KAMIKAZE_THEN_RECALL
                               : then == "nothing" ? FPV_KAMIKAZE_THEN_NOTHING
                                                   : -1;
        s.kamikazeOsd = j.value("kamikazeOsd", s.kamikazeOsd);
        s.kamikazeInstalled.clear();
        auto bomb = j.find("kamikazeInstalled");
        if (bomb != j.end() && bomb->is_array())
            for (const auto &q : *bomb)
                if (q.is_string()) s.kamikazeInstalled.push_back(q.get<std::string>());
    } catch (const std::exception &e) {
        FPV_LOGW("settings.json ignored: %s", e.what());
    }
}

void saveSettings() {
    Lib &L = lib();
    if (L.dataDir.empty()) return;  // before the first init: nowhere to save yet
    const Settings &s = L.settings;
    json j = {{"version", 1},
              {"overlayToggleKey", s.overlayToggleKey},
              {"chaseSmoothing", s.chaseSmoothing},
              {"chaseDistance", s.chaseDistance},
              {"chaseHeight", s.chaseHeight},
              {"chaseFollow", s.chaseFollow},
              {"keyboardHover", s.keyboardHover == KeyboardHover::On    ? "on"
                                : s.keyboardHover == KeyboardHover::Off ? "off"
                                                                        : "auto"},
              {"keyboardThrottleExpo", s.keyboardThrottleExpo},
              {"keyboardYawExpo", s.keyboardYawExpo},
              {"bootLogoOnSpawn", s.bootLogoOnSpawn},
              {"cheats", s.cheats},
              {"pilotStandIn", s.pilotStandIn},
              {"pilotPose", s.pilotPose},
              {"standInDistance", s.standInDistance},
              {"standInReturnDistance", s.standInReturnDistance}};
    writeFlight(j, s);
    j["flightProfile"] = s.profiles[s.profile].id;
    json profiles = json::array();
    for (size_t i = 0; i < s.profiles.size(); i++) {
        json p = {{"id", s.profiles[i].id}, {"name", s.profiles[i].name}};
        if (i != s.profile) writeFlight(p, s.profiles[i].saved);  // the active one's are above
        profiles.push_back(std::move(p));
    }
    j["flightProfiles"] = std::move(profiles);
    if (!s.controlKeys.empty()) j["controlKeys"] = s.controlKeys;
    if (!s.gravityScales.empty()) j["gravityScales"] = s.gravityScales;
    if (!s.hintsSeen.empty()) j["hintsSeen"] = s.hintsSeen;
    j["recordFlights"] = s.recordFlights;
    j["recordMemoryMinutes"] = s.recordMemoryMinutes;
    j["recordDiskMb"] = s.recordDiskMb;
    j["replayCamera"] = s.replayCamera;
    j["freeCameraSpeed"] = s.freeCameraSpeed;
    j["freeMouse"] = s.freeMouse;
    j["kamikazeArmingDelay"] = s.kamikazeArmingDelay;
    j["kamikazeMinImpactSpeed"] = s.kamikazeMinImpactSpeed;
    j["kamikazePayloadKg"] = s.kamikazePayloadKg;
    j["kamikazePayloadDrop"] = s.kamikazePayloadDrop;
    j["kamikazeEndingDuration"] = s.kamikazeEndingDuration;
    j["kamikazeIgnitionDelay"] = s.kamikazeIgnitionDelay;
    static const char *const views[] = {"signal_lost", "cutscene"};
    static const char *const thens[] = {"respawn", "recall", "nothing"};
    if (s.kamikazeEndingView >= 0 && s.kamikazeEndingView < 2) j["kamikazeEndingView"] = views[s.kamikazeEndingView];
    if (s.kamikazeEndingThen >= 0 && s.kamikazeEndingThen < 3) j["kamikazeEndingThen"] = thens[s.kamikazeEndingThen];
    j["kamikazeOsd"] = s.kamikazeOsd;
    j["kamikazeInstalled"] = s.kamikazeInstalled;
    writeFileAtomic(pathFromUtf8(L.dataDir) / "settings.json", j.dump(2));
}

// --- presets ---------------------------------------------------------------

const DronePreset &currentPreset() {
    Lib &L = lib();
    if (L.presets.empty()) {  // before the first init
        static const DronePreset none;
        return none;
    }
    return L.presets[std::clamp(L.presetIndex, 0, (int)L.presets.size() - 1)];
}

OsdTarget currentOsdTarget() {
    OsdTarget t = presetOsdTarget(currentPreset());
    t.bomb = lib().kamikaze;
    return t;
}

int findPreset(const std::string &key) {
    Lib &L = lib();
    for (size_t i = 0; i < L.presets.size(); i++) {
        if (L.presets[i].fileName == key || L.presets[i].name == key) return (int)i;
    }
    // case-insensitive fallback
    auto low = [](std::string s) {
        for (char &c : s) c = (char)tolower((unsigned char)c);
        return s;
    };
    for (size_t i = 0; i < L.presets.size(); i++) {
        if (low(L.presets[i].fileName) == low(key) || low(L.presets[i].name) == low(key)) return (int)i;
    }
    return -1;
}

CliResult runCli(const std::string &script, std::string &output) { return lib().server->cli(script, output); }

// In a replay, the recorded quad's (its header).
static const RecordingMeta *replayOsd() {
    const Lib &L = lib();
    return L.replay.playing && L.replay.rec ? &L.replay.rec->meta() : nullptr;
}

int osdVisibleRows() {
    if (const RecordingMeta *m = replayOsd()) return m->osdRows;
    const DronePreset &p = currentPreset();
    if (presetOsdHd(p)) return p.vtx.osdRows;
    return presetNtsc(p) ? 13 : FPV_OSD_ROWS;
}

bool osdNtscLines() {
    if (const RecordingMeta *m = replayOsd()) return m->osdNtsc;
    const DronePreset &p = currentPreset();
    return !p.vtx.digital && p.camera.system == FPV_VIDEO_NTSC;
}

float osdAspect() {
    if (const RecordingMeta *m = replayOsd()) return m->osdAspect;
    const DronePreset &p = currentPreset();
    if (p.vtx.digital) return 4.0f / 3.0f;
    // as videoSpec(): the signal is shown at the display aspect, the OSD in it too
    float a = p.camera.displayAspect > 0.5f ? p.camera.displayAspect : p.camera.aspect;
    return a > 0.5f ? a : 4.0f / 3.0f;
}

// Betaflight's FPV camera angle (fpv_mix_degrees, the Configurator's "FPV
// Camera Angle", 0-90, used by FPV ANGLE MIX mode) follows libfpv's camera
// uptilt, whose slider goes to 70. Saved only when it differs.
void syncBetaflightCameraAngle() {
    Lib &L = lib();
    const DronePreset &p = currentPreset();
    float tilt = L.settings.cameraUptilt >= 0 ? L.settings.cameraUptilt : p.camera.uptiltDeg;
    int deg = std::clamp((int)std::lround(tilt), 0, 90);
    std::string out;
    if (L.server->cli("get fpv_mix_degrees\n", out) != CliResult::Ok) return;
    size_t at = out.find("fpv_mix_degrees = ");
    if (at != std::string::npos && std::atoi(out.c_str() + at + 18) == deg) return;
    L.server->cli("set fpv_mix_degrees = " + std::to_string(deg) + "\nsave noreboot\n", out);
}

fpv_result selectPreset(const std::string &key, bool applyToFlight) {
    Lib &L = lib();
    int idx = key.empty() ? L.presetIndex : findPreset(key);
    if (idx < 0) return setError(FPV_ERROR_NOT_FOUND, "no preset named \"%s\"", key.c_str());
    L.presetIndex = idx;
    L.settings.preset = L.presets[idx].fileName;
    saveSettings();
    if (applyToFlight) {
        L.server->setGravity(L.effGravity());  // the factor is per quad
        L.server->selectPreset(L.presets[idx]);
        syncBetaflightCameraAngle();  // the quad's own EEPROM
    }
    applyKamikazeSettings();  // the bomb is per quad
    return FPV_OK;
}

// The drones and components libfpv ships (assets/presets). Some are exports
// of SimITL's own presets (GPL-3.0), so split builds don't compile them in:
// they ship as files in libfpv-presets/ next to the library or in the libfpv
// runtime (docs/DECISIONS.md, D37 and D42), or LIBFPV_SHIPPED_PRESET_DIR.
struct ShippedFile {
    std::string path;  // relative, forward slashes
    std::string data;
};

static const std::vector<ShippedFile> &shippedPresets() {
    static const std::vector<ShippedFile> files = [] {
        std::vector<ShippedFile> out;
#if defined(LIBFPV_PRESETS_EXTERNAL)
        std::string dir = envUtf8("LIBFPV_SHIPPED_PRESET_DIR");
        if (dir.empty()) dir = splitBuildPath("libfpv-presets");
        fs::path root = pathFromUtf8(dir);
        std::error_code ec;
        for (fs::recursive_directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec)) {
            if (!it->is_regular_file(ec)) continue;
            std::string rel = pathToUtf8(it->path().lexically_relative(root));
            std::replace(rel.begin(), rel.end(), '\\', '/');
            bool preset = (rel.size() > 5 && rel.compare(rel.size() - 5, 5, ".json") == 0) ||
                          (rel.size() > 9 && rel.compare(rel.size() - 9, 9, ".diff.txt") == 0);
            if (!preset || rel.find('/') == std::string::npos) continue;  // not README.md or LICENSE.txt
            ShippedFile f{rel, std::string()};
            if (readTextFile(it->path(), f.data)) out.push_back(std::move(f));
        }
        std::sort(out.begin(), out.end(), [](const ShippedFile &a, const ShippedFile &b) { return a.path < b.path; });
        if (out.empty())
            FPV_LOGE("no shipped presets in %s (ship the libfpv-presets folder next to libfpv, or install the libfpv runtime)", dir.c_str());
#else
        for (size_t i = 0; i < kEmbeddedPresetsCount; i++)
            out.push_back({kEmbeddedPresets[i].path,
                           std::string((const char *)kEmbeddedPresets[i].data, kEmbeddedPresets[i].size)});
#endif
        return out;
    }();
    return files;
}

// Rewrites the shipped files a quad is made of (its JSON, Betaflight tune and
// components) from libfpv's copies. Returns false for a
// player's own quad, which libfpv has no copy of.
static bool restoreShippedPreset(const std::string &fileName) {
    Lib &L = lib();
    fs::path root = pathFromUtf8(L.presetDir);
    const std::vector<ShippedFile> &shipped = shippedPresets();
    auto find = [&](const std::string &path) -> const ShippedFile * {
        for (const ShippedFile &f : shipped)
            if (path == f.path) return &f;
        return nullptr;
    };
    auto restore = [&](const ShippedFile &f) {
        fs::path p = root / pathFromUtf8(f.path);
        std::error_code ec;
        fs::create_directories(p.parent_path(), ec);
        if (!writeFileAtomic(p, f.data)) FPV_LOGW("cannot restore %s", pathToUtf8(p).c_str());
    };
    const ShippedFile *quad = find("quad/" + fileName + ".json");
    if (!quad) return false;
    restore(*quad);
    if (const ShippedFile *diff = find("quad/" + fileName + ".diff.txt")) restore(*diff);
    json q = json::parse(quad->data, nullptr, false);
    // components are referenced by their "name" field or file stem
    for (const char *kind : {"motor", "propeller", "battery", "vtx", "camera"}) {
        if (!q.is_object() || !q.contains(kind)) continue;
        // the camera model sits in the quad's "camera" object
        const json &ref = std::string(kind) == "camera" && q[kind].is_object() ? q[kind].value("model", json()) : q[kind];
        if (!ref.is_string()) continue;
        std::string name = ref.get<std::string>(), dir = std::string(kind) + "/";
        for (const ShippedFile &f : shipped) {
            const std::string &path = f.path;
            if (path.rfind(dir, 0) != 0) continue;
            json c = json::parse(f.data, nullptr, false);
            std::string stem = pathToUtf8(pathFromUtf8(path).stem());
            if (stem == name || (c.is_object() && c.value("name", "") == name)) restore(f);
        }
    }
    return true;
}

// Re-reads the preset folder, keeping `fileName` selected if it still exists.
static void reloadPresets(const std::string &fileName) {
    Lib &L = lib();
    std::vector<std::string> errors;
    std::vector<DronePreset> presets = loadPresetDirectory(L.presetDir, errors);
    for (auto &e : errors) FPV_LOGW("preset ignored: %s", e.c_str());
    if (presets.empty()) presets.push_back(builtinDefaultPreset());
    L.presets = std::move(presets);
    int idx = findPreset(fileName);
    L.presetIndex = idx >= 0 ? idx : 0;
    L.settings.preset = currentPreset().fileName;
}

// Erases EEPROM files (with their upgrade markers) and flies the current
// preset on a fresh one with libfpv's first-run setup. `all` erases every
// quad's, otherwise only the current one's.
static void recreateEeprom(bool all) { lib().server->resetEeproms(all, currentPreset()); }

void applySimOptions() {
    Lib &L = lib();
    RcLinkConfig rc;
    rc.enabled = effRcLink();
    rc.mode = L.settings.rcLinkMode;
    rc.maxPowerMw = L.settings.rcLinkMaxPowerMw;
    rc.dynamicPower = L.settings.rcLinkDynamic;
    L.server->setSimOptions(effBatteryDrain(), effDamage(), rc);
    L.server->setBootLogoOnSpawn(L.settings.bootLogoOnSpawn);
}

// --- cheats ----------------------------------------------------------------------

bool cheatsLocked() {
    const Lib &L = lib();
    return (L.cheatsFlags & FPV_CHEATS_SUPPORTED) && !L.settings.cheats;
}
bool effBatteryDrain() { return cheatsLocked() || lib().settings.batteryDrain; }
bool effDamage() { return cheatsLocked() || lib().settings.damage; }
bool effRcLink() { return cheatsLocked() || lib().settings.rcLink; }
bool effWindEnabled() { return cheatsLocked() || lib().settings.windEnabled; }
float effWindStrength() { return cheatsLocked() ? 1.0f : lib().settings.windStrength; }
// The current drone's. Cheats off: 1x or more, never floatier than the game.
float effGravityScale() {
    const auto &scales = lib().settings.gravityScales;
    auto it = scales.find(currentPreset().fileName);
    float s = it != scales.end() ? it->second : 1.0f;
    return cheatsLocked() ? std::max(s, 1.0f) : s;
}
Vec3 Lib::effGravity() const { return gravity * effGravityScale(); }
bool effVideoNoise() { return cheatsLocked() || lib().settings.videoNoise; }
bool effVideoResolution() { return cheatsLocked() || lib().settings.videoResolution; }
bool effCollisionsOff() { return !cheatsLocked() && lib().collisionsOff; }
bool effKeepPilotInRange() { return !cheatsLocked() && lib().settings.keepPilotInRange; }

bool usesRealLens() {
    const Lib &L = lib();
    const uint32_t flags = L.config.flags;
    return L.settings.cameraRealLens && currentPreset().camera.lensFovYDeg > 0 && (flags & FPV_INIT_VIDEO_FEED) &&
           !(flags & FPV_INIT_NO_LENS_DISTORTION) && effVideoResolution();
}

float shownFovY() {
    const Lib &L = lib();
    const CameraSettings &c = currentPreset().camera;
    if (!usesRealLens()) return L.settings.cameraFov > 0 ? L.settings.cameraFov : c.fovYDeg;
    // where the picture's top edge samples the rendered image
    float r2 = 1 / (1 + c.aspect * c.aspect);
    float edge = (1 + c.lensK1 * r2 + c.lensK2 * r2 * r2) / (1 + c.lensK1 + c.lensK2);
    return std::atan(std::tan(c.lensFovYDeg * kPi / 360.0f) * edge) * 360.0f / kPi;
}

void applyCheats() {
    Lib &L = lib();
    if (!L.initialized) return;
    applySimOptions();
    applyCollisions();
    applyKamikazeSettings();  // FPV_CHEATS_BOMB_ALWAYS
    if (cheatsLocked()) {
        L.server->setPaused(false);  // no pause button with cheats off (the overlay hides the collision view)
    }
}

fpv_result resetCurrentPreset() {
    std::string fileName = currentPreset().fileName;
    if (restoreShippedPreset(fileName)) reloadPresets(fileName);
    recreateEeprom(false);
    FPV_LOGI("reset \"%s\" to libfpv's configuration", currentPreset().name.c_str());
    return FPV_OK;
}

static bool materializePresets(std::string &error, bool force = false);

fpv_result resetEverything() {
    Lib &L = lib();
    // the overlay must stay reachable with the key the game chose
    int toggleKey = L.settings.overlayToggleKey;
    L.settings = Settings{};
    L.settings.overlayToggleKey = toggleKey;
    for (const ControlDesc &c : L.input.controls()) L.input.setControlKey(c.name, -1);  // the game's keys again
    L.input.setKeyboardHover(L.settings.keyboardHover);
    L.input.setKeyboardThrottleExpo(L.settings.keyboardThrottleExpo);
    L.input.setKeyboardYawExpo(L.settings.keyboardYawExpo);
    L.input.forgetAllMappings();
    refreshControls();  // one flight profile again
    fpv_audio_set_volume(L.settings.audioVolume);

    std::string err;
    if (!materializePresets(err, true)) FPV_LOGW("presets: %s", err.c_str());
    reloadPresets("freestyler-5");  // the first-launch drone
    applyRecorderSettings();
    saveSettings();
    recreateEeprom(true);
    applySimOptions();
    applyKamikazeSettings();
    FPV_LOGI("reset every libfpv setting and drone to its defaults");
    return FPV_OK;
}

// --- data directory --------------------------------------------------------

static bool materializePresets(std::string &error, bool force) {
    Lib &L = lib();
    std::error_code ec;
    fs::path root = pathFromUtf8(L.presetDir);
    fs::create_directories(root, ec);
    // Shipped files are (re)written only when missing or when the shipped
    // version is newer; players' own files are never touched.
    std::string stamp;
    readTextFile(root / ".libfpv-version", stamp);
    bool upgrade = force || stamp != LIBFPV_VERSION_STRING;
    for (const ShippedFile &f : shippedPresets()) {
        fs::path p = root / pathFromUtf8(f.path);
        if (!upgrade && fs::exists(p, ec)) continue;
        fs::create_directories(p.parent_path(), ec);
        if (!writeFileAtomic(p, f.data)) {
            error = "cannot write " + pathToUtf8(p);
            return false;
        }
    }
    writeFileAtomic(root / ".libfpv-version", LIBFPV_VERSION_STRING);
    return true;
}

// --- exit handling -----------------------------------------------------------

static std::atomic<bool> g_exitHandlerInstalled{false};

static void shutdownForExit() {
    Lib &L = lib();
    std::unique_lock<std::recursive_mutex> lock(L.mutex, std::try_to_lock);
    if (!L.initialized) return;
    // Process exit with libfpv still running: stop our threads before
    // static destructors run, persist settings, never block for long.
    L.server->stopForExit();
    L.initialized = false;
}

// Threaded: the moves since the last tick are for this frame. The frame's
// time on the simulation's clock follows the host's frame_dt (scaled by the
// rate the simulation runs at against it), pulled slowly to the simulation's
// clock so they never drift apart.
void applySurfaceMoves(double frameDt, bool frame) {
    Lib &L = lib();
    double now = L.server->simTime();
    Lib::FrameClock &c = L.frameClock;
    bool paused = L.server->paused() || L.server->autoPaused();
    double before = c.stamp;  // the last frame's time: for moves made after its tick
    bool had = c.set && frame && !paused;
    if (!frame || !c.set || paused) {
        c.set = frame && !paused;
        c.stamp = now;
        c.history.clear();
    } else {
        c.host += frameDt;
        c.history.emplace_back(c.host, now);
        size_t drop = 0;
        while (c.history.size() - drop > 2 && c.host - c.history[drop].first > 1.0) drop++;
        c.history.erase(c.history.begin(), c.history.begin() + (std::ptrdiff_t)drop);
        double dh = c.host - c.history.front().first, ds = now - c.history.front().second;
        if (dh > 0.3) c.rate = std::clamp(ds / dh, 0.05, 20.0);
        c.stamp += c.rate * frameDt;
        double e = now - c.stamp;
        if (std::fabs(e) > 0.1) {
            c.stamp = now;
        } else {
            c.stamp += e * std::min(1.0, frameDt / 0.5);
        }
    }
    L.frameStamp = c.set ? c.stamp : now;
    if (L.pendingMoves.empty()) return;
    double lead = c.stamp - now, leadAlt = had ? before - now : lead;
    L.world.moveObjects(L.pendingMoves, now, lead, leadAlt);  // one lock for them all
    for (const auto &pm : L.pendingMoves) L.server->worldMoveObject(pm.first, pm.second, now, lead, leadAlt);
    L.pendingMoves.clear();
}

}  // namespace fpv

using namespace fpv;

// ============================================================================

extern "C" {

FPV_API uint32_t fpv_abi_version(void) { return LIBFPV_ABI_VERSION; }
FPV_API const char *fpv_version_string(void) { return LIBFPV_VERSION_STRING; }

FPV_API const char *fpv_result_string(fpv_result r) {
    switch (r) {
    case FPV_OK: return "FPV_OK";
    case FPV_ERROR_INVALID_ARGUMENT: return "FPV_ERROR_INVALID_ARGUMENT";
    case FPV_ERROR_NOT_INITIALIZED: return "FPV_ERROR_NOT_INITIALIZED";
    case FPV_ERROR_ALREADY_INITIALIZED: return "FPV_ERROR_ALREADY_INITIALIZED";
    case FPV_ERROR_DRONE_EXISTS: return "FPV_ERROR_DRONE_EXISTS";
    case FPV_ERROR_NOT_FOUND: return "FPV_ERROR_NOT_FOUND";
    case FPV_ERROR_IO: return "FPV_ERROR_IO";
    case FPV_ERROR_BUSY: return "FPV_ERROR_BUSY";
    case FPV_ERROR_ABI_MISMATCH: return "FPV_ERROR_ABI_MISMATCH";
    case FPV_ERROR_PARSE: return "FPV_ERROR_PARSE";
    case FPV_ERROR_TIMEOUT: return "FPV_ERROR_TIMEOUT";
    case FPV_ERROR_INTERNAL: return "FPV_ERROR_INTERNAL";
    case FPV_ERROR_NOT_ENABLED: return "FPV_ERROR_NOT_ENABLED";
    }
    return "FPV_ERROR_UNKNOWN";
}

FPV_API const char *fpv_last_error(void) { return t_lastError; }

FPV_API void fpv_free(void *ptr) { free(ptr); }

static char *dupString(const std::string &s) {
    char *p = (char *)malloc(s.size() + 1);
    if (p) memcpy(p, s.c_str(), s.size() + 1);
    return p;
}

FPV_API fpv_coord_system fpv_coords_preset(fpv_coords_preset_id preset, float upm) {
    fpv_coord_system c{};
    c.units_per_meter = upm > 0 ? upm : 1.0f;
    switch (preset) {
    case FPV_COORDS_Y_UP_LEFT_HANDED:
        c.right = FPV_AXIS_POS_X; c.up = FPV_AXIS_POS_Y; c.forward = FPV_AXIS_POS_Z;
        break;
    case FPV_COORDS_Z_UP_LEFT_HANDED:
        c.right = FPV_AXIS_POS_Y; c.up = FPV_AXIS_POS_Z; c.forward = FPV_AXIS_POS_X;
        break;
    case FPV_COORDS_Z_UP_RIGHT_HANDED:
        c.right = FPV_AXIS_NEG_Y; c.up = FPV_AXIS_POS_Z; c.forward = FPV_AXIS_POS_X;
        break;
    case FPV_COORDS_Y_UP_RIGHT_HANDED:
    default:
        c.right = FPV_AXIS_POS_X; c.up = FPV_AXIS_POS_Y; c.forward = FPV_AXIS_NEG_Z;
        break;
    }
    return c;
}

// fpv_shared_data_dir's folder, "" when there is none
static std::string sharedDataDir() {
    std::string dir = envUtf8("LIBFPV_DATA_DIR");
#if !defined(__EMSCRIPTEN__)
    if (dir.empty() && !userConfigDir().empty()) dir = pathToUtf8(pathFromUtf8(userConfigDir()) / "libfpv");
#endif
    return dir;
}

FPV_API fpv_result fpv_shared_data_dir(char *out, uint32_t outSize) {
    std::string dir = sharedDataDir();
#if defined(__EMSCRIPTEN__)
    if (dir.empty()) return setError(FPV_ERROR_NOT_FOUND, "no shared data folder in a browser: use FPV_WEB_DATA_DIR");
#endif
    if (dir.empty()) return setError(FPV_ERROR_NOT_FOUND, "no home folder for the shared data folder");
    if (!out || outSize < dir.size() + 1)
        return setError(FPV_ERROR_INVALID_ARGUMENT, "out_size %u is too small, %u bytes needed", outSize,
                        uint32_t(dir.size() + 1));
    memcpy(out, dir.c_str(), dir.size() + 1);
    return FPV_OK;
}

FPV_API void fpv_global_config_defaults(fpv_global_config *c) {
    if (!c) return;
    memset(c, 0, sizeof(*c));
    c->struct_size = sizeof(*c);
    c->coords = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1.0f);
    c->log_level = FPV_LOG_INFO;
    c->configurator_port = 5761;
    c->timing = FPV_TIMING_THREAD;
    c->sim_rate_hz = 1000.0f;
    c->auto_pause_seconds = 0.5f;
}

FPV_API int fpv_is_initialized(void) { return lib().initialized ? 1 : 0; }

FPV_API fpv_result fpv_global_init(const fpv_global_config *cfgIn) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    clearError();
    if (L.initialized) return setError(FPV_ERROR_ALREADY_INITIALIZED, "fpv_global_init called twice");
    if (!cfgIn) return setError(FPV_ERROR_INVALID_ARGUMENT, "config is NULL");
    if (cfgIn->struct_size < offsetof(fpv_global_config, flags) + sizeof(uint32_t))
        return setError(FPV_ERROR_ABI_MISMATCH, "fpv_global_config.struct_size %u is too small (use fpv_global_config_defaults)",
                        cfgIn->struct_size);
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    memcpy(&cfg, cfgIn, std::min<size_t>(sizeof(cfg), cfgIn->struct_size));
    cfg.struct_size = sizeof(cfg);
    if (!cfg.data_dir || !cfg.data_dir[0]) return setError(FPV_ERROR_INVALID_ARGUMENT, "data_dir is required");
    if (!L.conv.setup(cfg.coords.right, cfg.coords.up, cfg.coords.forward, cfg.coords.units_per_meter))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "coords: right/up/forward must name three different axes and units_per_meter > 0");
    if (cfg.sim_rate_hz <= 0) cfg.sim_rate_hz = 1000.0f;
    if (cfg.configurator_port <= 0) cfg.configurator_port = 5761;
#if defined(__EMSCRIPTEN__) || (defined(__vita__) && !defined(LIBFPV_CONFIGURATOR_ON_DEMAND))
    // a web page cannot accept connections, and a PS Vita build without the
    // on-demand port has no server
    cfg.flags |= FPV_INIT_NO_CONFIGURATOR;
#endif
#if defined(__vita__)
    // no video feed: the console's GPU cannot run the analog noise and the
    // camera's resolution (docs/VITA.md); fpv_frame.video_feed.flags stay 0
    cfg.flags &= ~(uint32_t)FPV_INIT_VIDEO_FEED;
#endif

    logSetSink((LogSink)cfg.log, cfg.log_user, (LogLevel)std::clamp((int)cfg.log_level, 0, 3));
#if defined(__EMSCRIPTEN__)
    {
        char *kept = libfpv_web_data_dir();
        std::string dir = cfg.data_dir, keptDir = kept;
        free(kept);
        if (!keptDir.empty() && dir != keptDir && dir.rfind(keptDir + "/", 0) != 0)
            FPV_LOGW("data_dir \"%s\" is not inside \"%s\", the folder this browser keeps: settings will be lost "
                     "on reload (pass FPV_WEB_DATA_DIR, or set Module.libfpvDataDir)",
                     cfg.data_dir, keptDir.c_str());
    }
#endif

    // The data dir and host strings are only valid during this call.
    L.dataDir = cfg.data_dir;
    cfg.data_dir = nullptr;
    L.hostName = cfg.host_name ? cfg.host_name : "";
    L.hostBuild = cfg.host_build ? cfg.host_build : "";
    L.hostUrl = cfg.host_url ? cfg.host_url : "";
    L.hostTitle = cfg.host_title ? cfg.host_title : "";
    cfg.host_name = cfg.host_build = cfg.host_url = cfg.host_title = nullptr;
    L.config = cfg;
    L.kamikaze = (cfg.flags & FPV_INIT_KAMIKAZE) != 0;
    L.kamikazePromote = !L.kamikaze && (cfg.flags & FPV_INIT_KAMIKAZE_PROMOTE) != 0;
    L.input.setBombSwitches(L.kamikaze);
    if (!L.kamikaze) {  // an earlier init in this process may have had it
        L.bombSwitchSetup = false;
        L.cheatsFlags &= ~(uint32_t)FPV_CHEATS_BOMB_ALWAYS;
        L.input.setBombSwitchesRequired(false);
    }
    // a new session: the hints count from nothing, and the goggles have not
    // come off yet (pilotViewUsed), whatever an earlier init in this process saw
    L.hints = {};
    fs::path root = pathFromUtf8(L.dataDir);
    std::error_code ec;
    fs::create_directories(root, ec);
    if (!fs::is_directory(root, ec)) return setError(FPV_ERROR_IO, "cannot create data_dir \"%s\"", L.dataDir.c_str());
    L.presetDir = pathToUtf8(root / "presets");
    L.eepromDir = pathToUtf8(root / "eeprom");
    fs::create_directories(pathFromUtf8(L.eepromDir), ec);

    pinLibraryInMemory();

    std::string err;
    if (!materializePresets(err)) FPV_LOGW("presets: %s", err.c_str());
    std::vector<std::string> errors;
    L.presets = loadPresetDirectory(L.presetDir, errors);
    for (auto &e : errors) FPV_LOGW("preset ignored: %s", e.c_str());
    if (L.presets.empty()) L.presets.push_back(builtinDefaultPreset());
    loadSettings();
    for (auto &kv : L.settings.controlKeys) L.input.setControlKey(kv.first, kv.second);
    L.input.setKeyboardHover(L.settings.keyboardHover);
    L.input.setKeyboardThrottleExpo(L.settings.keyboardThrottleExpo);
    L.input.setKeyboardYawExpo(L.settings.keyboardYawExpo);
    L.presetIndex = 0;
    if (!L.settings.preset.empty()) {
        int idx = findPreset(L.settings.preset);
        if (idx >= 0) L.presetIndex = idx;
    } else {
        int idx = findPreset("freestyler-5");
        if (idx >= 0) L.presetIndex = idx;
    }

    // The simulation server: Betaflight is initialised once per process and
    // survives terminate. The simulation options go first, so the first
    // steps already have them.
    L.world.setMaterial(0, Material{});
    L.server->worldSetMaterial(0, Material{});
    // a new server process has no home yet
    L.home.sentSet = false;
    L.server->setHome(false, {});
    L.linkPilot = {};
    applyHome();
    L.collisionsOff = L.osdEditing = false;
    applyCollisions();
    applySimOptions();
    applyKamikazeSettings();
    ServerConfig sc;
    sc.eepromDir = L.eepromDir;
    sc.preset = currentPreset();
    sc.defaultDiff = L.defaultDiff;
    sc.configurator = !(cfg.flags & FPV_INIT_NO_CONFIGURATOR);
    sc.configuratorPort = cfg.configurator_port;
    sc.threaded = cfg.timing == FPV_TIMING_THREAD;
    sc.simRateHz = cfg.sim_rate_hz;
    sc.kamikaze = L.kamikaze;
    sc.autoPauseSeconds = (cfg.flags & FPV_INIT_NO_AUTO_PAUSE) ? 0.0f : cfg.auto_pause_seconds;
    L.input.setDataDir(L.dataDir);
    std::string serverError;
    if (!L.server->start(sc, serverError)) {
#if defined(LIBFPV_SPLIT_PROCESS)
        // the overlay keeps rendering, to tell the player (Overlay::runtimeNotice)
        L.runtimeMissing = remoteServerRuntimeMissing();
#endif
        return setError(FPV_ERROR_IO, "the simulation server did not start: %s", serverError.c_str());
    }
    L.runtimeMissing = false;
    L.armingFlagNames = L.server->armingDisableFlagNames();
    syncBetaflightCameraAngle();  // settings.json may have changed since the EEPROM was saved

    if (!(cfg.flags & FPV_INIT_NO_DEVICE_INPUT)) {
        std::string inputErr;
        if (!L.server->startInput(inputErr)) FPV_LOGW("radio/gamepad input unavailable: %s", inputErr.c_str());
    }

    if (!g_exitHandlerInstalled.exchange(true)) installExitHandler(&shutdownForExit);

    L.pendingMoves.clear();
    L.frameClock = {};
    L.manualClockSet = false;
    applyRecorderSettings();
    refreshControls();  // libfpv's own "Save flight" with the game's
    // Time on sticks: in the shared data folder, whatever folder the game
    // gave, so every libfpv game adds to the same file (the game's own
    // folder where there is no shared one: a browser)
    {
        std::string dir = sharedDataDir();
        if (dir.empty()) dir = L.dataDir;
        std::string key = !L.hostName.empty() ? L.hostName : !L.hostTitle.empty() ? L.hostTitle : "libfpv";
        std::string title = !L.hostTitle.empty() ? L.hostTitle : !L.hostName.empty() ? L.hostName : "libfpv";
        L.timeOnSticks.configure(pathToUtf8(pathFromUtf8(dir) / "time_on_sticks.json"), key, title);
    }
    L.initialized = true;
    L.everInitialized = true;
    FPV_LOGI("libfpv %s ready (preset \"%s\", %s timing, configurator %s)", LIBFPV_VERSION_STRING,
             currentPreset().name.c_str(), sc.threaded ? "threaded" : "manual",
             !sc.configurator                     ? "off"
             : L.server->configuratorLan().available ? "opened from the overlay"
                                                     : ("ws://localhost:" + std::to_string(L.server->configurator().port)).c_str());
    return FPV_OK;
}

FPV_API void fpv_global_terminate(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!L.initialized) return;
    stopReplay();
    L.recorder.endFlight();  // a flight still going is saved
    L.recorder.flush();
    L.timeOnSticks.flush();  // a flight still going is counted
    L.server->stop();
    L.droneExists = false;
    syncOwnKeys();
    L.drone.magic = 0;
    saveSettings();
    L.initialized = false;
    FPV_LOGI("libfpv terminated (Betaflight state kept for a later fpv_global_init)");
    logStopThread();  // the simulation's last lines, and no log thread left running
    logSetSink(nullptr, nullptr, LogLevel::Error);
}

// --- world ---------------------------------------------------------------------

#define REQUIRE_INIT()                                                                 \
    Lib &L = lib();                                                                    \
    std::lock_guard<std::recursive_mutex> lock_(L.mutex);                              \
    if (!L.initialized) return setError(FPV_ERROR_NOT_INITIALIZED, "call fpv_global_init first")

static bool meshToTriangles(const fpv_mesh &m, const Vec3 &scale, bool toInternal, std::vector<Triangle> &out) {
    if (!m.positions || m.vertex_count == 0) return m.triangle_count == 0;
    uint32_t stride = m.vertex_stride ? m.vertex_stride : 12;
    const uint8_t *base = (const uint8_t *)m.positions;
    auto vtx = [&](uint32_t i) {
        const float *p = (const float *)(base + (size_t)i * stride);
        Vec3 h{p[0] * scale.x, p[1] * scale.y, p[2] * scale.z};
        return toInternal ? lib().conv.posToInternal(h) : h;
    };
    out.reserve(out.size() + m.triangle_count);
    for (uint32_t t = 0; t < m.triangle_count; t++) {
        uint32_t i0, i1, i2;
        if (m.indices) {
            i0 = m.indices[t * 3];
            i1 = m.indices[t * 3 + 1];
            i2 = m.indices[t * 3 + 2];
        } else {
            i0 = t * 3;
            i1 = t * 3 + 1;
            i2 = t * 3 + 2;
        }
        if (i0 >= m.vertex_count || i1 >= m.vertex_count || i2 >= m.vertex_count) return false;
        Triangle tri{vtx(i0), vtx(i1), vtx(i2), m.materials ? m.materials[t] : m.material};
        out.push_back(tri);
    }
    return true;
}

FPV_API fpv_result fpv_material_set(uint8_t id, const fpv_material *m) {
    REQUIRE_INIT();
    if (!m) return setError(FPV_ERROR_INVALID_ARGUMENT, "material is NULL");
    Material mat;
    mat.restitution = std::clamp(m->restitution, 0.0f, 1.0f);
    mat.friction = std::max(0.0f, m->friction);
    mat.flags = m->flags;
    L.world.setMaterial(id, mat);
    L.server->worldSetMaterial(id, mat);
    return FPV_OK;
}

FPV_API fpv_result fpv_static_surfaces_load(const fpv_mesh *meshes, uint32_t count) {
    REQUIRE_INIT();
    if (!meshes && count) return setError(FPV_ERROR_INVALID_ARGUMENT, "meshes is NULL");
    std::vector<Triangle> tris;
    for (uint32_t i = 0; i < count; i++) {
        if (!meshToTriangles(meshes[i], {1, 1, 1}, true, tris))
            return setError(FPV_ERROR_INVALID_ARGUMENT, "mesh %u: index out of range or no positions", i);
    }
    size_t n = tris.size();
    double t0 = wallSeconds();
    L.server->worldLoadStatic(tris);
    L.world.loadStatic(std::move(tris));
    FPV_LOGI("static collision: %lu triangles (%.0f ms)", (unsigned long)n, (wallSeconds() - t0) * 1000.0);
    return FPV_OK;
}

FPV_API fpv_result fpv_static_surfaces_clear(void) {
    REQUIRE_INIT();
    L.world.loadStatic({});
    L.server->worldLoadStatic({});
    return FPV_OK;
}

static RigidTransform toInternalTransform(const fpv_transform &t) {
    Lib &L = lib();
    Quat q{t.rotation[0], t.rotation[1], t.rotation[2], t.rotation[3]};
    if (qdot(q, q) < 1e-12f) q = Quat{};
    return {L.conv.posToInternal({t.position[0], t.position[1], t.position[2]}), L.conv.rotToInternal(q)};
}

static Vec3 scaleOf(const fpv_transform *t) {
    if (!t) return {1, 1, 1};
    Vec3 s{t->scale[0], t->scale[1], t->scale[2]};
    for (int i = 0; i < 3; i++)
        if (s[i] == 0) s[i] = 1;
    return s;
}

FPV_API fpv_result fpv_surface_object_create(const fpv_mesh *mesh, const fpv_transform *t, uint32_t *outId) {
    REQUIRE_INIT();
    if (!mesh || !outId) return setError(FPV_ERROR_INVALID_ARGUMENT, "mesh and out_object_id are required");
    // Object space: scale is baked in, then converted to internal axes and metres.
    std::vector<Triangle> tris;
    if (!meshToTriangles(*mesh, scaleOf(t), true, tris))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "mesh: index out of range or no positions");
    fpv_transform ident{};
    ident.rotation[3] = 1;
    RigidTransform xf = toInternalTransform(t ? *t : ident);
    double now = L.server->simTime();
    *outId = L.world.createObject(tris, xf, now);
    L.server->worldCreateObject(*outId, tris, xf, now);
    return FPV_OK;
}

FPV_API fpv_result fpv_surface_object_move(uint32_t id, const fpv_transform *t) {
    REQUIRE_INIT();
    if (!t) return setError(FPV_ERROR_INVALID_ARGUMENT, "transform is NULL");
    RigidTransform xf = toInternalTransform(*t);
    if (!L.server->threaded() || L.droneExists) {
        // for the end of the coming fpv_step or the frame of the coming
        // fpv_drone_tick (Lib::pendingMoves)
        if (!L.world.hasObject(id)) return setError(FPV_ERROR_NOT_FOUND, "no surface object %u", id);
        for (auto &pm : L.pendingMoves)
            if (pm.first == id) {
                pm.second = xf;
                return FPV_OK;
            }
        L.pendingMoves.emplace_back(id, xf);
        return FPV_OK;
    }
    double now = L.server->simTime();
    if (!L.world.moveObject(id, xf, now)) return setError(FPV_ERROR_NOT_FOUND, "no surface object %u", id);
    L.server->worldMoveObject(id, xf, now, 0.0, 0.0);
    return FPV_OK;
}

FPV_API fpv_result fpv_surface_object_delete(uint32_t id) {
    REQUIRE_INIT();
    if (!L.world.deleteObject(id)) return setError(FPV_ERROR_NOT_FOUND, "no surface object %u", id);
    L.pendingMoves.erase(std::remove_if(L.pendingMoves.begin(), L.pendingMoves.end(),
                                        [&](const auto &pm) { return pm.first == id; }),
                         L.pendingMoves.end());
    L.server->worldDeleteObject(id);
    return FPV_OK;
}

// Collision planes around a drone placed at `at` (internal units, the
// frame's bottom as fpv_drone_create and fpv_drone_reset take it). Cast
// before the server spawns or moves it there: with libfpv-server the planes
// are a message, and the drone must not step without them.
// How far above the frame's bottom the server puts the drone's centre.
static float centreAbove() {
    static std::vector<ShapeSphere> shape;  // under lib().mutex; not thread_local (see t_lastError)
    buildDroneShape(currentPreset(), shape);
    float rest = 0;
    for (const ShapeSphere &sp : shape) rest = std::max(rest, sp.radius - sp.local.y);
    return rest + kSpawnClearance;
}

static void proxiesAt(Vec3 at, Quat rot) {
    // From the drone's centre, where the server puts it (SimServer::spawn):
    // `at` is usually the host's ground hit itself, and rays from on the
    // ground hit it at distance 0 from both sides in a two-sided line test
    // (as some games do), often with no normal. Their planes face the rays, ceilings
    // through the ground point among them, and push the drone into the
    // ground before its first tick (seen in an integration on 1.1.5).
    FlightSnapshot s;
    s.active = true;
    s.pos = at + rotate(rot, Vec3{0, centreAbove(), 0});
    s.rot = rot;
    refreshRaycastProxies(s);
}

// After the server placed the drone at `at`: fpv_drone_tick keeps the planes
// cast there until the snapshots show the drone stepped.
static void notePlaced(Vec3 at, Quat rot) {
    Lib &L = lib();
    FlightSnapshot prev, cur;
    double prevWall, curWall;
    L.server->snapshots(prev, prevWall, cur, curWall);
    L.placedPos = at;
    L.placedRot = rot;
    L.placedSnapTime = cur.simTime;
}

}  // extern "C"

namespace fpv {
Vec3 bottomUnder(Vec3 centre, Quat rot) { return centre - rotate(rot, Vec3{0, centreAbove(), 0}); }

void planesAround(Vec3 bottom, Quat rot) { proxiesAt(bottom, rot); }

// The raycast's planes around the drone as it is now.
static void planesNow() {
    Lib &L = lib();
    FlightSnapshot prev, cur;
    double prevWall, curWall;
    L.server->snapshots(prev, prevWall, cur, curWall);
    if (cur.simTime == L.placedSnapTime)
        proxiesAt(L.placedPos, L.placedRot);  // not stepped since it was placed
    else
        refreshRaycastProxies(cur);
}

void applyCollisions() {
    Lib &L = lib();
    const bool on = !effCollisionsOff();
    if (on == L.collisionsOn) return;
    L.collisionsOn = on;
    // the planes are from where the drone was at the last switch
    L.world.setProxyPlanes({});
    L.server->worldSetProxyPlanes({}, {});
    // new ones first: the drone may be falling already
    if (on && L.droneExists && L.hasHostRaycast()) planesNow();
    L.world.setEnabled(on);
    L.server->worldSetEnabled(on);
}

void placeDrone(Vec3 pos, Quat rot) {
    Lib &L = lib();
    // the host's hits around the old spot are gone: the planes around the
    // new one, before the drone steps there
    if (L.hasHostRaycast()) {
        proxiesAt(pos, rot);
    } else {
        L.world.setProxyPlanes({});
        L.server->worldSetProxyPlanes({}, {});
    }
    L.server->reset(pos, rot);
    notePlaced(pos, rot);
    L.chaseValid = false;
    L.windProbe.reset();
}
}  // namespace fpv

extern "C" {

static void setRaycast(fpv_raycast_fn cb, fpv_raycast_ex_fn cbEx, void *user) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.raycast = cb;
    L.raycastEx = cbEx;
    L.raycastUser = user;
    if (!cb && !cbEx) {
        L.world.setProxyPlanes({});
        if (L.server) L.server->worldSetProxyPlanes({}, {});
    } else if (L.droneExists) {
        // the planes now, not at the next fpv_drone_tick: the drone may
        // already be falling
        planesNow();
    }
}

FPV_API void fpv_world_set_raycast_callback(fpv_raycast_fn cb, void *user) { setRaycast(cb, nullptr, user); }

FPV_API void fpv_world_set_raycast_callback_ex(fpv_raycast_ex_fn cb, void *user) { setRaycast(nullptr, cb, user); }

// --- drone -----------------------------------------------------------------

#define REQUIRE_DRONE(d)                                                                  \
    REQUIRE_INIT();                                                                       \
    if (!(d) || (d) != &L.drone || !L.droneExists)                                        \
        return setError(FPV_ERROR_INVALID_ARGUMENT, "invalid or deleted drone handle")

FPV_API void fpv_drone_desc_defaults(fpv_drone_desc *d) {
    if (!d) return;
    memset(d, 0, sizeof(*d));
    d->struct_size = sizeof(*d);
    d->rotation[3] = 1.0f;
}

FPV_API fpv_result fpv_drone_create(const fpv_drone_desc *descIn, fpv_drone **out) {
    REQUIRE_INIT();
    if (!out) return setError(FPV_ERROR_INVALID_ARGUMENT, "out_drone is NULL");
    *out = nullptr;
    if (L.droneExists)
        return setError(FPV_ERROR_DRONE_EXISTS,
                        "only one drone can exist per process (Betaflight is a singleton); delete the existing one first");
    fpv_drone_desc desc;
    fpv_drone_desc_defaults(&desc);
    if (descIn) memcpy(&desc, descIn, std::min<size_t>(sizeof(desc), descIn->struct_size ? descIn->struct_size : sizeof(desc)));
    if (desc.preset && desc.preset[0]) {
        fpv_result r = selectPreset(desc.preset, false);
        if (r != FPV_OK) return r;
    }
    Quat rotH{desc.rotation[0], desc.rotation[1], desc.rotation[2], desc.rotation[3]};
    if (qdot(rotH, rotH) < 1e-12f) rotH = Quat{};
    Vec3 pos = L.conv.posToInternal({desc.position[0], desc.position[1], desc.position[2]});
    Quat rot = L.conv.rotToInternal(rotH);
    Vec3 pilotH{desc.pilot_position[0], desc.pilot_position[1], desc.pilot_position[2]};
    Vec3 pilot = length2(pilotH) > 0 ? L.conv.posToInternal(pilotH) : pos;
    // the ground under the new drone before it steps: the first
    // fpv_drone_tick can come late (the host sets up its camera, the game
    // hitches), and a drone that falls through meanwhile never finds the
    // ground again. From where its centre goes, a few cm above the spawn
    // point (proxiesAt); the rays reach at least 2 m.
    proxiesAt(pos, rot);
    L.server->setGravity(L.effGravity());  // this quad's factor from its first step
    L.server->spawn(currentPreset(), pos, rot, pilot);
    syncBetaflightCameraAngle();  // the spawn may have switched to another quad's EEPROM
    notePlaced(pos, rot);
    L.droneExists = true;
    syncOwnKeys();
    L.pilotPos = pilot;
    L.linkPilot = {};
    L.home.wasArmed = false;
    applyHome();
    L.spawnPos = pos;
    L.spawnRot = rot;
    L.groundHold.active = false;
    L.beforeReplay = {};
    L.windProbe.reset();  // the air around the last drone is not this one's
    L.drone.magic = 0xF9D0u;
    L.chaseValid = false;
    L.server->heartbeat();
    *out = &L.drone;
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_delete(fpv_drone *d) {
    REQUIRE_DRONE(d);
    if (L.server->threaded()) applySurfaceMoves(0.0, false);  // no more ticks to wait for
    stopReplay();
    L.recorder.endFlight();
    L.server->despawn();
    L.droneExists = false;
    syncOwnKeys();
    L.linkPilot = {};
    L.home.wasArmed = false;
    applyHome();
    L.groundHold.active = false;
    L.beforeReplay = {};
    // the synth would otherwise keep the last frame's sound (a beeper on, the motors) for good
    silenceAudio();
    L.drone.magic = 0;
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_reset(fpv_drone *d, const float position[3], const float rotation[4]) {
    REQUIRE_DRONE(d);
    if (!position) return setError(FPV_ERROR_INVALID_ARGUMENT, "position is NULL");
    Vec3 pos = L.conv.posToInternal({position[0], position[1], position[2]});
    Quat rot;
    if (rotation) {
        rot = L.conv.rotToInternal({rotation[0], rotation[1], rotation[2], rotation[3]});
    } else {
        // keep the current heading, upright
        FlightSnapshot prev, cur;
        double prevWall, curWall;
        L.server->snapshots(prev, prevWall, cur, curWall);
        Vec3 fwd = rotate(cur.rot, {0, 0, 1});
        fwd.y = 0;
        rot = lookRotation(length2(fwd) > 1e-6f ? fwd : Vec3{0, 0, 1}, {0, 1, 0});
    }
    // a reset by the game (or a second Respawn) ends a ground hold, and the
    // one a replay playing now would start: the drone is somewhere else now.
    // The overlay's Respawn starts one right after.
    L.groundHold.active = false;
    L.beforeReplay.ground = false;
    placeDrone(pos, rot);
    resetLinkPilot();
    L.recorder.marker(FPV_MARKER_RESPAWN, 0);
    if (L.replay.playing && L.replay.ghost) {
        L.replay.time = 0;  // a new attempt: the ghost starts again with it
        L.replay.paused = false;
    }
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_repair(fpv_drone *d) {
    REQUIRE_DRONE(d);
    L.server->repair();
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_replace_props(fpv_drone *d) {
    REQUIRE_DRONE(d);
    L.server->replaceProps();
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_damage_props(fpv_drone *d, int32_t motor, float amount) {
    REQUIRE_DRONE(d);
    if (motor < -1 || motor > 3 || !std::isfinite(amount))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "motor_index -1..3 and a finite amount");
    float a = std::clamp(amount, 0.0f, 1.0f);
    L.server->damageProps(motor, a);
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_set_pilot_position(fpv_drone *d, const float position[3]) {
    REQUIRE_DRONE(d);
    if (!position) return setError(FPV_ERROR_INVALID_ARGUMENT, "position is NULL");
    Vec3 p = L.conv.posToInternal({position[0], position[1], position[2]});
    if (!finite(p)) return setError(FPV_ERROR_INVALID_ARGUMENT, "pilot position is not finite");
    L.pilotPos = p;
    if (!L.linkPilot.away) L.server->setPilotPosition(p);
    applyHome();
    return FPV_OK;
}

FPV_API void fpv_set_view(fpv_view view) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    int v = view >= FPV_VIEW_FPV && view <= FPV_VIEW_PILOT ? (int)view : FPV_VIEW_FPV;
    // the pilot view hint: the whole round of views and back to FPV
    Lib::HintTimers &h = L.hints;
    if (v == FPV_VIEW_PILOT) h.pilotViewUsed = true;
    if (v != L.view) {
        if (v != FPV_VIEW_FPV) {
            h.viewsSince |= 1u << v;
            h.backInFpv = -1;
        } else {
            const uint32_t round = (1u << FPV_VIEW_CHASE) | (1u << FPV_VIEW_LOS);
            if ((h.viewsSince & round) == round) h.backInFpv = 0;
            h.viewsSince = 0;
        }
    }
    L.view = v;
    syncOwnKeys();
}

// --- simulation options and the pilot ---------------------------------------------

FPV_API void fpv_sim_set_options(uint32_t options) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.settings.batteryDrain = !(options & FPV_SIM_NO_BATTERY_DRAIN);
    L.settings.damage = !(options & FPV_SIM_NO_DAMAGE);
    applySimOptions();
    if (L.initialized) saveSettings();
}

FPV_API uint32_t fpv_sim_get_options(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    return (L.settings.batteryDrain ? 0u : (uint32_t)FPV_SIM_NO_BATTERY_DRAIN) |
           (L.settings.damage ? 0u : (uint32_t)FPV_SIM_NO_DAMAGE);
}

// --- the RC link (D36) -------------------------------------------------------------

FPV_API void fpv_rc_link_config_defaults(fpv_rc_link_config *c) {
    if (!c) return;
    std::memset(c, 0, sizeof(*c));
    c->struct_size = sizeof(*c);
    c->enabled = 1;
    c->mode = FPV_RC_LINK_2G4_500HZ;
    c->max_power_mw = 1000;
    c->dynamic_power = 1;
}

FPV_API fpv_result fpv_rc_link_set_config(const fpv_rc_link_config *c) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!c || c->struct_size < sizeof(fpv_rc_link_config))
        return setError(FPV_ERROR_ABI_MISMATCH, "set config->struct_size = sizeof(fpv_rc_link_config)");
    if (c->mode >= FPV_RC_LINK_MODE_COUNT) return setError(FPV_ERROR_INVALID_ARGUMENT, "unknown RC link mode %u", c->mode);
    L.settings.rcLink = c->enabled != 0;
    L.settings.rcLinkMode = (int)c->mode;
    L.settings.rcLinkMaxPowerMw = std::clamp((int)std::min<uint32_t>(c->max_power_mw, 1000), 10, 1000);
    L.settings.rcLinkDynamic = c->dynamic_power != 0;
    applySimOptions();
    if (L.initialized) saveSettings();
    return FPV_OK;
}

FPV_API fpv_result fpv_rc_link_get_config(fpv_rc_link_config *c) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!c || c->struct_size < sizeof(fpv_rc_link_config))
        return setError(FPV_ERROR_ABI_MISMATCH, "set config->struct_size = sizeof(fpv_rc_link_config)");
    c->enabled = L.settings.rcLink ? 1 : 0;
    c->mode = (uint32_t)L.settings.rcLinkMode;
    c->max_power_mw = (uint32_t)kRcPowerLevels[rcPowerLevel(L.settings.rcLinkMaxPowerMw)];
    c->dynamic_power = L.settings.rcLinkDynamic ? 1 : 0;
    return FPV_OK;
}

FPV_API fpv_result fpv_rc_link_get_state(fpv_rc_link_state *st) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (!st || st->struct_size < sizeof(fpv_rc_link_state))
        return setError(FPV_ERROR_ABI_MISMATCH, "set state->struct_size = sizeof(fpv_rc_link_state)");
    FlightSnapshot prev, cur;
    double prevWall, curWall;
    L.server->snapshots(prev, prevWall, cur, curWall);
    const RcLinkStatus &r = cur.rcLink;
    const RcLinkMode &m = rcLinkMode(L.settings.rcLinkMode);
    st->enabled = cur.rcLinkOn ? 1 : 0;
    st->connected = r.connected ? 1 : 0;
    st->link_quality = r.lq;
    st->rssi_dbm = r.rssiDbm;
    st->snr_db = r.snrDb;
    st->tx_power_mw = (float)r.txPowerMw;
    st->sensitivity_dbm = m.sensitivityDbm;
    st->packet_rate_hz = m.rateHz;
    return FPV_OK;
}

// --- cheats ----------------------------------------------------------------------

FPV_API fpv_result fpv_cheats_set_support(uint32_t flags) {
    REQUIRE_INIT();
    uint32_t known = FPV_CHEATS_SUPPORTED;
    if (L.kamikaze) known |= FPV_CHEATS_BOMB_ALWAYS;
    L.cheatsFlags = flags & known;
    applyCheats();
    FPV_LOGI("cheats: %s by the game, %s", (L.cheatsFlags & FPV_CHEATS_SUPPORTED) ? "supported" : "not supported",
             cheatsLocked() ? "off (the flight is locked to the real thing)" : "on");
    return FPV_OK;
}

FPV_API int fpv_cheats_enabled(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    return cheatsLocked() ? 0 : 1;
}

FPV_API fpv_result fpv_cheats_set_enabled(int enabled) {
    REQUIRE_INIT();
    L.settings.cheats = enabled != 0;
    applyCheats();
    saveSettings();
    return FPV_OK;
}

FPV_API fpv_result fpv_pilot_set_support(uint32_t features, float standIn, float standInReturn) {
    REQUIRE_INIT();
    L.pilotFeatures = features & (FPV_PILOT_STAND_IN | FPV_PILOT_POSE);
    float start = std::isfinite(standIn) && standIn > 0 ? L.conv.lenToInternal(standIn) : 20.0f;
    float stop = std::isfinite(standInReturn) && standInReturn > 0 ? L.conv.lenToInternal(standInReturn) : 10.0f;
    L.pilotStandInDefault = start;
    L.pilotReturnDefault = std::min(stop, start);
    return FPV_OK;
}

FPV_API fpv_result fpv_pilot_get_config(fpv_pilot_config *c) {
    REQUIRE_INIT();
    if (!c || c->struct_size < offsetof(fpv_pilot_config, stand_in_distance))
        return setError(FPV_ERROR_ABI_MISMATCH, "set config->struct_size = sizeof(fpv_pilot_config)");
    fpv_pilot_config out{};
    out.struct_size = std::min<uint32_t>(c->struct_size, sizeof(out));
    if (L.settings.pilotStandIn) out.features |= L.pilotFeatures & FPV_PILOT_STAND_IN;
    if (L.settings.pilotPose) out.features |= L.pilotFeatures & FPV_PILOT_POSE;
    float start = L.settings.standInDistance > 0 ? L.settings.standInDistance : L.pilotStandInDefault;
    float stop = L.settings.standInReturnDistance > 0 ? L.settings.standInReturnDistance : L.pilotReturnDefault;
    out.stand_in_distance = L.conv.lenToHost(start);
    out.stand_in_return_distance = L.conv.lenToHost(std::min(stop, start));
    memcpy(c, &out, out.struct_size);
    return FPV_OK;
}

FPV_API fpv_result fpv_drone_push(fpv_drone *d, const float velocity[3], int replace) {
    REQUIRE_DRONE(d);
    if (!velocity) return setError(FPV_ERROR_INVALID_ARGUMENT, "velocity is NULL");
    Vec3 v = L.conv.dirToInternal({velocity[0], velocity[1], velocity[2]}) / L.conv.unitsPerMeter();
    if (!finite(v)) return setError(FPV_ERROR_INVALID_ARGUMENT, "velocity is not finite");
    L.server->push(v, replace != 0);
    return FPV_OK;
}

FPV_API fpv_result fpv_world_set_gravity(const float gravity[3]) {
    REQUIRE_INIT();
    Vec3 g{0, -9.81f, 0};
    if (gravity) {
        g = L.conv.dirToInternal({gravity[0], gravity[1], gravity[2]}) / L.conv.unitsPerMeter();
        if (!finite(g)) return setError(FPV_ERROR_INVALID_ARGUMENT, "gravity is not finite");
    }
    L.gravity = g;
    L.server->setGravity(L.effGravity());
    return FPV_OK;
}

FPV_API void fpv_cargo_defaults(fpv_cargo *c) {
    if (!c) return;
    std::memset(c, 0, sizeof(*c));
    c->struct_size = sizeof(*c);
}

FPV_API fpv_result fpv_drone_set_cargo(fpv_drone *d, const fpv_cargo *in) {
    REQUIRE_DRONE(d);
    Cargo cargo;
    if (in) {
        if (in->struct_size < offsetof(fpv_cargo, radius) + sizeof(float))
            return setError(FPV_ERROR_ABI_MISMATCH, "set cargo->struct_size = sizeof(fpv_cargo)");
        if (!std::isfinite(in->mass) || in->mass < 0 || in->mass > 50)
            return setError(FPV_ERROR_INVALID_ARGUMENT, "cargo mass must be 0..50 kg");
        Vec3 off = L.conv.dirToInternal({in->offset[0], in->offset[1], in->offset[2]}) / L.conv.unitsPerMeter();
        float r = L.conv.lenToInternal(in->radius);
        if (!finite(off) || !std::isfinite(r) || r < 0 || r > 5 || length(off) > 10)
            return setError(FPV_ERROR_INVALID_ARGUMENT, "cargo offset within 10 m and radius 0..5 m");
        cargo.mass = in->mass;
        cargo.offset = off;
        cargo.radius = r;
        if (in->struct_size >= offsetof(fpv_cargo, line_length) + sizeof(float)) {
            float line = L.conv.lenToInternal(in->line_length);
            if (!std::isfinite(line) || line < 0 || line > 10)
                return setError(FPV_ERROR_INVALID_ARGUMENT, "cargo line_length must be 0..10 m");
            cargo.line = line;
        }
    }
    L.server->setCargo(cargo);
    return FPV_OK;
}

FPV_API fpv_result fpv_portals_set(const fpv_portal_link *links, uint32_t count) {
    REQUIRE_INIT();
    if (count && !links) return setError(FPV_ERROR_INVALID_ARGUMENT, "links is NULL");
    if (count > FPV_MAX_PORTAL_LINKS) return setError(FPV_ERROR_INVALID_ARGUMENT, "at most FPV_MAX_PORTAL_LINKS links");
    std::vector<PortalLink> out;
    auto conv = [&](const fpv_portal &h, Portal &p) {
        p.pos = L.conv.posToInternal({h.position[0], h.position[1], h.position[2]});
        Quat q{h.rotation[0], h.rotation[1], h.rotation[2], h.rotation[3]};
        if (!(qdot(q, q) > 1e-12f)) return false;
        p.rot = normalize(L.conv.rotToInternal(q));
        p.halfWidth = L.conv.lenToInternal(h.half_width);
        p.halfHeight = L.conv.lenToInternal(h.half_height);
        return finite(p.pos) && p.halfWidth > 0 && p.halfHeight > 0 && std::isfinite(p.halfWidth) &&
               std::isfinite(p.halfHeight);
    };
    for (uint32_t i = 0; i < count; i++) {
        PortalLink link;
        if (!conv(links[i].a, link.a) || !conv(links[i].b, link.b))
            return setError(FPV_ERROR_INVALID_ARGUMENT, "portal link %u: a rotation, a position and positive sizes", i);
        out.push_back(link);
    }
    L.server->setPortals(out);
    L.portals = std::move(out);
    return FPV_OK;
}

FPV_API fpv_result fpv_controls_set(const fpv_control_desc *controls, uint32_t count) {
    REQUIRE_INIT();
    if (count && !controls) return setError(FPV_ERROR_INVALID_ARGUMENT, "controls is NULL");
    std::vector<ControlDesc> out;
    if (count) {
        uint32_t stride = controls[0].struct_size;
        if (stride < offsetof(fpv_control_desc, gamepad_button) + sizeof(int32_t))
            return setError(FPV_ERROR_ABI_MISMATCH, "set struct_size = sizeof(fpv_control_desc) in every control");
        const char *base = reinterpret_cast<const char *>(controls);
        for (uint32_t i = 0; i < count; i++) {
            const fpv_control_desc &c = *reinterpret_cast<const fpv_control_desc *>(base + (size_t)i * stride);
            if (!c.id || !c.name || !c.name[0])
                return setError(FPV_ERROR_INVALID_ARGUMENT, "control %u: a non-zero id and a name", i);
            if (c.id == kSaveFlightControl || (c.id & 0xffff0000u) == kFlightProfileControl || std::strncmp(c.name, "libfpv.", 7) == 0)
                return setError(FPV_ERROR_INVALID_ARGUMENT, "control %u: id %u and names starting with \"libfpv.\" are libfpv's own", i, c.id);
            for (const ControlDesc &o : out)
                if (o.id == c.id || o.name == c.name)
                    return setError(FPV_ERROR_INVALID_ARGUMENT, "control %u: id and name must be unique", i);
            ControlDesc d;
            d.id = c.id;
            d.name = c.name;
            d.label = c.label && c.label[0] ? c.label : c.name;
            d.kind = c.kind == FPV_CONTROL_SWITCH ? ControlKind::Switch
                     : c.kind == FPV_CONTROL_HOLD ? ControlKind::Hold
                                                  : ControlKind::Instant;
            d.key = c.key > 0 && c.key < 512 ? c.key : 0;
            d.padButton = c.gamepad_button;
            out.push_back(d);
        }
    }
    applyControls(out);
    return FPV_OK;
}

FPV_API int fpv_control_poll(uint32_t id, uint32_t *presses) {
    Lib &L = lib();
    uint32_t p = 0;
    bool on = L.input.pollControl(id, p);
    if (presses) *presses = p;
    return on ? 1 : 0;
}

FPV_API fpv_result fpv_drone_set_preset(fpv_drone *d, const char *preset) {
    REQUIRE_DRONE(d);
    if (!preset) return setError(FPV_ERROR_INVALID_ARGUMENT, "preset is NULL");
    return selectPreset(preset, true);
}

// --- GPS -------------------------------------------------------------------------

FPV_API fpv_result fpv_gps_set_home(const float position[3]) {
    REQUIRE_INIT();
    if (!position) {
        L.home.set = false;
        L.home.wasArmed = false;  // from the next arming point
        applyHome();
        return FPV_OK;
    }
    Vec3 home = L.conv.posToInternal({position[0], position[1], position[2]});
    if (!finite(home)) return setError(FPV_ERROR_INVALID_ARGUMENT, "home position is not finite");
    L.home.set = true;
    L.home.pos = home;
    applyHome();
    return FPV_OK;
}

// --- wind ------------------------------------------------------------------------

FPV_API void fpv_wind_defaults(fpv_wind *wind) {
    if (!wind) return;
    std::memset(wind, 0, sizeof(*wind));
    wind->struct_size = sizeof(*wind);
    wind->turbulence = -1.0f;
}

FPV_API fpv_result fpv_wind_set(const fpv_wind *wind) {
    REQUIRE_INIT();
    if (!wind) {
        L.windSet = false;
        L.windAmbient = WindAmbient{};
        return FPV_OK;
    }
    if (wind->struct_size < sizeof(fpv_wind)) return setError(FPV_ERROR_ABI_MISMATCH, "set wind->struct_size = sizeof(fpv_wind)");
    Vec3 v = L.conv.dirToInternal({wind->velocity[0], wind->velocity[1], wind->velocity[2]}) / L.conv.unitsPerMeter();
    if (!finite(v) || !std::isfinite(wind->reference_height) || !std::isfinite(wind->turbulence))
        return setError(FPV_ERROR_INVALID_ARGUMENT, "wind values are not finite");
    WindAmbient a;
    a.velocity = v;
    a.refHeight = wind->reference_height > 0 ? L.conv.lenToInternal(wind->reference_height) : 10.0f;
    a.turbulence = wind->turbulence < 0 ? -1.0f : std::min(wind->turbulence, 1.0f);
    a.noShelter = (wind->flags & FPV_WIND_NO_SHELTER) != 0;
    a.enclosed = (wind->flags & FPV_WIND_ENCLOSED) != 0;
    L.windAmbient = a;
    L.windSet = true;
    return FPV_OK;
}

FPV_API fpv_result fpv_wind_set_sources(const fpv_wind_source *sources, uint32_t count) {
    REQUIRE_INIT();
    if (count && !sources) return setError(FPV_ERROR_INVALID_ARGUMENT, "sources is NULL");
    L.windSources.clear();
    for (uint32_t i = 0; i < count && L.windSources.size() < (size_t)kMaxWindSources; i++) {
        const fpv_wind_source &h = sources[i];
        WindSource w;
        w.pos = L.conv.posToInternal({h.position[0], h.position[1], h.position[2]});
        w.dir = normalize(L.conv.dirToInternal({h.direction[0], h.direction[1], h.direction[2]}), {0, -1, 0});
        w.speed = L.conv.lenToInternal(h.speed);
        w.radius = L.conv.lenToInternal(h.radius);
        w.type = h.type == FPV_WIND_SOURCE_JET ? WindSource::Jet : WindSource::Rotor;
        if (!finite(w.pos) || !finite(w.dir) || !(w.speed >= 0) || !(w.radius > 0) || !std::isfinite(w.speed))
            continue;  // skipped, not fatal: one bad source must not stop the rest
        L.windSources.push_back(w);
    }
    return FPV_OK;
}

FPV_API fpv_result fpv_wind_add_blast(const float position[3], float radius) {
    REQUIRE_INIT();
    if (!position) return setError(FPV_ERROR_INVALID_ARGUMENT, "position is NULL");
    Vec3 p = L.conv.posToInternal({position[0], position[1], position[2]});
    float r = L.conv.lenToInternal(radius);
    if (!finite(p) || !(r > 0) || !std::isfinite(r)) return setError(FPV_ERROR_INVALID_ARGUMENT, "invalid blast");
    if (effWindEnabled()) L.server->addBlast(p, r);
    return FPV_OK;
}

// --- time ------------------------------------------------------------------------

FPV_API void fpv_set_paused(int p) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    // a replay holds the simulation: the game's pause applies after it
    if (L.replay.playing) L.replay.simPaused = p != 0;
    else L.server->setPaused(p != 0);
}
FPV_API int fpv_is_paused(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (L.replay.playing) return L.replay.simPaused ? 1 : 0;
    return L.server->paused() || L.server->autoPaused();
}
FPV_API void fpv_set_time_scale(float s) {
    if (std::isfinite(s)) lib().server->setTimeScale(std::clamp(s, 0.05f, 4.0f));
}

FPV_API fpv_result fpv_step(float seconds) {
    REQUIRE_INIT();
    if (L.server->threaded())
        return setError(FPV_ERROR_INVALID_ARGUMENT, "fpv_step requires timing = FPV_TIMING_MANUAL");
    if (!(seconds >= 0) || seconds > 60) return setError(FPV_ERROR_INVALID_ARGUMENT, "seconds must be 0..60");
    double now = L.server->simTime();
    // resynced only when the clocks drift apart (a reinit, a pause), not for
    // the sub-step remainder
    if (!L.manualClockSet || std::fabs(L.manualClock + L.manualOffset - now) > 0.002) {
        L.manualOffset = now - L.manualClock;
        L.manualClockSet = true;
    }
    // the end of this step, or (moved after the last step) its start
    double leadAlt = L.manualClock + L.manualOffset - now;
    L.manualClock += seconds;
    if (!L.pendingMoves.empty()) {
        double lead = L.manualClock + L.manualOffset - now;
        L.world.moveObjects(L.pendingMoves, now, lead, leadAlt);  // one lock for them all
        for (const auto &pm : L.pendingMoves) L.server->worldMoveObject(pm.first, pm.second, now, lead, leadAlt);
        L.pendingMoves.clear();
    }
    L.server->stepManual(seconds);
    return FPV_OK;
}

// --- input -------------------------------------------------------------------------

FPV_API fpv_result fpv_input_get_status(fpv_input_status *s) {
    if (!s) return setError(FPV_ERROR_INVALID_ARGUMENT, "status is NULL");
    InputStatus st = lib().input.status();
    uint32_t size = s->struct_size;
    fpv_input_status out{};
    out.struct_size = sizeof(out);
    out.source = (fpv_input_source)st.source;
    snprintf(out.device_name, sizeof(out.device_name), "%s", st.deviceName.c_str());
    out.needs_setup = st.needsSetup;
    out.device_count = st.deviceCount;
    memcpy(s, &out, std::min<size_t>(size ? size : sizeof(out), sizeof(out)));
    return FPV_OK;
}

FPV_API void fpv_input_set_channels(const float *ch, uint32_t count) {
    if (!ch) return;
    lib().input.setHostChannels(ch, count, wallSeconds());
}

FPV_API void fpv_input_clear_channels(void) { lib().input.clearHostChannels(); }

// --- configuration -------------------------------------------------------------

FPV_API fpv_result fpv_cli_exec(const char *commands, char **outOutput) {
    REQUIRE_INIT();
    if (outOutput) *outOutput = nullptr;
    if (!commands) return setError(FPV_ERROR_INVALID_ARGUMENT, "commands is NULL");
    CliFilterResult f = filterCliCommands(commands, currentOsdTarget());
    std::string output;
    for (auto &r : f.refused) output += "# refused: " + r + "\n";
    std::string cliOut;
    CliResult rc = f.script.empty() ? CliResult::Ok : runCli(f.script, cliOut);
    output += cliOut;
    if (outOutput) *outOutput = dupString(output);
    if (rc == CliResult::Busy) return setError(FPV_ERROR_BUSY, "the Betaflight Configurator is using the CLI");
    if (rc != CliResult::Ok) return setError(FPV_ERROR_INTERNAL, "CLI session failed");
    return FPV_OK;
}

FPV_API fpv_result fpv_betaflight_debug(int16_t outValues[8]) {
    REQUIRE_INIT();
    if (!outValues) return setError(FPV_ERROR_INVALID_ARGUMENT, "out_values is NULL");
    std::vector<int16_t> v = L.server->debugValues();
    for (size_t i = 0; i < 8; i++) outValues[i] = i < v.size() ? v[i] : 0;
    return FPV_OK;
}

FPV_API fpv_result fpv_import_betaflight_diff(const char *diff, char **outReport) {
    REQUIRE_INIT();
    if (outReport) *outReport = nullptr;
    if (!diff) return setError(FPV_ERROR_INVALID_ARGUMENT, "diff_text is NULL");
    DiffImport imp = buildDiffImport(diff, currentOsdTarget());
    if (imp.applied.empty() && imp.skipped.empty())
        return setError(FPV_ERROR_PARSE, "no Betaflight CLI lines found (expected the output of `diff all`)");
    if (L.droneExists) {
        FlightSnapshot prev, cur;
        double prevWall, curWall;
        L.server->snapshots(prev, prevWall, cur, curWall);
        if (cur.armed) return setError(FPV_ERROR_BUSY, "disarm before importing a configuration");
    }
    std::string cliOut;
    CliResult rc = runCli(imp.script, cliOut);
    if (rc == CliResult::Busy) return setError(FPV_ERROR_BUSY, "the Betaflight Configurator is using the CLI");
    L.server->finishImport(currentPreset());
    std::string report = formatImportReport(imp, cliOut);
    FPV_LOGI("imported Betaflight diff: %lu applied, %lu skipped", (unsigned long)imp.applied.size(),
             (unsigned long)imp.skipped.size());
    if (outReport) *outReport = dupString(report);
    return rc == CliResult::Ok ? FPV_OK : setError(FPV_ERROR_INTERNAL, "CLI session failed");
}

FPV_API void fpv_set_default_betaflight_diff(const char *diff) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    L.defaultDiff = diff ? diff : "";
    L.server->setDefaultDiff(L.defaultDiff);
}

FPV_API uint32_t fpv_preset_count(void) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    return L.initialized ? (uint32_t)L.presets.size() : 0;
}

FPV_API const char *fpv_preset_name(uint32_t i) {
    Lib &L = lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    return (L.initialized && i < L.presets.size()) ? L.presets[i].name.c_str() : nullptr;
}

FPV_API const char *fpv_preset_directory(void) {
    Lib &L = lib();
    return L.initialized ? L.presetDir.c_str() : nullptr;
}

FPV_API fpv_result fpv_configurator_get_info(fpv_configurator_info *info) {
    REQUIRE_INIT();
    if (!info) return setError(FPV_ERROR_INVALID_ARGUMENT, "info is NULL");
    fpv_configurator_info out{};
    out.struct_size = sizeof(out);
    out.enabled = !(L.config.flags & FPV_INIT_NO_CONFIGURATOR);
    ConfiguratorStatus st = L.server->configurator();
    out.port = st.port;
    out.client_count = st.clientCount;
    ConfiguratorLan lan = L.server->configuratorLan();
    if (!lan.available) {
        snprintf(out.url, sizeof(out.url), "ws://localhost:%d", out.port);
    } else if (lan.open) {
        // opened from the overlay, on the local network
        snprintf(out.url, sizeof(out.url), "ws://%s:%d", lan.host.empty() ? "?" : lan.host.c_str(), out.port);
    }  // else closed: no address yet
    uint32_t size = info->struct_size ? info->struct_size : sizeof(out);
    memcpy(info, &out, std::min<size_t>(size, sizeof(out)));
    return FPV_OK;
}

}  // extern "C"
