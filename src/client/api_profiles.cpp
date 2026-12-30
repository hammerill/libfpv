// libfpv - flight profiles (D68): the drone, the simulation options, the
// camera and the sound, switched together. The active profile is the current
// settings, live; the others wait in Settings::profiles.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <algorithm>

#include "lib.h"
#include "overlay/overlay.h"
#include "util/log.h"

namespace fpv {

static bool droneArmed() {
    Lib &L = lib();
    if (!L.droneExists) return false;
    FlightSnapshot prev, cur;
    double prevWall, curWall;
    L.server->snapshots(prev, prevWall, cur, curWall);
    return cur.armed;
}

// The preset of a profile's drone; the current one if its file is gone.
static int profilePreset(const FlightProfile &p) {
    int i = findPreset(p.saved.preset);
    return i >= 0 ? i : lib().presetIndex;
}

std::string flightProfileBlocked(size_t index) {
    Lib &L = lib();
    if (index == L.settings.profile) return "";
    if (cheatsLocked() && L.droneExists) return "Flight profiles are locked while a drone is out: cheats are off.";
    if (profilePreset(L.settings.profiles[index]) != L.presetIndex && droneArmed())
        return "Disarm before switching drones.";
    return "";
}

bool switchFlightProfile(size_t index, std::string &note) {
    Lib &L = lib();
    Settings &s = L.settings;
    note.clear();
    if (index >= s.profiles.size()) return false;
    if (index == s.profile) return true;
    note = flightProfileBlocked(index);
    if (!note.empty()) return false;

    FlightSettings &live = s;
    live.preset = currentPreset().fileName;
    s.profiles[s.profile].saved = live;
    const FlightProfile &to = s.profiles[index];
    const int preset = profilePreset(to);
    if (findPreset(to.saved.preset) < 0) note = "Its drone \"" + to.saved.preset + "\" is gone: the current one stays.";
    live = to.saved;
    live.preset = L.presets[preset].fileName;
    s.profile = index;

    if (preset != L.presetIndex) selectPreset(live.preset, true);
    applySimOptions();
    fpv_audio_set_volume(live.audioVolume);  // sends all three
    L.cameraAnglePending = true;             // fpv_drone_tick, once disarmed
    saveSettings();
    FPV_LOGI("flight profile \"%s\"", to.name.c_str());
    return true;
}

void addFlightProfile(const std::string &name) {
    Settings &s = lib().settings;
    if (s.profiles.size() >= kMaxFlightProfiles || name.empty()) return;
    FlightSettings &live = s;
    live.preset = currentPreset().fileName;
    s.profiles[s.profile].saved = live;
    FlightProfile p;
    for (const FlightProfile &o : s.profiles) p.id = std::max(p.id, o.id + 1);
    p.name = name;
    p.saved = live;
    s.profiles.push_back(std::move(p));
    s.profile = s.profiles.size() - 1;
    refreshControls();
    saveSettings();
}

void renameFlightProfile(size_t index, const std::string &name) {
    Settings &s = lib().settings;
    if (index >= s.profiles.size() || name.empty()) return;
    s.profiles[index].name = name;
    refreshControls();
    saveSettings();
}

bool deleteFlightProfile(size_t index, std::string &note) {
    Lib &L = lib();
    Settings &s = L.settings;
    note.clear();
    if (index >= s.profiles.size() || s.profiles.size() < 2) return false;
    if (index == s.profile && !switchFlightProfile(index ? index - 1 : 1, note)) return false;
    // its key and switches with it: the next new one may get its id
    const std::string control = kFlightProfilePrefix + std::to_string(s.profiles[index].id);
    s.controlKeys.erase(control);
    L.input.setControlKey(control, -1);
    L.input.forgetControl(control);
    s.profiles.erase(s.profiles.begin() + (std::ptrdiff_t)index);
    if (s.profile > index) s.profile--;
    refreshControls();
    saveSettings();
    return true;
}

void pollFlightProfiles() {
    Lib &L = lib();
    const std::vector<FlightProfile> &all = L.settings.profiles;
    if (all.size() < 2) return;
    size_t pick = all.size();
    for (size_t i = 0; i < all.size(); i++) {
        uint32_t presses = 0;
        L.input.pollControl(kFlightProfileControl + all[i].id, presses);
        if (presses) pick = i;
    }
    if (pick == all.size() || pick == L.settings.profile) return;
    std::string note;
    const bool done = switchFlightProfile(pick, note);
    std::string text = (done ? "Flight profile: " : "Not switched to flight profile ") + all[pick].name;
    if (!note.empty()) text += ". " + note;
    overlay().showMessage(text);
}

}  // namespace fpv
