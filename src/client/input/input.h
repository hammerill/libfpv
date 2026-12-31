// libfpv - input manager: radios, gamepads, keyboard fallback and host
// channels, mapped to Betaflight's AETR + AUX1..6 (AUX7 and 8 with setBombSwitches).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "input/channels.h"

namespace fpv {

enum class InputSource { None = 0, Radio = 1, Gamepad = 2, Keyboard = 3, Host = 4 };


// Mapping of one raw device axis/button to a channel.
struct ChannelBinding {
    int axis = -1;          // raw axis index, -1 = none
    bool inverted = false;
    float min = -1, center = 0, max = 1;  // calibrated raw endpoints
    // switches can also be bound to buttons: value = +1 while pressed
    int button = -1;
    // a push button (or momentary switch) that stands in for a switch: each
    // press flips the channel on or off
    bool toggle = false;
    // A game control's radio switch, not a button (the setup's "It's a
    // button" box unticked): an instant control acts on each flip of it,
    // to ON and back to OFF.
    bool isSwitch = false;
    // An AUX channel on an axis read as a range, not a switch: a 3-position
    // switch or a knob gives Betaflight every value between the low and high
    // ends (the centre in the middle), so one channel can hold three modes.
    bool analog = false;
    // AUX switches on an axis are positions: "on" at one raw value, "off" at
    // rest. Several switches can share one multi-position switch.
    float switchOn() const { return inverted ? min : max; }
    float switchOff() const { return inverted ? max : min; }
};

struct DeviceMapping {
    std::string guid;
    std::string name;
    std::array<ChannelBinding, kChannelCount> channels{};
    // The game's own controls (fpv_controls_set) on this radio, by the
    // control's name. Every game's are kept: the mappings file is shared.
    std::map<std::string, ChannelBinding> controls;
    bool complete = false;
};

// A switch binding `b` of mapping `m` (an AUX channel or a game control)
// for the raw axis value: +1 when the switch is nearer its "on" position
// than half the way to any other known position of that axis (rest, or
// another switch's "on"), else -1.
// How far the "on" position of switch binding `b` is from the nearest other
// known position of its axis (rest, or another switch's "on").
inline float switchSpacing(const DeviceMapping &m, const ChannelBinding &b) {
    float on = b.switchOn();
    float nearest = std::fabs(b.switchOff() - on);
    auto other = [&](const ChannelBinding &ob) {
        if (&ob == &b || ob.axis != b.axis) return;
        float d = std::fabs(ob.switchOn() - on);
        if (d > 1e-3f) nearest = std::min(nearest, d);
    };
    for (int o = kAux1; o < kChannelCount; o++) other(m.channels[o]);
    for (auto &kv : m.controls) other(kv.second);
    return nearest;
}

inline float switchPositionOf(const DeviceMapping &m, const ChannelBinding &b, float raw) {
    return std::fabs(raw - b.switchOn()) < 0.5f * switchSpacing(m, b) ? 1.0f : -1.0f;
}

// AUX channel `c` (bound to an axis), see switchPositionOf.
inline float switchPosition(const DeviceMapping &m, int c, float raw) { return switchPositionOf(m, m.channels[c], raw); }

// --- game controls (fpv_controls_set) ------------------------------------------

// fpv_control_kind. An instant action happens once per press (on a radio
// switch: per flip, either way); a switch is on or off, and a key, gamepad
// button or radio push button flips it; a hold control acts while held.
enum class ControlKind { Instant = 0, Switch = 1, Hold = 2 };

// A game control's radio switch has thresholds with a gap between them: it
// turns on within kSwitchOnShare of the spacing to the nearest other position
// and off only beyond kSwitchOffShare, so jitter around the middle never
// flips it. Then a change must hold kControlDebounce seconds: one noisy USB
// report (a spike to the other position) is never a flip.
constexpr float kSwitchOnShare = 0.35f, kSwitchOffShare = 0.65f;
constexpr float kControlDebounce = 0.03f;

inline bool switchOnWithHysteresis(const DeviceMapping &m, const ChannelBinding &b, float raw, bool wasOn) {
    float share = wasOn ? kSwitchOffShare : kSwitchOnShare;
    return std::fabs(raw - b.switchOn()) < share * switchSpacing(m, b);
}

// One game control's state, updated at the simulation rate.
struct ControlState {
    bool on = false;
    uint32_t presses = 0;
    bool radioValid = false, radioPrev = false;  // the radio's level last update
    bool pushPrev = false;  // a radio push button (toggle binding)
    bool keyPrev = false, padPrev = false;
    // its key went down while libfpv's own keys were off: it counts again
    // only once released (setOwnKeys)
    bool keyMuted = false;
    // the radio before the debounce: the raw reading (for the hysteresis),
    // and the level it settled on
    bool rawOn = false, rawValid = false, settled = false;
    float pending = 0;  // seconds the raw reading has differed from `settled`
};

// The radio's reading of a control after the debounce (see kControlDebounce).
inline bool debounceControl(ControlState &st, bool raw, float dt) {
    st.rawOn = raw;
    if (!st.rawValid) {
        st.rawValid = true;
        st.settled = raw;
        st.pending = 0;
    } else if (raw == st.settled) {
        st.pending = 0;
    } else if ((st.pending += dt) >= kControlDebounce) {
        st.settled = raw;
        st.pending = 0;
    }
    return st.settled;
}

// The radio's arm switch (AUX1) before Betaflight sees it: a change of side
// (on or off) counts once it has held for kControlDebounce, so one bad USB
// report never disarms a flying quad, or arms one on the ground
// (docs/DECISIONS.md, D69). `now` is the clock when the reading was taken, not
// the time the simulation step stands for: catching up after a hitch, many
// steps run at once on the same reading.
struct ArmFilter {
    bool valid = false;     // false: the next reading is taken as it is
    float value = -1;       // the settled value, what Betaflight gets
    float raw = 0;          // the raw axis or button value it came from
    bool pending = false;   // the reading is on the other side since `since`
    double since = 0;
    float pendingRaw = 0;   // the raw value that started it
    // an ignored change, for the log: set by the update that saw it revert
    bool ignored = false;
    double ignoredFor = 0;  // s

    // ARM is AUX1's 1700..2100
    static bool isOn(float v) { return v > 0.4f; }

    float update(float v, float rawValue, double now) {
        ignored = false;
        if (valid && isOn(v) != isOn(value)) {
            if (!pending) {
                pending = true;
                since = now;
                pendingRaw = rawValue;
            }
            if (now - since < (double)kControlDebounce) return value;
        } else if (valid && pending) {
            ignored = true;
            ignoredFor = now - since;
        }
        valid = true;
        pending = false;
        value = v;
        if (!ignored) raw = rawValue;  // else the log still wants the one before
        return value;
    }
};

// What one update read for a control: its radio binding (a level: a switch
// position or a held button; or a push of a button standing in for a
// switch), its key and its gamepad button.
struct ControlReading {
    bool levelValid = false, level = false;
    bool push = false;
    bool bothWays = false;  // an instant control on a radio switch: each flip is a press
    bool key = false, pad = false;
};

inline void updateControlState(ControlKind kind, ControlState &st, const ControlReading &r) {
    bool before = st.on;
    if (kind != ControlKind::Switch) {
        // the first reading of a radio switch is where it is, not a press
        if (r.levelValid && !st.radioValid && r.level) before = true;
        st.on = (r.levelValid && r.level) || r.key || r.pad;
        if (r.bothWays && r.levelValid && st.radioValid && st.radioPrev && !r.level) st.presses++;
    } else {
        if (r.levelValid && !st.radioValid) {
            before = r.level;  // the first reading of a switch is where it is, not a flip
            st.on = r.level;
        } else if (r.levelValid && r.level != st.radioPrev) {
            st.on = r.level;
        }
        if (r.push) st.on = !st.on;
        if (r.key && !st.keyPrev) st.on = !st.on;
        if (r.pad && !st.padPrev) st.on = !st.on;
    }
    st.radioValid = r.levelValid;
    st.radioPrev = r.level;
    st.keyPrev = r.key;
    st.padPrev = r.pad;
    if (st.on && !before) st.presses++;
}

// Gamepad buttons are SDL_GamepadButton indices; the triggers count as
// buttons past half travel.
constexpr int kPadLeftTrigger = 32, kPadRightTrigger = 33;

struct ControlDesc {
    uint32_t id = 0;
    std::string name;   // key in radio_mappings.json and settings.json
    std::string label;
    ControlKind kind = ControlKind::Instant;
    int key = 0;         // keyboard key (fpv_key / ASCII), 0 = none
    int padButton = -1;  // gamepad button, -1 = none
};

// Raw state of one connected device, produced by the backend.
struct RawDevice {
    uint32_t instanceId = 0;
    std::string guid;
    std::string name;
    bool isGamepad = false;   // recognised as a gamepad (fixed layout)
    bool looksLikeRadio = false;
    std::vector<float> axes;  // -1..1
    std::vector<uint8_t> buttons;
    // gamepad layout (when isGamepad): leftX, leftY, rightX, rightY, lt, rt
    float pad[6] = {0, 0, 0, 0, 0, 0};
    uint32_t padButtons = 0;  // bit per SDL_GamepadButton
};

class DeviceBackend {
public:
    virtual ~DeviceBackend() = default;
    virtual bool init(std::string &error) = 0;
    virtual void shutdown() = 0;
    // Polls devices; called at the simulation rate on the simulation thread.
    virtual void poll(std::vector<RawDevice> &devices) = 0;
};

std::unique_ptr<DeviceBackend> createSdlBackend();
// Browsers: the Gamepad API (radios in USB joystick mode show up there too).
std::unique_ptr<DeviceBackend> createWebBackend();
// PS Vita: the console's own sticks and buttons, as a gamepad (SceCtrl).
std::unique_ptr<DeviceBackend> createVitaBackend();

// Device names of radio handsets and simulator dongles.
bool nameLooksLikeRadio(const std::string &name);


// Automatic hover throttle for the keyboard (see mapKeyboard). Auto turns it
// on while no radio is detected, mapped or not.
enum class KeyboardHover { Auto = 0, On = 1, Off = 2 };

// Keyboard throttle and yaw exponent defaults (1/s), see mapKeyboard.
constexpr float kDefaultKeyboardThrottleExpo = 3.0f;
constexpr float kDefaultKeyboardYawExpo = 4.0f;

struct InputStatus {
    InputSource source = InputSource::None;
    std::string deviceName;
    bool needsSetup = false;
    // the radio in use is set up but has no bomb arm or explode switch, and
    // the game wants them (setBombSwitchesRequired)
    bool bombSwitchesMissing = false;
    bool radioDetected = false;  // a mapped or unmapped radio is connected
    int deviceCount = 0;
    std::string preferredName;   // the device the pilot chose, empty: automatic
    bool preferredMissing = false;  // chosen but not connected: no other radio or gamepad takes over
};

class InputManager : public ChannelSource {
public:
    InputManager();
    ~InputManager();

    void setDataDir(const std::string &dir);
    bool startDevices(std::string &error) override;  // optional; without it only host/keyboard input
    void setBackend(std::unique_ptr<DeviceBackend> b);  // a fake one, for tests
    void stopDevices() override;

    // --- called from any thread -----------------------------------------
    void setHostChannels(const float *ch, uint32_t count, double wallTime);
    void clearHostChannels();
    void key(int key, bool down);
    void setKeyboardEnabled(bool enabled) { m_keyboardEnabled = enabled; }
    // Automatic hover throttle (see mapKeyboard); off = W/S move the throttle.
    void setKeyboardHover(KeyboardHover mode) { m_kbHover = mode; }
    // How fast W raises the throttle: it grows by e^(expo * seconds held).
    void setKeyboardThrottleExpo(float expo) { m_kbThrottleExpo = expo; }
    // How fast A/D raise the yaw, the same way from a small start.
    void setKeyboardYawExpo(float expo) { m_kbYawExpo = expo; }

    // --- simulation thread ----------------------------------------------
    void setHoverFeedback(const HoverFeedback &f) override;

    // Polls devices and produces Betaflight channels. `radioLost` is true
    // when the active radio disappeared while it was the input source.
    void update(double wallTime, float dt, float out[kChannelCount], bool &radioLost) override;

    // After the radio vanished, failsafe holds until Betaflight disarmed;
    // then other sources (gamepad, keyboard) may take over.
    void resetRadioLatch() override;

    InputStatus status();
    std::vector<RawDevice> devicesSnapshot();
    // Mapping access for the setup wizard (any thread).
    bool getMapping(const std::string &guid, DeviceMapping &out);
    // Persists to the data dir; with save false (an edit still in progress,
    // such as a slider being dragged) it is used but kept in memory only.
    void setMapping(const DeviceMapping &m, bool save = true);
    void forgetMapping(const std::string &guid);
    void forgetControl(const std::string &name);  // on every radio
    void forgetAllMappings();
    // The device to fly with (persisted); an empty guid picks automatically:
    // a set-up radio, then an unmapped radio, then a gamepad, then keyboard.
    void setPreferred(const std::string &guid, const std::string &name);
    std::string preferredGuid();
    // While the wizard is reading raw sticks, flight input is held at idle.
    void setWizardActive(bool active) { m_wizardActive = active; }
    // The game uses the bomb switches (FPV_INIT_KAMIKAZE). Without them AUX7
    // and AUX8 stay low, whatever the radio's saved mapping or the game says.
    void setBombSwitches(bool on) { m_bombSwitches = on; }
    // The game's radio setup includes the bomb switches:
    // a set-up radio without them reports bombSwitchesMissing.
    void setBombSwitchesRequired(bool required) { m_bombRequired = required; }

    // Game controls (any thread). The key of each is the game's default
    // unless setControlKey overrides it (the player's choice).
    void setControls(const std::vector<ControlDesc> &controls);
    std::vector<ControlDesc> controls();
    void setControlKey(const std::string &name, int key);
    // On/off now, and the presses (off to on) since the last poll.
    bool pollControl(uint32_t id, uint32_t &presses);
    bool controlOn(uint32_t id);
    // The keys of libfpv's own controls ("libfpv.*": flight profiles, Save
    // flight) count only while on: a drone is out and the game shows one of
    // its views, not its own camera (FPV_VIEW_PILOT), where these keys are
    // the character's. The game's controls are the game's to decide.
    void setOwnKeys(bool on) { m_ownKeys = on; }
    // A key the keyboard flies with (mapKeyboard). While the keyboard flies,
    // a libfpv.* control on one of them is off too: it steers.
    bool keyboardFlightKey(int key) const;
    // The clock of the arm switch's filter, for tests (seconds).
    void setClock(double (*clock)()) { m_clock = clock; }

private:
    void loadMappings();
    void saveMappings();
    bool mapRadio(const RawDevice &d, const DeviceMapping &m, float out[kChannelCount]);
    float filterArm(float v, float raw);
    void mapGamepad(const RawDevice &d, float dt, float out[kChannelCount]);
    void mapKeyboard(float dt, bool radioDetected, float out[kChannelCount]);
    void updateControls(const RawDevice *radio, const DeviceMapping *map, float dt, bool keyboardFlies);

    std::mutex m_mutex;
    std::string m_dataDir;
    std::unique_ptr<DeviceBackend> m_backend;
    std::vector<RawDevice> m_devices;
    std::vector<DeviceMapping> m_mappings;

    float m_host[kChannelCount];
    double m_hostTime = -1e9;
    std::array<bool, 512> m_keys{};
    std::atomic<bool> m_keyboardEnabled{true};
    std::atomic<bool> m_ownKeys{false};
    std::atomic<bool> m_wizardActive{false};
    std::atomic<KeyboardHover> m_kbHover{KeyboardHover::Auto};
    std::atomic<float> m_kbThrottleExpo{kDefaultKeyboardThrottleExpo};
    std::atomic<float> m_kbYawExpo{kDefaultKeyboardYawExpo};

    // fallback state
    float m_kbThrottle = 0;  // 0..1
    float m_kbYaw = 0;
    HoverFeedback m_hover;
    std::unordered_map<std::string, float> m_hoverThrottle;  // learned, per preset
    bool m_kbArmed = false, m_kbArmKeyPrev = false;
    bool m_kbTurtle = false, m_kbTurtleKeyPrev = false;
    bool m_padArmed = false, m_padArmPrev = false;
    bool m_padTurtle = false, m_padTurtlePrev = false;
    bool m_kbBomb = false, m_kbBombKeyPrev = false;
    bool m_padBomb = false, m_padBombPrev = false;
    float m_lastOut[kChannelCount];
    // toggle bindings of the active radio: pressed last update, and on/off
    std::array<bool, kChannelCount> m_togglePressed{}, m_toggleOn{};
    std::string m_toggleGuid;
    ArmFilter m_armFilter;
    double (*m_clock)() = nullptr;  // null: wallSeconds (setClock)
    double m_armLogTime = -1e9;  // the last ignored change logged, by that clock
    int m_armLogSkipped = 0;     // and how many since then were not

    std::vector<ControlDesc> m_controls;
    std::vector<ControlState> m_controlState;  // parallel to m_controls
    std::map<std::string, int> m_controlKeys;  // the player's keys, by name

    InputStatus m_status;
    std::atomic<bool> m_bombSwitches{false};
    std::atomic<bool> m_bombRequired{false};
    std::string m_activeGuid;
    std::string m_preferredGuid, m_preferredName;
    bool m_preferredWasMissing = false;
    bool m_radioWasActive = false;
};

}  // namespace fpv
