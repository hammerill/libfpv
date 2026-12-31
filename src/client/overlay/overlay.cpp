// libfpv - built-in Dear ImGui overlay.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "overlay/overlay.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <filesystem>
#include <set>
#include <system_error>

#include "imgui.h"
#include "imgui_internal.h"  // checkLayout's windows; touchScroll (Vita)
#include "lib.h"
#include "osd/osd.h"
#include "overlay/osd_element_names.h"
#include "overlay/supporters.h"
#include "overlay/widgets.h"
#include "util/build_info.h"
#include "util/fs.h"
#include "util/log.h"
#include "util/platform.h"
#include "web/web.h"

#if defined(__EMSCRIPTEN__)
#include <emscripten/emscripten.h>
#endif

namespace fpv {

// the layout exploration (LIBFPV_OVERLAY_EXPLORE), below
namespace {
struct ExploreItem {
    ImGuiID id;
    int count, current;
    bool radio;
    std::string label;
};
struct ExploreAction {
    enum Kind { Set, Expand, Undo, UndoRadio } kind;
    ImGuiID id;
    int value;
    std::string what;            // Set: "label = value", for the reports
    std::vector<ImGuiID> wasOn;  // UndoRadio: the radio buttons on before
};
struct Explorer {
    bool on = false;
    std::vector<ExploreItem> seen;  // registered this frame
    ImGuiID target = 0;             // the item to set, to `value`
    int value = 0;
    bool applied = false;
    int missing = 0;  // frames the target was not drawn
    int wait = 0;     // frames to let the layout settle
    bool tabStarted = false;
    int tabsDone = 0;
    int states = 0;
    std::set<ImGuiID> known;
    std::deque<ExploreAction> todo;
    std::vector<std::string> context;  // the states set now
};
Explorer g_explore;

// What reaches past its window's edge this frame (ImGui's item hooks, at
// the end of the file), for checkLayout to name.
struct LayoutHit {
    std::string window;
    ImGuiID id;
    std::string label;  // its own (ItemInfo), or "after <the last one>"
    float over;
};
std::vector<LayoutHit> g_layoutHits;
std::string g_lastLabel;

// Registers a widget drawn this frame; the value the exploration sets it
// to now, or -1.
// LIBFPV_OVERLAY_FLIP=<label> (the tests), read when the overlay opens: the
// checkbox or ui::button to click once it is drawn.
std::string g_flipLabel;

int exploreItem(ImGuiID id, int count, int current, bool radio, const char *label) {
    Explorer &x = g_explore;
    if (!x.on) return -1;
    x.seen.push_back({id, count, current, radio, label});
    if (x.target != id || x.applied) return -1;
    x.applied = true;
    return x.value;
}
}  // namespace

OsdRenderer &osdRenderer();  // api_present.cpp

Overlay &overlay() {
    Lib &L = lib();
    if (!L.overlay) L.overlay = new Overlay();
    return *L.overlay;
}

namespace {

ImGuiKey toImGuiKey(int k) {
    if (k >= 'A' && k <= 'Z') return (ImGuiKey)(ImGuiKey_A + (k - 'A'));
    if (k >= 'a' && k <= 'z') return (ImGuiKey)(ImGuiKey_A + (k - 'a'));
    if (k >= '0' && k <= '9') return (ImGuiKey)(ImGuiKey_0 + (k - '0'));
    switch (k) {
    case FPV_KEY_TAB: return ImGuiKey_Tab;
    case FPV_KEY_ENTER: return ImGuiKey_Enter;
    case FPV_KEY_ESCAPE: return ImGuiKey_Escape;
    case FPV_KEY_SPACE: return ImGuiKey_Space;
    case FPV_KEY_LEFT: return ImGuiKey_LeftArrow;
    case FPV_KEY_RIGHT: return ImGuiKey_RightArrow;
    case FPV_KEY_UP: return ImGuiKey_UpArrow;
    case FPV_KEY_DOWN: return ImGuiKey_DownArrow;
    case FPV_KEY_PAGE_UP: return ImGuiKey_PageUp;
    case FPV_KEY_PAGE_DOWN: return ImGuiKey_PageDown;
    case FPV_KEY_HOME: return ImGuiKey_Home;
    case FPV_KEY_END: return ImGuiKey_End;
    case FPV_KEY_INSERT: return ImGuiKey_Insert;
    case FPV_KEY_DELETE: return ImGuiKey_Delete;
    case FPV_KEY_BACKSPACE: return ImGuiKey_Backspace;
    case FPV_KEY_LSHIFT: return ImGuiKey_LeftShift;
    case FPV_KEY_RSHIFT: return ImGuiKey_RightShift;
    case FPV_KEY_LCTRL: return ImGuiKey_LeftCtrl;
    case FPV_KEY_RCTRL: return ImGuiKey_RightCtrl;
    case FPV_KEY_LALT: return ImGuiKey_LeftAlt;
    case FPV_KEY_RALT: return ImGuiKey_RightAlt;
    default: break;
    }
    if (k >= FPV_KEY_F1 && k <= FPV_KEY_F12) return (ImGuiKey)(ImGuiKey_F1 + (k - FPV_KEY_F1));
    return ImGuiKey_None;
}

const char *keyName(int k) {
    static char buf[16];
    if ((k >= 'A' && k <= 'Z') || (k >= '0' && k <= '9')) {
        buf[0] = (char)k;
        buf[1] = 0;
        return buf;
    }
    if (k >= FPV_KEY_F1 && k <= FPV_KEY_F12) {
        snprintf(buf, sizeof buf, "F%d", k - FPV_KEY_F1 + 1);
        return buf;
    }
    switch (k) {
    case FPV_KEY_TAB: return "Tab";
    case FPV_KEY_ENTER: return "Enter";
    case FPV_KEY_ESCAPE: return "Esc";
    case FPV_KEY_SPACE: return "Space";
    case FPV_KEY_INSERT: return "Insert";
    case FPV_KEY_DELETE: return "Delete";
    case FPV_KEY_HOME: return "Home";
    case FPV_KEY_END: return "End";
    case FPV_KEY_PAGE_UP: return "Page Up";
    case FPV_KEY_PAGE_DOWN: return "Page Down";
    default: break;
    }
    snprintf(buf, sizeof buf, "key %d", k);
    return buf;
}

// Plain-language reasons for Betaflight's arming-disable flags.
const char *armingHelp(const char *flag) {
    struct H {
        const char *f, *h;
    } static const help[] = {
        {"THROTTLE", "Throttle is not at the bottom."},
        {"ARM_SWITCH", "The arm switch was on when the drone became armable: switch it off, then on again."},
        {"ANGLE", "The drone is tilted too much (more than small_angle). Reset it upright."},
        {"RXLOSS", "No radio signal. Check the Radio tab."},
        {"FAILSAFE", "Failsafe is active: the radio signal was lost."},
        {"CALIB", "Sensors are calibrating; keep the drone still for a moment."},
        {"CLI", "The Betaflight Configurator is in its CLI tab."},
        {"MSP", "The Configurator is connected and blocking arming (normal while connected)."},
        {"BOOTGRACE", "Betaflight's power-on delay."},
        {"NOPREARM", "A PREARM switch is configured and not on."},
        {"CRASH", "Crash detection triggered: disarm and re-arm."},
        {"RUNAWAY", "Runaway takeoff prevention triggered: disarm and re-arm."},
        {"REBOOT_REQD", "A setting needs a reboot: libfpv reboots Betaflight when you import; otherwise press Reboot in the Configurator tab."},
        {"MOTOR_PROTO", "Motor protocol was changed: only DShot and PWM work in the simulator (libfpv restores DSHOT600 on next start)."},
        {"DSHOT_TELEM", "Bidirectional DShot is on but a motor sends no rpm yet."},
        {"PARALYZE", "PARALYZE mode is active."},
        {"LOAD", "CPU load too high."},
        {"BOMB", "The bomb arm switch is on (or the drone was destroyed): the motors only arm with the bomb safe. "
                 "Switch it off, then switch the arm switch off and on again."},
    };
    for (auto &x : help)
        if (std::strcmp(x.f, flag) == 0) return x.h;
    return "";
}

// The overlay's text rule (AGENTS.md): every window wraps its text at its
// edge (beginWrap after each Begin, BeginChild and BeginPopup*), and
// bullets go through this, since ImGui::BulletText never wraps.
void bulletText(const char *fmt, ...) IM_FMTARGS(1);
void bulletText(const char *fmt, ...) {
    ImGui::Bullet();
    va_list args;
    va_start(args, fmt);
    ImGui::TextWrappedV(fmt, args);
    va_end(args);
}
// Text, TextDisabled and TextColored wrap at the window's edge from here.
void beginWrap() { ImGui::PushTextWrapPos(0.0f); }

// The channels the player sees: AUX7 and AUX8 only in a kamikaze game.
int shownChannels() { return lib().kamikaze ? kChannelCount : FPV_CHANNEL_COUNT; }

// For a setup in a game without them: a kamikaze game's bomb switches (in
// the same mappings file) are free to use. They stay in the file.
void hideBombSwitches(DeviceMapping &m) {
    if (!lib().kamikaze) m.channels[kAux7] = m.channels[kAux8] = ChannelBinding{};
}

// The game's radio setup includes the bomb switches (fpv_kamikaze_set_bomb_switch_setup).
bool bombSwitchesInSetup() {
    return lib().bombSwitchSetup;
}

// Under a setting the game's cheats lock (fpv_cheats_*).
void lockedNote() { ImGui::TextDisabled("Locked: cheats are off (Fly tab)."); }

void sectionTitle(const char *t) {
    ImGui::Spacing();
    ImGui::TextColored(ImVec4(0.55f, 0.8f, 1.0f, 1.0f), "%s", t);
    ImGui::Separator();
}

}  // namespace

Overlay::Overlay() {
    m_bf.watch("rates_type");
    m_bf.watch("_rc_rate");
    m_bf.watch("_srate");
    m_bf.watch("_expo");
    m_bf.watch("_rate_limit");
    m_bf.watch("quickrates_rc_expo");
    m_bf.watch("thr_mid");
    m_bf.watch("thr_expo");
    m_bf.watch("simplified_");
    m_bf.watch("angle_limit");
    m_bf.watch("osd_");
    m_bf.watch("yaw_motors_reversed");
    m_bf.watch("craft_name");
}

void Overlay::ensureContext() {
    if (m_ctx) return;
    IMGUI_CHECKVERSION();
    ImGuiContext *prev = ImGui::GetCurrentContext();
    m_ctx = ImGui::CreateContext();
    ImGui::SetCurrentContext(m_ctx);
    ImGuiIO &io = ImGui::GetIO();
    io.IniFilename = nullptr;  // nothing written next to the game
    io.LogFilename = nullptr;
    io.BackendPlatformName = "libfpv";
    io.BackendRendererName = "libfpv-host";
    io.MouseDrawCursor = true;  // games usually hide the OS cursor
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
#if defined(__vita__)
    // the touch screen: a drag on a window scrolls it (touchScroll), so it
    // moves only by its title bar
    io.ConfigWindowsMoveFromTitleBarOnly = true;
#endif
#if defined(__EMSCRIPTEN__)
    // Copy goes to the system clipboard. Browsers only read it
    // asynchronously, so Ctrl+V is handled in key() and ImGui's own paste
    // finds nothing.
    ImGuiPlatformIO &pio = ImGui::GetPlatformIO();
    pio.Platform_SetClipboardTextFn = [](ImGuiContext *, const char *text) { libfpv_web_clipboard_write(text); };
    pio.Platform_GetClipboardTextFn = [](ImGuiContext *) -> const char * { return ""; };
    // links open in a new browser tab (ImGui's default would fork xdg-open)
    pio.Platform_OpenInShellFn = [](ImGuiContext *, const char *url) {
        libfpv_web_open_url(url);
        return true;
    };
#endif
    ImGui::StyleColorsDark();
    ImGuiStyle &st = ImGui::GetStyle();
    st.WindowRounding = 6;
    st.FrameRounding = 4;
    st.GrabRounding = 4;
    rebuildFonts();
    ImGui::SetCurrentContext(prev);
}

void Overlay::rebuildFonts() {
    ImGuiIO &io = ImGui::GetIO();
    ImFontConfig cfg;
    cfg.SizePixels = 32.0f;  // baked large, drawn at 16 * ui_scale
    io.Fonts->AddFontDefaultVector(&cfg);
    unsigned char *px = nullptr;
    io.Fonts->GetTexDataAsRGBA32(&px, &m_fontW, &m_fontH);
    m_fontPixels.assign(px, px + (size_t)m_fontW * m_fontH * 4);
    io.Fonts->SetTexID((ImTextureID)FPV_TEXTURE_OVERLAY_FONT);
    ImGui::GetStyle().FontSizeBase = 16.0f;
    m_fontRevision++;
}

bool Overlay::fontTexture(fpv_texture &out) {
    ensureContext();
    if (m_fontPixels.empty()) return false;
    out.width = (uint32_t)m_fontW;
    out.height = (uint32_t)m_fontH;
    out.rgba = m_fontPixels.data();
    out.revision = m_fontRevision;
    return true;
}

void Overlay::setOpen(bool open) {
    if (open == m_open) return;
    m_open = open;
    // the Configurator hint counts from the first close of the session (or
    // the next one, if the overlay opens again before it shows)
    m_closedFor = open || m_configuratorHinted ? -1.0f : 0.0f;
    if (open) {
        m_bf.invalidate();
        dropBacklog();
    }
    if (open && !envUtf8("LIBFPV_OVERLAY_EXPLORE").empty() && envUtf8("LIBFPV_OVERLAY_EXPLORE") != "0") {
        g_explore = Explorer{};
        g_explore.on = true;
        m_tabFrames = 0;
        g_explore.wait = 3;
    }
    g_flipLabel = open ? envUtf8("LIBFPV_OVERLAY_FLIP") : std::string();
    // A setup in progress survives a close (a game's panel may close the
    // overlay for a moment): flight input is free while closed, held again
    // when it opens.
    if (m_wizard.active() && m_wizard.step() != RadioWizard::Step::Done) lib().input.setWizardActive(open);
}

void Overlay::setDisplay(float w, float h, float scale) {
    if (w > 0) m_w = w;
    if (h > 0) m_h = h;
    if (scale > 0 && std::isfinite(scale)) m_scale = std::clamp(scale, 0.5f, 4.0f);
}

#define WITH_CTX                                     \
    ensureContext();                                 \
    ImGuiContext *prev_ = ImGui::GetCurrentContext(); \
    ImGui::SetCurrentContext(m_ctx)
#define END_CTX ImGui::SetCurrentContext(prev_)

// Input reaches ImGui's queue whether or not a frame runs, and only a frame
// takes it out. While nothing is drawn the game's mouse (and the Vita's
// touches) pile up there, and ImGui replays a queue one click per frame:
// the overlay, when it opened, saw the cursor run over the screen clicking
// wherever the player had. What came while no frame ran is dropped; only
// where the mouse is now is kept.
void Overlay::dropBacklog() {
    if (!m_ctx) return;
    WITH_CTX;
    ImGuiContext &g = *GImGui;
    ImGuiIO &io = g.IO;
    if (!g.InputEventsQueue.empty()) {
        bool moved = false;
        ImVec2 pos;
        for (const ImGuiInputEvent &e : g.InputEventsQueue)
            if (e.Type == ImGuiInputEventType_MousePos) {
                moved = true;
                pos = ImVec2(e.MousePos.PosX, e.MousePos.PosY);
            }
        io.ClearEventsQueue();
        io.ClearInputMouse();
        if (moved) io.AddMousePosEvent(pos.x, pos.y);
    }
    // a key let go while the overlay was closed never told ImGui: the Esc
    // that closed it would count as held, and close every popup at once
    io.ClearInputKeys();
    m_ctrl = false;
    END_CTX;
}

void Overlay::mouseMove(float x, float y) {
    WITH_CTX;
    ImGui::GetIO().AddMousePosEvent(x, y);
    END_CTX;
}
void Overlay::mouseButton(int b, bool down) {
    if (b < 0 || b > 4) return;
    WITH_CTX;
    ImGui::GetIO().AddMouseButtonEvent(b, down);
    END_CTX;
}
void Overlay::mouseWheel(float dx, float dy) {
    WITH_CTX;
    ImGui::GetIO().AddMouseWheelEvent(dx, dy);
    END_CTX;
}
void Overlay::text(const char *utf8) {
    if (!m_open) return;
    WITH_CTX;
    ImGui::GetIO().AddInputCharactersUTF8(utf8);
    END_CTX;
}

bool Overlay::capturingKey() const { return m_rebindingToggle || !m_rebindingControl.empty(); }

bool Overlay::wantsText() {
    if (!m_open || !m_ctx) return false;
    WITH_CTX;
    bool wants = ImGui::GetIO().WantTextInput;
    END_CTX;
    return wants;
}

void Overlay::key(int k, bool down) {
    if (!m_rebindingControl.empty() && down) {
        // Esc cancels, Delete or Backspace leave the control without a key
        if (k != FPV_KEY_ESCAPE) {
            int key = (k == FPV_KEY_DELETE || k == FPV_KEY_BACKSPACE) ? 0 : k;
            lib().settings.controlKeys[m_rebindingControl] = key;
            lib().input.setControlKey(m_rebindingControl, key);
            saveSettings();
        }
        m_rebindingControl.clear();
        return;
    }
    if (m_rebindingToggle && down) {
        if (k != FPV_KEY_ESCAPE) {
            lib().settings.overlayToggleKey = k;
            saveSettings();
        }
        m_rebindingToggle = false;
        return;
    }
    if (k == FPV_KEY_LCTRL || k == FPV_KEY_RCTRL) m_ctrl = down;
    if (m_open && down && m_ctrl && (k == FPV_KEY_PAGE_DOWN || k == FPV_KEY_PAGE_UP)) {
        m_tabStep += k == FPV_KEY_PAGE_DOWN ? 1 : -1;
        return;
    }
#if defined(__EMSCRIPTEN__)
    if (m_open && down && m_ctrl && k == 'V') libfpv_web_clipboard_read(0);
#endif
    WITH_CTX;
    ImGuiIO &io = ImGui::GetIO();
    // Esc closes the overlay, unless a popup or a text field takes it first
    bool close = m_open && down && k == FPV_KEY_ESCAPE && !io.WantTextInput &&
                 !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId);
    ImGuiKey ik = toImGuiKey(k);
    if (ik != ImGuiKey_None) io.AddKeyEvent(ik, down);
    if (k == FPV_KEY_LCTRL || k == FPV_KEY_RCTRL) io.AddKeyEvent(ImGuiMod_Ctrl, down);
    if (k == FPV_KEY_LSHIFT || k == FPV_KEY_RSHIFT) io.AddKeyEvent(ImGuiMod_Shift, down);
    if (k == FPV_KEY_LALT || k == FPV_KEY_RALT) io.AddKeyEvent(ImGuiMod_Alt, down);
    END_CTX;
    if (close) setOpen(false);
}

void Overlay::paste(const char *utf8, bool toImport) {
    if (toImport) m_importText = utf8;
    else text(utf8);
}

void Overlay::notifyUnmappedRadio(const std::string &guid) {
    if (std::find(m_promptedRadios.begin(), m_promptedRadios.end(), guid) != m_promptedRadios.end()) return;
    m_promptedRadios.push_back(guid);
    setOpen(true);
    m_requestTab = &Overlay::tabRadio;
}

// --- tabs ------------------------------------------------------------------------

void Overlay::channelBars(const float *ch) {
    static const char *names[kChannelCount] = {"Roll",        "Pitch",       "Throttle",     "Yaw",
                                               "AUX1 arm",    "AUX2 angle",  "AUX3 beeper",  "AUX4 turtle",
                                               "AUX5 air mode", "AUX6 OSD off", "AUX7 bomb arm", "AUX8 explode"};
    // the frame has no AUX7 and AUX8: the simulation's
    FlightSnapshot prev, cur;
    double pw, cw;
    if (lib().kamikaze) lib().server->snapshots(prev, pw, cur, cw);
    for (int i = 0; i < shownChannels(); i++) {
        const float v = i < FPV_CHANNEL_COUNT ? ch[i] : cur.channels[i];
        char label[32];
        snprintf(label, sizeof label, "%d", (int)std::lround(1500 + v * 500));
        ImGui::ProgressBar((v + 1) * 0.5f, ImVec2(ImGui::GetFontSize() * 14, 0), label);
        ImGui::SameLine();
        ImGui::TextUnformatted(names[i]);
    }
}

static void respawnDrone();  // the spawn point, repaired

void Overlay::tabFly() {
    Lib &L = lib();
    const fpv_frame &f = L.lastFrame;
    if (!L.droneExists) {
        ImGui::TextWrapped("No drone is spawned. The game spawns it; settings below still apply.");
    } else {
        bool armed = f.flags & FPV_DRONE_ARMED;
        ImGui::TextColored(armed ? ImVec4(1, 0.4f, 0.3f, 1) : ImVec4(0.5f, 1, 0.5f, 1), "%s",
                           armed ? "ARMED" : "Disarmed");
        if (!armed && f.arming_disable_text[0]) {
            sectionTitle("Why it does not arm");
            char flags[96];
            snprintf(flags, sizeof flags, "%s", f.arming_disable_text);
            for (char *tok = std::strtok(flags, " "); tok; tok = std::strtok(nullptr, " ")) {
                const char *h = armingHelp(tok);
                bulletText("%s%s%s", tok, h[0] ? ": " : "", h);
            }
        } else if (!armed) {
            ImGui::TextWrapped("Ready: throttle down, flip the arm switch.");
        }
        if (f.flags & FPV_DRONE_FAILSAFE) ImGui::TextColored(ImVec4(1, 0.3f, 0.3f, 1), "FAILSAFE");
        if (L.kamikaze) warheadStatus();  // with the bomb (or its wreck); settings: the Kamikaze tab
        if (f.flags & FPV_DRONE_CRASHED)
            ImGui::TextColored(ImVec4(1, 0.6f, 0.2f, 1), "Crashed (broken props or burned motor): press Repair.");
        sectionTitle("Drone");
        ImGui::Text("Speed %.0f km/h   Battery %.2f V (%.2f V/cell), %.0f mAh used", f.speed_kmh, f.battery.voltage,
                    f.battery.cell_voltage, f.battery.mah_drawn);
        for (int i = 0; i < 4; i++) {
            ImGui::Text("Motor %d: %5.0f rpm  %4.1f A  %3.0f C  prop %3.0f%%", i + 1, f.motors[i].rpm,
                        f.motors[i].current_amp, f.motors[i].temperature_c, (1 - f.motors[i].prop_damage) * 100);
        }
        {
            FlightSnapshot prev, cur;
            double pw, cw;
            L.server->snapshots(prev, pw, cur, cw);
            ImGui::Text("VTX %3.0f%%", (1 - cur.vtxDamage) * 100);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("The video transmitter's health: hard hits, fire and blasts bend its antenna and "
                                  "crack its connector, and the picture breaks up sooner. Repair fixes it.");
        }
        if (!cheatsLocked()) {
            if (ImGui::Button("Repair")) fpv_drone_repair(&L.drone);
            ImGui::SameLine();
            if (ImGui::Button("Respawn")) respawnDrone();
            ImGui::SameLine();
            bool paused = L.server->paused();
            if (ui::checkbox("Pause", &paused)) L.server->setPaused(paused);
        } else {
            ImGui::TextDisabled("No repair, respawn or pause with cheats off: a drone that can't fly is %sabandoned "
                                "(F7 while flying, or hold R, in the PC ports), then a new one launched.",
                                L.kamikaze ? "blown up or " : "");
        }
    }
    flightProfileSection();
    cheatsSection();
    simulationSection();
    rcLinkSection();
    if (!L.hostActions.empty()) {
        sectionTitle("Game");
        // wrapped to the window width, however many the game adds
        const ImGuiStyle &style = ImGui::GetStyle();
        float right = ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x;
        for (size_t i = 0; i < L.hostActions.size(); i++) {
            const Lib::HostAction &a = L.hostActions[i];
            float w = ImGui::CalcTextSize(a.label.c_str()).x + style.FramePadding.x * 2;
            if (i && ImGui::GetItemRectMax().x + style.ItemSpacing.x + w <= right) ImGui::SameLine();
            ImGui::PushID((int)a.id);
            if (ImGui::Button(a.label.c_str())) L.clickedActions.push_back(a.id);
            ImGui::PopID();
        }
    }
    windSection();
    pilotSection();
    sectionTitle("Input");
    InputStatus st = L.input.status();
    static const char *src[] = {"none", "radio", "gamepad (degraded)", "keyboard (degraded)", "game/script"};
    ImGui::Text("Source: %s - %s", src[(int)st.source], st.deviceName.c_str());
    if (st.needsSetup) {
        ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "A radio is connected but not set up.");
        ImGui::SameLine();
        if (ImGui::SmallButton("Set it up")) m_requestTab = &Overlay::tabRadio;
    }
    bombSwitchesPrompt(st);
    ImGui::TextDisabled("Overlay: %s", keyName(L.settings.overlayToggleKey));
}

// The radio is set up but not its bomb switches, which this game's setup
// includes (fpv_kamikaze_set_bomb_switch_setup): finish them in the Kamikaze
// tab, or run the full setup again (it asks for them now).
void Overlay::bombSwitchesPrompt(const InputStatus &st) {
    if (!st.bombSwitchesMissing) return;
    ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "The radio's bomb switches are not set up.");
    if (ImGui::SmallButton("Bomb switches")) m_requestTab = &Overlay::tabKamikaze;
    ImGui::SameLine();
    if (ImGui::SmallButton("Full setup")) m_requestTab = &Overlay::tabRadio;
}

// The flight profiles (D68): the active one is the current settings, so
// there is nothing to save.
void Overlay::flightProfileSection() {
    Lib &L = lib();
    Settings &s = L.settings;
    static_assert(sizeof m_profileName == kFlightProfileName, "a profile's name fits");
    sectionTitle("Flight profile");
    const bool locked = cheatsLocked() && L.droneExists;
    auto pickProfile = [&](size_t i) {
        std::string note;
        const bool done = switchFlightProfile(i, note);
        m_bf.invalidate();
        if (!note.empty()) showMessage(note);
        else if (done) m_messageLeft = 0;
    };
    ImGui::BeginDisabled(locked);
    int pick = ui::comboPick("##profile", (int)s.profiles.size(), (int)s.profile);
    ImGui::SetNextItemWidth(std::min(ImGui::GetFontSize() * 18, ImGui::GetContentRegionAvail().x));
    if (ui::beginCombo("##profile", s.profiles[s.profile].name.c_str())) {
        for (size_t i = 0; i < s.profiles.size(); i++) {
            ImGui::PushID((int)i);
            if (ui::selectable(s.profiles[i].name.c_str(), i == s.profile)) pick = (int)i;
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }
    if (pick >= 0) pickProfile((size_t)pick);

    // the name typed in a popup, without spaces around it; "" when there is none
    auto typed = [&] {
        std::string t = m_profileName;
        size_t from = t.find_first_not_of(' ');
        return from == std::string::npos ? std::string() : t.substr(from, t.find_last_not_of(' ') - from + 1);
    };
    // a popup's name field and buttons: true once accepted
    auto namePopup = [&](const char *title, const char *accept) {
        bool ok = false;
        ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        if (!ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) return false;
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 15);
        if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
        const bool enter =
            ImGui::InputText("##name", m_profileName, sizeof m_profileName, ImGuiInputTextFlags_EnterReturnsTrue);
        ImGui::BeginDisabled(typed().empty());
        ok = (ui::button(accept) || enter) && !typed().empty();
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ok || ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
        return ok;
    };
    ImGui::BeginDisabled(s.profiles.size() >= kMaxFlightProfiles);
    if (ui::button("New")) {
        snprintf(m_profileName, sizeof m_profileName, "Profile %d", (int)s.profiles.size() + 1);
        ImGui::OpenPopup("New flight profile");
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ui::button("Rename")) {
        snprintf(m_profileName, sizeof m_profileName, "%s", s.profiles[s.profile].name.c_str());
        ImGui::OpenPopup("Rename flight profile");
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(s.profiles.size() < 2);
    if (ui::button("Delete")) ImGui::OpenPopup("Delete flight profile?");
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    if (namePopup("New flight profile", "Create")) addFlightProfile(typed());
    if (namePopup("Rename flight profile", "Save name")) renameFlightProfile(s.profile, typed());
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Delete flight profile?", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::PushTextWrapPos(ImGui::GetFontSize() * 24);
        ImGui::TextWrapped("Delete \"%s\", with its settings and its shortcuts? This cannot be undone.",
                           s.profiles[s.profile].name.c_str());
        ImGui::PopTextWrapPos();
        if (ui::button("Delete it")) {
            std::string note;
            deleteFlightProfile(s.profile, note);
            m_bf.invalidate();
            if (!note.empty()) showMessage(note);
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (m_messageLeft > 0) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "%s", m_message.c_str());
    if (locked)
        ImGui::TextDisabled("Locked while a drone is out: cheats are off.");
    else if (s.profiles.size() < 2)
        ImGui::TextDisabled("Make another one to switch the drone, the simulation, the camera and the sound at once.");
    else
        ImGui::TextDisabled("Holds the drone, simulation, video, camera and sound settings, and keeps your changes. "
                            "Give each one a key or a radio switch in the Controls tab.");
}

// The simulation options every quad shares (D32), and "Disable collisions",
// for this session only (never saved). Cheats off: shown as they are in
// effect, and locked.
void Overlay::simulationSection() {
    Lib &L = lib();
    sectionTitle("Simulation");
    const bool locked = cheatsLocked();
    if (locked) ImGui::TextDisabled("Locked: cheats are off.");
    bool drain = effBatteryDrain(), damage = effDamage(), off = effCollisionsOff();
    ImGui::BeginDisabled(locked);
    bool changed = ui::checkbox("Battery drains", locked ? &drain : &L.settings.batteryDrain);
    ImGui::TextDisabled(drain ? "The pack empties as you fly."
                              : "The pack stays at its current charge (a respawn brings a full one); its voltage still dips under load.");
    changed |= ui::checkbox("Props, motors and VTX take damage", locked ? &damage : &L.settings.damage);
    ImGui::TextDisabled(damage ? "Hits, water, fire and bullets break props; overheated motors burn out; hard "
                                 "hits, fire and blasts weaken the video transmitter."
                               : "Props, motors and the VTX are never damaged (a hit still shakes the picture).");
    if (ui::checkbox("Disable collisions", &off) && !locked) {
        L.collisionsOff = off;
        applyCollisions();
    }
    ImGui::TextDisabled("The drone flies through everything, the ground included.");
    ImGui::EndDisabled();
    if (changed && !locked) {
        applySimOptions();
        saveSettings();
    }
}

// The RC link (D36), on by default, and the virtual pilot who keeps it (D67).
void Overlay::rcLinkSection() {
    Lib &L = lib();
    sectionTitle("RC link");
    const bool locked = cheatsLocked();
    if (locked) ImGui::TextDisabled("Its checkboxes are locked: cheats are off.");
    bool rcOn = effRcLink();
    ImGui::BeginDisabled(locked);
    bool rcChanged = ui::checkbox("Simulate the radio link (ExpressLRS)", locked ? &rcOn : &L.settings.rcLink);
    ImGui::EndDisabled();
    rcChanged = rcChanged && !locked;
    ImGui::TextDisabled(rcOn ? "Range, walls, trees and the frame cost packets: stale sticks, RXLOSS, failsafe."
                             : "A perfect link: every packet arrives, however far. The OSD hides its link elements.");
    if (rcOn) {
        const char *modeName = rcLinkMode(L.settings.rcLinkMode).name;
        int pick = ui::comboPick("Packet rate", FPV_RC_LINK_MODE_COUNT, L.settings.rcLinkMode);
        if (pick >= 0) {
            L.settings.rcLinkMode = pick;
            rcChanged = true;
        }
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 16);
        if (ui::beginCombo("Packet rate", modeName)) {
            for (int m = 0; m < FPV_RC_LINK_MODE_COUNT; m++) {
                const RcLinkMode &mode = rcLinkMode(m);
                char label[96];
                std::snprintf(label, sizeof label, "%s, %.0f dBm", mode.name, mode.sensitivityDbm);
                if (ui::selectable(label, m == L.settings.rcLinkMode)) {
                    L.settings.rcLinkMode = m;
                    rcChanged = true;
                }
            }
            ImGui::EndCombo();
        }
        int level = rcPowerLevel(L.settings.rcLinkMaxPowerMw);
        char power[16];
        std::snprintf(power, sizeof power, "%d mW", kRcPowerLevels[level]);
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 16);
        if (ui::sliderInt(L.settings.rcLinkDynamic ? "Max power" : "Power", &level, 0, kRcPowerLevelCount - 1, power)) {
            L.settings.rcLinkMaxPowerMw = kRcPowerLevels[level];
            rcChanged = true;
        }
        rcChanged |= ui::checkbox("Dynamic power", &L.settings.rcLinkDynamic);
        ImGui::TextDisabled(L.settings.rcLinkDynamic ? "From 10 mW close by up to the maximum as the link needs it."
                                                     : "Always at that power.");
        FlightSnapshot prev, cur;
        double prevWall, curWall;
        L.server->snapshots(prev, prevWall, cur, curWall);
        if (cur.rcLinkOn) {
            const RcLinkStatus &st = cur.rcLink;
            if (st.connected)
                ImGui::Text("LQ %3.0f%%   RSSI %4.0f dBm   SNR %3.0f dB   %d mW", st.lq, st.rssiDbm, st.snrDb,
                            st.txPowerMw);
            else
                ImGui::TextColored(ImVec4(1, 0.4f, 0.3f, 1), "No link: the receiver is searching (%d mW)",
                                   st.txPowerMw);
        }
        ImGui::TextDisabled("Show it in the OSD: Link quality, RSSI dBm, RSNR and TX uplink power.");
    }
    if (rcChanged) {
        applySimOptions();
        saveSettings();
    }

    bool keep = effKeepPilotInRange();
    ImGui::BeginDisabled(locked);
    if (ui::checkbox("Keep the pilot in range", &keep) && !locked) {
        L.settings.keepPilotInRange = keep;  // the choice stays while cheats are off
        saveSettings();
    }
    ImGui::EndDisabled();
    ImGui::TextDisabled("When the video or RC link is lost, a virtual pilot moves under the drone and the signal is "
                        "back. The OSD's home is where they are. You stay where you are, and take over again once "
                        "the drone is back in your range.");
    const bool video = (L.config.flags & FPV_INIT_VIDEO_FEED) && effVideoNoise();
    if (keep && !video && !effRcLink())
        ImGui::TextDisabled("Nothing to do now: neither the RC link nor the video noise is simulated.");
}

// "Enable cheats", in games that have them (fpv_cheats_set_support).
void Overlay::cheatsSection() {
    Lib &L = lib();
    if (!(L.cheatsFlags & FPV_CHEATS_SUPPORTED)) return;
    sectionTitle("Cheats");
    if (ui::checkbox("Enable cheats", &L.settings.cheats)) {
        applyCheats();
        saveSettings();
    }
    if (L.settings.cheats)
        ImGui::TextDisabled("The game's rules are off: respawn, repair, pause and every simulation setting are "
                            "yours to change.");
    else
        ImGui::TextDisabled("The flight is real: damage, battery, RC link, wind and video noise stay on, and a drone "
                            "is never repaired. A new one comes after the old one is %sabandoned.",
                            L.kamikaze ? "blown up or " : "");
}

// What the game does with its character, where it supports it (fpv_pilot_*).
void Overlay::pilotSection() {
    Lib &L = lib();
    if (!L.pilotFeatures) return;
    sectionTitle("Pilot");
    bool changed = false;
    if (L.pilotFeatures & FPV_PILOT_STAND_IN) {
        changed |= ui::checkbox("Stand-in at the piloting spot", &L.settings.pilotStandIn);
        ImGui::TextDisabled(L.settings.pilotStandIn
                                ? "Far from the drone, the character goes with it (so the world around it loads and "
                                  "reacts) and a stand-in stays where you pilot."
                                : "The character stays where you pilot; the world may load less far from it.");
        ImGui::BeginDisabled(!L.settings.pilotStandIn);
        float start = L.settings.standInDistance > 0 ? L.settings.standInDistance : L.pilotStandInDefault;
        float stop = L.settings.standInReturnDistance > 0 ? L.settings.standInReturnDistance : L.pilotReturnDefault;
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 10);
        if (ui::sliderFloat("Stand in beyond", &start, 5, 300, "%.0f m")) {
            L.settings.standInDistance = start;
            if (stop > start) L.settings.standInReturnDistance = start;
        }
        changed |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SameLine();
        ImGui::SetNextItemWidth(ImGui::GetFontSize() * 10);
        if (ui::sliderFloat("Back within", &stop, 1, start, "%.0f m")) L.settings.standInReturnDistance = stop;
        changed |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SameLine();
        if (ImGui::SmallButton("Game's")) {
            L.settings.standInDistance = L.settings.standInReturnDistance = -1;
            changed = true;
        }
        ImGui::EndDisabled();
    }
    if (L.pilotFeatures & FPV_PILOT_POSE) {
        changed |= ui::checkbox("Piloting pose", &L.settings.pilotPose);
        ImGui::TextDisabled("While you fly from the drone and use the radio, the character holds it like a pilot.");
    }
    if (changed) saveSettings();
}

// Wind on/off and strength, and what the drone feels now.
void Overlay::windSection() {
    Lib &L = lib();
    sectionTitle("Wind");
    bool locked = cheatsLocked();
    bool windOn = effWindEnabled();
    float strength = effWindStrength();
    ImGui::BeginDisabled(locked);
    bool changed = ui::checkbox("Wind", locked ? &windOn : &L.settings.windEnabled);
    ImGui::SameLine();
    ImGui::BeginDisabled(!windOn);
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 10);
    ui::sliderFloat("Weather wind strength", locked ? &strength : &L.settings.windStrength, 0, 2, "%.2fx");
    changed |= ImGui::IsItemDeactivatedAfterEdit();
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    if (locked) lockedNote();
    if (changed && !locked) saveSettings();
    if (!windOn) {
        ImGui::TextDisabled("Off: the air is still, whatever the game's weather.");
        return;
    }
    if (!L.windSet && L.windSources.empty()) {
        ImGui::TextDisabled("This game gives no wind.");
        return;
    }
    if (!L.droneExists || !L.lastFrameValid) return;
    // a wind is named by where it comes from
    Vec3 w = L.conv.dirToInternal({L.lastFrame.wind[0], L.lastFrame.wind[1], L.lastFrame.wind[2]}) /
             L.conv.unitsPerMeter();
    float speed = length(Vec3{w.x, 0, w.z});
    static const char *const kCompass[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    float from = std::atan2(-w.x, -w.z) * 180.0f / kPi;
    int sector = ((int)std::lround(from / 45.0f) % 8 + 8) % 8;
    ImGui::Text("At the drone: %.1f m/s from %s, %+.1f m/s vertical", speed, kCompass[sector], w.y);
    float shelter = L.windProbe.shelter(), enclosed = L.windProbe.enclosure();
    if (enclosed > 0.3f)
        ImGui::TextDisabled("Indoors or under cover: little of the weather gets in.");
    else if (shelter > 0.2f)
        ImGui::TextDisabled("In the lee of obstacles: %.0f%% of the wind held off, gustier.",
                            std::min(shelter, 1.0f) * 100);
}

// "Gravity feel" (D54): the current drone's own factor on the game's gravity,
// for a quad that feels floaty (or heavy). Not weight: real extra mass
// wouldn't make it drop faster.
void Overlay::gravitySection() {
    Lib &L = lib();
    sectionTitle("Gravity feel");
    // cheats off: only 1x and above (it needs more thrust, never less)
    bool locked = cheatsLocked();
    const std::string &drone = currentPreset().fileName;
    float scale = effGravityScale();
    ImGui::SetNextItemWidth(ImGui::GetFontSize() * 10);
    bool moved = ui::sliderFloat("Gravity", &scale, locked ? 1.0f : kGravityScaleMin, kGravityScaleMax, "%.2fx",
                                 ImGuiSliderFlags_AlwaysClamp);
    if (moved) L.settings.gravityScales[drone] = scale;
    bool changed = ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SameLine();
    if (ImGui::SmallButton("1x")) {
        L.settings.gravityScales.erase(drone);
        changed = true;
    }
    if (locked) ImGui::TextDisabled("Cheats are off (Fly tab): 1x or more.");
    if (changed) saveSettings();
    ImGui::TextDisabled("For this drone only: %.2f m/s^2. Above 1x it drops faster, feels less floaty and needs more "
                        "throttle to hover. Its weight stays the same.",
                        length(L.effGravity()));
}

// The setup wizard in progress (the full one in the Radio tab, the bomb
// switches in the Kamikaze tab).
void Overlay::wizardUi(const std::vector<RawDevice> &devs) {
    Lib &L = lib();
    const RawDevice *dev = nullptr;
    for (auto &d : devs)
        if (d.guid == m_wizard.guid()) dev = &d;
    if (!dev) {
        ImGui::TextColored(ImVec4(1, 0.5f, 0.3f, 1), "The radio was disconnected. Plug it back in to continue.");
        if (ImGui::Button("Cancel setup")) {
            m_wizard.cancel();
            L.input.setWizardActive(false);
        }
        return;
    }
    m_wizard.update(*dev);
    ImGui::ProgressBar(m_wizard.progress(), ImVec2(-1, 0), "");
    ImGui::TextColored(ImVec4(0.55f, 0.8f, 1, 1), "%s", m_wizard.title());
    ImGui::TextWrapped("%s", m_wizard.instruction());
    ImGui::Spacing();
    if (m_wizard.step() != RadioWizard::Step::Done && m_wizard.step() != RadioWizard::Step::Rest &&
        m_wizard.step() != RadioWizard::Step::Calibrate) {
        if (m_wizard.detected())
            ImGui::TextColored(ImVec4(0.5f, 1, 0.5f, 1), "Detected%s%s", m_showRawAxes ? ": " : "",
                               m_showRawAxes ? m_wizard.detectedLabel().c_str() : "");
        else if (!m_wizard.hasConflict())
            ImGui::TextDisabled("Waiting for movement...");
    }
    if (m_wizard.hasConflict()) {
        // a switch or button that is bound already: keep both, or move it here
        ImGui::TextColored(ImVec4(1, 0.75f, 0.3f, 1), "%s", m_wizard.conflictText(L.input.controls()).c_str());
        if (ImGui::Button("Use it for both")) m_wizard.takeConflict(false, m_wizardHint);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Bind it here too and keep the old binding: the switch then does both.");
        ImGui::SameLine();
        if (ImGui::Button("Replace")) m_wizard.takeConflict(true, m_wizardHint);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Bind it here and unbind it from what used it (Back undoes it).");
        ImGui::TextDisabled("Or use another switch.");
    }
    if (m_wizard.step() == RadioWizard::Step::ExplodeSwitch)
        ImGui::TextDisabled("A push button or a spring-loaded switch: press it once and let go. It explodes while "
                            "pressed (a plain switch: while ON).");
    if (m_wizard.momentaryChoice()) {
        bool momentary = m_wizard.momentary();
        if (ui::checkbox("It's a button, not a switch (press it, don't hold it)", &momentary))
            m_wizard.setMomentary(momentary);
        if (ImGui::IsItemHovered()) {
            if (m_wizard.currentControl() && m_wizard.currentControl()->kind == ControlKind::Instant)
                ImGui::SetTooltip("Ticked, for a push button or a spring-loaded switch: press it once and let go, "
                                  "the wizard remembers it. Each press does it once.\n"
                                  "Unticked, for a 2- or 3-position switch: each flip does it once, to ON and back "
                                  "to OFF, so you never flip it back for nothing.");
            else if (m_wizard.currentControl() && m_wizard.currentControl()->kind == ControlKind::Hold)
                ImGui::SetTooltip("Ticked, for a push button or a spring-loaded switch: press it once and let go, "
                                  "the wizard remembers it. It acts while pressed.\n"
                                  "Unticked, for a 2- or 3-position switch: it acts while the switch is ON.");
            else
                ImGui::SetTooltip("For a push button or a spring-loaded switch, which only reads as flipped while "
                                  "held: press it once and let go, the wizard remembers it. In flight each press "
                                  "turns this switch on or off.");
        }
        // what the box means for this control, right now
        if (const ControlDesc *c = m_wizard.currentControl()) {
            const char *what = nullptr;
            if (c->kind == ControlKind::Instant)
                what = momentary ? "A button: each press does it once."
                                 : "A switch: each flip does it once, to ON and back to OFF.";
            else if (c->kind == ControlKind::Hold)
                what = momentary ? "A button: it acts while you hold it." : "A switch: it acts while the switch is ON.";
            else
                what = momentary ? "A button: each press turns it on or off." : "A switch: it is on while the switch is ON.";
            ImGui::TextDisabled("%s", what);
        }
    }
    if (m_wizard.step() == RadioWizard::Step::Done) {
        if (!m_wizardSaved) {
            // persisted once; flight input switches to the mapped radio
            DeviceMapping m = m_wizard.mapping();
            if (m_wizard.controlsOnly()) {
                // only the controls set up here change, whatever else is set up now
                DeviceMapping cur;
                if (L.input.getMapping(m.guid, cur)) {
                    std::vector<std::string> names;
                    for (const ControlDesc &c : m_wizard.controlsBeingSetUp()) names.push_back(c.name);
                    RadioWizard::mergeControls(cur, m, names, false);
                    m = cur;
                }
            } else {
                // a new full setup keeps the game controls (of every game) that still fit
                if (!m_wizard.bombSwitchesOnly())
                    RadioWizard::mergeControls(m, m_previousMapping, RadioWizard::controlNames(m_previousMapping),
                                               true);
            }
            if (m_wizard.controlsOnly()) {
            } else if (m_wizard.bombSwitchesOnly()) {
                // only AUX7 / AUX8 change, whatever else is set up now
                DeviceMapping cur;
                if (L.input.getMapping(m.guid, cur)) {
                    RadioWizard::mergeBombSwitches(cur, m, false);
                    m = cur;
                }
            } else if (!m_wizard.withBombSwitches()) {
                // a new full setup keeps the bomb switches that still fit
                // (one that asked for them has them, or the player skipped them)
                RadioWizard::mergeBombSwitches(m, m_previousMapping, true);
            }
            // what a "Replace" unbound, also outside the part merged above
            m_wizard.applyReplaced(m);
            L.input.setMapping(m);
            L.input.setWizardActive(false);
            m_wizardSaved = true;
        }
        if (m_wizard.controlsOnly()) controlStates();
        else channelBars(L.lastFrame.channels);
        if (ImGui::Button("Finish")) m_wizard.cancel();
        ImGui::SameLine();
        if (ImGui::Button("Start over")) {
            if (m_wizard.controlsOnly()) {
                DeviceMapping cur;
                L.input.getMapping(dev->guid, cur);
                hideBombSwitches(cur);
                std::vector<ControlDesc> controls = m_wizard.controlsBeingSetUp();
                m_wizard.startControls(*dev, cur, controls);
            } else
            if (m_wizard.bombSwitchesOnly()) {
                DeviceMapping cur;
                L.input.getMapping(dev->guid, cur);
                m_wizard.startBombSwitches(*dev, cur);
            } else
            {
                L.input.forgetMapping(m_wizard.guid());
                m_wizard.start(*dev, bombSwitchesInSetup());
            }
            m_wizardSaved = false;
            L.input.setWizardActive(true);
        }
    } else {
        if (ImGui::Button("Back")) m_wizard.back();
        ImGui::SameLine();
        if (ImGui::Button("Next")) m_wizard.next(m_wizardHint);
        if (m_wizard.canSkip()) {
            ImGui::SameLine();
            if (ImGui::Button("Skip")) m_wizard.skip();
        }
        ImGui::SameLine();
        if (ImGui::Button("Cancel")) {
            m_wizard.cancel();
            L.input.setWizardActive(false);
        }
        if (!m_wizardHint.empty()) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "%s", m_wizardHint.c_str());
    }
    ui::checkbox("Show raw axes", &m_showRawAxes);
    if (m_showRawAxes) {
        for (size_t i = 0; i < dev->axes.size(); i++) {
            char lbl[16];
            snprintf(lbl, sizeof lbl, "axis %lu", (unsigned long)(i + 1));
            ImGui::ProgressBar((dev->axes[i] + 1) * 0.5f, ImVec2(ImGui::GetFontSize() * 10, 0), lbl);
        }
    }
}

namespace {

// Each channel of a set-up radio by hand: its source (an axis or a button),
// what kind of control it is, which way it reads, and the raw ends. The setup
// wizard fills all of it; this corrects it without running the setup again.
// A radio over USB shows every stick, switch and knob as a numbered axis or
// button (its mixer decides which): Detect finds the one the pilot moves.
struct Detect {
    int channel = -1;  // the channel waiting for a control to move, -1 none
    double started = 0;
    std::vector<float> axes;
    std::vector<uint8_t> buttons;
};
Detect g_detect;

// The control that moved most since detection began: axis index, or
// -(button + 2), or -1 for nothing yet.
int detectMoved(const RawDevice &d) {
    int best = -1;
    float most = 0.5f;  // half the axis travel: a switch flip, not noise
    for (size_t i = 0; i < d.axes.size() && i < g_detect.axes.size(); i++) {
        float moved = std::fabs(d.axes[i] - g_detect.axes[i]);
        if (moved > most) most = moved, best = (int)i;
    }
    if (best >= 0) return best;
    for (size_t i = 0; i < d.buttons.size() && i < g_detect.buttons.size(); i++)
        if (d.buttons[i] != g_detect.buttons[i]) return -((int)i + 2);
    return -1;
}

void channelEditor(InputManager &in, const RawDevice &d, DeviceMapping m) {
    static const char *names[kChannelCount] = {"Roll", "Pitch", "Throttle", "Yaw",  "AUX1",
                                               "AUX2", "AUX3",  "AUX4",     "AUX5", "AUX6", "AUX7", "AUX8"};
    const int axes = (int)d.axes.size(), buttons = (int)d.buttons.size();
    const double now = ImGui::GetTime();
    // changed: saved to the mappings file at once. editing: a slider being
    // dragged, kept in memory only until it is let go (then saved).
    bool changed = false, editing = false;
    ImGui::TextDisabled("Your radio sends its sticks, switches and knobs as numbered axes and buttons; its mixer "
                        "decides which. Detect, then move the control, to find it.");
    for (int c = 0; c < shownChannels(); c++) {
        ChannelBinding &b = m.channels[c];
        ImGui::PushID(c);
        sectionTitle(names[c]);
        // Detect: the next control moved becomes this channel's source
        if (g_detect.channel == c) {
            int moved = detectMoved(d);
            if (moved != -1) {
                b.axis = moved >= 0 ? moved : -1;
                b.button = moved >= 0 ? -1 : -(moved + 2);
                if (b.axis >= 0) b.min = -1, b.center = 0, b.max = 1, b.toggle = false;
                else b.analog = false;
                changed = true;
                g_detect.channel = -1;
            } else if (now - g_detect.started > 8.0) {
                g_detect.channel = -1;
            } else {
                ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "Move the stick, switch or knob for %s now...", names[c]);
            }
        }
        if (g_detect.channel != c && ImGui::SmallButton("Detect")) {
            g_detect.channel = c;
            g_detect.started = now;
            g_detect.axes = d.axes;
            g_detect.buttons = d.buttons;
        }
        // source: none, an axis, or a button
        const int cur = b.axis >= 0 ? 1 + b.axis : b.button >= 0 ? 1 + axes + b.button : 0;
        auto label = [&](int i) {
            return i == 0 ? std::string("None")
                   : i <= axes ? "Axis " + std::to_string(i)
                               : "Button " + std::to_string(i - axes);
        };
        auto choose = [&](int i) {
            b.axis = i >= 1 && i <= axes ? i - 1 : -1;
            b.button = i > axes ? i - 1 - axes : -1;
            if (b.button < 0) b.toggle = false;
            if (b.axis < 0) b.analog = false;
            changed = true;
        };
        int pick = ui::comboPick("Source", 1 + axes + buttons, cur);
        if (pick >= 0 && pick != cur) choose(pick);
        if (ui::beginCombo("Source", label(cur).c_str())) {
            for (int i = 0; i < 1 + axes + buttons; i++)
                if (ui::selectable(label(i).c_str(), i == cur) && i != cur) choose(i);
            ImGui::EndCombo();
        }
        // the kind of control, where there is a choice
        if (c >= kAux1 && (b.axis >= 0 || b.button >= 0)) {
            static const char *axisKinds[] = {"Switch (on or off)", "Range (3-position switch or knob)"};
            static const char *buttonKinds[] = {"Button (on while held)", "Toggle (each press flips it)"};
            const char **kinds = b.axis >= 0 ? axisKinds : buttonKinds;
            bool &flag = b.axis >= 0 ? b.analog : b.toggle;
            int k = flag ? 1 : 0;
            auto setKind = [&](int i) {
                flag = i == 1;
                // A switch's ends are its rest and "on" positions, not the
                // axis' ends: a range starts from the whole axis, as Detect's.
                if (b.axis >= 0 && b.analog) b.min = -1, b.center = 0, b.max = 1;
                changed = true;
            };
            int kp = ui::comboPick("Type", 2, k);
            if (kp >= 0 && kp != k) setKind(kp);
            if (ui::beginCombo("Type", kinds[k])) {
                for (int i = 0; i < 2; i++)
                    if (ui::selectable(kinds[i], i == k) && i != k) setKind(i);
                ImGui::EndCombo();
            }
            if (b.axis >= 0 && b.analog)
                ImGui::TextDisabled("Betaflight gets every value between the ends: give each position its own mode "
                                    "range (Modes tab).");
        }
        if (b.axis >= 0) {
            const float raw = b.axis < axes ? d.axes[b.axis] : 0.0f;
            ImGui::TextDisabled("Now reads %.2f (from -1 to 1).", raw);
            changed |= ui::checkbox("Inverted", &b.inverted);
            auto slider = [&](const char *name, float *v) {
                editing |= ui::sliderFloat(name, v, -1.0f, 1.0f, "%.2f");
                changed |= ImGui::IsItemDeactivatedAfterEdit();
            };
            slider("Low end", &b.min);
            if (c < kAux1 || b.analog) slider("Centre", &b.center);
            slider("High end", &b.max);
            if (b.max - b.min < 0.05f) {  // keep the range usable
                b.max = std::min(1.0f, b.min + 0.05f);
                b.min = b.max - 0.05f;
            }
            if (c < kAux1 || b.analog) b.center = std::clamp(b.center, b.min, b.max);
        } else if (b.button >= 0) {
            ImGui::TextDisabled(b.button < buttons && d.buttons[b.button] ? "Now pressed." : "Now released.");
            changed |= ui::checkbox("Inverted", &b.inverted);
        }
        ImGui::PopID();
    }
    if (changed || editing) in.setMapping(m, changed);
}

}  // namespace

static std::vector<ControlDesc> controlsToSetUp();

void Overlay::tabRadio() {
    Lib &L = lib();
    std::vector<RawDevice> devs = L.input.devicesSnapshot();
    // a finished (saved) bomb switch setup only waits for "Finish": it doesn't hold this tab
    if (m_wizard.active() && m_wizard.bombSwitchesOnly() && m_wizard.step() == RadioWizard::Step::Done &&
        m_wizardSaved)
        m_wizard.cancel();
    if (m_wizard.active()) {
        if (m_wizard.bombSwitchesOnly()) {
            ImGui::TextWrapped("The bomb switches are being set up in the Kamikaze tab.");
            if (ImGui::SmallButton("Go there")) m_requestTab = &Overlay::tabKamikaze;
            return;
        }
        wizardUi(devs);
        return;
    }

    // The device to fly with: automatic, or one the pilot picks (remembered).
    {
        const std::string pref = L.input.preferredGuid();
        const InputStatus st = L.input.status();
        std::string label = pref.empty() ? "Automatic" : st.preferredName;
        if (st.preferredMissing) label += " (not connected)";
        int cur = 0;
        for (size_t i = 0; i < devs.size(); i++)
            if (!pref.empty() && devs[i].guid == pref) cur = (int)i + 1;
        int pick = ui::comboPick("Fly with", (int)devs.size() + 1, cur);
        if (pick == 0) L.input.setPreferred("", "");
        else if (pick > 0) L.input.setPreferred(devs[pick - 1].guid, devs[pick - 1].name);
        if (ui::beginCombo("Fly with", label.c_str())) {
            if (ui::selectable("Automatic", pref.empty())) L.input.setPreferred("", "");
            for (auto &d : devs) {
                ImGui::PushID(d.guid.c_str());
                if (ui::selectable(d.name.c_str(), d.guid == pref)) L.input.setPreferred(d.guid, d.name);
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        ImGui::TextDisabled("Automatic: a set-up radio, then a gamepad, then the keyboard.");
        if (st.preferredMissing) {
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 0.35f, 0.3f, 1));
            ImGui::TextWrapped("%s is not connected. Only the keyboard flies until it is back. Every switch reads "
                               "low, so a mode set on a switch's low position (an OSD-off switch, for example) "
                               "turns on.",
                               st.preferredName.c_str());
            ImGui::PopStyleColor();
#if defined(_WIN32)
            ImGui::TextWrapped("Plug it in again. If it still does not show up, check that Windows lists it in "
                               "\"Set up USB game controllers\" (joy.cpl).");
#else
            ImGui::TextWrapped("Plug it in again.");
#endif
        }
        ImGui::Separator();
    }

    if (devs.empty()) {
        ImGui::TextWrapped(
            "No radio or gamepad detected. Connect your radio with USB and choose \"USB Joystick (HID)\" on the radio "
            "(EdgeTX/OpenTX), or plug in a simulator dongle. Keyboard works as a fallback: W/S throttle, A/D yaw, "
            "arrow keys pitch/roll, Enter arms.");
#if defined(__EMSCRIPTEN__)
        ImGui::TextWrapped(
            "In a web browser, a connected radio or gamepad only shows up here after you move a stick or press a "
            "button on it.");
#endif
    }
    for (auto &d : devs) {
        ImGui::PushID(d.guid.c_str());
        DeviceMapping m;
        bool mapped = L.input.getMapping(d.guid, m) && m.complete;
        ImGui::Text("%s", d.name.c_str());
        ImGui::SameLine();
        if (mapped) ImGui::TextColored(ImVec4(0.5f, 1, 0.5f, 1), "(set up)");
        else if (d.isGamepad) ImGui::TextDisabled("(gamepad: default layout, degraded)");
        else ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "(not set up)");
        if (ImGui::Button(mapped ? "Set up again" : "Set up")) {
            // the game controls (and the bomb switches) have their own setup: keep them
            m_previousMapping = DeviceMapping{};
            L.input.getMapping(d.guid, m_previousMapping);
            m_wizard.start(d, bombSwitchesInSetup());
            m_wizardHint.clear();
            m_wizardSaved = false;
            L.input.setWizardActive(true);
        }
        if (mapped) {
            ImGui::SameLine();
            if (ImGui::Button("Forget")) L.input.forgetMapping(d.guid);
            std::vector<ControlDesc> controls = controlsToSetUp();
            if (!controls.empty()) {
                ImGui::SameLine();
                if (ImGui::Button("Set up game controls")) startControlSetup(d, controls);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("Put this game's own controls on switches or buttons of your radio. The sticks "
                                      "and flight modes stay as they are.");
            }
            if (ui::collapsingHeader("Edit channels")) channelEditor(L.input, d, m);
        }
        ImGui::PopID();
        ImGui::Separator();
    }
    sectionTitle("Channels Betaflight receives");
    channelBars(L.lastFrame.channels);
    if (!L.input.controls().empty()) {
        sectionTitle("Game controls");
        controlStates();
    }
}

// A setup of all of them leaves out the flight profiles: each has its own
// "Set" in the Controls tab.
static std::vector<ControlDesc> controlsToSetUp() {
    std::vector<ControlDesc> out;
    for (const ControlDesc &c : lib().input.controls())
        if (c.name.rfind(kFlightProfilePrefix, 0) != 0) out.push_back(c);
    return out;
}

void Overlay::startControlSetup(const RawDevice &dev, const std::vector<ControlDesc> &controls) {
    Lib &L = lib();
    DeviceMapping cur;
    if (!L.input.getMapping(dev.guid, cur) || !cur.complete) return;
    hideBombSwitches(cur);
    m_wizard.startControls(dev, cur, controls);
    m_wizardHint.clear();
    m_wizardSaved = false;
    L.input.setWizardActive(true);
    m_requestTab = &Overlay::tabRadio;
}

namespace {

const char *padButtonName(int b) {
    static const char *names[] = {"A / Cross",   "B / Circle",     "X / Square",   "Y / Triangle", "Back",
                                  "Guide",       "Start",          "Left stick",   "Right stick",  "Left shoulder",
                                  "Right shoulder", "D-pad up",    "D-pad down",   "D-pad left",   "D-pad right"};
    if (b >= 0 && b < (int)(sizeof names / sizeof names[0])) return names[b];
    if (b == kPadLeftTrigger) return "Left trigger";
    if (b == kPadRightTrigger) return "Right trigger";
    return "-";
}

std::string radioBindingText(const ChannelBinding &b, ControlKind kind) {
    std::string t;
    if (b.button >= 0) t = "button " + std::to_string(b.button + 1);
    else if (b.axis >= 0) t = "switch on axis " + std::to_string(b.axis + 1);
    else return "-";
    if (b.toggle) t += " (each press flips it)";
    else if (b.isSwitch && kind == ControlKind::Instant) t += " (each flip, both ways)";
    return t;
}

}  // namespace

void Overlay::controlStates() {
    Lib &L = lib();
    for (const ControlDesc &c : L.input.controls()) {
        bool on = L.input.controlOn(c.id);
        ImGui::TextColored(on ? ImVec4(0.5f, 1, 0.5f, 1) : ImVec4(0.6f, 0.6f, 0.6f, 1), "%s %s",
                           on ? "[ON] " : "[off]", c.label.c_str());
    }
}

// The game's own controls (fpv_controls_set): keys, gamepad buttons and the
// radio's switches.
void Overlay::gameControlsSection() {
    Lib &L = lib();
    std::vector<ControlDesc> controls = L.input.controls();
    if (controls.empty()) return;
    sectionTitle("Game controls");
    InputStatus st = L.input.status();
    DeviceMapping radio;
    const RawDevice *radioDev = nullptr;
    std::vector<RawDevice> devs = L.input.devicesSnapshot();
    for (const RawDevice &d : devs) {
        DeviceMapping m;
        if (L.input.getMapping(d.guid, m) && m.complete) {
            radio = m;
            radioDev = &d;
            break;
        }
    }
    ImGui::TextDisabled("Keys and gamepad buttons always work; the radio's while it is set up (Radio tab).");
    if (ImGui::BeginTable("gamecontrols", 5, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg)) {
        ImGui::TableSetupColumn("Control");
        ImGui::TableSetupColumn("Key");
        ImGui::TableSetupColumn("Gamepad");
        ImGui::TableSetupColumn(radioDev ? "Radio" : "Radio (none set up)");
        ImGui::TableSetupColumn("");
        ImGui::TableHeadersRow();
        for (const ControlDesc &c : controls) {
            ImGui::PushID(c.name.c_str());
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            bool on = L.input.controlOn(c.id);
            ImGui::TextColored(on ? ImVec4(0.5f, 1, 0.5f, 1) : ImVec4(1, 1, 1, 1), "%s", c.label.c_str());
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip(c.name.rfind(kFlightProfilePrefix, 0) == 0
                                      ? "Switches to this flight profile (on a radio switch: when flipped to this position)."
                                  : c.kind == ControlKind::Instant ? "Happens once per press (on a radio switch: per flip, either way)."
                                  : c.kind == ControlKind::Hold  ? "Acts while held."
                                                                 : "On or off: each press flips it.");
            ImGui::TableNextColumn();
            if (m_rebindingControl == c.name) {
                ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "press a key (Esc cancels, Delete = none)");
            } else {
                ImGui::TextUnformatted(c.key > 0 ? keyName(c.key) : "-");
                ImGui::SameLine();
                if (ImGui::SmallButton("Change")) m_rebindingControl = c.name;
            }
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(padButtonName(c.padButton));
            ImGui::TableNextColumn();
            auto it = radio.controls.find(c.name);
            ImGui::TextUnformatted(it != radio.controls.end() ? radioBindingText(it->second, c.kind).c_str() : "-");
            ImGui::TableNextColumn();
            if (radioDev) {
                if (ImGui::SmallButton("Set")) startControlSetup(*radioDev, {c});
                if (it != radio.controls.end()) {
                    ImGui::SameLine();
                    if (ImGui::SmallButton("Clear")) {
                        radio.controls.erase(c.name);
                        L.input.setMapping(radio);
                    }
                }
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    // libfpv's own keys the keyboard steers with are off while it flies
    if (st.source == InputSource::Keyboard) {
        std::string muted;
        std::vector<int> seen;
        for (const ControlDesc &c : controls)
            if (c.key > 0 && c.name.rfind("libfpv.", 0) == 0 && L.input.keyboardFlightKey(c.key) &&
                std::find(seen.begin(), seen.end(), c.key) == seen.end()) {
                seen.push_back(c.key);
                muted += std::string(muted.empty() ? "" : ", ") + keyName(c.key);
            }
        if (!muted.empty())
            ImGui::TextDisabled("Off while the keyboard flies (it steers with them): %s.", muted.c_str());
    }
    if (radioDev && ImGui::Button("Set up all on the radio")) startControlSetup(*radioDev, controlsToSetUp());
}

// The warhead's state, while the bomb is installed or the drone destroyed.
void Overlay::warheadStatus() {
    Lib &L = lib();
    fpv_kamikaze_state ks{};
    ks.struct_size = sizeof ks;
    if (!L.droneExists || fpv_kamikaze_get_state(&L.drone, &ks) != FPV_OK) return;
    if (!(ks.flags & FPV_KAMIKAZE_INSTALLED) && ks.warhead != FPV_WARHEAD_DETONATED) return;
    static const char *names[] = {"SAFE", "ARMING", "ARMED (live)", "DETONATED", "IGNITING"};
    if ((uint32_t)ks.warhead > FPV_WARHEAD_IGNITING) return;
    ImVec4 col = ks.warhead == FPV_WARHEAD_SAFE ? ImVec4(0.5f, 1, 0.5f, 1) : ImVec4(1, 0.4f, 0.3f, 1);
    ImGui::TextColored(col, "Warhead: %s", names[ks.warhead]);
    if (ks.warhead == FPV_WARHEAD_ARMING) {
        ImGui::SameLine();
        ImGui::Text("(%.1f s)", ks.arming_remaining);
    }
    if (ks.warhead == FPV_WARHEAD_IGNITING) {
        ImGui::SameLine();
        ImGui::Text("(%.0f ms)", ks.ignition_remaining * 1000);
    }
    if (ks.warhead == FPV_WARHEAD_DETONATED) {
        ImGui::SameLine();
        ImGui::TextUnformatted(cheatsLocked() ? "- launch a new drone" : "- press Repair (Fly tab) for a new drone");
    }
}

namespace {

std::string bindingText(const ChannelBinding &b) {
    if (b.button >= 0) return "button " + std::to_string(b.button + 1);
    if (b.axis >= 0) return "axis " + std::to_string(b.axis + 1);
    return "not set";
}

}  // namespace

void Overlay::tabKamikaze() {
    Lib &L = lib();
    Settings &st = L.settings;
    bool installed = fpv_kamikaze_is_installed() != 0;
    ImGui::BeginDisabled(kamikazeBombForced());
    if (ui::checkbox("Bomb installed", &installed)) fpv_kamikaze_set_installed(installed);
    ImGui::EndDisabled();
    if (kamikazeBombForced()) ImGui::TextDisabled("Every drone carries it while cheats are off (Fly tab).");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Carry the warhead: its weight, its OSD line and the bomb arm (AUX7) and explode (AUX8) "
                          "switches. Saved for this quad (each quad has its own), also on respawned drones.");
    warheadStatus();
    bool changed = false;
    const float w = ImGui::GetFontSize() * 14;

    sectionTitle("Warhead");
    fpv_kamikaze_state ks{};
    ks.struct_size = sizeof ks;
    if (installed && L.droneExists && fpv_kamikaze_get_state(&L.drone, &ks) == FPV_OK)
        ImGui::Text("Payload %.0f g, all-up weight %.0f g", ks.payload_mass * 1000, ks.total_mass * 1000);
    // the payload is real weight; the player can tune it
    bool autoMass = st.kamikazePayloadKg < 0;
    if (ui::checkbox("Automatic payload (the quad's preset)", &autoMass)) {
        st.kamikazePayloadKg = autoMass ? -1.0f : (ks.payload_mass > 0 ? ks.payload_mass : 0.3f);
        changed = true;
    }
    if (!autoMass) {
        float g = st.kamikazePayloadKg * 1000;
        ImGui::SetNextItemWidth(w);
        if (ui::sliderFloat("Payload (g)", &g, 0, 3000, "%.0f")) {
            st.kamikazePayloadKg = g / 1000;
            changed = true;
        }
    }
    ImGui::SetNextItemWidth(w);
    if (ui::sliderFloat("Arming delay (s)", &st.kamikazeArmingDelay, 0, 10, "%.1f")) changed = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("From the bomb arm switch (motors armed) to a live warhead. 0 = live at once.");
    ImGui::SetNextItemWidth(w);
    if (ui::sliderFloat("Impact fuse (m/s)", &st.kamikazeMinImpactSpeed, 0.1f, 30.0f, "%.2f",
                           ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("The slowest touch that sets the live warhead off. 0.25 = a light tap on the ground; higher "
                          "needs a real hit.");
    int ignitionMs = (int)std::lround(st.kamikazeIgnitionDelay * 1000);
    ImGui::SetNextItemWidth(w);
    if (ui::sliderInt("Ignition delay (ms)", &ignitionMs, 0, 1000, "%d", ImGuiSliderFlags_AlwaysClamp)) {
        st.kamikazeIgnitionDelay = ignitionMs / 1000.0f;
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("From the impact or the explode switch to the blast. The motors are cut at once and the OSD "
                          "shows \"!...BOOM...!\". 0 = at once.");
    if (ui::checkbox("Warhead state on the OSD", &st.kamikazeOsd)) changed = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Its place: \"Bomb status\" in the OSD tab (\"Custom message 1\" in the Betaflight "
                          "Configurator).");

    // the three steps of the ending, as far as the game can do them
    sectionTitle("After the explosion");
    static const char *views[] = {"Signal lost (static)", "Cutscene (the blast seen by the game camera)"};
    static const char *thens[] = {"Respawn the drone", "Recall: end the flight, back to the pilot",
                                  "Nothing: keep the view until you act"};
    uint32_t view = kamikazeEndingView(), then = kamikazeEndingThen();
    // 0 s skips the view, unless nothing follows: then it is held
    bool skipView = st.kamikazeEndingDuration <= 0 && then != FPV_KAMIKAZE_THEN_NOTHING;
    ImGui::TextUnformatted("1. View");
    ImGui::Indent();
    ImGui::BeginDisabled(skipView);
    for (uint32_t i = 0; i < 2; i++) {
        if (!(kamikazeViewMask() & (1u << i))) continue;
        if (ui::radioButton(views[i], view == i) && view != i) {
            st.kamikazeEndingView = (int)i;
            changed = true;
        }
    }
    ImGui::EndDisabled();
    ImGui::Unindent();
    ImGui::TextUnformatted("2.");
    ImGui::SameLine();
    ImGui::SetNextItemWidth(w);
    if (ui::sliderFloat("View duration (s)", &st.kamikazeEndingDuration, 0, 30, "%.1f",
                           ImGuiSliderFlags_AlwaysClamp))
        changed = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("How long the game shows the view before step 3. 0 = straight to step 3 (with \"Nothing\", "
                          "the view still shows and stays).");
    if (then == FPV_KAMIKAZE_THEN_NOTHING)
        ImGui::TextDisabled("With \"Nothing\" the view stays until you act, whatever the duration.");
    else if (skipView)
        ImGui::TextDisabled("0 s: the view is skipped, step 3 comes right after the blast.");
    ImGui::TextUnformatted("3. Then");
    ImGui::Indent();
    for (uint32_t i = 0; i < 3; i++) {
        if (!(kamikazeThenMask() & (1u << i))) continue;
        if (ui::radioButton(thens[i], then == i) && then != i) {
            st.kamikazeEndingThen = (int)i;
            changed = true;
        }
    }
    ImGui::Unindent();
    ImGui::TextWrapped("While the view shows, respawning, recalling the drone or moving the pilot to it yourself works "
                       "at once and replaces step 3.");
    if (changed) {
        applyKamikazeSettings();
        saveSettings();
    }

    sectionTitle("Bomb switches (radio)");
    ImGui::TextWrapped("Bomb arm (AUX7) and explode (AUX8) on your radio. This only sets up these two switches; the "
                       "rest of the radio setup (Radio tab) stays as it is.");
    std::vector<RawDevice> devs = L.input.devicesSnapshot();
    // a finished (saved) radio setup only waits for "Finish" (closing the
    // overlay keeps it): it doesn't hold the bomb switch setup
    if (m_wizard.active() && !m_wizard.bombSwitchesOnly() && m_wizard.step() == RadioWizard::Step::Done &&
        m_wizardSaved)
        m_wizard.cancel();
    if (m_wizard.active()) {
        if (m_wizard.bombSwitchesOnly()) {
            wizardUi(devs);
        } else {
            ImGui::TextWrapped("A radio is being set up in the Radio tab.");
            if (ImGui::SmallButton("Go there")) m_requestTab = &Overlay::tabRadio;
        }
        return;
    }
    if (devs.empty()) ImGui::TextDisabled("No radio connected.");
    for (auto &d : devs) {
        ImGui::PushID(d.guid.c_str());
        DeviceMapping m;
        bool mapped = L.input.getMapping(d.guid, m) && m.complete;
        ImGui::TextUnformatted(d.name.c_str());
        if (mapped) {
            ImGui::Text("Bomb arm: %s, explode: %s", bindingText(m.channels[kAux7]).c_str(),
                        bindingText(m.channels[kAux8]).c_str());
            if (ImGui::Button("Set up bomb switches")) {
                m_wizard.startBombSwitches(d, m);
                m_wizardHint.clear();
                m_wizardSaved = false;
                L.input.setWizardActive(true);
            }
            if (m.channels[kAux7].axis >= 0 || m.channels[kAux7].button >= 0 || m.channels[kAux8].axis >= 0 ||
                m.channels[kAux8].button >= 0) {
                ImGui::SameLine();
                if (ImGui::Button("Clear")) {
                    RadioWizard::mergeBombSwitches(m, DeviceMapping{}, false);
                    L.input.setMapping(m);
                }
            }
        } else {
            ImGui::TextDisabled(d.isGamepad ? "Gamepad default layout: X / Square bomb arm, right shoulder explode."
                                            : "Not set up yet: set it up in the Radio tab first.");
            if (!d.isGamepad) {
                ImGui::SameLine();
                if (ImGui::SmallButton("Radio tab")) m_requestTab = &Overlay::tabRadio;
            }
        }
        ImGui::PopID();
        ImGui::Separator();
    }
    ImGui::TextDisabled("Keyboard: K bomb arm switch on / off, X (held) explode.");
}

void Overlay::tabDrone() {
    Lib &L = lib();
    bool armed = L.droneExists && (L.lastFrame.flags & FPV_DRONE_ARMED);
    // a new quad is a new battery and props: a repair, with cheats off only between flights
    bool quadLocked = cheatsLocked() && L.droneExists;
    ImGui::BeginDisabled(quadLocked);
    for (size_t i = 0; i < L.presets.size(); i++) {
        const DronePreset &p = L.presets[i];
        ImGui::PushID((int)i);
        bool sel = (int)i == L.presetIndex;
        if (ui::radioButton(p.name.c_str(), sel) && !sel) {
            if (armed) {
                m_status = "Disarm before switching drones.";
            } else {
                selectPreset(p.fileName, true);
                m_status = "Switched to " + p.name;
            }
        }
        ImGui::PopID();
    }
    ImGui::EndDisabled();
    if (quadLocked) ImGui::TextDisabled("Locked while a drone is out: cheats are off (Fly tab).");
    if (!m_status.empty()) ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "%s", m_status.c_str());
    const DronePreset &p = currentPreset();
    sectionTitle(p.name.c_str());
    ImGui::TextWrapped("%s", p.description.c_str());
    const PhysicsParams &s = p.physics;
    float arm = std::sqrt(s.quadMotorPos[0].x * s.quadMotorPos[0].x + s.quadMotorPos[0].z * s.quadMotorPos[0].z);
    ImGui::Text("All-up weight   %.0f g", s.quadMass * 1000);
    ImGui::Text("Motors          %.0f kV", s.motorKV[0]);
    ImGui::Text("Propellers      %.1f\" %d-blade", p.collision.propRadius * 2 / 0.0254f, (int)p.propBladeCount);
    ImGui::Text("Battery         %dS %.0f mAh", (int)s.quadBatCellCount, s.quadBatCapacity);
    ImGui::Text("Motor spacing   %.0f mm diagonal", arm * 2000);
    // digital systems differ in how a weak link shows: most hold the frame
    // and lose bitrate, a low-latency one (HDZero-like) breaks into blocks
    ImGui::Text("Video           %s", !p.vtx.digital  ? "analog"
                                      : p.vtx.freezes ? "digital HD"
                                                      : "digital, low latency (HDZero-like)");
    ImGui::Spacing();
#if defined(__EMSCRIPTEN__)
    ImGui::TextWrapped("Each drone keeps its own Betaflight configuration, saved in this browser.");
    (void)L;
#else
    ImGui::TextWrapped("Physical parameters live in JSON files you can copy and edit: %s/quad (restart the game to "
                       "reload). Each drone keeps its own Betaflight configuration.",
                       L.presetDir.c_str());
#endif

    gravitySection();

    sectionTitle("Reset");
    // confirmation popups; `what` returns the status line
    auto confirm = [&](const char *button, const char *title, const char *text, fpv_result (*what)(),
                       const char *done) {
        if (ImGui::Button(button)) {
            if (armed) m_status = "Disarm before resetting.";
            else ImGui::OpenPopup(title);
        }
        ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        if (ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            // auto-resized: a width of its own, not the window's edge
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30);
            ImGui::TextWrapped("%s", text);
            ImGui::PopTextWrapPos();
            ImGui::Spacing();
            if (ImGui::Button("Reset")) {
                what();
                m_bf.invalidate();
                m_status = done;
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if (ImGui::Button("Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
    };
    std::string droneText = "Erase the Betaflight configuration (EEPROM) of \"" + p.name +
                            "\": rates, tuning, OSD, modes and everything changed in the CLI or the Configurator. "
                            "It comes back as this game ships it, and so do its preset files. This cannot be undone.";
    confirm("Reset drone ROM", "Reset drone ROM?", droneText.c_str(), &resetCurrentPreset,
            "Drone reset to libfpv's configuration.");
    ImGui::SameLine();
    confirm("Reset everything", "Reset everything?",
            "Put every libfpv setting back as on the first launch: the Betaflight configuration of every drone, "
            "the shipped drone presets, radio setups, camera, sound, controls and the selected drone. Your flight "
            "profiles are deleted: only \"Default\" is left. Drone files you added yourself are kept. This cannot be "
            "undone.",
            &resetEverything, "Everything reset to libfpv's defaults.");
}

void Overlay::tabRates() {
    Lib &L = lib();
    m_bf.refresh(wallSeconds());
    static const char *types[] = {"BETAFLIGHT", "RACEFLIGHT", "KISS", "ACTUAL", "QUICK"};
    std::string cur = m_bf.str("rates_type", "ACTUAL");
    int t = 3;
    for (int i = 0; i < 5; i++)
        if (cur == types[i]) t = i;
    if (ui::combo("Rates type", &t, types, 5)) m_bf.set("rates_type", types[t], true);
    static const char *axes[] = {"roll", "pitch", "yaw"};
    ui::radioButton("Roll", &m_rateAxis, 0);
    ImGui::SameLine();
    ui::radioButton("Pitch", &m_rateAxis, 1);
    ImGui::SameLine();
    ui::radioButton("Yaw", &m_rateAxis, 2);
    std::string ax = axes[m_rateAxis];
    // labels and ranges per rates type (as in Betaflight Configurator)
    const char *l1 = "RC rate", *l2 = "Super rate", *l3 = "Expo";
    int max1 = 255, max2 = 100, max3 = 100;
    if (t == 3) l1 = "Center sensitivity (x10 deg/s)", l2 = "Max rate (x10 deg/s)", max2 = 200;
    if (t == 4) l1 = "RC rate (x2 deg/s)", l2 = "Max rate (x10 deg/s)", max2 = 200;
    if (t == 1) l1 = "Rate (x10 deg/s)", l2 = "Acro+", max2 = 255;
    int rc = m_bf.num(ax + "_rc_rate", 7), sr = m_bf.num(ax + "_srate", 67), ex = m_bf.num(ax + "_expo", 0);
    auto slider = [&](const char *label, const std::string &name, int &v, int maxv) {
        if (ui::sliderInt(label, &v, 0, maxv)) m_bf.set(name, v, false);
        if (ImGui::IsItemDeactivatedAfterEdit()) m_bf.set(name, v, true);
    };
    slider(l1, ax + "_rc_rate", rc, max1);
    slider(l2, ax + "_srate", sr, max2);
    slider(l3, ax + "_expo", ex, max3);
    if (!m_bf.lastError().empty()) ImGui::TextColored(ImVec4(1, 0.5f, 0.3f, 1), "%s", m_bf.lastError().c_str());

    RateParams rp;
    rp.type = t;
    rp.rcRate = (float)rc;
    rp.rate = (float)sr;
    rp.expo = (float)ex;
    rp.limit = (float)m_bf.num(ax + "_rate_limit", 1998);
    rp.quickRcExpo = m_bf.str("quickrates_rc_expo", "OFF") == "ON";
    float maxRate = betaflightRate(rp, 1.0f);
    ImGui::Text("Max rate: %.0f deg/s", maxRate);

    // live curve with the current stick position
    ImVec2 size(ImGui::GetContentRegionAvail().x, ImGui::GetFontSize() * 12);
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + size.x, p0.y + size.y), IM_COL32(20, 24, 30, 255));
    float top = std::max(200.0f, std::ceil(maxRate / 200.0f) * 200.0f);
    for (float g = 200; g < top; g += 200) {
        float y = p0.y + size.y * (1 - g / top);
        dl->AddLine(ImVec2(p0.x, y), ImVec2(p0.x + size.x, y), IM_COL32(60, 60, 70, 255));
    }
    ImVec2 prevPt;
    for (int i = 0; i <= 100; i++) {
        float x = i / 100.0f;
        ImVec2 pt(p0.x + x * size.x, p0.y + size.y * (1 - betaflightRate(rp, x) / top));
        if (i) dl->AddLine(prevPt, pt, IM_COL32(90, 200, 255, 255), 2.0f);
        prevPt = pt;
    }
    int chIdx[3] = {0, 1, 3};
    float stick = std::fabs(L.lastFrame.channels[chIdx[m_rateAxis]]);
    ImVec2 dot(p0.x + stick * size.x, p0.y + size.y * (1 - betaflightRate(rp, stick) / top));
    dl->AddCircleFilled(dot, 5, IM_COL32(255, 200, 60, 255));
    ImGui::Dummy(size);
    ImGui::TextDisabled("Grid: 200 deg/s. The dot follows your %s stick.", axes[m_rateAxis]);

    sectionTitle("Throttle");
    int mid = m_bf.num("thr_mid", 50), expo = m_bf.num("thr_expo", 0);
    slider("Throttle mid", "thr_mid", mid, 100);
    slider("Throttle expo", "thr_expo", expo, 100);
}

void Overlay::tabTuning() {
    m_bf.refresh(wallSeconds());
    ImGui::TextWrapped("Betaflight's simplified tuning. Sliders apply instantly; 100 is the default.");
    struct S {
        const char *label, *name;
        int lo, hi;
    } static const sliders[] = {
        {"Master multiplier", "simplified_master_multiplier", 0, 200},
        {"Damping (D gain)", "simplified_d_gain", 0, 200},
        {"Tracking (P & I gain)", "simplified_pi_gain", 0, 200},
        {"Stick response (feedforward)", "simplified_feedforward_gain", 0, 200},
        {"Dynamic damping (D max)", "simplified_d_max_gain", 0, 200},
        {"Drift / wobble (I gain)", "simplified_i_gain", 0, 200},
        {"Pitch damping", "simplified_pitch_d_gain", 0, 200},
        {"Pitch tracking", "simplified_pitch_pi_gain", 0, 200},
    };
    bool changed = false, release = false;
    for (auto &s : sliders) {
        int v = m_bf.num(s.name, 100);
        if (ui::sliderInt(s.label, &v, s.lo, s.hi)) {
            m_bf.set(s.name, v, false);
            changed = true;
        }
        if (ImGui::IsItemDeactivatedAfterEdit()) release = true;
    }
    sectionTitle("Filters");
    int gyro = m_bf.num("simplified_gyro_filter_multiplier", 100), dterm = m_bf.num("simplified_dterm_filter_multiplier", 100);
    if (ui::sliderInt("Gyro filter multiplier", &gyro, 10, 200)) {
        m_bf.set("simplified_gyro_filter_multiplier", gyro, false);
        changed = true;
    }
    if (ImGui::IsItemDeactivatedAfterEdit()) release = true;
    if (ui::sliderInt("D-term filter multiplier", &dterm, 10, 200)) {
        m_bf.set("simplified_dterm_filter_multiplier", dterm, false);
        changed = true;
    }
    if (ImGui::IsItemDeactivatedAfterEdit()) release = true;
    if (changed || release) m_bf.run(std::string("simplified_tuning apply\n") + (release ? "save noreboot\n" : ""));
    sectionTitle("Angle mode");
    int angle = m_bf.num("angle_limit", 60);
    if (ui::sliderInt("Max angle", &angle, 10, 85)) m_bf.set("angle_limit", angle, false);
    if (ImGui::IsItemDeactivatedAfterEdit()) m_bf.set("angle_limit", angle, true);
    if (ImGui::Button("Reset tuning to defaults")) {
        for (auto &s : sliders) m_bf.set(s.name, 100, false);
        m_bf.set("simplified_gyro_filter_multiplier", 100, false);
        m_bf.set("simplified_dterm_filter_multiplier", 100, false);
        m_bf.run("simplified_tuning apply\nsave noreboot\n");
    }
    ImGui::TextDisabled("Full PID and filter control: Betaflight Configurator (see its tab).");
}

void Overlay::tabOsd() {
    Lib &L = lib();
    m_bf.refresh(wallSeconds());
    // the canvas Betaflight draws: 30 x 16 analog, 53 x 20 on an HD system
    const fpv_frame &lf = L.lastFrame;
    const bool haveCanvas = L.lastFrameValid && lf.osd_canvas_cols >= FPV_OSD_COLS &&
                            lf.osd_canvas_cols <= FPV_OSD_MAX_COLS && lf.osd_canvas_rows >= 1 &&
                            lf.osd_canvas_rows <= FPV_OSD_MAX_ROWS;
    const int cols = haveCanvas ? (int)lf.osd_canvas_cols : FPV_OSD_COLS;
    const bool hd = cols > FPV_OSD_COLS;
    if (hd)
        ImGui::TextDisabled("HD canvas, %d x %d: the goggles draw the OSD in their own font.", cols,
                            (int)lf.osd_canvas_rows);
    // Every element this Betaflight build has: the osd_*_pos settings its
    // CLI reports (the cache watches "osd_"), named and grouped by
    // osd_element_names.h; unknown ones fall back to "Other".
    struct E {
        std::string name, label;
        int group, pos;
    };
    std::vector<E> elems;
    for (auto &kv : m_bf.values()) {
        if (!isOsdElementSetting(kv.first)) continue;
        elems.push_back({kv.first, osdElementLabel(kv.first, lib().kamikaze), osdElementGroup(kv.first), m_bf.num(kv.first, 0)});
    }
    std::sort(elems.begin(), elems.end(), [](const E &a, const E &b) {
        if (a.group != b.group) return a.group < b.group;
        int oa = osdElementOrder(a.name), ob = osdElementOrder(b.name);
        return oa != ob ? oa < ob : a.label < b.label;
    });
    // Betaflight's three OSD profiles: each element has a visibility bit per
    // profile and the active one (osd_profile) is what the pilot sees. The
    // editor works on the active profile, so its live preview matches.
    const int activeProfile = m_bf.has("osd_profile") ? std::clamp(m_bf.num("osd_profile", 1), 1, 3) : 1;
    if (m_bf.has("osd_profile")) {
        ImGui::TextUnformatted("OSD profile:");
        for (int p = 1; p <= 3; p++) {
            const std::string name = m_bf.str("osd_profile_" + std::to_string(p) + "_name");
            char label[48];
            if (name.empty() || name == "-")
                std::snprintf(label, sizeof label, "%d###osdprofile%d", p, p);
            else
                std::snprintf(label, sizeof label, "%d: %s###osdprofile%d", p, name.c_str(), p);
            ImGui::SameLine();
            if (ui::radioButton(label, activeProfile == p) && activeProfile != p) m_bf.set("osd_profile", p, true);
        }
        ImGui::SameLine();
        ImGui::TextDisabled("(?)");
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Like on a real quad: each profile shows its own set of elements. Checking an element "
                              "below shows it in the selected profile. An OSD profile adjustment on a switch "
                              "changes the profile in flight.");
    }
    // visible = the active OSD profile's bit (osd.h OSD_PROFILE_FLAG)
    const int profileFlag = osdProfileFlag(activeProfile);
    auto lower = [](std::string s) {
        for (char &c : s) c = (char)std::tolower((unsigned char)c);
        return s;
    };
    const std::string filter = lower(m_osdFilter);
    auto matches = [&](const E &e) {
        return filter.empty() || lower(e.label).find(filter) != std::string::npos ||
               e.name.find(filter) != std::string::npos;
    };
    // as wide as its widest line, a group's header or an element
    const ImGuiStyle &st = ImGui::GetStyle();
    float widest = 0;
    for (int g = 0; g < OSD_GROUP_COUNT; g++) {
        char head[96];
        std::snprintf(head, sizeof head, "%s (99/99 shown)", osdGroupName(g));
        widest = std::max(widest, ImGui::CalcTextSize(head).x + ImGui::GetFontSize() + st.FramePadding.x * 4);
    }
    for (auto &e : elems)
        widest = std::max(widest, ImGui::CalcTextSize(e.label.c_str()).x + ImGui::GetFrameHeight() + st.ItemSpacing.x);
    const float listW = std::max(ImGui::GetFontSize() * 16,
                                 widest + st.WindowPadding.x * 2 + st.ScrollbarSize + st.ChildBorderSize * 2);
    // the preview beside the list while its cells get at least 0.6 em,
    // under it on a narrow window
    const bool stacked = ImGui::GetContentRegionAvail().x - listW - st.ItemSpacing.x <
                         ImGui::GetFontSize() * 0.6f * cols;
    ImGui::BeginGroup();
    char fbuf[64];
    std::snprintf(fbuf, sizeof fbuf, "%s", m_osdFilter.c_str());
    ImGui::SetNextItemWidth(listW);
    if (ImGui::InputTextWithHint("##osdfilter", "Filter elements", fbuf, sizeof fbuf)) m_osdFilter = fbuf;
    ImGui::BeginChild("elems", ImVec2(listW, stacked ? ImGui::GetFontSize() * 14 : 0), ImGuiChildFlags_Borders);
    beginWrap();
    if (elems.empty())
        ImGui::TextWrapped("%s", m_bf.busy() ? "The Betaflight Configurator is in CLI mode; leave its CLI tab to edit "
                                               "the OSD here."
                                             : "Reading Betaflight's OSD elements...");
    for (int g = 0; g < OSD_GROUP_COUNT; g++) {
        int shown = 0, on = 0;
        for (auto &e : elems) {
            if (e.group != g || !matches(e)) continue;
            shown++;
            if (e.pos & profileFlag) on++;
        }
        if (!shown) continue;
        char head[96];
        std::snprintf(head, sizeof head, "%s (%d/%d shown)###osdgroup%d", osdGroupName(g), on, shown, g);
        if (!filter.empty()) ImGui::SetNextItemOpen(true, ImGuiCond_Always);
        if (!ui::collapsingHeader(head, g == OSD_GROUP_GOGGLES || g == OSD_GROUP_OTHER ? 0 : ImGuiTreeNodeFlags_DefaultOpen))
            continue;
        for (auto &e : elems) {
            if (e.group != g || !matches(e)) continue;
            bool vis = (e.pos & profileFlag) != 0;
            ImGui::PushID(e.name.c_str());
            if (ui::checkbox("##v", &vis)) m_bf.set(e.name, vis ? (e.pos | profileFlag) : (e.pos & ~profileFlag), true);
            ImGui::SameLine();
            if (ui::selectable(e.label.c_str(), m_osdSelected == e.name)) m_osdSelected = e.name;
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", e.name.c_str());
            ImGui::PopID();
        }
    }
    ImGui::PopTextWrapPos();
    ImGui::EndChild();
    ImGui::EndGroup();
    if (!stacked) ImGui::SameLine();
    ImGui::BeginGroup();
    // off at every start: a stray click on the preview moves nothing
    ui::checkbox("Allow editing", &L.osdEditing);
    ImGui::TextWrapped("Select an element, then click where it should go. Live preview:");
    // preview grid drawn with the OSD font texture: the HD font on an HD
    // canvas once the host draws with it, else Betaflight's analog font
    // NTSC cameras show 13 rows: Betaflight keeps elements within them
    const int rows = hd ? (int)lf.osd_canvas_rows : std::min(osdVisibleRows(), (int)FPV_OSD_ROWS);
    // both fonts' cells are 2:3
    float cw = std::min(ImGui::GetFontSize() * 0.9f, ImGui::GetContentRegionAvail().x / cols), chh = cw * 1.5f;
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImVec2 size(cw * cols, chh * rows);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + size.x, p0.y + size.y), IM_COL32(60, 70, 60, 255));
    const OsdRenderer &font = osdRenderer();
    const bool hdFont = hd && font.hdOk() && font.hdTextureUsed();
    const OsdRenderer::HdSize *hz = hdFont ? &font.hdSizes().front() : nullptr;
    const float aw = hz ? (float)font.hdAtlasW() : (float)OsdRenderer::kAtlasW;
    const float ah = hz ? (float)font.hdAtlasH() : (float)OsdRenderer::kAtlasH;
    const int gw = hz ? hz->glyphW : OsdRenderer::kGlyphW, gh = hz ? hz->glyphH : OsdRenderer::kGlyphH;
    const ImTextureRef tex((ImTextureID)(hz ? FPV_TEXTURE_OSD_FONT_HD : FPV_TEXTURE_OSD_FONT));
    for (int r = 0; r < rows && haveCanvas; r++) {
        for (int c = 0; c < cols; c++) {
            uint8_t g = lf.osd_canvas[r * FPV_OSD_MAX_COLS + c];
            if (g == 0 || g == ' ') continue;
            ImVec2 a(p0.x + c * cw, p0.y + r * chh), b(a.x + cw, a.y + chh);
            // an HD glyph's slot has a border of its own edge texels, so
            // bilinear sampling of the whole glyph never reaches a neighbour
            ImVec2 uv0((hz ? hz->glyphX(g) : (g % 16) * gw) / aw, (hz ? hz->glyphY(g) : (g / 16) * gh) / ah);
            ImVec2 uv1(uv0.x + gw / aw, uv0.y + gh / ah);
            dl->AddImage(tex, a, b, uv0, uv1);
        }
    }
    const bool haveSel = m_bf.has(m_osdSelected);
    if (haveSel) {
        // outline the selected element's cell
        int sp = m_bf.num(m_osdSelected, 0), sc = osdPosColumn(sp), sr = osdPosRow(sp);
        if ((sp & profileFlag) && sc < cols && sr < rows) {
            ImVec2 a(p0.x + sc * cw, p0.y + sr * chh);
            dl->AddRect(a, ImVec2(a.x + cw, a.y + chh), IM_COL32(255, 220, 60, 255));
        }
    }
#if defined(__vita__)
    // on release, as a button: a finger that scrolls the page from here
    // places nothing (touchScroll drops the press)
    bool place = ImGui::InvisibleButton("osdgrid", size);
#else
    ImGui::InvisibleButton("osdgrid", size);
    bool place = ImGui::IsItemClicked();
#endif
    if (place && haveSel && L.osdEditing) {
        ImVec2 m = ImGui::GetIO().MousePos;
        int c = std::clamp((int)((m.x - p0.x) / cw), 0, cols - 1);
        int r = std::clamp((int)((m.y - p0.y) / chh), 0, rows - 1);
        m_bf.set(m_osdSelected, osdPosMoved(m_bf.num(m_osdSelected, 0), c, r, profileFlag), true);
    }
    if (haveSel) {
        int pos = m_bf.num(m_osdSelected, 0);
        ImGui::Text("%s: column %d, row %d%s", osdElementLabel(m_osdSelected, lib().kamikaze).c_str(), osdPosColumn(pos),
                    osdPosRow(pos), (pos & profileFlag) ? "" : " (hidden)");
    }
    ImGui::EndGroup();
}

void Overlay::tabImport() {
    ImGui::TextWrapped(
        "Paste the output of `diff all` from your real quad's Betaflight CLI. Hardware lines (resources, serial, "
        "motor protocol, VTX...) are skipped, ARM moves to AUX1 and other switches to AUX2-4. The rest of your "
        "tune is applied to the current drone.");
    static char buf[64 * 1024];
    if (m_importText.size() < sizeof(buf)) std::memcpy(buf, m_importText.c_str(), m_importText.size() + 1);
    if (ImGui::InputTextMultiline("##diff", buf, sizeof buf, ImVec2(-1, ImGui::GetFontSize() * 10)))
        m_importText = buf;
    if (ImGui::Button("Import")) {
        char *report = nullptr;
        fpv_result r = fpv_import_betaflight_diff(m_importText.c_str(), &report);
        m_importReport = r == FPV_OK ? (report ? report : "") : std::string("Import failed: ") + fpv_last_error();
        fpv_free(report);
        m_bf.invalidate();
    }
    ImGui::SameLine();
    if (ImGui::Button("Clear")) m_importText.clear();
#if defined(__EMSCRIPTEN__)
    ImGui::SameLine();
    if (ImGui::Button("Paste")) libfpv_web_clipboard_read(1);
#endif
    if (!m_importReport.empty()) {
        ImGui::BeginChild("report", ImVec2(0, ImGui::GetFontSize() * 10), ImGuiChildFlags_Borders);
        beginWrap();
        ImGui::TextUnformatted(m_importReport.c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndChild();
    }
    sectionTitle("Betaflight CLI");
    static char line[256];
    bool enter = ImGui::InputText("##cli", line, sizeof line, ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    if (ImGui::Button("Run") || enter) {
        char *out = nullptr;
        fpv_cli_exec(line, &out);
        m_cliOutput = out ? out : fpv_last_error();
        fpv_free(out);
        line[0] = 0;
        m_bf.invalidate();
    }
    if (!m_cliOutput.empty()) {
        ImGui::BeginChild("cliout", ImVec2(0, 0), ImGuiChildFlags_Borders);
        beginWrap();
        ImGui::TextUnformatted(m_cliOutput.c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndChild();
    }
}

void Overlay::tabCamera() {
    Lib &L = lib();
    const DronePreset &p = currentPreset();
    float tilt = L.settings.cameraUptilt >= 0 ? L.settings.cameraUptilt : p.camera.uptiltDeg;
    bool changed = ui::sliderFloat("Camera uptilt (deg)", &tilt, 0, 70, "%.0f");
    bool done = ImGui::IsItemDeactivatedAfterEdit();
    if (changed) L.settings.cameraUptilt = tilt;
    const bool noLens = (L.config.flags & FPV_INIT_NO_LENS_DISTORTION) != 0;
    if (p.camera.lensFovYDeg > 0 && !noLens && (L.config.flags & FPV_INIT_VIDEO_FEED)) {
        done |= ui::checkbox("Real camera lens", &L.settings.cameraRealLens);
        ImGui::TextDisabled("This camera's own field of view and distortion, measured on real footage.");
        if (L.settings.cameraRealLens && !effVideoResolution())
            ImGui::TextDisabled("Needs \"Camera resolution and aspect\" (Video feed, below).");
    }
    const bool real = usesRealLens();
    float fov = shownFovY(), fisheye = L.settings.cameraFisheye;
    ImGui::BeginDisabled(real);
    if (ui::sliderFloat("Field of view (vertical, deg)", &fov, 60, 150, "%.0f") && !real) L.settings.cameraFov = fov;
    done |= ImGui::IsItemDeactivatedAfterEdit();
    if (noLens) {
        ImGui::TextDisabled("Fisheye lens: not drawn by this game");
    } else {
        if (ui::sliderFloat("Fisheye lens", &fisheye, 0, 1, real ? "real" : fisheye > 0 ? "%.2f" : "off") && !real)
            L.settings.cameraFisheye = fisheye;
        done |= ImGui::IsItemDeactivatedAfterEdit();
    }
    ImGui::EndDisabled();
    if (done) saveSettings();
    if (ImGui::Button("Use the drone's defaults")) {
        L.settings.cameraUptilt = -1;
        L.settings.cameraFov = -1;
        L.settings.cameraFisheye = Settings{}.cameraFisheye;
        L.settings.cameraRealLens = true;
        saveSettings();
        done = true;
    }
    // Betaflight's FPV camera angle follows the uptilt (FPV ANGLE MIX mode)
    L.cameraAnglePending |= done;
    bool armed = false;
    if (L.cameraAnglePending && L.droneExists) {
        FlightSnapshot prev, cur;
        double prevWall, curWall;
        L.server->snapshots(prev, prevWall, cur, curWall);
        armed = cur.armed;
    }
    if (L.cameraAnglePending && !armed) {
        syncBetaflightCameraAngle();
        L.cameraAnglePending = false;
    }
    if (L.cameraAnglePending) ImGui::TextDisabled("Betaflight's FPV camera angle follows when you disarm");
    sectionTitle("Chase camera");
    bool chaseDone = false;
    ui::sliderFloat("Distance behind (m)", &L.settings.chaseDistance, 0.5f, 6.0f, "%.1f");
    chaseDone |= ImGui::IsItemDeactivatedAfterEdit();
    ui::sliderFloat("Height above (m)", &L.settings.chaseHeight, 0.0f, 3.0f, "%.2f");
    chaseDone |= ImGui::IsItemDeactivatedAfterEdit();
    ui::sliderFloat("Follow", &L.settings.chaseFollow, 1.0f, 30.0f, "%.0f");
    chaseDone |= ImGui::IsItemDeactivatedAfterEdit();
    ImGui::TextDisabled("Higher: tighter on the heading.");
    if (chaseDone) saveSettings();
    if (ImGui::Button("Chase camera defaults")) {
        const Settings d;
        L.settings.chaseDistance = d.chaseDistance;
        L.settings.chaseHeight = d.chaseHeight;
        L.settings.chaseFollow = d.chaseFollow;
        saveSettings();
    }
    sectionTitle("Sound");
    if (ui::sliderFloat("Motor sound volume", &L.settings.audioVolume, 0, 1.5f)) fpv_audio_set_volume(L.settings.audioVolume);
    if (ImGui::IsItemDeactivatedAfterEdit()) saveSettings();
    ImGui::TextDisabled("With the beeper switch's beeps: the ESCs beep through the motors.");
    if (ui::sliderFloat("Beep volume", &L.settings.beepVolume, 0, 1.5f)) fpv_audio_set_beep_volume(L.settings.beepVolume);
    if (ImGui::IsItemDeactivatedAfterEdit()) saveSettings();
    ImGui::TextDisabled("Betaflight's other beeps: arming, low battery, failsafe.");
    if (ui::sliderFloat("Wind noise volume", &L.settings.windNoiseVolume, 0, 1.5f))
        fpv_audio_set_wind_noise_volume(L.settings.windNoiseVolume);
    if (ImGui::IsItemDeactivatedAfterEdit()) saveSettings();
    ImGui::TextDisabled("The air over the camera's microphone, heard onboard: louder with airspeed and throttle.");
    const char *hearModes[] = {"Auto", "The drone", "The pilot"};
    int hear = (int)L.settings.hearFrom;
    if (ui::combo("Hear the drone from", &hear, hearModes, 3)) {
        L.settings.hearFrom = (HearFrom)hear;
        saveSettings();
    }
    if (L.settings.hearFrom == HearFrom::Auto)
        ImGui::TextDisabled(hearsFromPilot() ? "Auto: from the pilot, in this view." : "Auto: onboard, in this view.");
    ImGui::TextDisabled("From the pilot, the drone is quieter far away and behind walls, with echoes and Doppler.");
    ImGui::TextDisabled("Games that support it hear their own sounds from the pilot too.");
    sectionTitle("Video feed");
    const fpv_frame &f = L.lastFrame;
    const fpv_video_feed &vf = f.video_feed;
    const bool analog = !p.vtx.digital;
    if (!(L.config.flags & FPV_INIT_VIDEO_FEED)) {
#if defined(__vita__)
        ImGui::TextDisabled("Video noise and camera resolution: not on the PS Vita");
#else
        ImGui::TextDisabled("Video noise and camera resolution: not drawn by this game");
#endif
    } else {
        bool vLocked = cheatsLocked(), vNoise = true;
        ImGui::BeginDisabled(vLocked);
        if (ui::checkbox(analog ? "Analog video noise" : "Digital link breakup", vLocked ? &vNoise : &L.settings.videoNoise) &&
            !vLocked)
            saveSettings();
        ImGui::EndDisabled();
        ImGui::TextDisabled(analog ? "Snow, sparkles, torn and rolling lines, colour loss: with range, walls, "
                                     "flips, speed, crashes and motor noise."
                                   : p.vtx.freezes ? "A softer picture as the bitrate drops (a yellow line at the bottom), "
                                                     "then a held picture until the link is back (red). The OSD lags, "
                                                     "holds and goes with it."
                                                   : "Broken blocks, frozen frames and a mangled OSD when the link is weak.");
        bool vRes = true;
        ImGui::BeginDisabled(vLocked);
        if (ui::checkbox("Camera resolution and aspect", vLocked ? &vRes : &L.settings.videoResolution) && !vLocked)
            saveSettings();
        ImGui::EndDisabled();
        if (vLocked) lockedNote();
        ImGui::TextDisabled("The picture at the feed's resolution and the camera's aspect, with black bars.");
    }
    char aspect[16];
    float a = p.camera.aspect;
    std::snprintf(aspect, sizeof aspect, std::fabs(a - 4.0f / 3) < 0.02f ? "4:3" : std::fabs(a - 16.0f / 9) < 0.02f ? "16:9" : "%.2f:1", a);
    const char *system = vf.system == FPV_VIDEO_PAL ? "PAL" : vf.system == FPV_VIDEO_NTSC ? "NTSC" : "digital";
    char shown[32] = "";
    float d = p.camera.displayAspect;
    if (d > 0.5f && std::fabs(d - a) > 0.02f)
        std::snprintf(shown, sizeof shown, std::fabs(d - 1.5f) < 0.02f ? ", shown 3:2" : ", shown %.2f:1", d);
    ImGui::Text("Camera  %s, %s%s %s", p.camera.model.empty() ? "generic" : p.camera.model.c_str(), aspect, shown, system);
    if (analog)
        ImGui::Text("Feed    %u x %u, %.0f TVL camera, about %.0f TVL through the link", vf.raster_width,
                    vf.raster_height, p.camera.tvl, vf.luma_cycles * 2 / std::max(a, 0.1f));
    else
        ImGui::Text("Feed    %u x %u at %.0f fps", vf.raster_width, vf.raster_height, p.vtx.fps);
    ImGui::Text("VTX     %s, %.0f mW", p.vtx.name.empty() ? (analog ? "analog" : "digital") : p.vtx.name.c_str(), p.vtx.powerMw);
    ImGui::Text("Link    %.0f dBm, %s %.0f dB", vf.rssi_dbm, analog ? "CNR" : "margin",
                analog ? vf.cnr_db : vf.rssi_dbm - p.vtx.sensitivityDbm);
    ImGui::TextDisabled(analog ? "Sparkles start near 10 dB CNR, sync is lost below about -2 dB."
                               : "The picture breaks up near 0 dB margin.");
    sectionTitle("Collision view");
    if (cheatsLocked()) {
        ImGui::TextDisabled("Show collision: locked, it sees through walls (cheats are off, Fly tab).");
    } else {
        m_collision.ui();
    }
}

// --- Replay (D52) ---------------------------------------------------------------------

static std::string clockText(double seconds) {
    int s = (int)std::max(0.0, seconds);
    char buf[32];
    if (s >= 3600) std::snprintf(buf, sizeof buf, "%d:%02d:%02d", s / 3600, s / 60 % 60, s % 60);
    else std::snprintf(buf, sizeof buf, "%d:%02d", s / 60, s % 60);
    return buf;
}

static const char *markerName(uint32_t kind) {
    switch (kind) {
    case FPV_MARKER_ARM: return "Armed";
    case FPV_MARKER_DISARM: return "Disarmed";
    case FPV_MARKER_IMPACT: return "Impact";
    case FPV_MARKER_CRASH: return "Crash";
    case FPV_MARKER_PORTAL: return "Portal";
    case FPV_MARKER_RESPAWN: return "Respawn";
    case FPV_MARKER_DETONATION: return "Detonation";
    default: return "Marker";
    }
}

static std::string flightTitle(const RecordingMeta &m) {
    char when[32] = "";
    std::time_t t = (std::time_t)m.recordedAt;
    if (std::tm *tm = std::localtime(&t)) std::strftime(when, sizeof when, "%Y-%m-%d %H:%M", tm);
    std::string s = std::string(when) + "  " + clockText(m.end - m.start) + "  " + m.quad;
    if (!m.title.empty()) s = m.title + "  " + s;
    if (!m.level.empty()) s += ", " + m.level;
    if (m.cheats) s += "  (cheats)";
    return s;
}

void Overlay::tabReplay() {
    Lib &L = lib();
    Settings &st = L.settings;
    sectionTitle("Recording");
    bool changed = false;
    if (ui::checkbox("Record flights", &st.recordFlights)) changed = true;
    ImGui::TextDisabled("Every flight is saved once you disarm (arming again within 15 s carries it on), from 2 s "
                        "before arming to 1.5 s after the disarm. Nothing goes over the network.");
    if (st.recordFlights) {
        ui::sliderFloat("In memory (min)", &st.recordMemoryMinutes, 1, 30, "%.0f");
        changed |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::TextDisabled("Kept in memory as you fly; a longer flight goes on to disk and is saved whole.");
        ui::sliderInt("On disk (MB)", &st.recordDiskMb, 20, 4000);
        changed |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::TextDisabled("Past this, the oldest flights go. Kept flights are apart: never deleted, not counted.");
    }
    if (changed) {
        st.recordMemoryMinutes = std::clamp(st.recordMemoryMinutes, 1.0f, 30.0f);
        st.recordDiskMb = std::clamp(st.recordDiskMb, 20, 4000);
        applyRecorderSettings();
        saveSettings();
    }
    const std::vector<RecordingMeta> &list = recordingList(false);
    uint64_t onDisk = 0, kept = 0;
    for (const RecordingMeta &m : list) (m.kept ? kept : onDisk) += m.fileSize;
    if (st.recordFlights)
        ImGui::Text("Memory %s (%.1f MB), disk %.1f of %d MB, kept %.1f MB",
                    clockText(L.recorder.bufferedSeconds()).c_str(), L.recorder.bufferedBytes() / 1048576.0,
                    onDisk / 1048576.0, st.recordDiskMb, kept / 1048576.0);
    ImGui::BeginDisabled(!st.recordFlights || (L.replay.playing && !L.replay.ghost));  // a ghost: a live flight
    if (ImGui::Button("Save flight")) {
        std::string path = L.recorder.save();
        L.recorder.flush();
        m_replayNote = path.empty() ? "Nothing to save: fly first." : "Kept: " + pathToUtf8(pathFromUtf8(path).filename());
        recordingList(true);
    }
    ImGui::EndDisabled();
    ImGui::TextDisabled("Keeps the flight now (or the last one), apart from the size limit. Bind a key or switch to it in "
                        "Controls or Radio.");
    if (!m_replayNote.empty()) ImGui::TextUnformatted(m_replayNote.c_str());

    if (L.replay.playing) {
        ImGui::PushID("player");
        replayPlayer();
        ImGui::PopID();
    }

    // the kept flights and the recent ones (cleaned up past the limit), apart
    auto flightList = [&](const char *id, bool keptOnes) {
        size_t n = 0;
        for (const RecordingMeta &m : list) n += m.kept == keptOnes;
        if (n == 0) {
            ImGui::TextDisabled(keptOnes ? "None yet: Keep a flight, name it, or use \"Save flight\"."
                                         : "No flights yet.");
            return;
        }
        float line = ImGui::GetTextLineHeightWithSpacing();
        float h = std::min(line * (float)std::min<size_t>(n, 6) + line * 0.5f,
                           std::max(ImGui::GetContentRegionAvail().y * 0.35f, line * 3));
        if (ImGui::BeginChild(id, ImVec2(0, h), ImGuiChildFlags_Borders)) {
            beginWrap();
            for (size_t i = 0; i < list.size(); i++) {
                if (list[i].kept != keptOnes) continue;
                std::string label = flightTitle(list[i]) + "##f" + std::to_string(i);
                if (ui::selectable(label.c_str(), list[i].path == m_replayPick)) {
                    m_replayPick = list[i].path;
                    m_replayDelete.clear();
                }
            }
            ImGui::PopTextWrapPos();
        }
        ImGui::EndChild();
    };
    sectionTitle("Kept flights");
    flightList("kept", true);
    sectionTitle("Recent flights");
    ImGui::TextDisabled("The oldest go past the size limit.");
    flightList("recent", false);
    if (!list.empty()) ImGui::TextDisabled("%s", fpv_recording_directory());
    const RecordingMeta *pick = nullptr;
    for (const RecordingMeta &m : list)
        if (m.path == m_replayPick) pick = &m;
    if (pick) {
        const RecordingMeta m = *pick;  // the list may be read again below
        ImGui::PushID("picked");
        // its name: typed here, saved with Enter or the button
        if (m_replayTitleFor != m.path) {
            m_replayTitleFor = m.path;
            std::snprintf(m_replayTitle, sizeof m_replayTitle, "%s", m.title.c_str());
        }
        ui::fitLabel("Name");
        bool enter = ImGui::InputText("Name", m_replayTitle, sizeof m_replayTitle, ImGuiInputTextFlags_EnterReturnsTrue);
        bool changedName = m.title != m_replayTitle;
        ImGui::BeginDisabled(!changedName);
        if ((ImGui::Button("Rename") || enter) && changedName) {
            std::string error, to = renameRecording(m.path, m_replayTitle, error);
            if (to.empty()) {
                m_replayNote = "Not renamed: " + error;
            } else {
                m_replayNote.clear();
                m_replayPick = m_replayTitleFor = to;
            }
            recordingList(true);
        }
        ImGui::EndDisabled();
        ImGui::TextDisabled("A named flight is kept.");
        ImGui::Text("%s, %s", m.quad.c_str(), clockText(m.end - m.start).c_str());
        ImGui::TextDisabled("%s, libfpv %s, %.1f MB", m.hostName.empty() ? "libfpv" : m.hostName.c_str(),
                            m.libfpvVersion.c_str(), m.fileSize / 1048576.0);
        std::string bbl = blackboxPath(m.path);
        std::error_code bec;
        bool hasBbl = std::filesystem::exists(pathFromUtf8(bbl), bec);
        if (hasBbl)
            ImGui::TextDisabled("Blackbox log: %s, next to it (Blackbox Explorer opens it).",
                                pathToUtf8(pathFromUtf8(bbl).filename()).c_str());
        const bool playLocked = replayLockedByCheats();
        ImGui::BeginDisabled(!L.droneExists);
        ImGui::BeginDisabled(playLocked);
        if (ImGui::Button("Play")) {
            if (fpv_replay_play(m.path.c_str()) == FPV_OK) m_replayNote.clear();
            else m_replayNote = fpv_last_error();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (ImGui::Button("Fly with it")) {
            if (fpv_replay_ghost(m.path.c_str()) == FPV_OK) m_replayNote.clear();
            else m_replayNote = fpv_last_error();
        }
        ImGui::EndDisabled();
        ImGui::SameLine();
        if (!m.kept && ImGui::Button("Keep")) {
            std::string error, to = keepRecording(m.path, error);
            m_replayNote = to.empty() ? "Not kept: " + error : "Kept: " + pathToUtf8(pathFromUtf8(to).filename());
            if (!to.empty()) m_replayPick = to;
            recordingList(true);
        }
        if (!m.kept) ImGui::SameLine();
#if defined(__EMSCRIPTEN__)
        if (ImGui::Button("Download")) {
            std::string name = pathToUtf8(pathFromUtf8(m.path).filename());
            libfpv_web_download(m.path.c_str(), name.c_str());
        }
        ImGui::SameLine();
        if (hasBbl && ImGui::Button("Blackbox")) {
            std::string name = pathToUtf8(pathFromUtf8(bbl).filename());
            libfpv_web_download(bbl.c_str(), name.c_str());
        }
        if (hasBbl) ImGui::SameLine();
#endif
        if (m_replayDelete != m.path) {
            if (ImGui::Button("Delete")) m_replayDelete = m.path;
        } else {
            if (ImGui::Button("Delete it")) {
                if (fpv_recording_delete(m.path.c_str()) != FPV_OK) m_replayNote = fpv_last_error();
                m_replayDelete.clear();
                m_replayPick.clear();
                recordingList(true);
            }
            ImGui::SameLine();
            if (ImGui::Button("Cancel")) m_replayDelete.clear();
        }
        if (!L.droneExists) ImGui::TextDisabled("A replay plays in the drone's place: spawn one first.");
        if (playLocked) ImGui::TextDisabled("Disarm to play it: cheats are off, and a replay pauses the flight.");
        if (m.cheats) ImGui::TextDisabled("Flown with cheats on.");
        ImGui::TextDisabled("Fly with it: you fly, the recorded drone flies next to you as a ghost.");
        ImGui::PopID();
    }
    replayCameraSection();
}

void Overlay::replayPlayer() {
    Lib &L = lib();
    Lib::Replay &R = L.replay;
    sectionTitle(R.ghost ? "Ghost" : "Replay");
    const RecordingMeta &m = R.rec->meta();
    ImGui::TextUnformatted(flightTitle(m).c_str());
    if (ImGui::Button(R.paused ? "Play" : "Pause")) fpv_replay_set_paused(R.paused ? 0 : 1);
    ImGui::SameLine();
    if (ImGui::Button("Stop")) {
        fpv_replay_stop();
        return;
    }
    ImGui::SameLine();
    if (ImGui::Button("-5 s")) fpv_replay_seek(R.time - 5);
    ImGui::SameLine();
    if (ImGui::Button("+5 s")) fpv_replay_seek(R.time + 5);
    float dur = (float)R.rec->duration();
    float t = (float)R.time;
    std::string at = clockText(R.time) + " / " + clockText(dur);
    if (ui::sliderFloat("Time", &t, 0, std::max(dur, 0.01f), at.c_str())) fpv_replay_seek(t);
    float speed = R.speed;
    if (ui::sliderFloat("Speed", &speed, 0.1f, 4.0f, "%.2fx", ImGuiSliderFlags_Logarithmic)) fpv_replay_set_speed(speed);
    if (ImGui::Button("1x")) fpv_replay_set_speed(1);
    ImGui::SameLine();
    if (ImGui::Button("0.25x")) fpv_replay_set_speed(0.25f);
    if (!m.markers.empty() && ui::collapsingHeader("Markers")) {
        for (size_t i = 0; i < m.markers.size(); i++) {
            const rec::MarkerRec &k = m.markers[i];
            char label[96];
            double when = std::max(0.0, k.simTime - m.start);
            if (k.kind == FPV_MARKER_IMPACT)
                std::snprintf(label, sizeof label, "%s  %s, %.1f m/s##mk%zu", clockText(when).c_str(), markerName(k.kind),
                              k.value, i);
            else
                std::snprintf(label, sizeof label, "%s  %s##mk%zu", clockText(when).c_str(), markerName(k.kind), i);
            if (ui::selectable(label, false)) fpv_replay_seek(std::max(0.0, when - 1.0));
        }
    }
    ImGui::TextDisabled(R.ghost ? "You fly on; a respawn starts the ghost again."
                                : "The game is paused while a replay plays; stop it to fly on.");
}

void Overlay::replayCameraSection() {
    Lib &L = lib();
    Settings &st = L.settings;
    sectionTitle("Replay camera");
    bool save = false;
    const char *cams[] = {"Goggles (DVR)", "Free camera"};
    int cam = st.replayCamera == FPV_CAMERA_FREE ? 1 : 0;
    if (ui::combo("Camera", &cam, cams, 2)) {
        st.replayCamera = cam == 1 ? FPV_CAMERA_FREE : FPV_CAMERA_FPV;
        L.replay.freeValid = false;  // starts at the chase camera, looking at the drone
        save = true;
    }
    ImGui::TextDisabled("%s", cam == 1 ? "Fly around the replay, paused too: close this window first."
                                       : "What the goggles showed, with the OSD and the video link.");
    if (cam == 1) {
        bulletText("W A S D: forwards, back and sideways; Space up, Ctrl down");
        bulletText("Shift: faster; Alt: slower");
        bulletText("Mouse: look around");
        bulletText("Radio: left stick moves, right stick looks");
        ImGui::TextDisabled("The throttle moves it from where it was when the free camera started.");
        ui::sliderFloat("Speed (m/s)", &st.freeCameraSpeed, 1, 60, "%.0f", ImGuiSliderFlags_Logarithmic);
        save |= ImGui::IsItemDeactivatedAfterEdit();
        ui::sliderFloat("Mouse", &st.freeMouse, 0.1f, 5, "%.1f", ImGuiSliderFlags_Logarithmic);
        save |= ImGui::IsItemDeactivatedAfterEdit();
        if (ImGui::Button("Back to the drone")) L.replay.freeValid = false;
    }
    if (save) saveSettings();
}

void Overlay::tabControls() {
    Lib &L = lib();
    ImGui::Text("Open/close this overlay: %s (Esc closes it too)", keyName(L.settings.overlayToggleKey));
    ImGui::SameLine();
    if (m_rebindingToggle) {
        ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1), "press a key (Esc cancels)");
    } else if (ImGui::Button("Change")) {
        m_rebindingToggle = true;
    }
    sectionTitle("Keyboard (degraded fallback)");
    bool radio = L.input.status().radioDetected;
    bool hoverOn = L.settings.keyboardHover == KeyboardHover::On ||
                   (L.settings.keyboardHover == KeyboardHover::Auto && !radio);
    if (hoverOn)
        bulletText("W: climb, S: cut throttle, neither (or both): hover");
    else
        bulletText("W / S: throttle up / down");
    bulletText("A / D: yaw (grows while held)");
    bulletText("Arrow keys: pitch and roll (self-level mode)");
    bulletText("Enter: arm / disarm, B: beeper, T: turtle mode on / off");
    const char *hoverModes[] = {"Auto", "On", "Off"};
    int hoverMode = (int)L.settings.keyboardHover;
    if (ui::combo("Automatic hover throttle", &hoverMode, hoverModes, 3)) {
        L.settings.keyboardHover = (KeyboardHover)hoverMode;
        L.input.setKeyboardHover(L.settings.keyboardHover);
        saveSettings();
    }
    if (L.settings.keyboardHover == KeyboardHover::Auto)
        ImGui::TextDisabled(radio ? "Auto: off, a radio is connected." : "Auto: on while no radio is connected.");
    if (hoverOn) {
        if (ui::sliderFloat("W throttle exponent", &L.settings.keyboardThrottleExpo, 0.5f, 10.0f, "%.1f"))
            L.input.setKeyboardThrottleExpo(L.settings.keyboardThrottleExpo);
        if (ImGui::IsItemDeactivatedAfterEdit()) saveSettings();
        ImGui::TextDisabled("How fast W raises the throttle from hover to full. The hover throttle is learned in flight.");
    }
    if (ui::sliderFloat("A / D yaw exponent", &L.settings.keyboardYawExpo, 0.5f, 20.0f, "%.1f"))
        L.input.setKeyboardYawExpo(L.settings.keyboardYawExpo);
    if (ImGui::IsItemDeactivatedAfterEdit()) saveSettings();
    ImGui::TextDisabled("How fast A / D raise the yaw from a slow turn to full.");
    sectionTitle("Gamepad (degraded fallback)");
    bulletText("Left stick up: throttle (centre = idle), left stick sideways: yaw");
    bulletText("Right stick: pitch and roll (self-level mode)");
    bulletText("A / Cross: arm / disarm, B / Circle: beeper, Y / Triangle: turtle mode on / off");
    ImGui::TextWrapped("For real FPV flying use a radio in USB joystick mode: see the Radio tab.");
    gameControlsSection();
}

void Overlay::tabConfigurator() {
    configuratorConnection();
    // libfpv's own, for every quad (settings.json): off by default
    sectionTitle("Power-up");
    Lib &L = lib();
    if (ui::checkbox("Boot logo on every spawn", &L.settings.bootLogoOnSpawn)) {
        applySimOptions();
        saveSettings();
    }
    ImGui::TextDisabled("Betaflight's logo for its first 4 seconds, as a real quad shows at power-up.");
}

void Overlay::configuratorConnection() {
    fpv_configurator_info info{};
    info.struct_size = sizeof(info);
    fpv_configurator_get_info(&info);
    if (!info.enabled) {
#if defined(__EMSCRIPTEN__)
        ImGui::TextWrapped(
            "Betaflight Configurator cannot connect to a game running in a web browser: browsers do not let a page "
            "accept connections. Every setting is still Betaflight's own: use the other tabs, the CLI tab (the "
            "Betaflight CLI, or paste a `diff all`), or the desktop version of this game for the Configurator.");
#elif defined(__vita__)
        ImGui::TextWrapped(
            "Betaflight Configurator cannot connect to this game. Every setting is still Betaflight's own: use the "
            "other tabs or the CLI tab (the Betaflight CLI, or paste a `diff all`).");
#else
        ImGui::TextWrapped("The Configurator connection is disabled by the game.");
#endif
        return;
    }
    ConfiguratorLan lan = lib().server->configuratorLan();
    if (lan.available) {
        tabConfiguratorLan(info, lan);
        return;
    }
    ImGui::Text("Address: %s", info.url);
    ImGui::SameLine();
    if (ImGui::SmallButton("Copy")) ImGui::SetClipboardText(info.url);
    ImGui::Text("Connected: %s", info.client_count > 0 ? "yes" : "no");
    sectionTitle("Connect Betaflight Configurator");
    ImGui::TextWrapped("1. Open Betaflight Configurator (app.betaflight.com).");
    ImGui::TextWrapped("2. In Options, enable \"Expert mode\", then \"manual connection mode\".");
    ImGui::TextWrapped("3. Choose \"Manual Selection\", enter %s as the Port and press Connect.", info.url);
    ImGui::TextWrapped("Everything you change there is the same configuration as this overlay. Keep the motor "
                       "protocol on DShot (or PWM) and ARM on AUX1.");
    if (ImGui::Button("Reboot Betaflight")) {
        lib().server->reboot();
    }
}

// The port opened on demand on the local network (the PS Vita): the
// Configurator runs on a computer on the same network.
void Overlay::tabConfiguratorLan(const fpv_configurator_info &info, const ConfiguratorLan &lan) {
    if (!lan.open) {
        ImGui::TextWrapped("Connect Betaflight Configurator from a computer on the same Wi-Fi network: open "
                           "Betaflight's port on the local network, then connect to the address shown here.");
        ImGui::TextWrapped("While it is open, anyone on that network can change this quad's setup. It closes "
                           "when the game quits.");
        if (ImGui::Button("Open the port on the local network")) lib().server->setConfiguratorLan(true);
        if (!lan.error.empty()) ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.4f, 1.0f), "%s", lan.error.c_str());
        return;
    }
    ImGui::Text("Address: %s", info.url);
    ImGui::Text("Connected: %s", info.client_count > 0 ? "yes" : "no");
    if (ImGui::Button("Close the port")) lib().server->setConfiguratorLan(false);
    sectionTitle("Connect Betaflight Configurator");
    ImGui::TextWrapped("On a computer on the same network:");
    ImGui::TextWrapped("1. Run a relay from that computer's localhost to this address (app.betaflight.com is a "
                       "secure page, which may only connect to its own computer), such as websocat:");
    ImGui::Indent();
    ImGui::TextWrapped("websocat -E -b ws-l:127.0.0.1:%d %s", info.port, info.url);
    ImGui::Unindent();
    ImGui::TextWrapped("2. Open app.betaflight.com. In Options, enable \"Expert mode\", then \"manual connection "
                       "mode\", choose \"Manual Selection\" and enter ws://localhost:%d as the port.", info.port);
    ImGui::TextWrapped("3. Press Connect.");
    ImGui::TextWrapped("Everything you change there is the same configuration as this overlay. Keep the motor "
                       "protocol on PWM and ARM on AUX1.");
    if (ImGui::Button("Reboot Betaflight")) {
        lib().server->reboot();
    }
}

namespace {

#define FPV_STR2(x) #x
#define FPV_STR(x) FPV_STR2(x)

// Platform, architecture, compiler, configuration and input of this binary.
std::string buildFlavour() {
    std::string s;
#if defined(__EMSCRIPTEN__)
    s = "Web (WebAssembly)";
#elif defined(__vita__)
    s = "PS Vita";
#elif defined(_WIN32)
    s = "Windows";
#elif defined(__APPLE__)
    s = "macOS";
#elif defined(__linux__)
    s = "Linux";
#else
    s = "Unknown OS";
#endif
#if defined(__x86_64__) || defined(_M_X64)
    s += " x86_64";
#elif defined(__aarch64__) || defined(_M_ARM64)
    s += " arm64";
#elif defined(__i386__) || defined(_M_IX86)
    s += " x86";
#elif defined(__wasm32__)
    s += " wasm32";
#endif
#if defined(__apple_build_version__)
    s += ", Apple Clang " __clang_version__;
#elif defined(__clang__)
    s += ", Clang " __clang_version__;
#elif defined(__GNUC__)
    s += ", GCC " __VERSION__;
#elif defined(_MSC_VER)
    s += ", MSVC " FPV_STR(_MSC_VER);
#endif
    while (!s.empty() && s.back() == ' ') s.pop_back();  // __clang_version__ may end in a space
#if defined(LIBFPV_BUILD_CONFIG)
    s += ", " FPV_STR(LIBFPV_BUILD_CONFIG);
#elif defined(NDEBUG)
    s += ", Release";
#else
    s += ", Debug";
#endif
#if defined(LIBFPV_WITH_SDL)
    s += ", SDL3 input";
#elif defined(__EMSCRIPTEN__)
    s += ", Gamepad API input";
#elif defined(__vita__)
    s += ", SceCtrl input";
#else
    s += ", no device input";
#endif
    return s;
}

std::string refText(const GitRef &r) {
    std::string s = r.hash;
    if (r.dirty) s += " (dirty)";
    return s;
}

std::string patchedRefText(const GitRef &r, int patches) {
    std::string s = refText(r);
    if (patches > 0) s += " + " + std::to_string(patches) + " libfpv patches";
    if (r.date[0]) s += std::string(", ") + r.date;
    return s;
}

// one "label: value" row; empty values are skipped
void infoRow(std::string &copy, const char *label, const std::string &value) {
    if (value.empty()) return;
    ImGui::TextDisabled("%s", label);
    ImGui::SameLine(150 * ImGui::GetFontSize() / 13.0f);
    ImGui::TextWrapped("%s", value.c_str());
    copy += std::string(label) + ": " + value + "\n";
}

void linkRow(std::string &copy, const char *label, const std::string &url) {
    if (url.empty()) return;
    ImGui::TextDisabled("%s", label);
    ImGui::SameLine(150 * ImGui::GetFontSize() / 13.0f);
    ImGui::TextLinkOpenURL(url.c_str());
    copy += std::string(label) + ": " + url + "\n";
}

void credit(const char *name, const char *license, const char *what) {
    ImGui::Bullet();
    ImGui::TextWrapped("%s (%s): %s", name, license, what);
}

// The creator's Patreon: its link, a QR code of it and a button opening it.
void patreonLink(float scale) {
    static const char *const kUrl = "https://patreon.com/Hammerill";
    ImGui::TextLinkOpenURL(kUrl);
    ImGui::Spacing();

    // QR code of kUrl (version 3-M, 29x29, no quiet zone; '#' is dark),
    // made with Python's qrcode: QRCode(error_correction=ERROR_CORRECT_M,
    // border=0), add_data(url), make(fit=True), get_matrix()
    static const char *const kQr[] = {
        "####### #### ###  #   #######",
        "#     # # #  ###   #  #     #",
        "# ### # ##  ###    #  # ### #",
        "# ### #  #    ## #  # # ### #",
        "# ### # ## ### #  ##  # ### #",
        "#     #   #####  #    #     #",
        "####### # # # # # # # #######",
        "          #   #    ##        ",
        "#  ###### ########   #  # ###",
        "## ##      #  #   #    ## ## ",
        "### ### #  ## #  #     #  #  ",
        "##  #   ### # ## # #######  #",
        "# #  ## # #  ##     # #     #",
        "     # #  # #       # #######",
        "# ### # ####  ## ####   # # #",
        " ## ## ## #  ## # #  # ## # #",
        " # # ###  ##   #   ##    #   ",
        "## # # #### #     ###   # ## ",
        "## # ####  # ## ####    ##  #",
        "## ###   ##  # ##     # ###  ",
        "##    #  # # #   #  ######## ",
        "        ## # #  ### #   ##   ",
        "####### ###### ### ## # ##   ",
        "#     # # #  #  #####   #  ##",
        "# ### # ## # # ##  #######   ",
        "# ### # ## #### ###        # ",
        "# ### #   ## ## #  # # ## ###",
        "#     #    #   #  #  #  ### #",
        "####### ####  #  #########   ",
    };
    const int n = (int)(sizeof kQr / sizeof kQr[0]), quiet = 4;
    const float cell = std::max(1.0f, std::floor(4 * scale));
    const float side = (n + 2 * quiet) * cell;
    ImVec2 p = ImGui::GetCursorScreenPos();
    p.x = std::floor(p.x);
    p.y = std::floor(p.y);
    ImDrawList *dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + side, p.y + side), IM_COL32_WHITE);
    for (int y = 0; y < n; y++)
        for (int x = 0; x < n; x++)
            if (kQr[y][x] == '#') {
                ImVec2 a(p.x + (quiet + x) * cell, p.y + (quiet + y) * cell);
                dl->AddRectFilled(a, ImVec2(a.x + cell, a.y + cell), IM_COL32_BLACK);
            }
    ImGui::Dummy(ImVec2(side, side));
    ImGui::Spacing();
    if (ImGui::Button("Open Patreon")) {
        ImGuiPlatformIO &pio = ImGui::GetPlatformIO();
        if (!pio.Platform_OpenInShellFn || !pio.Platform_OpenInShellFn(ImGui::GetCurrentContext(), kUrl))
            FPV_LOGW("overlay: couldn't open %s", kUrl);
    }
}

}  // namespace

void Overlay::tabAbout() {
    Lib &L = lib();
    const BuildInfo &b = buildInfo();
    std::string copy;  // what "Copy build info" puts on the clipboard

    sectionTitle("libfpv");
    copy += "libfpv\n";
    infoRow(copy, "Version", b.version);
    infoRow(copy, "Commit", refText(b.libfpv));
    infoRow(copy, "Commit date", b.libfpv.date);
    infoRow(copy, "Build date", b.buildDate);
    infoRow(copy, "Built for", buildFlavour());
    linkRow(copy, "Project", "https://github.com/hammerill/libfpv");

    if (!L.hostTitle.empty() || !L.hostName.empty() || !L.hostBuild.empty() || !L.hostUrl.empty()) {
        sectionTitle("Game integration");
        copy += "\nGame integration\n";
        // The title as players know it; the short name (the recordings
        // folder's) under it, or alone from a host without a title.
        infoRow(copy, "Name", L.hostTitle.empty() ? L.hostName : L.hostTitle);
        if (!L.hostTitle.empty()) infoRow(copy, "Short name", L.hostName);
        infoRow(copy, "Build", L.hostBuild);
        linkRow(copy, "Project", L.hostUrl);
    }

    sectionTitle("Simulation core");
    copy += "\nSimulation core\n";
    infoRow(copy, "Betaflight", patchedRefText(b.betaflight, b.betaflightPatches));
    infoRow(copy, "SimITL", patchedRefText(b.simitl, b.simitlPatches));
    infoRow(copy, "Dear ImGui", IMGUI_VERSION);

    ImGui::Spacing();
    if (ImGui::Button("Copy build info")) ImGui::SetClipboardText(copy.c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("(paste it into bug reports)");

    sectionTitle("Supporters");
    ImGui::TextWrapped("The supporters of libfpv's creator on Patreon (1 euro / month tier):");
    ImGui::Spacing();
    if (kSupporters[0])
        ImGui::TextWrapped("%s", kSupporters);
    else
        ImGui::TextDisabled("None for now. You can become the first one!");
    ImGui::Spacing();
    patreonLink(m_scale);

    // the drone's armed time (Betaflight's OSD armed timer), kept across
    // every libfpv game in the shared data folder
    sectionTitle("Time on sticks");
    const TimeOnSticks &t = L.timeOnSticks;
    bulletText("Across all libfpv games: %s", formatStickTime(t.allGames()).c_str());
    bulletText("In %s: %s", t.title().c_str(), formatStickTime(t.thisGame()).c_str());
    if (ui::collapsingHeader("Other libfpv games")) {
        std::vector<TimeOnSticks::Game> others = t.others();
        for (const TimeOnSticks::Game &g : others) bulletText("%s: %s", g.title.c_str(), formatStickTime(g.seconds).c_str());
        if (others.empty()) ImGui::TextDisabled("None yet: fly in another libfpv game and it shows here.");
    }

    sectionTitle("Credits and licenses");
    ImGui::TextWrapped("libfpv is free software under GPL-3.0-or-later. It embeds Betaflight, so every game mod that "
                       "includes it is distributed under GPL-3.0-compatible terms.");
    ImGui::Spacing();
    credit("Betaflight", "GPL-3.0", "the flight controller firmware flying the drone");
    credit("SimITL by AJ92", "GPL-3.0", "runs Betaflight in the loop with the simulated quad");
    credit("Dear ImGui", "MIT", "this overlay");
#if defined(LIBFPV_WITH_SDL)
    credit("SDL3", "zlib", "radios and gamepads");
#endif
#if !defined(__EMSCRIPTEN__) && !defined(__vita__)
    credit("libwebsockets", "MIT", "the Betaflight Configurator connection");
#endif
    credit("{fmt}", "MIT", "text formatting");
    credit("nlohmann/json", "MIT", "presets and settings");
    credit("Zstandard", "BSD-3-Clause", "flight recordings");
}

// FPV_INIT_KAMIKAZE_PROMOTE: the tab points to the mod's Kamikaze version.
void Overlay::tabKamikazePromote() {
    ImGui::TextWrapped("libfpv is a 100%% open source and free project.");
    ImGui::Spacing();
    ImGui::TextWrapped("To support the creator, you can download the Kamikaze version of this mod on their Patreon.");
    ImGui::Spacing();
    ImGui::TextWrapped("The Kamikaze build will include bomb switches & safety features, detonation on impact or a "
                       "button, and different views of the explosion. Not designed for military use.");
    ImGui::Spacing();
    ImGui::TextWrapped("By the way, you can subscribe to the Patreon to have early access to future FPV drone mods "
                       "for other games, and to be present in the priority queue of asking the next game to mod.");
    ImGui::Spacing();
    ImGui::TextWrapped("Your contribution will help libfpv thrive and be integrated into other video games.");
    ImGui::Spacing();
    patreonLink(m_scale);
}

// --- hints and notices -----------------------------------------------------------

// The one-time hints, in the order their boxes take turns (one at a time).
// Each shows once its situation has lasted `after` seconds (Lib::hints,
// frame.cpp), long enough that it is not a moment's trouble but something
// in the player's way. With the overlay closed its box stays up while the
// situation lasts and `kHintLinger` after; it goes for good when the
// player presses "Got it" in the overlay (Settings::hintsSeen).
enum HintId {
    kHintCrashed,
    kHintArming,
    kHintUpsideDown,
    kHintBattery,
    kHintSignalLost,
    kHintPilotView,
    kHintNoRespawn,
    kHintBombSwitches,
    kHintAbandoned,
    kHintConfigurator
};
struct HintDef {
    const char *name;  // Settings::hintsSeen
    int notice;        // fpv_overlay_notice
    float after;
};
static const HintDef kHints[] = {
    {"crashed", FPV_OVERLAY_NOTICE_CRASHED, 10.0f},
    // the arm switch held on 15 s, or flipped 5 times in a row (below)
    {"arming", FPV_OVERLAY_NOTICE_ARMING, 15.0f},
    {"upside_down", FPV_OVERLAY_NOTICE_UPSIDE_DOWN, 10.0f},
    {"battery_empty", FPV_OVERLAY_NOTICE_BATTERY_EMPTY, 15.0f},
    {"signal_lost", FPV_OVERLAY_NOTICE_SIGNAL_LOST, 1.0f},
    // back in FPV this long after going through every camera view, never
    // having taken the goggles off; its box only lingers, nothing to fix
    {"pilot_view", FPV_OVERLAY_NOTICE_PILOT_VIEW, 3.0f},
    // only from the game (fpv_overlay_show_notice), each time its respawn key is refused
    {"no_respawn", FPV_OVERLAY_NOTICE_NO_RESPAWN, 1e30f},
    // a set-up radio without the bomb switches the game's setup includes
    // (kamikaze games; notice FPV_OVERLAY_NOTICE_BOMB_SWITCHES)
    {"bomb_switches", 9, 2.0f},
    // only from the game (fpv_overlay_show_notice), each time it abandons a drone
    {"abandoned", FPV_OVERLAY_NOTICE_ABANDONED, 1e30f},
    // 1 s after the overlay's first close in a session, where the
    // Configurator can connect; its box only lingers, nothing to fix
    {"configurator", FPV_OVERLAY_NOTICE_CONFIGURATOR, 1.0f},
};
static_assert(std::size(kHints) == 10, "Overlay::kHintCount");
constexpr int kArmRefusalsHint = 5;
constexpr float kHintLinger = 10.0f;
constexpr float kNoticeLinger = 5.0f;  // fpv_overlay_show_notice
static const char *const kRuntimeUrl = "https://github.com/hammerill/libfpv/releases/latest";

static bool hintSeen(const char *name) {
    const std::vector<std::string> &v = lib().settings.hintsSeen;
    return std::find(v.begin(), v.end(), name) != v.end();
}

static void openUrl(const char *url) {
    ImGuiPlatformIO &pio = ImGui::GetPlatformIO();
    if (!pio.Platform_OpenInShellFn || !pio.Platform_OpenInShellFn(ImGui::GetCurrentContext(), url))
        FPV_LOGW("overlay: couldn't open %s", url);
}

void Overlay::showNotice(int notice) {
    for (int i = 0; i < kHintCount; i++) {
        if (kHints[i].notice != notice || (i == kHintBombSwitches && !lib().kamikaze)) continue;
        m_hint[i] = true;
        m_hintToast[i] = kNoticeLinger;
    }
}

void Overlay::showMessage(const std::string &text) {
    m_message = text;
    m_messageLeft = kNoticeLinger;
}

void Overlay::previewNotice(int notice) {
    for (int i = 0; i < kHintCount; i++) {
        if (kHints[i].notice != notice || (i == kHintBombSwitches && !lib().kamikaze)) continue;
        m_hint[i] = true;
        m_hintToast[i] = kHintLinger;
        if (i == kHintArming && m_armingWhy.empty())
            m_armingWhy = lib().hints.armingWhy.empty() ? "THROTTLE" : lib().hints.armingWhy;
    }
    if (notice == FPV_OVERLAY_NOTICE_RUNTIME_MISSING) m_runtimePreview = true;
}

void Overlay::updateHints(float dt) {
    Lib &L = lib();
    bool bombMissing = L.initialized && L.input.status().bombSwitchesMissing;
    m_bombSwitchesMissingFor = bombMissing ? m_bombSwitchesMissingFor + dt : 0.0f;
    if (m_closedFor >= 0) m_closedFor += dt;
    const Lib::HintTimers &h = L.hints;
    bool live = L.initialized && L.droneExists;
    for (int i = 0; i < kHintCount; i++) {
        float t = 0;
        switch (i) {
        case kHintCrashed: t = h.crashed; break;
        case kHintArming: t = h.armRefusals >= kArmRefusalsHint ? kHints[i].after + 1 : h.armHeld; break;
        case kHintUpsideDown: t = h.upsideDown; break;
        case kHintBattery: t = h.batteryEmpty; break;
        case kHintSignalLost: t = h.signalLost; break;
        case kHintPilotView: t = h.pilotViewUsed ? 0 : h.backInFpv; break;
        case kHintBombSwitches: t = m_bombSwitchesMissingFor; break;
        case kHintConfigurator: t = m_closedFor; break;
        }
        bool on = live && t > kHints[i].after;
        if (i == kHintConfigurator)  // with or without a drone
            on = L.initialized && !(L.config.flags & FPV_INIT_NO_CONFIGURATOR) && t > kHints[i].after;
        if (on && i == kHintPilotView) L.hints.backInFpv = -1;  // once per round of views
        if (on && i == kHintConfigurator) {  // once a session
            m_closedFor = -1;
            m_configuratorHinted = true;
        }
        if (on && !m_hint[i] && !hintSeen(kHints[i].name)) {
            m_hint[i] = true;
            if (i == kHintArming) m_armingWhy = h.armingWhy;
        }
        if (on && m_hint[i]) m_hintToast[i] = kHintLinger;
        else m_hintToast[i] = std::max(m_hintToast[i] - dt, 0.0f);
    }
    // the game's notices are a moment's word, not hints to acknowledge
    for (int i : {kHintNoRespawn, kHintAbandoned})
        if (m_hintToast[i] <= 0) m_hint[i] = false;
}

int Overlay::toastHint() const {
    for (int i = 0; i < kHintCount; i++)
        if (m_hint[i] && m_hintToast[i] > 0) return i;
    return -1;
}

void Overlay::hintText(int hint) {
    const char *key = keyName(lib().settings.overlayToggleKey);
    switch (hint) {
    case kHintCrashed:
        if (cheatsLocked())
            ImGui::TextWrapped("Crashed: broken props or a burned motor, so it won't fly, and with cheats off it can't "
                               "be repaired. Abandon it (F7 while flying, or hold R, in the PC ports) and launch a "
                               "new one.");
        else
            ImGui::TextWrapped("Crashed: broken props or a burned motor, so it won't fly. Press R in the PC ports, or "
                               "in %s > Fly press Repair or turn off \"Props, motors and VTX take damage\".",
                               key);
        break;
    case kHintArming: {
        ImGui::TextWrapped("Won't arm? Betaflight refuses to, and says why:");
        char flags[96];
        snprintf(flags, sizeof flags, "%s", m_armingWhy.c_str());
        for (char *tok = std::strtok(flags, " "); tok; tok = std::strtok(nullptr, " ")) {
            const char *h = armingHelp(tok);
            bulletText("%s%s%s", tok, h[0] ? ": " : "", h);
        }
        ImGui::TextWrapped("%s > Fly shows it live.", key);
        break;
    }
    case kHintUpsideDown:
        ImGui::TextWrapped("Upside down? Turtle mode flips it back: switch it on (T on the keyboard, Y / Triangle on "
                           "a gamepad, AUX4 on a radio), arm, push the roll or pitch stick to roll it over, then "
                           "disarm and switch turtle off. %s",
                           cheatsLocked() ? "Or abandon it (F7 while flying, or hold R, in the PC ports) and launch "
                                            "a new one."
                                          : (std::string("Or press Respawn in ") + key + " > Fly.").c_str());
        break;
    case kHintBattery:
        if (cheatsLocked())
            ImGui::TextWrapped("Battery empty. With cheats off there is no fresh pack in the field: abandon the drone "
                               "(F7 while flying, or hold R, in the PC ports) and launch a new one.");
        else
            ImGui::TextWrapped("Battery empty? In %s > Fly, Repair puts in a fresh pack, or turn off \"Battery "
                               "drains\" to fly as long as you like.",
                               key);
        break;
    case kHintSignalLost:
        if (cheatsLocked())
            ImGui::TextWrapped("Lost signal? Walls, hills and distance between you and the drone cut the video and the "
                               "radio. Climb, or fly back towards where you stand.");
        else
            ImGui::TextWrapped("Lost signal? To fly further, disable the RC link in %s > Fly and \"Analog video "
                               "noise\" in %s > Camera & sound.\nWant to keep the video effects? Enable "
                               "\"Keep the pilot in range\" in %s > Fly instead.",
                               key, key, key);
        break;
    case kHintBombSwitches:
        ImGui::TextWrapped("Your radio's bomb switches aren't set up: without the bomb arm switch the warhead can "
                           "never go live. Set them up in %s > Kamikaze, or run the radio setup again in %s > Radio "
                           "(it asks for them now).",
                           key, key);
        break;
    case kHintNoRespawn:
        ImGui::TextWrapped("No respawns: cheats are off, so a drone is never repaired or respawned. Dispose of it: "
                           "%sabandon it (F7 while flying, or hold R, in the PC ports), then launch a new one.",
                           lib().kamikaze ? "blow it up (bomb arm switch, then explode) or " : "");
        break;
    case kHintAbandoned:
        ImGui::TextWrapped("Drone abandoned: with cheats off a drone can't be put away in the field. It lost its "
                           "radio link, dropped, and stays where it fell. Press F7 (or your platform's launch button) "
                           "again to launch a new one where you stand. To take the goggles off and keep flying it "
                           "later, use F instead.");
        break;
    case kHintConfigurator:
        ImGui::TextWrapped("Did you know that you could tune your virtual drone in the real Betaflight Configurator? "
                           "Go to %s > Configurator for more details.",
                           key);
        break;
    case kHintPilotView:
        ImGui::TextWrapped("Take the goggles off: F (or your platform's pilot view button) brings you back to your "
                           "character while the drone stays where it is, just like taking real FPV goggles off. "
                           "F7 (or your platform's launch button) puts them back on.");
        break;
    }
}

// hint -1: showMessage's line.
void Overlay::hintToast(int hint) {
    Lib &L = lib();
    float w = std::min(m_w - 20, 560 * m_scale);
    ImGui::SetNextWindowPos(ImVec2(m_w * 0.5f, 10 * m_scale), ImGuiCond_Always, ImVec2(0.5f, 0));
    ImGui::SetNextWindowSize(ImVec2(w, 0));
    ImGui::SetNextWindowBgAlpha(0.85f);
    ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoNav |
                             ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoSavedSettings |
                             ImGuiWindowFlags_AlwaysAutoResize;
    if (ImGui::Begin("##hint", nullptr, flags)) {
        beginWrap();
        if (hint < 0) ImGui::TextUnformatted(m_message.c_str());
        else hintText(hint);
        if (hint >= 0 && hint != kHintNoRespawn && hint != kHintAbandoned)
            ImGui::TextDisabled("Open %s and press \"Got it\" to stop this hint.", keyName(L.settings.overlayToggleKey));
        ImGui::PopTextWrapPos();
    }
    ImGui::End();
}

static void respawnDrone() {
    Lib &L = lib();
    float p[3], q[4];
    Vec3 hp = L.conv.posToHost(L.spawnPos);
    Quat hq = L.conv.rotToHost(L.spawnRot);
    p[0] = hp.x, p[1] = hp.y, p[2] = hp.z;
    q[0] = hq.x, q[1] = hq.y, q[2] = hq.z, q[3] = hq.w;
    fpv_drone_repair(&L.drone);
    fpv_drone_reset(&L.drone, p, q);
    // held there until the game's collision shows ground (frame.cpp): an
    // open world may have streamed the take-off point out meanwhile (after
    // juricabi's fix in an integration, see docs/DECISIONS.md D56)
    L.groundHold.active = true;
    L.groundHold.afterReplay = false;
    L.groundHold.pos = L.spawnPos;
    L.groundHold.rot = L.spawnRot;
    L.groundHold.since = wallSeconds();
}

void Overlay::hintSection(int hint) {
    Lib &L = lib();
    ImGui::PushID(hint);
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 0.8f, 0.3f, 1));
    hintText(hint);
    ImGui::PopStyleColor();
    bool drone = L.droneExists;
    switch (hint) {
    case kHintCrashed:
    case kHintBattery:
        if (cheatsLocked()) break;
        if (drone && ImGui::SmallButton("Repair")) fpv_drone_repair(&L.drone);
        if (drone) ImGui::SameLine();
        if (ImGui::SmallButton("Fly")) m_requestTab = &Overlay::tabFly;
        break;
    case kHintArming:
        if (ImGui::SmallButton("Fly")) m_requestTab = &Overlay::tabFly;
        break;
    case kHintBombSwitches:
        if (ImGui::SmallButton("Bomb switches")) m_requestTab = &Overlay::tabKamikaze;
        ImGui::SameLine();
        if (ImGui::SmallButton("Full setup")) m_requestTab = &Overlay::tabRadio;
        break;
    case kHintUpsideDown:
        if (drone && !cheatsLocked() && ImGui::SmallButton("Respawn")) respawnDrone();
        if (drone && !cheatsLocked()) ImGui::SameLine();
        if (ImGui::SmallButton("Controls")) m_requestTab = &Overlay::tabControls;
        break;
    case kHintConfigurator:
        if (ImGui::SmallButton("Configurator")) m_requestTab = &Overlay::tabConfigurator;
        break;
    case kHintSignalLost:
        if (cheatsLocked()) break;
        if (ImGui::SmallButton("Fly")) m_requestTab = &Overlay::tabFly;
        ImGui::SameLine();
        if (ImGui::SmallButton("Camera & sound")) m_requestTab = &Overlay::tabCamera;
        break;
    }
    if (ImGui::GetItemID() != 0) ImGui::SameLine();  // after its buttons (text has no id), under the text otherwise
    if (ImGui::SmallButton("Got it")) {
        m_hint[hint] = false;
        m_hintToast[hint] = 0;
        if (!hintSeen(kHints[hint].name)) {
            L.settings.hintsSeen.push_back(kHints[hint].name);
            saveSettings();
        }
    }
    ImGui::Separator();
    ImGui::PopID();
}

bool Overlay::runtimeNoticeUp() const {
    return m_runtimePreview || (lib().runtimeMissing && !lib().initialized && !m_runtimeNoticeClosed);
}

void Overlay::runtimeNotice() {
    const char *const title = "libfpv runtime needed";
    if (!runtimeNoticeUp()) return;
    // The runtime holds a folder per libfpv version: one there without this
    // version's is older than the mod.
    std::string dir = runtimeDirectory();
    std::error_code ec;
    bool installed = dir.empty() || std::filesystem::is_directory(pathFromUtf8(dir).parent_path(), ec);
    if (!ImGui::IsPopupOpen(title)) ImGui::OpenPopup(title);
    ImGui::SetNextWindowPos(ImVec2(m_w * 0.5f, m_h * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowSize(ImVec2(std::min(m_w - 20, 600 * m_scale), 0));
    bool close = false;
    if (ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings)) {
        beginWrap();
#if defined(LIBFPV_DEV_RUNTIME)
        // a development build: no released runtime would do
        ImGui::TextWrapped("This is a development build of libfpv: it takes libfpv-server, its fonts and presets "
                           "from %s, and they aren't there. Deploy them there with the integration's dev deploy, "
                           "then fly again.",
                           dir.c_str());
        (void)installed;
#else
        if (installed)
            ImGui::TextWrapped("This mod needs libfpv " LIBFPV_VERSION_STRING ", and the libfpv runtime on this "
                               "computer is older: update it to fly.");
        else
            ImGui::TextWrapped("This mod needs the libfpv runtime (libfpv " LIBFPV_VERSION_STRING "), and it isn't "
                               "installed on this computer: install it to fly.");
        ImGui::Spacing();
#if defined(__linux__)
        const char *const how = "Download libfpv-runtime-<version>-linux-x86_64.tar.gz from libfpv's latest release, "
                                "extract it, run its install.sh";
#else
        const char *const how = "Download libfpv-runtime-<version>-setup.exe from libfpv's latest release, run it";
#endif
        ImGui::TextWrapped("%s, then restart the game. The newest runtime holds every libfpv version, so other mods keep "
                           "working.", how);
        ImGui::Spacing();
        ImGui::TextLinkOpenURL(kRuntimeUrl);
        ImGui::Spacing();
        if (ImGui::Button("Download the runtime")) openUrl(kRuntimeUrl);
        ImGui::SameLine();
#endif
        if (ImGui::Button("Close") || ImGui::IsKeyPressed(ImGuiKey_Escape)) close = true;
        if (close) ImGui::CloseCurrentPopup();
        ImGui::PopTextWrapPos();
        ImGui::EndPopup();
    }
    if (close) {
        m_runtimePreview = false;
        m_runtimeNoticeClosed = true;
    }
}

// --- frame -------------------------------------------------------------------------

// --- layout exploration ------------------------------------------------------------
//
// LIBFPV_OVERLAY_EXPLORE=1 (the overlay_layout test): when the overlay
// opens, it goes through every tab, and on each through every state of its
// widgets (ui:: in widgets.h): each checkbox both ways, each combo option,
// each radio button, every header open. A state that shows new widgets has
// those explored too, before it is undone. checkLayout logs whatever does
// not fit on the way; "overlay explore: done" ends it.


namespace ui {

static bool takeFlip(const char *label) {
    if (g_flipLabel.empty() || g_flipLabel != label) return false;
    g_flipLabel.clear();
    // a click does nothing on a disabled one
    return !(ImGui::GetCurrentContext()->CurrentItemFlags & ImGuiItemFlags_Disabled);
}

bool button(const char *label) {
    const bool pressed = ImGui::Button(label);
    return takeFlip(label) || pressed;
}

bool checkbox(const char *label, bool *v) {
    int f = exploreItem(ImGui::GetID(label), 2, *v ? 1 : 0, false, label);
    if (takeFlip(label)) f = *v ? 0 : 1;
    if (f >= 0 && (f != 0) != *v) {
        *v = f != 0;
        ImGui::Checkbox(label, v);
        return true;
    }
    return ImGui::Checkbox(label, v);
}

void fitLabel(const char *label) {
    ImGuiContext &g = *ImGui::GetCurrentContext();
    float labelW = ImGui::CalcTextSize(label, nullptr, true).x;
    if (labelW <= 0) return;
    float avail = ImGui::GetContentRegionAvail().x;
    float w = (g.NextItemData.HasFlags & ImGuiNextItemDataFlags_HasWidth) ? g.NextItemData.Width : ImGui::CalcItemWidth();
    if (w <= 0) w = std::max(1.0f, avail + w);  // relative to the right edge
    float fit = avail - labelW - g.Style.ItemInnerSpacing.x;
    ImGui::SetNextItemWidth(std::max(std::min(w, fit), g.FontSize * 4));
}

bool sliderFloat(const char *label, float *v, float lo, float hi, const char *format, ImGuiSliderFlags flags) {
    fitLabel(label);
    return ImGui::SliderFloat(label, v, lo, hi, format, flags);
}

bool sliderInt(const char *label, int *v, int lo, int hi, const char *format, ImGuiSliderFlags flags) {
    fitLabel(label);
    return ImGui::SliderInt(label, v, lo, hi, format, flags);
}

bool beginCombo(const char *label, const char *preview, ImGuiComboFlags flags) {
    fitLabel(label);
    return ImGui::BeginCombo(label, preview, flags);
}

bool combo(const char *label, int *current, const char *const items[], int count) {
    fitLabel(label);
    int f = exploreItem(ImGui::GetID(label), count, *current, false, label);
    if (f >= 0 && f != *current) {
        *current = f;
        ImGui::Combo(label, current, items, count);
        return true;
    }
    return ImGui::Combo(label, current, items, count);
}

bool radioButton(const char *label, bool active) {
    int f = exploreItem(ImGui::GetID(label), 2, active ? 1 : 0, true, label);
    bool clicked = ImGui::RadioButton(label, active);
    return clicked || (f == 1 && !active);
}

bool radioButton(const char *label, int *v, int button) {
    if (radioButton(label, *v == button)) {
        *v = button;
        return true;
    }
    return false;
}

bool selectable(const char *label, bool selected) {
    int f = exploreItem(ImGui::GetID(label), 2, selected ? 1 : 0, true, label);
    bool clicked = ImGui::Selectable(label, selected);
    return clicked || (f == 1 && !selected);
}

bool collapsingHeader(const char *label, ImGuiTreeNodeFlags flags) {
    if (g_explore.on) ImGui::SetNextItemOpen(true, ImGuiCond_Always);
    return ImGui::CollapsingHeader(label, flags);
}

int comboPick(const char *label, int count, int current) {
    int f = exploreItem(ImGui::GetID(label), count, current, false, label);
    return f >= 0 && f != current ? f : -1;
}

}  // namespace ui

void Overlay::exploreStep() {
    Explorer &x = g_explore;
    if (!x.on) return;
    std::vector<ExploreItem> seen;
    seen.swap(x.seen);
    if (!m_open) return;
    if (x.target) {
        if (!x.applied && ++x.missing < 10) return;  // gone (a state hid it): skip it
        if (x.applied) {
            m_tabFrames = 0;  // checkLayout waits for the new state to settle
            x.wait = 3;
            x.states++;
        }
        x.target = 0;
        return;
    }
    if (x.wait > 0) {
        x.wait--;
        return;
    }
    // every widget's other states: set, explore what it shows, undo
    auto queue = [&](const ExploreItem &it, bool front) {
        std::vector<ExploreAction> acts;
        for (int v = 0; v < it.count; v++) {
            if (v == it.current || (it.radio && v == 0)) continue;
            char what[160];
            snprintf(what, sizeof what, "%s = %d", it.label.c_str(), v);
            acts.push_back({ExploreAction::Set, it.id, v, what});
            acts.push_back({ExploreAction::Expand, 0, 0, ""});
            if (!it.radio) {
                acts.push_back({ExploreAction::Undo, it.id, it.current, ""});
            } else {
                // back to the one of its group picked before: the radio
                // button on now that goes off when this one is picked
                ExploreAction undo{ExploreAction::UndoRadio, 0, 1, ""};
                for (const ExploreItem &o : seen)
                    if (o.radio && o.current == 1) undo.wasOn.push_back(o.id);
                acts.push_back(undo);
            }
        }
        if (front) x.todo.insert(x.todo.begin(), acts.begin(), acts.end());
        else x.todo.insert(x.todo.end(), acts.begin(), acts.end());
    };
    if (!x.tabStarted) {
        x.tabStarted = true;
        for (const ExploreItem &it : seen) x.known.insert(it.id);
        for (const ExploreItem &it : seen) queue(it, false);
    }
    while (!x.todo.empty()) {
        ExploreAction a = x.todo.front();
        x.todo.pop_front();
        if (a.kind == ExploreAction::Expand) {
            // what this state shows that the tab did not: explored in it
            std::vector<ExploreItem> fresh;
            for (const ExploreItem &it : seen)
                if (x.known.insert(it.id).second) fresh.push_back(it);
            for (auto it = fresh.rbegin(); it != fresh.rend(); ++it) queue(*it, true);
            continue;
        }
        if (a.kind == ExploreAction::Set) {
            x.context.push_back(a.what);
            FPV_LOGD("overlay explore: tab %s, %s", m_tabName, exploreContext().c_str());
        } else if (!x.context.empty()) {
            x.context.pop_back();
        }
        if (a.kind == ExploreAction::UndoRadio) {
            a.id = 0;
            for (ImGuiID id : a.wasOn)
                for (const ExploreItem &it : seen)
                    if (it.id == id && it.current == 0) a.id = id;
            if (!a.id) continue;  // nothing went off
        }
        x.target = a.id;
        x.value = a.value;
        x.applied = false;
        x.missing = 0;
        return;
    }
    // this tab is done: the next one, or the end
    x.tabStarted = false;
    x.known.clear();
    x.context.clear();
    if (++x.tabsDone >= m_tabCount) {
        x.on = false;
        FPV_LOGI("overlay explore: done, %d states in %d tabs", x.states, x.tabsDone);
        return;
    }
    m_tabStep = 1;
    m_tabFrames = 0;
    x.wait = 3;
}

std::string Overlay::exploreContext() const {
    std::string s;
    for (const std::string &c : g_explore.context) s += (s.empty() ? "" : ", ") + c;
    return s;
}

// ImGui's item hooks (IMGUI_ENABLE_TEST_ENGINE), from the end of the file
void layoutItem(ImGuiContext *ctx, ImGuiID id, const ImRect &bb) {
    ImGuiWindow *w = ctx->CurrentWindow;
    if (!w || !id || id == w->ID || id == w->MoveId) return;
    if (w->DC.NavLayerCurrent == ImGuiNavLayer_Menu) return;  // the title bar's buttons
    // a Selectable reaches half the item spacing past the edge by design
    float over = bb.Max.x - w->WorkRect.Max.x - ctx->Style.ItemSpacing.x * 0.5f;
    if (over <= 1.0f) return;
    if (!g_layoutHits.empty() && g_layoutHits.back().id == id) return;
    g_layoutHits.push_back({w->Name, id, g_lastLabel.empty() ? "?" : "after " + g_lastLabel, over});
}

void layoutLabel(ImGuiContext *ctx, ImGuiID id, const char *label) {
    ImGuiWindow *w = ctx->CurrentWindow;
    if (!label || (w && (id == w->ID || id == w->MoveId))) return;
    const char *end = std::strstr(label, "##");
    std::string text = end ? std::string(label, end) : std::string(label);
    if (!g_layoutHits.empty() && g_layoutHits.back().id == id) g_layoutHits.back().label = text;
    if (!text.empty()) g_lastLabel = text;
}

void Overlay::checkLayout() {
    ImGuiContext &g = *ImGui::GetCurrentContext();
    // a tab's first frames lay out against the last one's scrollbar and size
    if (++m_tabFrames < 3) return;
    for (ImGuiWindow *w : g.Windows) {
        if (!w->Active || w->Hidden || w->Appearing || w->IsFallbackWindow) continue;
        if (w->Flags & ImGuiWindowFlags_Tooltip) continue;  // ImGui keeps them on the display
        bool child = (w->Flags & ImGuiWindowFlags_ChildWindow) != 0;
        // wider than its content region: an item that does not wrap
        float over = w->DC.CursorMaxPos.x - w->WorkRect.Max.x;
        // off the display (child windows scroll out of their parents)
        bool off = !child && (w->Pos.x < -0.5f || w->Pos.y < -0.5f || w->Pos.x + w->Size.x > m_w + 0.5f ||
                              w->Pos.y + w->Size.y > m_h + 0.5f);
        if (over <= 1.0f && !off) continue;
        char what[256];
        snprintf(what, sizeof what, "%s|%s|%.0fx%.0f@%.2f", w->Name, m_open ? m_tabName : "", m_w, m_h, m_scale);
        if (std::find(m_layoutReported.begin(), m_layoutReported.end(), what) != m_layoutReported.end()) continue;
        m_layoutReported.push_back(what);
        std::string state = exploreContext();
        if (!state.empty()) state = ", with " + state;
        std::string items;
        for (const LayoutHit &h : g_layoutHits) {
            if (h.window != w->Name || items.size() > 300) continue;
            char one[160];
            snprintf(one, sizeof one, "%s\"%s\" (%.0f px)", items.empty() ? "" : ", ", h.label.c_str(), h.over);
            items += one;
        }
        if (items.empty()) items = "an item without a label (text that does not wrap?)";
        if (over > 1.0f)
            FPV_LOGW("overlay layout: \"%s\" (tab %s%s) is %.0f px wider than its window, %.0fx%.0f at scale %.2f: %s",
                     w->Name, m_tabName, state.c_str(), over, m_w, m_h, m_scale, items.c_str());
        if (off)
            FPV_LOGW("overlay layout: \"%s\" (tab %s%s) reaches off the %.0fx%.0f display: %.0f,%.0f %.0fx%.0f",
                     w->Name, m_tabName, state.c_str(), m_w, m_h, w->Pos.x, w->Pos.y, w->Size.x, w->Size.y);
    }
}

void Overlay::buildUi() {
    Lib &L = lib();
    ImGuiIO &io = ImGui::GetIO();
    ImVec2 size(std::min(m_w - 20, 984 * m_scale), std::min(m_h - 20, 744 * m_scale));
    ImGuiWindowFlags flags = ImGuiWindowFlags_NoCollapse;
    bool open = true;
    if (m_embedded) {
        // the host's panel is the window
        ImGui::SetNextWindowPos(ImVec2(0, 0));
        ImGui::SetNextWindowSize(ImVec2(m_w, m_h));
        flags |= ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                 ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus;
    } else {
        // Appearing alone would keep the embedded mode's full size: ImGui
        // runs no frames while the overlay is closed, so it never sees the
        // window disappear
        ImGuiCond cond = m_placeWindow ? ImGuiCond_Always : ImGuiCond_Appearing;
        m_placeWindow = false;
        ImGui::SetNextWindowPos(ImVec2(m_w * 0.5f, m_h * 0.5f), cond, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSize(size, cond);
    }
    if (ImGui::Begin("libfpv - FPV drone", m_embedded ? nullptr : &open, flags)) {
        beginWrap();
        for (int i = 0; i < kHintCount; i++)
            if (m_hint[i]) hintSection(i);
        // tabs shrink to fit a narrow window rather than scroll out of it
        if (ImGui::BeginTabBar("tabs", ImGuiTabBarFlags_FittingPolicyShrink)) {
            struct Tab {
                const char *name;
                void (Overlay::*fn)();
            } static const allTabs[] = {{"Fly", &Overlay::tabFly},
                                     {"Radio", &Overlay::tabRadio},
                                     {"Kamikaze", &Overlay::tabKamikaze},
                                     {"Kamikaze", &Overlay::tabKamikazePromote},
                                     {"Drone", &Overlay::tabDrone},
                                     {"Rates", &Overlay::tabRates},
                                     {"Tuning", &Overlay::tabTuning},
                                     {"OSD", &Overlay::tabOsd},
                                     {"CLI", &Overlay::tabImport},
                                     {"Camera & sound", &Overlay::tabCamera},
                                     {"Replay", &Overlay::tabReplay},
                                     {"Controls", &Overlay::tabControls},
                                     {"Configurator", &Overlay::tabConfigurator},
                                     {"About", &Overlay::tabAbout}};
            // the Kamikaze tab is there only for a game that asked for it
            Tab tabs[std::size(allTabs)];
            int n = 0;
            for (const Tab &t : allTabs) {
                if (t.fn == &Overlay::tabKamikaze && !L.kamikaze) continue;
                if (t.fn == &Overlay::tabKamikazePromote && !L.kamikazePromote) continue;
                tabs[n++] = t;
            }
            m_tabCount = n;
            // Ctrl+Page Down / Up: the next or previous tab
            if (m_tabStep && !m_requestTab) {
                int cur = 0;
                for (int i = 0; i < n; i++)
                    if (tabs[i].fn == m_tab) cur = i;
                m_requestTab = tabs[((cur + m_tabStep) % n + n) % n].fn;
            }
            m_tabStep = 0;
            // a tab may ask for another one while it draws: kept for the next frame
            TabFn request = m_requestTab;
            m_requestTab = nullptr;
            for (int i = 0; i < n; i++) {
                const Tab &t = tabs[i];
                ImGuiTabItemFlags fl = request == t.fn ? ImGuiTabItemFlags_SetSelected : 0;
                if (ImGui::BeginTabItem(t.name, nullptr, fl)) {
                    if (m_tab != t.fn) m_tabFrames = 0;
                    m_tab = t.fn;
                    m_tabName = t.name;
                    (this->*t.fn)();
                    ImGui::EndTabItem();
                }
            }
            ImGui::EndTabBar();
        }
        if (m_bf.busy())
            ImGui::TextColored(ImVec4(1, 0.8f, 0.3f, 1),
                               "The Configurator is in CLI mode: values here are paused until you leave its CLI tab.");
        ImGui::PopTextWrapPos();
    }
    ImGui::End();
    (void)io;
    if (!open) setOpen(false);
    (void)L;
}

const fpv_draw_data *Overlay::convert() {
    m_draw.clear();
    ImDrawData *dd = ImGui::GetDrawData();
    if (!dd) return m_draw.finish(m_w, m_h);
    for (int n = 0; n < dd->CmdLists.Size; n++) {
        const ImDrawList *cl = dd->CmdLists[n];
        DrawListStorage &s = m_draw.newList();
        s.vertices.resize(cl->VtxBuffer.Size);
        static_assert(sizeof(ImDrawVert) == sizeof(fpv_draw_vertex), "vertex layout");
        std::memcpy(s.vertices.data(), cl->VtxBuffer.Data, sizeof(ImDrawVert) * cl->VtxBuffer.Size);
        s.indices.resize(cl->IdxBuffer.Size);
        for (int i = 0; i < cl->IdxBuffer.Size; i++) s.indices[i] = cl->IdxBuffer.Data[i];
        for (int c = 0; c < cl->CmdBuffer.Size; c++) {
            const ImDrawCmd &pc = cl->CmdBuffer[c];
            if (pc.UserCallback || pc.ElemCount == 0) continue;
            fpv_draw_cmd o{};
            o.clip_rect[0] = pc.ClipRect.x - dd->DisplayPos.x;
            o.clip_rect[1] = pc.ClipRect.y - dd->DisplayPos.y;
            o.clip_rect[2] = pc.ClipRect.z - dd->DisplayPos.x;
            o.clip_rect[3] = pc.ClipRect.w - dd->DisplayPos.y;
            o.texture_id = (uint64_t)pc.GetTexID();
            o.index_offset = pc.IdxOffset;
            o.index_count = pc.ElemCount;
            o.vertex_offset = pc.VtxOffset;
            s.commands.push_back(o);
        }
    }
    return m_draw.finish(m_w, m_h);
}

#if defined(__vita__)
// Touch scrolling: ImGui knows a mouse, and a finger dragged over a window
// would move it. A drag mostly up or down, past a few pixels, scrolls the
// window it started on instead (or the nearest one round it that scrolls),
// and the press it began with is dropped: the button under the finger is
// not clicked when it lifts. A drag that started on a slider, a drag field,
// a text field, a scrollbar or the title bar keeps what it does.
void Overlay::touchScroll() {
    ImGuiContext &g = *GImGui;
    ImGuiIO &io = g.IO;
    if (!io.MouseDown[0]) {
        m_touchScrolling = false;
        m_touchWindow = nullptr;
        return;
    }
    const ImVec2 pos = io.MousePos;
    if (io.MouseClicked[0]) {
        m_touchScrolling = false;
        m_touchWindow = g.HoveredWindow;
        m_touchStartX = pos.x;
        m_touchStartY = m_touchLastY = pos.y;
        return;
    }
    if (!m_touchWindow) return;
    if (!m_touchScrolling) {
        const float dx = pos.x - m_touchStartX, dy = pos.y - m_touchStartY;
        if (std::fabs(dy) < 10.0f * m_scale || std::fabs(dy) < std::fabs(dx)) return;
        // a press on a window's empty space or text holds its move handle,
        // which claims every key as a slider does; it isn't moving it
        // (title bar only) and is dropped like a button's press
        const bool onWindow = g.ActiveIdWindow && g.ActiveId == g.ActiveIdWindow->MoveId;
        if (g.MovingWindow || (g.ActiveId && !onWindow && g.ActiveIdUsingNavDirMask)) return;  // title bar, slider, text
        ImGuiWindow *w = m_touchWindow;
        while (w && w->ScrollMax.y <= 0 && (w->Flags & ImGuiWindowFlags_ChildWindow)) w = w->ParentWindow;
        if (!w || w->ScrollMax.y <= 0) return;
        for (ImGuiWindow *s = m_touchWindow; s; s = s->ParentWindow)
            if (g.ActiveId && g.ActiveId == ImGui::GetWindowScrollbarID(s, ImGuiAxis_Y)) return;
        if (g.ActiveId) ImGui::ClearActiveID();
        m_touchWindow = w;
        m_touchScrolling = true;
        m_touchLastY = m_touchStartY;  // the content catches up with the finger
    }
    ImGui::SetScrollY(m_touchWindow, m_touchWindow->Scroll.y - (pos.y - m_touchLastY));
    m_touchLastY = pos.y;
}
#endif

const fpv_draw_data *Overlay::render(float dt) {
    Lib &L = lib();
    // a newly connected, unmapped radio opens the setup wizard once
    if (L.initialized) {
        InputStatus st = L.input.status();
        if (st.needsSetup) {
            for (auto &d : L.input.devicesSnapshot()) {
                DeviceMapping m;
                if (d.looksLikeRadio && !L.input.getMapping(d.guid, m)) notifyUnmappedRadio(d.guid);
            }
        }
    }
    float step = (dt > 0 && std::isfinite(dt)) ? std::min(dt, 0.25f) : 1.0f / 60.0f;
    if (L.initialized) pollFlightProfiles();
    updateHints(step);
    m_messageLeft = std::max(m_messageLeft - step, 0.0f);
    // Without libfpv running (split builds missing their runtime) only the
    // runtime's dialog. The collision view and the hints draw with the
    // overlay closed too.
    bool ui = m_open && L.initialized;
    int toast = !ui && L.initialized ? toastHint() : -1;
    const bool message = !ui && L.initialized && m_messageLeft > 0;  // before a hint: it is shorter
    bool notice = runtimeNoticeUp();
    bool collision = m_collision.on() && L.initialized && !cheatsLocked();
    if (!ui && toast < 0 && !message && !notice && !collision) {
        dropBacklog();  // no frame takes it this time
        return nullptr;
    }
    WITH_CTX;
    ImGuiIO &io = ImGui::GetIO();
    io.MouseDrawCursor = ui || notice;  // games usually hide the OS cursor
    io.DisplaySize = ImVec2(m_w, m_h);
    io.DeltaTime = step;
    ImGui::GetStyle().FontScaleMain = m_scale;
    m_time += io.DeltaTime;
    g_layoutHits.clear();
    g_lastLabel.clear();
    ImGui::GetCurrentContext()->TestEngineHookItems = true;  // layoutItem, layoutLabel
    ImGui::NewFrame();
#if defined(__vita__)
    if (ui) touchScroll();
#endif
    if (collision) m_collision.draw(ImGui::GetBackgroundDrawList(), m_w, m_h, m_time);
    if (ui) buildUi();
    if (message) hintToast(-1);
    else if (toast >= 0) hintToast(toast);
    runtimeNotice();
    ImGui::Render();
    checkLayout();
    exploreStep();
    const fpv_draw_data *out = convert();
    END_CTX;
    return out;
}

}  // namespace fpv

#if defined(__EMSCRIPTEN__)
// Clipboard text from libfpv_web_clipboard_read (src/web/libfpv_web.js).
extern "C" FPV_API EMSCRIPTEN_KEEPALIVE void libfpv_web_on_paste(const char *utf8, int toImport) {
    fpv::Lib &L = fpv::lib();
    std::lock_guard<std::recursive_mutex> lock(L.mutex);
    if (L.initialized && utf8) fpv::overlay().paste(utf8, toImport != 0);
}
#endif

// ImGui's item hooks (IMGUI_ENABLE_TEST_ENGINE): what overlay layout checks
// need of them, for every item drawn
void ImGuiTestEngineHook_ItemAdd(ImGuiContext *ctx, ImGuiID id, const ImRect &bb, const ImGuiLastItemData *item) {
    fpv::layoutItem(ctx, id, item ? item->Rect : bb);  // with its label, not only what takes the mouse
}
void ImGuiTestEngineHook_ItemInfo(ImGuiContext *ctx, ImGuiID id, const char *label, ImGuiItemStatusFlags) {
    fpv::layoutLabel(ctx, id, label);
}
void ImGuiTestEngineHook_Log(ImGuiContext *, const char *, ...) {}
const char *ImGuiTestEngine_FindItemDebugLabel(ImGuiContext *, ImGuiID) { return nullptr; }
