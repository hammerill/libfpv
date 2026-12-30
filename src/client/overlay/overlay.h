// libfpv - built-in Dear ImGui overlay. libfpv owns the ImGui context and
// hands backend-agnostic draw data to the host, which renders it.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>
#include <vector>

#include "libfpv.h"
#include "osd/draw_buffer.h"
#include "overlay/collision_view.h"
#include "overlay/bf_cache.h"
#include "overlay/radio_wizard.h"

struct ImGuiContext;
struct ImGuiWindow;

namespace fpv {

struct ConfiguratorLan;

class Overlay {
public:
    Overlay();

    void toggle() { setOpen(!m_open); }
    void setOpen(bool open);
    bool isOpen() const { return m_open; }
    bool wantsText();  // open, with a text field focused
    void setDisplay(float w, float h, float scale);
    void setEmbedded(bool embedded) {
        if (embedded != m_embedded) m_placeWindow = true;
        m_embedded = embedded;
    }
    void mouseMove(float x, float y);
    void mouseButton(int b, bool down);
    void mouseWheel(float dx, float dy);
    void key(int key, bool down);
    void text(const char *utf8);
    // Clipboard text read by the browser (web builds): into the CLI tab,
    // or typed into the focused field.
    void paste(const char *utf8, bool toImport);
    // True while the Controls tab waits for a key to bind.
    bool capturingKey() const;

    const fpv_draw_data *render(float dt);
    bool fontTexture(fpv_texture &out);

    // Opens the radio wizard automatically for a newly seen unmapped radio.
    void notifyUnmappedRadio(const std::string &guid);

    // Shows one of the notices now (FPV_OVERLAY_NOTICE_*), seen before or not.
    void previewNotice(int notice);
    // fpv_overlay_show_notice: the game's own event, every time
    void showNotice(int notice);
    // A line for a few seconds: a box with the overlay closed, in the Fly
    // tab with it open.
    void showMessage(const std::string &text);
    // Open, or a notice that takes the mouse and keys (the runtime's) is up.
    bool wantsInput() const { return m_open || runtimeNoticeUp(); }

private:
    void ensureContext();
    void rebuildFonts();
    void buildUi();
    void tabFly();
    void flightProfileSection();
    void simulationSection();
    void rcLinkSection();
    void windSection();
    void gravitySection();
    void cheatsSection();
    void bombSwitchesPrompt(const InputStatus &st);
    void pilotSection();
    void tabRadio();
    void tabDrone();
    void tabRates();
    void tabTuning();
    void tabOsd();
    void tabImport();
    void tabCamera();
    void tabReplay();
    void replayPlayer();
    void replayCameraSection();
    void tabControls();
    void tabConfigurator();
    void configuratorConnection();
    void tabConfiguratorLan(const fpv_configurator_info &info, const ConfiguratorLan &lan);
    void tabAbout();
    void tabKamikaze();
    void warheadStatus();
    void tabKamikazePromote();
    void wizardUi(const std::vector<RawDevice> &devs);
    // The one-time hints (overlay.cpp, kHints): each once, until the player
    // acknowledges it in the overlay.
    void updateHints(float dt);
    int toastHint() const;       // the hint whose box shows, -1 none
    void hintToast(int hint);    // closed: a box at the top, no input
    void hintSection(int hint);  // open: at the top of the window, with its buttons
    void hintText(int hint);
    // split builds: no libfpv-server for this version in the runtime
    bool runtimeNoticeUp() const;
    void runtimeNotice();
    void channelBars(const float *ch);
    // Logs, once each, a window wider than its content region (text that
    // should wrap) or reaching off the display: the overlay_layout test.
    void checkLayout();
    // LIBFPV_OVERLAY_EXPLORE: the next step through every tab's states
    void exploreStep();
    void dropBacklog();  // input queued while no frame ran
    std::string exploreContext() const;  // the states set now, for checkLayout
    int m_tabCount = 0;
    const fpv_draw_data *convert();

    ImGuiContext *m_ctx = nullptr;
#if defined(__vita__)
    // a finger dragged up or down scrolls what it is on (touchScroll)
    void touchScroll();
    bool m_touchScrolling = false;
    float m_touchStartX = 0, m_touchStartY = 0, m_touchLastY = 0;
    ImGuiWindow *m_touchWindow = nullptr;
#endif
    bool m_open = false;
    float m_w = 1280, m_h = 720, m_scale = 1.0f;
    bool m_embedded = false;  // fills the display, no window chrome
    bool m_placeWindow = false;  // out of embedded: centre and size the window again
    float m_fontScaleBuilt = 0;
    std::vector<uint8_t> m_fontPixels;
    int m_fontW = 0, m_fontH = 0;
    uint32_t m_fontRevision = 0;
    DrawBuffer m_draw;
    double m_time = 0;

    BfSettingsCache m_bf;
    RadioWizard m_wizard;
    std::string m_wizardHint;
    bool m_wizardSaved = false;
    // before a full setup: its game controls (and bomb switches) that still fit are kept
    DeviceMapping m_previousMapping;
    std::vector<std::string> m_promptedRadios;
    using TabFn = void (Overlay::*)();
    TabFn m_requestTab = nullptr;  // the tab to bring to the front
    TabFn m_tab = nullptr;         // the tab shown
    const char *m_tabName = "";
    int m_tabFrames = 0;           // frames it has been shown
    int m_tabStep = 0;             // Ctrl+Page Down / Up, for the next frame
    std::vector<std::string> m_layoutReported;
    bool m_showRawAxes = false;
    CollisionView m_collision;  // F8 > Camera & sound, drawn under the windows

    std::string m_importText, m_importReport;
    std::string m_cliInput, m_cliOutput;
    std::string m_osdSelected = "osd_vbat_pos";  // the OSD element setting being placed
    std::string m_osdFilter;
    // the Replay tab: the flight picked in its list, a note on the last action,
    // a delete waiting for its confirmation
    std::string m_replayPick;
    std::string m_replayNote;
    std::string m_replayDelete;
    char m_replayTitle[128] = "";  // the picked flight's name, as typed
    std::string m_replayTitleFor;  // the flight it was read from
    int m_rateAxis = 0;
    bool m_rebindingToggle = false;
    std::string m_rebindingControl;  // the game control whose key is being changed
    void gameControlsSection();
    void controlStates();  // live on/off of the game's controls
    void startControlSetup(const RawDevice &dev, const std::vector<ControlDesc> &controls);
    bool m_ctrl = false;
    std::string m_status;

    // per kHints entry: its situation happened, not yet acknowledged; and
    // how long its box stays up with the overlay closed, s
    static constexpr int kHintCount = 10;
    float m_bombSwitchesMissingFor = 0;  // s, the bomb switches hint
    // s closed since the overlay's first close this session, the
    // Configurator hint (-1: not counting; it shows once a session at most)
    float m_closedFor = -1;
    bool m_configuratorHinted = false;
    bool m_hint[kHintCount] = {};
    float m_hintToast[kHintCount] = {};
    std::string m_message;  // showMessage
    float m_messageLeft = 0;  // s
    char m_profileName[32] = "";  // being typed (kFlightProfileName)
    std::string m_armingWhy;  // the won't arm hint: Betaflight's flags then
    bool m_runtimePreview = false;   // fpv_overlay_preview_notice
    bool m_runtimeNoticeClosed = false;
};

Overlay &overlay();

}  // namespace fpv
