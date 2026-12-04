// libfpv - PS Vita device backend: the console's own sticks and buttons
// (SceCtrl), reported as one gamepad with the SDL gamepad layout, so the
// gamepad mapping and the setup in the overlay work as on a desktop.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "input/input.h"

#include "util/log.h"

#if defined(__vita__)
#include <psp2/ctrl.h>

#include <algorithm>
#endif

namespace fpv {

#if defined(__vita__)

namespace {

// SceCtrl buttons -> SDL_GamepadButton (RawDevice::padButtons); the raw
// button list is the same order
struct ButtonMap {
    uint32_t sce;
    int sdl;
};
constexpr ButtonMap kButtons[] = {
    {SCE_CTRL_CROSS, 0},     {SCE_CTRL_CIRCLE, 1},   {SCE_CTRL_SQUARE, 2},  {SCE_CTRL_TRIANGLE, 3},
    {SCE_CTRL_SELECT, 4},    {SCE_CTRL_START, 6},    {SCE_CTRL_L3, 7},      {SCE_CTRL_R3, 8},
    {SCE_CTRL_LTRIGGER, 9},  {SCE_CTRL_RTRIGGER, 10}, {SCE_CTRL_UP, 11},     {SCE_CTRL_DOWN, 12},
    {SCE_CTRL_LEFT, 13},     {SCE_CTRL_RIGHT, 14},
};
constexpr int kButtonCount = (int)(sizeof(kButtons) / sizeof(kButtons[0]));

// 0..255, centre 128 -> -1..1 (up and left negative, as SDL)
float stick(uint8_t v) { return std::clamp(((float)v - 127.5f) / 127.5f, -1.0f, 1.0f); }

class VitaBackend : public DeviceBackend {
public:
    bool init(std::string &error) override {
        (void)error;
        // full range sticks (the game may set this too: same mode)
        sceCtrlSetSamplingMode(SCE_CTRL_MODE_ANALOG_WIDE);
        FPV_LOGI("device input: PS Vita controls (SceCtrl)");
        return true;
    }

    void shutdown() override {}

    void poll(std::vector<RawDevice> &out) override {
        out.clear();
        SceCtrlData c{};
        // Peek: never waits for the next sample, never consumes the game's
        if (sceCtrlPeekBufferPositive(0, &c, 1) < 0) return;
        RawDevice r;
        r.instanceId = 1;
        r.guid = "vita:builtin";
        r.name = "PS Vita";
        r.isGamepad = true;
        r.looksLikeRadio = false;
        r.axes = {stick(c.lx), stick(c.ly), stick(c.rx), stick(c.ry)};
        for (int a = 0; a < 4; a++) r.pad[a] = r.axes[a];
        // analog L2/R2 only exist on a PS TV's controllers (0 otherwise)
        r.pad[4] = c.lt / 255.0f;
        r.pad[5] = c.rt / 255.0f;
        r.buttons.resize(kButtonCount);
        for (int b = 0; b < kButtonCount; b++) {
            bool down = (c.buttons & kButtons[b].sce) != 0;
            r.buttons[b] = down ? 1 : 0;
            if (down) r.padButtons |= 1u << kButtons[b].sdl;
        }
        out.push_back(std::move(r));
    }
};

}  // namespace

std::unique_ptr<DeviceBackend> createVitaBackend() { return std::make_unique<VitaBackend>(); }

#else

std::unique_ptr<DeviceBackend> createVitaBackend() { return nullptr; }

#endif

}  // namespace fpv
