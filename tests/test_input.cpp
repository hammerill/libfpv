// The input device the pilot picks in the Radio tab ("Fly with").
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cstdio>
#include <filesystem>
#include <memory>
#include <vector>

#include "input/input.h"

static int g_failures = 0, g_checks = 0;
#define CHECK(c, ...) \
    do { \
        g_checks++; \
        if (!(c)) { \
            g_failures++; \
            std::printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__); \
            std::printf("\n"); \
        } \
    } while (0)

namespace fpv {
// No SDL or browser input in this test.
std::unique_ptr<DeviceBackend> createSdlBackend() { return nullptr; }
std::unique_ptr<DeviceBackend> createWebBackend() { return nullptr; }
}  // namespace fpv

using namespace fpv;

struct FakeBackend : DeviceBackend {
    std::vector<RawDevice> *devices;
    explicit FakeBackend(std::vector<RawDevice> *d) : devices(d) {}
    bool init(std::string &) override { return true; }
    void shutdown() override {}
    void poll(std::vector<RawDevice> &out) override { out = *devices; }
};

int main() {
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / "libfpv-input-test";
    fs::remove_all(dir);
    fs::create_directories(dir);

    RawDevice radio, pad;
    radio.guid = "radio-guid";
    radio.name = "FrSky Simulator";
    radio.looksLikeRadio = true;
    radio.axes.assign(8, 0.0f);
    pad.guid = "pad-guid";
    pad.name = "Virtual Gamepad";
    pad.isGamepad = true;
    std::vector<RawDevice> devices = {radio, pad};

    float out[kChannelCount];
    bool lost = false;
    {
        InputManager im;
        im.setDataDir(dir.string());
        im.setBackend(std::make_unique<FakeBackend>(&devices));
        im.update(1.0, 0.01f, out, lost);
        CHECK(im.status().source == InputSource::Gamepad, "automatic: the gamepad flies the unmapped radio's place");

        im.setPreferred(radio.guid, radio.name);
        im.update(1.1, 0.01f, out, lost);
        InputStatus st = im.status();
        CHECK(st.source != InputSource::Gamepad, "chosen radio: the gamepad no longer flies");
        CHECK(!st.preferredMissing, "chosen radio connected");
        CHECK(st.needsSetup, "chosen radio still needs setup");

        devices = {pad};  // the radio's dongle drops out
        im.update(1.2, 0.01f, out, lost);
        st = im.status();
        CHECK(st.preferredMissing && st.preferredName == "FrSky Simulator", "missing radio reported: '%s'",
              st.preferredName.c_str());
        CHECK(st.source == InputSource::Keyboard, "only the keyboard takes over, not the gamepad");
    }
    {
        InputManager im;  // the choice survives a restart
        im.setDataDir(dir.string());
        CHECK(im.preferredGuid() == "radio-guid", "choice remembered: '%s'", im.preferredGuid().c_str());
        im.setPreferred("", "");
        CHECK(im.preferredGuid().empty(), "back to automatic");
    }
    {
        // AUX2 on axis 6: as a switch it is either end; as a range (a
        // 3-position switch) its middle gives Betaflight the middle.
        InputManager im;
        im.setDataDir(dir.string());
        RawDevice r = radio;
        devices = {r};
        im.setBackend(std::make_unique<FakeBackend>(&devices));
        im.setPreferred(r.guid, r.name);
        DeviceMapping m;
        m.guid = r.guid;
        m.name = r.name;
        m.complete = true;
        for (int c = 0; c < 4; c++) m.channels[c].axis = c;
        ChannelBinding &aux2 = m.channels[kAux2];
        aux2.axis = 5;
        aux2.min = -1, aux2.center = 0, aux2.max = 1;
        im.setMapping(m);
        devices[0].axes[5] = 0.05f;  // the middle position
        im.update(2.0, 0.01f, out, lost);
        CHECK(out[kAux2] == -1.0f || out[kAux2] == 1.0f, "switch: an end, got %.2f", out[kAux2]);
        aux2.analog = true;
        im.setMapping(m);
        im.update(2.1, 0.01f, out, lost);
        CHECK(out[kAux2] > -0.2f && out[kAux2] < 0.2f, "range: the middle, got %.2f", out[kAux2]);
        devices[0].axes[5] = 1.0f;
        im.update(2.2, 0.01f, out, lost);
        CHECK(out[kAux2] > 0.95f, "range: the high end, got %.2f", out[kAux2]);
        DeviceMapping back;
        InputManager reread;
        reread.setDataDir(dir.string());
        CHECK(reread.getMapping(r.guid, back) && back.channels[kAux2].analog, "range kept in the mappings file");
        // an edit in progress (a slider being dragged) flies, unsaved
        aux2.max = 0.5f;
        im.setMapping(m, false);
        devices[0].axes[5] = 0.5f;
        im.update(2.3, 0.01f, out, lost);
        CHECK(out[kAux2] > 0.95f, "unsaved edit used: the new high end, got %.2f", out[kAux2]);
        InputManager reread2;
        reread2.setDataDir(dir.string());
        CHECK(reread2.getMapping(r.guid, back) && back.channels[kAux2].max == 1.0f, "unsaved edit not in the file");
    }
    fs::remove_all(dir);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
