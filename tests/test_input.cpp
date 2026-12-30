// The input device the pilot picks in the Radio tab ("Fly with").
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cstdio>
#include <filesystem>
#include <memory>
#include <vector>

#include "input/input.h"
#include "temp_dir.h"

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

static double g_clock = 0;  // the arm filter's clock

int main() {
    namespace fs = std::filesystem;
    fs::path dir = makeTempDir("libfpv-input-test");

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
        // the choice is the data folder's: another folder has none
        InputManager im;
        im.setDataDir(dir.string());
        im.setPreferred("radio-guid", "FrSky Simulator");
        fs::path other = dir / "other";
        fs::create_directories(other);
        im.setDataDir(other.string());
        CHECK(im.preferredGuid().empty(), "a folder without a choice: '%s'", im.preferredGuid().c_str());
        im.update(1.0, 0.01f, out, lost);
        CHECK(!im.status().preferredMissing, "and no radio is missed there");
        im.setDataDir(dir.string());
        CHECK(im.preferredGuid() == "radio-guid", "the first folder's is still there: '%s'", im.preferredGuid().c_str());
        im.setPreferred("", "");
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
        // a deleted control's switch goes from the file too, the others stay
        m.controls["game.fire"].button = 2;
        m.controls["game.jump"].button = 3;
        im.setMapping(m);
        im.forgetControl("game.fire");
        InputManager reread3;
        reread3.setDataDir(dir.string());
        CHECK(reread3.getMapping(r.guid, back) && !back.controls.count("game.fire") && back.controls.count("game.jump"),
              "only the forgotten control is gone (%zu left)", back.controls.size());
    }
    {
        // the arm switch's filter (D69): a change under 30 ms never counts
        InputManager im;
        im.setDataDir(dir.string());
        RawDevice r = radio;
        r.axes[4] = 1.0f;
        r.buttons.assign(4, 0);
        devices = {r};
        im.setBackend(std::make_unique<FakeBackend>(&devices));
        im.setPreferred(r.guid, r.name);
        DeviceMapping m;
        m.guid = r.guid;
        m.name = r.name;
        m.complete = true;
        for (int c = 0; c < 4; c++) m.channels[c].axis = c;
        ChannelBinding &arm = m.channels[kAux1];
        arm.axis = 4;
        im.setMapping(m);
        im.setClock([] { return g_clock; });
        double t = 10.0;
        // 1 kHz updates for `ms`; whether AUX1 was ever on, ever off
        bool sawOn = false, sawOff = false;
        auto run = [&](int ms) {
            sawOn = sawOff = false;
            for (int i = 0; i < ms; i++) {
                t += 0.001;
                g_clock += 0.001;
                im.update(t, 0.001f, out, lost);
                (out[kAux1] > 0.4f ? sawOn : sawOff) = true;
            }
        };
        run(1);
        CHECK(sawOn, "arm: the first reading is taken as it is");
        run(100);
        devices[0].axes[4] = -1.0f;
        devices[0].axes[kRoll] = 0.5f;
        run(8);
        CHECK(!sawOff, "arm: an 8 ms drop stays armed");
        CHECK(out[kRoll] > 0.4f, "arm: the sticks pass meanwhile, got %.2f", out[kRoll]);
        devices[0].axes[4] = 1.0f;
        run(100);
        CHECK(!sawOff, "arm: still armed after the drop");
        // two drops with a good reading between never add up
        for (int i = 0; i < 20; i++) {
            devices[0].axes[4] = i % 2 ? 1.0f : -1.0f;
            run(20);
            CHECK(!sawOff, "arm: a flickering switch stays armed");
        }
        // a hitch: many steps on one bad reading, run at once; each is
        // given the later time it stands for
        devices[0].axes[4] = -1.0f;
        for (int i = 0; i < 200; i++) {
            t += 0.001;
            im.update(t, 0.001f, out, lost);
            CHECK(out[kAux1] > 0.4f, "arm: steps catching up don't let a glitch through");
        }
        devices[0].axes[4] = 1.0f;
        run(50);
        // a real flip
        devices[0].axes[4] = -1.0f;
        run(28);
        CHECK(!sawOff, "arm: a flip waits for 30 ms");
        run(5);
        CHECK(out[kAux1] < -0.9f, "arm: a flip disarms after 30 ms");
        devices[0].axes[4] = 1.0f;
        run(8);
        devices[0].axes[4] = -1.0f;
        run(50);
        CHECK(!sawOn && out[kAux1] < -0.9f, "arm: an 8 ms spike stays disarmed");
        devices[0].axes[4] = 1.0f;
        run(35);
        CHECK(out[kAux1] > 0.9f, "arm: a flip arms after 30 ms");
        // unplugged in the middle of a change: failsafe at once, still armed
        devices[0].axes[4] = -1.0f;
        run(8);
        std::vector<RawDevice> plugged = devices;
        devices.clear();
        run(1);
        CHECK(lost && out[kAux1] > 0.9f, "arm: unplugged is a lost radio at once, the last good channels held");
        devices = plugged;
        run(1);
        CHECK(!lost && out[kAux1] < -0.9f, "arm: back, the first reading is taken as it is");
        // a range: what it holds is the last value on the settled side
        arm.analog = true;
        im.setMapping(m);
        devices[0].axes[4] = 0.8f;
        run(1);
        devices[0].axes[4] = 0.9f;
        run(1);
        CHECK(out[kAux1] > 0.85f, "arm range: moves on the same side pass, got %.2f", out[kAux1]);
        devices[0].axes[4] = 0.0f;
        run(8);
        CHECK(out[kAux1] > 0.85f, "arm range: a glitch holds the last value, got %.2f", out[kAux1]);
        run(30);
        CHECK(out[kAux1] > -0.1f && out[kAux1] < 0.1f, "arm range: then the new one, got %.2f", out[kAux1]);
        // a push button standing in for the switch
        arm = ChannelBinding{};
        arm.button = 2;
        arm.toggle = true;
        im.setMapping(m);
        run(50);
        CHECK(!sawOn, "arm button: off at first");
        devices[0].buttons[2] = 1;
        run(8);
        devices[0].buttons[2] = 0;
        run(50);
        CHECK(!sawOn, "arm button: an 8 ms spike is no press");
        devices[0].buttons[2] = 1;
        run(60);
        devices[0].buttons[2] = 0;
        run(60);
        CHECK(!sawOff, "arm button: a press arms, letting go keeps it");
        devices[0].buttons[2] = 1;
        run(60);
        CHECK(out[kAux1] < -0.9f, "arm button: the next press disarms");
        // the other AUX channels are not delayed
        m.channels[kAux2].axis = 5;
        im.setMapping(m);
        devices[0].axes[5] = -1.0f;
        run(5);
        devices[0].axes[5] = 1.0f;
        run(1);
        CHECK(out[kAux2] > 0.9f, "other switches pass at once");
    }
    fs::remove_all(dir);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
