// libfpv - the messages between libfpv and libfpv-server (D37, D42) without
// the library: the handshake is the same for a 32-bit game and the 64-bit
// server, and a preset arrives whole.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "simapi/wire.h"

using namespace fpv;

static int g_failures = 0;
#define CHECK(cond, ...)                                       \
    do {                                                       \
        if (!(cond)) {                                         \
            std::printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                          \
            std::printf("\n");                                 \
            g_failures++;                                      \
        }                                                      \
    } while (0)

// On Windows a 32-bit libfpv.dll talks to the 64-bit server, so the struct
// sizes in the handshake can't depend on the bitness. One build can't see the
// other's, so both are held to the same numbers: a pointer, a size_t or a
// vector in one of these structs changes them in the 64-bit build.
static void testHandshakeSizes() {
#if defined(_WIN32) || defined(__LP64__)  // other 32-bit ABIs align doubles their own way (wire.cpp)
    std::string id = wire::protocolId();
    std::string sizes = id.substr(id.rfind(' ') + 1);
#if !defined(_WIN32)
    CHECK(sizes.compare(0, 2, "8/") == 0, "the bitness comes first: %s", sizes.c_str());
    sizes.erase(0, 2);
#endif
    const char *expected = "1752/44/40/12/72/96/12";
    CHECK(sizes == expected,
          "the handshake's sizes are %s, not %s. If a struct was meant to change, build this test for "
          "Windows x86_64 and i686: only when both print the same sizes, put them here",
          sizes.c_str(), expected);
#endif
}

// Every field of PhysicsParams. A field added to the struct stops this from
// compiling: add it here, and to its put/get in wire.cpp.
template <typename P, typename F>
static void eachField(P &p, F f) {
    auto &[motorKV, motorR, motorI0, motorRth, motorCth, motorMaxT, bladeCount, maxRpm, aFactor, torqueFactor, inertia,
           thrustFactor, harmonic1, harmonic2, pitch, diameter, rotorDrag, ductGain, electronics, turbulence, dragArea,
           dragConstant, mass, invInertia, motorPos, motorDir, maxSag, resistance, curve, cells, charged, capacity,
           minWash, maxWash, washAngle, washFactor, ambient] = p;
    f("motorKV", motorKV), f("motorR", motorR), f("motorI0", motorI0), f("motorRth", motorRth);
    f("motorCth", motorCth), f("motorMaxT", motorMaxT), f("propBladeCount", bladeCount), f("propMaxRpm", maxRpm);
    f("propAFactor", aFactor), f("propTorqueFactor", torqueFactor), f("propInertia", inertia);
    f("propThrustFactor", thrustFactor), f("propHarmonic1Amp", harmonic1), f("propHarmonic2Amp", harmonic2);
    f("propPitch", pitch), f("propDiameter", diameter), f("rotorDragFactor", rotorDrag);
    f("ductThrustGain", ductGain), f("electronicsPower", electronics), f("rotorTurbulence", turbulence);
    f("frameDragArea", dragArea), f("frameDragConstant", dragConstant), f("quadMass", mass);
    f("quadInvInertia", invInertia), f("quadMotorPos", motorPos), f("quadMotorDir", motorDir);
    f("maxVoltageSag", maxSag), f("batInternalResistance", resistance), f("batVoltageCurve", curve);
    f("quadBatCellCount", cells), f("quadBatCapacityCharged", charged), f("quadBatCapacity", capacity);
    f("minPropWashSpeed", minWash), f("maxPropWashSpeed", maxWash), f("propWashAngleOfAttack", washAngle);
    f("propWashFactor", washFactor), f("ambientTemp", ambient);
}

// Different values for every number of every field, so a swapped or missing
// one shows.
struct Fill {
    int next = 100;
    void operator()(const char *, uint8_t &v) { v = (uint8_t)next++; }
    void operator()(const char *, float &v) { v = (float)next++ + 0.5f; }
    void operator()(const char *n, Vec3 &v) { (*this)(n, v.x), (*this)(n, v.y), (*this)(n, v.z); }
    void operator()(const char *, std::vector<std::array<float, 2>> &v) { v = {{0, 4.2f}, {0.5f, 3.8f}, {1, 3.1f}}; }
    template <typename T, size_t N>
    void operator()(const char *n, T (&v)[N]) {
        for (T &e : v) (*this)(n, e);
    }
};

static DronePreset samplePreset() {
    DronePreset p;
    p.name = "Wire test";
    p.fileName = "wire-test";
    eachField(p.physics, Fill{});
    p.motorSound.gain = 0.25f;
    p.camera.lensK2 = 0.125f;
    p.vtx.name = "A VTX";
    p.betaflightDiff = "set osd_units = METRIC\n";
    p.payloadDrop = 0.75f;
    return p;
}

template <typename T>
static std::string encoded(const T &v) {
    wire::Writer w;
    wire::put(w, v);
    return w.out;
}

static void testPresetArrivesWhole() {
    const DronePreset sent = samplePreset();
    const std::string message = encoded(sent);
    wire::Reader r(message);
    DronePreset got;
    wire::get(r, got);
    CHECK(r.ok && r.left == 0, "read to its end, %d bytes left", (int)r.left);

    // each field's own bytes, from both ends
    std::vector<std::string> fields;
    eachField(sent.physics, [&](const char *, const auto &v) { fields.push_back(encoded(v)); });
    size_t i = 0;
    eachField(got.physics, [&](const char *name, const auto &v) {
        CHECK(encoded(v) == fields[i], "physics.%s did not arrive", name);
        i++;
    });
    CHECK(got.physics.batVoltageCurve == sent.physics.batVoltageCurve, "the battery's curve did not arrive");

    // what comes before and after the physics is still in its place
    CHECK(got.name == sent.name && got.fileName == sent.fileName, "names");
    CHECK(got.motorSound.gain == sent.motorSound.gain, "motor sound");
    CHECK(got.camera.lensK2 == sent.camera.lensK2 && got.vtx.name == sent.vtx.name, "camera and VTX");
    CHECK(got.betaflightDiff == sent.betaflightDiff && got.payloadDrop == sent.payloadDrop, "the last fields");
}

static void testTruncatedIsRefused() {
    const std::string message = encoded(samplePreset());
    int accepted = 0;
    for (size_t n = 0; n < message.size(); n++) {
        const std::string part = message.substr(0, n);
        wire::Reader r(part);
        DronePreset got;
        wire::get(r, got);
        if (r.ok) accepted++;
    }
    CHECK(accepted == 0, "%d cut messages were accepted", accepted);
}

int main() {
    std::printf("%s\n", wire::protocolId().c_str());
    testHandshakeSizes();
    testPresetArrivesWhole();
    testTruncatedIsRefused();
    if (g_failures) {
        std::printf("%d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("all passed\n");
    return 0;
}
