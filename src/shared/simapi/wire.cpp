// libfpv - the Server calls as messages (split builds).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "simapi/wire.h"

#include "libfpv.h"

#if defined(LIBFPV_DEV_RUNTIME)
#include "libfpv_dev_build.h"
#endif

namespace fpv {
namespace wire {

namespace {
// The size of a struct that goes as raw bytes, for the handshake. One with a
// vector or a string goes field by field instead (the put/get below), and its
// size differs between a 32-bit game and the 64-bit server: it doesn't belong
// in the id.
template <typename T>
std::string rawSize() {
    static_assert(std::is_trivially_copyable<T>::value, "sent field by field: leave its size out of protocolId()");
    return std::to_string(sizeof(T));
}
}  // namespace

std::string protocolId() {
    std::string id = "libfpv-wire 10 " LIBFPV_VERSION_STRING;
#if defined(LIBFPV_DEV_RUNTIME)
    // A development build keeps the version of the release it follows, and
    // its messages may differ from that release's: only the server of the
    // same build tree and configure is accepted.
    id += " dev " LIBFPV_DEV_BUILD_ID;
#endif
    // The structs that go as they are must have the same layout on both ends.
    // On Windows a 32-bit game's libfpv talks to the 64-bit libfpv-server:
    // the Windows ABI lays these structs out the same in both (D42). The
    // System V i386 ABI aligns doubles to 4, so elsewhere bitness must match.
    id += " ";
#if !defined(_WIN32)
    id += std::to_string(sizeof(void *)) + "/";
#endif
    id += rawSize<FlightSnapshot>() + "/" + rawSize<ImpactEvent>() + "/" + rawSize<Triangle>() + "/" +
          rawSize<Material>() + "/" + rawSize<PortalLink>() + "/" + rawSize<PoseSample>() + "/" +
          std::to_string(kChannelCount);
    return id;
}

void put(Writer &w, const std::string &s) {
    put(w, (uint32_t)s.size());
    w.bytes(s.data(), s.size());
}

void get(Reader &r, std::string &s) {
    uint32_t n = 0;
    get(r, n);
    s.clear();
    if (!r.ok || n > r.left) {
        r.ok = false;
        return;
    }
    s.assign(r.p, n);
    r.p += n;
    r.left -= n;
}

// PhysicsParams holds a vector (the battery's voltage curve), so it goes field
// by field like the structs below.
void put(Writer &w, const PhysicsParams &p) {
    pack(w, p.motorKV, p.motorR, p.motorI0, p.motorRth, p.motorCth, p.motorMaxT, p.propBladeCount, p.propMaxRpm,
         p.propAFactor, p.propTorqueFactor, p.propInertia, p.propThrustFactor, p.propHarmonic1Amp, p.propHarmonic2Amp,
         p.propPitch, p.propDiameter, p.rotorDragFactor, p.ductThrustGain, p.electronicsPower, p.rotorTurbulence,
         p.frameDragArea, p.frameDragConstant, p.quadMass, p.quadInvInertia, p.quadMotorPos, p.quadMotorDir,
         p.maxVoltageSag, p.batInternalResistance, p.batVoltageCurve, p.quadBatCellCount, p.quadBatCapacityCharged,
         p.quadBatCapacity, p.minPropWashSpeed, p.maxPropWashSpeed, p.propWashAngleOfAttack, p.propWashFactor,
         p.ambientTemp);
}
void get(Reader &r, PhysicsParams &p) {
    unpack(r, p.motorKV, p.motorR, p.motorI0, p.motorRth, p.motorCth, p.motorMaxT, p.propBladeCount, p.propMaxRpm,
           p.propAFactor, p.propTorqueFactor, p.propInertia, p.propThrustFactor, p.propHarmonic1Amp, p.propHarmonic2Amp,
           p.propPitch, p.propDiameter, p.rotorDragFactor, p.ductThrustGain, p.electronicsPower, p.rotorTurbulence,
           p.frameDragArea, p.frameDragConstant, p.quadMass, p.quadInvInertia, p.quadMotorPos, p.quadMotorDir,
           p.maxVoltageSag, p.batInternalResistance, p.batVoltageCurve, p.quadBatCellCount, p.quadBatCapacityCharged,
           p.quadBatCapacity, p.minPropWashSpeed, p.maxPropWashSpeed, p.propWashAngleOfAttack, p.propWashFactor,
           p.ambientTemp);
}

void put(Writer &w, const CameraSettings &c) {
    pack(w, c.uptiltDeg, c.fovYDeg, c.aspect, c.k1, c.k2, c.zoom, c.offset, c.model, c.tvl, c.system, c.sharpening,
         c.displayAspect, c.osdRows, c.lensFovYDeg, c.lensK1, c.lensK2);
}
void get(Reader &r, CameraSettings &c) {
    unpack(r, c.uptiltDeg, c.fovYDeg, c.aspect, c.k1, c.k2, c.zoom, c.offset, c.model, c.tvl, c.system, c.sharpening,
           c.displayAspect, c.osdRows, c.lensFovYDeg, c.lensK1, c.lensK2);
}

void put(Writer &w, const VtxSettings &v) {
    pack(w, v.name, v.digital, v.noiseFloor, v.noiseFactor, v.rangeM, v.powerMw, v.powerNoise, v.minVoltage, v.height,
         v.fps, v.freezes, v.sensitivityDbm, v.osdCols, v.osdRows);
}
void get(Reader &r, VtxSettings &v) {
    unpack(r, v.name, v.digital, v.noiseFloor, v.noiseFactor, v.rangeM, v.powerMw, v.powerNoise, v.minVoltage, v.height,
           v.fps, v.freezes, v.sensitivityDbm, v.osdCols, v.osdRows);
}

void put(Writer &w, const DronePreset &p) {
    pack(w, p.name, p.fileName, p.description, p.physics, p.gyroBaseNoiseAmp, p.gyrobaseNoiseFreq, p.frameHarmonic1Amp,
         p.frameHarmonic1Freq, p.frameHarmonic2Amp, p.frameHarmonic2Freq, p.motorImbalance, p.maxGroundEffectDist,
         p.soundMaxRpm, p.propBladeCount, p.windNoise.level, p.windNoise.cutoffHz, p.windNoise.buffetDb, p.motorSound,
         p.camera, p.vtx, p.vtxShadowDb, p.collision, p.betaflightDiff);
    pack(w, p.payloadMass, p.payloadDrop);
}
void get(Reader &r, DronePreset &p) {
    unpack(r, p.name, p.fileName, p.description, p.physics, p.gyroBaseNoiseAmp, p.gyrobaseNoiseFreq, p.frameHarmonic1Amp,
           p.frameHarmonic1Freq, p.frameHarmonic2Amp, p.frameHarmonic2Freq, p.motorImbalance, p.maxGroundEffectDist,
           p.soundMaxRpm, p.propBladeCount, p.windNoise.level, p.windNoise.cutoffHz, p.windNoise.buffetDb, p.motorSound,
           p.camera, p.vtx, p.vtxShadowDb, p.collision, p.betaflightDiff);
    unpack(r, p.payloadMass, p.payloadDrop);
}

void put(Writer &w, const ServerConfig &c) {
    pack(w, c.eepromDir, c.preset, c.defaultDiff, c.configurator, c.configuratorPort, c.threaded, c.simRateHz,
         c.autoPauseSeconds, c.kamikaze);
}
void get(Reader &r, ServerConfig &c) {
    unpack(r, c.eepromDir, c.preset, c.defaultDiff, c.configurator, c.configuratorPort, c.threaded, c.simRateHz,
           c.autoPauseSeconds, c.kamikaze);
}

void put(Writer &w, const WindState &s) { pack(w, s.on, s.mean, s.convection, s.sigma, s.lengthScale, s.sources); }
void get(Reader &r, WindState &s) { unpack(r, s.on, s.mean, s.convection, s.sigma, s.lengthScale, s.sources); }

void put(Writer &w, const HoverFeedback &f) { pack(w, f.preset, f.climbRate, f.upright, f.airborne); }
void get(Reader &r, HoverFeedback &f) { unpack(r, f.preset, f.climbRate, f.upright, f.airborne); }

namespace {
constexpr uint32_t kMaxMessage = 1u << 30;
}

bool sendMessage(LoopbackSocket &s, uint16_t op, const std::string &payload) {
    if (payload.size() > kMaxMessage) return false;
    char head[6];
    uint32_t n = (uint32_t)payload.size();
    std::memcpy(head, &n, 4);
    std::memcpy(head + 4, &op, 2);
    // one send for small messages: the step's channels go many times a second
    if (payload.size() <= 256) {
        char buf[6 + 256];
        std::memcpy(buf, head, 6);
        std::memcpy(buf + 6, payload.data(), payload.size());
        return s.sendAll(buf, 6 + payload.size());
    }
    return s.sendAll(head, 6) && s.sendAll(payload.data(), payload.size());
}

bool recvMessage(LoopbackSocket &s, uint16_t &op, std::string &payload) {
    char head[6];
    if (!s.recvAll(head, 6)) return false;
    uint32_t n;
    std::memcpy(&n, head, 4);
    std::memcpy(&op, head + 4, 2);
    if (n > kMaxMessage) return false;
    payload.resize(n);
    return n == 0 || s.recvAll(&payload[0], n);
}

}  // namespace wire
}  // namespace fpv
