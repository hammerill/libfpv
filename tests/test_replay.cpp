// libfpv - flight recording and replay (D52) without the library: the
// format's records, chunks and files (old files read by newer code), the
// recorder's flights and its folder's size limit, and the action camera's
// stabilization (smoothing, the crop budget, the horizon).
// SPDX-License-Identifier: GPL-3.0-or-later
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <string>
#include <vector>

#include "replay/format.h"
#include "replay/recorder.h"
#include "replay/recording.h"
#include "replay/stabilizer.h"

using namespace fpv;
namespace fs = std::filesystem;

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

static fs::path tempDir(const char *name) {
    fs::path d = fs::temp_directory_path() /
                 ("libfpv-replay-" + std::string(name) + "-" +
                  std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(d);
    return d;
}

// --- the format ----------------------------------------------------------------------

static void testRecords() {
    std::printf("records\n");
    PoseSample s;
    s.simTime = 12.345;
    s.pos = {1, 2, 3};
    s.vel = {4, 5, 6};
    s.angVel = {7, 8, 9};
    s.rot = normalize(Quat{0.1f, 0.2f, 0.3f, 0.9f});
    s.rpm[2] = 23000;
    s.propDamage[1] = 0.5f;
    s.teleports = 3;
    rec::FrameRec f;
    f.simTime = 12.35;
    f.flags = 0x55;
    f.armingText = "THROTTLE ANGLE";
    f.motors[3].temperature = 61;
    f.channels = {0.1f, -0.2f, 0.3f};
    f.pilotPos = {10, 0, -5};
    f.fovY = 123;
    rec::VideoRec v;
    v.simTime = 12.36;
    v.feed.flags = 3;
    v.feed.field = 777;
    v.feed.line_count = 263;
    for (int i = 0; i < 263 * 8; i++) v.feed.lines[i] = (uint8_t)(i * 7);
    v.feed.osd_rows = 13;
    rec::HostRec h;
    h.simTime = 1;
    h.tag = 42;
    h.data = std::string("\0\1\2 game", 9);

    std::string raw;
    rec::record(raw, rec::Type::Sample, s);
    rec::record(raw, rec::Type::Frame, f);
    rec::record(raw, rec::Type::Video, v);
    rec::record(raw, rec::Type::Host, h);
    // a record of a newer libfpv: skipped
    raw += std::string("\x63\x04\x00\x00\x00" "abcd", 9);
    int n = 0;
    bool ok = rec::forEachRecord(raw, [&](rec::Type t, rec::In &in) {
        n++;
        if (t == rec::Type::Sample) {
            PoseSample g;
            rec::get(in, g);
            CHECK(g.simTime == s.simTime && g.pos.y == 2 && g.rot.w == s.rot.w && g.rpm[2] == 23000 &&
                      g.propDamage[1] == 0.5f && g.teleports == 3,
                  "the sample reads back");
        } else if (t == rec::Type::Frame) {
            rec::FrameRec g;
            rec::get(in, g);
            CHECK(g.flags == 0x55 && g.armingText == f.armingText && g.motors[3].temperature == 61 &&
                      g.channels.size() == 3 && g.channels[2] == 0.3f && g.pilotPos.z == -5 && g.fovY == 123,
                  "the frame reads back");
        } else if (t == rec::Type::Video) {
            static rec::VideoRec g;
            rec::get(in, g);
            CHECK(g.feed.field == 777 && g.feed.line_count == 263 && g.feed.osd_rows == 13 &&
                      std::memcmp(g.feed.lines, v.feed.lines, 263 * 8) == 0,
                  "the video field reads back");
        } else if (t == rec::Type::Host) {
            rec::HostRec g;
            rec::get(in, g);
            CHECK(g.tag == 42 && g.data == h.data, "the host data reads back");
        }
    });
    CHECK(ok && n == 5, "every record walked (%d)", n);

    // An older libfpv's record: shorter. The fields it lacks read as zero.
    rec::Out o;
    rec::put(o, f);
    std::string older = o.b.substr(0, o.b.size() - 12);  // without gravityUp
    rec::In in(older.data(), older.size());
    rec::FrameRec g;
    g.gravityUp = {9, 9, 9};
    rec::get(in, g);
    CHECK(g.pilotPos.z == -5 && g.gravityUp.x == 0 && g.gravityUp.y == 0, "an older record: the rest reads zero");
}

static void testChunksAndFiles() {
    std::printf("chunks and files\n");
    std::string raw;
    for (int i = 0; i < 1000; i++) {
        PoseSample s;
        s.simTime = i * 0.002;
        s.pos = {std::sin(i * 0.01f), 1, 0};
        rec::record(raw, rec::Type::Sample, s);
    }
    rec::ChunkPtr c = rec::packChunk(rec::ChunkKind::Main, 0, 2, raw, 3);
    CHECK(c && c->packed.size() < raw.size() / 3, "zstd packs the samples (%zu of %zu)", c ? c->packed.size() : 0,
          raw.size());
    std::string back;
    CHECK(c && rec::unpackChunk(*c, back) && back == raw, "and unpacks them");

    fs::path dir = tempDir("file");
    std::string path = (dir / "a.fpvrec").string();
    RecordingMeta m;
    m.libfpvVersion = "1.7.0";
    m.quad = "Freestyler 5\"";
    m.start = 0;
    m.end = 2;
    m.markers.push_back({1.0, 2, 5.5f});
    CHECK(rec::writeRecording(path, metaToJson(m), {c}), "writes");
    Recording r;
    std::string error;
    CHECK(r.load(path, error), "loads: %s", error.c_str());
    CHECK(r.samples().size() == 1000 && r.meta().quad == m.quad && r.meta().markers.size() == 1 &&
              r.meta().markers[0].value == 5.5f,
          "everything is back (%zu samples)", r.samples().size());
    ReplayPose p = r.poseAt(0.5 + 0.001);
    CHECK(p.valid && std::fabs(p.pos.x - std::sin(250.5f * 0.01f)) < 0.01f, "interpolated between samples (%.4f)", p.pos.x);

    // a damaged tail: what came before still plays
    {
        std::ofstream f(path, std::ios::binary | std::ios::app);
        f << "CHNK\x01garbage";
    }
    Recording r2;
    CHECK(r2.load(path, error) && r2.samples().size() == 1000, "a damaged tail is ignored");
    // a newer format: refused, with a reason
    {
        std::fstream f(path, std::ios::binary | std::ios::in | std::ios::out);
        f.seekp(8);
        uint32_t v = rec::kFormatVersion + 1;
        f.write((const char *)&v, 4);
    }
    Recording r3;
    CHECK(!r3.load(path, error) && error.find("newer") != std::string::npos, "a newer format is refused: %s",
          error.c_str());
    fs::remove_all(dir);
}

// --- the recorder ------------------------------------------------------------------------

struct FakeFlight {
    Recorder rec;
    double t = 0;
    std::vector<PoseSample> samples;
    rec::FrameRec frame;
    uint8_t osd[FPV_OSD_ROWS * FPV_OSD_COLS];
    RecordingMeta ctx;
    AudioParams audio;
    std::vector<ImpactEvent> impacts;
    bool cheats = false;
    FakeFlight() { std::memset(osd, ' ', sizeof osd); }
    void run(double seconds, bool armed) {
        for (double end = t + seconds; t < end - 1e-9;) {
            samples.clear();
            for (int i = 0; i < 8; i++) {  // 500 Hz, 60 fps-ish
                t += 0.002;
                PoseSample s;
                s.simTime = t;
                s.pos = {0, armed ? (float)t : 0, 0};
                samples.push_back(s);
            }
            frame.simTime = t;
            RecorderFrame f;
            f.simTime = t;
            f.active = true;
            f.armed = armed;
            f.samples = &samples;
            f.frame = &frame;
            f.osd = osd;
            f.impacts = &impacts;
            f.audio = &audio;
            f.context = &ctx;
            f.cheats = cheats;
            rec.frame(f);
        }
    }
};

static std::vector<fs::path> files(const fs::path &dir) {
    std::vector<fs::path> out;
    for (auto &e : fs::directory_iterator(dir)) out.push_back(e.path());
    std::sort(out.begin(), out.end());
    return out;
}

static void testRecorderFlights() {
    std::printf("recorder flights\n");
    fs::path dir = tempDir("flights");
    FakeFlight ff;
    RecorderConfig c;
    c.dir = dir.string();
    ff.ctx.quad = "Test quad";
    ff.rec.configure(c);
    ff.run(5, false);    // on the ground, disarmed: nothing saved
    ff.run(1, true);     // too short a flight
    ff.run(16, false);   // past the re-arm window: dropped
    ff.rec.flush();
    CHECK(files(dir).empty(), "no file for a 1 s arm (%zu)", files(dir).size());
    ff.run(6, true);
    ff.run(14, false);   // disarmed, within the re-arm window (15 s)
    ff.rec.flush();
    CHECK(files(dir).empty(), "not saved while it may still be re-armed");
    ff.run(1.1, false);
    ff.rec.flush();
    std::vector<fs::path> f = files(dir);
    CHECK(f.size() == 1, "one flight saved after the re-arm window (%zu)", f.size());
    if (f.size() == 1) {
        Recording r;
        std::string error;
        CHECK(r.load(f[0].string(), error), "it loads: %s", error.c_str());
        // 2 s before the arm, 6 s armed, 1.5 s after: the window's 15 s cut off
        CHECK(std::fabs(r.duration() - 9.5) < 0.1, "pre-roll, flight and post-roll (%.2f s)", r.duration());
        CHECK(!r.samples().empty() && r.samples().back().simTime <= r.meta().end + 1e-6,
              "nothing in the file after its end (%.3f, end %.3f)", r.samples().back().simTime, r.meta().end);
        CHECK(!r.meta().cheats, "no cheats");
        bool arm = false, disarm = false;
        for (const rec::MarkerRec &m : r.meta().markers) arm |= m.kind == FPV_MARKER_ARM, disarm |= m.kind == FPV_MARKER_DISARM;
        CHECK(arm && disarm, "arm and disarm markers");
        CHECK(r.meta().quad == "Test quad", "the header's quad");
    }
    // the player's "Save flight" while flying: kept, and the whole flight
    // goes into the same file at the end
    ff.run(3, true);
    std::string kept = ff.rec.save();
    ff.rec.flush();
    CHECK(!kept.empty() && keptFileName(kept) && fs::exists(kept), "saved while flying: %s", kept.c_str());
    ff.run(4, true);
    ff.run(16, false);
    ff.rec.flush();
    f = files(dir);
    CHECK(f.size() == 2, "the kept flight is one file (%zu)", f.size());
    Recording r;
    std::string error;
    CHECK(r.load(kept, error) && r.duration() > 8.5, "with the whole flight (%.2f s)", r.duration());
    // a crash, then armed again within the window: one flight, with both
    // arms; settle() (the player opens the list) saves it before the window
    // ends, and arming after that is a new flight
    ff.cheats = true;
    ff.run(3, true);
    ff.run(8, false);
    ff.cheats = false;
    ff.run(3, true);
    ff.run(2, false);
    ff.rec.settle();
    ff.rec.flush();
    f = files(dir);
    CHECK(f.size() == 3, "re-armed within the window: one more file (%zu)", f.size());
    {
        Recording r2;
        std::string error;
        std::string last2 = ff.rec.lastSaved();
        CHECK(r2.load(last2, error), "it loads: %s", error.c_str());
        int arms = 0;
        for (const rec::MarkerRec &m : r2.meta().markers) arms += m.kind == FPV_MARKER_ARM;
        CHECK(arms == 2, "both arms in it (%d)", arms);
        // 2 s + 3 s + 8 s + 3 s + 1.5 s
        CHECK(std::fabs(r2.duration() - 17.5) < 0.1, "from the first arm to 1.5 s after the last disarm (%.2f s)",
              r2.duration());
        CHECK(r2.meta().cheats, "cheats on during a part of it: marked");
    }
    // after landing: the last flight is kept (renamed)
    ff.run(3, true);
    ff.run(16, false);
    ff.rec.flush();
    std::string last = ff.rec.lastSaved();
    CHECK(!keptFileName(last), "an automatic save");
    std::string pinned = ff.rec.save();
    CHECK(keptFileName(pinned) && fs::exists(pinned) && !fs::exists(last), "kept after landing: %s", pinned.c_str());
    fs::remove_all(dir);
}

static void testCleanup() {
    std::printf("size limit\n");
    fs::path dir = tempDir("cleanup");
    auto make = [&](const char *name, size_t size) { std::ofstream(dir / name, std::ios::binary) << std::string(size, 'x'); };
    make("2026-01-01_10-00-00.fpvrec", 4000);
    make("2026-01-01_11-00-00-kept.fpvrec", 50000);  // over the limit alone: not counted
    make("2026-01-01_12-00-00.fpvrec", 4000);
    make("2026-01-01_13-00-00.fpvrec", 4000);
    make("notes.txt", 100000);  // not a recording: never touched
    Recorder::cleanup(dir.string(), 9000, (dir / "2026-01-01_13-00-00.fpvrec").string());
    // 12000 bytes of automatic flights over a 9000 limit: only the oldest goes
    CHECK(!fs::exists(dir / "2026-01-01_10-00-00.fpvrec"), "the oldest goes");
    CHECK(fs::exists(dir / "2026-01-01_12-00-00.fpvrec"), "the next stays: kept flights don't count");
    CHECK(fs::exists(dir / "2026-01-01_11-00-00-kept.fpvrec"), "a kept one stays");
    CHECK(fs::exists(dir / "2026-01-01_13-00-00.fpvrec"), "the one just saved stays");
    CHECK(fs::exists(dir / "notes.txt"), "other files stay");
    fs::remove_all(dir);
}

// --- the stabilizer --------------------------------------------------------------------

static float angleBetween(Quat a, Quat b) {
    return 2.0f * std::acos(std::min(1.0f, std::fabs(qdot(a, b))));
}

// A camera flying forward, turning slowly, shaken by propwash.
static void track(std::vector<double> &t, std::vector<Quat> &q, std::vector<uint32_t> &seg, float shakeDeg,
                  float yawRate, float rollDeg = 0) {
    std::mt19937 rng(7);
    std::normal_distribution<float> n(0, 1);
    for (int i = 0; i < 5000; i++) {  // 10 s at 500 Hz
        double ti = i * 0.002;
        float s = shakeDeg * kPi / 180;
        Quat shake = axisAngle({1, 0, 0}, s * (std::sin((float)ti * 60) + 0.3f * n(rng))) *
                     axisAngle({0, 1, 0}, s * std::sin((float)ti * 47 + 1));
        Quat turn = axisAngle({0, 1, 0}, yawRate * (float)ti) * axisAngle({0, 0, 1}, rollDeg * kPi / 180);
        t.push_back(ti);
        q.push_back(normalize(turn * shake));
        seg.push_back(0);
    }
}

static void testStabilizer() {
    std::printf("stabilizer\n");
    StabLens wide = stabLens(96, 16.0f / 9.0f, StabMode::Smooth, 0.82f, 0.74f);
    CHECK(stabFovY(wide) < 96 && stabFovY(wide) > 70, "the crop narrows the picture (%.1f deg)", stabFovY(wide));
    StabLens lock = stabLens(96, 16.0f / 9.0f, StabMode::HorizonLock, 0.82f, 0.74f);
    CHECK(stabFovY(lock) < stabFovY(wide), "horizon lock crops more (%.1f deg)", stabFovY(lock));
    // horizon lock's picture fits the sensor turned any way round
    for (int a = 0; a < 360; a += 15)
        CHECK(fitsSensor(axisAngle({0, 0, 1}, a * kPi / 180), lock), "a %d deg roll fits horizon lock's crop", a);

    std::vector<double> t;
    std::vector<Quat> q, out;
    std::vector<uint32_t> seg;
    track(t, q, seg, 2.0f, 0.4f);
    stabilizeTrack(t, q, seg, {0, 1, 0}, StabMode::Off, wide, out);
    CHECK(out.size() == q.size() && angleBetween(out[100], q[100]) < 1e-6f, "off: the camera as it is");

    stabilizeTrack(t, q, seg, {0, 1, 0}, StabMode::Smooth, wide, out);
    // the shake's frame-to-frame motion is mostly gone, the turn stays
    double jitterIn = 0, jitterOut = 0;
    bool fits = true;
    for (size_t i = 1; i < q.size(); i++) {
        jitterIn += angleBetween(q[i], q[i - 1]);
        jitterOut += angleBetween(out[i], out[i - 1]);
        fits = fits && fitsSensor(conj(q[i]) * out[i], wide);
    }
    CHECK(jitterOut < jitterIn * 0.35, "smooth: the shake is gone (%.2f of %.2f rad of motion)", jitterOut, jitterIn);
    CHECK(fits, "smooth: the picture never leaves the sensor");
    Vec3 fIn = rotate(q[4000], {0, 0, 1}), fOut = rotate(out[4000], {0, 0, 1});
    CHECK(dot(fIn, fOut) > std::cos(5 * kPi / 180), "smooth: it follows the turn");

    // A snap faster and wider than the crop: the stabilizer holds on to the
    // edge of the sensor and catches up, never a gimbal.
    std::vector<double> t2;
    std::vector<Quat> q2, out2;
    std::vector<uint32_t> seg2;
    for (int i = 0; i < 2000; i++) {
        t2.push_back(i * 0.002);
        float yaw = i < 1000 ? 0.0f : 1.2f;  // a 70 deg flick at 2 s
        q2.push_back(axisAngle({0, 1, 0}, yaw));
        seg2.push_back(0);
    }
    stabilizeTrack(t2, q2, seg2, {0, 1, 0}, StabMode::Smooth, wide, out2);
    bool allFit = true;
    for (size_t i = 0; i < q2.size(); i++) allFit = allFit && fitsSensor(conj(q2[i]) * out2[i], wide);
    CHECK(allFit, "the snap stays within the crop");
    CHECK(angleBetween(out2[1001], q2[1001]) > 0.05f, "right after the snap the picture lags behind (%.3f rad)",
          angleBetween(out2[1001], q2[1001]));
    CHECK(angleBetween(out2[1999], q2[1999]) < 0.01f, "and catches up (%.4f rad)", angleBetween(out2[1999], q2[1999]));

    // horizon lock: a camera rolled 30 deg shows a level horizon
    std::vector<double> t3;
    std::vector<Quat> q3, out3;
    std::vector<uint32_t> seg3;
    track(t3, q3, seg3, 1.0f, 0.0f, 30.0f);
    stabilizeTrack(t3, q3, seg3, {0, 1, 0}, StabMode::HorizonLock, lock, out3);
    Vec3 right = rotate(out3[2500], {1, 0, 0});
    CHECK(std::fabs(right.y) < 0.03f, "horizon lock: level (right.y %.3f)", right.y);
    // horizon balancing levels up to 45 deg: 30 deg goes level too, 70 leaves 25
    StabLens bal = stabLens(96, 16.0f / 9.0f, StabMode::HorizonBalance, 0.82f, 0.74f);
    stabilizeTrack(t3, q3, seg3, {0, 1, 0}, StabMode::HorizonBalance, bal, out3);
    right = rotate(out3[2500], {1, 0, 0});
    CHECK(std::fabs(right.y) < 0.03f, "horizon balancing: 30 deg levelled (right.y %.3f)", right.y);
    std::vector<double> t4;
    std::vector<Quat> q4, out4;
    std::vector<uint32_t> seg4;
    track(t4, q4, seg4, 0.0f, 0.0f, 70.0f);
    stabilizeTrack(t4, q4, seg4, {0, 1, 0}, StabMode::HorizonBalance, bal, out4);
    float rest = std::asin(std::fabs(rotate(out4[2500], {1, 0, 0}).y)) * 180 / kPi;
    CHECK(std::fabs(rest - 25) < 2, "horizon balancing: 70 deg leaves 25 (%.1f deg)", rest);

    // the live view: smooth too, a little late
    LiveStabilizer live;
    double liveJitter = 0;
    Quat prev{};
    for (size_t i = 0; i < q.size(); i++) {
        Quat s = live.update(t[i], q[i], 0, {0, 1, 0}, StabMode::Smooth, wide);
        if (i) liveJitter += angleBetween(s, prev);
        prev = s;
        CHECK(fitsSensor(conj(q[i]) * s, wide), "live: on the sensor at %zu", i);
        if (!fitsSensor(conj(q[i]) * s, wide)) break;
    }
    CHECK(liveJitter < jitterIn * 0.5, "live: the shake is mostly gone (%.2f of %.2f)", liveJitter, jitterIn);
}

static void testJello() {
    std::printf("jello\n");
    const float still[4] = {0, 0, 0, 0}, none[4] = {0, 0, 0, 0};
    const float spin[4] = {25000, 25500, 24800, 25200}, bent[4] = {0, 0, 1, 0};
    CHECK(angleBetween(jelloRotation(1.0, still, none, 60), Quat{}) < 1e-6f, "motors off: no jello");
    float maxOk = 0, maxBent = 0;
    for (int i = 0; i < 200; i++) {
        double t = i * (1.0 / 60);
        maxOk = std::max(maxOk, angleBetween(jelloRotation(t, spin, none, 60), Quat{}));
        maxBent = std::max(maxBent, angleBetween(jelloRotation(t, spin, bent, 60), Quat{}));
    }
    CHECK(maxOk > 0.001f && maxOk < 0.02f, "a small wobble at speed (%.4f rad)", maxOk);
    CHECK(maxBent > maxOk * 1.5f, "worse with a damaged prop (%.4f rad)", maxBent);
    CHECK(angleBetween(jelloRotation(0.5, spin, none, 60), jelloRotation(0.5, spin, none, 60)) < 1e-7f,
          "the same at the same time");
}

int main() {
    testJello();
    testRecords();
    testChunksAndFiles();
    testRecorderFlights();
    testCleanup();
    testStabilizer();
    std::printf("%s (%d failures)\n", g_failures ? "FAILED" : "all passed", g_failures);
    return g_failures ? 1 : 0;
}
