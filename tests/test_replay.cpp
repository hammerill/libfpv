// libfpv - flight recording and replay (D52) without the library: the
// format's records, chunks and files (old files read by newer code), the
// recorder's flights (long ones too) and its folder's size limit.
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

    // The quad's measured sound travels with the flight's; a file from before
    // it ends earlier, and plays the generic drone.
    rec::AudioRec a;
    a.simTime = 3;
    a.p.rpm[2] = 27000;
    a.p.hearing.onboardReverb = 0.25f;
    a.p.hearing.axis = -0.5f;
    a.p.sound.gain = 13;
    a.p.sound.tones = 2, a.p.sound.bands = 1;
    a.p.sound.tone[0] = {3, -54, 2, 0};
    a.p.sound.tone[1] = {6, -62, 3.6f, 0.8f};
    a.p.sound.band[0] = {4800, 2.9f, -83};
    rec::Out ao;
    rec::put(ao, a);
    rec::In ai(ao.b.data(), ao.b.size());
    rec::AudioRec back;
    rec::get(ai, back);
    CHECK(ai.ok && ai.left == 0 && back.p.hearing.axis == -0.5f && back.p.sound.gain == 13 && back.p.sound.tones == 2 &&
              back.p.sound.tone[1].order == 6 && back.p.sound.tone[1].axial == 0.8f && back.p.sound.band[0].hz == 4800,
          "the measured sound reads back");
    rec::AudioRec damaged = a;
    damaged.p.sound.tone[1].order = 200;  // past the synth's tables
    rec::Out bo;
    rec::put(bo, damaged);
    rec::In bi(bo.b.data(), bo.b.size());
    rec::get(bi, back);
    CHECK(!back.p.sound.measured(), "a damaged sound is left out");
    rec::AudioRec plain = a;
    plain.p.sound = MotorSound{};
    rec::Out po;
    rec::put(po, plain);
    std::string before = po.b.substr(0, po.b.size() - 8);  // without the axis and the sound
    rec::In pi(before.data(), before.size());
    rec::get(pi, back);
    CHECK(!back.p.sound.measured() && back.p.rpm[2] == 27000 && back.p.hearing.onboardReverb == 0.25f,
          "an older sound record: the generic drone");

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
    // the video feed (flags 0: off), a field a frame while it is on
    fpv_video_feed video{};
    // Betaflight's log: this many bytes a frame while armed, all of them kept in `bbSent`
    size_t bbPerFrame = 0;
    std::string bb, bbSent;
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
            if (video.flags) video.field++;
            f.video = &video;
            bb.clear();
            if (armed && bbPerFrame) {
                for (size_t i = 0; i < bbPerFrame; i++) bb += (char)('a' + (bbSent.size() + i) % 26);
                bbSent += bb;
            }
            f.blackbox = &bb;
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

// A flight far longer than the ring buffer is saved whole: what leaves the
// ring waits on disk (its chunks and its blackbox log), also through a
// "Save flight" in the middle, and nothing of it is left behind.
static void testLongFlight() {
    std::printf("long flight\n");
    fs::path dir = tempDir("long");
    FakeFlight ff;
    RecorderConfig c;
    c.dir = dir.string();
    c.memorySeconds = 30;  // the least the ring keeps
    ff.rec.configure(c);
    ff.bbPerFrame = 300;   // about 19 KB a second: several spills of the log
    ff.run(3, false);
    ff.run(100, true);
    std::string kept = ff.rec.save();  // the player's "Save flight", 100 s in
    ff.rec.flush();
    {
        Recording r;
        std::string error;
        CHECK(r.load(kept, error), "saved while flying: %s", error.c_str());
        CHECK(std::fabs(r.duration() - 102) < 0.2, "the whole flight so far, not the ring's 30 s (%.2f s)", r.duration());
        CHECK(!r.samples().empty() && r.samples().front().simTime < 1.1 + 1e-6,
              "from 2 s before the arm (%.3f)", r.samples().empty() ? -1.0 : r.samples().front().simTime);
    }
    ff.run(100, true);
    ff.run(16, false);
    ff.rec.flush();
    std::vector<fs::path> f = files(dir);
    size_t recs = 0, spills = 0;
    for (const fs::path &p : f) {
        recs += p.extension() == rec::kExtension;
        spills += p.extension() == ".fpvspill";
    }
    CHECK(recs == 1 && spills == 0, "one recording, nothing left on the side (%zu, %zu)", recs, spills);
    Recording r;
    std::string error;
    CHECK(r.load(kept, error), "it loads: %s", error.c_str());
    // 2 s before the arm, 200 s armed, 1.5 s after
    CHECK(std::fabs(r.duration() - 203.5) < 0.2, "the whole flight (%.2f s)", r.duration());
    bool ordered = true;
    for (size_t i = 1; i < r.samples().size(); i++) ordered = ordered && r.samples()[i].simTime > r.samples()[i - 1].simTime;
    CHECK(ordered && r.samples().size() > 200 * 490, "every sample, in order (%zu)", r.samples().size());
    int arms = 0;
    for (const rec::MarkerRec &m : r.meta().markers) arms += m.kind == FPV_MARKER_ARM;
    CHECK(arms == 1, "its arm marker, from long before the ring (%d)", arms);
    std::string bbl;
    {
        std::ifstream in(blackboxPath(kept), std::ios::binary);
        bbl.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    }
    CHECK(bbl.size() == ff.bbSent.size() && bbl == ff.bbSent, "the whole blackbox log (%zu of %zu bytes)", bbl.size(),
          ff.bbSent.size());
    fs::remove_all(dir);
}

// The feed turned off mid-flight (F8 > Camera): the replay has none from
// then on, not its last field held (the game's goggles would hold its
// picture). A file without the record of it going off (older libfpv): the
// same, once the last field is old.
static void testVideoTurnedOff() {
    std::printf("video turned off\n");
    fs::path dir = tempDir("video");
    FakeFlight ff;
    RecorderConfig c;
    c.dir = dir.string();
    ff.rec.configure(c);
    ff.video.flags = FPV_VIDEO_FEED_RESOLUTION;
    ff.run(3, false);
    ff.run(3, true);  // on until 6 s
    ff.video.flags = 0;
    ff.run(4, true);
    ff.run(16, false);
    ff.rec.flush();
    std::vector<fs::path> f = files(dir);
    CHECK(f.size() == 1, "one flight (%zu)", f.size());
    if (f.size() == 1) {
        Recording r;
        std::string error;
        CHECK(r.load(f[0].string(), error), "it loads: %s", error.c_str());
        rec::VideoRec v, w;
        bool on = r.videoAt(5.0, v);
        CHECK(on && v.feed.flags == FPV_VIDEO_FEED_RESOLUTION, "the feed while it was on");
        bool moved = on && r.videoAt(5.5, w) && w.feed.field != v.feed.field;
        CHECK(moved, "its fields go on");
        CHECK(!r.videoAt(6.2, v) && !r.videoAt(9.0, v), "none once it is off");
    }
    // an older file: fields until 1 s, then nothing said
    std::string raw;
    for (int i = 0; i < 60; i++) {
        rec::VideoRec v;
        v.simTime = i / 60.0;
        v.feed.flags = FPV_VIDEO_FEED_RESOLUTION;
        v.feed.field = (uint32_t)i;
        rec::record(raw, rec::Type::Video, v);
    }
    std::string samples;
    for (int i = 0; i <= 5000; i++) {
        PoseSample s;
        s.simTime = i * 0.002;
        rec::record(samples, rec::Type::Sample, s);
    }
    RecordingMeta m;
    m.start = 0;
    m.end = 10;
    std::string path = (dir / "old.fpvrec").string();
    CHECK(rec::writeRecording(path, metaToJson(m),
                              {rec::packChunk(rec::ChunkKind::Main, 0, 10, samples, 3),
                               rec::packChunk(rec::ChunkKind::Video, 0, 1, raw, 3)}),
          "writes");
    Recording old;
    std::string error;
    CHECK(old.load(path, error), "it loads: %s", error.c_str());
    rec::VideoRec v;
    CHECK(old.videoAt(0.5, v) && v.feed.field == 30, "its fields (%u)", v.feed.field);
    CHECK(!old.videoAt(5.0, v), "no feed long after its last field");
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

int main() {
    testRecords();
    testChunksAndFiles();
    testRecorderFlights();
    testLongFlight();
    testVideoTurnedOff();
    testCleanup();
    std::printf("%s (%d failures)\n", g_failures ? "FAILED" : "all passed", g_failures);
    return g_failures ? 1 : 0;
}
