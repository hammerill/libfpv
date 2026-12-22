// libfpv - the flight recording's format: records, chunks and files
// (docs/DECISIONS.md, D52). Every field is written explicitly, little
// endian, so a file never depends on fpv_frame's layout (which differs
// between builds) and newer libfpv versions read older files: a record
// only ever grows at its end, and readers skip unknown records and the
// trailing bytes of known ones.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "audio/synth.h"
#include "fpv_math.h"
#include "libfpv.h"
#include "simapi/state.h"

namespace fpv::rec {

// --- bytes ---------------------------------------------------------------------

struct Out {
    std::string b;
    void raw(const void *p, size_t n) { b.append((const char *)p, n); }
    void u8(uint8_t v) { raw(&v, 1); }
    void u32(uint32_t v) { raw(&v, 4); }  // every platform libfpv builds for is little endian
    void i32(int32_t v) { raw(&v, 4); }
    void f32(float v) { raw(&v, 4); }
    void f64(double v) { raw(&v, 8); }
    void vec(Vec3 v) { f32(v.x), f32(v.y), f32(v.z); }
    void quat(Quat q) { f32(q.x), f32(q.y), f32(q.z), f32(q.w); }
    void str(const std::string &s) {
        u32((uint32_t)s.size());
        raw(s.data(), s.size());
    }
};

struct In {
    const uint8_t *p = nullptr;
    size_t left = 0;
    bool ok = true;
    In(const void *data, size_t n) : p((const uint8_t *)data), left(n) {}
    // Past the end reads zeros (a record from an older libfpv is shorter).
    void raw(void *d, size_t n) {
        if (n > left) {
            std::memset(d, 0, n);
            if (left) std::memcpy(d, p, left);
            p += left;
            left = 0;
            return;
        }
        std::memcpy(d, p, n);
        p += n;
        left -= n;
    }
    uint8_t u8() { uint8_t v; raw(&v, 1); return v; }
    uint32_t u32() { uint32_t v; raw(&v, 4); return v; }
    int32_t i32() { int32_t v; raw(&v, 4); return v; }
    float f32() { float v; raw(&v, 4); return v; }
    double f64() { double v; raw(&v, 8); return v; }
    Vec3 vec() { Vec3 v; v.x = f32(); v.y = f32(); v.z = f32(); return v; }
    Quat quat() { Quat q; q.x = f32(); q.y = f32(); q.z = f32(); q.w = f32(); return q; }
    std::string str() {
        uint32_t n = u32();
        if (n > left) { ok = false; n = (uint32_t)left; }
        std::string s((const char *)p, n);
        p += n;
        left -= n;
        return s;
    }
};

// --- records -------------------------------------------------------------------
// Internal units (metres, libfpv's own axes: Y up, Z forward), whatever the
// recording game's coordinates: a replay converts to the replaying game's.

enum class Type : uint8_t {
    Sample = 1,  // PoseSample, kPoseSampleHz
    Frame = 2,   // FrameRec, each host frame
    Osd = 3,     // OsdRec, when the grid changes (and at each chunk's start)
    Video = 4,   // VideoRec, each field of the video feed
    Impact = 5,  // ImpactEvent
    Marker = 6,  // MarkerRec
    Audio = 7,   // AudioRec, up to 100 Hz
    Host = 8,    // HostRec, fpv_record_host_data
};

// One host frame: what the pose samples don't carry.
struct FrameRec {
    double simTime = 0;
    uint32_t flags = 0;  // fpv_drone_flags
    uint32_t armingDisableFlags = 0;
    std::string armingText;
    float altitude = -1;  // m, -1 = none
    struct Motor {
        float thrust = 0, current = 0, temperature = 0, command = 0;
        uint32_t flags = 0;
    } motors[4];
    float batVoltage = 0, batCellVoltage = 0, batCurrent = 0, mahDrawn = 0, capacityMah = 0;
    uint32_t cellCount = 0;
    float videoNoise = 0, videoBreakup = 0, videoSignal = 1;
    uint32_t videoDigital = 0;
    std::vector<float> channels;
    Vec3 wind;
    uint32_t portalPasses = 0;
    int32_t lastPortal = -1;
    uint32_t cargoFlags = 0;
    Vec3 cargoPos, cargoVel;
    // the FPV camera as the frame had it: lens and mount
    float fovY = 100, aspect = 4.0f / 3.0f, k1 = 0, k2 = 0, zoom = 1, nearM = 0.01f;
    float uptiltRad = 0;
    Vec3 cameraOffset;
    Vec3 pilotPos;
    Vec3 gravityUp{0, 1, 0};
    uint32_t view = 0;  // the player's view then (fpv_view; older files: 0, FPV)
};

struct OsdRec {
    double simTime = 0;
    uint32_t revision = 0;
    uint8_t grid[FPV_OSD_ROWS * FPV_OSD_COLS] = {};  // the canvas's top left (all of an analog one)
    // Since libfpv 1.10.0 (older files: the grid, 30 x 16): the whole canvas,
    // in rows of FPV_OSD_MAX_COLS; written as cols, rows, then its cells
    uint32_t cols = FPV_OSD_COLS, rows = FPV_OSD_ROWS;
    uint8_t canvas[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS] = {};
    // Fills `grid` from `canvas`.
    void cropGrid() {
        for (int r = 0; r < FPV_OSD_ROWS; r++) std::memcpy(grid + r * FPV_OSD_COLS, canvas + r * FPV_OSD_MAX_COLS, FPV_OSD_COLS);
    }
};

struct VideoRec {
    double simTime = 0;
    fpv_video_feed feed{};  // only the fields up to osd_rows, and line_count lines
    uint32_t linkWarning = 0;  // fpv_frame.video_link_warning
};

struct MarkerRec {
    double simTime = 0;
    uint32_t kind = 0;  // fpv_marker_kind
    float value = 0;
};

struct AudioRec {
    double simTime = 0;
    AudioParams p;
};

struct HostRec {
    double simTime = 0;
    uint32_t tag = 0;
    std::string data;
};

void put(Out &o, const PoseSample &s);
void put(Out &o, const FrameRec &f);
void put(Out &o, const OsdRec &r);
void put(Out &o, const VideoRec &r);
void put(Out &o, double simTime, const ImpactEvent &e);
void put(Out &o, const MarkerRec &m);
void put(Out &o, const AudioRec &a);
void put(Out &o, const HostRec &h);

void get(In &i, PoseSample &s);
void get(In &i, FrameRec &f);
void get(In &i, OsdRec &r);
void get(In &i, VideoRec &r);
void get(In &i, double &simTime, ImpactEvent &e);
void get(In &i, MarkerRec &m);
void get(In &i, AudioRec &a);
void get(In &i, HostRec &h);

// A record in a chunk's raw bytes: type, payload size, payload.
template <typename... T>
void record(std::string &raw, Type type, const T &...v) {
    Out o;
    (put(o, v), ...);
    uint8_t t = (uint8_t)type;
    uint32_t n = (uint32_t)o.b.size();
    raw.append((const char *)&t, 1);
    raw.append((const char *)&n, 4);
    raw += o.b;
}
inline void recordImpact(std::string &raw, double simTime, const ImpactEvent &e) {
    Out o;
    put(o, simTime, e);
    uint8_t t = (uint8_t)Type::Impact;
    uint32_t n = (uint32_t)o.b.size();
    raw.append((const char *)&t, 1);
    raw.append((const char *)&n, 4);
    raw += o.b;
}

// Walks a chunk's raw bytes: fn(type, In over the payload) for each record.
template <typename F>
bool forEachRecord(const std::string &raw, F &&fn) {
    size_t at = 0;
    while (at + 5 <= raw.size()) {
        uint8_t t = (uint8_t)raw[at];
        uint32_t n;
        std::memcpy(&n, raw.data() + at + 1, 4);
        at += 5;
        if (n > raw.size() - at) return false;
        In in(raw.data() + at, n);
        fn((Type)t, in);
        at += n;
    }
    return at == raw.size();
}

// --- chunks --------------------------------------------------------------------
// About a second of records, compressed with zstd. The video feed's fields
// go in chunks of their own, so a replay keeps everything else decoded and
// unpacks the feed a second at a time.

enum class ChunkKind : uint8_t { Main = 0, Video = 1 };

struct Chunk {
    ChunkKind kind = ChunkKind::Main;
    double t0 = 0, t1 = 0;  // simulated time it covers
    uint32_t rawSize = 0;
    std::string packed;  // zstd
};
using ChunkPtr = std::shared_ptr<const Chunk>;

ChunkPtr packChunk(ChunkKind kind, double t0, double t1, const std::string &raw, int level);
bool unpackChunk(const Chunk &c, std::string &raw);
// The chunk without its records after `end` (every record starts with its
// time): packed again, the same chunk if none is, nullptr if all are.
ChunkPtr trimChunk(const ChunkPtr &c, double end, int level);

// --- files ---------------------------------------------------------------------
//   "LIBFPVR\0", u32 format version, u32 header size, the header (JSON),
//   then chunks: "CHNK", u8 kind, 3 bytes 0, f64 t0, f64 t1, u32 raw size,
//   u32 packed size, the packed bytes.

constexpr uint32_t kFormatVersion = 1;
constexpr const char *kExtension = ".fpvrec";

// A chunk as the file holds it ("CHNK" and the rest), appended to `out`.
void putChunk(std::string &out, const Chunk &c);
// Writes the file (through a temporary one, renamed over it): the header,
// then the chunks already in the file at `chunksBefore` (putChunk's bytes,
// copied as they are; "" = none), then `chunks`. A long flight's first
// part waits on disk that way, never all in memory.
bool writeRecording(const std::string &path, const std::string &headerJson, const std::vector<ChunkPtr> &chunks,
                    const std::string &chunksBefore = std::string());
// Reads the header and the chunks. False with `error` set when it is not a
// recording, or from a newer format.
bool readRecording(const std::string &path, std::string &headerJson, std::vector<ChunkPtr> &chunks,
                   std::string &error, bool headerOnly = false);

}  // namespace fpv::rec
