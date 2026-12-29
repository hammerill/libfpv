// libfpv - the flight recording's format (format.h, docs/DECISIONS.md D52).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "replay/format.h"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>

#include "util/fs.h"
#include "zstd.h"

namespace fpv::rec {

namespace fs = std::filesystem;

// --- records -------------------------------------------------------------------
// A field added to a record goes at the end of its put and get, never in
// between: older files then read it as zero, older readers skip it.

void put(Out &o, const PoseSample &s) {
    o.f64(s.simTime);
    o.vec(s.pos);
    o.quat(s.rot);
    o.vec(s.vel);
    o.vec(s.angVel);
    for (float r : s.rpm) o.f32(r);
    for (float d : s.propDamage) o.f32(d);
    o.u32(s.teleports);
}
void get(In &i, PoseSample &s) {
    s.simTime = i.f64();
    s.pos = i.vec();
    s.rot = i.quat();
    s.vel = i.vec();
    s.angVel = i.vec();
    for (float &r : s.rpm) r = i.f32();
    for (float &d : s.propDamage) d = i.f32();
    s.teleports = i.u32();
}

void put(Out &o, const FrameRec &f) {
    o.f64(f.simTime);
    o.u32(f.flags);
    o.u32(f.armingDisableFlags);
    o.str(f.armingText);
    o.f32(f.altitude);
    for (const FrameRec::Motor &m : f.motors) {
        o.f32(m.thrust), o.f32(m.current), o.f32(m.temperature), o.f32(m.command);
        o.u32(m.flags);
    }
    o.f32(f.batVoltage), o.f32(f.batCellVoltage), o.f32(f.batCurrent), o.f32(f.mahDrawn), o.f32(f.capacityMah);
    o.u32(f.cellCount);
    o.f32(f.videoNoise), o.f32(f.videoBreakup), o.f32(f.videoSignal);
    o.u32(f.videoDigital);
    o.u32((uint32_t)f.channels.size());
    for (float c : f.channels) o.f32(c);
    o.vec(f.wind);
    o.u32(f.portalPasses);
    o.i32(f.lastPortal);
    o.u32(f.cargoFlags);
    o.vec(f.cargoPos), o.vec(f.cargoVel);
    o.f32(f.fovY), o.f32(f.aspect), o.f32(f.k1), o.f32(f.k2), o.f32(f.zoom), o.f32(f.nearM);
    o.f32(f.uptiltRad);
    o.vec(f.cameraOffset);
    o.vec(f.pilotPos);
    o.vec(f.gravityUp);
    o.u32(f.view);
}
void get(In &i, FrameRec &f) {
    f.simTime = i.f64();
    f.flags = i.u32();
    f.armingDisableFlags = i.u32();
    f.armingText = i.str();
    f.altitude = i.f32();
    for (FrameRec::Motor &m : f.motors) {
        m.thrust = i.f32(), m.current = i.f32(), m.temperature = i.f32(), m.command = i.f32();
        m.flags = i.u32();
    }
    f.batVoltage = i.f32(), f.batCellVoltage = i.f32(), f.batCurrent = i.f32(), f.mahDrawn = i.f32();
    f.capacityMah = i.f32();
    f.cellCount = i.u32();
    f.videoNoise = i.f32(), f.videoBreakup = i.f32(), f.videoSignal = i.f32();
    f.videoDigital = i.u32();
    uint32_t n = std::min<uint32_t>(i.u32(), 64);
    f.channels.resize(n);
    for (float &c : f.channels) c = i.f32();
    f.wind = i.vec();
    f.portalPasses = i.u32();
    f.lastPortal = i.i32();
    f.cargoFlags = i.u32();
    f.cargoPos = i.vec(), f.cargoVel = i.vec();
    f.fovY = i.f32(), f.aspect = i.f32(), f.k1 = i.f32(), f.k2 = i.f32(), f.zoom = i.f32(), f.nearM = i.f32();
    f.uptiltRad = i.f32();
    f.cameraOffset = i.vec();
    f.pilotPos = i.vec();
    f.gravityUp = i.vec();
    f.view = i.u32();
}

void put(Out &o, const OsdRec &r) {
    o.f64(r.simTime);
    o.u32(r.revision);
    o.raw(r.grid, sizeof(r.grid));
    o.u32(r.cols), o.u32(r.rows);
    for (uint32_t y = 0; y < r.rows; y++) o.raw(r.canvas + y * FPV_OSD_MAX_COLS, r.cols);
}
void get(In &i, OsdRec &r) {
    r.simTime = i.f64();
    r.revision = i.u32();
    i.raw(r.grid, sizeof(r.grid));
    uint32_t cols = i.u32(), rows = i.u32();
    std::memset(r.canvas, 0, sizeof(r.canvas));
    if (cols >= FPV_OSD_COLS && cols <= FPV_OSD_MAX_COLS && rows >= 1 && rows <= FPV_OSD_MAX_ROWS) {
        r.cols = cols, r.rows = rows;
        for (uint32_t y = 0; y < rows; y++) i.raw(r.canvas + y * FPV_OSD_MAX_COLS, cols);
    } else {
        // an older file: the analog grid
        r.cols = FPV_OSD_COLS, r.rows = FPV_OSD_ROWS;
        for (int y = 0; y < FPV_OSD_ROWS; y++)
            std::memcpy(r.canvas + y * FPV_OSD_MAX_COLS, r.grid + y * FPV_OSD_COLS, FPV_OSD_COLS);
    }
}

void put(Out &o, const VideoRec &r) {
    const fpv_video_feed &v = r.feed;
    o.f64(r.simTime);
    o.u32(v.flags), o.u32(v.system);
    o.f32(v.picture_aspect);
    o.u32(v.raster_width), o.u32(v.raster_height);
    o.f32(v.luma_cycles), o.f32(v.chroma_cycles), o.f32(v.subcarrier_cycles), o.f32(v.sharpening);
    o.u32(v.field), o.u32(v.field_parity);
    o.f32(v.roll), o.f32(v.seed);
    for (float x : v.interference) o.f32(x);
    o.f32(v.block_errors), o.f32(v.softness);
    o.u32(v.frozen);
    o.f32(v.rssi_dbm), o.f32(v.cnr_db);
    o.u32(v.osd_style);
    uint32_t lines = std::min<uint32_t>(v.line_count, FPV_VIDEO_MAX_LINES);
    o.u32(lines);
    o.raw(v.lines, (size_t)lines * 8);
    o.f32(v.chroma_boost), o.f32(v.chroma_tint[0]), o.f32(v.chroma_tint[1]), o.f32(v.hue_sweep);
    o.f32(v.display_aspect);
    o.u32(v.osd_rows);
    o.u32(r.linkWarning);
}
void get(In &i, VideoRec &r) {
    fpv_video_feed &v = r.feed;
    v = fpv_video_feed{};
    r.simTime = i.f64();
    v.flags = i.u32(), v.system = i.u32();
    v.picture_aspect = i.f32();
    v.raster_width = i.u32(), v.raster_height = i.u32();
    v.luma_cycles = i.f32(), v.chroma_cycles = i.f32(), v.subcarrier_cycles = i.f32(), v.sharpening = i.f32();
    v.field = i.u32(), v.field_parity = i.u32();
    v.roll = i.f32(), v.seed = i.f32();
    for (float &x : v.interference) x = i.f32();
    v.block_errors = i.f32(), v.softness = i.f32();
    v.frozen = i.u32();
    v.rssi_dbm = i.f32(), v.cnr_db = i.f32();
    v.osd_style = i.u32();
    v.line_count = std::min<uint32_t>(i.u32(), FPV_VIDEO_MAX_LINES);
    i.raw(v.lines, (size_t)v.line_count * 8);
    v.chroma_boost = i.f32(), v.chroma_tint[0] = i.f32(), v.chroma_tint[1] = i.f32(), v.hue_sweep = i.f32();
    v.display_aspect = i.f32();
    v.osd_rows = i.u32();
    r.linkWarning = std::min<uint32_t>(i.u32(), FPV_VIDEO_LINK_LOST);  // 0 from an older file
}

void put(Out &o, double simTime, const ImpactEvent &e) {
    o.f64(simTime);
    o.vec(e.point), o.vec(e.normal);
    o.f32(e.speed), o.f32(e.impulse);
    o.u8(e.material);
    o.u32(e.objectId);
    o.i32(e.motorIndex);
}
void get(In &i, double &simTime, ImpactEvent &e) {
    simTime = i.f64();
    e.point = i.vec(), e.normal = i.vec();
    e.speed = i.f32(), e.impulse = i.f32();
    e.material = i.u8();
    e.objectId = i.u32();
    e.motorIndex = i.i32();
}

void put(Out &o, const MarkerRec &m) {
    o.f64(m.simTime);
    o.u32(m.kind);
    o.f32(m.value);
}
void get(In &i, MarkerRec &m) {
    m.simTime = i.f64();
    m.kind = i.u32();
    m.value = i.f32();
}

void put(Out &o, const AudioRec &a) {
    const AudioParams &p = a.p;
    o.f64(a.simTime);
    for (int m = 0; m < 4; m++) o.f32(p.rpm[m]), o.f32(p.load[m]), o.f32(p.damage[m]), o.f32(p.pan[m]);
    o.f32(p.maxRpm), o.f32(p.blades);
    o.u8((p.beeper ? 1 : 0) | (p.motorBeep ? 2 : 0) | (p.paused ? 4 : 0));
    o.f32(p.airflow);
    o.f32(p.windNoise.level), o.f32(p.windNoise.cutoff), o.f32(p.windNoise.buffet);
    const Hearing &h = p.hearing;
    for (float x : {h.fromPilot, h.delay, h.gain, h.airCutoff, h.wallCutoff, h.pan, h.front, h.groundDelay,
                    h.groundGain, h.echoDelay, h.echoGain, h.reverb, h.reverbTime, h.onboardReverb})
        o.f32(x);
    // Since the libfpv after 1.14.4: the quad's measured sound (older files:
    // none, the generic drone, as they were heard then). It hardly costs
    // anything: the same bytes in every record pack to almost nothing.
    const MotorSound &s = p.sound;
    o.f32(h.axis);
    o.f32(s.gain);
    if (!s.measured()) return;
    o.f32(s.rpm), o.f32(s.noiseRpmPower), o.f32(s.noiseAxial);
    o.u8((uint8_t)s.tones), o.u8((uint8_t)s.bands);
    for (int t = 0; t < s.tones; t++)
        o.u8((uint8_t)s.tone[t].order), o.f32(s.tone[t].level), o.f32(s.tone[t].rpmPower), o.f32(s.tone[t].axial);
    for (int b = 0; b < s.bands; b++) o.f32(s.band[b].hz), o.f32(s.band[b].q), o.f32(s.band[b].level);
}
void get(In &i, AudioRec &a) {
    AudioParams &p = a.p;
    p = AudioParams{};
    a.simTime = i.f64();
    for (int m = 0; m < 4; m++) p.rpm[m] = i.f32(), p.load[m] = i.f32(), p.damage[m] = i.f32(), p.pan[m] = i.f32();
    p.maxRpm = i.f32(), p.blades = i.f32();
    uint8_t b = i.u8();
    p.beeper = b & 1, p.motorBeep = b & 2, p.paused = b & 4;
    p.airflow = i.f32();
    p.windNoise.level = i.f32(), p.windNoise.cutoff = i.f32(), p.windNoise.buffet = i.f32();
    Hearing &h = p.hearing;
    for (float *x : {&h.fromPilot, &h.delay, &h.gain, &h.airCutoff, &h.wallCutoff, &h.pan, &h.front, &h.groundDelay,
                     &h.groundGain, &h.echoDelay, &h.echoGain, &h.reverb, &h.reverbTime, &h.onboardReverb})
        *x = i.f32();
    MotorSound &s = p.sound;
    h.axis = i.f32();
    s.gain = i.f32();
    if (!s.measured()) return;
    s.rpm = i.f32(), s.noiseRpmPower = i.f32(), s.noiseAxial = i.f32();
    int tones = i.u8(), bands = i.u8();
    if (tones > MotorSound::kMaxTones || bands > MotorSound::kMaxBands) {
        s = MotorSound{};
        return;
    }
    s.tones = tones, s.bands = bands;
    for (int t = 0; t < tones; t++)
        s.tone[t].order = i.u8(), s.tone[t].level = i.f32(), s.tone[t].rpmPower = i.f32(), s.tone[t].axial = i.f32();
    for (int b = 0; b < bands; b++) s.band[b].hz = i.f32(), s.band[b].q = i.f32(), s.band[b].level = i.f32();
    // a damaged file: the synth indexes by the order and divides by the rest
    bool sane = i.ok && std::isfinite(s.gain) && std::isfinite(s.rpm);
    for (int t = 0; t < tones; t++) sane = sane && s.tone[t].order >= 1 && s.tone[t].order <= MotorSound::kMaxOrder;
    for (int b = 0; b < bands; b++) sane = sane && s.band[b].hz > 0 && s.band[b].q > 0;
    if (!sane) s = MotorSound{};
}

void put(Out &o, const HostRec &h) {
    o.f64(h.simTime);
    o.u32(h.tag);
    o.str(h.data);
}
void get(In &i, HostRec &h) {
    h.simTime = i.f64();
    h.tag = i.u32();
    h.data = i.str();
}

// --- chunks --------------------------------------------------------------------

ChunkPtr trimChunk(const ChunkPtr &c, double end, int level) {
    if (!c || c->t1 <= end) return c;
    if (c->t0 > end) return nullptr;
    std::string raw, kept;
    if (!unpackChunk(*c, raw)) return c;
    size_t at = 0;
    while (at + 5 <= raw.size()) {
        uint32_t n;
        std::memcpy(&n, raw.data() + at + 1, 4);
        if (n > raw.size() - at - 5) break;
        bool keep = true;
        if (n >= 8) {
            In in(raw.data() + at + 5, 8);
            keep = in.f64() <= end + 1e-9;
        }
        if (keep) kept.append(raw, at, 5 + n);
        at += 5 + n;
    }
    if (kept.empty()) return nullptr;
    return packChunk(c->kind, c->t0, end, kept, level);
}

ChunkPtr packChunk(ChunkKind kind, double t0, double t1, const std::string &raw, int level) {
    auto c = std::make_shared<Chunk>();
    c->kind = kind;
    c->t0 = t0;
    c->t1 = t1;
    c->rawSize = (uint32_t)raw.size();
    c->packed.resize(ZSTD_compressBound(raw.size()));
    size_t n = ZSTD_compress(&c->packed[0], c->packed.size(), raw.data(), raw.size(), level);
    if (ZSTD_isError(n)) return nullptr;
    c->packed.resize(n);
    c->packed.shrink_to_fit();
    return c;
}

bool unpackChunk(const Chunk &c, std::string &raw) {
    raw.resize(c.rawSize);
    if (!c.rawSize) return true;
    size_t n = ZSTD_decompress(&raw[0], raw.size(), c.packed.data(), c.packed.size());
    return !ZSTD_isError(n) && n == c.rawSize;
}

// --- files ---------------------------------------------------------------------

static const char kMagic[8] = {'L', 'I', 'B', 'F', 'P', 'V', 'R', '\0'};
static const char kChunkMagic[4] = {'C', 'H', 'N', 'K'};

void putChunk(std::string &out, const Chunk &c) {
    Out o;
    o.raw(kChunkMagic, 4);
    o.u8((uint8_t)c.kind);
    o.u8(0), o.u8(0), o.u8(0);
    o.f64(c.t0), o.f64(c.t1);
    o.u32(c.rawSize);
    o.u32((uint32_t)c.packed.size());
    out += o.b;
    out += c.packed;
}

bool writeRecording(const std::string &path, const std::string &headerJson, const std::vector<ChunkPtr> &chunks,
                    const std::string &chunksBefore) {
    fs::path to = pathFromUtf8(path), tmp = to;
    tmp += ".tmp";
    {
        std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
        if (!f) return false;
        Out o;
        o.raw(kMagic, 8);
        o.u32(kFormatVersion);
        o.str(headerJson);
        f.write(o.b.data(), (std::streamsize)o.b.size());
        if (!chunksBefore.empty()) {
            std::ifstream in(pathFromUtf8(chunksBefore), std::ios::binary);
            if (!in) return false;
            std::vector<char> buf(1u << 16);
            while (in) {
                in.read(buf.data(), (std::streamsize)buf.size());
                if (in.gcount() > 0) f.write(buf.data(), in.gcount());
            }
        }
        std::string c;
        for (const ChunkPtr &p : chunks) {
            c.clear();
            putChunk(c, *p);
            f.write(c.data(), (std::streamsize)c.size());
        }
        if (!f) return false;
    }
    std::error_code ec;
    fs::rename(tmp, to, ec);
    if (ec) {
        fs::remove(to, ec);
        fs::rename(tmp, to, ec);
    }
    return !ec;
}

bool readRecording(const std::string &path, std::string &headerJson, std::vector<ChunkPtr> &chunks,
                   std::string &error, bool headerOnly) {
    chunks.clear();
    std::ifstream f(pathFromUtf8(path), std::ios::binary);
    if (!f) {
        error = "cannot open " + path;
        return false;
    }
    char magic[8];
    uint32_t version = 0, headerSize = 0;
    f.read(magic, 8);
    f.read((char *)&version, 4);
    f.read((char *)&headerSize, 4);
    if (!f || std::memcmp(magic, kMagic, 8) != 0) {
        error = "not a libfpv recording";
        return false;
    }
    if (version > kFormatVersion) {
        error = "recorded by a newer libfpv (format " + std::to_string(version) + ")";
        return false;
    }
    if (headerSize > (64u << 20)) {
        error = "damaged header";
        return false;
    }
    headerJson.resize(headerSize);
    f.read(&headerJson[0], headerSize);
    if (!f) {
        error = "damaged header";
        return false;
    }
    if (headerOnly) return true;
    for (;;) {
        char cm[4];
        if (!f.read(cm, 4)) break;  // the end
        uint8_t kind, pad[3];
        double t0, t1;
        uint32_t rawSize, packedSize;
        f.read((char *)&kind, 1);
        f.read((char *)pad, 3);
        f.read((char *)&t0, 8);
        f.read((char *)&t1, 8);
        f.read((char *)&rawSize, 4);
        f.read((char *)&packedSize, 4);
        if (!f || std::memcmp(cm, kChunkMagic, 4) != 0 || packedSize > (256u << 20) || rawSize > (256u << 20))
            break;  // a damaged tail: keep what came before
        auto c = std::make_shared<Chunk>();
        c->kind = (ChunkKind)kind;
        c->t0 = t0;
        c->t1 = t1;
        c->rawSize = rawSize;
        c->packed.resize(packedSize);
        if (!f.read(&c->packed[0], packedSize)) break;
        if (kind <= (uint8_t)ChunkKind::Video) chunks.push_back(c);  // unknown kinds: a newer stream, skipped
    }
    return true;
}

}  // namespace fpv::rec
