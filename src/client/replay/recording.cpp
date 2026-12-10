// libfpv - a flight recording opened for replay (recording.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "replay/recording.h"

#include <cmath>
#include <filesystem>

#include "nlohmann/json.hpp"
#include "util/fs.h"

namespace fpv {

namespace fs = std::filesystem;
using json = nlohmann::json;

// --- the header ------------------------------------------------------------------

std::string metaToJson(const RecordingMeta &m) {
    json markers = json::array();
    for (const rec::MarkerRec &k : m.markers) markers.push_back({k.simTime, k.kind, k.value});
    json motors = json::array();
    for (const Vec3 &v : m.motorPos) motors.push_back({v.x, v.y, v.z});
    json j = {{"format", m.format},
              {"libfpv", m.libfpvVersion},
              {"title", m.title},
              {"hostName", m.hostName},
              {"hostBuild", m.hostBuild},
              {"level", m.level},
              {"quad", m.quad},
              {"quadFile", m.quadFile},
              {"recordedAt", m.recordedAt},
              {"start", m.start},
              {"end", m.end},
              {"videoFeed", m.videoFeed},
              {"cheats", m.cheats},
              {"osdRows", m.osdRows},
              {"osdNtsc", m.osdNtsc},
              {"osdAspect", m.osdAspect},
              {"markers", markers},
              {"motors", motors}};
    if (!m.presetJson.empty()) {
        json p = json::parse(m.presetJson, nullptr, false);
        if (!p.is_discarded()) j["preset"] = std::move(p);
    }
    return j.dump();
}

bool metaFromJson(const std::string &text, RecordingMeta &m) {
    json j = json::parse(text, nullptr, false);
    if (!j.is_object()) return false;
    try {
        m.format = j.value("format", 1u);
        m.libfpvVersion = j.value("libfpv", std::string());
        m.title = j.value("title", std::string());
        auto preset = j.find("preset");
        if (preset != j.end() && preset->is_object()) m.presetJson = preset->dump();
        m.hostName = j.value("hostName", std::string());
        m.hostBuild = j.value("hostBuild", std::string());
        m.level = j.value("level", std::string());
        m.quad = j.value("quad", std::string());
        m.quadFile = j.value("quadFile", std::string());
        m.recordedAt = j.value("recordedAt", (int64_t)0);
        m.start = j.value("start", 0.0);
        m.end = j.value("end", m.start);
        m.videoFeed = j.value("videoFeed", false);
        m.cheats = j.value("cheats", false);
        m.osdRows = std::clamp(j.value("osdRows", 16), 1, FPV_OSD_ROWS);
        m.osdNtsc = j.value("osdNtsc", false);
        m.osdAspect = j.value("osdAspect", 4.0f / 3.0f);
        m.markers.clear();
        auto mk = j.find("markers");
        if (mk != j.end() && mk->is_array())
            for (const json &e : *mk)
                if (e.is_array() && e.size() >= 3 && e[0].is_number())
                    m.markers.push_back({e[0].get<double>(), e[1].get<uint32_t>(), e[2].get<float>()});
        auto mo = j.find("motors");
        if (mo != j.end() && mo->is_array() && mo->size() == 4)
            for (int i = 0; i < 4; i++) {
                const json &v = (*mo)[i];
                if (v.is_array() && v.size() == 3 && v[0].is_number())
                    m.motorPos[i] = {v[0].get<float>(), v[1].get<float>(), v[2].get<float>()};
            }
    } catch (const std::exception &) {
        return false;
    }
    return true;
}

static const char kKeptSuffix[] = "-kept";

bool keptFileName(const std::string &path) {
    std::string stem = pathToUtf8(pathFromUtf8(path).stem());
    size_t n = sizeof(kKeptSuffix) - 1;
    return stem.size() >= n && stem.compare(stem.size() - n, n, kKeptSuffix) == 0;
}

std::string blackboxPath(const std::string &path) {
    fs::path p = pathFromUtf8(path);
    return pathToUtf8(p.parent_path() / pathFromUtf8(pathToUtf8(p.stem()) + ".bbl"));
}

void moveBlackbox(const std::string &from, const std::string &to) {
    std::error_code ec;
    fs::path a = pathFromUtf8(blackboxPath(from)), b = pathFromUtf8(blackboxPath(to));
    if (a != b && fs::exists(a, ec)) fs::rename(a, b, ec);
}

void removeBlackbox(const std::string &path) {
    std::error_code ec;
    fs::remove(pathFromUtf8(blackboxPath(path)), ec);
}

std::string keptPath(const std::string &path) {
    if (keptFileName(path)) return path;
    fs::path p = pathFromUtf8(path);
    return pathToUtf8(p.parent_path() / pathFromUtf8(pathToUtf8(p.stem()) + kKeptSuffix + rec::kExtension));
}

// --- loading ---------------------------------------------------------------------

bool Recording::load(const std::string &path, std::string &error) {
    std::string header;
    std::vector<rec::ChunkPtr> chunks;
    if (!rec::readRecording(path, header, chunks, error)) return false;
    if (!metaFromJson(header, m_meta)) {
        error = "damaged header";
        return false;
    }
    m_meta.path = path;
    std::error_code ec;
    m_meta.fileSize = fs::file_size(pathFromUtf8(path), ec);
    m_meta.kept = keptFileName(path);
    std::string raw;
    for (const rec::ChunkPtr &c : chunks) {
        if (c->kind == rec::ChunkKind::Video) {
            m_videoChunks.push_back(c);
            continue;
        }
        if (!rec::unpackChunk(*c, raw)) continue;  // a damaged chunk: the rest still plays
        rec::forEachRecord(raw, [&](rec::Type t, rec::In &in) {
            switch (t) {
            case rec::Type::Sample: m_samples.emplace_back(); rec::get(in, m_samples.back()); break;
            case rec::Type::Frame: m_frames.emplace_back(); rec::get(in, m_frames.back()); break;
            case rec::Type::Osd: m_osd.emplace_back(); rec::get(in, m_osd.back()); break;
            case rec::Type::Impact: {
                m_impacts.emplace_back();
                rec::get(in, m_impacts.back().first, m_impacts.back().second);
                break;
            }
            case rec::Type::Audio: m_audio.emplace_back(); rec::get(in, m_audio.back()); break;
            case rec::Type::Host: m_host.emplace_back(); rec::get(in, m_host.back()); break;
            default: break;  // markers are in the header; newer records are skipped
            }
        });
    }
    // Chunks overlap the flight's ends and come in order; keep each stream
    // sorted, once (a chunk's keyframe repeats the OSD at its start).
    auto byTime = [](const auto &a, const auto &b) { return a.simTime < b.simTime; };
    std::stable_sort(m_samples.begin(), m_samples.end(), byTime);
    std::stable_sort(m_frames.begin(), m_frames.end(), byTime);
    std::stable_sort(m_osd.begin(), m_osd.end(), byTime);
    std::stable_sort(m_audio.begin(), m_audio.end(), byTime);
    std::stable_sort(m_host.begin(), m_host.end(), byTime);
    std::stable_sort(m_impacts.begin(), m_impacts.end(),
                     [](const auto &a, const auto &b) { return a.first < b.first; });
    std::stable_sort(m_videoChunks.begin(), m_videoChunks.end(),
                     [](const rec::ChunkPtr &a, const rec::ChunkPtr &b) { return a->t0 < b->t0; });
    if (m_samples.empty() && m_frames.empty()) {
        error = "no flight in it";
        return false;
    }
    return true;
}

// --- sampling ----------------------------------------------------------------------

template <typename V>
static size_t lastAtOrBefore(const V &v, double simTime) {
    // index of the last element with simTime <= t, or 0
    size_t lo = 0, hi = v.size();
    while (lo < hi) {
        size_t mid = (lo + hi) / 2;
        if (v[mid].simTime <= simTime) lo = mid + 1;
        else hi = mid;
    }
    return lo ? lo - 1 : 0;
}

size_t Recording::sampleIndex(double simTime) const { return lastAtOrBefore(m_samples, simTime); }

ReplayPose Recording::poseAt(double simTime) const {
    ReplayPose p;
    if (m_samples.empty()) return p;
    size_t i = sampleIndex(simTime);
    const PoseSample &a = m_samples[i];
    p.valid = true;
    p.teleports = a.teleports;
    if (i + 1 >= m_samples.size() || simTime <= a.simTime) {
        p.pos = a.pos, p.vel = a.vel, p.angVel = a.angVel, p.rot = a.rot;
        for (int m = 0; m < 4; m++) p.rpm[m] = a.rpm[m], p.propDamage[m] = a.propDamage[m];
        return p;
    }
    const PoseSample &b = m_samples[i + 1];
    double span = b.simTime - a.simTime;
    float s = span > 0 ? (float)std::clamp((simTime - a.simTime) / span, 0.0, 1.0) : 0.0f;
    if (b.teleports != a.teleports) {
        // a jump between them: either side, never in between
        const PoseSample &n = s < 0.5f ? a : b;
        p.pos = n.pos, p.vel = n.vel, p.angVel = n.angVel, p.rot = n.rot, p.teleports = n.teleports;
        for (int m = 0; m < 4; m++) p.rpm[m] = n.rpm[m], p.propDamage[m] = n.propDamage[m];
        return p;
    }
    // Hermite with the velocities: smooth at any frame rate or slow motion
    float h = (float)span;
    float s2 = s * s, s3 = s2 * s;
    float h00 = 2 * s3 - 3 * s2 + 1, h10 = s3 - 2 * s2 + s, h01 = -2 * s3 + 3 * s2, h11 = s3 - s2;
    p.pos = a.pos * h00 + a.vel * (h10 * h) + b.pos * h01 + b.vel * (h11 * h);
    p.vel = lerp(a.vel, b.vel, s);
    p.angVel = lerp(a.angVel, b.angVel, s);
    p.rot = slerp(a.rot, b.rot, s);
    for (int m = 0; m < 4; m++) {
        p.rpm[m] = a.rpm[m] + (b.rpm[m] - a.rpm[m]) * s;
        p.propDamage[m] = b.propDamage[m] > a.propDamage[m] && s < 1 ? a.propDamage[m] : b.propDamage[m];
    }
    return p;
}

const rec::FrameRec *Recording::frameAt(double simTime) const {
    return m_frames.empty() ? nullptr : &m_frames[lastAtOrBefore(m_frames, simTime)];
}
const rec::OsdRec *Recording::osdAt(double simTime) const {
    return m_osd.empty() ? nullptr : &m_osd[lastAtOrBefore(m_osd, simTime)];
}
const rec::AudioRec *Recording::audioAt(double simTime) const {
    return m_audio.empty() ? nullptr : &m_audio[lastAtOrBefore(m_audio, simTime)];
}
const rec::HostRec *Recording::hostAt(double simTime, uint32_t tag) const {
    if (m_host.empty()) return nullptr;
    for (size_t i = lastAtOrBefore(m_host, simTime) + 1; i-- > 0;)
        if (m_host[i].tag == tag && m_host[i].simTime <= simTime) return &m_host[i];
    return nullptr;
}

bool Recording::videoAt(double simTime, rec::VideoRec &out) {
    if (m_videoChunks.empty()) return false;
    // the chunk holding simTime, or the last one before it
    int pick = 0;
    for (int i = 0; i < (int)m_videoChunks.size(); i++)
        if (m_videoChunks[i]->t0 <= simTime) pick = i;
    for (int tries = 0; tries < 2 && pick >= 0; tries++, pick--) {
        if (pick != m_videoChunk) {
            m_video.clear();
            m_videoChunk = pick;
            std::string raw;
            if (rec::unpackChunk(*m_videoChunks[pick], raw))
                rec::forEachRecord(raw, [&](rec::Type t, rec::In &in) {
                    if (t != rec::Type::Video) return;
                    m_video.emplace_back();
                    rec::get(in, m_video.back());
                });
        }
        if (!m_video.empty() && m_video.front().simTime <= simTime) {
            out = m_video[lastAtOrBefore(m_video, simTime)];
            return true;
        }
    }
    return false;
}

// --- the action camera -------------------------------------------------------------

const Recording::Stabilized &Recording::stabilized(const std::string &key, Quat mount, StabMode mode,
                                                   const StabLens &lens) {
    if (m_stab.key == key && m_stab.q.size() == m_samples.size()) return m_stab;
    std::vector<double> t(m_samples.size());
    std::vector<Quat> q(m_samples.size());
    std::vector<uint32_t> seg(m_samples.size());
    for (size_t i = 0; i < m_samples.size(); i++) {
        t[i] = m_samples[i].simTime;
        q[i] = normalize(m_samples[i].rot * mount);
        seg[i] = m_samples[i].teleports;
    }
    Vec3 up = m_frames.empty() ? Vec3{0, 1, 0} : m_frames.front().gravityUp;
    stabilizeTrack(t, q, seg, up, mode, lens, m_stab.q);
    m_stab.key = key;
    return m_stab;
}

Quat Recording::stabilizedAt(const Stabilized &s, double simTime) const {
    if (s.q.empty()) return Quat{};
    size_t i = sampleIndex(simTime);
    if (i + 1 >= s.q.size() || simTime <= m_samples[i].simTime) return s.q[i];
    const PoseSample &a = m_samples[i], &b = m_samples[i + 1];
    double span = b.simTime - a.simTime;
    float f = span > 0 ? (float)std::clamp((simTime - a.simTime) / span, 0.0, 1.0) : 0.0f;
    if (a.teleports != b.teleports) return f < 0.5f ? s.q[i] : s.q[i + 1];
    return slerp(s.q[i], s.q[i + 1], f);
}

}  // namespace fpv
