// libfpv - a flight recording opened for replay (docs/DECISIONS.md, D52):
// its header, its streams decoded (the video feed unpacked a chunk at a
// time) and the drone's state at any time.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <algorithm>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "replay/format.h"
#include "replay/stabilizer.h"

namespace fpv {

// The header (JSON in the file): what the list shows and what the replay
// needs besides the streams.
struct RecordingMeta {
    uint32_t format = rec::kFormatVersion;
    std::string libfpvVersion;
    std::string title;  // the player's name for it ("" = none)
    std::string hostName, hostBuild, level;
    std::string quad, quadFile;  // the preset flown
    std::string presetJson;      // presetSourceJson: the whole quad, as it was
    int64_t recordedAt = 0;      // Unix seconds at `start`
    double start = 0, end = 0;   // simulated time
    bool videoFeed = false;      // holds the goggles' feed
    bool cheats = false;         // cheats were on during it, in a game that has them
    // the OSD as the quad's video showed it (osdVisibleRows, osdNtscLines, osdAspect)
    int osdRows = 16;
    bool osdNtsc = false;
    float osdAspect = 4.0f / 3.0f;
    std::vector<rec::MarkerRec> markers;  // simulated time
    Vec3 motorPos[4];  // the motor hubs, drone-local, internal axes (m)
    // not in the header: from the file
    std::string path;
    uint64_t fileSize = 0;
    bool kept = false;  // the player saved it (its file name)
};

std::string metaToJson(const RecordingMeta &m);
bool metaFromJson(const std::string &json, RecordingMeta &m);

// A recording's file name says whether the player kept it.
bool keptFileName(const std::string &path);
std::string keptPath(const std::string &path);  // its name once kept
// Betaflight's blackbox log of the flight, next to it: the same name, .bbl
// (Blackbox Explorer opens it). Renamed, kept and deleted with it.
std::string blackboxPath(const std::string &path);
// Renames or deletes the recording's .bbl along with it (none: nothing).
void moveBlackbox(const std::string &from, const std::string &to);
void removeBlackbox(const std::string &path);

// The drone at a moment, interpolated.
struct ReplayPose {
    Vec3 pos, vel, angVel;
    Quat rot;
    float rpm[4] = {0, 0, 0, 0};
    float propDamage[4] = {0, 0, 0, 0};
    uint32_t teleports = 0;
    bool valid = false;
};

class Recording {
public:
    // Reads a file: everything but the video feed decoded now.
    bool load(const std::string &path, std::string &error);

    const RecordingMeta &meta() const { return m_meta; }
    // the file renamed (kept): the same flight
    void setTitle(const std::string &title) { m_meta.title = title; }
    void setPath(const std::string &path) {
        m_meta.path = path;
        m_meta.kept = keptFileName(path);
    }
    double duration() const { return std::max(0.0, m_meta.end - m_meta.start); }
    double simTime(double t) const { return m_meta.start + std::clamp(t, 0.0, duration()); }

    ReplayPose poseAt(double simTime) const;
    // The last of each at or before simTime (the first one before the start).
    const rec::FrameRec *frameAt(double simTime) const;
    const rec::OsdRec *osdAt(double simTime) const;
    const rec::AudioRec *audioAt(double simTime) const;
    const rec::HostRec *hostAt(double simTime, uint32_t tag) const;
    // The video feed's field at or before simTime; false when there is none.
    bool videoAt(double simTime, rec::VideoRec &out);
    // Impacts in (from, to], simulated time.
    template <typename F>
    void impactsIn(double from, double to, F &&fn) const {
        for (const auto &e : m_impacts)
            if (e.first > from && e.first <= to) fn(e.second);
    }

    // The action camera's stabilized orientations for a mount and mode,
    // over every pose sample (computed once per setting).
    struct Stabilized {
        std::string key;
        std::vector<Quat> q;
    };
    const Stabilized &stabilized(const std::string &key, Quat mount, StabMode mode, const StabLens &lens);
    Quat stabilizedAt(const Stabilized &s, double simTime) const;

    // the decoded streams, by time
    const std::vector<PoseSample> &samples() const { return m_samples; }
    const std::vector<rec::FrameRec> &frames() const { return m_frames; }

private:
    size_t sampleIndex(double simTime) const;  // the last at or before it

    RecordingMeta m_meta;
    std::vector<PoseSample> m_samples;
    std::vector<rec::FrameRec> m_frames;
    std::vector<rec::OsdRec> m_osd;
    std::vector<std::pair<double, ImpactEvent>> m_impacts;
    std::vector<rec::AudioRec> m_audio;
    std::vector<rec::HostRec> m_host;
    std::vector<rec::ChunkPtr> m_videoChunks;
    int m_videoChunk = -1;  // the one decoded into m_video
    std::vector<rec::VideoRec> m_video;
    Stabilized m_stab;
};

}  // namespace fpv
