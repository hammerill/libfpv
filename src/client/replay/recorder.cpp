// libfpv - the flight recorder (recorder.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "replay/recorder.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>

#include "util/fs.h"
#include "util/log.h"

namespace fpv {

namespace fs = std::filesystem;

// Before the arm and after the disarm, s: the take-off and the landing.
constexpr double kPreRoll = 2.0, kPostRoll = 1.5;
// A disarm ends the flight unless the drone arms again within this (a crash,
// then re-arming to flip it over, is one flight). The file still ends
// kPostRoll after the disarm.
constexpr double kRearmWindow = 15.0;
// Shorter flights (armed this long in all) are not saved: an arm switch
// flicked on and off, a quad that would not take off.
constexpr double kMinArmed = 2.0;
// The flight's blackbox log goes on to disk (with its chunks that leave the
// ring) past this, so a flight of any length is saved whole in little memory.
constexpr size_t kBlackboxSpill = 1u << 20;
// A flight's parts waiting on disk until it is saved (not recordings: the
// list and the size limit ignore them; the next long flight overwrites a
// pair left by a crash).
constexpr const char *kSpillName = "flight-in-progress.fpvspill";
constexpr const char *kBlackboxSpillName = "flight-in-progress.bbl.fpvspill";

// Appends the file at `from` to `out`; false if it can't be read.
static bool appendFile(std::ofstream &out, const std::string &from) {
    std::ifstream in(pathFromUtf8(from), std::ios::binary);
    if (!in) return false;
    std::vector<char> buf(1u << 16);
    while (in) {
        in.read(buf.data(), (std::streamsize)buf.size());
        if (in.gcount() > 0) out.write(buf.data(), in.gcount());
    }
    return true;
}
// A chunk's length, s, and the sound's record rate, Hz.
constexpr double kChunkSeconds = 1.0, kAudioHz = 100.0;
// zstd's level: fast enough for the host thread, a frame's time a second.
constexpr int kZstdLevel = 3;
// Hits this hard (m/s into the surface) are marked on the timeline.
constexpr float kImpactMarkerSpeed = 4.0f;

Recorder::~Recorder() {
    {
        std::lock_guard<std::mutex> lock(m_writeMutex);
        m_stop = true;
    }
    m_writeCv.notify_all();
    if (m_writer.joinable()) m_writer.join();
}

void Recorder::configure(const RecorderConfig &c) {
    bool dirChanged = c.dir != m_cfg.dir;
    m_cfg = c;
    if (!m_cfg.enabled || dirChanged) reset();
    trim();
}

void Recorder::reset() {
    dropSpill();
    m_main.clear();
    m_video.clear();
    m_mainT0 = m_videoT0 = -1;
    m_chunks.clear();
    m_markers.clear();
    m_lastVideoField = kNoVideoField;
    m_haveOsd = false;
    m_lastAudio = -1;
    m_pendingHost.clear();
    m_wasArmed = m_wasCrashed = false;
    m_flightStart = m_armedAt = m_saveAt = m_disarmedAt = -1;
    m_armedFor = 0;
    m_blackbox.clear();
    m_flightKept = false;
    m_flightPath.clear();
    m_flightVideo = false;
    m_last = -1;
}

double Recorder::bufferedSeconds() const {
    if (m_chunks.empty()) return 0;
    return std::max(0.0, m_last - m_chunks.front()->t0);
}

uint64_t Recorder::bufferedBytes() const {
    uint64_t n = m_main.size() + m_video.size();
    for (const rec::ChunkPtr &c : m_chunks) n += c->packed.size();
    return n;
}

void Recorder::frame(const RecorderFrame &f) {
    if (!m_cfg.enabled || m_cfg.dir.empty()) return;
    const double t = f.simTime;
    if (m_last >= 0 && t < m_last - 1e-6) {
        // the simulation's clock started again (a new libfpv session): a new tape
        if (m_flightStart >= 0) endFlight();
        reset();
    }
    if (m_last >= 0 && t <= m_last) return;  // paused: nothing new
    if (!f.active) {
        if (m_flightStart >= 0) endFlight();
        m_last = t;
        m_wasArmed = false;
        return;
    }

    // --- the records ---
    if (m_mainT0 < 0) {
        m_mainT0 = m_last >= 0 ? m_last : t;
        if (m_haveOsd) rec::record(m_main, rec::Type::Osd, m_osd);  // the chunk's keyframe
    }
    if (f.samples)
        for (const PoseSample &s : *f.samples) rec::record(m_main, rec::Type::Sample, s);
    if (f.frame) rec::record(m_main, rec::Type::Frame, *f.frame);
    for (rec::HostRec &h : m_pendingHost) {
        h.simTime = t;
        rec::record(m_main, rec::Type::Host, h);
    }
    m_pendingHost.clear();
    if (f.osd && (!m_haveOsd || f.osdRevision != m_lastOsdRevision || f.osdCols != m_osd.cols ||
                  f.osdRows != m_osd.rows || std::memcmp(f.osd, m_osd.canvas, sizeof(m_osd.canvas)) != 0)) {
        m_osd.simTime = t;
        m_osd.revision = f.osdRevision;
        m_osd.cols = f.osdCols;
        m_osd.rows = f.osdRows;
        std::memcpy(m_osd.canvas, f.osd, sizeof(m_osd.canvas));
        m_osd.cropGrid();
        m_haveOsd = true;
        m_lastOsdRevision = f.osdRevision;
        rec::record(m_main, rec::Type::Osd, m_osd);
    }
    const bool videoOn = f.video && f.video->flags;
    if (videoOn && f.video->field != m_lastVideoField) {
        m_lastVideoField = f.video->field;
        if (m_videoT0 < 0) m_videoT0 = t;
        rec::VideoRec v;
        v.simTime = t;
        v.feed = *f.video;
        v.linkWarning = f.videoLinkWarning;
        rec::record(m_video, rec::Type::Video, v);
        if (m_flightStart >= 0) m_flightVideo = true;
    } else if (!videoOn && m_lastVideoField != kNoVideoField) {
        // the feed turned off (F8 > Camera): a record that says so (flags
        // 0), or the replay would go on with its last field, held
        m_lastVideoField = kNoVideoField;
        if (m_videoT0 < 0) m_videoT0 = t;
        rec::VideoRec v;
        v.simTime = t;
        rec::record(m_video, rec::Type::Video, v);
    }
    if (f.impacts)
        for (const ImpactEvent &e : *f.impacts) {
            rec::recordImpact(m_main, t, e);
            if (e.speed >= kImpactMarkerSpeed) m_markers.push_back({t, FPV_MARKER_IMPACT, e.speed});
        }
    if (f.audio && (m_lastAudio < 0 || t - m_lastAudio >= 1.0 / kAudioHz - 1e-6)) {
        rec::AudioRec a;
        a.simTime = t;
        a.p = *f.audio;
        rec::record(m_main, rec::Type::Audio, a);
        m_lastAudio = t;
    }

    // --- markers and the flight ---
    if (f.armed && !m_wasArmed) m_markers.push_back({t, FPV_MARKER_ARM, 0});
    if (!f.armed && m_wasArmed) m_markers.push_back({t, FPV_MARKER_DISARM, 0});
    if (f.crashed && !m_wasCrashed) m_markers.push_back({t, FPV_MARKER_CRASH, 0});
    if (f.portalPasses != m_lastPortal && m_last >= 0) m_markers.push_back({t, FPV_MARKER_PORTAL, 0});
    m_lastPortal = f.portalPasses;
    m_wasCrashed = f.crashed;

    if (f.armed && !m_wasArmed) {
        if (m_saveAt >= 0) {
            m_saveAt = -1;  // armed again before the save: one flight
        } else {
            dropSpill();  // nothing of an earlier flight
            double oldest = m_chunks.empty() ? m_mainT0 : std::min(m_chunks.front()->t0, m_mainT0);
            m_flightStart = std::max(oldest, t - kPreRoll);
            m_flightMeta = f.context ? *f.context : RecordingMeta{};
            m_flightMeta.recordedAt = (int64_t)std::time(nullptr) - (int64_t)std::llround(t - m_flightStart);
            m_flightKept = false;
            m_flightPath.clear();
            m_flightVideo = f.video && f.video->flags;
            m_armedFor = 0;
            m_blackbox.clear();
            m_flightCheats = false;
        }
        m_armedAt = t;
    }
    if (!f.armed && m_wasArmed && m_flightStart >= 0) {
        m_armedFor += t - m_armedAt;
        m_disarmedAt = t;
        m_saveAt = t + kRearmWindow;
    }
    if (m_flightStart >= 0 && f.cheats && (f.armed || m_saveAt < 0)) m_flightCheats = true;
    m_wasArmed = f.armed;
    m_last = t;
    // Betaflight logs from the arm to just after the disarm: all inside the
    // flight, however long (on to disk past kBlackboxSpill).
    if (f.blackbox && m_flightStart >= 0) {
        m_blackbox += *f.blackbox;
        if (m_blackbox.size() >= kBlackboxSpill) spillBlackbox();
    }

    if (m_saveAt >= 0 && t >= m_saveAt) {
        if (m_armedFor >= kMinArmed || m_flightKept)
            saveRange(m_flightStart, flightEnd(), m_flightKept, m_flightPath);
        m_flightStart = m_saveAt = -1;
        m_blackbox.clear();
        dropSpill();
    }
    sealChunks(false);
    trim();
}

void Recorder::sealChunks(bool force) {
    if (m_mainT0 >= 0 && !m_main.empty() && (force || m_last - m_mainT0 >= kChunkSeconds)) {
        if (rec::ChunkPtr c = rec::packChunk(rec::ChunkKind::Main, m_mainT0, m_last, m_main, kZstdLevel))
            m_chunks.push_back(c);
        m_main.clear();
        m_mainT0 = -1;
    }
    if (m_videoT0 >= 0 && !m_video.empty() && (force || m_last - m_videoT0 >= kChunkSeconds)) {
        if (rec::ChunkPtr c = rec::packChunk(rec::ChunkKind::Video, m_videoT0, m_last, m_video, kZstdLevel))
            m_chunks.push_back(c);
        m_video.clear();
        m_videoT0 = -1;
    }
}

void Recorder::trim() {
    double keepFrom = m_last - std::max(30.0, m_cfg.memorySeconds);
    while (!m_chunks.empty() && m_chunks.front()->t1 < keepFrom) {
        // a flight going on keeps all of itself: what leaves the ring waits
        // on disk until the flight is saved
        if (m_flightStart >= 0 && m_chunks.front()->t1 >= m_flightStart) spill(m_chunks.front());
        m_chunks.pop_front();
    }
    double oldest = m_chunks.empty() ? m_last : m_chunks.front()->t0;
    if (m_flightStart >= 0) oldest = std::min(oldest, m_flightStart);  // the flight's markers, all of them
    while (!m_markers.empty() && m_markers.front().simTime < oldest - 1) m_markers.pop_front();
}

void Recorder::spill(const rec::ChunkPtr &c) {
    if (m_cfg.dir.empty()) return;
    const bool first = m_spillPath.empty();
    if (first) m_spillPath = pathToUtf8(pathFromUtf8(m_cfg.dir) / kSpillName);
    m_spillT0 = m_spillT0 < 0 ? c->t0 : std::min(m_spillT0, c->t0);
    std::string path = m_spillPath, dir = m_cfg.dir;
    queueWrite([path, dir, c, first]() {
        std::error_code ec;
        fs::create_directories(pathFromUtf8(dir), ec);
        std::ofstream out(pathFromUtf8(path), std::ios::binary | (first ? std::ios::trunc : std::ios::app));
        std::string b;
        rec::putChunk(b, *c);
        out.write(b.data(), (std::streamsize)b.size());
        if (!out) FPV_LOGW("recording: cannot write %s", path.c_str());
    });
}

void Recorder::spillBlackbox() {
    if (m_blackbox.empty() || m_cfg.dir.empty()) return;
    const bool first = m_bblSpillPath.empty();
    if (first) m_bblSpillPath = pathToUtf8(pathFromUtf8(m_cfg.dir) / kBlackboxSpillName);
    std::string path = m_bblSpillPath, dir = m_cfg.dir, data;
    data.swap(m_blackbox);
    queueWrite([path, dir, data = std::move(data), first]() {
        std::error_code ec;
        fs::create_directories(pathFromUtf8(dir), ec);
        std::ofstream out(pathFromUtf8(path), std::ios::binary | (first ? std::ios::trunc : std::ios::app));
        out.write(data.data(), (std::streamsize)data.size());
        if (!out) FPV_LOGW("recording: cannot write %s", path.c_str());
    });
}

void Recorder::dropSpill() {
    if (m_spillPath.empty() && m_bblSpillPath.empty()) return;
    std::string a = m_spillPath, b = m_bblSpillPath;
    m_spillPath.clear();
    m_bblSpillPath.clear();
    m_spillT0 = -1;
    // after the saves queued before it, which read them
    queueWrite([a, b]() {
        std::error_code ec;
        if (!a.empty()) fs::remove(pathFromUtf8(a), ec);
        if (!b.empty()) fs::remove(pathFromUtf8(b), ec);
    });
}

void Recorder::marker(uint32_t kind, float value) {
    if (!m_cfg.enabled || m_last < 0) return;
    m_markers.push_back({m_last, kind, value});
}

void Recorder::hostData(uint32_t tag, const void *data, uint32_t size) {
    if (!m_cfg.enabled) return;
    // stamped with the frame it comes before (frame())
    rec::HostRec h;
    h.tag = tag;
    h.data.assign((const char *)data, size);
    m_pendingHost.push_back(std::move(h));
    if (m_pendingHost.size() > 256) m_pendingHost.erase(m_pendingHost.begin());
}

void Recorder::endFlight() {
    if (m_flightStart < 0) return;
    if (m_wasArmed) m_armedFor += m_last - m_armedAt;
    if (m_armedFor >= kMinArmed || m_flightKept) saveRange(m_flightStart, flightEnd(), m_flightKept, m_flightPath);
    m_flightStart = m_saveAt = -1;
    m_wasArmed = false;
    m_blackbox.clear();
    dropSpill();
}

double Recorder::flightEnd() const {
    return m_saveAt >= 0 ? std::min(m_last, m_disarmedAt + kPostRoll) : m_last;
}

bool Recorder::settle() {
    if (m_flightStart < 0 || m_saveAt < 0) return false;
    if (m_armedFor >= kMinArmed || m_flightKept) saveRange(m_flightStart, flightEnd(), m_flightKept, m_flightPath);
    m_flightStart = m_saveAt = -1;
    m_blackbox.clear();
    dropSpill();
    return true;
}

std::string Recorder::save() {
    if (!m_cfg.enabled) return "";
    if (m_flightStart >= 0) {
        m_flightKept = true;
        if (m_saveAt >= 0) {  // it ended: saved now, whatever its length
            std::string p = saveRange(m_flightStart, flightEnd(), true, m_flightPath);
            m_flightStart = m_saveAt = -1;
            m_blackbox.clear();
            dropSpill();
            return p;
        }
        // going on: saved so far, and again (the same file) when it ends
        m_flightPath = saveRange(m_flightStart, m_last, true, m_flightPath);
        return m_flightPath;
    }
    flush();
    std::lock_guard<std::mutex> lock(m_writeMutex);
    if (m_lastSaved.empty()) return "";
    std::error_code ec;
    if (!fs::exists(pathFromUtf8(m_lastSaved), ec)) return "";
    std::string kept = keptPath(m_lastSaved);
    if (kept != m_lastSaved) {
        fs::rename(pathFromUtf8(m_lastSaved), pathFromUtf8(kept), ec);
        if (ec) return "";
        moveBlackbox(m_lastSaved, kept);
        m_lastSaved = kept;
        m_changes++;
    }
    return kept;
}

std::string Recorder::saveRange(double start, double end, bool kept, std::string path) {
    sealChunks(true);
    std::vector<rec::ChunkPtr> chunks;
    double first = end;
    for (const rec::ChunkPtr &c : m_chunks)
        if (c->t1 >= start && c->t0 <= end) {
            chunks.push_back(c);
            first = std::min(first, c->t0);
        }
    // a long flight's start, waiting on disk (spill)
    const std::string before = m_spillPath, bblBefore = m_bblSpillPath;
    if (!before.empty()) first = std::min(first, m_spillT0);
    if (chunks.empty() && before.empty()) return "";
    RecordingMeta meta = m_flightMeta;
    meta.start = std::max(start, first);
    meta.end = end;
    meta.recordedAt += (int64_t)std::llround(meta.start - start);
    meta.videoFeed = m_flightVideo;
    meta.cheats = m_flightCheats;
    meta.markers.clear();
    for (const rec::MarkerRec &m : m_markers)
        if (m.simTime >= meta.start && m.simTime <= end) meta.markers.push_back(m);

    if (path.empty()) {
        // named by the start's local time; kept ones end in "-kept"
        std::time_t at = (std::time_t)meta.recordedAt;
        std::tm tm{};
#if defined(_WIN32)
        localtime_s(&tm, &at);
#else
        localtime_r(&at, &tm);
#endif
        char stamp[32];
        std::strftime(stamp, sizeof stamp, "%Y-%m-%d_%H-%M-%S", &tm);
        fs::path dir = pathFromUtf8(m_cfg.dir);
        std::string base = stamp;
        for (int n = 1;; n++) {
            std::string name = base + (n > 1 ? "-" + std::to_string(n) : "") + (kept ? "-kept" : "") + rec::kExtension;
            std::error_code ec;
            path = pathToUtf8(dir / pathFromUtf8(name));
            if (!fs::exists(pathFromUtf8(path), ec) && path != m_lastSaved) break;
        }
    }
    std::string header = metaToJson(meta), dir = m_cfg.dir, blackbox = m_blackbox;
    uint64_t limit = m_cfg.diskLimitBytes;
    queueWrite([this, path, header, chunks, dir, limit, blackbox, end, before, bblBefore]() mutable {
        // the last chunks hold what came after the end (the re-arm window):
        // cut at it, so the file ends where its header says
        std::vector<rec::ChunkPtr> cut;
        for (const rec::ChunkPtr &c : chunks)
            if (rec::ChunkPtr t = rec::trimChunk(c, end, kZstdLevel)) cut.push_back(t);
        chunks.swap(cut);
        std::error_code ec;
        fs::create_directories(pathFromUtf8(dir), ec);
        if (!rec::writeRecording(path, header, chunks, before)) {
            FPV_LOGW("recording: cannot write %s", path.c_str());
            return;
        }
        if (!blackbox.empty() || !bblBefore.empty()) {
            std::string bbl = blackboxPath(path);
            std::ofstream out(pathFromUtf8(bbl), std::ios::binary | std::ios::trunc);
            if (!bblBefore.empty() && !appendFile(out, bblBefore)) FPV_LOGW("recording: cannot read %s", bblBefore.c_str());
            out.write(blackbox.data(), (std::streamsize)blackbox.size());
            if (!out) FPV_LOGW("recording: cannot write %s", bbl.c_str());
        }
        cleanup(dir, limit, path);
        std::lock_guard<std::mutex> lock(m_writeMutex);
        m_lastSaved = path;
        m_changes++;
    });
    return path;
}

void Recorder::queueWrite(std::function<void()> job) {
#if defined(__EMSCRIPTEN__)
    job();  // no threads in the browser: the browser's file system is memory anyway
#else
    std::lock_guard<std::mutex> lock(m_writeMutex);
    m_jobs.push_back(std::move(job));
    if (!m_writer.joinable()) {
        m_writer = std::thread([this] {
            std::unique_lock<std::mutex> lk(m_writeMutex);
            for (;;) {
                m_writeCv.wait(lk, [this] { return m_stop || !m_jobs.empty(); });
                if (m_jobs.empty()) return;  // stopping
                std::function<void()> j = std::move(m_jobs.front());
                m_jobs.pop_front();
                m_busy++;
                lk.unlock();
                j();
                lk.lock();
                m_busy--;
                m_writeCv.notify_all();
            }
        });
    }
    m_writeCv.notify_all();
#endif
}

void Recorder::flush() {
#if !defined(__EMSCRIPTEN__)
    std::unique_lock<std::mutex> lk(m_writeMutex);
    m_writeCv.wait(lk, [this] { return m_jobs.empty() && m_busy == 0; });
#endif
}

void Recorder::retitled(const std::string &from, const std::string &to, const std::string &title) {
    if (!m_flightPath.empty() && m_flightPath == from) {
        m_flightPath = to;
        m_flightKept = true;
        m_flightMeta.title = title;
    }
    std::lock_guard<std::mutex> lock(m_writeMutex);
    if (m_lastSaved == from) m_lastSaved = to;
}

std::string Recorder::lastSaved() {
    std::lock_guard<std::mutex> lock(m_writeMutex);
    return m_lastSaved;
}

uint32_t Recorder::changes() {
    std::lock_guard<std::mutex> lock(m_writeMutex);
    return m_changes;
}

void Recorder::cleanup(const std::string &dir, uint64_t limitBytes, const std::string &spare) {
    struct File {
        fs::path path;
        uint64_t size;
        bool kept;
    };
    std::vector<File> files;
    uint64_t total = 0;
    std::error_code ec;
    for (fs::directory_iterator it(pathFromUtf8(dir), ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || pathToUtf8(it->path().extension()) != rec::kExtension) continue;
        uint64_t size = it->file_size(ec);
        std::string p = pathToUtf8(it->path());
        std::error_code bec;
        uint64_t bbl = fs::file_size(pathFromUtf8(blackboxPath(p)), bec);
        if (!bec) size += bbl;  // its .bbl counts with it
        // kept flights are the player's: apart from the limit, never counted
        if (keptFileName(p)) continue;
        files.push_back({it->path(), size, p == spare});
        total += size;
    }
    // named by their start time: the oldest first
    std::sort(files.begin(), files.end(), [](const File &a, const File &b) { return a.path.filename() < b.path.filename(); });
    for (const File &f : files) {
        if (total <= limitBytes) break;
        if (f.kept) continue;
        if (fs::remove(f.path, ec)) {
            removeBlackbox(pathToUtf8(f.path));
            total -= f.size;
            FPV_LOGI("recording: %s deleted (the folder's size limit)", pathToUtf8(f.path.filename()).c_str());
        }
    }
}

}  // namespace fpv
