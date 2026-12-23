// libfpv - the flight recorder (docs/DECISIONS.md, D52): always on, like
// goggles' DVR. The live frames' data goes into chunks of about a second,
// packed with zstd, kept in a ring buffer of the last minutes; each flight
// (arm to disarm, with a little before and after) is saved to a file when
// it ends, whatever its length (what of it leaves the ring waits on disk),
// and the oldest files go once the folder passes its size limit.
// Host thread only (the API mutex), except the file writer.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "replay/format.h"
#include "replay/recording.h"

namespace fpv {

struct RecorderConfig {
    bool enabled = true;
    double memorySeconds = 600;      // the ring buffer (a longer flight goes on to disk)
    uint64_t diskLimitBytes = 200ull << 20;
    std::string dir;                 // <data_dir>/recordings/<game>
};

// One live frame, as frame.cpp hands it over.
struct RecorderFrame {
    double simTime = 0;
    bool active = false, armed = false, crashed = false;
    const std::vector<PoseSample> *samples = nullptr;
    const rec::FrameRec *frame = nullptr;
    const uint8_t *osd = nullptr;  // the canvas, osdCols x osdRows in rows of FPV_OSD_MAX_COLS
    uint32_t osdCols = FPV_OSD_COLS, osdRows = FPV_OSD_ROWS;
    uint32_t osdRevision = 0;
    const fpv_video_feed *video = nullptr;  // nullptr: the game does not draw the feed
    uint32_t videoLinkWarning = 0;          // fpv_frame.video_link_warning
    const std::vector<ImpactEvent> *impacts = nullptr;
    const AudioParams *audio = nullptr;
    uint32_t portalPasses = 0;
    const std::string *blackbox = nullptr;  // Betaflight's log since the last frame
    bool cheats = false;  // cheats are on, in a game that has them (the flight is marked)
    // the header's context, copied when a flight starts
    const RecordingMeta *context = nullptr;
};

class Recorder {
public:
    ~Recorder();
    void configure(const RecorderConfig &c);
    const RecorderConfig &config() const { return m_cfg; }

    void frame(const RecorderFrame &f);
    // Between frames: a marker at the last frame's time; the game's data
    // for the next frame (stamped with its time).
    void marker(uint32_t kind, float value);
    void hostData(uint32_t tag, const void *data, uint32_t size);
    // The drone is gone (deleted, libfpv terminating): its flight is saved now.
    void endFlight();
    // A flight that ended (disarmed) and waits out the re-arm window is
    // saved now: the player looks at the flights (the list, a replay).
    // Arming again then starts a new flight.
    // True if it saved one (queued: flush() to wait for the file).
    bool settle();
    // The player's "Save flight": the flight so far while it goes on, else
    // the last one saved, kept from the cleanup. The path, "" if none.
    std::string save();
    // Waits for the files being written.
    void flush();

    bool flying() const { return m_flightStart >= 0; }
    double flightSeconds() const { return m_flightStart >= 0 ? m_last - m_flightStart : 0; }
    double bufferedSeconds() const;
    uint64_t bufferedBytes() const;
    std::string lastSaved();
    // A saved file was renamed (to `to`, kept) with the player's title: the
    // flight still going on into it keeps both when it is saved again.
    void retitled(const std::string &from, const std::string &to, const std::string &title);
    // Bumped whenever a file is written or deleted (the overlay's list).
    uint32_t changes();

    // Deletes the oldest files the player did not keep, past the limit.
    // Deletes the oldest flights until the others fit `limitBytes`. Kept
    // flights ("-kept") are neither counted nor deleted; `spare` counts
    // but stays.
    static void cleanup(const std::string &dir, uint64_t limitBytes, const std::string &spare);

private:
    void sealChunks(bool force);
    void trim();
    // A flight longer than the ring: its chunks leaving the ring, and its
    // blackbox log past kBlackboxSpill, wait in files of their own in the
    // folder until it is saved; dropSpill deletes them once it is.
    void spill(const rec::ChunkPtr &c);
    void spillBlackbox();
    void dropSpill();
    // Writes [start, end] to `path` (a new name when empty). Returns the path.
    std::string saveRange(double start, double end, bool kept, std::string path);
    void queueWrite(std::function<void()> job);
    void reset();

    RecorderConfig m_cfg;
    double m_last = -1;  // the last frame's simulated time
    // the open chunks' raw records and their start
    std::string m_main, m_video;
    double m_mainT0 = -1, m_videoT0 = -1;
    std::deque<rec::ChunkPtr> m_chunks;  // sealed, by time (main and video interleaved)
    std::deque<rec::MarkerRec> m_markers;
    static constexpr uint32_t kNoVideoField = 0xffffffffu;  // no feed recorded, or it went off
    uint32_t m_lastVideoField = kNoVideoField;
    uint32_t m_lastOsdRevision = 0;
    rec::OsdRec m_osd;  // the grid now, repeated at each chunk's start
    bool m_haveOsd = false;
    double m_lastAudio = -1;
    std::vector<rec::HostRec> m_pendingHost;  // fpv_record_host_data before this frame
    bool m_wasArmed = false, m_wasCrashed = false;
    uint32_t m_lastPortal = 0;
    // the flight going on (or ending): its start, when it armed, when it is
    // saved, whether the player kept it and under which name
    double m_flightStart = -1, m_armedAt = -1, m_armedFor = 0, m_saveAt = -1, m_disarmedAt = -1;
    bool m_flightCheats = false;
    // the end of the flight's file: the disarm's post-roll (or now, if sooner)
    double flightEnd() const;
    bool m_flightKept = false;
    std::string m_flightPath;
    RecordingMeta m_flightMeta;
    bool m_flightVideo = false;
    std::string m_blackbox;  // the flight's blackbox log (since the last spill), saved as its .bbl
    std::string m_spillPath, m_bblSpillPath;  // the flight's parts on disk ("" = none yet)
    double m_spillT0 = -1;                    // the first spilled chunk's start

    // the file writer
    std::mutex m_writeMutex;
    std::condition_variable m_writeCv;
    std::deque<std::function<void()>> m_jobs;
    std::thread m_writer;
    bool m_stop = false;
    int m_busy = 0;
    std::string m_lastSaved;
    uint32_t m_changes = 0;
};

}  // namespace fpv
