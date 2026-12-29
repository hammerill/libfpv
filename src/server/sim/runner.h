// libfpv - simulation scheduling: the real-time simulation thread (or manual
// stepping), the job queue that keeps all Betaflight access on that thread,
// pause/time scale/auto-pause and snapshots for render interpolation.
// Browser builds have no thread: the same real-time loop is pumped from the
// host's per-frame calls instead (cooperative timing).
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

#include "input/channels.h"
#include "sim/flight.h"
#include "sim/sim_thread.h"
#include "util/clock.h"

namespace fpv {

// Browser (Emscripten) builds step the simulation on the host's thread.
#if defined(__EMSCRIPTEN__)
constexpr bool kCooperativeTiming = true;
#else
constexpr bool kCooperativeTiming = false;
#endif

struct RunnerConfig {
    bool threaded = true;
    float simRateHz = 1000.0f;
    float autoPauseSeconds = 0.5f;  // <= 0 disables
};

class Runner {
public:
    Runner(Flight &flight, ChannelSource &input);
    ~Runner();

    void configure(const RunnerConfig &cfg);
    void start();  // starts the thread (or cooperative timing) in threaded mode
    void stop();   // joins the thread; jobs still queued run inline
    bool threaded() const { return m_cfg.threaded; }
    bool running() const { return m_thread.joinable() || m_cooperative; }
    // Cooperative timing: runs the simulation up to now, as the thread
    // would have. Called from the host's per-frame API calls; no-op otherwise.
    void pump();

    // Runs fn on the simulation thread and waits for it (inline when the
    // thread is not running or when called from the simulation thread).
    template <typename F>
    auto call(F &&fn) -> decltype(fn());
    // Like call() but gives up waiting after timeoutSec (the job still runs).
    bool callWithTimeout(std::function<void()> fn, double timeoutSec);
    // Runs fn on the simulation thread without waiting for it (inline when
    // the thread is not running or when called from the simulation thread).
    // For the host's per-frame commands (push, prop damage, the pilot's
    // position): jobs run in order, so a later call() finds it done, and the
    // host never waits for a step while the simulation catches up. fn must
    // own what it uses (capture by value).
    template <typename F>
    void post(F &&fn);

    // Manual mode: advances the simulation by `seconds` on the caller thread.
    void stepManual(float seconds);

    void setPaused(bool p) { m_paused = p; }
    bool paused() const { return m_paused; }
    bool autoPaused() const { return m_autoPaused; }
    void setTimeScale(float s) { m_timeScale = s; }
    void setInputWhilePaused(bool on) { m_inputWhilePaused = on; }
    // Host heartbeat, from fpv_drone_tick.
    void heartbeat() { m_lastHeartbeat = wallSeconds(); }

    // Latest two snapshots with the wall time they were produced.
    void snapshots(FlightSnapshot &prev, double &prevWall, FlightSnapshot &cur, double &curWall);
    // Betaflight's armed state changed outside a step (its warm-up after a
    // reboot): the latest snapshot follows now, not at the next step, which
    // with manual timing only comes when the host makes one.
    void setSnapshotArmed(bool armed);
    void takeImpacts(std::vector<ImpactEvent> &out);
    void takeSamples(std::vector<PoseSample> &out);
    void takeBlackbox(std::string &out);
    float stepSeconds() const { return 1.0f / m_cfg.simRateHz; }

    // Statistics for the latency benchmark and the overlay.
    double averageStepMicros() const { return m_avgStepUs; }

private:
    void threadMain();
    // One pass of the real-time loop: jobs, then the steps due by now.
    void advance();
    void runJobs();
    // `periods` whole periods of simulated time in one step (advance merges
    // them when single steps don't keep real time)
    void stepOnce(double wall, int periods);
    // a pause holds the drone: only the sticks (setInputWhilePaused)
    // dt: the host's step (manual timing), or 0 to time it by the wall clock
    void pollHeld(double wall, float dt);
    bool shouldSimulate();
    // Whether this step's sticks are not the drone's: a pause (a replay,
    // the game's pause menu) still steps Betaflight for the Configurator
    // with a disarmed drone on the ground, and with no drone at all. The
    // sticks then fly a free camera or a character, or walk a menu, and
    // the player sees no OSD: a stick command would open Betaflight's OSD
    // menu, switch a profile or calibrate unseen. Then `ch` becomes the
    // last flown throttle and switches, the sticks centred.
    bool heldChannels(float ch[kChannelCount]);

    Flight &m_flight;
    ChannelSource &m_input;
    RunnerConfig m_cfg;

    SimThread m_thread;
    std::thread::id m_simThreadId;
    std::atomic<bool> m_stop{false};
    bool m_cooperative = false;
    double m_last = 0, m_acc = 0;  // real-time loop: last pass, unspent time
    double m_manualCarry = 0;      // stepManual: time short of a whole step, for the next call
    // LIBFPV_PROFILE=1 in the environment: the real-time loop's timing,
    // logged every 5 s (late wake-ups, catch-up passes, step costs).
    struct LoopProfile {
        bool on = false;
        double since = 0;          // window start, wall seconds
        uint32_t passes = 0, steps = 0, burstPasses = 0, maxSteps = 0, capped = 0, merged = 0;
        double lateSum = 0, lateMax = 0, gapMax = 0, stepMaxUs = 0, droppedS = 0, simS = 0, stepSumUs = 0;
        uint32_t late1 = 0, late4 = 0;  // wake-ups more than 1 ms / 4 ms late
    } m_prof;
    void profileWake(double target, double now);
    void profileFlush(double now);
    std::mutex m_jobMutex;
    std::condition_variable m_jobCv;
    std::deque<std::function<void()>> m_jobs;
    std::atomic<bool> m_jobsPending{false};  // m_jobs is not empty: run them between steps

    std::atomic<bool> m_paused{false};
    std::atomic<bool> m_inputWhilePaused{false};
    double m_heldPollWall = -1;  // pollHeld's last read
    // What Betaflight is given while nobody flies it (heldChannels): the
    // throttle and switches of the last step that was flown, idle before one.
    float m_flownChannels[kChannelCount];
    std::atomic<bool> m_autoPaused{false};
    std::atomic<float> m_timeScale{1.0f};
    std::atomic<double> m_lastHeartbeat{0.0};

    std::mutex m_snapMutex;
    FlightSnapshot m_prev, m_cur;
    double m_prevWall = 0, m_curWall = 0;
    std::vector<ImpactEvent> m_impacts;
    // the recorder's samples (PoseSample), every m_sampleStride-th step
    std::deque<PoseSample> m_samples;
    std::string m_blackbox;  // Betaflight's log, for takeBlackbox
    uint32_t m_sampleCount = 0;
    double m_avgStepUs = 0;
    // a single step's cost over the time it simulates, averaged (1: it takes
    // all of it); past kMergeLoad the real-time loop merges steps
    double m_fineLoad = 0;
    double m_debugStepCostUs = 0;  // LIBFPV_DEBUG_STEP_COST_US
    static constexpr double kMergeLoad = 0.8;
    static constexpr int kMaxMergedPeriods = 4;
};

template <typename F>
auto Runner::call(F &&fn) -> decltype(fn()) {
    using R = decltype(fn());
    if (!m_thread.joinable() || std::this_thread::get_id() == m_simThreadId) {
        return fn();
    }
    auto task = std::make_shared<std::packaged_task<R()>>(std::forward<F>(fn));
    std::future<R> fut = task->get_future();
    {
        std::lock_guard<std::mutex> lock(m_jobMutex);
        m_jobs.push_back([task] { (*task)(); });
        m_jobsPending.store(true, std::memory_order_release);
    }
    m_jobCv.notify_one();
    return fut.get();
}

template <typename F>
void Runner::post(F &&fn) {
    if (!m_thread.joinable() || std::this_thread::get_id() == m_simThreadId) {
        fn();
        return;
    }
    {
        std::lock_guard<std::mutex> lock(m_jobMutex);
        m_jobs.emplace_back(std::forward<F>(fn));
        m_jobsPending.store(true, std::memory_order_release);
    }
    m_jobCv.notify_one();
}

}  // namespace fpv
