// libfpv - simulation scheduling.
// SPDX-License-Identifier: GPL-3.0-or-later
#include "sim/runner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "core/bf_bridge.h"
#include "util/log.h"

#if defined(_WIN32)
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#  include <timeapi.h>
#  ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#    define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#  endif
#endif
#if defined(__vita__)
#  include <psp2/kernel/cpu.h>
#  include <psp2/kernel/threadmgr.h>
#endif

namespace fpv {

#if defined(__vita__)
void SimThread::pinCurrent() {
    // Core 1 of the three application cores: the game's main thread starts
    // on core 0. High priority (user range 64-191, lower is more urgent): a
    // late step makes the real-time loop catch up in bursts.
    SceUID self = sceKernelGetThreadId();
    if (sceKernelChangeThreadCpuAffinityMask(self, SCE_KERNEL_CPU_MASK_USER_1) < 0)
        FPV_LOGW("could not pin the simulation thread to its own core");
    sceKernelChangeThreadPriority(self, 72);
}
#endif

namespace {
// Sleeps until an absolute wall time with sub-millisecond precision where
// the OS allows it (high-resolution waitable timer on Windows 10+).
class PreciseSleeper {
public:
    PreciseSleeper() {
#if defined(_WIN32)
        m_timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
        if (!m_timer) {
            timeBeginPeriod(1);
            m_period = true;
            m_timer = CreateWaitableTimerW(nullptr, TRUE, nullptr);
        }
#endif
    }
    ~PreciseSleeper() {
#if defined(_WIN32)
        if (m_timer) CloseHandle(m_timer);
        if (m_period) timeEndPeriod(1);
#endif
    }
    void sleepUntil(double target) {
        double now = wallSeconds();
        if (target <= now) return;
#if defined(_WIN32)
        if (m_timer) {
            LARGE_INTEGER due;
            due.QuadPart = -(LONGLONG)((target - now) * 1e7);  // 100 ns units, relative
            if (SetWaitableTimer(m_timer, &due, 0, nullptr, nullptr, FALSE)) {
                WaitForSingleObject(m_timer, 100);
                return;
            }
        }
#endif
        std::this_thread::sleep_for(std::chrono::duration<double>(target - now));
    }

private:
#if defined(_WIN32)
    HANDLE m_timer = nullptr;
    bool m_period = false;
#endif
};

}  // namespace

Runner::Runner(Flight &flight, ChannelSource &input) : m_flight(flight), m_input(input) {
    setIdleChannels(m_flownChannels);
}

Runner::~Runner() { stop(); }

void Runner::configure(const RunnerConfig &cfg) {
    m_cfg = cfg;
    m_cfg.simRateHz = std::clamp(m_cfg.simRateHz, 200.0f, 8000.0f);
}

void Runner::start() {
    if (!m_cfg.threaded || running()) return;
    m_stop = false;
    m_lastHeartbeat = wallSeconds();
    m_last = wallSeconds();
    m_acc = 0;
    if (kCooperativeTiming) {
        m_cooperative = true;
        FPV_LOGI("simulation running at %.0f Hz, stepped from the host's frames", m_cfg.simRateHz);
        return;
    }
    m_thread = SimThread([this] { threadMain(); });
}

void Runner::pump() {
    if (m_cooperative) advance();
}

void Runner::stop() {
    m_cooperative = false;
    // Only a running loop (shouldSimulate) clears the auto-pause. The server
    // outlives fpv_global_terminate, so a flag left set by the last frames
    // (cooperative timing: the host stopped ticking, then terminated) would
    // pause every frame of the next init's manual timing, which never
    // re-evaluates it: the drone's sound muted, recorded flights paused.
    m_autoPaused = false;
    if (m_thread.joinable()) {
        m_stop = true;
        m_jobCv.notify_all();
        m_thread.join();
        logFlushQueued();  // its last lines, before whatever stopped it goes on
    }
    runJobs();
}

bool Runner::callWithTimeout(std::function<void()> fn, double timeoutSec) {
    if (!m_thread.joinable() || std::this_thread::get_id() == m_simThreadId) {
        fn();
        return true;
    }
    auto done = std::make_shared<std::promise<void>>();
    std::future<void> fut = done->get_future();
    {
        std::lock_guard<std::mutex> lock(m_jobMutex);
        m_jobs.push_back([fn = std::move(fn), done] {
            fn();
            done->set_value();
        });
        m_jobsPending.store(true, std::memory_order_release);
    }
    m_jobCv.notify_one();
    return fut.wait_for(std::chrono::duration<double>(timeoutSec)) == std::future_status::ready;
}

void Runner::runJobs() {
    std::deque<std::function<void()>> jobs;
    {
        std::lock_guard<std::mutex> lock(m_jobMutex);
        jobs.swap(m_jobs);
        m_jobsPending.store(false, std::memory_order_relaxed);
    }
    for (auto &j : jobs) j();
}

bool Runner::shouldSimulate() {
    bool autoPause = false;
    if (m_cfg.autoPauseSeconds > 0 && m_flight.active()) {
        autoPause = wallSeconds() - m_lastHeartbeat.load() > m_cfg.autoPauseSeconds;
    }
    m_autoPaused = autoPause;
    if (!m_paused && !autoPause) return true;
    // While paused, Betaflight keeps running only if nothing can move: no
    // drone, or a disarmed drone resting on the ground. This keeps the
    // Configurator responsive in a pause menu.
    const FlightSnapshot &s = m_flight.snapshot();
    return !m_flight.active() || (!s.armed && s.onGround);
}

void Runner::pollHeld(double wall, float dt) {
    if (!m_inputWhilePaused) {
        m_heldPollWall = -1;
        return;
    }
    if (dt <= 0) {
        // the simulation thread's own clock: every 4 ms is plenty for a
        // camera; the first read after a while counts as one short step
        // for the keyboard's ramps
        if (m_heldPollWall >= 0 && wall - m_heldPollWall < 0.004) return;
        dt = m_heldPollWall < 0 ? 0.004f : (float)std::min(wall - m_heldPollWall, 0.05);
    }
    m_heldPollWall = wall;
    float ch[kChannelCount];
    bool radioLost = false;  // the flight's business, once it steps again
    m_input.update(wall, dt, ch, radioLost);
    std::lock_guard<std::mutex> lock(m_snapMutex);
    std::copy(ch, ch + kChannelCount, m_cur.channels.begin());
}

bool Runner::heldChannels(float ch[kChannelCount]) {
    if (!m_paused && !m_autoPaused && m_flight.active()) {
        std::copy(ch, ch + kChannelCount, m_flownChannels);
        return false;
    }
    std::copy(m_flownChannels, m_flownChannels + kChannelCount, ch);
    ch[kRoll] = ch[kPitch] = ch[kYaw] = 0;
    return true;
}

void Runner::stepOnce(double wall, int periods) {
    float dt = (float)periods / m_cfg.simRateHz;
    float ch[kChannelCount];
    bool radioLost = false;
    {
        const FlightSnapshot &s = m_flight.snapshot();
        HoverFeedback hf;
        hf.preset = m_flight.preset().fileName;
        Vec3 up = m_flight.up();
        hf.climbRate = dot(s.vel, up);
        hf.upright = dot(rotate(s.rot, {0, 1, 0}), up);
        hf.airborne = s.active && !s.onGround;
        m_input.setHoverFeedback(hf);
    }
    m_input.update(wall, dt, ch, radioLost);
    // the player's sticks, for the snapshot when Betaflight doesn't get them
    float sticks[kChannelCount];
    std::copy(ch, ch + kChannelCount, sticks);
    const bool held = heldChannels(ch);
    auto t0 = std::chrono::steady_clock::now();
    m_flight.step(dt, ch, radioLost);
    if (m_debugStepCostUs > 0) {
        // LIBFPV_DEBUG_STEP_COST_US: a step as dear as on a slow core
        while (std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() <
               m_debugStepCostUs) {
        }
    }
    double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    m_avgStepUs = m_avgStepUs * 0.99 + us * 0.01;
    // what a single step costs against the time it simulates (merged ones
    // spread their collision work: they would say it fits when it doesn't)
    if (periods == 1) m_fineLoad = m_fineLoad * 0.98 + us * 1e-6 * m_cfg.simRateHz * 0.02;
    if (m_prof.on && periods > 1) m_prof.merged++;
    if (m_prof.on) {
        m_prof.simS += dt;
        m_prof.stepSumUs += us;
    }
    if (m_prof.on && us > m_prof.stepMaxUs) m_prof.stepMaxUs = us;
    const FlightSnapshot &s = m_flight.snapshot();
    if (radioLost && !s.armed) m_input.resetRadioLatch();

    std::lock_guard<std::mutex> lock(m_snapMutex);
    m_prev = m_cur;
    m_prevWall = m_curWall;
    m_cur = s;
    m_curWall = wall;
    // a pause that reads the sticks (setInputWhilePaused): a replay's free
    // camera flies with them, as when the pause holds the drone (pollHeld)
    if (held && m_paused && m_inputWhilePaused) std::copy(sticks, sticks + kChannelCount, m_cur.channels.begin());
    m_flight.takeImpacts(m_impacts);
    if (m_impacts.size() > 256) m_impacts.erase(m_impacts.begin(), m_impacts.end() - 256);
    // the recorder's samples: every step up to kPoseSampleHz, every n-th above
    uint32_t stride = std::max<uint32_t>(1, (uint32_t)std::lround(m_cfg.simRateHz / kPoseSampleHz));
    if (s.active && m_sampleCount++ % stride == 0) {
        PoseSample p;
        p.simTime = s.simTime;
        p.pos = s.pos;
        p.vel = s.vel;
        p.angVel = s.angVel;
        p.rot = s.rot;
        for (int i = 0; i < 4; i++) {
            p.rpm[i] = s.motors[i].rpm;
            p.propDamage[i] = s.motors[i].propDamage;
        }
        p.teleports = s.teleports;
        m_samples.push_back(p);
        if (m_samples.size() > kPoseSampleCap) m_samples.pop_front();
    }
    // the blackbox's log, for the recorder; past 8 MB nobody takes it: dropped
    uint8_t bb[4096];
    for (size_t n; (n = bfb_blackbox_take(bb, sizeof bb)) > 0;)
        if (m_blackbox.size() < (8u << 20)) m_blackbox.append((const char *)bb, n);
}

void Runner::takeBlackbox(std::string &out) {
    std::lock_guard<std::mutex> lock(m_snapMutex);
    out += m_blackbox;
    m_blackbox.clear();
}

void Runner::takeSamples(std::vector<PoseSample> &out) {
    std::lock_guard<std::mutex> lock(m_snapMutex);
    out.insert(out.end(), m_samples.begin(), m_samples.end());
    m_samples.clear();
}

void Runner::advance() {
    runJobs();
    const double period = 1.0 / m_cfg.simRateHz;
    double now = wallSeconds();
    double elapsed = now - m_last;
    m_last = now;
    if (shouldSimulate()) {
        double scale = std::clamp(m_timeScale.load(), 0.05f, 4.0f);
        m_acc += elapsed * scale;
        // never try to catch up more than 50 ms (host hitch, debugger)
        if (m_prof.on && m_acc > 0.05) {
            m_prof.capped++;
            m_prof.droppedS += m_acc - 0.05;
        }
        m_acc = std::min(m_acc, 0.05);
        uint32_t passSteps = 0;
        if (m_prof.on && elapsed > m_prof.gapMax) m_prof.gapMax = elapsed;
        while (m_acc >= period && !m_stop) {
            passSteps++;
            // a host call waits for one step, not for a whole catch-up pass
            // (up to 50 ms of steps when they cost more than they simulate)
            if (m_jobsPending.load(std::memory_order_acquire)) runJobs();
            // Real time first. When a step costs nearly what it simulates (a
            // slow core near dense or moving collision), catching up one step
            // at a time never catches up: the drone flew in slow motion. Then
            // the steps behind are merged, up to kMaxMergedPeriods at once:
            // Betaflight and the flight model still run every loop of them
            // (SimITL splits the time), only the collision, ground effect and
            // video link run once per merged step. Where steps fit (every
            // desktop) nothing changes.
            int periods = 1;
            if (m_fineLoad > kMergeLoad) {
                int behind = (int)(m_acc / period + 1e-9);
                periods = std::clamp(behind, 1, kMaxMergedPeriods);
            }
            m_acc -= period * periods;
            // each step gets the wall time it represents, for interpolation
            stepOnce(now - m_acc / scale, periods);
        }
        if (m_prof.on) {
            m_prof.passes++;
            m_prof.steps += passSteps;
            if (passSteps > 2) m_prof.burstPasses++;
            if (passSteps > m_prof.maxSteps) m_prof.maxSteps = passSteps;
        }
    } else {
        m_acc = 0;
        pollHeld(now, 0);
    }
}

void Runner::threadMain() {
    m_simThreadId = std::this_thread::get_id();
    logSetRealtimeThread();  // the host's log callback never holds a step
    PreciseSleeper sleeper;
    const double period = 1.0 / m_cfg.simRateHz;
    double next = m_last + period;
    const char *prof = std::getenv("LIBFPV_PROFILE");
    m_prof = LoopProfile();
    m_prof.on = prof && (*prof == '1' || *prof == 't' || *prof == 'T');
#if defined(__vita__)
    // no environment on the console: a file named `profile` in the shared
    // data folder turns it on
    if (FILE *f = std::fopen("ux0:data/libfpv/profile", "rb")) {
        std::fclose(f);
        m_prof.on = true;
    }
#endif
#if defined(LIBFPV_PROFILE_DEFAULT_ON)
    m_prof.on = true;  // a diagnostic build
#endif
    m_flight.setProfiling(m_prof.on);
    // a fixed cost added to every step, to try the real-time loop's merging
    // on a fast machine (a slow core's collision cost is per step too)
    const char *cost = std::getenv("LIBFPV_DEBUG_STEP_COST_US");
    m_debugStepCostUs = cost ? std::max(0.0, std::atof(cost)) : 0.0;
    m_prof.since = wallSeconds();
    FPV_LOGI("simulation thread running at %.0f Hz%s", m_cfg.simRateHz, m_prof.on ? " (LIBFPV_PROFILE: timing logged)" : "");
    bool slept = false;
    while (!m_stop) {
        if (m_prof.on && slept) profileWake(next, wallSeconds());
        advance();
        double now = m_last;
        if (m_prof.on) profileFlush(now);
        next += period;
        if (next < now - 0.05) next = now + period;  // fell far behind: resync
        std::unique_lock<std::mutex> lock(m_jobMutex);
        slept = m_jobs.empty();
        if (slept) {
            lock.unlock();
            sleeper.sleepUntil(next);
        }
    }
    m_simThreadId = std::thread::id();
}

void Runner::profileWake(double target, double now) {
    double late = now - target;
    if (late < 0) late = 0;
    m_prof.lateSum += late;
    if (late > m_prof.lateMax) m_prof.lateMax = late;
    if (late > 0.001) m_prof.late1++;
    if (late > 0.004) m_prof.late4++;
}

void Runner::profileFlush(double now) {
    if (now - m_prof.since < 5.0) return;
    if (m_prof.steps) {
        double s = now - m_prof.since;
        FPV_LOGI("sim timing: %.1f%% of real time; %u steps in %.2f s (%.0f Hz), %u passes; wake late avg %.0f us max %.1f ms, "
                 ">1 ms %u, >4 ms %u; longest gap %.1f ms; %u catch-up passes (>2 steps, max %u); "
                 "%u capped (%.0f ms dropped); step max %.0f us, avg %.0f us; load %.2f, %u merged steps",
                 m_prof.simS / s * 100.0, m_prof.steps, s, m_prof.steps / s, m_prof.passes,
                 m_prof.passes ? m_prof.lateSum / m_prof.passes * 1e6 : 0.0, m_prof.lateMax * 1e3, m_prof.late1,
                 m_prof.late4, m_prof.gapMax * 1e3, m_prof.burstPasses, m_prof.maxSteps, m_prof.capped,
                 m_prof.droppedS * 1e3, m_prof.stepMaxUs, m_avgStepUs, m_fineLoad, m_prof.merged);
        Flight::StepProfile fp = m_flight.takeProfile();
        if (fp.steps) {
            double n = fp.steps;
            double rest = m_prof.stepSumUs - fp.lockWaitUs - fp.preUs - fp.bfUs - fp.contactsUs - fp.propUs;
            FPV_LOGI("sim step: avg %.0f us = lock wait %.0f, ground effect+wind %.0f, Betaflight+model %.0f, "
                     "contacts %.0f (%.1f substeps, %.1f objects near of %.1f, %.1f triangles near), "
                     "prop strikes %.0f, rest %.0f",
                     m_prof.stepSumUs / n, fp.lockWaitUs / n, fp.preUs / n, fp.bfUs / n, fp.contactsUs / n,
                     fp.substeps / n, fp.nearObjects / n, fp.objects / n, fp.nearTris / n, fp.propUs / n, rest / n);
        }
    }
    bool on = m_prof.on;
    m_prof = LoopProfile();
    m_prof.on = on;
    m_prof.since = now;
}

void Runner::stepManual(float seconds) {
    runJobs();
    float dt = 1.0f / m_cfg.simRateHz;
    // what doesn't make a whole step is carried to the next call, so the
    // simulation's clock keeps to the host's (frame times of 16.7 ms)
    m_manualCarry += seconds;
    int steps = (int)std::lround(m_manualCarry / dt);
    m_manualCarry -= steps * (double)dt;
    double wall = wallSeconds();
    for (int i = 0; i < steps; i++) {
        // manual mode has no auto-pause: the host drives time explicitly
        const FlightSnapshot &s = m_flight.snapshot();
        if (m_paused && m_flight.active() && (s.armed || !s.onGround)) {
            m_manualCarry = 0;
            pollHeld(wall, std::min(seconds, 0.05f));  // the host's step is the clock
            break;
        }
        stepOnce(wall, 1);
    }
}

void Runner::snapshots(FlightSnapshot &prev, double &prevWall, FlightSnapshot &cur, double &curWall) {
    std::lock_guard<std::mutex> lock(m_snapMutex);
    prev = m_prev;
    prevWall = m_prevWall;
    cur = m_cur;
    curWall = m_curWall;
}

void Runner::setSnapshotArmed(bool armed) {
    std::lock_guard<std::mutex> lock(m_snapMutex);
    m_cur.armed = armed;
}

void Runner::takeImpacts(std::vector<ImpactEvent> &out) {
    std::lock_guard<std::mutex> lock(m_snapMutex);
    out.insert(out.end(), m_impacts.begin(), m_impacts.end());
    m_impacts.clear();
}

}  // namespace fpv
