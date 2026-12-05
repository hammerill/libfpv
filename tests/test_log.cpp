// libfpv - the log's real-time threads, without the library: a slow host log
// callback must not hold a thread the simulation waits on, and every line
// still reaches it, in order.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <chrono>
#include <cstdio>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "util/log.h"

using namespace fpv;
using Clock = std::chrono::steady_clock;

namespace {

int g_failures = 0;
int g_checks = 0;

#define CHECK(cond, ...)                                                    \
    do {                                                                    \
        g_checks++;                                                         \
        if (!(cond)) {                                                      \
            g_failures++;                                                   \
            std::printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond); \
            std::printf(__VA_ARGS__);                                       \
            std::printf("\n");                                              \
        }                                                                   \
    } while (0)

std::mutex g_mutex;
std::vector<std::string> g_lines;
int g_sleepMs = 0;

// A host callback that takes its time: a console, a flushed file.
void slowSink(void *, int, const char *message) {
    if (g_sleepMs) std::this_thread::sleep_for(std::chrono::milliseconds(g_sleepMs));
    std::lock_guard<std::mutex> lock(g_mutex);
    g_lines.push_back(message);
}

std::vector<std::string> lines() {
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_lines;
}

void reset(int sleepMs) {
    logStopThread();
    std::lock_guard<std::mutex> lock(g_mutex);
    g_lines.clear();
    g_sleepMs = sleepMs;
}

double msSince(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

void testRealtimeThreadNotHeld() {
    std::printf("realtime thread: a slow callback doesn't hold it\n");
    reset(20);
    double took = 0;
    std::thread rt([&took] {
        logSetRealtimeThread();
        auto t0 = Clock::now();
        for (int i = 0; i < 10; i++) FPV_LOGI("line %d", i);
        took = msSince(t0);
    });
    rt.join();
    // in place: 10 x 20 ms
    CHECK(took < 50.0, "10 lines took %.1f ms on the real-time thread", took);
    logFlushQueued();
    std::vector<std::string> got = lines();
    CHECK(got.size() == 10, "%zu lines delivered", got.size());
    for (size_t i = 0; i < got.size() && i < 10; i++)
        CHECK(got[i] == "line " + std::to_string(i), "line %zu is '%s'", i, got[i].c_str());
}

void testOtherThreadsInPlace() {
    std::printf("other threads: written before logWrite returns\n");
    reset(5);
    FPV_LOGI("in place");
    std::vector<std::string> got = lines();
    CHECK(got.size() == 1 && got[0] == "in place", "%zu lines right after the call", got.size());
}

void testStopDelivers() {
    std::printf("logStopThread: every queued line written, and a later line starts the thread again\n");
    reset(2);
    std::thread rt([] {
        logSetRealtimeThread();
        for (int i = 0; i < 20; i++) FPV_LOGI("a%d", i);
    });
    rt.join();
    logStopThread();
    CHECK(lines().size() == 20, "%zu of 20 lines after logStopThread", lines().size());
    std::thread again([] {
        logSetRealtimeThread();
        FPV_LOGI("after stop");
    });
    again.join();
    auto t0 = Clock::now();
    while (lines().size() < 21 && msSince(t0) < 2000) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(lines().size() == 21, "the log thread wrote %zu of 21 lines on its own", lines().size());
}

void testOverflowDrops() {
    std::printf("overflow: lines past the queue are dropped and counted, never waited for\n");
    reset(1);
    double took = 0;
    std::thread rt([&took] {
        logSetRealtimeThread();
        auto t0 = Clock::now();
        for (int i = 0; i < 3000; i++) FPV_LOGI("o%d", i);
        took = msSince(t0);
    });
    rt.join();
    CHECK(took < 500.0, "3000 lines took %.1f ms on the real-time thread", took);
    logStopThread();
    std::vector<std::string> got = lines();
    bool counted = false;
    for (const std::string &l : got) counted = counted || l.find("log lines dropped") != std::string::npos;
    CHECK(counted, "no 'dropped' line among %zu", got.size());
    CHECK(got.size() < 3000, "%zu lines: nothing dropped", got.size());
}

}  // namespace

int main() {
    logSetSink(&slowSink, nullptr, LogLevel::Info);
    testRealtimeThreadNotHeld();
    testOtherThreadsInPlace();
    testStopDelivers();
    testOverflowDrops();
    logStopThread();
    logSetSink(nullptr, nullptr, LogLevel::Error);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
