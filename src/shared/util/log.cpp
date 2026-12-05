// libfpv - logging to the host's callback.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "util/log.h"

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace fpv {

namespace {
std::mutex g_logMutex;
LogSink g_sink = nullptr;
void *g_user = nullptr;
std::atomic<int> g_minLevel{(int)LogLevel::Info};

// Betaflight/SimITL print partial lines; assemble them per line, per thread.
// A plain buffer, never a thread_local with a destructor: with MinGW's
// emulated TLS, a thread's TLS storage is freed when it ends before
// libstdc++ runs the destructors of its thread_locals, so a std::string here
// was destroyed in freed memory and freed a stale pointer. That corrupted
// the heap whenever a thread that had logged (the configurator thread,
// joined on stop) ended.
constexpr size_t kPendingMax = 4096;  // a longer unfinished line is dropped
constexpr size_t kChunkMax = 1024;    // one printf
struct PendingLine {
    char text[kPendingMax + kChunkMax];
    size_t len;
};
thread_local PendingLine t_pending;

// Real-time threads' lines (logSetRealtimeThread). The queue is never
// destroyed, and neither is the thread object (a joinable std::thread
// destroyed at exit would end the process): logStopThread joins it at
// fpv_global_shutdown, before the library can be unloaded under it.
thread_local bool t_realtime = false;  // trivial: safe with MinGW's emulated TLS
constexpr size_t kQueueMax = 1000;     // past this a line is dropped, and counted
struct LogQueue {
    std::mutex mutex;                  // the queue
    std::mutex deliver;                // one writer at a time, so lines keep their order
    std::condition_variable cv;
    std::deque<std::pair<LogLevel, std::string>> lines;
    size_t dropped = 0;
    std::thread *thread = nullptr;
    bool stop = false;
    bool threadFailed = false;
};
LogQueue &queue() {
    static LogQueue *q = new LogQueue();
    return *q;
}

void emitNow(LogLevel level, const char *msg) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (g_sink) g_sink(g_user, (int)level, msg);
}

// Writes what is queued; false when there was nothing.
bool deliverQueued() {
    LogQueue &q = queue();
    std::lock_guard<std::mutex> order(q.deliver);
    bool any = false;
    for (;;) {
        std::pair<LogLevel, std::string> l;
        size_t dropped = 0;
        {
            std::lock_guard<std::mutex> lock(q.mutex);
            dropped = q.dropped;
            q.dropped = 0;
            if (!dropped) {
                if (q.lines.empty()) return any;
                l = std::move(q.lines.front());
                q.lines.pop_front();
            }
        }
        any = true;
        if (dropped) {
            char buf[128];
            snprintf(buf, sizeof buf, "%zu log lines dropped (the log callback is slower than they come)", dropped);
            emitNow(LogLevel::Warn, buf);
        } else {
            emitNow(l.first, l.second.c_str());
        }
    }
}

void logThreadMain() {
    LogQueue &q = queue();
    for (;;) {
        {
            std::unique_lock<std::mutex> lock(q.mutex);
            q.cv.wait(lock, [&q] { return q.stop || !q.lines.empty() || q.dropped; });
            if (q.stop && q.lines.empty() && !q.dropped) return;
        }
        deliverQueued();
    }
}

// false: write it in place (no log thread on this platform)
bool enqueue(LogLevel level, const char *msg) {
    LogQueue &q = queue();
    {
        std::lock_guard<std::mutex> lock(q.mutex);
        if (q.threadFailed) return false;
        if (!q.thread) {
            q.stop = false;
            try {
                q.thread = new std::thread(logThreadMain);
            } catch (...) {
                q.threadFailed = true;  // no threads here: in place, as before
                return false;
            }
        }
        if (q.lines.size() >= kQueueMax) {
            q.dropped++;
        } else {
            q.lines.emplace_back(level, msg);
        }
    }
    q.cv.notify_one();
    return true;
}
}  // namespace

void logSetRealtimeThread() { t_realtime = true; }

void logFlushQueued() { deliverQueued(); }

void logStopThread() {
    LogQueue &q = queue();
    std::thread *t = nullptr;
    {
        std::lock_guard<std::mutex> lock(q.mutex);
        t = q.thread;
        q.thread = nullptr;
        q.stop = true;
    }
    q.cv.notify_one();
    if (t) {
        if (t->get_id() != std::this_thread::get_id()) t->join();
        else t->detach();
        delete t;
    }
    deliverQueued();  // what came in meanwhile
}

void logSetSink(LogSink sink, void *user, LogLevel minLevel) {
    deliverQueued();  // to the sink they were written for
    std::lock_guard<std::mutex> lock(g_logMutex);
    g_sink = sink;
    g_user = user;
    g_minLevel = (int)minLevel;
}

LogLevel logMinLevel() { return (LogLevel)g_minLevel.load(); }

static void emit(LogLevel level, const char *msg) {
    if ((int)level < g_minLevel.load()) return;
    if (t_realtime && enqueue(level, msg)) return;
    emitNow(level, msg);
}

void logWriteV(LogLevel level, const char *fmt, va_list args) {
    if ((int)level < g_minLevel.load()) return;
    char buf[1024];
    vsnprintf(buf, sizeof(buf), fmt, args);
    emit(level, buf);
}

void logWrite(LogLevel level, const char *fmt, ...) {
    va_list a;
    va_start(a, fmt);
    logWriteV(level, fmt, a);
    va_end(a);
}

// Output of embedded Betaflight / SimITL / libwebsockets code.
static void embeddedOutput(bool isError, const char *fmt, va_list args) {
    char buf[kChunkMax];
    int n = vsnprintf(buf, sizeof(buf), fmt, args);
    if (n <= 0) return;
    size_t add = std::min((size_t)n, sizeof(buf) - 1);
    PendingLine &p = t_pending;
    std::memcpy(p.text + p.len, buf, add);  // fits: len <= kPendingMax here
    p.len += add;
    size_t start = 0;
    while (const char *nl = (const char *)std::memchr(p.text + start, '\n', p.len - start)) {
        std::string line(p.text + start, (size_t)(nl - (p.text + start)));
        start = (size_t)(nl - p.text) + 1;
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line.empty()) continue;
        // per-word EEPROM writes and similar chatter are debug-only
        bool chatter = line.rfind("[FLASH_ProgramWord]", 0) == 0;
        LogLevel lvl = chatter ? LogLevel::Debug : (isError ? LogLevel::Info : LogLevel::Debug);
        std::string tagged = "[betaflight] " + line;
        emit(lvl, tagged.c_str());
    }
    p.len -= start;
    std::memmove(p.text, p.text + start, p.len);
    if (p.len > kPendingMax) p.len = 0;
}

}  // namespace fpv

extern "C" int libfpv_bf_printf(const char *fmt, ...) {
    va_list a;
    va_start(a, fmt);
    fpv::embeddedOutput(false, fmt, a);
    va_end(a);
    return 0;
}

extern "C" int libfpv_bf_fprintf(FILE *stream, const char *fmt, ...) {
    va_list a;
    va_start(a, fmt);
    int r = 0;
    if (stream == stdout || stream == stderr) {
        fpv::embeddedOutput(stream == stderr, fmt, a);
    } else {
        r = vfprintf(stream, fmt, a);
    }
    va_end(a);
    return r;
}
