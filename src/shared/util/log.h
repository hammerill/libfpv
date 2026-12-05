// libfpv - logging to the host's callback.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdarg>

namespace fpv {

enum class LogLevel { Debug = 0, Info = 1, Warn = 2, Error = 3 };

typedef void (*LogSink)(void *user, int level, const char *message);

void logSetSink(LogSink sink, void *user, LogLevel minLevel);
LogLevel logMinLevel();
void logWrite(LogLevel level, const char *fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 2, 3)))
#endif
    ;
void logWriteV(LogLevel level, const char *fmt, va_list args);

// Marks the calling thread as real-time: its lines are queued and written to
// the sink by libfpv's log thread, so a slow host callback (a console, a
// flushed file) never holds it. For threads the simulation waits on: the
// simulation thread, and a split build's input thread (libfpv-server waits
// for it every step). Other threads write in place, as before.
void logSetRealtimeThread();
// Writes the queued lines now (logSetSink does too, before the sink changes).
void logFlushQueued();
// Writes the queued lines and ends the log thread (a later real-time line
// starts it again). At fpv_global_shutdown: no libfpv thread may outlive it.
void logStopThread();

}  // namespace fpv

#define FPV_LOGD(...) ::fpv::logWrite(::fpv::LogLevel::Debug, __VA_ARGS__)
#define FPV_LOGI(...) ::fpv::logWrite(::fpv::LogLevel::Info, __VA_ARGS__)
#define FPV_LOGW(...) ::fpv::logWrite(::fpv::LogLevel::Warn, __VA_ARGS__)
#define FPV_LOGE(...) ::fpv::logWrite(::fpv::LogLevel::Error, __VA_ARGS__)
