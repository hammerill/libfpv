// libfpv - the simulation thread's handle. std::thread everywhere but the
// PS Vita, whose std::thread gets pthread-embedded's default stack (tens of
// KB) and no core: there the thread has a stack like a desktop thread's and
// its own core (the game keeps the main one).
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <thread>

#if defined(__vita__)
#include <pthread.h>

#include <functional>
#include <memory>
#endif

namespace fpv {

#if defined(__vita__)

class SimThread {
public:
    SimThread() = default;
    template <typename F>
    explicit SimThread(F &&fn) {
        auto *job = new std::function<void()>(std::forward<F>(fn));
        pthread_attr_t attr;
        pthread_attr_init(&attr);
        pthread_attr_setstacksize(&attr, kStackSize);
        if (pthread_create(&m_handle, &attr, &SimThread::entry, job) == 0) {
            m_joinable = true;
        } else {
            delete job;
        }
        pthread_attr_destroy(&attr);
    }
    SimThread(SimThread &&o) noexcept : m_handle(o.m_handle), m_joinable(o.m_joinable) { o.m_joinable = false; }
    SimThread &operator=(SimThread &&o) noexcept {
        if (this != &o) {
            if (m_joinable) std::terminate();  // as std::thread
            m_handle = o.m_handle;
            m_joinable = o.m_joinable;
            o.m_joinable = false;
        }
        return *this;
    }
    SimThread(const SimThread &) = delete;
    SimThread &operator=(const SimThread &) = delete;
    ~SimThread() {
        if (m_joinable) std::terminate();  // as std::thread
    }

    bool joinable() const { return m_joinable; }
    void join() {
        if (!m_joinable) return;
        pthread_join(m_handle, nullptr);
        m_joinable = false;
    }

    // Called on the new thread: its own application core, ahead of the
    // game's threads (sim/runner.cpp).
    static void pinCurrent();

private:
    static constexpr size_t kStackSize = 1024 * 1024;
    static void *entry(void *arg) {
        std::unique_ptr<std::function<void()>> job(static_cast<std::function<void()> *>(arg));
        pinCurrent();
        (*job)();
        return nullptr;
    }
    pthread_t m_handle{};
    bool m_joinable = false;
};

#else

using SimThread = std::thread;

#endif

}  // namespace fpv
