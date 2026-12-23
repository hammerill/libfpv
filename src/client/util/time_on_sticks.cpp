// libfpv - "Time on sticks" (time_on_sticks.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "util/time_on_sticks.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <system_error>

#include "nlohmann/json.hpp"
#include "util/fs.h"
#include "util/log.h"

namespace fpv {

using json = nlohmann::json;

std::string formatStickTime(double seconds) {
    long long s = std::isfinite(seconds) && seconds > 0 ? (long long)seconds : 0;
    long long d = s / 86400, h = s / 3600 % 24, m = s / 60 % 60;
    s %= 60;
    char buf[64];
    if (d > 0) std::snprintf(buf, sizeof buf, "%lldd %02lldh %02lldm %02llds", d, h, m, s);
    else if (h > 0) std::snprintf(buf, sizeof buf, "%lldh %02lldm %02llds", h, m, s);
    else if (m > 0) std::snprintf(buf, sizeof buf, "%lldm %02llds", m, s);
    else std::snprintf(buf, sizeof buf, "%llds", s);
    return buf;
}

void TimeOnSticks::configure(const std::string &file, const std::string &key, const std::string &title) {
    flush();  // a previous configuration's time stays where it was counted
    m_file = file;
    m_key = key;
    m_title = title;
    m_armed = false;
    read();
}

// The file as it is now; m_games keeps the last good read when it can't be
// read. A file that is there but isn't ours is moved aside (not overwritten:
// someone may want its numbers back) and counting starts again.
void TimeOnSticks::read() {
    if (m_file.empty()) return;
    std::filesystem::path p = pathFromUtf8(m_file);
    std::string text;
    if (!readTextFile(p, text)) {
        std::error_code ec;
        if (!std::filesystem::exists(p, ec)) m_games.clear();
        return;
    }
    std::vector<Game> games;
    try {
        json j = json::parse(text);
        for (auto &kv : j.at("games").items()) {
            Game g;
            g.key = kv.key();
            g.title = kv.value().value("title", g.key);
            g.seconds = kv.value().value("seconds", 0.0);
            if (!std::isfinite(g.seconds) || g.seconds < 0) g.seconds = 0;
            games.push_back(g);
        }
    } catch (const std::exception &e) {
        std::filesystem::path aside = p;
        aside.replace_extension(".broken.json");
        std::error_code ec;
        std::filesystem::rename(p, aside, ec);
        FPV_LOGW("time on sticks: %s is unreadable (%s), moved aside, counting again", m_file.c_str(), e.what());
    }
    m_games = std::move(games);
}

void TimeOnSticks::flush() {
    if (m_file.empty() || m_pending <= 0) return;
    read();  // the other games' time since the last read
    auto it = std::find_if(m_games.begin(), m_games.end(), [&](const Game &g) { return g.key == m_key; });
    if (it == m_games.end()) {
        m_games.push_back(Game{m_key, m_title, 0});
        it = m_games.end() - 1;
    }
    it->title = m_title;
    it->seconds += m_pending;
    json games = json::object();
    for (const Game &g : m_games) games[g.key] = {{"title", g.title}, {"seconds", g.seconds}};
    json j = {{"version", 1}, {"games", games}};
    std::filesystem::path p = pathFromUtf8(m_file);
    std::error_code ec;
    std::filesystem::create_directories(p.parent_path(), ec);
    if (writeFileAtomic(p, j.dump(2))) {
        m_pending = 0;
    } else {
        it->seconds -= m_pending;  // still pending: tried again at the next save
        FPV_LOGW("time on sticks: cannot write %s", m_file.c_str());
    }
}

void TimeOnSticks::tick(bool armed, double simTime) {
    if (armed && m_armed) {
        double dt = simTime - m_lastSimTime;
        // a new simulation (its clock starts again) or a jump: not flight
        if (dt > 0 && dt < 1) m_pending += dt;
    }
    bool disarmed = m_armed && !armed;
    m_armed = armed;
    m_lastSimTime = simTime;
    if (disarmed || m_pending >= kSaveEvery) flush();
}

double TimeOnSticks::thisGame() const {
    double s = m_pending;
    for (const Game &g : m_games)
        if (g.key == m_key) s += g.seconds;
    return s;
}

double TimeOnSticks::allGames() const {
    double s = m_pending;
    for (const Game &g : m_games) s += g.seconds;
    return s;
}

std::vector<TimeOnSticks::Game> TimeOnSticks::others() const {
    std::vector<Game> out;
    for (const Game &g : m_games)
        if (g.key != m_key && g.seconds > 0) out.push_back(g);
    std::sort(out.begin(), out.end(), [](const Game &a, const Game &b) { return a.seconds > b.seconds; });
    return out;
}

}  // namespace fpv
