// libfpv - "Time on sticks": how long the player has flown with the drone
// armed, in this game and across every libfpv game, kept in one file in the
// shared data folder (F8 > About).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>
#include <vector>

namespace fpv {

// "23s", "23m 01s", "2h 03m 01s", "1d 12h 13m 00s"
std::string formatStickTime(double seconds);

class TimeOnSticks {
public:
    struct Game {
        std::string key, title;
        double seconds = 0;
    };

    // `file` is the shared JSON (every game's process reads and adds to
    // it); `key` names this game in it (the host's short name), `title` is
    // how the About tab shows it. Reads the file; "" turns counting off.
    void configure(const std::string &file, const std::string &key, const std::string &title);

    // Every frame: armed time counts on the simulation's clock (it stops
    // with a pause, like Betaflight's armed timer). Saved when the drone
    // disarms and every kSaveEvery seconds of flight.
    void tick(bool armed, double simTime);
    // Adds the time not yet saved to the file (re-read first, so other
    // games' time written meanwhile is kept).
    void flush();

    double thisGame() const;
    double allGames() const;
    // the other games in the file, longest first
    std::vector<Game> others() const;
    const std::string &title() const { return m_title; }

    static constexpr double kSaveEvery = 30;

private:
    void read();

    std::string m_file, m_key, m_title;
    std::vector<Game> m_games;  // as last read from the file
    double m_pending = 0;       // counted, not yet in the file
    bool m_armed = false;
    double m_lastSimTime = 0;
};

}  // namespace fpv
