// libfpv - "Time on sticks" without the library: the durations' text, armed
// time on the simulation's clock, and two games adding to one shared file.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include "util/fs.h"
#include "util/time_on_sticks.h"

using namespace fpv;
namespace fs = std::filesystem;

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

bool about(double a, double b) { return std::fabs(a - b) < 0.05; }

// `seconds` armed from `from` on the simulation's clock, in 10 ms steps
double fly(TimeOnSticks &t, double from, double seconds) {
    double s = from;
    for (int i = 0; i <= (int)std::lround(seconds * 100); i++, s = from + i * 0.01) t.tick(true, s);
    return from + seconds;
}

void testFormat() {
    struct {
        double s;
        const char *text;
    } cases[] = {
        {0, "0s"},
        {23.9, "23s"},
        {60, "1m 00s"},
        {23 * 60 + 1, "23m 01s"},
        {3600, "1h 00m 00s"},
        {2 * 3600 + 3 * 60 + 1, "2h 03m 01s"},
        {86400 + 12 * 3600 + 13 * 60, "1d 12h 13m 00s"},
        {400 * 86400.0 + 5, "400d 00h 00m 05s"},
        {-5, "0s"},
        {std::numeric_limits<double>::quiet_NaN(), "0s"},
    };
    for (auto &c : cases)
        CHECK(formatStickTime(c.s) == c.text, "%.1f s: \"%s\", not \"%s\"", c.s, formatStickTime(c.s).c_str(), c.text);
}

void testCounting(const std::string &file) {
    TimeOnSticks t;
    t.configure(file, "game-a", "Game A");
    CHECK(t.thisGame() == 0 && t.allGames() == 0, "a new file starts at 0: %.2f", t.allGames());
    t.tick(false, 0);
    t.tick(false, 5);
    CHECK(t.thisGame() == 0, "disarmed time doesn't count: %.2f", t.thisGame());
    double s = fly(t, 5, 10);
    CHECK(about(t.thisGame(), 10), "10 s armed: %.2f", t.thisGame());
    for (int i = 0; i < 100; i++) t.tick(true, s);  // paused: the clock stands
    CHECK(about(t.thisGame(), 10), "a pause doesn't count: %.2f", t.thisGame());
    t.tick(true, s + 50);  // a jump of the clock (a new simulation)
    t.tick(true, 0.5);     // or a clock started again
    CHECK(about(t.thisGame(), 10), "jumps don't count: %.2f", t.thisGame());
    t.tick(false, 1);
    CHECK(fs::exists(pathFromUtf8(file)), "saved when disarmed");

    TimeOnSticks again;
    again.configure(file, "game-a", "Game A");
    CHECK(about(again.thisGame(), 10), "read back: %.2f", again.thisGame());

    // saved while flying, every kSaveEvery seconds
    TimeOnSticks other;
    other.configure(file, "game-b", "Game B");
    CHECK(other.others().size() == 1 && other.others()[0].title == "Game A", "the other game listed");
    fly(other, 0, TimeOnSticks::kSaveEvery + 1);
    TimeOnSticks peek;
    peek.configure(file, "game-c", "Game C");
    CHECK(peek.allGames() >= TimeOnSticks::kSaveEvery, "saved in flight: %.2f", peek.allGames());

    // two games at once both add to the file: neither overwrites the other
    fly(t, 100, 5);
    t.tick(false, 106);
    other.tick(false, 200);
    TimeOnSticks sum;
    sum.configure(file, "game-c", "Game C");
    CHECK(about(sum.allGames(), 15 + TimeOnSticks::kSaveEvery + 1), "both games' time kept: %.2f", sum.allGames());
    CHECK(sum.others().size() == 2 && sum.others()[0].key == "game-b", "longest first");
    CHECK(sum.thisGame() == 0, "a game that never flew: %.2f", sum.thisGame());
    // game B saved last: it read game A's save first
    CHECK(about(other.allGames(), sum.allGames()), "a save reads the other games' time: %.2f", other.allGames());
}

void testBrokenFile(const std::string &file) {
    {
        std::ofstream f(pathFromUtf8(file), std::ios::binary);
        f << "{ not json";
    }
    TimeOnSticks t;
    t.configure(file, "game-a", "Game A");
    CHECK(t.allGames() == 0, "a broken file counts from 0: %.2f", t.allGames());
    fs::path aside = pathFromUtf8(file);
    aside.replace_extension(".broken.json");
    CHECK(fs::exists(aside), "the broken file kept aside");
    fly(t, 0, 3);
    t.tick(false, 4);
    TimeOnSticks back;
    back.configure(file, "game-a", "Game A");
    CHECK(about(back.thisGame(), 3), "counting again: %.2f", back.thisGame());
}

}  // namespace

int main() {
    fs::path dir = fs::temp_directory_path() / ("libfpv-sticks-test-" + std::to_string((long long)std::time(nullptr)));
    std::error_code ec;
    fs::remove_all(dir, ec);
    testFormat();
    testCounting(pathToUtf8(dir / "a" / "time_on_sticks.json"));
    fs::create_directories(dir / "b", ec);
    testBrokenFile(pathToUtf8(dir / "b" / "time_on_sticks.json"));
    fs::remove_all(dir, ec);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
