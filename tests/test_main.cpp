// libfpv - headless test suite. Runs in CI on every platform.
//
// Betaflight is a process-wide singleton, so all tests share one process and
// one fpv_global_init; each test resets the world and recreates the drone.
// Timing is FPV_TIMING_MANUAL, so every test is deterministic.
//
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cstddef>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "libfpv.h"
#include "temp_dir.h"
#include "overlay/osd_element_names.h"  // header-only: the overlay's OSD element names

#if defined(_WIN32)
#  include <windows.h>
#else
#  include <dlfcn.h>
#endif

namespace {

int g_failures = 0;
int g_checks = 0;
std::string g_current;

#define CHECK(cond, ...)                                                                      \
    do {                                                                                      \
        g_checks++;                                                                           \
        if (!(cond)) {                                                                        \
            g_failures++;                                                                     \
            std::printf("  FAIL %s:%d: %s -- ", __FILE__, __LINE__, #cond);                   \
            std::printf(__VA_ARGS__);                                                         \
            std::printf("\n");                                                                \
        }                                                                                     \
    } while (0)

void setEnv(const char *name, const char *value);  // "" removes it

// The game uses the kamikaze feature (FPV_INIT_KAMIKAZE): in the kamikaze_*
// tests, and in all of them with LIBFPV_TEST_KAMIKAZE=1.
bool g_kamikaze = false;
uint32_t kamikazeFlag() { return g_kamikaze ? (uint32_t)FPV_INIT_KAMIKAZE : 0u; }

// the overlay's layout warnings (overlay_layout)
std::vector<std::string> g_layoutLogs;
std::string g_exploreDone;  // "overlay explore: done, ..." once it is

void logCb(void *, fpv_log_level level, const char *msg) {
    if (level >= FPV_LOG_WARN || std::getenv("LIBFPV_TEST_VERBOSE")) std::printf("    [libfpv] %s\n", msg);
    if (std::strncmp(msg, "overlay layout:", 15) == 0) g_layoutLogs.push_back(msg);
    if (std::strncmp(msg, "overlay explore: done", 21) == 0) g_exploreDone = msg;
}

struct Rc {
    float ch[FPV_INPUT_CHANNEL_COUNT];
    Rc() {
        for (int i = 0; i < FPV_INPUT_CHANNEL_COUNT; i++) ch[i] = (i == 2 || i >= 4) ? -1.0f : 0.0f;
    }
    void send() { fpv_input_set_channels(ch, FPV_INPUT_CHANNEL_COUNT); }
};

// Simple test world in a given convention. Ground at "up" = 0 and a wall
// `wallDist` metres ahead along +forward (host convention).
struct World {
    std::vector<float> v;
    std::vector<uint32_t> idx;
    void quad(const float a[3], const float b[3], const float c[3], const float d[3]) {
        uint32_t base = (uint32_t)(v.size() / 3);
        for (const float *p : {a, b, c, d}) v.insert(v.end(), p, p + 3);
        uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
        idx.insert(idx.end(), q, q + 6);
    }
    fpv_mesh mesh() const {
        fpv_mesh m{};
        m.positions = v.data();
        m.vertex_count = (uint32_t)(v.size() / 3);
        m.indices = idx.data();
        m.triangle_count = (uint32_t)(idx.size() / 3);
        return m;
    }
};

// Builds axis vectors of the host convention for a fpv_coord_system.
void axisVec(fpv_axis a, float s, float out[3]) {
    out[0] = out[1] = out[2] = 0;
    out[a / 2] = (a % 2) ? -s : s;
}

struct Host {
    fpv_coord_system cs;
    float R[3], U[3], F[3];  // unit host vectors for right/up/forward
    float upm;
    explicit Host(fpv_coord_system c) : cs(c), upm(c.units_per_meter) {
        axisVec(c.right, 1, R);
        axisVec(c.up, 1, U);
        axisVec(c.forward, 1, F);
    }
    // host position from (right, up, forward) metres
    void pos(float r, float u, float f, float out[3]) const {
        for (int i = 0; i < 3; i++) out[i] = (R[i] * r + U[i] * u + F[i] * f) * upm;
    }
    float along(const float v[3], const float axis[3]) const { return (v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2]) / upm; }
    float dir(const float v[3], const float axis[3]) const { return v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2]; }
    float right(const float v[3]) const { return along(v, R); }
    float up(const float v[3]) const { return along(v, U); }
    float fwd(const float v[3]) const { return along(v, F); }
};

World makeLevel(const Host &h, float size, float wallFwd) {
    World w;
    float a[3], b[3], c[3], d[3];
    h.pos(-size, 0, -size, a);
    h.pos(size, 0, -size, b);
    h.pos(size, 0, size, c);
    h.pos(-size, 0, size, d);
    w.quad(a, b, c, d);
    if (wallFwd > 0) {
        // a thin (zero thickness) wall across the forward axis
        h.pos(-50, -1, wallFwd, a);
        h.pos(50, -1, wallFwd, b);
        h.pos(50, 60, wallFwd, c);
        h.pos(-50, 60, wallFwd, d);
        w.quad(a, b, c, d);
    }
    return w;
}

// the bomb on every spawned quad (it is saved per quad): 1 in the kamikaze
// tests, 0 in the others, < 0 = left as the quad has it
int g_bomb = 0;

struct Session {
    fpv_drone *drone = nullptr;
    fpv_frame f{};
    Rc rc;
    Session() { f.struct_size = sizeof(f); }
    void spawn(const float pos[3], const char *preset = nullptr) {
        fpv_drone_desc d;
        fpv_drone_desc_defaults(&d);
        std::memcpy(d.position, pos, sizeof(d.position));
        d.preset = preset ? preset : "freestyler-5";
        fpv_result r = fpv_drone_create(&d, &drone);
        CHECK(r == FPV_OK, "drone_create: %s", fpv_last_error());
        if (r == FPV_OK && g_kamikaze && g_bomb >= 0) fpv_kamikaze_set_installed(g_bomb);
    }
    void run(float seconds, const std::function<void(float t)> &each = nullptr) {
        int n = (int)std::lround(seconds / 0.01f);
        for (int i = 0; i < n; i++) {
            if (each) each(i * 0.01f);
            rc.send();
            fpv_step(0.01f);
            fpv_drone_tick(drone, 0.01f, &f);
        }
    }
    bool armed() const { return (f.flags & FPV_DRONE_ARMED) != 0; }
    void arm() {
        rc.ch[2] = -1;
        rc.ch[4] = -1;
        run(0.3f);
        rc.ch[4] = 1;
        run(0.3f);
    }
    void destroy() {
        if (drone) fpv_drone_delete(drone);
        drone = nullptr;
    }
};

std::string g_dataDir;

bool init(fpv_coord_system cs) {
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_dataDir.c_str();
    cfg.coords = cs;
    cfg.timing = FPV_TIMING_MANUAL;
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | kamikazeFlag();
    cfg.log = logCb;
    fpv_result r = fpv_global_init(&cfg);
    CHECK(r == FPV_OK, "init: %s", fpv_last_error());
    return r == FPV_OK;
}

void loadWorld(const World &w) {
    fpv_mesh m = w.mesh();
    fpv_result r = fpv_static_surfaces_load(&m, 1);
    CHECK(r == FPV_OK, "static load: %s", fpv_last_error());
}

// --- tests ------------------------------------------------------------------------

void testVersionAndErrors() {
    CHECK(fpv_abi_version() == LIBFPV_ABI_VERSION, "abi %u", fpv_abi_version());
    CHECK(std::strcmp(fpv_version_string(), LIBFPV_VERSION_STRING) == 0, "%s", fpv_version_string());
    fpv_drone *d = nullptr;
    CHECK(fpv_drone_create(nullptr, &d) == FPV_ERROR_NOT_INITIALIZED, "create before init must fail");
    CHECK(std::strlen(fpv_last_error()) > 0, "last error set");
    fpv_global_config bad;
    fpv_global_config_defaults(&bad);
    CHECK(fpv_global_init(&bad) == FPV_ERROR_INVALID_ARGUMENT, "missing data_dir must fail");
    bad.data_dir = g_dataDir.c_str();
    bad.coords.up = bad.coords.right;
    CHECK(fpv_global_init(&bad) == FPV_ERROR_INVALID_ARGUMENT, "degenerate axes must fail");
}

void setEnv(const char *name, const char *value) {
#if defined(_WIN32)
    _putenv_s(name, value);  // "" removes it
#else
    if (*value) setenv(name, value, 1); else unsetenv(name);
#endif
}

void testSharedDataDir() {
    char buf[1024];
    setEnv("LIBFPV_DATA_DIR", "");
#if defined(__EMSCRIPTEN__)
    CHECK(fpv_shared_data_dir(buf, sizeof buf) == FPV_ERROR_NOT_FOUND, "no default folder in a browser");
#else
    CHECK(fpv_shared_data_dir(buf, sizeof buf) == FPV_OK, "default: %s", fpv_last_error());
    CHECK(std::strstr(buf, "libfpv") != nullptr, "default folder is named libfpv: %s", buf);
    CHECK(fpv_shared_data_dir(buf, 3) == FPV_ERROR_INVALID_ARGUMENT, "a too small buffer must fail");
#endif
    setEnv("LIBFPV_DATA_DIR", g_dataDir.c_str());
    CHECK(fpv_shared_data_dir(buf, 3) == FPV_ERROR_INVALID_ARGUMENT, "a too small buffer must fail");
    CHECK(fpv_shared_data_dir(buf, sizeof buf) == FPV_OK && g_dataDir == buf, "LIBFPV_DATA_DIR override: %s", buf);
    setEnv("LIBFPV_DATA_DIR", "");
}

void testCameraFov() {
    const float preset = fpv_camera_get_fov();
    CHECK(preset >= 60 && preset <= 150, "preset FOV %.1f", preset);
    CHECK(fpv_camera_set_fov(100) == FPV_OK && fpv_camera_get_fov() == 100, "set 100: %.1f", fpv_camera_get_fov());
    CHECK(fpv_camera_set_fov(200) == FPV_ERROR_INVALID_ARGUMENT && fpv_camera_get_fov() == 100, "200 rejected");
    CHECK(fpv_camera_set_fov(0) == FPV_OK && fpv_camera_get_fov() == preset, "0 back to the preset's");
}

// The Air65 II's camera carries its lens as measured on a pilot's DVR (D64):
// where a direction lands in the picture must match the real camera's, whose
// angle from the axis is r (1 - 0.176 r^2 + 0.0501 r^4), r in units of 0.4081
// picture widths. It must also bend one way only: with k1 or k2 below 0,
// lines bend inwards in the middle and outwards further out (a "moustache"),
// which shows. Only in games that draw the video feed; a chosen field of
// view turns it off, 0 back on.
void testRealLens() {
    fpv_global_terminate();
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_dataDir.c_str();
    cfg.coords = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    cfg.timing = FPV_TIMING_MANUAL;
    cfg.log = logCb;
    for (int feed = 1; feed >= 0; feed--) {
        cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | (feed ? FPV_INIT_VIDEO_FEED : 0);
        CHECK(fpv_global_init(&cfg) == FPV_OK, "init: %s", fpv_last_error());
        loadWorld(makeLevel(Host(cfg.coords), 100, 0));
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, "betafpv-air65-ii");
        s.run(0.1f);
        const fpv_camera c = s.f.camera;
        auto k1 = [&] { s.run(0.02f); return s.f.camera.distortion_k1; };
        auto measured = [&] { return k1() == c.distortion_k1; };  // the generic lens has k1 0.275
        if (!feed) {
            CHECK(std::fabs(c.distortion_k1 - 0.275f) < 1e-3f, "a game with no video feed keeps the generic lens, k1 %.3f", c.distortion_k1);
        } else {
            const float a = c.aspect_hint, corner = 0.5f * std::sqrt(1 + 1 / (a * a));  // picture widths
            const float top = std::tan(c.fov_y_degrees * 3.14159265f / 360) * std::sqrt(1 + a * a);
            float worst = 0;
            for (float r = 0.05f; r <= 0.9f; r += 0.05f) {
                float shown = std::atan(top * r * (1 + c.distortion_k1 * r * r + c.distortion_k2 * r * r * r * r) /
                                        c.distortion_zoom);
                float q = r * corner / 0.4081f;
                worst = std::max(worst, std::fabs(shown - q * (1 - 0.176f * q * q + 0.0501f * q * q * q * q)));
            }
            CHECK(worst < 0.03f, "the lens is %.3f rad off the measured one", worst);
            CHECK(c.distortion_k1 >= 0 && c.distortion_k2 >= 0, "the lens bends both ways: k1 %.4f k2 %.4f",
                  c.distortion_k1, c.distortion_k2);
            const float seen = fpv_camera_get_fov();
            CHECK(seen > 86 && seen < 93, "it shows %.1f degrees up and down (real 89.5)", seen);
            CHECK(fpv_camera_set_fov(seen) == FPV_OK && measured(), "its own FOV keeps it");
            CHECK(fpv_camera_set_fov(100) == FPV_OK && fpv_camera_get_fov() == 100 && !measured(),
                  "a chosen FOV turns it off");
            CHECK(fpv_camera_set_fov(0) == FPV_OK && measured(), "0 turns it back on");
        }
        s.destroy();
        fpv_global_terminate();
    }
    init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));  // as the other tests have it
}

// The chase camera sits chaseDistance behind and chaseHeight above the drone
// (settings.json, the overlay's Camera page), within the sliders' ranges.
void testChaseCamera() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    struct Case {
        const char *what, *json;
        float behind, above;
    } cases[] = {{"defaults", "{}", 1.3f, 0.45f},
                 {"set", "{\"chaseDistance\": 3, \"chaseHeight\": 1, \"chaseFollow\": 20}", 3.0f, 1.0f},
                 {"out of range", "{\"chaseDistance\": -4, \"chaseHeight\": 50, \"chaseFollow\": 0}", 0.5f, 3.0f}};
    for (const Case &c : cases) {
        fpv_global_terminate();
        std::ofstream(std::filesystem::path(g_dataDir) / "settings.json") << c.json;
        if (!init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1))) return;
        loadWorld(makeLevel(h, 100, 0));
        Session s;
        float p[3];
        h.pos(0, 0, 0, p);
        s.spawn(p);
        s.rc.send();
        s.run(1.0f);
        const float *cam = s.f.chase_camera.position, *fwd = s.f.camera.forward;
        float d[3] = {cam[0] - s.f.position[0], cam[1] - s.f.position[1], cam[2] - s.f.position[2]};
        float above = h.up(d), right = h.right(d), ahead = h.fwd(d);
        float behind = std::sqrt(right * right + ahead * ahead);
        // along the FPV camera's heading: negative, the chase camera is behind
        float along = h.dir(fwd, h.R) * right + h.dir(fwd, h.F) * ahead;
        CHECK(std::fabs(behind - c.behind) < 0.05f && along < 0, "%s: %.2f m behind (along %.2f), want %.2f", c.what,
              behind, along, c.behind);
        CHECK(std::fabs(above - c.above) < 0.05f, "%s: %.2f m above, want %.2f", c.what, above, c.above);
        s.destroy();
    }
}

// "Gravity feel" (settings.json, the overlay's Drone tab): each drone has its
// own factor on gravity, at least 1x with cheats off. The global factor of
// older versions goes to every drone.
void testGravityFeel() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    const char *const kOne = "freestyler-5", *const kOther = "betafpv-air65-ii";
    auto load = [&](const char *json) {
        fpv_global_terminate();
        std::ofstream(std::filesystem::path(g_dataDir) / "settings.json") << json;
        if (!init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1))) return false;
        loadWorld(makeLevel(h, 100, 0));
        return true;
    };
    // the acceleration of a disarmed drone let go high up, in 9.81 m/s^2
    auto pull = [&](const Session &s, float dt, float before) { return (before - h.up(s.f.velocity)) / dt / 9.81f; };
    auto fall = [&](const char *preset) {
        Session s;
        float p[3];
        h.pos(0, 60, 0, p);
        s.spawn(p, preset);
        s.run(0.05f);
        float before = h.up(s.f.velocity);
        s.run(0.2f);
        float g = pull(s, 0.2f, before);
        s.destroy();
        return g;
    };
    auto check = [&](const char *what, const char *preset, float want) {
        float g = fall(preset);
        CHECK(std::fabs(g - want) < 0.08f, "%s: %s falls at %.2f g, want %.2f", what, preset, g, want);
    };
    if (!load("{}")) return;
    check("default", kOne, 1.0f);
    if (!load("{\"gravityScales\": {\"freestyler-5\": 1.5}}")) return;
    check("per drone", kOne, 1.5f);
    check("per drone", kOther, 1.0f);
    check("back to it", kOne, 1.5f);
    {
        // switched while it is out
        Session s;
        float p[3];
        h.pos(0, 60, 0, p);
        s.spawn(p, kOther);
        s.run(0.1f);
        CHECK(fpv_drone_set_preset(s.drone, kOne) == FPV_OK, "switch: %s", fpv_last_error());
        s.run(0.05f);
        float before = h.up(s.f.velocity);
        s.run(0.2f);
        float g = pull(s, 0.2f, before);
        CHECK(std::fabs(g - 1.5f) < 0.08f, "switched: falls at %.2f g, want 1.5", g);
        s.destroy();
    }
    if (!load("{\"gravityScales\": {\"freestyler-5\": 0.5, \"betafpv-air65-ii\": 1.5}}")) return;
    check("cheats on", kOne, 0.5f);
    fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
    check("cheats off", kOne, 1.0f);
    check("cheats off", kOther, 1.5f);
    fpv_cheats_set_support(0);
    if (!load("{\"gravityScales\": {\"freestyler-5\": 9, \"betafpv-air65-ii\": \"x\"}}")) return;
    check("out of range", kOne, 2.0f);
    check("not a number", kOther, 1.0f);
    // the global factor of older versions, kept through a save (the spawns
    // above save the selected drone) and a restart
    if (!load("{\"gravityScale\": 1.5}")) return;
    check("global factor", kOne, 1.5f);
    check("global factor", kOther, 1.5f);
    fpv_global_terminate();
    if (!init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1))) return;
    loadWorld(makeLevel(h, 100, 0));
    check("global factor, saved per drone", kOne, 1.5f);
    load("{}");  // the settings outlive a restart: none left for the next test
}

// Embedded (fpv_overlay_set_embedded): the overlay fills the display area,
// for a host that shows it inside its own panel. Off again, it is the
// centred window.
void testOverlayEmbedded() {
    Session s;
    float p[3] = {0, 0, 0};
    s.spawn(p);
    s.run(0.1f);
    // the pixels the overlay's vertices cover: x1, y1, x2, y2
    auto bounds = [](std::array<float, 4> &b) {
        const fpv_draw_data *od = nullptr;
        for (int i = 0; i < 3; i++) od = fpv_overlay_render(0.016f);
        b = {1e9f, 1e9f, -1e9f, -1e9f};
        for (uint32_t l = 0; od && l < od->list_count; l++)
            for (uint32_t v = 0; v < od->lists[l].vertex_count; v++) {
                const float *q = od->lists[l].vertices[v].pos;
                b = {std::min(b[0], q[0]), std::min(b[1], q[1]), std::max(b[2], q[0]), std::max(b[3], q[1])};
            }
        return od != nullptr;
    };
    std::array<float, 4> b;
    fpv_overlay_set_display(1280, 720, 1.0f);
    fpv_overlay_mouse_move(640, 360);  // the drawn cursor inside the window, not where a test left it
    fpv_overlay_set_embedded(1);
    fpv_overlay_set_open(1);
    CHECK(bounds(b), "embedded: renders");
    CHECK(b[0] <= 1 && b[1] <= 1 && b[2] >= 1279 && b[3] >= 719, "embedded: fills the display, %.0f %.0f %.0f %.0f",
          b[0], b[1], b[2], b[3]);
    fpv_overlay_set_open(0);
    fpv_overlay_render(0.016f);
    fpv_overlay_set_embedded(0);
    fpv_overlay_set_open(1);
    CHECK(bounds(b), "window: renders");
    CHECK(b[0] > 100 && b[2] < 1180 && std::fabs((b[0] + b[2]) * 0.5f - 640) < 2,
          "window: centred, narrower than the display, %.0f %.0f %.0f %.0f", b[0], b[1], b[2], b[3]);
    fpv_overlay_set_open(0);
    s.destroy();
}

// Every tab of the overlay, its hints and their boxes fit their windows
// (text wraps) and the display: the overlay logs anything that does not.
// A flight recorded (flyAndRecord, with the replay tests below): its live frames.
struct RecordedFlight {
    std::vector<fpv_frame> frames;
    std::vector<uint32_t> hostData;  // per kept frame
};
RecordedFlight flyAndRecord(Session &s);

static std::string readSettings() {
    std::ifstream in(std::filesystem::path(g_dataDir) / "settings.json");
    return std::string(std::istreambuf_iterator<char>(in), {});
}
static void writeSettings(const std::string &text) {
    std::ofstream(std::filesystem::path(g_dataDir) / "settings.json") << text;
}

static void nextOverlayTab() {
    fpv_input_key(FPV_KEY_LCTRL, 1);
    fpv_input_key(FPV_KEY_PAGE_DOWN, 1);
    fpv_input_key(FPV_KEY_PAGE_DOWN, 0);
    fpv_input_key(FPV_KEY_LCTRL, 0);
    for (int i = 0; i < 4; i++) fpv_overlay_render(0.016f);
}

// Clicks a checkbox of the overlay once (LIBFPV_OVERLAY_FLIP): on the tab
// shown, or on whichever tab has it.
static void flipOverlayCheckbox(const char *label, bool anyTab) {
    fpv_overlay_set_open(0);
    setEnv("LIBFPV_OVERLAY_FLIP", label);
    fpv_overlay_set_open(1);
    setEnv("LIBFPV_OVERLAY_FLIP", "");
    for (int i = 0; i < 3; i++) fpv_overlay_render(0.016f);
    for (int t = 0; anyTab && t < 20; t++) nextOverlayTab();
}

void overlayLayout(uint32_t flags) {
    // the game draws the video feed: the overlay's video feed settings show
    fpv_global_terminate();
    // two flight profiles, one with the longest name: the picker's list, and
    // their rows in the Controls tab
    const std::string original = readSettings();
    writeSettings(R"({"version": 1, "flightProfiles": [{"id": 1, "name": "Default"},
        {"id": 2, "name": "WWWWWWWWWWWWWWWWWWWWWWWWWWWWWWW", "preset": "freestyler-hd-5"}]})");
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_dataDir.c_str();
    cfg.coords = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    cfg.timing = FPV_TIMING_MANUAL;
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | FPV_INIT_VIDEO_FEED | flags;
    cfg.log = logCb;
    CHECK(fpv_global_init(&cfg) == FPV_OK, "init with the video feed: %s", fpv_last_error());
    loadWorld(makeLevel(Host(cfg.coords), 100, 0));
    Session s;
    float p[3] = {0, 0, 0};
    // a recorded flight: the Replay tab's list, and its player below
    flyAndRecord(s);
    s.run(0.5f);
    struct Display {
        float w, h, scale;
    } const displays[] = {{1280, 720, 1.0f}, {1920, 1080, 1.5f}, {1280, 720, 1.5f}, {800, 600, 1.0f}};
    const int hints[] = {FPV_OVERLAY_NOTICE_SIGNAL_LOST, FPV_OVERLAY_NOTICE_ARMING,     FPV_OVERLAY_NOTICE_UPSIDE_DOWN,
                         FPV_OVERLAY_NOTICE_CRASHED,     FPV_OVERLAY_NOTICE_BATTERY_EMPTY, FPV_OVERLAY_NOTICE_PILOT_VIEW,
                         FPV_OVERLAY_NOTICE_NO_RESPAWN,  FPV_OVERLAY_NOTICE_ABANDONED,     FPV_OVERLAY_NOTICE_CONFIGURATOR,
                         FPV_OVERLAY_NOTICE_BOMB_SWITCHES};  // the last one only shows with FPV_INIT_KAMIKAZE
    // a game with cheats (the Fly tab's checkbox; the exploration flips it,
    // so every tab is seen locked and unlocked) and the bomb switches in its
    // radio setup
    fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
    if (flags & FPV_INIT_KAMIKAZE) fpv_kamikaze_set_bomb_switch_setup(1);
    for (const Display &d : displays) {
        g_layoutLogs.clear();
        fpv_overlay_set_display(d.w, d.h, d.scale);
        fpv_overlay_mouse_move(d.w * 0.5f, d.h * 0.5f);
        // the boxes with the overlay closed, one at a time
        fpv_overlay_set_open(0);
        for (int n : hints) {
            fpv_overlay_preview_notice(n);
            for (int i = 0; i < 5; i++) fpv_overlay_render(0.016f);
            for (int i = 0; i < 60; i++) fpv_overlay_render(0.25f);  // it goes
        }
        // every tab in every state of its widgets (the overlay's layout
        // exploration), with every hint at the top of the window; in a
        // window, then filling the display as a game's panel
        for (int embedded = 0; embedded < 2; embedded++) {
            for (int n : hints) fpv_overlay_preview_notice(n);
            fpv_overlay_set_embedded(embedded);
            // embedded, a replay plays: the Replay tab's player
            if (embedded) CHECK(fpv_replay_play(nullptr) == FPV_OK, "a replay for the overlay: %s", fpv_last_error());
            g_exploreDone.clear();
            setEnv("LIBFPV_OVERLAY_EXPLORE", "1");
            fpv_overlay_set_open(1);
            setEnv("LIBFPV_OVERLAY_EXPLORE", "");
            int frames = 0;
            for (; frames < 200000 && g_exploreDone.empty(); frames++) {
                if (frames % 4 == 0) s.run(0.01f);  // the drone goes on (the Fly tab's live state)
                fpv_overlay_render(0.016f);
            }
            std::printf("    %.0fx%.0f at %.2f%s: %s (%d frames)\n", d.w, d.h, d.scale, embedded ? ", embedded" : "",
                        g_exploreDone.c_str(), frames);
            CHECK(!g_exploreDone.empty(), "the exploration ends");
            fpv_replay_stop();
            fpv_overlay_set_open(0);
            fpv_overlay_render(0.016f);
        }
        fpv_overlay_set_embedded(0);
        // the flight profile popups, which the exploration doesn't press
        // (last: they need the Fly tab, wherever the overlay is)
        fpv_cheats_set_enabled(1);
        for (const char *popup : {"New", "Rename", "Delete"}) {
            fpv_overlay_set_open(0);
            fpv_overlay_set_open(1);
            for (int t = 0; t < 14; t++) {
                flipOverlayCheckbox(popup, false);
                for (int i = 0; i < 12; i++) fpv_overlay_render(0.016f);
                nextOverlayTab();
            }
            fpv_input_key(FPV_KEY_ESCAPE, 1);  // Cancel
            fpv_input_key(FPV_KEY_ESCAPE, 0);
            for (int i = 0; i < 4; i++) fpv_overlay_render(0.016f);
        }
        fpv_overlay_set_open(0);
        fpv_overlay_render(0.016f);
        fpv_cheats_set_enabled(0);
        if (&d == &displays[0]) {
            // and with no drone: the tabs that show the drone say so instead
            s.destroy();
            g_exploreDone.clear();
            setEnv("LIBFPV_OVERLAY_EXPLORE", "1");
            fpv_overlay_set_open(1);
            setEnv("LIBFPV_OVERLAY_EXPLORE", "");
            for (int f = 0; f < 200000 && g_exploreDone.empty(); f++) fpv_overlay_render(0.016f);
            std::printf("    %.0fx%.0f at %.2f, no drone: %s\n", d.w, d.h, d.scale, g_exploreDone.c_str());
            CHECK(!g_exploreDone.empty(), "the exploration ends, no drone");
            fpv_overlay_set_open(0);
            fpv_overlay_render(0.016f);
            s.spawn(p);
            s.run(0.5f);
        }
        for (const std::string &l : g_layoutLogs) std::printf("    %s\n", l.c_str());
        CHECK(g_layoutLogs.empty(), "%.0fx%.0f at %.2f: %zu windows do not fit (above)", d.w, d.h, d.scale,
              g_layoutLogs.size());
    }
    s.destroy();
    fpv_cheats_set_enabled(0);
    fpv_cheats_set_support(0);
    if (flags & FPV_INIT_KAMIKAZE) fpv_kamikaze_set_bomb_switch_setup(0);
    fpv_global_terminate();
    writeSettings(original);
    init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));  // as the other tests have it
}
// Without the kamikaze feature (its promotion's tab shows instead), and with it.
void testOverlayLayout() { overlayLayout(g_kamikaze ? FPV_INIT_KAMIKAZE : FPV_INIT_KAMIKAZE_PROMOTE); }

// Host ground at y = 50 (Y up), only through the raycast callback.
static int raycastLedge(void *, const float o[3], const float d[3], float maxDist, fpv_raycast_hit *hit) {
    if (d[1] >= 0 || o[1] < 50) return 0;
    float t = (o[1] - 50) / -d[1];
    if (t > maxDist) return 0;
    *hit = fpv_raycast_hit{};
    hit->distance = t;
    hit->normal[1] = 1;
    return 1;
}

// The same ground through the extended callback.
static int raycastLedgeEx(void *u, const float o[3], const float d[3], float maxDist, fpv_raycast_hit_ex *hit) {
    return raycastLedge(u, o, d, maxDist, &hit->hit);
}

// The host's first fpv_drone_tick can come late (it sets up its camera, the
// game hitches). The sim must already stand the drone on the raycast ground,
// whether the callback was set before or after fpv_drone_create, and through
// fpv_world_set_raycast_callback_ex too (an integration may set that one after it).
void testRaycastGroundAtSpawn() {
    const char *how[] = {"callback set before create", "callback set after create", "_ex callback set after create"};
    for (int c = 0; c < 3; c++) {
        if (c == 0) fpv_world_set_raycast_callback(raycastLedge, nullptr);
        Session s;
        float p[3] = {0, 50, 0};
        s.spawn(p);
        if (c == 1) fpv_world_set_raycast_callback(raycastLedge, nullptr);
        if (c == 2) fpv_world_set_raycast_callback_ex(raycastLedgeEx, nullptr);
        s.rc.send();  // disarmed, not the previous test's sticks
        for (int i = 0; i < 50; i++) fpv_step(0.01f);  // 0.5 s with no tick
        s.run(1.0f);
        CHECK(std::fabs(s.f.position[1] - 50) < 0.1f, "%s: rests at y %.2f", how[c], s.f.position[1]);
        s.destroy();
        fpv_world_set_raycast_callback(nullptr, nullptr);
    }
}

// The ground streams in late (as after a far respawn): the host holds
// the drone on its spawn with fpv_drone_reset every tick, before
// fpv_drone_tick, until its own probe finds the ground. Then it rests there.
static bool g_ledgeLoaded = false;
static int raycastLedgeLate(void *u, const float o[3], const float d[3], float maxDist, fpv_raycast_hit_ex *hit) {
    return g_ledgeLoaded ? raycastLedgeEx(u, o, d, maxDist, hit) : 0;
}

void testRaycastGroundHeldByReset() {
    g_ledgeLoaded = false;
    Session s;
    float p[3] = {0, 50, 0};
    s.spawn(p);
    fpv_world_set_raycast_callback_ex(raycastLedgeLate, nullptr);
    s.rc.send();
    for (int i = 0; i < 50; i++) {
        if (i == 30) g_ledgeLoaded = true;
        fpv_step(0.01f);
        if (i <= 30) fpv_drone_reset(s.drone, p, nullptr);  // held until the ground is there
        fpv_drone_tick(s.drone, 0.01f, &s.f);
    }
    s.run(1.0f);
    CHECK(std::fabs(s.f.position[1] - 50) < 0.1f, "rests on the late ground at y %.2f", s.f.position[1]);
    s.destroy();
    fpv_world_set_raycast_callback(nullptr, nullptr);
    g_ledgeLoaded = false;
}

// Where each of the host's rays started.
static std::vector<std::array<float, 3>> g_rayFrom;
static int raycastLedgeLogged(void *u, const float o[3], const float d[3], float maxDist, fpv_raycast_hit *hit) {
    g_rayFrom.push_back({o[0], o[1], o[2]});
    return raycastLedge(u, o, d, maxDist, hit);
}

// A drone deleted and created again 100 m away: until the server steps the
// new drone, its snapshot is still the old drone's. The first fpv_drone_tick
// must keep the planes cast at the new spot, not cast them at the old one.
void testRaycastGroundAfterRecreate() {
    fpv_world_set_raycast_callback(raycastLedgeLogged, nullptr);
    Session s;
    float a[3] = {0, 50, 0};
    fpv_wind wind;
    fpv_wind_defaults(&wind);
    wind.velocity[0] = 8;
    fpv_wind_set(&wind);  // its rays look for shelter around the drone
    s.spawn(a);
    s.rc.send();
    s.run(0.5f);
    s.destroy();
    g_rayFrom.clear();
    float b[3] = {100, 50, 0};
    s.spawn(b);
    size_t atCreate = g_rayFrom.size();
    // before any step; long enough for the hearing's rays (10 times a
    // second, once the sound is pulled) to be due
    float pulled[2];
    fpv_audio_read(pulled, 1);
    fpv_drone_tick(s.drone, 0.2f, &s.f);
    int stale = 0;
    for (auto &o : g_rayFrom)
        if (o[0] < 50) stale++;  // the wind also looks 25 m to each side of the new spot
    CHECK(atCreate > 0, "fpv_drone_create casts the planes");
    CHECK(stale == 0, "%d of %zu rays start at the old drone", stale, g_rayFrom.size());
    fpv_wind_set(nullptr);
    s.run(1.0f);
    CHECK(std::fabs(s.f.position[0] - 100) < 1 && std::fabs(s.f.position[1] - 50) < 0.1f,
          "rests at the new spot: x %.2f, y %.2f", s.f.position[0], s.f.position[1]);
    s.destroy();
    fpv_world_set_raycast_callback(nullptr, nullptr);
    g_rayFrom.clear();
}

// Ground at y = 50 hit from both sides, as most engines' line tests do
// (a ray from below finds its back). A ray from on the ground hits it at
// distance 0 with no normal, as some games' do (libfpv then takes the
// plane as facing the ray).
static int raycastLedgeTwoSided(void *, const float o[3], const float d[3], float maxDist, fpv_raycast_hit_ex *hx) {
    if (std::fabs(d[1]) < 1e-6f) return 0;
    float t = (50 - o[1]) / d[1];
    if (std::fabs(50 - o[1]) < 1e-4f) t = 0;
    if (t < 0 || t > maxDist) return 0;
    hx->hit = fpv_raycast_hit{};
    hx->hit.distance = t;
    if (t > 0) hx->hit.normal[1] = o[1] >= 50 ? 1.0f : -1.0f;
    return 1;
}

// The host spawns the drone with the frame's bottom on its ground (the
// usual "position = the ground hit"). The planes cast before the first step
// must start where the drone's centre is placed, above it: rays from the
// ground point itself hit it at distance 0 from both sides, and the back
// side becomes a ceiling at the ground that pushes the drone through
// (seen in an integration on libfpv 1.1.5).
void testRaycastGroundTwoSidedAtSpawn() {
    const char *how[] = {"callback set before create", "_ex callback set after create", "reset onto the ground"};
    for (int c = 0; c < 3; c++) {
        if (c == 0) fpv_world_set_raycast_callback_ex(raycastLedgeTwoSided, nullptr);
        Session s;
        float p[3] = {0, 50, 0};
        s.spawn(p);
        if (c >= 1) fpv_world_set_raycast_callback_ex(raycastLedgeTwoSided, nullptr);
        s.rc.send();
        if (c == 2) {
            s.run(0.5f);
            float q[3] = {20, 50, 0};
            fpv_drone_reset(s.drone, q, nullptr);
            p[0] = 20;
        }
        for (int i = 0; i < 50; i++) fpv_step(0.01f);  // 0.5 s with no tick
        s.run(1.0f);
        // its centre above the ground (one-sided, the same drone rests at y 50.045)
        CHECK(s.f.position[1] > 50.02f && s.f.position[1] < 50.1f, "%s: rests at y %.3f", how[c], s.f.position[1]);
        s.destroy();
        fpv_world_set_raycast_callback(nullptr, nullptr);
    }
}

void testArmDisarm() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 100, 0));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(0.5f);
    CHECK(!s.armed(), "starts disarmed");
    CHECK(s.f.arming_disable_flags == 0, "armable right after spawn, got \"%s\"", s.f.arming_disable_text);
    CHECK(s.f.flags & FPV_DRONE_ON_GROUND, "rests on the ground");
    CHECK(std::fabs(h.up(s.f.position)) < 0.08f, "rest height %.3f", h.up(s.f.position));
    s.arm();
    CHECK(s.armed(), "arms on AUX1 (%s)", s.f.arming_disable_text);
    CHECK(s.f.motors[0].rpm > 500, "motors idle when armed: %.0f rpm", s.f.motors[0].rpm);
    s.rc.ch[4] = -1;
    s.run(0.2f);
    CHECK(!s.armed(), "disarms");
    // Arm switch held on while not armable must not arm (Betaflight safety).
    s.rc.ch[2] = 0.5f;
    s.run(0.2f);
    s.rc.ch[4] = 1;
    s.run(0.2f);
    CHECK(!s.armed(), "does not arm with throttle up");
    CHECK(std::strstr(s.f.arming_disable_text, "THROTTLE") != nullptr, "reports THROTTLE: \"%s\"", s.f.arming_disable_text);
    s.destroy();
}

// A pause (a replay, the game's pause menu) still steps Betaflight with a
// disarmed drone on the ground, but the sticks then fly a replay's free
// camera or walk a menu: no stick command and no switch reaches the hidden
// drone. Unpaused, the same sticks open Betaflight's OSD menu (the check
// that the test sees it: Betaflight refuses to arm with "CMS").
void testPausedSticksIgnored() {
    Session s;
    flyAndRecord(s);
    s.run(3.0f);  // it settles
    CHECK(!s.armed() && (s.f.flags & FPV_DRONE_ON_GROUND), "rests disarmed on the ground");
    auto inMenu = [&] { return std::strstr(s.f.arming_disable_text, "CMS") != nullptr; };
    auto menuSticks = [&] {  // throttle middle, yaw left, pitch up
        s.rc.ch[2] = 0;
        s.rc.ch[3] = -1;
        s.rc.ch[1] = 1;
    };
    auto centre = [&] {
        s.rc.ch[0] = s.rc.ch[1] = s.rc.ch[3] = 0;
        s.rc.ch[2] = -1;
    };
    CHECK(!inMenu(), "no menu after the flight (\"%s\")", s.f.arming_disable_text);

    // a replay in the free camera, flown with those sticks
    fpv_replay_options o;
    fpv_replay_options_defaults(&o);
    o.camera = FPV_CAMERA_FREE;
    fpv_replay_set_options(&o);
    CHECK(fpv_replay_play(nullptr) == FPV_OK, "a replay: %s", fpv_last_error());
    fpv_replay_set_paused(1);
    s.run(0.01f);
    fpv_camera c0 = s.f.camera;
    menuSticks();
    s.run(1.5f);
    float side = 0;
    for (int i = 0; i < 3; i++) side += (s.f.camera.position[i] - c0.position[i]) * c0.right[i];
    CHECK(side < -3.0f, "the yaw stick flies the free camera left (%.2f m)", side);
    centre();
    s.run(0.3f);
    fpv_replay_stop();
    o.camera = FPV_CAMERA_FPV;  // the goggles again, for the tests after (a setting)
    fpv_replay_set_options(&o);
    s.run(0.3f);
    CHECK(!(s.f.flags & FPV_DRONE_REPLAY) && !inMenu(), "replayed: the OSD menu stays shut (\"%s\")",
          s.f.arming_disable_text);

    // the game's pause: its menu walked with the sticks, the arm switch flipped
    fpv_set_paused(1);
    menuSticks();
    s.run(1.5f);
    CHECK(!inMenu(), "paused: the OSD menu stays shut (\"%s\")", s.f.arming_disable_text);
    centre();
    s.run(0.3f);
    s.rc.ch[4] = 1;
    s.run(0.5f);
    CHECK(!s.armed(), "paused: the arm switch doesn't arm");
    s.rc.ch[4] = -1;
    s.run(0.3f);
    fpv_set_paused(0);
    s.run(0.3f);
    CHECK(!s.armed() && !inMenu(), "unpaused: disarmed, no menu (\"%s\")", s.f.arming_disable_text);

    // flown: the same sticks open the menu
    menuSticks();
    s.run(1.5f);
    CHECK(inMenu(), "unpaused: the stick command opens the OSD menu (\"%s\")", s.f.arming_disable_text);
    // shut again, Betaflight stays up for the next tests: yaw right opens
    // SAVE/EXIT on its EXIT, roll right picks it
    centre();
    for (int i = 0; i < 3 && inMenu(); i++) {
        for (int c : {3, 0}) {
            s.rc.ch[c] = 1;
            s.run(0.3f);
            s.rc.ch[c] = 0;
            s.run(0.3f);
        }
    }
    CHECK(!inMenu(), "the OSD menu shut again (\"%s\")", s.f.arming_disable_text);
    s.destroy();
}

// Upside down on the ground: it will not arm normally; in turtle mode
// (AUX4) it arms, the props spin backwards and a roll stick flips it over.
// libfpv's crashflip_rate (30) cuts the power once the quad has turned
// over; the Air65 II keeps its firmware's stock 0 (full power while the
// stick is held). Every preset must make it.
void testTurtle() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 100, 0));
    // body up, as a host vector, from the frame's quaternion
    auto bodyUp = [&](const fpv_frame &f) {
        float x = f.rotation[0], y = f.rotation[1], z = f.rotation[2], w = f.rotation[3];
        float u[3] = {2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)};
        return h.dir(u, h.U);
    };
    for (uint32_t i = 0; i < fpv_preset_count(); i++) {
        const char *name = fpv_preset_name(i);
        Session s;
        fpv_drone_desc d;
        fpv_drone_desc_defaults(&d);
        h.pos(0, 0.1f, 0, d.position);
        float flip[4] = {h.F[0], h.F[1], h.F[2], 0};  // 180 degrees about forward
        std::memcpy(d.rotation, flip, sizeof(flip));
        d.preset = name;
        CHECK(fpv_drone_create(&d, &s.drone) == FPV_OK, "drone_create: %s", fpv_last_error());
        s.run(1.0f);
        CHECK(bodyUp(s.f) < -0.8f, "%s rests upside down, up %.2f", name, bodyUp(s.f));
        // A whoop rests on its canopy and two ducts, tilted, and a tune with
        // small_angle = 180 (the Air65's) arms it like that, as on the real
        // quad. Any smaller small_angle must refuse.
        char *o = nullptr;
        fpv_cli_exec("get small_angle", &o);
        bool anyAngle = o && std::strstr(o, "small_angle = 180");
        fpv_free(o);
        if (!anyAngle) {
            s.arm();
            CHECK(!s.armed(), "%s does not arm upside down without turtle", name);
            CHECK(std::strstr(s.f.arming_disable_text, "ANGLE") != nullptr, "reports ANGLE: \"%s\"",
                  s.f.arming_disable_text);
        }
        s.rc.ch[4] = -1;
        s.rc.ch[7] = 1;  // turtle switch
        s.run(0.3f);
        s.arm();
        CHECK(s.armed(), "%s arms in turtle mode (%s)", name, s.f.arming_disable_text);
        CHECK(s.f.flags & FPV_DRONE_TURTLE, "turtle flag set while armed");
        // like a pilot at Betaflight's stock full turtle power: a push,
        // let go as it starts over, and a harder one if it did not go over
        // With libfpv's crashflip_rate (30) Betaflight cuts the power as it
        // turns, so the stick is held until it is over. At full power (the
        // Air65 II's 0), let go once it has tipped about 35 degrees:
        // momentum does the rest.
        char *rateOut = nullptr;
        fpv_cli_exec("get crashflip_rate", &rateOut);
        const bool cutOff = rateOut && !std::strstr(rateOut, "crashflip_rate = 0\n") &&
                            !std::strstr(rateOut, "crashflip_rate = 0\r");
        fpv_free(rateOut);
        const float held[4] = {0.6f, 0.8f, 1.0f, 1.0f}, tapped[4] = {0.5f, 0.75f, 1.0f, 1.0f};
        const float *sticks = cutOff ? held : tapped, letGo = cutOff ? 0.9f : -0.8f;
        float upright = -1, damage = 0, elapsed = 0;
        int tries = 0;
        while (tries < 4 && bodyUp(s.f) < 0.9f) {
            s.rc.ch[0] = sticks[tries++];
            for (int i = 0; i < (cutOff ? 150 : 60) && bodyUp(s.f) <= letGo; i++, elapsed += 0.01f) s.run(0.01f);
            s.rc.ch[0] = 0;
            s.run(0.6f, [&](float t) {
                if (upright < 0 && bodyUp(s.f) > 0.9f) upright = elapsed + t;
            });
            elapsed += 0.6f;
        }
        s.rc.ch[0] = 0;
        s.run(0.5f);
        for (auto &m : s.f.motors) damage = std::max(damage, m.prop_damage);
        std::printf("    %s: upright after %.2f s (%d %s), final up %.2f, prop damage %.2f\n", name, upright, tries,
                    tries == 1 ? "push" : "pushes", bodyUp(s.f), damage);
        CHECK(bodyUp(s.f) > 0.9f, "%s flipped back upright, up %.2f", name, bodyUp(s.f));
        CHECK(damage < 0.3f, "%s props survive the flip, damage %.2f", name, damage);
        // turtle off (with crashflip_rate 30 it re-arms at once, with 0 it
        // disarms); arm again and it flies away
        s.rc.ch[7] = -1;
        s.run(0.3f);
        s.rc.ch[4] = -1;
        s.run(0.3f);
        s.arm();
        CHECK(s.armed(), "%s armed again after turtle off (%s)", name, s.f.arming_disable_text);
        CHECK(!(s.f.flags & FPV_DRONE_TURTLE), "turtle flag cleared");
        s.rc.ch[2] = 0.3f;
        s.run(1.0f);
        CHECK(h.up(s.f.position) > 0.5f, "%s flies away, %.2f m", name, h.up(s.f.position));
        s.destroy();
    }
}

// Disarmed with the turtle switch still on, the sticks must not spin the
// motors. Betaflight keeps its crash flip state through the disarm (for the
// quick re-arm), and its crash flip mixer used to keep mixing the sticks
// into the motors while disarmed, forward, as only an armed quad's motors
// are reversed (betaflight 0029).
void testTurtleDisarmed() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 100, 0));
    Session s;
    fpv_drone_desc d;
    fpv_drone_desc_defaults(&d);
    h.pos(0, 0.1f, 0, d.position);
    float flip[4] = {h.F[0], h.F[1], h.F[2], 0};  // upside down
    std::memcpy(d.rotation, flip, sizeof(flip));
    CHECK(fpv_drone_create(&d, &s.drone) == FPV_OK, "drone_create: %s", fpv_last_error());
    s.run(1.0f);
    s.rc.ch[7] = 1;  // turtle switch
    s.run(0.3f);
    s.arm();
    CHECK(s.armed() && (s.f.flags & FPV_DRONE_TURTLE), "arms in turtle mode (%s)", s.f.arming_disable_text);
    s.rc.ch[0] = 0.5f;  // a short push
    s.run(0.15f);
    s.rc.ch[0] = 0;
    s.rc.ch[4] = -1;  // disarm, the turtle switch stays on
    s.run(1.0f);
    CHECK(!s.armed(), "disarmed");
    CHECK(!(s.f.flags & FPV_DRONE_TURTLE), "turtle flag cleared when disarmed");
    // every stick, both ways, full and half
    const struct {
        int ch;
        float v;
    } sticks[] = {{0, 1}, {0, -1}, {1, 1}, {1, -1}, {3, 1}, {3, -1}, {0, 0.5f}, {1, -0.5f}};
    for (const auto &st : sticks) {
        s.rc.ch[0] = s.rc.ch[1] = s.rc.ch[3] = 0;
        s.rc.ch[st.ch] = st.v;
        float rpm = 0, command = 0;
        s.run(0.5f, [&](float) {
            for (const fpv_motor_state &m : s.f.motors) {
                rpm = std::max(rpm, std::fabs(m.rpm));
                command = std::max(command, std::fabs(m.command));
            }
        });
        CHECK(!s.armed(), "still disarmed");
        CHECK(rpm < 50 && command < 0.01f, "disarmed with turtle on, channel %d at %.1f: motors still (%.0f rpm, command %.2f)",
              st.ch, st.v, rpm, command);
    }
    s.destroy();
}

// Dropped upside down, on its nose or on its side, every preset's FPV camera
// stays further from the ground than its near plane: the canopy (or the
// automatic sphere around the lens) keeps the camera out of the ground.
void testCameraClearance() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 100, 0));
    struct Drop {
        const char *what;
        const float *axis;
        float deg;
    } drops[] = {{"upside down", h.F, 180},  {"upside down, nose down", h.R, 150}, {"on its nose", h.R, 90},
                 {"on its side", h.F, 90},    {"upside down, tail down", h.R, -150}, {"rolled 160", h.F, 160}};
    for (uint32_t i = 0; i < fpv_preset_count(); i++) {
        const char *name = fpv_preset_name(i);
        for (const Drop &dr : drops) {
            Session s;
            fpv_drone_desc d;
            fpv_drone_desc_defaults(&d);
            h.pos(0, 0.3f, 0, d.position);
            float a = dr.deg * 3.14159265f / 360.0f;
            for (int k = 0; k < 3; k++) d.rotation[k] = dr.axis[k] * std::sin(a);
            d.rotation[3] = std::cos(a);
            d.preset = name;
            CHECK(fpv_drone_create(&d, &s.drone) == FPV_OK, "drone_create: %s", fpv_last_error());
            float lowest = 1e9f, nearPlane = 0;
            s.run(2.0f, [&](float t) {
                if (t <= 0) return;
                lowest = std::min(lowest, h.up(s.f.camera.position));
                nearPlane = s.f.camera.near_plane / h.upm;
            });
            CHECK(lowest > nearPlane, "%s dropped %s: camera %.1f mm above the ground, near plane %.1f mm", name,
                  dr.what, lowest * 1000, nearPlane * 1000);
            s.destroy();
        }
    }
}

// An EEPROM from before turtle mode gets the AUX4 switch and the crash flip
// cut-off once, one from before the air mode and OSD switches gets AUX5 and
// AUX6 once; after that the player's own edits stay.
void testEepromUpgrade() {
    namespace fs = std::filesystem;
    auto cli = [](const char *cmd) {
        char *o = nullptr;
        fpv_cli_exec(cmd, &o);
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    auto activate = [](const char *preset) {
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, preset);
        s.run(0.05f);
        s.destroy();
    };
    std::string first = fpv_preset_name(0), other = fpv_preset_name(1);
    activate(first.c_str());
    fs::path marker = fs::path(g_dataDir) / "eeprom";
    for (auto &e : fs::directory_iterator(marker))
        if (e.path().extension() == ".upgrade") fs::remove(e.path());
    // an old EEPROM, with another mode on AUX6
    cli("aux 3 0 0 900 900 0 0\naux 4 0 0 900 900 0 0\naux 5 0 0 900 900 0 0\naux 6 2 5 1700 2100 0 0\n"
        "set crashflip_rate = 0\nset motor_pwm_protocol = PWM\nset dshot_bidir = OFF\nsave");
    activate(other.c_str());
    activate(first.c_str());
    std::string aux = cli("aux");
    CHECK(aux.find("aux 3 35 3 1700 2100") != std::string::npos, "turtle switch added: %s", aux.c_str());
    CHECK(aux.find("aux 4 28 4 1700 2100") != std::string::npos, "air mode switch added: %s", aux.c_str());
    CHECK(aux.find(" 19 5 ") == std::string::npos, "OSD switch not put on a used AUX6: %s", aux.c_str());
    CHECK(cli("get crashflip_rate").find("crashflip_rate = 30") != std::string::npos, "crash flip cut-off set");
    std::string motors = cli("get motor_pwm_protocol\nget dshot_bidir");
    CHECK(motors.find("= DSHOT600") != std::string::npos && motors.find("dshot_bidir = ON") != std::string::npos,
          "PWM from older libfpv: bidirectional DShot600 now: %s", motors.c_str());
    // the player removes them again, and picks PWM
    cli("aux 3 0 0 900 900 0 0\naux 4 0 0 900 900 0 0\nset motor_pwm_protocol = PWM\nsave");
    activate(other.c_str());
    activate(first.c_str());
    aux = cli("aux");
    CHECK(aux.find("aux 3 35 3") == std::string::npos, "removed turtle switch stays removed");
    CHECK(aux.find(" 28 4 ") == std::string::npos, "removed air mode switch stays removed");
    CHECK(cli("get motor_pwm_protocol").find("= PWM") != std::string::npos, "the player's PWM is kept");
    // an EEPROM upgraded for turtle only gets just the new switches
    cli("aux 6 0 0 900 900 0 0\nsave");
    activate(other.c_str());
    for (auto &e : fs::directory_iterator(marker)) {
        if (e.path().extension() != ".upgrade") continue;
        std::ofstream(e.path(), std::ios::binary | std::ios::trunc) << "turtle-2";
    }
    activate(first.c_str());
    aux = cli("aux");
    CHECK(aux.find("aux 3 35 3") == std::string::npos, "turtle not re-added after turtle-2");
    CHECK(aux.find(" 28 4 1700 2100") != std::string::npos, "air mode switch added after turtle-2: %s", aux.c_str());
    CHECK(aux.find(" 19 5 1700 2100") != std::string::npos, "OSD switch added after turtle-2: %s", aux.c_str());
    // the simulated GPS is always on (D22)
    cli("feature -GPS\nsave");
    activate(other.c_str());
    activate(first.c_str());
    std::string features = cli("feature");
    features = features.substr(0, features.find('\n'));
    CHECK(features.find("GPS") != std::string::npos, "GPS feature restored: %s", features.c_str());
}

// A quad whose tune is made for 1S (auto_profile_cell_count) flies it after a
// quad with a bigger pack too; an EEPROM an older libfpv moved to a default
// PID profile gets it back once, and one the player chose stays.
void testPidProfileByCells() {
    namespace fs = std::filesystem;
    auto cli = [](const char *cmd) {
        char *o = nullptr;
        fpv_cli_exec(cmd, &o);
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    auto activate = [](const char *preset) {
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, preset);
        s.run(0.05f);
        s.destroy();
    };
    // the profile in use: `get` reads its value
    auto pRoll = [&cli](const char *value) { return cli("get p_roll").find(std::string("p_roll = ") + value) != std::string::npos; };
    const char *tuned = "betafpv-air65-ii", *other = "freestyler-5";
    fs::path eeprom = fs::path(g_dataDir) / "eeprom" / (std::string(tuned) + ".eeprom");
    fs::path marker = eeprom.string() + ".upgrade";
    auto forget = [&] {
        activate(other);
        fs::remove(eeprom);
        fs::remove(marker);
        fs::remove(eeprom.parent_path() / (std::string(tuned) + ".diff.txt"));
    };
    forget();
    activate(tuned);
    CHECK(pRoll("49"), "new EEPROM after a bigger pack: the 1S tune: %s", cli("get p_roll").c_str());
    activate(other);
    activate(tuned);
    CHECK(pRoll("49"), "back from a bigger pack: still the 1S tune: %s", cli("get p_roll").c_str());

    // as an older libfpv left it
    cli("profile 1\nsave");
    activate(other);
    { std::ofstream(marker, std::ios::binary | std::ios::trunc) << "dshot-bidir-6"; }
    activate(tuned);
    CHECK(pRoll("49"), "an old EEPROM on a default profile gets the tune back: %s", cli("get p_roll").c_str());

    // the player's own choice, made since
    cli("profile 1\nsave");
    activate(other);
    activate(tuned);
    CHECK(!pRoll("49"), "a profile chosen after the repair stays");
    // and one set up before it
    cli("set p_roll = 61\nsave");
    activate(other);
    { std::ofstream(marker, std::ios::binary | std::ios::trunc) << "dshot-bidir-6"; }
    activate(tuned);
    CHECK(pRoll("61"), "a profile the player tuned stays: %s", cli("get p_roll").c_str());
    // later tests fly this quad on libfpv's own configuration
    forget();
}

// The game's default diff goes on top of a new EEPROM, keeping the preset's
// own tune; existing EEPROMs are left alone.
void testDefaultDiff() {
    namespace fs = std::filesystem;
    auto cli = [](const char *cmd) {
        char *o = nullptr;
        fpv_cli_exec(cmd, &o);
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    auto activate = [](const char *preset) {
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, preset);
        s.run(0.05f);
        s.destroy();
    };
    const char *tuned = "betafpv-air65-ii", *other = "freestyler-5";
    activate(other);
    fs::path eeprom = fs::path(g_dataDir) / "eeprom";
    fs::remove(eeprom / (std::string(tuned) + ".eeprom"));
    fs::remove(eeprom / (std::string(tuned) + ".eeprom.upgrade"));
    fpv_set_default_betaflight_diff("# diff all\ndefaults nosave\nset craft_name = GAMECFG\nrateprofile 0\n"
                                    "set roll_srate = 53\nsave\n");
    activate(tuned);
    CHECK(cli("get craft_name").find("= GAMECFG") != std::string::npos, "default diff applied to a new EEPROM");
    CHECK(cli("get roll_srate").find("roll_srate = 53") != std::string::npos, "default diff rates applied");
    CHECK(cli("get gyro_lpf2_static_hz").find("= 600") != std::string::npos, "preset tune kept under the default diff");
    CHECK(cli("aux").find("aux 0 0 0 1700 2100") != std::string::npos, "ARM still on AUX1");
    activate(other);
    CHECK(cli("get craft_name").find("GAMECFG") == std::string::npos, "existing EEPROM left alone");
    fpv_set_default_betaflight_diff(nullptr);
    // later tests fly this quad on libfpv's own configuration
    fs::remove(eeprom / (std::string(tuned) + ".eeprom"));
    fs::remove(eeprom / (std::string(tuned) + ".eeprom.upgrade"));
}

// Each quad's configuration is kept as text next to its EEPROM, for a build
// with another EEPROM layout (docs/VITA.md). One such build's text is
// imported here once, as it is; a real quad's diff as the CLI tab does.
void testDiffTransfer() {
#if defined(__EMSCRIPTEN__)
    // a browser keeps no diffs: its storage is never copied to another build
    return;
#endif
    namespace fs = std::filesystem;
    auto cli = [](const char *cmd) {
        char *o = nullptr;
        fpv_cli_exec(cmd, &o);
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    auto activate = [](const char *preset) {
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, preset);
        s.run(0.05f);
        s.destroy();
    };
    auto read = [](const fs::path &p) {
        std::ifstream in(p, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    auto replace = [](std::string s, const std::string &from, const std::string &to) {
        for (size_t at = s.find(from); at != std::string::npos; at = s.find(from, at + to.size()))
            s.replace(at, from.size(), to);
        return s;
    };
    const char *quad = "betafpv-air65-ii", *other = "freestyler-5";
    const std::string header = "# libfpv quad configuration, EEPROM layout: ";
    fs::path dir = fs::path(g_dataDir) / "eeprom";
    fs::path diff = dir / (std::string(quad) + ".diff.txt");

    // written when the quad is left
    activate(quad);
    cli("set craft_name = DESKTOPCFG\nsave");
    activate(other);
    std::string text = read(diff);
    CHECK(text.rfind(header + "desktop\n", 0) == 0, "diff written with its layout: %.80s", text.c_str());
    CHECK(text.find("set craft_name = DESKTOPCFG") != std::string::npos, "the quad's edits in its diff");

    // one from another layout is replayed as it is, the tune and switches with it
    text = replace(replace(text, header + "desktop", header + "vita"), "DESKTOPCFG", "VITACFG");
    text += "\nset gyro_lpf2_static_hz = 555\n";
    std::ofstream(diff, std::ios::binary | std::ios::trunc) << text;
    activate(quad);
    CHECK(cli("get craft_name").find("= VITACFG") != std::string::npos, "diff from another layout imported");
    CHECK(cli("get gyro_lpf2_static_hz").find("= 555") != std::string::npos, "its tune imported as it is");
    CHECK(cli("aux").find("aux 0 0 0 1700 2100") != std::string::npos, "ARM still on AUX1");
    CHECK(fs::exists(dir / (std::string(quad) + ".eeprom.source")), "the import is remembered");
    // left unchanged, it stays the other build's text: copied back, it is not imported there again
    activate(other);
    CHECK(read(diff).rfind(header + "vita\n", 0) == 0, "an imported diff not rewritten while the quad is unchanged");
    activate(quad);

    // not again: the edits made since stay, and the text becomes this build's
    cli("set craft_name = LOCALEDIT\nsave");
    activate(other);
    text = read(diff);
    CHECK(text.rfind(header + "desktop\n", 0) == 0 && text.find("LOCALEDIT") != std::string::npos,
          "an imported diff is replaced by this build's: %.80s", text.c_str());
    activate(quad);
    CHECK(cli("get craft_name").find("= LOCALEDIT") != std::string::npos, "an imported diff is not imported again");

    // a real quad's diff, put there by the player
    activate(other);
    std::ofstream(diff, std::ios::binary | std::ios::trunc)
        << "# diff all\n\n# version\n# Betaflight / STM32F405 (S405) 4.5.1\n\nset craft_name = REALQUAD\n"
           "aux 0 0 2 1700 2100 0 0\nsave\n";
    activate(quad);
    CHECK(cli("get craft_name").find("= REALQUAD") != std::string::npos, "a real quad's diff imported");
    CHECK(cli("aux").find("aux 0 0 0 1700 2100") != std::string::npos, "its ARM switch moved to AUX1");

    // a data folder copied without its EEPROMs (one from a build with
    // another layout): this build's own text makes the quad
    cli("set craft_name = BAREFOLDER\nset gyro_lpf2_static_hz = 444\nsave");
    activate(other);
    for (const char *ext : {".eeprom", ".eeprom.upgrade", ".eeprom.source"})
        fs::remove(dir / (std::string(quad) + ext));
    CHECK(read(diff).rfind(header + "desktop\n", 0) == 0, "this build's own text kept");
    activate(quad);
    CHECK(cli("get craft_name").find("= BAREFOLDER") != std::string::npos, "own text imported into a new EEPROM");
    CHECK(cli("get gyro_lpf2_static_hz").find("= 444") != std::string::npos, "with the whole configuration");

    // later tests fly this quad on libfpv's own configuration
    activate(other);
    for (const char *ext : {".eeprom", ".eeprom.upgrade", ".eeprom.source", ".diff.txt"})
        fs::remove(dir / (std::string(quad) + ext));
}

// libfpv's first-run setup: a new quad arms at any attitude (small_angle,
// a drone in a game often lands on its side or upside down),
// Betaflight's FPV camera angle (FPV ANGLE MIX mode) follows the uptilt,
// and a camera shown at 3:2 gets the OSD layout made for it.
void testFirstRunSmallAngleCameraAngle() {
    namespace fs = std::filesystem;
    auto activate = [](const char *preset) {
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, preset);
        s.run(0.05f);
        s.destroy();
    };
    const char *fresh = "betafpv-air65-ii", *other = "freestyler-5";
    fs::path eeprom = fs::path(g_dataDir) / "eeprom";
    activate(other);
    for (const char *ext : {".eeprom", ".eeprom.upgrade", ".eeprom.source", ".diff.txt"})
        fs::remove(eeprom / (std::string(fresh) + ext));
    activate(fresh);
    char *o = nullptr;
    CHECK(fpv_cli_exec("get small_angle\nget fpv_mix_degrees\n", &o) == FPV_OK, "get: %s", fpv_last_error());
    std::string got = o ? o : "";
    fpv_free(o);
    CHECK(got.find("small_angle = 180") != std::string::npos, "arms at any attitude: %s", got.c_str());
    size_t mix = got.find("fpv_mix_degrees = ");
    CHECK(mix != std::string::npos && std::atoi(got.c_str() + mix + 18) > 0, "fpv_mix_degrees from the uptilt: %s",
          got.c_str());

    // its camera is NTSC shown at 3:2: the 3:2 layout on 13 rows (shown =
    // 0x800 | row << 5 | column)
    auto pos = [](const char *name) {
        char *out = nullptr;
        fpv_cli_exec((std::string("get ") + name + "\n").c_str(), &out);
        std::string text = out ? out : "";
        fpv_free(out);
        size_t at = text.find(std::string(name) + " = ");
        return at == std::string::npos ? -1 : std::atoi(text.c_str() + at + std::strlen(name) + 3);
    };
    CHECK(pos("osd_tim_2_pos") == (0x800 | 12 << 5 | 23), "timer 2 bottom right: %d", pos("osd_tim_2_pos"));
    CHECK(pos("osd_pilot_name_pos") == (0x800 | 12 << 5 | 10), "pilot name bottom centre: %d",
          pos("osd_pilot_name_pos"));
    CHECK(pos("osd_vbat_pos") == (0x800 | 1 << 5 | 23), "voltage top right: %d", pos("osd_vbat_pos"));
    CHECK(!(pos("osd_compass_bar_pos") & 0x800), "no compass bar on 3:2");
    // custom message 1 is the warhead state: shown only in a kamikaze game
    if (g_kamikaze)
        CHECK(pos("osd_custom_msg0_pos") == (0x800 | 3 << 5 | 10), "warhead state on row 3: %d",
              pos("osd_custom_msg0_pos"));
    else
        CHECK(!(pos("osd_custom_msg0_pos") & 0x800), "custom message 1 hidden: %d", pos("osd_custom_msg0_pos"));
}

void testSecondDroneRejected() {
    Session a;
    float p[3] = {0, 0, 0};
    a.spawn(p);
    fpv_drone *second = nullptr;
    fpv_result r = fpv_drone_create(nullptr, &second);
    CHECK(r == FPV_ERROR_DRONE_EXISTS, "second drone: %s", fpv_result_string(r));
    CHECK(second == nullptr, "no handle for the second drone");
    a.destroy();
    fpv_frame f{};
    f.struct_size = sizeof(f);
    CHECK(fpv_drone_tick(a.drone, 0.01f, &f) == FPV_ERROR_INVALID_ARGUMENT, "deleted handle rejected");
    Session b;
    b.spawn(p);
    CHECK(b.drone != nullptr, "a drone can be created again after delete");
    b.destroy();
}

// Finds the throttle that hovers by bisection in a clean world, then checks
// that this throttle holds altitude.
// Arms in the air at a given throttle, lets the motors settle, then
// teleports back to the start with zero velocity (staying armed). Returns
// the session ready to measure from rest.
void hoverFromRest(Session &s, const Host &h, float thr, const char *preset = nullptr) {
    float p[3];
    h.pos(0, 50, 0, p);  // high up: no ground effect
    s.spawn(p, preset);
    s.rc.ch[5] = 1;  // ANGLE mode (AUX2) keeps it level
    s.arm();
    s.rc.ch[2] = thr;
    s.run(1.0f);
    float rot[4] = {0, 0, 0, 1};
    fpv_drone_reset(s.drone, p, rot);
    s.run(0.01f);
}

// Hover throttle by bisection on the direction of motion from rest.
float findHoverThrottle(const Host &h, const char *preset = nullptr) {
    float lo = -1.0f, hi = 0.2f;
    for (int iter = 0; iter < 14; iter++) {
        float mid = 0.5f * (lo + hi);
        Session s;
        hoverFromRest(s, h, mid, preset);
        float y0 = h.up(s.f.position);
        s.run(1.0f);
        bool rising = h.up(s.f.position) > y0;
        s.destroy();
        (rising ? hi : lo) = mid;
    }
    return 0.5f * (lo + hi);
}

void testHover() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 200, 0));
    float thr = findHoverThrottle(h);
    std::printf("    hover throttle %.4f (stick), %.1f%%\n", thr, (thr + 1) * 50);
    CHECK(thr > -0.9f && thr < 0.2f, "plausible hover throttle %.3f", thr);
    Session s;
    hoverFromRest(s, h, thr);
    CHECK(s.armed(), "armed after reset");
    float y0 = h.up(s.f.position), maxDev = 0;
    s.run(3.0f, [&](float) { maxDev = std::max(maxDev, std::fabs(h.up(s.f.position) - y0)); });
    std::printf("    hover altitude deviation over 3 s: %.2f m\n", maxDev);
    CHECK(maxDev < 1.0f, "hover holds altitude within 1 m, deviation %.2f m", maxDev);
    CHECK(s.armed(), "still armed");
    s.destroy();
}

// Keyboard hover throttle (opt-in setting): no key hovers at a throttle the
// input learns in flight, W climbs, S cuts. Flown with keys only, on quads
// whose hover throttle differs a lot.
void testKeyboardHover() {
    auto setHover = [](bool on) {
        fpv_global_terminate();
        std::ofstream(std::filesystem::path(g_dataDir) / "settings.json") << "{\"keyboardHover\": " << (on ? "true" : "false") << "}";
        init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    };
    setHover(true);
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 200, 0));
    fpv_input_clear_channels();
    for (const char *name : {"freestyler-5", "betafpv-air65-ii", "270Supra"}) {
        Session s;
        float p[3];
        h.pos(0, 0, 0, p);
        s.spawn(p, name);
        auto run = [&](float seconds, const std::function<void()> &each = nullptr) {
            for (int i = 0, n = (int)std::lround(seconds / 0.01f); i < n; i++) {
                fpv_step(0.01f);
                fpv_drone_tick(s.drone, 0.01f, &s.f);
                if (each) each();
            }
        };
        auto press = [](int key, bool down) { fpv_input_key(key, down ? 1 : 0); };
        run(0.5f);
        press(FPV_KEY_ENTER, true);
        run(0.1f);
        press(FPV_KEY_ENTER, false);
        run(1.0f);
        CHECK(s.armed(), "%s: arms from the keyboard (%s)", name, s.f.arming_disable_text);
        CHECK(s.f.flags & FPV_DRONE_ON_GROUND, "%s: no key on the ground does not lift off", name);
        press('W', true);
        run(0.7f);
        press('W', false);
        float top = h.up(s.f.position);
        CHECK(top > 1.0f, "%s: W climbs, %.2f m after 0.7 s", name, top);
        run(5.0f);  // settle and learn
        float y0 = h.up(s.f.position), maxDev = 0;
        run(3.0f, [&] { maxDev = std::max(maxDev, std::fabs(h.up(s.f.position) - y0)); });
        std::printf("    %s: climbed to %.1f m, hovering at %.1f m, deviation over 3 s %.2f m\n", name, top, y0, maxDev);
        CHECK(y0 > 1.0f, "%s: still in the air after releasing W, %.2f m", name, y0);
        CHECK(maxDev < 0.3f, "%s: no key holds altitude within 0.3 m, deviation %.2f m", name, maxDev);
        press('W', true);
        press('S', true);
        y0 = h.up(s.f.position);
        run(1.0f);
        CHECK(std::fabs(h.up(s.f.position) - y0) < 0.3f, "%s: W and S together hover, moved %.2f m", name, h.up(s.f.position) - y0);
        press('W', false);
        run(0.4f);
        press('S', false);
        CHECK(h.up(s.f.position) < y0 - 0.3f, "%s: S cuts the throttle, %.2f m below", name, y0 - h.up(s.f.position));
        // A/D yaw starts slow and grows: the yaw rate after 0.1 s is well
        // below the rate after 0.8 s
        float yaw01 = 0, yaw08 = 0;
        int steps = 0;
        press('D', true);
        run(0.8f, [&] {
            float r = std::fabs(s.f.angular_velocity[1]);
            if (++steps == 10) yaw01 = r;
            yaw08 = r;
        });
        press('D', false);
        std::printf("    %s: yaw rate %.0f deg/s after 0.1 s, %.0f deg/s after 0.8 s\n", name, yaw01 * 57.3f, yaw08 * 57.3f);
        CHECK(yaw08 > 3 * yaw01 && yaw08 > 3.0f, "%s: D yaw grows while held (%.2f -> %.2f rad/s)", name, yaw01, yaw08);
        press(FPV_KEY_ENTER, true);
        run(0.1f);
        press(FPV_KEY_ENTER, false);
        run(0.1f);
        s.destroy();
    }
    setHover(false);
}

void testPunchOut() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.arm();
    s.rc.ch[2] = 1.0f;
    float maxV = 0;
    s.run(2.0f, [&](float) { maxV = std::max(maxV, s.f.speed_kmh); });
    float height = h.up(s.f.position);
    std::printf("    punch-out: %.0f km/h, %.1f m after 2 s\n", maxV, height);
    CHECK(maxV > 60.0f && maxV < 320.0f, "plausible punch-out speed %.0f km/h", maxV);
    CHECK(height > 20.0f, "climbed %.1f m", height);
    s.destroy();
}

// Flight benchmarks against what real quads of each class do. Printed for
// tuning presets; the checks are wide plausibility bands (docs/DECISIONS.md
// D25 lists the reference figures).
struct RealismBand {
    const char *preset;
    float hoverMin, hoverMax;  // throttle stick %
    float chopDropMin;         // m fallen 1 s after cutting throttle from hover (free fall 4.9 m)
    float punchMin, punchMax;  // km/h climbing 1 s into a full-throttle punch from hover
    float punch025Min;         // km/h climbing 0.25 s into it: how quickly the punch builds
    float topMin, topMax;      // km/h level, full throttle, 80 deg tilt
    float coastMax;            // s to slow from 40 to 20 km/h after levelling out at hover throttle
};

void testFlightRealism() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    const RealismBand bands[] = {
        {"freestyler-5", 15, 30, 3.5f, 80, 170, 55, 110, 180, 2.5f},
        // 18 km/h at 0.25 s: the preset trained on December flights gives just under 20 (D63)
        {"betafpv-air65-ii", 20, 45, 3.0f, 40, 110, 18, 45, 85, 1.5f},
        {"nomade-7", 15, 40, 3.5f, 50, 150, 30, 100, 180, 3.5f},
    };
    for (const RealismBand &b : bands) {
        float thr = findHoverThrottle(h, b.preset);
        float hoverPct = (thr + 1) * 50;

        Session s;
        hoverFromRest(s, h, thr, b.preset);
        float y0 = h.up(s.f.position);
        s.rc.ch[2] = -1.0f;
        s.run(1.0f);
        float drop = y0 - h.up(s.f.position);
        s.destroy();

        hoverFromRest(s, h, thr, b.preset);
        s.run(1.0f);  // settle from the teleport: the punch starts from a steady hover
        y0 = h.up(s.f.position);
        s.rc.ch[2] = 1.0f;
        s.run(0.25f);
        float punch025 = h.up(s.f.velocity) * 3.6f;
        s.run(0.75f);
        float punch1 = h.up(s.f.velocity) * 3.6f;
        float climbed = h.up(s.f.position) - y0;
        s.destroy();

        // top speed: ANGLE mode with an 80 degree limit, full forward, full throttle
        char *o = nullptr;
        fpv_cli_exec("set angle_limit = 80\nsave", &o);
        fpv_free(o);
        hoverFromRest(s, h, thr, b.preset);
        s.rc.ch[1] = 1.0f;
        s.rc.ch[2] = 1.0f;
        float top = 0;
        s.run(8.0f, [&](float) {
            float hs = std::sqrt(h.fwd(s.f.velocity) * h.fwd(s.f.velocity) + h.right(s.f.velocity) * h.right(s.f.velocity));
            top = std::max(top, hs * 3.6f);
        });
        // coast: level out at hover throttle from top speed, time to lose half the speed
        s.rc.ch[1] = 0.0f;
        s.rc.ch[2] = thr;
        // and, the "floaty" part, from 40 to 20 km/h
        float v0 = std::fabs(h.fwd(s.f.velocity)), half = -1, at40 = -1, at20 = -1;
        s.run(10.0f, [&](float t) {
            float v = std::fabs(h.fwd(s.f.velocity));
            if (half < 0 && v < 0.5f * v0) half = t;
            if (at40 < 0 && v * 3.6f < 40) at40 = t;
            if (at20 < 0 && v * 3.6f < 20) at20 = t;
        });
        float coast = (at40 >= 0 && at20 >= 0) ? at20 - at40 : -1;
        s.destroy();
        fpv_cli_exec("set angle_limit = 60\nsave", &o);
        fpv_free(o);

        std::printf("    %s: hover %.0f%% stick | chop: %.2f m in 1 s | punch: %.0f km/h at 0.25 s, %.0f km/h and "
                    "%.0f m at 1 s | top %.0f km/h | level-out from %.0f km/h halves in %.2f s, 40 -> 20 km/h in %.2f s\n",
                    b.preset, hoverPct, drop, punch025, punch1, climbed, top, v0 * 3.6f, half, coast);
        CHECK(hoverPct > b.hoverMin && hoverPct < b.hoverMax, "%s hover %.0f%%", b.preset, hoverPct);
        CHECK(drop > b.chopDropMin, "%s chop drop %.2f m", b.preset, drop);
        CHECK(punch1 > b.punchMin && punch1 < b.punchMax, "%s punch %.0f km/h", b.preset, punch1);
        CHECK(punch025 > b.punch025Min, "%s punch builds to %.0f km/h in 0.25 s", b.preset, punch025);
        CHECK(top > b.topMin && top < b.topMax, "%s top speed %.0f km/h", b.preset, top);
        CHECK(half > 0, "%s slows down after levelling out", b.preset);
        CHECK(coast > 0 && coast < b.coastMax, "%s coasts from 40 to 20 km/h in %.2f s", b.preset, coast);
    }
}

// Throttle cut at high speed on the 5 inch, in ACRO with air mode: level at
// about 130 km/h, nose down, and in a power dive (thrust axis pointing down)
// at about 140 km/h. The axial inflow through the props is then past their
// zero-thrust speed: the props must windmill (negative thrust brakes the
// quad) and differential rpm must still turn it, as on a real quad.
void testHighSpeedThrottleCut() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    {
        // the CLI edits the active quad's EEPROM: make it the Freestyler's,
        // from the defaults (an earlier test may have flown it with its tune)
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p);
        s.run(0.05f);
        s.destroy();
    }
    char *o = nullptr;
    fpv_cli_exec("defaults\nset angle_limit = 80\nsave", &o);
    fpv_free(o);
    // a body axis as a host vector: v' = v + 2w (q x v) + 2 q x (q x v)
    auto axis = [&](const fpv_frame &f, const float a[3], float out[3]) {
        const float *q = f.rotation, w = f.rotation[3];
        float t[3] = {2 * (q[1] * a[2] - q[2] * a[1]), 2 * (q[2] * a[0] - q[0] * a[2]), 2 * (q[0] * a[1] - q[1] * a[0])};
        float c[3] = {q[1] * t[2] - q[2] * t[1], q[2] * t[0] - q[0] * t[2], q[0] * t[1] - q[1] * t[0]};
        for (int i = 0; i < 3; i++) out[i] = a[i] + w * t[i] + c[i];
    };
    auto rate = [&](const fpv_frame &f, const float a[3]) {  // rad/s about a body axis
        float b[3];
        axis(f, a, b);
        return h.dir(f.angular_velocity, b);
    };
    auto bodyRate = [&](const fpv_frame &f) {  // deg/s, largest axis
        return std::max({std::fabs(rate(f, h.R)), std::fabs(rate(f, h.U)), std::fabs(rate(f, h.F))}) * 57.3f;
    };
    auto hspeed = [&](const fpv_frame &f) {
        return std::sqrt(h.fwd(f.velocity) * h.fwd(f.velocity) + h.right(f.velocity) * h.right(f.velocity)) * 3.6f;
    };
    auto speed = [&](const fpv_frame &f) { return std::sqrt(hspeed(f) * hspeed(f) + h.up(f.velocity) * h.up(f.velocity) * 12.96f); };
    auto bodyUpY = [&](const fpv_frame &f) {
        float u[3];
        axis(f, h.U, u);
        return h.dir(u, h.U);
    };

    for (bool dive : {false, true}) {
        const char *name = dive ? "power dive" : "level";
        Session s;
        float p[3];
        h.pos(0, dive ? 400 : 120, -250, p);
        s.spawn(p);
        s.rc.ch[5] = 1;  // ANGLE
        s.rc.ch[8] = 1;  // AIR MODE
        s.arm();
        // full forward and full throttle up to 125 km/h, then ACRO (centred
        // sticks hold the attitude, so the nose stays down), held 2.5 s
        s.rc.ch[1] = 1.0f;
        s.rc.ch[2] = 1.0f;
        float tCut = -1;
        for (float t = 0; t < 8.0f && (tCut < 0 || t - tCut < 2.5f); t += 0.01f) {
            if (tCut < 0 && hspeed(s.f) > 125) {
                tCut = t;
                s.rc.ch[5] = -1;
                s.rc.ch[1] = 0.0f;
            }
            if (tCut >= 0) s.rc.ch[2] = hspeed(s.f) > 130 ? 0.3f : 1.0f;
            s.run(0.01f);
        }
        CHECK(tCut >= 0, "%s: reached 125 km/h (top %.0f)", name, hspeed(s.f));
        if (dive) {
            // pitch on over until the thrust axis points down, full throttle
            // down to 140 km/h or for 4 s
            s.rc.ch[2] = 1.0f;
            s.rc.ch[1] = 0.5f;
            for (float t = 0; t < 2.0f && bodyUpY(s.f) > -0.9f; t += 0.01f) s.run(0.01f);
            s.rc.ch[1] = 0.0f;
            for (float t = 0; t < 4.0f && speed(s.f) < 140; t += 0.01f) s.run(0.01f);
        }
        const float v0 = speed(s.f);
        s.rc.ch[2] = -1.0f;
        float drift = 0;  // uncommanded body rate
        s.run(1.0f, [&](float t) {
            if (t > 0.25f) drift = std::max(drift, bodyRate(s.f));  // past the blip of the chop itself
        });
        const float v1 = speed(s.f);
        const float decel = (v0 - v1) / 3.6f / 9.81f;
        // a full stick for 0.25 s, then centred for 0.3 s: mean rate in the
        // commanded direction, and the largest body rate 0.1 s after that
        auto flick = [&](int ch, const float *axisVec, float sign, float &mean, float &after) {
            mean = 0;
            s.rc.ch[ch] = 1.0f;
            s.run(0.25f, [&](float) { mean += sign * rate(s.f, axisVec) * 57.3f / 25; });
            s.rc.ch[ch] = 0.0f;
            s.run(0.3f);
            after = 0;
            s.run(0.1f, [&](float) { after = std::max(after, bodyRate(s.f)); });
        };
        // positive about forward is a right roll, positive about up a left yaw
        float roll, rollAfter, yaw, yawAfter;
        flick(0, h.F, 1, roll, rollAfter);
        flick(3, h.U, -1, yaw, yawAfter);
        std::printf("    %s: throttle cut at %.0f km/h, %.0f km/h 1 s later (%.2f g), uncommanded rates up to %.0f deg/s | "
                    "roll %.0f deg/s, then %.0f deg/s | yaw %.0f deg/s, then %.0f deg/s\n",
                    name, v0, v1, decel, drift, roll, rollAfter, yaw, yawAfter);
        CHECK(s.armed(), "%s: still armed", name);
        CHECK(v0 > (dive ? 135 : 125), "%s: %.0f km/h at the cut", name, v0);
        // without the windmilling props about 1.1 g level and 0.7 g in the dive (D47)
        CHECK(decel > (dive ? 1.2f : 1.6f), "%s: the cut slows the quad, %.2f g", name, decel);
        CHECK(drift < 60, "%s: no large uncommanded rates, %.0f deg/s", name, drift);
        CHECK(roll > 200 && rollAfter < 60, "%s: roll follows the stick, %.0f deg/s, then %.0f deg/s", name, roll, rollAfter);
        CHECK(yaw > 150 && yawAfter < 60, "%s: yaw follows the stick, %.0f deg/s, then %.0f deg/s", name, yaw, yawAfter);
        s.destroy();
    }
    fpv_cli_exec("set angle_limit = 60\nsave", &o);
    fpv_free(o);
}

// The Air65 II against blackbox logs of the real quad flown indoors (an
// Air65 II on its own tune, docs/DECISIONS.md D38): rpm and motor command at
// hover, the idle rpm dynamic idle holds, and the ESC's start from
// standstill on a turtle push.
void testAir65Blackbox() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    const char *q = "betafpv-air65-ii";
    auto avg = [](const fpv_frame &f, float fpv_motor_state::*field) {
        float sum = 0;
        for (const fpv_motor_state &m : f.motors) sum += std::fabs(m.*field) / 4;
        return sum;
    };

    // hover: 27000 rpm at a motor command of 0.35 on a 3.7 V cell, so
    // command x cell voltage 1.3 V
    float thr = findHoverThrottle(h, q);
    Session s;
    hoverFromRest(s, h, thr, q);
    s.run(1.0f);
    float rpm = avg(s.f, &fpv_motor_state::rpm), drive = avg(s.f, &fpv_motor_state::command) * s.f.battery.cell_voltage;
    s.destroy();

    // idle: armed on the ground at zero throttle (logs: 3000-4000 rpm)
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p, q);
    s.arm();
    s.run(1.0f);
    float idle = avg(s.f, &fpv_motor_state::rpm);
    s.destroy();

    // turtle: the ESCs start the stopped motors after about 0.1 s, then
    // spin them up to about 60000 rpm backwards within a few hundredths
    fpv_drone_desc d;
    fpv_drone_desc_defaults(&d);
    h.pos(0, 0.1f, 0, d.position);
    float flip[4] = {h.F[0], h.F[1], h.F[2], 0};
    std::memcpy(d.rotation, flip, sizeof(flip));
    d.preset = q;
    CHECK(fpv_drone_create(&d, &s.drone) == FPV_OK, "drone_create: %s", fpv_last_error());
    s.run(0.5f);
    s.rc.ch[7] = 1;
    s.run(0.3f);
    s.arm();
    s.rc.ch[0] = 1.0f;
    float early = 0, late = 0;
    s.run(0.3f, [&](float t) {
        float r = 0;
        for (const fpv_motor_state &m : s.f.motors) r = std::max(r, std::fabs(m.rpm));
        if (t < 0.06f) early = std::max(early, r);
        late = std::max(late, r);
    });
    s.destroy();

    std::printf("    air65: hover %.0f rpm at %.2f V of drive (real 27000, 1.3) | idle %.0f rpm (real 3000-4000) | "
                "turtle push: %.0f rpm in the first 0.06 s, peak %.0f in 0.3 s\n",
                rpm, drive, idle, early, late);
    CHECK(rpm > 24000 && rpm < 31000, "air65 hover rpm %.0f", rpm);
    CHECK(drive > 1.1f && drive < 1.5f, "air65 hover drive %.2f V", drive);
    CHECK(idle > 2800 && idle < 5500, "air65 idle rpm %.0f", idle);
    CHECK(early < 300, "air65 turtle: the ESC is still starting the motor, %.0f rpm", early);
    CHECK(late > 40000, "air65 turtle: spun up, %.0f rpm", late);
}

// Battery draw and flight time against real quads of each class. A hard
// freestyle pack is flown as a repeating 4 s cycle: 1 s full throttle, 1 s at
// 60 %, 1 s at zero throttle, 1 s hovering, teleported back each cycle. The
// pack is done when the cell voltage at the end of the hover second (what the
// pilot reads on the OSD, averaged over its last half) drops below 3.5 V.
struct BatteryBand {
    const char *preset;
    float hoverAmpMin, hoverAmpMax;  // A at hover, fresh pack
    float fullAmpMin, fullAmpMax;    // A at full throttle, fresh pack
    float packMin, packMax;          // s of hard flying
};

void testBatteryEndurance() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    const BatteryBand bands[] = {
        {"freestyler-5", 3, 8, 60, 130, 100, 240},
        // from 90 s, a cold pack in December (D63), to 165 s, a warm one
        {"betafpv-air65-ii", 1.8f, 3.5f, 12, 22, 90, 165},
        {"nomade-7", 5, 14, 35, 130, 200, 600},
    };
    for (const BatteryBand &b : bands) {
        float thr = findHoverThrottle(h, b.preset);
        Session s;
        hoverFromRest(s, h, thr, b.preset);
        float start[3];
        std::memcpy(start, s.f.position, sizeof start);
        s.run(1.0f);
        float hoverAmp = s.f.battery.current_amp, fresh = s.f.battery.cell_voltage;
        s.rc.ch[2] = 1.0f;
        s.run(1.0f);
        float fullAmp = s.f.battery.current_amp;
        float pack = -1, mahAtLand = 0, cellAt150 = 0;
        for (float t = 0; t < 600 && (pack < 0 || t < 150); t += 4) {
            float rot[4] = {0, 0, 0, 1};
            fpv_drone_reset(s.drone, start, rot);
            s.rc.ch[2] = 1.0f;
            s.run(1.0f);
            s.rc.ch[2] = 0.2f;
            s.run(1.0f);
            s.rc.ch[2] = -1.0f;
            s.run(1.0f);
            s.rc.ch[2] = thr;
            s.run(0.5f);
            float cell = 0;
            s.run(0.5f, [&](float) { cell += s.f.battery.cell_voltage / 50; });
            if (t + 4 <= 150) cellAt150 = cell;
            if (pack < 0 && cell < 3.5f) {
                pack = t + 4;
                mahAtLand = s.f.battery.mah_drawn;
                // here, not after the loop: flown on to 150 s, a pack can go
                // flat and take the electronics with it (dead_battery)
                CHECK(s.armed(), "%s still armed at the end of the pack", b.preset);
            }
        }
        s.destroy();
        std::printf("    %s: fresh %.2f V/cell at hover | hover %.1f A, full throttle %.1f A | hard flying: %.2f V/cell "
                    "at hover after 150 s, lands (3.5 V) after %.0f s with %.0f mAh used\n",
                    b.preset, fresh, hoverAmp, fullAmp, cellAt150, pack, mahAtLand);
        CHECK(hoverAmp > b.hoverAmpMin && hoverAmp < b.hoverAmpMax, "%s hover draw %.1f A", b.preset, hoverAmp);
        CHECK(fullAmp > b.fullAmpMin && fullAmp < b.fullAmpMax, "%s full-throttle draw %.1f A", b.preset, fullAmp);
        CHECK(pack > b.packMin && pack < b.packMax, "%s pack lasts %.0f s of hard flying", b.preset, pack);
    }
}

// A dead pack (D71): the video holds through any sag the electronics survive,
// then the whole quad goes at once; a pack that recovers without the load
// boots Betaflight again, disarmed; a flat one stays dead until Repair.
void testDeadBattery() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    float p[3], rot[4] = {0, 0, 0, 1};
    h.pos(0, 5, 0, p);
    fpv_sim_set_options(FPV_SIM_NO_DAMAGE);  // the falls are not the subject
    for (const char *preset : {"betafpv-air65-ii", "freestyler-5"}) {
        Session s;
        s.spawn(p, preset);
        s.run(0.5f);
        const float offVolts = s.f.battery.cell_count <= 1 ? 1.8f : 4.5f;
        auto dead = [&] { return s.f.video.signal_strength <= 0; };
        auto osdEmpty = [&] {
            for (uint8_t c : s.f.osd_canvas)
                if (c != 0 && c != ' ') return false;
            return true;
        };
        s.arm();
        CHECK(s.armed(), "%s arms on a full pack", preset);
        int cuts = 0, boots = 0, sagging = 0;
        float lowest = 99, firstCut = -1, flown = 0;
        bool flat = false;
        // flown at full throttle, put back every second; armed again after
        // each reboot, until the pack stays dead
        while (flown < 900 && !flat) {
            fpv_drone_reset(s.drone, p, rot);
            s.rc.ch[2] = 1.0f;
            for (int i = 0; i < 100 && !dead(); i++) {
                s.run(0.01f);
                flown += 0.01f;
                if (!dead()) lowest = std::min(lowest, s.f.battery.voltage);
                // where a 1S quad's video used to cut out
                if (!dead() && s.f.battery.cell_voltage > 2.0f && s.f.battery.cell_voltage < 2.9f) sagging++;
            }
            if (!dead()) {
                CHECK(s.armed(), "%s flies on at %.2f V", preset, s.f.battery.voltage);
                if (!s.armed()) break;
                continue;
            }
            if (!cuts++) firstCut = flown;
            CHECK(lowest < offVolts + 0.7f, "%s: power lost near the threshold (lowest %.2f V)", preset, lowest);
            CHECK(!s.armed() && osdEmpty(), "%s: no Betaflight, no OSD without power", preset);
            fpv_drone_reset(s.drone, p, rot);
            // the arm switch stays on, the throttle too
            float wait = 0;
            for (; wait < 5 && dead(); wait += 0.01f) s.run(0.01f);
            if (dead()) {
                flat = true;
                break;
            }
            boots++;
            CHECK(wait > 0.25f, "%s: back after %.2f s", preset, wait);
            s.run(3.0f);
            CHECK(!s.armed(), "%s: rebooted disarmed with the arm switch on", preset);
            s.rc.ch[2] = -1;
            s.rc.ch[4] = -1;
            fpv_drone_reset(s.drone, p, rot);  // upright, wherever it fell
            s.arm();
            CHECK(s.armed(), "%s: arms again after the switch is cycled: %s", preset, s.f.arming_disable_text);
            if (!s.armed()) break;
        }
        std::printf("    %s: first cut after %.0f s, lowest %.2f V before one, %d cuts, %d reboots, at rest %.2f V\n", preset,
                    firstCut, lowest, cuts, boots, s.f.battery.voltage);
        CHECK(sagging > 10, "%s: flies with the video on at 2.0 to 2.9 V a cell (%d ticks)", preset, sagging);
        CHECK(flat, "%s: a flat pack stays dead", preset);
        CHECK(s.f.battery.current_amp < 0.1f, "%s: nothing draws current (%.2f A)", preset, s.f.battery.current_amp);
        s.rc.ch[2] = -1;
        s.rc.ch[4] = -1;
        fpv_drone_repair(s.drone);
        fpv_drone_reset(s.drone, p, rot);
        s.run(0.2f);
        CHECK(!dead(), "%s: Repair brings the video back", preset);
        s.arm();
        CHECK(s.armed(), "%s: and it arms: %s", preset, s.f.arming_disable_text);
        s.destroy();
    }
    fpv_sim_set_options(0);
}

// Zero throttle with air mode: the I-term holds the attitude while the quad
// falls, so a tilted drop from rest drifts only a few degrees. The Freestyler
// runs without air mode first: switching quads must reboot Betaflight so the
// Air65 II gets its own features (air mode on), not the previous quad's.
void testIdleAttitude() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    float p[3];
    h.pos(0, 250, 0, p);
    Session s;
    s.spawn(p, "freestyler-5");
    char *o = nullptr;
    CHECK(fpv_import_betaflight_diff("feature -AIRMODE\n", &o) == FPV_OK, "air mode off: %s", fpv_last_error());  // reboots
    fpv_free(o);
    s.destroy();
    for (const char *name : {"betafpv-air65-ii", "freestyler-5"}) {
        if (std::string(name) == "freestyler-5") {
            s.spawn(p, name);
            CHECK(fpv_import_betaflight_diff("feature AIRMODE\n", &o) == FPV_OK, "air mode on: %s", fpv_last_error());
            fpv_free(o);
            s.destroy();
        }
        s.spawn(p, name);
        s.arm();
        s.rc.ch[2] = 0.0f;  // raise the throttle once: air mode activates
        s.run(0.3f);
        std::printf("    %s drift 3 s after a zero-throttle drop:", name);
        for (float deg : {45.0f, 90.0f, 135.0f}) {
            float half = deg / 57.3f / 2;
            float q[4] = {std::sin(half), 0, 0, std::cos(half)};
            fpv_drone_reset(s.drone, p, q);
            s.rc.ch[2] = -1.0f;
            s.run(3.0f);
            const float *r = s.f.rotation;
            float upY = 1 - 2 * (r[0] * r[0] + r[2] * r[2]);
            float drift = std::fabs(std::acos(std::max(-1.0f, std::min(1.0f, upY))) * 57.3f - deg);
            std::printf(" %.0f deg -> %.1f", deg, drift);
            CHECK(drift < 10.0f, "%s holds %.0f deg at zero throttle, drifted %.1f deg", name, deg, drift);
        }
        std::printf("\n");
        CHECK(s.armed(), "%s still armed", name);
        s.destroy();
    }
}

// Stick directions in every host convention: pitch forward flies forward,
// roll right flies right, yaw right turns clockwise seen from above.
void testAxes(fpv_coords_preset_id preset, float upm, const char *name) {
    Host h(fpv_coords_preset(preset, upm));
    fpv_global_terminate();
    init(h.cs);
    loadWorld(makeLevel(h, 300, 0));

    auto fly = [&](int channel, float value, float seconds) {
        Session s;
        float p[3];
        h.pos(0, 30, 0, p);
        s.spawn(p);
        s.rc.ch[5] = 1;  // ANGLE
        s.arm();
        s.rc.ch[2] = -0.2f;
        s.rc.ch[channel] = value;
        s.run(seconds);
        fpv_frame f = s.f;
        s.destroy();
        return f;
    };
    fpv_frame f = fly(1, 0.5f, 1.5f);  // pitch forward
    CHECK(h.fwd(f.velocity) > 3.0f, "%s: pitch forward -> forward velocity %.2f m/s", name, h.fwd(f.velocity));
    CHECK(h.dir(f.camera.forward, h.F) > 0.3f, "%s: FPV camera looks forward", name);
    f = fly(0, 0.5f, 1.5f);  // roll right
    CHECK(h.right(f.velocity) > 3.0f, "%s: roll right -> rightward velocity %.2f m/s", name, h.right(f.velocity));
    f = fly(3, 0.5f, 0.6f);  // yaw right
    // drone forward axis expressed via the FPV camera forward (uptilt only pitches)
    float fr = h.dir(f.camera.forward, h.R), ff = h.dir(f.camera.forward, h.F);
    CHECK(fr > 0.2f, "%s: yaw right turns the nose right (r=%.2f f=%.2f)", name, fr, ff);
    // the camera basis must be right-handed in the host's own sense
    float u[3], r[3], fw[3];
    std::memcpy(u, f.camera.up, sizeof u);
    std::memcpy(r, f.camera.right, sizeof r);
    std::memcpy(fw, f.camera.forward, sizeof fw);
    CHECK(std::fabs(r[0] * u[0] + r[1] * u[1] + r[2] * u[2]) < 1e-3f, "%s: camera axes orthogonal", name);
}

// Bent propellers (here from fpv_drone_damage_props, as from a crash) are
// new after fpv_drone_replace_props; the battery keeps its charge.
void testReplaceProps() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    Session s;
    float p[3];
    h.pos(0, 3, 0, p);
    s.spawn(p);
    s.arm();
    s.rc.ch[5] = 1;  // ANGLE
    s.rc.ch[2] = 0.0f;
    s.run(2.0f);  // fly a little: the pack is no longer full
    auto damage = [&] {
        float d = 0;
        for (const fpv_motor_state &m : s.f.motors) d = std::max(d, m.prop_damage);
        return d;
    };
    CHECK(fpv_drone_damage_props(s.drone, -1, 0.5f) == FPV_OK, "damage props: %s", fpv_last_error());
    s.run(0.1f);
    const float bent = damage(), mah = s.f.battery.mah_drawn;
    CHECK(bent > 0, "the props are bent (%.2f)", bent);
    CHECK(mah > 0, "the battery was used (%.0f mAh)", mah);
    CHECK(fpv_drone_replace_props(s.drone) == FPV_OK, "replace props: %s", fpv_last_error());
    s.run(0.1f);
    CHECK(damage() == 0, "new props (%.2f)", damage());
    CHECK(s.f.battery.mah_drawn >= mah, "battery kept: %.0f mAh drawn, %.0f before", s.f.battery.mah_drawn, mah);
    s.destroy();
}

void testWallCrash() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 40));
    Session s;
    float p[3];
    h.pos(0, 3, 0, p);
    s.spawn(p);
    s.arm();
    s.rc.ch[2] = -0.3f;
    s.run(0.3f);
    // Teleport the drone just in front of the wall at 30 m/s using the
    // physics: point it at the wall and let it fly level at speed.
    s.rc.ch[1] = 0.0f;
    // Set velocity via reset + fast forward flight: pitch hard forward with high throttle.
    s.rc.ch[5] = 1;      // ANGLE so it stays level
    s.rc.ch[1] = 1.0f;   // full forward
    s.rc.ch[2] = 0.6f;
    int impacts = 0;
    float maxSpeed = 0, maxFwd = -1e9f, impactSpeed = 0;
    s.run(6.0f, [&](float) {
        for (uint32_t i = 0; i < s.f.impact_count; i++) {
            impacts++;
            impactSpeed = std::max(impactSpeed, s.f.impacts[i].speed);
        }
        maxSpeed = std::max(maxSpeed, s.f.speed_kmh / 3.6f);
        // a drone that survives the hit may fly around the wall (100 x 60 m)
        if (std::fabs(h.right(s.f.position)) < 49 && h.up(s.f.position) < 59)
            maxFwd = std::max(maxFwd, h.fwd(s.f.position));
    });
    std::printf("    wall: max speed %.1f m/s, impact speed %.1f m/s, closest %.3f m before the wall\n", maxSpeed,
                impactSpeed, 40.0f - maxFwd);
    CHECK(impacts > 0, "impact reported");
    CHECK(maxFwd < 40.0f, "never passed through the wall (max %.3f)", maxFwd);
    s.destroy();

    // Direct 30 m/s shot: spawn in front of the wall and fire the drone at it
    // with an explicit velocity through a moving platform-free setup.
    World w = makeLevel(h, 300, 40);
    loadWorld(w);
    Session t;
    // on the ground: spawned in the air the quad falls, and Betaflight's
    // ANGLE check kept it from arming, so the full-stick run below was a
    // disarmed accelerometer-trim stick command instead
    h.pos(0, 0, 39.0f, p);
    t.spawn(p);
    // Use reset to align, then let the sim run with injected forward speed by
    // repeatedly flying full forward; check substepping at high speed.
    t.rc.ch[5] = 1;
    t.arm();
    CHECK(t.armed(), "armed in front of the wall: %s", t.f.arming_disable_text);
    t.rc.ch[1] = 1.0f;
    t.rc.ch[2] = 1.0f;
    float maxF = -1e9f;
    t.run(2.0f, [&](float) { maxF = std::max(maxF, h.fwd(t.f.position)); });
    CHECK(maxF < 40.0f, "thin wall holds at full power from 1 m (max %.3f)", maxF);
    t.destroy();
}

// 30 m/s through a thin wall using a moving surface object: the wall flies
// at the resting drone at 30 m/s (relative motion is what matters).
void testThirtyMetersPerSecond() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(0.3f);
    // thin wall, 4 m wide, 3 m tall, zero thickness, in object space at fwd=0
    World wall;
    float a[3], b[3], c[3], d[3];
    h.pos(-2, -0.5f, 0, a);
    h.pos(2, -0.5f, 0, b);
    h.pos(2, 3, 0, c);
    h.pos(-2, 3, 0, d);
    wall.quad(a, b, c, d);
    fpv_mesh m = wall.mesh();
    fpv_transform t{};
    t.rotation[3] = 1;
    h.pos(0, 0, 10, t.position);
    uint32_t id = 0;
    CHECK(fpv_surface_object_create(&m, &t, &id) == FPV_OK, "object create: %s", fpv_last_error());
    // move the wall towards the drone at 30 m/s with 100 Hz updates
    int impacts = 0;
    float minRel = 1e9f;
    for (int i = 0; i < 100; i++) {
        float fwd = 10.0f - 30.0f * 0.01f * (i + 1);
        h.pos(0, 0, fwd, t.position);
        fpv_surface_object_move(id, &t);
        s.rc.send();
        fpv_step(0.01f);
        fpv_drone_tick(s.drone, 0.01f, &s.f);
        impacts += (int)s.f.impact_count;
        minRel = std::min(minRel, h.fwd(s.f.position) - fwd);  // drone must stay in front (< 0 = behind wall)
    }
    std::printf("    30 m/s wall: %d impacts, drone ended %.2f m along forward\n", impacts, h.fwd(s.f.position));
    CHECK(impacts > 0, "impact at 30 m/s reported");
    CHECK(h.fwd(s.f.position) < -5.0f, "the wall carried the drone (pos %.2f)", h.fwd(s.f.position));
    fpv_surface_object_delete(id);
    s.destroy();
}

void testMotorBurnout() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    // A ceiling made of a prop-killing material: the drone takes off, loses
    // its propellers, drops, and the "pilot" keeps the throttle pinned. With
    // broken props (extra friction current, no prop-wash cooling) the
    // windings overheat until a motor burns out.
    fpv_material kill{};
    kill.restitution = 0.1f;
    kill.friction = 0.5f;
    kill.flags = FPV_MATERIAL_KILLS_PROPS;
    CHECK(fpv_material_set(7, &kill) == FPV_OK, "material");
    World w = makeLevel(h, 100, 0);
    float a[3], b[3], c[3], d[3];
    h.pos(-5, 0.6f, -5, a);
    h.pos(5, 0.6f, -5, b);
    h.pos(5, 0.6f, 5, c);
    h.pos(-5, 0.6f, 5, d);
    w.quad(a, b, c, d);
    std::vector<uint8_t> mats(w.idx.size() / 3, 0);
    mats[2] = mats[3] = 7;  // the ceiling quad
    fpv_mesh m = w.mesh();
    m.materials = mats.data();
    CHECK(fpv_static_surfaces_load(&m, 1) == FPV_OK, "load");
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p, "propeater-5");
    s.arm();
    s.rc.ch[2] = 1.0f;
    float maxT = 0;
    bool burned = false, crashed = false, propsBroken = false;
    s.run(240.0f, [&](float) {
        for (auto &mo : s.f.motors) {
            maxT = std::max(maxT, mo.temperature_c);
            if (mo.flags & FPV_MOTOR_BURNED_OUT) burned = true;
            if (mo.flags & FPV_MOTOR_PROP_BROKEN) propsBroken = true;
        }
        if (s.f.flags & FPV_DRONE_CRASHED) crashed = true;
    });
    std::printf("    burnout: props broken=%d, max motor temperature %.0f C, burned=%d\n", propsBroken, maxT, burned);
    CHECK(propsBroken, "prop-killing material breaks the propellers");
    CHECK(crashed, "broken props mark the drone crashed");
    CHECK(burned, "a motor burns out at full throttle on broken props (max %.0f C)", maxT);
    s.rc.ch[2] = -1.0f;
    s.run(0.1f);
    // like a player respawning: repair, then put it back on the ground
    // (it may still be touching the prop-killing ceiling)
    fpv_drone_repair(s.drone);
    fpv_drone_reset(s.drone, p, nullptr);
    s.run(0.1f);
    bool still = false;
    for (auto &mo : s.f.motors)
        if (mo.flags & (FPV_MOTOR_BURNED_OUT | FPV_MOTOR_PROP_BROKEN)) still = true;
    CHECK(!still, "repair restores motors and propellers (flags %u %u %u %u, %.0f C, damage %.2f)", s.f.motors[0].flags,
          s.f.motors[1].flags, s.f.motors[2].flags, s.f.motors[3].flags, s.f.motors[0].temperature_c,
          s.f.motors[0].prop_damage);
    s.destroy();
    fpv_material def{0.2f, 0.6f, 0};
    fpv_material_set(7, &def);
}


void testPresets() {
    uint32_t n = fpv_preset_count();
    CHECK(n >= 5, "built-in presets found: %u", n);
    for (uint32_t i = 0; i < n; i++) {
        const char *name = fpv_preset_name(i);
        CHECK(name && name[0], "preset %u has a name", i);
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, name);
        s.run(0.3f);
        s.arm();
        s.rc.ch[2] = 0.0f;
        s.run(1.0f);
        CHECK(s.armed(), "preset \"%s\" arms (%s)", name, s.f.arming_disable_text);
        CHECK(s.f.position[1] > 1.0f, "preset \"%s\" flies (%.2f m)", name, s.f.position[1]);
        CHECK(s.f.battery.cell_count >= 1, "preset \"%s\" battery", name);
        s.destroy();
    }
    Session s;
    float p[3] = {0, 0, 0};
    fpv_drone_desc d;
    fpv_drone_desc_defaults(&d);
    d.preset = "no such quad";
    CHECK(fpv_drone_create(&d, &s.drone) == FPV_ERROR_NOT_FOUND, "unknown preset rejected");
    (void)p;
}

// Betaflight sets its low-voltage thresholds when it first sees a battery;
// a full 4S pack after a 6S quad must not read as critical.
// Switching quads on the ground: a bigger quad must not start inside the
// ground (the penetration push slid it away, then it fell through).
void testPresetSwitchRest() {
    float p[3] = {0, 0, 0};
    for (const char *to : {"freestyler-5", "propeater-5"}) {
        Session s;
        s.spawn(p, "betafpv-air65-ii");
        s.run(1.0f);
        for (const char *name : {to, "betafpv-air65-ii"}) {
            float before[3];
            std::memcpy(before, s.f.position, sizeof before);
            CHECK(fpv_drone_set_preset(s.drone, name) == FPV_OK, "set preset %s: %s", name, fpv_last_error());
            s.run(2.0f);
            float dx = s.f.position[0] - before[0], dz = s.f.position[2] - before[2];
            float slide = std::sqrt(dx * dx + dz * dz);
            CHECK(slide < 0.05f, "%s stays put after the switch, slid %.2f m", name, slide);
            CHECK(s.f.position[1] > -0.01f, "%s stays on the ground, y %.3f", name, s.f.position[1]);
        }
        s.destroy();
    }
}

// Betaflight restarts, disarmed, for another quad: one spawned after an armed
// drone was deleted, or switched to while armed, takes an import before its
// first step. An armed drone still refuses it.
void testImportAfterArmed() {
    auto tryImport = [] {
        char *o = nullptr;
        fpv_result r = fpv_import_betaflight_diff("set craft_name = AFTER\n", &o);
        fpv_free(o);
        return r;
    };
    const float p[3] = {0, 0, 0};
    for (bool switched : {false, true}) {
        const char *what = switched ? "switched" : "spawned";
        Session s;
        s.spawn(p, "betafpv-air65-ii");
        s.arm();
        CHECK(s.armed(), "%s: armed first (%s)", what, s.f.arming_disable_text);
        CHECK(tryImport() == FPV_ERROR_BUSY, "%s: an armed drone refuses an import", what);
        if (switched) {
            CHECK(fpv_drone_set_preset(s.drone, "freestyler-5") == FPV_OK, "set preset: %s", fpv_last_error());
        } else {
            s.destroy();
            s.spawn(p, "freestyler-5");
        }
        CHECK(tryImport() == FPV_OK, "%s: the new drone takes an import: %s", what, fpv_last_error());
        fpv_drone_tick(s.drone, 0.01f, &s.f);
        CHECK(!s.armed(), "%s: the new drone is not shown armed", what);
        s.destroy();
    }
}

// A drone switched in the air: Betaflight restarts for the new one and
// calibrates for some simulated seconds. The drone must not fly through them:
// it fell about 12 m at once, past the ground of a host that only answers
// raycasts, which casts nothing meanwhile. The same goes for an import that
// restarts Betaflight.
void testPresetSwitchAir() {
    const float tilted[4] = {0.3420f, 0, 0, 0.9397f};  // 40 degrees
    auto change = [](const Session &s, bool import) {
        if (!import) {
            CHECK(fpv_drone_set_preset(s.drone, "freestyler-5") == FPV_OK, "set preset: %s", fpv_last_error());
            return;
        }
        // whichever way air mode was, one of the two is a change
        for (const char *diff : {"feature -AIRMODE\n", "feature AIRMODE\n"}) {
            char *o = nullptr;
            CHECK(fpv_import_betaflight_diff(diff, &o) == FPV_OK, "import: %s", fpv_last_error());
            fpv_free(o);
        }
    };
    for (bool import : {false, true}) {
        const char *what = import ? "import" : "switch";
        Session s;
        const float high[3] = {0, 60, 0}, push[3] = {4, 0, 3};
        s.spawn(high, "betafpv-air65-ii");
        CHECK(fpv_drone_reset(s.drone, high, tilted) == FPV_OK, "reset: %s", fpv_last_error());
        fpv_drone_push(s.drone, push, 1);
        s.run(0.3f);
        const fpv_frame was = s.f;
        change(s, import);
        s.run(0.01f);
        float moved = 0, faster = 0, same = 0;
        for (int i = 0; i < 3; i++) {
            // on along its path (a bigger drone's centre sits a little higher)
            float d = s.f.position[i] - was.position[i] - was.velocity[i] * 0.01f, v = s.f.velocity[i] - was.velocity[i];
            moved += d * d;
            faster += v * v;
        }
        for (int i = 0; i < 4; i++) same += s.f.rotation[i] * was.rotation[i];
        CHECK(std::sqrt(moved) < 0.1f, "%s: jumped %.2f m", what, std::sqrt(moved));
        CHECK(std::sqrt(faster) < 0.4f, "%s: its velocity jumped by %.2f m/s", what, std::sqrt(faster));
        CHECK(std::fabs(same) > 0.999f, "%s: its attitude jumped (%.4f)", what, same);
        // Betaflight is ready, as after a launch (level: it refuses to arm tilted)
        const float level[4] = {0, 0, 0, 1};
        CHECK(fpv_drone_reset(s.drone, high, level) == FPV_OK, "reset: %s", fpv_last_error());
        s.arm();
        CHECK(s.armed(), "%s: arms right after, disable flags 0x%x", what, s.f.arming_disable_flags);
        s.rc.ch[4] = -1;
        s.run(0.1f);
        s.destroy();
        // falling towards ground only the raycasts know
        fpv_world_set_raycast_callback(raycastLedge, nullptr);
        const float above[3] = {0, 58, 0};
        s.spawn(above, "betafpv-air65-ii");
        s.run(0.3f);
        change(s, import);
        float lowest = 1000;
        for (int i = 0; i < 300; i++) {
            s.run(0.01f);
            lowest = std::min(lowest, s.f.position[1]);
        }
        CHECK(lowest > 50 && s.f.position[1] < 50.2f, "%s: lands on the raycast ground, lowest y %.2f, rests at %.2f",
              what, lowest, s.f.position[1]);
        s.destroy();
        fpv_world_set_raycast_callback(nullptr, nullptr);
    }
}

void testPresetSwitchBattery() {
    auto batteryStatus = []() {
        char *out = nullptr;
        fpv_cli_exec("status", &out);
        std::string s = out ? out : "";
        fpv_free(out);
        size_t at = s.find("Voltage:");
        return at == std::string::npos ? s : s.substr(at, s.find('\n', at) - at);
    };
    float p[3] = {0, 0, 0};
    const char *order[] = {"freestyler-5", "vtx-slayer-one-4", "freestyler-5"};
    for (const char *name : order) {
        Session s;
        s.spawn(p, name);
        s.run(1.0f);
        std::string st = batteryStatus();
        char cells[16];
        std::snprintf(cells, sizeof cells, "(%uS battery - OK)", s.f.battery.cell_count);
        CHECK(st.find(cells) != std::string::npos, "%s: full battery is OK: %s", name, st.c_str());
        s.destroy();
    }
    // switched in place, also while armed (Betaflight's own detection only
    // runs disarmed, and could take the previous pack's voltage)
    for (bool armed : {false, true}) {
        Session s;
        s.spawn(p, "freestyler-5");
        s.run(1.0f);
        for (const char *name : {"betafpv-air65-ii", "freestyler-5", "betafpv-air65-ii"}) {
            if (armed) s.arm();
            CHECK(fpv_drone_set_preset(s.drone, name) == FPV_OK, "set preset %s: %s", name, fpv_last_error());
            s.run(1.0f);
            std::string st = batteryStatus();
            char cells[16];
            std::snprintf(cells, sizeof cells, "(%uS battery - OK)", s.f.battery.cell_count);
            CHECK(st.find(cells) != std::string::npos, "%s switched in place%s: full battery is OK: %s", name,
                  armed ? " armed" : "", st.c_str());
        }
        s.destroy();
    }
}

// A saved setting goes live at once, as on a real flight controller after
// "save noreboot" (the overlay's sliders and fpv_cli_exec send that): new
// yaw PIDs apply while armed, and the drone stays armed (no reboot).
void testLiveSave() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 100, 0));
    Session s;
    float p[3];
    h.pos(0, 20, 0, p);
    s.spawn(p);
    s.run(0.5f);
    // the CLI edits the active quad's EEPROM: read it only now, after the spawn
    char *o = nullptr;
    fpv_cli_exec("get p_yaw\nget i_yaw\nget f_yaw\n", &o);
    std::string before = o ? o : "";
    fpv_free(o);
    auto value = [&](const char *name) {
        size_t at = before.find(std::string(name) + " = ");
        return at == std::string::npos ? -1 : std::atoi(before.c_str() + at + std::strlen(name) + 3);
    };
    const int pYaw = value("p_yaw"), iYaw = value("i_yaw"), fYaw = value("f_yaw");
    CHECK(pYaw > 0 && iYaw > 0, "yaw PIDs read: %s", before.c_str());
    s.rc.ch[5] = 1;  // ANGLE
    s.arm();
    CHECK(s.armed(), "armed");
    s.rc.ch[2] = 0.0f;
    s.run(1.0f);
    auto yaw = [&] {  // the largest yaw rate (deg/s) in 0.6 s of full stick
        float most = 0;
        s.rc.ch[3] = 1.0f;
        s.run(0.6f, [&](float) { most = std::max(most, std::fabs(h.dir(s.f.angular_velocity, h.U)) * 57.3f); });
        s.rc.ch[3] = 0.0f;
        s.run(0.5f);
        return most;
    };
    float normal = yaw();
    // PID gains are copied at init (pidInit): without the re-init after the
    // save, the old gains would stay in use until a reboot
    CHECK(fpv_cli_exec("set p_yaw = 0\nset i_yaw = 0\nset f_yaw = 0\nsave\n", &o) == FPV_OK, "yaw PIDs off: %s",
          fpv_last_error());
    fpv_free(o);
    s.run(0.2f);
    CHECK(s.armed(), "still armed after the save");
    float off = yaw();
    std::printf("    yaw at full stick: %.0f deg/s, %.0f deg/s after saving zero yaw PIDs in flight\n", normal, off);
    CHECK(off < 0.3f * normal, "the new PIDs apply at once (%.0f -> %.0f deg/s)", normal, off);
    s.destroy();
    std::string restore = "set p_yaw = " + std::to_string(pYaw) + "\nset i_yaw = " + std::to_string(iYaw) +
                          "\nset f_yaw = " + std::to_string(fYaw) + "\nsave\n";
    fpv_cli_exec(restore.c_str(), &o);
    fpv_free(o);
}

void testCli() {
    char *out = nullptr;
    CHECK(fpv_cli_exec("get motor_pwm_protocol\nget dshot_bidir", &out) == FPV_OK, "cli: %s", fpv_last_error());
    CHECK(out && std::strstr(out, "motor_pwm_protocol = DSHOT600"), "DShot600: %s", out ? out : "(null)");
    CHECK(out && std::strstr(out, "dshot_bidir = ON"), "bidirectional DShot: %s", out ? out : "(null)");
    fpv_free(out);
    CHECK(fpv_cli_exec("bl", &out) == FPV_OK, "refused commands do not fail the call");
    CHECK(out && std::strstr(out, "refused"), "bootloader refused: %s", out ? out : "");
    fpv_free(out);
    CHECK(fpv_cli_exec("set roll_rc_rate = 123\nsave", &out) == FPV_OK, "set+save");
    fpv_free(out);
    CHECK(fpv_cli_exec("get roll_rc_rate", &out) == FPV_OK, "get");
    CHECK(out && std::strstr(out, "123"), "value stored: %s", out ? out : "");
    fpv_free(out);    CHECK(fpv_cli_exec("aux", &out) == FPV_OK, "aux");
    CHECK(out && std::strstr(out, "aux 3 35 3 1700 2100"), "turtle on AUX4 by default: %s", out ? out : "");
    CHECK(out && std::strstr(out, "aux 4 28 4 1700 2100"), "air mode on AUX5 by default: %s", out ? out : "");
    CHECK(out && std::strstr(out, "aux 5 19 5 1700 2100"), "OSD disable on AUX6 by default: %s", out ? out : "");
    fpv_free(out);
    CHECK(fpv_cli_exec("get crashflip_rate", &out) == FPV_OK, "get crashflip_rate");
    CHECK(out && std::strstr(out, "crashflip_rate = 30"), "turtle cut-off on by default: %s", out ? out : "");
    fpv_free(out);
}

// The simulated ESCs on DShot (D48): with bidirectional DShot they report
// their rpm, the RPM filter's notches follow it (debug_mode RPM_FILTER: each
// motor's frequency) and take the motors' noise out of the gyro
// (GYRO_FILTERED, hovering, against rpm_filter_harmonics = 0). Without it
// the ESCs send nothing back and the quad still flies.
void testRpmFilter() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    auto cli = [](const std::string &cmd) {
        char *o = nullptr;
        fpv_cli_exec(cmd.c_str(), &o);
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    const char *q = "freestyler-5";
    std::string other = fpv_preset_name(0);
    if (other == q) other = fpv_preset_name(1);
    // Betaflight reads these at boot: another quad's EEPROM and back reboots it
    auto reboot = [&]() {
        for (const char *preset : {other.c_str(), q}) {
            Session s;
            float p[3] = {0, 0, 0};
            s.spawn(p, preset);
            s.run(0.05f);
            s.destroy();
        }
    };
    float thr = findHoverThrottle(h, q);
    struct Hover {
        float hz[4] = {}, rpm[4] = {};  // mean RPM_FILTER value, mean rpm / 60
        float noise = 0;                // GYRO_FILTERED roll and pitch at the motors' frequency, deg/s
        bool armed = false;
    };
    auto hover = [&]() {
        Hover r;
        Session s;
        hoverFromRest(s, h, thr, q);
        s.run(0.5f);
        // SimITL shakes the gyro at 1, 2 and 3 times each motor's frequency
        // in proportion to the props' damage + 0.05: on straight props that
        // stays under the debug values' whole deg/s at hover. Slightly bent
        // props, as after a few crashes, shake it clearly (after the reset's
        // damage grace). They lift less: hold the height on the throttle.
        CHECK(fpv_drone_damage_props(s.drone, -1, 0.2f) == FPV_OK, "bend the props: %s", fpv_last_error());
        auto holdHeight = [&] { s.rc.ch[2] = std::clamp(thr - 0.2f * h.up(s.f.velocity), -1.0f, 1.0f); };
        s.run(1.0f, [&](float) { holdHeight(); });
        int n = 0;
        bool debugOk = true;
        s.run(2.0f, [&](float) {
            holdHeight();
            int16_t d[8];
            debugOk &= fpv_betaflight_debug(d) == FPV_OK;
            for (int m = 0; m < 4; m++) {
                r.hz[m] += d[m];
                r.rpm[m] += std::fabs(s.f.motors[m].rpm) / 60.0f;
            }
            n++;
        });
        for (int m = 0; m < 4; m++) {
            r.hz[m] /= n;
            r.rpm[m] /= n;
        }
        // The filtered gyro at 1 kHz for 1 s, and its amplitude at the motors'
        // frequency and twice it (3 times is past 500 Hz): the quad's own slow
        // motion (a few Hz) is not what the RPM filter is for.
        const int kSamples = 1000;
        std::vector<float> roll, pitch;
        for (int i = 0; i < kSamples; i++) {
            holdHeight();
            s.rc.send();
            fpv_step(0.001f);
            fpv_drone_tick(s.drone, 0.001f, &s.f);
            int16_t d[8];
            debugOk &= fpv_betaflight_debug(d) == FPV_OK;
            roll.push_back(d[0]);
            pitch.push_back(d[1]);
        }
        const float motorHz = (r.rpm[0] + r.rpm[1] + r.rpm[2] + r.rpm[3]) / 4;
        auto band = [&](const std::vector<float> &x) {  // amplitude within 6 Hz of 1x and 2x motorHz
            double power = 0;
            for (int harmonic = 1; harmonic <= 2; harmonic++)
                for (int f = (int)(harmonic * motorHz) - 6; f <= (int)(harmonic * motorHz) + 6; f++) {
                    double re = 0, im = 0;
                    for (int i = 0; i < kSamples; i++) {
                        re += x[i] * std::cos(2 * M_PI * f * i / kSamples);
                        im += x[i] * std::sin(2 * M_PI * f * i / kSamples);
                    }
                    const double a = 2 * std::sqrt(re * re + im * im) / kSamples;
                    power += a * a;
                }
            return std::sqrt(power);
        };
        r.noise = (float)std::sqrt((band(roll) * band(roll) + band(pitch) * band(pitch)) / 2);
        r.armed = s.armed();
        CHECK(debugOk, "debug values: %s", fpv_last_error());
        s.destroy();
        return r;
    };

    CHECK(cli("dshot_telemetry_info").find("Dshot reads") != std::string::npos, "bidirectional DShot telemetry running");
    cli("set debug_mode = RPM_FILTER\nsave");
    reboot();
    Hover on = hover();
    std::printf("    RPM_FILTER: motor Hz %.0f %.0f %.0f %.0f, simulated rpm/60 %.0f %.0f %.0f %.0f\n", on.hz[0], on.hz[1],
                on.hz[2], on.hz[3], on.rpm[0], on.rpm[1], on.rpm[2], on.rpm[3]);
    for (int m = 0; m < 4; m++)
        CHECK(std::fabs(on.hz[m] - on.rpm[m]) < 0.05f * on.rpm[m] && on.rpm[m] > 100,
              "motor %d: the notches follow its rpm, %.0f Hz against %.0f", m + 1, on.hz[m], on.rpm[m]);

    std::string restore;  // the quad's own values, put back at the end
    for (const char *name : {"rpm_filter_harmonics", "debug_mode", "dshot_bidir"}) {
        std::string got = cli(std::string("get ") + name);
        size_t at = got.find(std::string(name) + " = ");
        if (at != std::string::npos) restore += "set " + got.substr(at, got.find_first_of("\r\n", at) - at) + "\n";
    }
    cli("set debug_mode = GYRO_FILTERED\nsave");
    reboot();
    Hover filtered = hover();
    cli("set rpm_filter_harmonics = 0\nsave");
    reboot();
    Hover unfiltered = hover();
    std::printf("    gyro noise at the motors' frequency, hovering on slightly bent props (filtered roll and pitch): "
                "%.2f deg/s with the RPM filter, %.2f without\n",
                filtered.noise, unfiltered.noise);
    CHECK(unfiltered.noise > 2.0f, "the simulated motors shake the gyro: %.2f deg/s", unfiltered.noise);
    CHECK(filtered.noise < 0.5f * unfiltered.noise, "the RPM filter takes that out: %.2f against %.2f deg/s", filtered.noise,
          unfiltered.noise);

    // no bidirectional DShot: no rpm comes back, and the quad still flies
    cli("set rpm_filter_harmonics = 3\nset dshot_bidir = OFF\nsave");
    reboot();
    std::string info = cli("dshot_telemetry_info");
    CHECK(info.find("Dshot reads") == std::string::npos, "no telemetry without dshot_bidir: %s", info.c_str());
    Hover plain = hover();
    CHECK(plain.armed, "flies on DShot without telemetry");
    // later tests fly this quad with bidirectional DShot and no debug mode
    cli(restore + "save");
    reboot();
}

// The overlay's OSD tab lists every osd_*_pos setting the CLI reports; each
// one this Betaflight build has should have a Configurator name and a group
// (not the raw-name fallback under "Other").
void testOsdElementNames() {
    char *out = nullptr;
    CHECK(fpv_cli_exec("get osd_", &out) == FPV_OK, "get osd_: %s", fpv_last_error());
    std::string text = out ? out : "";
    fpv_free(out);
    int elements = 0;
    size_t at = 0;
    while (at < text.size()) {
        size_t nl = text.find('\n', at);
        std::string line = text.substr(at, nl == std::string::npos ? std::string::npos : nl - at);
        at = nl == std::string::npos ? text.size() : nl + 1;
        size_t eq = line.find(" = ");
        if (eq == std::string::npos) continue;
        std::string name = line.substr(0, eq);
        name.erase(0, name.find_first_not_of(" \t"));
        if (!fpv::isOsdElementSetting(name)) continue;
        elements++;
        if (std::getenv("LIBFPV_TEST_VERBOSE"))
            std::printf("    %-34s %-26s %s\n", name.c_str(), fpv::osdElementLabel(name).c_str(),
                        fpv::osdGroupName(fpv::osdElementGroup(name)));
        CHECK(fpv::findOsdElementName(name) != nullptr, "%s has no name in osd_element_names.h", name.c_str());
        CHECK(fpv::osdElementGroup(name) != fpv::OSD_GROUP_OTHER, "%s is not in a group", name.c_str());
    }
    CHECK(elements >= 60, "the CLI lists %d OSD elements", elements);
    for (const char *must : {"osd_vbat_pos", "osd_custom_msg0_pos", "osd_custom_msg3_pos", "osd_warnings_pos"})
        CHECK(text.find(std::string(must) + " = ") != std::string::npos, "%s in the CLI", must);
    CHECK(fpv::osdElementLabel("osd_custom_msg0_pos", true) == "Bomb status", "custom message 1 is the bomb status");
    CHECK(fpv::osdElementLabel("osd_custom_msg0_pos") == "Custom text 1", "custom message 1");
    CHECK(fpv::osdElementLabel("osd_new_thing_pos") == "New thing", "fallback label");
    // position bits: HD column bit 10, other profiles and the type kept
    int p = fpv::osdPosMoved(0xC000 | 0x1000, 40, 7, fpv::osdProfileFlag(1));
    CHECK(fpv::osdPosColumn(p) == 40 && fpv::osdPosRow(p) == 7 && (p & 0xD800) == 0xD800, "pos 0x%x", p);
}

// Corpus of real-world style `diff all` outputs in tests/diffs/.
void testDiffImport(const std::string &corpusDir) {
    namespace fs = std::filesystem;
    loadWorld(makeLevel(Host(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1)), 100, 0));
    int files = 0;
    std::error_code ec;
    // sorted: directory order differs between platforms (APFS, ext4, Node)
    std::vector<fs::path> corpus;
    for (auto &e : fs::directory_iterator(corpusDir, ec))
        if (e.path().extension() == ".txt") corpus.push_back(e.path());
    std::sort(corpus.begin(), corpus.end());
    for (const fs::path &path : corpus) {
        files++;
        std::string name = path.filename().string();
        FILE *fp = std::fopen(path.string().c_str(), "rb");
        std::string text;
        char buf[4096];
        size_t n;
        while ((n = std::fread(buf, 1, sizeof buf, fp)) > 0) text.append(buf, n);
        std::fclose(fp);
        char *report = nullptr;
        fpv_result r = fpv_import_betaflight_diff(text.c_str(), &report);
        CHECK(r == FPV_OK, "%s: import %s", name.c_str(), fpv_last_error());
        CHECK(report && std::strstr(report, "Applied"), "%s: report", name.c_str());
        if (std::getenv("LIBFPV_TEST_VERBOSE") && report) std::printf("%s\n", report);
        // Renamed settings from older firmware are reported, not fatal.
        const char *rej = report ? std::strstr(report, "Rejected by Betaflight") : nullptr;
        if (rej) std::printf("    %s: %.*s\n", name.c_str(), (int)(std::strchr(rej, '\n') ? std::strchr(rej, '\n') - rej : 40), rej);
        fpv_free(report);

        char *out = nullptr;
        fpv_cli_exec("get motor_pwm_protocol\nget dshot_bidir\naux", &out);
        CHECK(out && std::strstr(out, "= DSHOT600") && std::strstr(out, "dshot_bidir = ON"),
              "%s: DShot600 with bidirectional DShot", name.c_str());
        CHECK(out && std::strstr(out, "aux 0 0 0 1700 2100"), "%s: ARM on AUX1", name.c_str());
        fpv_free(out);

        // and it flies
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p);
        s.run(0.3f);
        s.arm();
        CHECK(s.armed(), "%s: arms after import (%s)", name.c_str(), s.f.arming_disable_text);
        s.rc.ch[2] = 0.0f;
        s.run(1.0f);
        CHECK(s.f.position[1] > 1.0f, "%s: flies after import (%.2f m)", name.c_str(), s.f.position[1]);
        s.destroy();
    }
    CHECK(files >= 3, "diff corpus has %d files", files);
    char *report = nullptr;
    CHECK(fpv_import_betaflight_diff("hello world", &report) != FPV_OK || (report && std::strstr(report, "Rejected")),
          "garbage is not silently accepted");
    fpv_free(report);
}

void testPinned() {
#if defined(__EMSCRIPTEN__)
    // linked statically into the WebAssembly module: nothing can unload it
#elif defined(_WIN32)
    HMODULE h = nullptr;
    CHECK(GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS, (LPCWSTR)(void *)&fpv_global_init, &h), "module");
    // FreeLibrary on a pinned module is a no-op; it must stay loaded.
    FreeLibrary(h);
    FreeLibrary(h);
    HMODULE again = nullptr;
    CHECK(GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                             (LPCWSTR)(void *)&fpv_global_init, &again),
          "libfpv still mapped after FreeLibrary");
#else
    Dl_info info;
    CHECK(dladdr((void *)&fpv_global_init, &info) != 0, "dladdr");
    void *h = dlopen(info.dli_fname, RTLD_NOW | RTLD_NOLOAD);
    CHECK(h != nullptr, "loaded");
    dlclose(h);
    dlclose(h);
    dlclose(h);
    void *again = dlopen(info.dli_fname, RTLD_NOW | RTLD_NOLOAD);
    CHECK(again != nullptr, "libfpv still mapped after dlclose");
    if (again) dlclose(again);
#endif
    CHECK(fpv_abi_version() == LIBFPV_ABI_VERSION, "still callable");
}

void testTerminateReinit() {
    fpv_global_terminate();
    fpv_global_terminate();  // twice is fine
    CHECK(!fpv_is_initialized(), "terminated");
    CHECK(init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1)), "re-init after terminate");
    Session s;
    float p[3] = {0, 0, 0};
    loadWorld(makeLevel(Host(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1)), 100, 0));
    s.spawn(p);
    s.arm();
    CHECK(s.armed(), "arms after re-init (%s)", s.f.arming_disable_text);
    s.destroy();
}

// Steps that cost more than they simulate (a slow core near dense or moving
// collision) must not slow the flight down: the real-time loop merges them
// and keeps the simulated clock on the wall clock. Each step here is made
// 1.5 ms dear (LIBFPV_DEBUG_STEP_COST_US): one step at a time, the clock
// would keep only two thirds of real time.
void testRealTimeOverrun() {
#if defined(__EMSCRIPTEN__)
    // the browser steps from the host's frames, on no thread of its own: no
    // real-time loop to check
    return;
#else
    fpv_global_terminate();
    setEnv("LIBFPV_DEBUG_STEP_COST_US", "1500");
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_dataDir.c_str();
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | kamikazeFlag();
    cfg.log = logCb;
    CHECK(fpv_global_init(&cfg) == FPV_OK, "threaded init: %s", fpv_last_error());
    setEnv("LIBFPV_DEBUG_STEP_COST_US", "");  // read once, at the thread's start
    loadWorld(makeLevel(Host(cfg.coords), 100, 0));
    fpv_drone *d = nullptr;
    CHECK(fpv_drone_create(nullptr, &d) == FPV_OK, "create");
    fpv_frame f{};
    f.struct_size = sizeof(f);
    float ch[8] = {0, 0, -1, 0, -1, -1, -1, -1};
    auto tick = [&] {
        fpv_input_set_channels(ch, 8);
        fpv_drone_tick(d, 0.016f, &f);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    };
    // the first boot and the loop's first measurements first
    for (auto w = std::chrono::steady_clock::now(); std::chrono::steady_clock::now() - w < std::chrono::milliseconds(500);)
        tick();
    double sim0 = f.sim_time;
    auto w0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - w0 < std::chrono::seconds(2)) tick();
    double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
    double ratio = (f.sim_time - sim0) / wall;
    std::printf("  1.5 ms steps: simulated %.2f s in %.2f s (%.0f %%)\n", f.sim_time - sim0, wall, ratio * 100);
    // a busy machine may hold the thread now and then; one step at a time
    // gave 67 %
    CHECK(ratio > 0.9, "real time kept with overrunning steps: %.0f %%", ratio * 100);
    fpv_drone_delete(d);
    fpv_global_terminate();
#endif
}

void testThreadedMode() {
    fpv_global_terminate();
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_dataDir.c_str();
    // real device input (SDL) and the Configurator server, as in a game
    cfg.flags = kamikazeFlag();
    cfg.configurator_port = 5799;
    cfg.log = logCb;
    CHECK(fpv_global_init(&cfg) == FPV_OK, "threaded init: %s", fpv_last_error());
    fpv_input_status ist{};
    ist.struct_size = sizeof(ist);
    CHECK(fpv_input_get_status(&ist) == FPV_OK, "input status");
    Host h(cfg.coords);
    loadWorld(makeLevel(h, 100, 0));
    fpv_drone *d = nullptr;
    CHECK(fpv_drone_create(nullptr, &d) == FPV_OK, "create");
    fpv_frame f{};
    f.struct_size = sizeof(f);
    float ch[8] = {0, 0, -1, 0, -1, -1, -1, -1};
    // warm up disarmed before measuring: a fresh data folder's first boot
    // (and, on the web, the catch-up after it) must not count as pacing
    for (auto w0 = std::chrono::steady_clock::now();
         std::chrono::steady_clock::now() - w0 < std::chrono::milliseconds(300);) {
        fpv_input_set_channels(ch, 8);
        fpv_drone_tick(d, 0.016f, &f);
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
    auto t0 = std::chrono::steady_clock::now();
    double simStart = -1;
    while (std::chrono::steady_clock::now() - t0 < std::chrono::milliseconds(1500)) {
        double el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        ch[4] = el > 0.3 ? 1.0f : -1.0f;
        ch[2] = el > 0.8 ? 0.0f : -1.0f;
        fpv_input_set_channels(ch, 8);
        fpv_drone_tick(d, 0.016f, &f);
        if (simStart < 0) simStart = f.sim_time;
        std::this_thread::sleep_for(std::chrono::milliseconds(16));
    }
    double simElapsed = f.sim_time - simStart;
    std::printf("    threaded: %.3f s simulated in 1.5 s wall\n", simElapsed);
    CHECK(simElapsed > 1.3 && simElapsed < 1.6, "real-time pacing (%.3f s)", simElapsed);
    CHECK(f.flags & FPV_DRONE_ARMED, "armed in threaded mode (%s)", f.arming_disable_text);
    CHECK(f.position[1] > 0.5f, "flying in threaded mode (%.2f)", f.position[1]);
    // auto-pause: stop ticking, sim time must stop advancing
    double before = f.sim_time;
    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
    fpv_drone_tick(d, 0.016f, &f);
    std::printf("    auto-pause: %.3f s advanced while the host did not tick for 1.2 s\n", f.sim_time - before);
    CHECK(f.sim_time - before < 0.7, "auto-paused when the host stopped ticking");
    fpv_drone_delete(d);
    fpv_global_terminate();
}

// --- wind ------------------------------------------------------------------------

void setWind(const Host &h, float right, float fwd, uint32_t flags = 0, float turbulence = -1) {
    fpv_wind w;
    fpv_wind_defaults(&w);
    w.turbulence = turbulence;
    for (int i = 0; i < 3; i++) w.velocity[i] = (h.R[i] * right + h.F[i] * fwd) * h.upm;
    w.flags = flags;
    CHECK(fpv_wind_set(&w) == FPV_OK, "wind_set: %s", fpv_last_error());
}

// Mean and peak of the air's speed at the drone over `seconds`, and its mean
// along a host axis (up by default).
void windAtDrone(Session &s, const Host &h, float seconds, float &mean, float &peak, float *meanAlong = nullptr,
                 const float *axis = nullptr) {
    double sum = 0, sumUp = 0;
    int n = 0;
    peak = 0;
    s.run(seconds, [&](float) {
        float l = std::sqrt(s.f.wind[0] * s.f.wind[0] + s.f.wind[1] * s.f.wind[1] + s.f.wind[2] * s.f.wind[2]) / h.upm;
        sum += l;
        sumUp += h.dir(s.f.wind, axis ? axis : h.U) / h.upm;
        peak = std::max(peak, l);
        n++;
    });
    mean = n ? (float)(sum / n) : 0;
    if (meanAlong) *meanAlong = n ? (float)(sumUp / n) : 0;
}

// A hovering quad in angle mode with centred sticks drifts with the wind:
// still air keeps it in place, 8 m/s carries it downwind, gusting.
void testWindDrift() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    fpv_global_terminate();  // earlier tests may have left another convention
    init(h.cs);
    loadWorld(makeLevel(h, 300, 0));
    float thr = findHoverThrottle(h);
    Session s;
    hoverFromRest(s, h, thr);
    float x0 = h.right(s.f.position);
    s.run(3.0f);
    float still = std::fabs(h.right(s.f.position) - x0);
    float wx = h.dir(s.f.wind, h.R) / h.upm;
    CHECK(std::fabs(wx) < 1e-4f, "no wind by default, %.4f m/s", wx);

    setWind(h, 8, 0);
    float p[3];
    h.pos(0, 50, 0, p);
    float rot[4] = {0, 0, 0, 1};
    fpv_drone_reset(s.drone, p, rot);
    s.run(0.01f);
    x0 = h.right(s.f.position);
    double gust = 0, gust2 = 0;
    int n = 0;
    s.run(4.0f, [&](float) {
        float v = h.dir(s.f.wind, h.R) / h.upm;
        gust += v;
        gust2 += v * v;
        n++;
    });
    float mean = (float)(gust / n), sd = (float)std::sqrt(std::max(0.0, gust2 / n - (gust / n) * (gust / n)));
    float drift = h.right(s.f.position) - x0;
    std::printf("    still air drift %.2f m; 8 m/s at 10 m: %.1f m/s at 50 m (sd %.2f), drifted %.1f m in 4 s\n", still,
                mean, sd, drift);
    CHECK(still < 1.0f, "still air: no drift, %.2f m", still);
    CHECK(mean > 8.5f && mean < 17.0f, "more wind at 50 m than at 10 m (about 11.7 m/s, gusting), %.1f m/s", mean);
    CHECK(sd > 0.4f && sd < 4.0f, "gusts, sd %.2f m/s", sd);
    CHECK(drift > 4.0f, "carried downwind, %.1f m", drift);
    CHECK(s.armed(), "still flying");
    fpv_wind_set(nullptr);
    s.destroy();
}

// Behind a 60 m wall (upwind of the drone) the wind is mostly held off;
// far from it, in the open, it is not. Without gusts, so the mean wind is
// what is measured. Indoors (the host's flag) there is none. In Z-up
// left-handed centimetres, for the conversions.
void testWindShelter() {
    Host h(fpv_coords_preset(FPV_COORDS_Z_UP_LEFT_HANDED, 100));
    fpv_global_terminate();
    init(h.cs);
    loadWorld(makeLevel(h, 300, 40));  // the wall across forward = 40
    setWind(h, 0, -8, 0, 0);           // blowing from beyond the wall towards the drone, no gusts
    float p[3], open, lee, peak, openAlong, leeAlong, back[3];
    for (int i = 0; i < 3; i++) back[i] = -h.F[i];  // the way the wind blows
    Session s;
    h.pos(0, 0, -150, p);
    s.spawn(p);
    s.run(1.0f);
    windAtDrone(s, h, 1.0f, open, peak, &openAlong, back);
    s.destroy();
    h.pos(0, 0, 30, p);  // 10 m behind the wall
    s.spawn(p);
    s.run(1.0f);
    windAtDrone(s, h, 1.0f, lee, peak, &leeAlong, back);
    setWind(h, 0, -8, FPV_WIND_ENCLOSED, 0);
    s.run(0.5f);
    float inside;
    windAtDrone(s, h, 1.0f, inside, peak);
    std::printf("    on the ground: open %.2f m/s (%.2f mean along), 10 m behind the wall %.2f m/s (%.2f), "
                "enclosed %.2f m/s\n",
                open, openAlong, lee, leeAlong, inside);
    CHECK(openAlong > 1.5f, "wind in the open, %.2f m/s", openAlong);
    CHECK(std::fabs(leeAlong) < 0.2f * openAlong, "the wall holds the wind off, %.2f vs %.2f m/s", leeAlong, openAlong);
    CHECK(inside < 0.05f, "no weather indoors, %.2f m/s", inside);
    fpv_wind_set(nullptr);
    s.destroy();
}

// A rotor hovering above the drone blows it down; a blast pushes it away
// for a moment; neither lasts after the source is gone.
void testWindSources() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    fpv_global_terminate();
    init(h.cs);
    loadWorld(makeLevel(h, 300, 0));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(0.5f);
    fpv_wind_source src{};
    h.pos(0, 8, 0, src.position);
    for (int i = 0; i < 3; i++) src.direction[i] = -h.U[i];
    src.speed = 10 * h.upm;
    src.radius = 5 * h.upm;
    src.type = FPV_WIND_SOURCE_ROTOR;
    CHECK(fpv_wind_set_sources(&src, 1) == FPV_OK, "set_sources: %s", fpv_last_error());
    // on the ground under it: the wake lands here and turns outwards
    float ground, peak, groundUp;
    windAtDrone(s, h, 0.5f, ground, peak, &groundUp);
    // in the column, 4 m below the disc
    float rot[4] = {0, 0, 0, 1};
    h.pos(0, 4, 0, p);
    fpv_drone_reset(s.drone, p, rot);
    float wash, up;
    windAtDrone(s, h, 0.3f, wash, peak, &up);
    // beside the rotor, on the ground: the wake spreads outwards
    h.pos(9, 0, 0, p);
    fpv_drone_reset(s.drone, p, rot);
    float out, outPeak;
    s.run(0.2f);
    windAtDrone(s, h, 0.5f, out, outPeak);
    float outward = h.dir(s.f.wind, h.R) / h.upm;
    fpv_wind_set_sources(nullptr, 0);
    s.run(0.05f);  // the simulation takes the change at its next step
    float after;
    windAtDrone(s, h, 0.3f, after, peak);
    h.pos(15, 0, 0, p);
    fpv_wind_add_blast(p, 3 * h.upm);  // 15 m from the drone (at right 0)
    h.pos(0, 0, 0, p);
    fpv_drone_reset(s.drone, p, rot);
    float blast, blastPeak;
    windAtDrone(s, h, 1.5f, blast, blastPeak);
    float calm;
    windAtDrone(s, h, 0.5f, calm, peak);
    std::printf("    downwash 4 m under the rotor %.1f m/s (%.1f down), on the ground under it %.1f down, beside it "
                "%.1f m/s (%.1f outwards); blast peak %.1f m/s, then %.2f\n",
                wash, -up, -groundUp, out, outward, blastPeak, calm);
    CHECK(-up > 6.0f, "downwash 4 m under a 10 m/s rotor (turning towards the ground), %.1f m/s down", -up);
    CHECK(std::fabs(groundUp) < 0.5f * -up, "turns at the ground, %.1f m/s down", -groundUp);
    CHECK(outward > 2.0f, "the wake spreads out along the ground, %.1f m/s", outward);
    CHECK(after < 0.05f, "gone with the source, %.2f m/s", after);
    CHECK(blastPeak > 3.0f && blastPeak < 40.0f, "a blast 15 m away gusts, %.1f m/s", blastPeak);
    CHECK(calm < 0.05f, "and passes, %.2f m/s", calm);
    s.destroy();
}

// GPS OSD elements, read off the OSD grid: home distance and arrow, heading,
// speed, distance flown, altitude and vario, with Betaflight's home (where it armed)
// and with the host's (fpv_gps_set_home). North is the host's forward axis.
void testGps() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    fpv_global_terminate();  // earlier tests may have left another convention
    init(h.cs);
    loadWorld(makeLevel(h, 300, 0));
    Session s;
    // the element at row `row` (column 1): its first character and its
    // number ("12.5" for altitude and vario), -1 when there is none
    auto cell = [&](int row) { return s.f.osd[row * FPV_OSD_COLS + 1]; };
    auto number = [&](int row) {
        std::string digits;
        for (int x = 1; x < 12; x++) {
            uint8_t c = s.f.osd[row * FPV_OSD_COLS + x];
            if ((c >= '0' && c <= '9') || (c == '.' && !digits.empty())) digits += (char)c;
            else if (!digits.empty()) break;
        }
        return digits.empty() ? -1.0f : (float)std::atof(digits.c_str());
    };
    // Betaflight's 16 arrows (SYM_ARROW_SOUTH = 0x60 onwards) as a bearing
    // relative to the nose: 0 = ahead, 4 = right, 8 = behind
    auto arrow = [&](int row) { return (24 - (cell(row) - 0x60)) % 16; };
    auto arrowFor = [](float relDeg) { return (int)std::lround(std::fmod(relDeg + 720.0f, 360.0f) / 22.5f) % 16; };
    auto arrowNear = [](int a, int b) { int d = std::abs(a - b) % 16; return std::min(d, 16 - d) <= 1; };
    // arms and waits out Betaflight's ARMED splash, which hides the elements.
    // The second before arming lets Betaflight's attitude settle after a
    // reset, so the angle check does not block the arming.
    auto armAndShow = [&] {
        s.rc.ch[4] = -1;
        s.run(1.0f);
        s.arm();
        s.run(1.8f);
    };

    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);  // first: each preset has its own Betaflight configuration
    auto osdPos = [](int x, int y) { return (x & 31) | ((y & 31) << 5) | (1 << 11); };
    std::string cmd;
    const char *elements[] = {"home_dist", "home_dir", "nheading", "altitude", "gps_speed", "flight_dist", "nvario"};
    for (int i = 0; i < 7; i++) cmd += "set osd_" + std::string(elements[i]) + "_pos = " + std::to_string(osdPos(1, 3 + i)) + "\n";
    char *out = nullptr;
    CHECK(fpv_cli_exec((cmd + "save").c_str(), &out) == FPV_OK, "osd setup: %s", fpv_last_error());
    fpv_free(out);

    armAndShow();
    CHECK(s.armed(), "armed");
    CHECK(number(3) == 0, "home distance %g m at the arming point", number(3));

    // 30 m east, 40 m north, 10 m up of the arming point, facing north.
    // Wait a second: the OSD redraws at 12 Hz, but the virtual GPS reports
    // at 10 Hz and Betaflight's home distance follows its fixes.
    h.pos(30, 10, 40, p);
    fpv_drone_reset(s.drone, p, nullptr);
    s.run(1.0f);
    std::printf("    Betaflight home: %g m, arrow %d, heading %g\n", number(3), arrow(4), number(5));
    CHECK(std::fabs(number(3) - 50) <= 1, "home distance %g m, expected 50", number(3));
    CHECK(arrowNear(arrow(4), arrowFor(216.9f)), "home arrow %d, expected south-west (%d)", arrow(4), arrowFor(216.9f));
    CHECK(number(5) == 0 || number(5) == 359, "heading %g facing north (host forward)", number(5));

    // host home 100 m north of the origin; turn to face east
    h.pos(0, 0, 100, p);
    CHECK(fpv_gps_set_home(p) == FPV_OK, "set home: %s", fpv_last_error());
    float east[4] = {0, -0.70710678f, 0, 0.70710678f};  // -90 deg about +Y: -Z (forward) turns to +X (right)
    h.pos(30, 10, 40, p);
    fpv_drone_reset(s.drone, p, east);
    s.run(1.0f);
    std::printf("    host home: %g m, arrow %d, heading %g\n", number(3), arrow(4), number(5));
    CHECK(std::fabs(number(3) - 67) <= 1, "home distance %g m, expected 67", number(3));
    CHECK(std::fabs(number(5) - 90) <= 1, "heading %g facing east (host right)", number(5));
    // home is at 333 deg, 243 deg from the nose
    CHECK(arrowNear(arrow(4), arrowFor(333.4f - 90.0f)), "home arrow %d, expected %d", arrow(4), arrowFor(243.4f));

    // re-arming keeps the host's home. Land level first: Betaflight will not
    // arm a quad still tumbling down from 10 m (ANGLE, RUNAWAY).
    h.pos(30, 0, 40, p);
    fpv_drone_reset(s.drone, p, east);
    armAndShow();
    CHECK(s.armed() && std::fabs(number(3) - 67) <= 1, "home distance %g m after re-arming", number(3));

    // speed and distance flown, in ANGLE mode with the nose down
    h.pos(0, 30, 0, p);
    fpv_drone_reset(s.drone, p, nullptr);
    s.rc.ch[5] = 1;
    s.rc.ch[2] = -0.2f;
    s.rc.ch[1] = 0.5f;
    // like altitude below, a reading must match the speed of the last second
    float worst = 0, kmh = 0;
    std::vector<float> speeds;
    s.run(3.0f, [&](float t) {
        kmh = std::sqrt(s.f.velocity[0] * s.f.velocity[0] + s.f.velocity[2] * s.f.velocity[2]) * 3.6f;
        speeds.push_back(kmh);
        if (t <= 2.0f) return;  // after the speed-up
        float gap = 1e9f;
        for (size_t i = speeds.size() > 100 ? speeds.size() - 100 : 0; i < speeds.size(); i++)
            gap = std::min(gap, std::fabs(number(7) - speeds[i]));
        worst = std::max(worst, gap);
    });
    std::printf("    speed: OSD %g km/h, drone %.0f km/h (worst gap %.1f); flown %g m\n", number(7), kmh, worst, number(8));
    CHECK(kmh > 20 && worst < 0.1f * kmh + 2, "OSD speed within %.1f km/h of %.0f", worst, kmh);
    CHECK(number(8) > 10, "distance flown %g m", number(8));

    // altitude and vario in a climb. Betaflight filters both, so a reading
    // must match the truth of the last second.
    h.pos(0, 5, 0, p);
    fpv_drone_reset(s.drone, p, nullptr);
    s.rc.ch[2] = 0.2f;
    std::vector<std::pair<float, float>> truth;  // altitude, climb rate
    int altBad = 0, varioBad = 0, checked = 0;
    s.run(3.0f, [&](float t) {
        truth.push_back({h.up(s.f.position), h.dir(s.f.velocity, h.U) / h.upm});
        if (t < 1.0f) return;  // the jump from the previous position settles
        float alt = number(6), vario = number(9);
        bool altOk = false, varioOk = false;
        for (size_t i = truth.size() > 100 ? truth.size() - 100 : 0; i < truth.size(); i++) {
            altOk |= std::fabs(alt - truth[i].first) < 1.5f;
            varioOk |= std::fabs(vario - truth[i].second) < 0.1f * truth[i].second + 1.5f;
        }
        altBad += !altOk;
        varioBad += !varioOk && t >= 2.0f;  // the vario's own 1 Hz filter lags the speed-up
        checked++;
    });
    float vz = truth.back().second;
    std::printf("    climb: %.1f m/s, OSD altitude %g m (true %.1f), vario %g m/s; %d/%d altitude and %d/%d vario "
                "readings off\n", vz, number(6), truth.back().first, number(9), altBad, checked, varioBad, checked);
    CHECK(vz > 5 && cell(9) == 0x75, "climbing %.1f m/s, vario arrow up (%02x)", vz, cell(9));
    CHECK(altBad == 0, "%d altitude readings off", altBad);
    CHECK(varioBad == 0, "%d vario readings off", varioBad);

    // back to Betaflight's home: the next arming point
    CHECK(fpv_gps_set_home(nullptr) == FPV_OK, "clear home");
    s.rc.ch[1] = 0;  // pitch from the speed run: with air mode it lifts the quad off at idle
    s.rc.ch[2] = -1;
    s.rc.ch[5] = -1;
    // disarm before the teleport: armed in air mode at idle on the ground,
    // the I-term from the climb can tip the quad over in the few
    // milliseconds the disarm takes to arrive (one RC packet, like ELRS)
    s.rc.ch[4] = -1;
    s.run(0.1f);
    h.pos(-20, 0, 0, p);
    fpv_drone_reset(s.drone, p, nullptr);
    armAndShow();
    CHECK(number(3) >= 0 && number(3) <= 1, "home distance %g m at the new arming point", number(3));
    s.destroy();
}

// Resting on a floor the host reports through the raycast callback, as two
// stacked planes (as in a game where a carpet object lies 1 cm under the
// room's floor, each hit by some of the rays): the quad must not turn by itself.
struct LayeredFloor {
    float heights[2];
    int split;  // 0: one plane; 1: by ray direction
};
static int layeredFloorCast(void *user, const float o[3], const float d[3], float maxD, fpv_raycast_hit *hit) {
    const LayeredFloor &f = *(const LayeredFloor *)user;
    if (d[1] > -1e-4f) return 0;
    int which = f.split ? (d[0] * d[2] > 0 ? 1 : 0) : 0;
    float t = (f.heights[which] - o[1]) / d[1];
    if (t < 0 || t > maxD) return 0;
    hit->distance = t;
    hit->normal[0] = 0;
    hit->normal[1] = 1;
    hit->normal[2] = 0;
    hit->material = 0;
    hit->object_id = (uint32_t)which;
    return 1;
}

void testRestingYaw() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    World deep;  // the callback is the only floor
    float a[3], b[3], c[3], d[3];
    h.pos(-100, -50, -100, a);
    h.pos(100, -50, -100, b);
    h.pos(100, -50, 100, c);
    h.pos(-100, -50, 100, d);
    deep.quad(a, b, c, d);
    loadWorld(deep);
    auto yawOf = [](const fpv_frame &f) {
        const float *q = f.rotation;  // x y z w; forward = rotate(q, +Z)
        float fx = 2 * (q[0] * q[2] + q[3] * q[1]);
        float fz = 1 - 2 * (q[0] * q[0] + q[1] * q[1]);
        return std::atan2(fx, fz) * 57.2958f;
    };
    struct Case { const char *name; LayeredFloor floor; float yaw0; const char *preset; };
    const Case cases[] = {
        {"one plane", {{0, 0}, 0}, 0, "freestyler-5"},
        {"carpet 1 cm under the floor", {{0, -0.01f}, 1}, 0, "freestyler-5"},
        {"carpet, turned 30 deg", {{0, -0.01f}, 1}, 30, "freestyler-5"},
        {"carpet, air65", {{0, -0.01f}, 1}, 20, "betafpv-air65-ii"},
    };
    for (const Case &k : cases) {
        LayeredFloor fl = k.floor;
        fpv_world_set_raycast_callback(layeredFloorCast, &fl);
        Session s;
        float p[3] = {0, 0.05f, 0};
        s.spawn(p, k.preset);
        float q[4] = {0, std::sin(k.yaw0 * 0.00872665f), 0, std::cos(k.yaw0 * 0.00872665f)};
        fpv_drone_reset(s.drone, p, q);
        s.rc.ch[4] = -1;
        s.run(2.0f);
        float y0 = yawOf(s.f);
        s.run(20.0f);
        float turned = yawOf(s.f) - y0;
        std::printf("    %s: turned %.3f deg in 20 s (y %.4f)\n", k.name, turned, s.f.position[1]);
        CHECK(std::fabs(turned) < 0.5f, "%s: still, turned %.2f deg", k.name, turned);
        s.destroy();
    }
    fpv_world_set_raycast_callback(nullptr, nullptr);

    // a turntable under a level quad: friction turns the quad with it. With
    // the whole load on the body sphere under the centre of mass, the table
    // turned under the quad and, the other way round, a quad spun up on a
    // flat chair in a game kept turning for many turns.
    for (const char *preset : {"betafpv-air65-ii", "freestyler-5"}) {
        loadWorld(deep);
        World disc;
        h.pos(-1, 0, -1, a);
        h.pos(1, 0, -1, b);
        h.pos(1, 0, 1, c);
        h.pos(-1, 0, 1, d);
        disc.quad(a, b, c, d);
        fpv_mesh m = disc.mesh();
        fpv_transform t{};
        t.rotation[3] = 1;
        uint32_t table = 0;
        CHECK(fpv_surface_object_create(&m, &t, &table) == FPV_OK, "table: %s", fpv_last_error());
        Session s;
        float p[3] = {0, 0.05f, 0};
        s.spawn(p, preset);
        s.rc.ch[4] = -1;
        s.run(1.0f);
        float y0 = yawOf(s.f), angle = 0;
        const float rate = 1.0f;  // rad/s about the host's up axis
        s.run(3.0f, [&](float) {
            angle += rate * 0.01f;
            float up[3];
            h.pos(0, 1, 0, up);
            for (int i = 0; i < 3; i++) t.rotation[i] = up[i] * std::sin(angle * 0.5f);
            t.rotation[3] = std::cos(angle * 0.5f);
            fpv_surface_object_move(table, &t);
        });
        float turned = std::remainder(yawOf(s.f) - y0, 360.0f);
        float tableDeg = std::remainder(angle * 57.2958f, 360.0f);
        // then the table stops: the quad must stop with it, not coast
        s.run(0.5f);
        float y1 = yawOf(s.f);
        s.run(2.0f);
        float coast = std::remainder(yawOf(s.f) - y1, 360.0f);
        std::printf("    %s on a turntable: turned %.1f deg with the table's %.1f, then %.2f deg after it stopped\n",
                    preset, turned, tableDeg, coast);
        CHECK(std::fabs(std::fabs(turned) - std::fabs(tableDeg)) < 25.0f, "%s turns with the table (%.1f of %.1f deg)",
              preset, turned, tableDeg);
        CHECK(std::fabs(coast) < 1.0f, "%s stops with the table (coasted %.1f deg)", preset, coast);
        s.destroy();
        fpv_surface_object_delete(table);
    }
}


// Perching on moving and rotating surfaces: a disarmed quad sits on a deck
// the host moves like a car roof, an elevator or a turntable. The host
// sends a pose every frame of its own, with uneven frame times (12-24 ms,
// now and then a 40 ms hitch) and the pose for the game's clock, while the
// simulation's clock reads the move a little early or late. The quad must
// ride along as it would on the real thing: no bouncing, no creeping, no
// jumping off, until the air or the cornering is more than friction holds
// (a 5" quad on a roof at 130 km/h slides off backwards).
// LIBFPV_PERCH_ONLY=<part of a case name>, LIBFPV_PERCH_VERBOSE=1 (the quad
// over the deck frame by frame), LIBFPV_PERCH_TICK_FIRST=1 (the game moves
// its surfaces after the tick), LIBFPV_PERCH_FULL=1 (every case in real time).
struct DeckPose {
    float r = 0, u = 0, f = 0;          // host right/up/forward metres
    float yaw = 0, pitch = 0, roll = 0;  // radians about up, right, forward
};

struct PerchResult {
    float slip = 0;      // largest horizontal move over the deck, m
    float lift = 0;      // highest above where it sat, m
    float airborne = 0;  // share of frames off the deck
    float maxRelSpeed = 0;  // largest speed relative to the deck surface under it, m/s
    bool fell = false;
    float fellAt = -1;
    float maxFrame = 0;  // longest frame, s (threaded: as the wall clock measured it)
    float simLag = 0;    // threaded: most the simulation's clock fell behind the frames', s
};

static void hq(const float axis[3], float a, float q[4]) {
    float s = std::sin(a * 0.5f);
    q[0] = axis[0] * s;
    q[1] = axis[1] * s;
    q[2] = axis[2] * s;
    q[3] = std::cos(a * 0.5f);
}
static void hqmul(const float a[4], const float b[4], float o[4]) {
    float r[4] = {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
                  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
                  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
    std::memcpy(o, r, sizeof r);
}
static void hqrot(const float q[4], const float v[3], float o[3]) {
    float p[4] = {v[0], v[1], v[2], 0}, c[4] = {-q[0], -q[1], -q[2], q[3]}, t[4];
    hqmul(q, p, t);
    hqmul(t, c, t);
    o[0] = t[0];
    o[1] = t[1];
    o[2] = t[2];
}

// The deck's shape: flat, or a car roof with raised sides (g_perchRoof).
static int g_perchRoof = 0;  // 1: raised sides, 2: a dome
static float g_perchSitYaw = 0;  // the quad turned on the deck, radians

// How the deck reaches libfpv: a surface object, or only through the
// raycast callback (a game whose world is its own line test),
// with the deck's pose (fpv_raycast_hit_ex) or without.
enum class DeckBy { Object, Ray, RayPose };

// The deck for the raycast callback: a quad at the pose the game draws this
// frame. Its pose noise (a parked car rocking on its springs) is in `jitter`.
struct RayDeck {
    Host h{fpv_coord_system{}};
    fpv_transform t{};
    std::vector<float> tris;  // deck-local host coords, 9 per triangle
    bool pose = false;
    uint32_t rays = 0;
};
static RayDeck g_rayDeck;
static int rayDeckCast(void *, const float o[3], const float d[3], float maxD, fpv_raycast_hit_ex *out) {
    RayDeck &k = g_rayDeck;
    k.rays++;
    float inv[4] = {-k.t.rotation[0], -k.t.rotation[1], -k.t.rotation[2], k.t.rotation[3]};
    float rel[3] = {o[0] - k.t.position[0], o[1] - k.t.position[1], o[2] - k.t.position[2]}, lo[3], ld[3];
    hqrot(inv, rel, lo);
    hqrot(inv, d, ld);
    // nearest triangle (Moller-Trumbore), two-sided
    float best = maxD, ln[3] = {0, 0, 0};
    bool any = false;
    auto sub = [](const float *a, const float *b, float *o3) { for (int i = 0; i < 3; i++) o3[i] = a[i] - b[i]; };
    auto crs = [](const float *a, const float *b, float *o3) {
        o3[0] = a[1] * b[2] - a[2] * b[1], o3[1] = a[2] * b[0] - a[0] * b[2], o3[2] = a[0] * b[1] - a[1] * b[0];
    };
    auto dt = [](const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
    for (size_t i = 0; i + 9 <= k.tris.size(); i += 9) {
        const float *a = &k.tris[i], *b = a + 3, *c = a + 6;
        float e1[3], e2[3], pv[3], tv[3], qv[3];
        sub(b, a, e1);
        sub(c, a, e2);
        crs(ld, e2, pv);
        float det = dt(e1, pv);
        if (std::fabs(det) < 1e-9f) continue;
        sub(lo, a, tv);
        float u = dt(tv, pv) / det;
        if (u < 0 || u > 1) continue;
        crs(tv, e1, qv);
        float v = dt(ld, qv) / det;
        if (v < 0 || u + v > 1) continue;
        float tt = dt(e2, qv) / det;
        if (tt < 0 || tt >= best) continue;
        best = tt;
        any = true;
        crs(e1, e2, ln);
    }
    if (!any) return 0;
    float tt = best, l = std::sqrt(dt(ln, ln)), n[3];
    for (float &x : ln) x /= l;
    hqrot(k.t.rotation, ln, n);
    if (n[0] * d[0] + n[1] * d[1] + n[2] * d[2] > 0) n[0] = -n[0], n[1] = -n[1], n[2] = -n[2];
    out->hit.distance = tt;
    std::memcpy(out->hit.normal, n, sizeof n);
    out->hit.material = 7;
    out->hit.object_id = 0x20000005;
    if (k.pose && out->struct_size >= sizeof *out) {
        out->flags = FPV_RAYCAST_HIT_POSE;
        std::memcpy(out->object_position, k.t.position, sizeof k.t.position);
        std::memcpy(out->object_rotation, k.t.rotation, sizeof k.t.rotation);
    }
    return 1;
}

// A game's frame. Windows' sleeps end on its 15.6 ms timer tick, which made
// the 12-24 ms frames below 15.6 and 31.2 ms ones (25 ms on average), so on
// Windows it sleeps on a high-resolution waitable timer, as the simulation's
// thread does (PreciseSleeper).
static void sleepFrame(double seconds) {
#if defined(_WIN32)
#  ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#    define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 0x00000002
#  endif
    static const HANDLE timer =
        CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
    LARGE_INTEGER due;
    due.QuadPart = -(LONGLONG)(seconds * 1e7);  // 100 ns units, relative
    if (timer && SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) {
        WaitForSingleObject(timer, INFINITE);
        return;
    }
#endif
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

// threaded: the simulation runs on its own thread in real time and the
// "game" sleeps through its frames (the game's clock is the wall clock);
// otherwise FPV_TIMING_MANUAL, the frame times uneven.
static PerchResult perchRun(const Host &h, const char *preset, const std::function<DeckPose(double)> &motion,
                            float seconds, uint32_t seed, bool threaded, float sitFwd = 0.0f, float sitRight = 0.0f,
                            bool verbose = false, float windKmh = 0, float dropAt = -1, float deckLen = 2.4f,
                            float deckWide = 1.5f, DeckBy by = DeckBy::Object) {
    World deck;
    float a[3], b[3], c[3], d[3];
    if (g_perchRoof == 2) {
        // a car roof curved both ways (a sphere of 1.5 m), as triangles 5 cm apart
        const float R = 1.5f, step = 0.05f;
        auto y = [&](float x, float z) { return -(x * x + z * z) / (2 * R); };
        for (float x = -deckWide / 2; x < deckWide / 2 - 1e-4f; x += step)
            for (float z = -deckLen / 2; z < deckLen / 2 - 1e-4f; z += step) {
                h.pos(x, y(x, z), z, a);
                h.pos(x + step, y(x + step, z), z, b);
                h.pos(x + step, y(x + step, z + step), z + step, c);
                h.pos(x, y(x, z + step), z + step, d);
                deck.quad(a, b, c, d);
            }
    } else if (!g_perchRoof) {
        h.pos(-deckWide / 2, 0, -deckLen / 2, a);
        h.pos(deckWide / 2, 0, -deckLen / 2, b);
        h.pos(deckWide / 2, 0, deckLen / 2, c);
        h.pos(-deckWide / 2, 0, deckLen / 2, d);
        deck.quad(a, b, c, d);
    } else {
        // A rooftop as a game's line test sees it: a flat strip 0.4 m
        // wide, the sides rising 30 degrees to a 6 cm higher rim
        const float xs[] = {-deckWide / 2, -0.3f, -0.2f, 0.2f, 0.3f, deckWide / 2};
        const float ys[] = {0.058f, 0.058f, 0, 0, 0.058f, 0.058f};
        for (int i = 0; i < 5; i++) {
            h.pos(xs[i], ys[i], -deckLen / 2, a);
            h.pos(xs[i + 1], ys[i + 1], -deckLen / 2, b);
            h.pos(xs[i + 1], ys[i + 1], deckLen / 2, c);
            h.pos(xs[i], ys[i], deckLen / 2, d);
            deck.quad(a, b, c, d);
        }
    }
    fpv_mesh m = deck.mesh();
    // a car's paint under a quad's frame: a little smoother than the default ground
    fpv_material paint{0.2f, 0.5f, 0};
    fpv_material_set(7, &paint);
    m.material = 7;

    auto toTransform = [&](const DeckPose &p, fpv_transform &t) {
        t = fpv_transform{};
        h.pos(p.r, p.u, p.f, t.position);
        float qy[4], qp[4], qr[4], q[4];
        hq(h.U, p.yaw, qy);
        hq(h.R, p.pitch, qp);
        hq(h.F, p.roll, qr);
        hqmul(qy, qp, q);
        hqmul(q, qr, q);
        std::memcpy(t.rotation, q, sizeof q);
    };
    // the quad's position over the deck, in the deck's (right, up, forward)
    auto local = [&](const fpv_transform &t, const float pos[3], float out[3]) {
        float rel[3] = {pos[0] - t.position[0], pos[1] - t.position[1], pos[2] - t.position[2]};
        float inv[4] = {-t.rotation[0], -t.rotation[1], -t.rotation[2], t.rotation[3]};
        float l[3];
        hqrot(inv, rel, l);
        out[0] = h.right(l);
        out[1] = h.up(l);
        out[2] = h.fwd(l);
    };

    fpv_transform t;
    toTransform(motion(0), t);
    uint32_t id = 0;
    if (by == DeckBy::Object) {
        CHECK(fpv_surface_object_create(&m, &t, &id) == FPV_OK, "deck: %s", fpv_last_error());
    } else {
        g_rayDeck.h = h;
        g_rayDeck.t = t;
        g_rayDeck.tris.clear();
        for (uint32_t ix : deck.idx) g_rayDeck.tris.insert(g_rayDeck.tris.end(), &deck.v[ix * 3], &deck.v[ix * 3] + 3);
        g_rayDeck.pose = by == DeckBy::RayPose;
        fpv_world_set_raycast_callback_ex(&rayDeckCast, nullptr);
    }
    // the game: the deck's pose this frame
    auto place = [&] {
        if (id) fpv_surface_object_move(id, &t);
        else g_rayDeck.t = t;
    };
    Session s;
    float sit[3] = {0, 0, 0}, world[3];
    h.pos(sitRight, 0.01f, sitFwd, sit);
    hqrot(t.rotation, sit, world);
    float p[3] = {t.position[0] + world[0], t.position[1] + world[1], t.position[2] + world[2]};
    fpv_drone_desc dd;
    fpv_drone_desc_defaults(&dd);
    std::memcpy(dd.position, p, sizeof p);
    std::memcpy(dd.rotation, t.rotation, sizeof t.rotation);
    if (g_perchSitYaw != 0) {
        float qy[4];
        hq(h.U, g_perchSitYaw, qy);
        hqmul(t.rotation, qy, dd.rotation);
    }
    dd.preset = preset;
    CHECK(fpv_drone_create(&dd, &s.drone) == FPV_OK, "drone_create: %s", fpv_last_error());
    s.rc.ch[4] = -1;
    // a steady wind from ahead (no gusts), as the air over a cruising car
    fpv_wind w{};
    w.struct_size = sizeof w;
    h.pos(0, 0, -windKmh / 3.6f, w.velocity);
    w.reference_height = 1.5f;
    w.turbulence = 0;
    fpv_wind_set(&w);

    uint32_t rng = seed * 2654435761u + 1;
    auto rnd = [&] {
        rng = rng * 1664525u + 1013904223u;
        return (rng >> 8) / 16777216.0f;
    };
    using clock = std::chrono::steady_clock;
    auto wall0 = clock::now();
    auto wall = [&] { return std::chrono::duration<double>(clock::now() - wall0).count(); };
    // settle on the still deck. Threaded, the frame_dt is the time the sleep
    // really took: libfpv learns the host's clock from it, and a wrong one
    // (Windows slept 15.6 ms for the 10 it was told) put the deck's first
    // second of moves at the wrong time.
    for (int i = 0; i < 100; i++) {
        place();
        s.rc.send();
        float dt = 0.01f;
        if (threaded) {
            double before = wall();
            sleepFrame(0.01);
            dt = (float)(wall() - before);
        } else {
            fpv_step(dt);
        }
        fpv_drone_tick(s.drone, dt, &s.f);
    }
    float l0[3];
    local(t, s.f.position, l0);
    PerchResult res;
    const double sim0 = s.f.sim_time;
    double game = 0, lastWall = wall();
    int frames = 0, off = 0;
    float prevL[3] = {l0[0], l0[1], l0[2]};
    while (game < seconds) {
        // a frame of 12-24 ms, now and then a 40 ms hitch
        float frame = 0.012f + 0.012f * rnd();
        if (rnd() < 0.02f) frame = 0.04f;
        float dt = frame;
        if (threaded) {
            // the game's work, then the pose at the time it reads its clock
            sleepFrame(frame);
            double now = wall();
            dt = (float)(now - lastWall);
            lastWall = now;
        }
        game += dt;
        res.maxFrame = std::max(res.maxFrame, dt);
        toTransform(motion(game), t);
        if (dropAt >= 0 && game >= dropAt && game - dt < dropAt) {
            // dropped from 0.4 m over the deck, moving with it (landing on a moving car)
            fpv_transform t2;
            toTransform(motion(game + 0.01), t2);
            float up[3], v[3];
            h.pos(0, 0.4f, 0, up);
            float p2[3] = {t.position[0] + world[0] + up[0], t.position[1] + world[1] + up[1],
                           t.position[2] + world[2] + up[2]};
            for (int k = 0; k < 3; k++) v[k] = (t2.position[k] - t.position[k]) / 0.01f;
            fpv_drone_reset(s.drone, p2, t.rotation);
            fpv_drone_push(s.drone, v, 1);
        }
        // LIBFPV_PERCH_TICK_FIRST: a game that ticks the drone before it
        // moves the surfaces (each move then waits for the next frame)
        static const bool tickFirst = std::getenv("LIBFPV_PERCH_TICK_FIRST") && *std::getenv("LIBFPV_PERCH_TICK_FIRST");
        if (!tickFirst) place();
        s.rc.send();
        if (!threaded) fpv_step(dt);
        fpv_drone_tick(s.drone, dt, &s.f);
        if (threaded) res.simLag = std::max(res.simLag, (float)(game - (s.f.sim_time - sim0)));
        if (tickFirst) place();
        // Against the deck at the time the quad's position is for. Threaded,
        // the simulation is now and then some ms behind for a frame: at
        // 50 km/h 9 ms read as 0.13 m of slip, gone in the next frame. How
        // far behind it may be is simLag's check.
        fpv_transform at = t;
        if (threaded) toTransform(motion(std::clamp(s.f.sim_time - sim0, 0.0, game)), at);
        float l[3];
        local(at, s.f.position, l);
        if (dropAt >= 0 && game < dropAt + 1.0) {
            // falling and landing: measured from where it came to rest
            std::memcpy(l0, l, sizeof l);
            std::memcpy(prevL, l, sizeof l);
            continue;
        }
        float dx = l[0] - l0[0], dz = l[2] - l0[2];
        float slip = std::sqrt(dx * dx + dz * dz), lift = l[1] - l0[1];
        float rs = std::sqrt((l[0] - prevL[0]) * (l[0] - prevL[0]) + (l[1] - prevL[1]) * (l[1] - prevL[1]) +
                             (l[2] - prevL[2]) * (l[2] - prevL[2])) / dt;
        std::memcpy(prevL, l, sizeof l);
        frames++;
        if (!(s.f.flags & FPV_DRONE_ON_GROUND)) off++;
        if (!res.fell) {
            res.slip = std::max(res.slip, slip);
            res.lift = std::max(res.lift, lift);
            res.maxRelSpeed = std::max(res.maxRelSpeed, rs);
            if (lift < -0.3f || std::fabs(l[0]) > deckWide / 2 + 0.1f || std::fabs(l[2]) > deckLen / 2 + 0.1f) {
                res.fell = true;
                res.fellAt = (float)game;
            }
        }
        if (verbose && (frames % 10 == 0 || !(s.f.flags & FPV_DRONE_ON_GROUND) || std::fabs(l[1] - l0[1]) > 0.01f))
            std::printf("      t %.2f local %.3f %.3f %.3f  ground %d  air %.2f  vel %.2f\n", game, l[0], l[1], l[2],
                        (s.f.flags & FPV_DRONE_ON_GROUND) ? 1 : 0, h.fwd(s.f.wind), h.fwd(s.f.velocity));
    }
    res.airborne = frames ? (float)off / frames : 0;
    w.velocity[0] = w.velocity[1] = w.velocity[2] = 0;
    fpv_wind_set(&w);
    s.destroy();
    if (id) fpv_surface_object_delete(id);
    else fpv_world_set_raycast_callback_ex(nullptr, nullptr);
    return res;
}

void perchMoving(bool threaded, DeckBy by = DeckBy::Object) {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    const bool verbose = std::getenv("LIBFPV_PERCH_VERBOSE") != nullptr;
    const float kmh = 1 / 3.6f;
    // a car: speeds up at `acc` to `v`, then cruises
    // distance after t s, speeding up at `acc` to `v`
    auto dist = [](double t, float v, float acc) {
        float tAcc = v / acc, tt = (float)t;
        return tt < tAcc ? 0.5f * acc * tt * tt : 0.5f * acc * tAcc * tAcc + v * (tt - tAcc);
    };
    auto car = [=](float v, float acc) {
        return [=](double t) {
            DeckPose p;
            p.u = 1.5f;
            p.f = dist(t, v, acc);
            return p;
        };
    };
    struct Case {
        const char *name;
        std::function<DeckPose(double)> motion;
        float seconds;
        bool stays;         // the 580 g 5"
        bool whoopStays;    // the 29 g Air65: its drag beats its grip at 40 km/h
        float sitFwd = 0, sitRight = 0, windKmh = 0, dropAt = -1;
    };
    std::vector<Case> cases = {
        {"still deck", [](double) { DeckPose p; p.u = 1.5f; return p; }, 4, true, true},
        {"still deck in a 50 km/h wind", [](double) { DeckPose p; p.u = 1.5f; return p; }, 8, true, false, 0, 0, 50},
        {"still deck tilted 11 deg", [](double) { DeckPose p; p.u = 1.5f; p.pitch = 0.19f; return p; }, 4, true, true},
        {"still deck tilted 24 deg", [](double) { DeckPose p; p.u = 1.5f; p.pitch = 0.42f; return p; }, 4, true, true},
        {"elevator 2..6 m (standalone)", [](double t) { DeckPose p; p.u = 4 - 2 * (float)std::cos(t * 0.6); return p; }, 12, true, true},
        {"lift 3 m up at 1 m/s, waits, down", [=](double t) {
             // speeds up and slows down at 0.8 m/s2: 4.25 s each way, 1 s waits
             auto leg = [=](float x) { return x < 2.125f ? dist(x, 1.0f, 0.8f) : 3.0f - dist(4.25f - x, 1.0f, 0.8f); };
             DeckPose p;
             float tt = (float)std::fmod(t, 10.5);
             p.u = 1.5f + (tt < 4.25f ? leg(tt) : tt < 5.25f ? 3 : tt < 9.5f ? 3 - leg(tt - 5.25f) : 0);
             return p; }, 14, true, true},
        {"car 20 km/h", car(20 * kmh, 2.0f), 10, true, true},
        {"car 50 km/h", car(50 * kmh, 2.0f), 12, true, false},
        {"car 0-50 km/h, brakes", [=](double t) {
             DeckPose p;
             p.u = 1.5f;
             float v = 50 * kmh, acc = 2.0f, dec = 2.0f, tt = (float)t, tA = v / acc, tC = tA + 2, tB = tC + v / dec;
             float xA = 0.5f * acc * tA * tA, xC = xA + v * 2;
             p.f = tt < tA ? 0.5f * acc * tt * tt : tt < tC ? xA + v * (tt - tA) : tt < tB ? xC + v * (tt - tC) - 0.5f * dec * (tt - tC) * (tt - tC) : xC + v * v / (2 * dec);
             return p; }, 14, true, false},
        {"car 20 km/h round a 25 m bend", [=](double t) {
             DeckPose p;
             p.u = 1.5f;
             float v = 20 * kmh, R = 25.0f, a = dist(t, v, 2.0f) / R;
             // counterclockwise seen from above, heading along the path
             p.r = -R + R * std::cos(a);
             p.f = R * std::sin(a);
             p.yaw = a;
             return p; }, 12, true, true},
        {"car on a bumpy road 40 km/h", [=](double t) {
             DeckPose p;
             float tt = (float)t;
             p.f = dist(t, 40 * kmh, 2.5f);
             p.u = 1.5f + 0.03f * std::sin(tt * 9.0f) + 0.02f * std::sin(tt * 5.3f + 1);
             p.pitch = 0.015f * std::sin(tt * 7.0f);
             p.roll = 0.02f * std::sin(tt * 4.1f);
             return p; }, 10, true, false},
        {"car 0-20 km/h into a 15 deg/s turn", [=](double t) {
             DeckPose p;
             p.u = 1.5f;
             // heading rate ramps with the speed (both over 3 s): integrate the path
             const int n = 400;
             float x = 0, z = 0, yaw = 0, tt = (float)t, h = tt / n;
             for (int i = 0; i < n; i++) {
                 float ti = (i + 0.5f) * h, ramp = std::min(1.0f, ti / 3.0f);
                 float v = 20 * kmh * ramp, w = 0.2618f * ramp;
                 yaw += w * h;
                 x += -std::sin(yaw) * v * h;
                 z += std::cos(yaw) * v * h;
             }
             p.r = x;
             p.f = z;
             p.yaw = yaw;
             return p; }, 10, true, true},
        {"turntable 30 deg/s, 0.6 m off centre", [](double t) {
             DeckPose p; p.u = 1.5f; p.yaw = 0.5236f * (float)t; return p; }, 12, true, true, 0.6f, 0.0f},
        {"turntable 90 deg/s, centre", [](double t) {
             DeckPose p; p.u = 1.5f; p.yaw = 1.5708f * (float)t; return p; }, 8, true, true},
        {"rocking boat deck", [](double t) {
             DeckPose p; float tt = (float)t;
             p.u = 1.5f + 0.3f * std::sin(tt * 1.1f);
             p.roll = 0.08f * std::sin(tt * 0.9f);
             p.pitch = 0.05f * std::sin(tt * 1.3f + 0.5f);
             return p; }, 12, true, true},
        {"dropped onto a car at 20 km/h", car(20 * kmh, 2.0f), 9, true, true, 0, 0, 0, 5},
        {"car 130 km/h (drag wins)", car(130 * kmh, 4.0f), 14, false, false},
    };
    // in real time it takes as long as it says: by default a few cases on the
    // 5", all of them with LIBFPV_PERCH_FULL=1 (5.5 minutes)
    const bool full = !threaded || std::getenv("LIBFPV_PERCH_FULL");
    const char *quick[] = {"elevator 2..6 m (standalone)", "car 0-50 km/h, brakes", "car 20 km/h round a 25 m bend",
                           "turntable 30 deg/s, 0.6 m off centre", "rocking boat deck"};
    const char *presets[] = {"freestyler-5", "betafpv-air65-ii"};
    for (const char *preset : presets) {
        if (!full && preset != presets[0]) continue;
        std::printf("  %s\n", preset);
        for (size_t i = 0; i < cases.size(); i++) {
            const Case &cs = cases[i];
            const char *only = std::getenv("LIBFPV_PERCH_ONLY");
            if (only && !std::strstr(cs.name, only)) continue;
            if (!full && !only && std::none_of(std::begin(quick), std::end(quick),
                                               [&](const char *q) { return std::strcmp(q, cs.name) == 0; }))
                continue;
            // Threaded, the timing is the machine's: a busy one now and then
            // holds the test's thread past the frames modelled here (12-24 ms,
            // 40 ms hitches, measured up to 50 ms), from 0.1 s to whole
            // seconds, and the deck jumps that far at once; or it holds the
            // simulation's thread, whose clock then falls behind the frames
            // (1-3 ms on an idle machine), and the deck's poses come for the
            // wrong time: 20-30 ms at 20 km/h is 0.1-0.2 m of slip. Such a
            // run says nothing about perching: run it again, and if the
            // machine stays that busy, check nothing.
            PerchResult r;
            auto stalled = [&] { return threaded && (r.maxFrame > 0.07f || r.simLag > 0.015f); };
            for (int attempt = 1;; attempt++) {
                r = perchRun(h, preset, cs.motion, cs.seconds, (uint32_t)i + 1, threaded, cs.sitFwd, cs.sitRight,
                             verbose, cs.windKmh, cs.dropAt, 2.4f, 1.5f, by);
                if (!stalled() || attempt == 4) break;
                std::printf("    %-36s (a %.0f ms frame, %.0f ms behind: the machine stalled it, again)\n", cs.name,
                            r.maxFrame * 1000, r.simLag * 1000);
            }
            std::printf("    %-36s slip %.3f m  lift %.3f m  off deck %3.0f %%  rel %.2f m/s  %s",
                        cs.name, r.slip, r.lift, r.airborne * 100, r.maxRelSpeed, r.fell ? "FELL" : "stayed");
            if (r.fell) std::printf(" at %.1f s", r.fellAt);
            std::printf("\n");
            if (stalled()) {
                std::printf("    %-36s NOT CHECKED: the machine stalled all 4 runs\n", cs.name);
                continue;
            }
            bool stays = std::strcmp(preset, "freestyler-5") == 0 ? cs.stays : cs.whoopStays;
            if (stays) {
                CHECK(!r.fell, "%s: %s stays on", preset, cs.name);
                CHECK(r.lift < 0.02f, "%s: %s: no bounce (lift %.3f m)", preset, cs.name, r.lift);
                CHECK(r.airborne < 0.02f, "%s: %s: on the deck (%.0f %% off)", preset, cs.name, r.airborne * 100);
                CHECK(r.slip < 0.15f, "%s: %s: doesn't creep (%.3f m)", preset, cs.name, r.slip);
            } else {
                CHECK(r.fell, "%s: %s slides off", preset, cs.name);
            }
        }
    }
}

void testPerchMoving() { perchMoving(false); }

// LIBFPV_PERCH_EXPLORE=object|ray|raypose: every perch case one way, for exploring, on
// LIBFPV_PERCH_ROOF=1 (raised sides) or 2 (a dome), the quad turned LIBFPV_PERCH_YAW degrees
void testPerchExplore() {
    const char *by = std::getenv("LIBFPV_PERCH_EXPLORE");
    if (!by) {
        std::printf("  (set LIBFPV_PERCH_EXPLORE to run)\n");
        return;
    }
    g_perchRoof = std::getenv("LIBFPV_PERCH_ROOF") ? std::atoi(std::getenv("LIBFPV_PERCH_ROOF")) : 0;
    if (const char *y = std::getenv("LIBFPV_PERCH_YAW")) g_perchSitYaw = (float)std::atof(y) / 57.2957795f;
    perchMoving(false, !std::strcmp(by, "object") ? DeckBy::Object
                       : !std::strcmp(by, "ray")         ? DeckBy::Ray
                                                         : DeckBy::RayPose);
    g_perchRoof = 0;
    g_perchSitYaw = 0;
}

// The same decks only through the raycast callback, as a game's cars: its
// hits give the deck's pose (fpv_raycast_hit_ex), and the planes ride on it
// (D41). Without the pose a 20 km/h car leaves the quad behind at once.
void testPerchMovingRaycast() { perchMoving(false, DeckBy::RayPose); }

// The same in real time, the simulation on its thread reading each move a
// little early or late, as in a game.
void testPerchMovingThreaded() {
    fpv_global_terminate();
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_dataDir.c_str();
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | kamikazeFlag();
    cfg.log = logCb;
    CHECK(fpv_global_init(&cfg) == FPV_OK, "threaded init: %s", fpv_last_error());
    loadWorld(makeLevel(Host(cfg.coords), 100, 0));
    perchMoving(true);
    if (std::getenv("LIBFPV_PERCH_RAYCAST")) {
        std::printf("  through the raycast callback\n");
        perchMoving(true, DeckBy::RayPose);
    }
}

// Far from the origin (an open-world map: 2500 m) a float position only has
// 0.24 mm steps, finer than one 1 ms step below about 0.12 m/s: a quad
// carried slowly by a moving platform must move with it, not stick or jump
// in whole steps.
void testSlowFarFromOrigin() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    const float ox = 2495.0f, oz = -1697.0f;
    World deep;
    float a[3], b[3], c[3], d[3];
    h.pos(-100, -50, -100, a);
    h.pos(100, -50, -100, b);
    h.pos(100, -50, 100, c);
    h.pos(-100, -50, 100, d);
    deep.quad(a, b, c, d);
    loadWorld(deep);
    World deck;
    h.pos(-2, 0, -2, a);
    h.pos(2, 0, -2, b);
    h.pos(2, 0, 2, c);
    h.pos(-2, 0, 2, d);
    deck.quad(a, b, c, d);
    fpv_mesh m = deck.mesh();
    for (float speed : {0.03f, 0.08f, 0.2f}) {
        fpv_transform t{};
        t.rotation[3] = 1;
        h.pos(ox, 0, oz, t.position);
        uint32_t id = 0;
        CHECK(fpv_surface_object_create(&m, &t, &id) == FPV_OK, "deck: %s", fpv_last_error());
        Session s;
        float p[3];
        h.pos(ox, 0.05f, oz, p);
        s.spawn(p, "freestyler-5");
        s.rc.ch[4] = -1;
        s.run(1.0f);
        float x0 = h.right(s.f.position), z0 = h.fwd(s.f.position);
        float moved = 0;
        s.run(4.0f, [&](float) {
            moved += speed * 0.01f;
            h.pos(ox + moved, 0, oz + moved, t.position);
            fpv_surface_object_move(id, &t);
        });
        float dx = h.right(s.f.position) - x0, dz = h.fwd(s.f.position) - z0;
        std::printf("    deck at %.2f m/s: carried %.3f, %.3f m of %.3f m\n", speed, dx, dz, moved);
        CHECK(std::fabs(dx - moved) < 0.1f * moved + 0.01f && std::fabs(dz - moved) < 0.1f * moved + 0.01f,
              "carried with the deck at %.2f m/s (%.3f, %.3f of %.3f m)", speed, dx, dz, moved);
        s.destroy();
        fpv_surface_object_delete(id);
    }
}

// A host that hands over its moving platforms as surface objects and runs
// its logic slower than it draws: each platform is created far below and
// put in place by its first move, then moved once per logic frame (30 Hz)
// while the drone ticks every displayed frame (60 Hz). A disarmed quad on
// a turntable or a sliding deck must ride along, not stay where it landed
// while the deck turns or slides away under it.
void testPerchLogicRate() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    World deck;
    float a[3], b[3], c[3], d[3];
    h.pos(-4, 0, -4, a);
    h.pos(4, 0, -4, b);
    h.pos(4, 0, 4, c);
    h.pos(-4, 0, 4, d);
    deck.quad(a, b, c, d);
    fpv_mesh m = deck.mesh();
    const float kDeckUp = 1.5f, kRate = 0.736f;  // rad/s: 42 deg/s
    struct Case {
        const char *name;
        bool turns;
        float sitRight;  // m from the deck's centre
    } cases[] = {{"turntable 42 deg/s, 2.5 m off centre", true, 2.5f}, {"deck sliding 1.2 m/s back and forth", false, 0.5f}};
    for (const Case &cs : cases) {
        // the deck's pose at t: speeds up over the first 2 s
        auto pose = [&](double t, fpv_transform &x) {
            x = fpv_transform{};
            x.rotation[3] = 1;
            float s = t < 2 ? (float)(t * t / 4) : (float)(t - 1);  // the distance a unit speed covers
            if (cs.turns) {
                float yaw = kRate * s;
                hq(h.U, yaw, x.rotation);
                h.pos(0, kDeckUp, 0, x.position);
            } else {
                h.pos(1.2f * 2.5f * std::sin(s / 2.5f), kDeckUp, 0, x.position);
            }
        };
        fpv_transform t{};
        t.rotation[3] = 1;
        h.pos(0, -1000, 0, t.position);  // placed by the first move
        uint32_t id = 0;
        CHECK(fpv_surface_object_create(&m, &t, &id) == FPV_OK, "deck: %s", fpv_last_error());
        Session s;
        float p[3];
        h.pos(cs.sitRight, kDeckUp + 0.05f, 0, p);
        s.spawn(p, "freestyler-5");
        const float frame = 1.0f / 60;
        double game = -1.0;  // 1 s on the still deck first
        int frames = 0;
        float worst = 0;
        bool offDeck = false;
        while (game < 8.0) {
            if (frames++ % 2 == 0) {  // a logic frame
                pose(std::max(0.0, game), t);
                fpv_surface_object_move(id, &t);
            }
            s.rc.send();
            fpv_step(frame);
            fpv_drone_tick(s.drone, frame, &s.f);
            game += frame;
            if (game < 0) continue;
            // the quad in the deck's frame, against where it sat
            float rel[3] = {s.f.position[0] - t.position[0], s.f.position[1] - t.position[1],
                            s.f.position[2] - t.position[2]};
            float inv[4] = {-t.rotation[0], -t.rotation[1], -t.rotation[2], t.rotation[3]}, l[3];
            hqrot(inv, rel, l);
            float dr = h.right(l) - cs.sitRight, df = h.fwd(l);
            worst = std::max(worst, std::sqrt(dr * dr + df * df));
            if (h.up(l) < -0.3f) offDeck = true;
        }
        std::printf("    %-40s worst slip %.3f m%s\n", cs.name, worst, offDeck ? ", fell" : "");
        CHECK(!offDeck, "%s: stays on the deck", cs.name);
        // a logic frame of the deck's motion at most (0.05 m at 1.8 m/s)
        CHECK(worst < 0.15f, "%s: rides along (slipped %.3f m)", cs.name, worst);
        s.destroy();
        fpv_surface_object_delete(id);
    }
}


// A game's platform that carries its characters whatever its turn
// (FPV_MATERIAL_CARRIES, D57): a ring 10 to 18 m round a centre, turning at
// 42 deg/s, needs 5.5 to 9.7 m/s^2 of grip at its rim. On a plain surface
// (friction 0.55, about 5.4 m/s^2) a resting quad 12 m out slides off, as a
// real one would; on a carrying one it stays where it was put.
void testPerchCarried() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    World deck;
    float a[3], b[3], c[3], d[3];
    h.pos(-16, 0, -16, a);
    h.pos(16, 0, -16, b);
    h.pos(16, 0, 16, c);
    h.pos(-16, 0, 16, d);
    deck.quad(a, b, c, d);
    const uint8_t kCarrying = 7;
    fpv_material carries{0.2f, 0.55f, FPV_MATERIAL_CARRIES};
    CHECK(fpv_material_set(kCarrying, &carries) == FPV_OK, "material: %s", fpv_last_error());
    const float kDeckUp = 1.5f, kRate = 0.736f, kSit = 12.0f;
    for (int carry = 0; carry < 2; carry++) {
        fpv_mesh m = deck.mesh();
        m.material = carry ? kCarrying : 0;
        auto pose = [&](double t, fpv_transform &x) {
            x = fpv_transform{};
            float sp = t < 2 ? (float)(t * t / 4) : (float)(t - 1);  // speeds up over 2 s
            hq(h.U, kRate * sp, x.rotation);
            h.pos(0, kDeckUp, 0, x.position);
        };
        fpv_transform t{};
        t.rotation[3] = 1;
        h.pos(0, -1000, 0, t.position);  // placed by the first move
        uint32_t id = 0;
        CHECK(fpv_surface_object_create(&m, &t, &id) == FPV_OK, "deck: %s", fpv_last_error());
        Session s;
        float p[3];
        h.pos(kSit, kDeckUp + 0.05f, 0, p);
        s.spawn(p, "freestyler-5");
        const float frame = 1.0f / 60;
        double game = -1.0;
        int frames = 0;
        float worst = 0;
        bool offDeck = false;
        while (game < 8.0) {
            if (frames++ % 2 == 0) {  // the game's logic at 30 Hz
                pose(std::max(0.0, game), t);
                fpv_surface_object_move(id, &t);
            }
            s.rc.send();
            fpv_step(frame);
            fpv_drone_tick(s.drone, frame, &s.f);
            game += frame;
            if (game < 0) continue;
            float rel[3] = {s.f.position[0] - t.position[0], s.f.position[1] - t.position[1],
                            s.f.position[2] - t.position[2]};
            float inv[4] = {-t.rotation[0], -t.rotation[1], -t.rotation[2], t.rotation[3]}, l[3];
            hqrot(inv, rel, l);
            float dr = h.right(l) - kSit, df = h.fwd(l);
            worst = std::max(worst, std::sqrt(dr * dr + df * df));
            if (h.up(l) < -0.3f) offDeck = true;
        }
        const char *name = carry ? "carrying ring" : "plain ring";
        std::printf("    %-16s 12 m out at 42 deg/s: worst slip %.2f m%s\n", name, worst, offDeck ? ", fell" : "");
        if (carry) {
            CHECK(!offDeck && worst < 0.3f, "carrying: the quad rides the ring (slipped %.2f m)", worst);
        } else {
            CHECK(offDeck || worst > 1.0f, "plain friction: the quad slides (slipped %.2f m)", worst);
        }
        s.destroy();
        fpv_surface_object_delete(id);
    }
}


// A spawn on uneven ground: the game puts the frame's bottom on the ground
// point, upright, as docs/INTEGRATION.md says. Part of the frame would then
// start inside a slope, a step or a valley's side; it is lifted clear
// (Flight::clearOfGround), so the quad tips onto the ground and rests there.
// Without it the quad stayed wedged in a step or a valley's side, and sank
// 8 cm under a 35 degree slope. Spawned and reset, three headings.
void testSpawnOnSlope() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    struct Ground {
        const char *name;
        // height (up) of the ground at (right, forward); the mesh samples it
        std::function<float(float, float)> height;
    } grounds[] = {
        {"20 deg slope", [](float, float f) { return f * std::tan(20 * 3.14159265f / 180); }},
        {"35 deg slope", [](float, float f) { return f * std::tan(35 * 3.14159265f / 180); }},
        {"8 cm step 5 cm ahead", [](float, float f) { return f > 0.05f ? 0.08f : 0.0f; }},
        {"40 deg valley", [](float r, float) { return std::fabs(r) * std::tan(40 * 3.14159265f / 180); }},
        {"bumps", [](float r, float f) { return 0.06f * std::sin(r * 25) * std::cos(f * 25); }},
    };
    for (const Ground &g : grounds) {
        World w;
        // a 20 m patch, 2 cm cells near the spawn, then coarse
        const float cell = 0.02f, nearR = 1.0f;
        for (float r0 = -nearR; r0 < nearR - 1e-4f; r0 += cell)
            for (float f0 = -nearR; f0 < nearR - 1e-4f; f0 += cell) {
                float r1 = r0 + cell, f1 = f0 + cell, a[3], b[3], c[3], d[3];
                h.pos(r0, g.height(r0, f0), f0, a);
                h.pos(r1, g.height(r1, f0), f0, b);
                h.pos(r1, g.height(r1, f1), f1, c);
                h.pos(r0, g.height(r0, f1), f1, d);
                w.quad(a, b, c, d);
            }
        loadWorld(w);
        for (float yawDeg : {0.0f, 45.0f, 90.0f}) {
            for (int reset = 0; reset < 2; reset++) {
                Session s;
                float p[3], q[4];
                h.pos(0, g.height(0, 0), 0, p);  // the game's ray down hits here
                hq(h.U, yawDeg * 3.14159265f / 180, q);
                fpv_drone_desc dd;
                fpv_drone_desc_defaults(&dd);
                std::memcpy(dd.position, p, sizeof p);
                std::memcpy(dd.rotation, q, sizeof q);
                dd.preset = "freestyler-5";
                CHECK(fpv_drone_create(&dd, &s.drone) == FPV_OK, "create: %s", fpv_last_error());
                if (reset) {
                    s.run(1.0f);
                    fpv_drone_reset(s.drone, p, q);
                }
                float topSpeed = 0, topSpin = 0;
                s.run(0.5f, [&](float) {
                    if (s.f.sim_time <= 0) return;
                    float v = std::sqrt(s.f.velocity[0] * s.f.velocity[0] + s.f.velocity[1] * s.f.velocity[1] +
                                        s.f.velocity[2] * s.f.velocity[2]);
                    float wv = std::sqrt(s.f.angular_velocity[0] * s.f.angular_velocity[0] +
                                         s.f.angular_velocity[1] * s.f.angular_velocity[1] +
                                         s.f.angular_velocity[2] * s.f.angular_velocity[2]);
                    topSpeed = std::max(topSpeed, v);
                    topSpin = std::max(topSpin, wv);
                });
                float rel = h.up(s.f.position) - g.height(h.right(s.f.position), h.fwd(s.f.position));
                float upY = 0;  // the frame's up against the world's
                {
                    float body[3], world[3];
                    h.pos(0, 1, 0, body);
                    hqrot(s.f.rotation, body, world);
                    upY = h.up(world);
                }
                std::printf("    %-22s yaw %2.0f, %s: top speed %.2f m/s, spin %.1f rad/s, centre %.3f m over the ground, up %.2f\n",
                            g.name, yawDeg, reset ? "reset" : "spawn", topSpeed, topSpin, rel, upY);
                CHECK(rel > 0.01f && upY > 0.5f, "%s, yaw %.0f, %s: resting on the ground, upright (%.3f m, up %.2f)",
                      g.name, yawDeg, reset ? "reset" : "spawn", rel, upY);
                // tipping onto a slope from upright: about 10 rad/s for a moment
                CHECK(topSpeed < 2.0f, "%s, yaw %.0f, %s: not thrown (%.2f m/s)", g.name, yawDeg,
                      reset ? "reset" : "spawn", topSpeed);
                CHECK(topSpin < 15.0f, "%s, yaw %.0f, %s: not thrown over (%.1f rad/s)", g.name, yawDeg,
                      reset ? "reset" : "spawn", topSpin);
                s.destroy();
            }
        }
    }
}


// The GPS elements after Betaflight reboots: switching quads and importing a
// diff reboot it in-process, and the GPS satellites element went missing
// until the next reboot from the overlay.
void testGpsElementsAfterReboot() {
    const int pos = 1 | (3 << 5) | (1 << 11);  // column 1, row 3, visible
    auto sats = [](const fpv_frame &f) {
        const uint8_t *row = &f.osd[3 * FPV_OSD_COLS];
        return row[1] == 0x1E && row[2] == 0x1F;  // SYM_SAT_L, SYM_SAT_R
    };
    auto fly = [&](const char *preset, const char *what, bool setup) {
        Session s;
        float p[3] = {0, 0.1f, 0};
        s.spawn(p, preset);
        if (setup) {
            char *o = nullptr;
            // each quad has its own EEPROM: clear the cells testGps used there
            std::string cmd;
            for (const char *e : {"home_dist", "home_dir", "nheading", "altitude", "gps_speed", "flight_dist", "nvario"})
                cmd += "set osd_" + std::string(e) + "_pos = 0\n";
            cmd += "set osd_gps_sats_pos = " + std::to_string(pos) + "\nsave";
            CHECK(fpv_cli_exec(cmd.c_str(), &o) == FPV_OK,
                  "osd setup: %s", fpv_last_error());
            fpv_free(o);
        }
        s.run(4.0f);  // the boot logo shows for 4 s after the reboot
        if (!sats(s.f)) {
            std::printf("    row 3:");
            for (int x = 0; x < 8; x++) std::printf(" %02x", s.f.osd[3 * FPV_OSD_COLS + x]);
            std::printf("\n");
        }
        CHECK(sats(s.f), "GPS satellites shown: %s", what);
        s.destroy();
    };
    {
        // a disarm (the previous test may have left the quad armed) brings up
        // the post-flight stats screen, which the next switch's reboot clears
        Session s;
        float p[3] = {0, 0.1f, 0};
        s.spawn(p, "freestyler-5");
        s.rc.ch[4] = -1;
        s.run(0.5f);
        s.destroy();
    }
    fly("betafpv-air65-ii", "air65 first", true);
    fly("freestyler-5", "freestyler after air65", true);
    fly("betafpv-air65-ii", "air65 after freestyler", false);
    fly("freestyler-5", "freestyler again", false);
    // a diff import that needs a reboot (a feature change)
    Session s;
    float p[3] = {0, 0.1f, 0};
    s.spawn(p, "freestyler-5");
    s.run(1.0f);
    char *rep = nullptr;
    CHECK(fpv_import_betaflight_diff("# diff all\nfeature -AIRMODE\nfeature AIRMODE\n"
                                     "set osd_gps_sats_pos = 2145\nfeature -TELEMETRY\n", &rep) == FPV_OK,
          "diff import: %s", fpv_last_error());
    fpv_free(rep);
    s.run(2.0f);
    CHECK(sats(s.f), "GPS satellites shown after a diff import");
    s.destroy();
}

// Three OSD profiles, like a real quad's Betaflight: an element shows only in
// the profiles whose visibility bit (11 + profile - 1) it has, and the names
// of profiles 2 and 3 (kept at the end of osdConfig_t, so EEPROMs saved with
// one profile keep their layout) are stored next to the other settings.
void testOsdProfiles() {
    auto cli = [](const std::string &cmd) {
        char *o = nullptr;
        CHECK(fpv_cli_exec(cmd.c_str(), &o) == FPV_OK, "cli %s: %s", cmd.c_str(), fpv_last_error());
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    auto sats = [](const fpv_frame &f) {
        const uint8_t *row = &f.osd[3 * FPV_OSD_COLS];
        return row[1] == 0x1E && row[2] == 0x1F;  // SYM_SAT_L, SYM_SAT_R
    };
    CHECK(cli("get osd_profile").find("Allowed range: 1 - 3") != std::string::npos, "three OSD profiles: %s",
          cli("get osd_profile").c_str());
    Session s;
    float p[3] = {0, 0.1f, 0};
    s.spawn(p, "freestyler-5");
    std::string cmd;
    for (const char *e : {"home_dist", "home_dir", "nheading", "altitude", "gps_speed", "flight_dist", "nvario"})
        cmd += "set osd_" + std::string(e) + "_pos = 0\n";
    const int inProfile2 = 1 | (3 << 5) | (1 << 12);  // column 1, row 3, profile 2 only
    cmd += "set osd_gps_sats_pos = " + std::to_string(inProfile2) +
           "\nset osd_profile = 1\nset osd_profile_2_name = RACE\nset osd_profile_3_name = CINE\n"
           "set osd_link_quality_alarm = 77\nsave";
    cli(cmd);
    s.run(4.0f);  // the boot logo shows for 4 s after the reboot
    CHECK(!sats(s.f), "profile 1: the profile 2 element is hidden");
    cli("set osd_profile = 2\nsave");
    s.run(4.0f);
    if (!sats(s.f)) {
        std::printf("    %s", cli("get osd_profile").c_str());
        std::printf("    %s", cli("get osd_gps_sats_pos").c_str());
        for (int r = 0; r < 16; r++) {
            std::string row((const char *)&s.f.osd[r * FPV_OSD_COLS], FPV_OSD_COLS);
            for (char &c : row) if ((unsigned char)c < 32 || (unsigned char)c > 126) c = '.';
            std::printf("    |%s|\n", row.c_str());
        }
    }
    CHECK(sats(s.f), "profile 2: the element is shown");
    std::string names = cli("get osd_profile_");
    CHECK(names.find("osd_profile_2_name = RACE") != std::string::npos &&
              names.find("osd_profile_3_name = CINE") != std::string::npos,
          "profile names stored: %s", names.c_str());
    CHECK(cli("get osd_link_quality_alarm").find("= 77") != std::string::npos, "settings around the names kept");
    // back to profile 1 with the element there, as other tests expect
    cli("set osd_profile = 1\nset osd_profile_2_name = -\nset osd_profile_3_name = -\nset osd_gps_sats_pos = " +
        std::to_string(1 | (3 << 5) | (1 << 11)) + "\nsave");
    s.run(0.5f);
    s.destroy();
}

// The OSD redraws like a real quad's (Betaflight's osd_framerate_hz, 12 Hz
// by default), not a few times a second: the SITL receiver once reported a
// new RC frame on every scheduler pass, and the RX task starved the OSD and
// MSP tasks. The artificial horizon's sidebars and line are drawn.
void testOsdRefresh() {
    Session s;
    float p[3] = {0, 0, 0};
    s.spawn(p);
    s.run(5.0f);  // past the boot logo
    auto osdPos = [](int x, int y) { return (x & 31) | ((y & 31) << 5) | (1 << 11); };
    // the horizon's position is the top of its 9 rows, the level line is
    // 4 rows lower: on the crosshair row (7), as Betaflight's default. The
    // RC link (on by default) shows its elements, which earlier tests may
    // have left on the throttle's row: they go, so they don't draw over it.
    std::string cmd = "set osd_ah_pos = " + std::to_string(osdPos(14, 3)) + "\n" +
                      "set osd_ah_sbar_pos = " + std::to_string(osdPos(14, 7)) + "\n" +
                      "set osd_throttle_pos = " + std::to_string(osdPos(1, 1)) + "\n" +
                      "set osd_rssi_pos = 0\nset osd_link_quality_pos = 0\nset osd_rssi_dbm_pos = 0\n" +
                      "set osd_rsnr_pos = 0\nset osd_link_tx_power_pos = 0\nsave";
    char *out = nullptr;
    CHECK(fpv_cli_exec(cmd.c_str(), &out) == FPV_OK, "osd setup: %s", fpv_last_error());
    fpv_free(out);
    s.run(5.0f);
    // an earlier test may have left Betaflight armed: the disarm shows the
    // post-flight stats for 60 s, and a CLI save does not reboot. Throttle
    // up dismisses them, as on a real quad.
    s.rc.ch[2] = 1;
    s.run(0.2f);
    s.rc.ch[2] = -1;
    s.run(0.2f);
    if (std::getenv("LIBFPV_TEST_VERBOSE"))
        for (int r = 0; r < FPV_OSD_ROWS; r++) {
            std::printf("    |");
            for (int c = 0; c < FPV_OSD_COLS; c++) {
                uint8_t g = s.f.osd[r * FPV_OSD_COLS + c];
                std::printf("%c", g >= 0x20 && g < 0x7f ? g : (g ? '#' : ' '));
            }
            std::printf("|\n");
        }
    int deco = 0, left = 0, right = 0, line = 0;
    for (uint8_t c : s.f.osd) {
        deco += c == 0x13;           // SYM_AH_DECORATION
        left += c == 0x03;           // SYM_AH_LEFT
        right += c == 0x02;          // SYM_AH_RIGHT
        line += c >= 0x80 && c <= 0x88;  // SYM_AH_BAR9_0..8
    }
    CHECK(deco == 14, "horizon sidebars: %d of 14 marks", deco);
    CHECK(left == 1 && right == 1, "horizon level markers (%d, %d)", left, right);
    // 9 bars, the crosshair (on the same row) covers the middle 3
    CHECK(line >= 6, "horizon line: %d characters", line);

    // the throttle element follows a sweeping stick: count its redraws
    std::string last;
    int changes = 0;
    s.run(2.0f, [&](float t) {
        s.rc.ch[2] = -1.0f + t;
        std::string row((const char *)&s.f.osd[1 * FPV_OSD_COLS], 8);
        if (row != last) changes++;
        last = row;
    });
    std::printf("    throttle element: %d redraws in 2 s\n", changes);
    CHECK(changes >= 16, "OSD redraws %d times in 2 s, expected about 24 (12 Hz)", changes);

    // the line: each of its 9 columns (10..18) holds one bar glyph, 9 steps
    // a row. Level, they all sit on the crosshair row; banked right, the
    // line tilts the other way (left side lower on screen).
    auto lineHeights = [&](int &leftY, int &rightY) {
        leftY = rightY = -1;
        for (int r = 0; r < FPV_OSD_ROWS; r++) {
            uint8_t a = s.f.osd[r * FPV_OSD_COLS + 10], b = s.f.osd[r * FPV_OSD_COLS + 18];
            if (a >= 0x80 && a <= 0x88) leftY = r * 9 + (a - 0x80);
            if (b >= 0x80 && b <= 0x88) rightY = r * 9 + (b - 0x80);
        }
    };
    int ly, ry;
    lineHeights(ly, ry);
    CHECK(ly >= 0 && ry >= 0 && std::abs(ly - ry) <= 1 && ly / 9 == 7, "level line on row 7 (%d, %d)", ly, ry);
    s.rc.ch[5] = 1;  // ANGLE
    s.arm();
    s.rc.ch[2] = 0.1f;
    s.run(1.0f);  // airborne
    s.rc.ch[0] = 0.4f;  // bank right
    float bankAt = -1;
    s.run(1.0f, [&](float t) {
        lineHeights(ly, ry);
        if (bankAt < 0 && ly >= 0 && ry >= 0 && ly - ry >= 4) bankAt = t;
    });
    std::printf("    banked line: left %d, right %d (ninths of a row), tilted after %.2f s\n", ly, ry, bankAt);
    CHECK(bankAt >= 0 && bankAt < 0.5f, "horizon tilts with the bank within 0.5 s (%.2f s)", bankAt);
    s.destroy();
}

// Betaflight's boot logo on every spawn (opt-in, the overlay's Configurator
// tab): on, a new drone shows the logo (glyphs 160..255) for 4 s, as a real
// quad at power-up; off (the default), the warm-up's simulated seconds have
// used it up before the drone appears.
void testBootLogoOnSpawn() {
    auto setBootLogo = [](bool on) {
        fpv_global_terminate();
        std::ofstream(std::filesystem::path(g_dataDir) / "settings.json")
            << "{\"bootLogoOnSpawn\": " << (on ? "true" : "false") << "}";
        init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    };
    auto logo = [](const fpv_frame &f) {
        int n = 0;
        for (uint8_t c : f.osd) n += c >= 160;
        return n;
    };
    for (bool on : {true, false}) {
        setBootLogo(on);
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p);
        s.run(0.5f);
        const int first = logo(s.f);
        s.run(4.5f);
        const int later = logo(s.f);
        std::printf("    boot logo %s: %d logo characters 0.5 s after the spawn, %d at 5 s\n", on ? "on" : "off", first,
                    later);
        if (on)
            CHECK(first >= 50, "boot logo after the spawn (%d logo characters)", first);
        else
            CHECK(first < 50, "no boot logo by default (%d logo characters)", first);
        CHECK(later < 50, "boot logo %s: gone after its 4 s (%d logo characters)", on ? "on" : "off", later);
        s.destroy();
    }
}

// An HD system's OSD: the VTX preset's canvas (53 x 20) sets Betaflight's
// video system, libfpv's HD layout goes on it (columns past 31 through
// Betaflight's XHD bit), the frame carries the whole canvas and it is drawn
// with the HD font once the host asked for that texture; an analog quad
// after it is back on 30 x 16.
void testOsdHdCanvas() {
    auto cli = [](const std::string &cmd) {
        char *o = nullptr;
        CHECK(fpv_cli_exec(cmd.c_str(), &o) == FPV_OK, "cli %s: %s", cmd.c_str(), fpv_last_error());
        std::string r = o ? o : "";
        fpv_free(o);
        return r;
    };
    auto pos = [&](const char *name) {
        std::string text = cli(std::string("get ") + name + "\n");
        size_t at = text.find(std::string(name) + " = ");
        return at == std::string::npos ? -1 : std::atoi(text.c_str() + at + std::strlen(name) + 3);
    };
    // Betaflight's position: x | y << 5, x's sixth bit in bit 10, shown in profile 1
    auto shown = [](int x, int y) { return 0x800 | (x & 31) | ((x & 32) << 5) | (y << 5); };
    auto row = [](const fpv_frame &f, int r) {
        std::string t((const char *)&f.osd_canvas[r * FPV_OSD_MAX_COLS], f.osd_canvas_cols);
        for (char &c : t) c = c ? c : ' ';
        return t;
    };
    Session s;
    float p[3] = {0, 0, 0};
    s.spawn(p, "freestyler-hd-5");
    s.run(5.0f);  // past the boot logo
    CHECK(s.f.osd_canvas_cols == 53 && s.f.osd_canvas_rows == 20, "HD canvas (%u x %u)", s.f.osd_canvas_cols,
          s.f.osd_canvas_rows);
    // (the canvas's size is no CLI setting outside Betaflight's debug builds)
    std::string sys = cli("get vcd_video_system\n");
    CHECK(sys.find("vcd_video_system = HD") != std::string::npos, "Betaflight's video system HD: %s", sys.c_str());
    CHECK(pos("osd_vbat_pos") == shown(46, 2), "voltage top right, column 46: %d", pos("osd_vbat_pos"));
    CHECK(pos("osd_crosshairs_pos") == shown(25, 9), "crosshairs in the middle: %d", pos("osd_crosshairs_pos"));
    CHECK(pos("osd_warnings_pos") == shown(21, 11), "warnings two rows under them: %d", pos("osd_warnings_pos"));
    if (g_kamikaze)
        CHECK(pos("osd_custom_msg0_pos") == shown(2, 19), "warhead state bottom left: %d", pos("osd_custom_msg0_pos"));
    // Betaflight draws past column 31: the voltage on the right
    int right = 0;
    for (int r = 0; r < 20; r++)
        for (int c = 40; c < 53; c++) right += s.f.osd_canvas[r * FPV_OSD_MAX_COLS + c] > ' ';
    CHECK(right >= 5, "the canvas's right side has content (%d characters)", right);
    // XHD positions: the craft name moved to columns 31, 32 and 52
    for (int x : {31, 32, 52}) {
        cli("set osd_craft_name_pos = " + std::to_string(shown(x, 6)) + "\nsave");
        s.run(0.5f);
        std::string r6 = row(s.f, 6);
        CHECK(r6.size() == 53 && r6[x] == 'L', "craft name at column %d: \"%s\"", x, r6.c_str());
    }
    // `osd` keeps the canvas's top left for hosts that read only it
    bool same = true;
    for (int r = 0; r < FPV_OSD_ROWS; r++)
        same = same && std::memcmp(&s.f.osd[r * FPV_OSD_COLS], &s.f.osd_canvas[r * FPV_OSD_MAX_COLS], FPV_OSD_COLS) == 0;
    CHECK(same, "osd is the canvas's top left");

    int chars = 0;
    for (int r = 0; r < 20; r++)
        for (int c = 0; c < 53; c++) {
            uint8_t g = s.f.osd_canvas[r * FPV_OSD_MAX_COLS + c];
            chars += g != 0 && g != ' ';
        }
    // a host that never asked for the HD font gets it in the analog font
    // (every renderer has that texture)
    const fpv_draw_data *dd = fpv_osd_draw_data(&s.f, 1920, 1080, FPV_OSD_STYLE_ANALOG);
    CHECK(dd && dd->list_count == 1 && dd->lists[0].command_count == 1 &&
              dd->lists[0].commands[0].texture_id == FPV_TEXTURE_OSD_FONT,
          "HD canvas in the analog font before the host asks for the HD one");
    fpv_texture hd{};
    CHECK(fpv_texture_get(FPV_TEXTURE_OSD_FONT_HD, &hd) == FPV_OK && hd.rgba && hd.width >= 16 * 24 &&
              hd.height >= 16 * 36,
          "HD font texture (%u x %u)", hd.width, hd.height);
    {
        size_t opaque = 0;
        for (size_t i = 3; hd.rgba && i < (size_t)hd.width * hd.height * 4; i += 4) opaque += hd.rgba[i] != 0;
        CHECK(opaque > 20000, "HD font has glyphs (%zu opaque texels)", opaque);
    }
    dd = fpv_osd_draw_data(&s.f, 1920, 1080, FPV_OSD_STYLE_ANALOG);
    CHECK(dd && dd->list_count == 1 && dd->lists[0].commands[0].texture_id == FPV_TEXTURE_OSD_FONT_HD &&
              dd->total_vertex_count == (uint32_t)chars * 4,
          "HD canvas: a quad per glyph of the HD font (%u vertices, %d glyphs)", dd ? dd->total_vertex_count : 0,
          chars);
    if (dd && dd->list_count) {
        // in a 16:9 box, inside the target, with smooth texture coordinates
        // inside the atlas
        const fpv_draw_list &l = dd->lists[0];
        float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
        bool uvIn = true;
        for (uint32_t v = 0; v < l.vertex_count; v++) {
            minX = std::min(minX, l.vertices[v].pos[0]), maxX = std::max(maxX, l.vertices[v].pos[0]);
            minY = std::min(minY, l.vertices[v].pos[1]), maxY = std::max(maxY, l.vertices[v].pos[1]);
            uvIn = uvIn && l.vertices[v].uv[0] > 0 && l.vertices[v].uv[0] < 1 && l.vertices[v].uv[1] > 0 &&
                   l.vertices[v].uv[1] < 1;
        }
        CHECK(minX >= 0 && maxX <= 1920 && minY >= 0 && maxY <= 1080 && maxX > 1920 * 0.8f, "HD quads on screen");
        CHECK(uvIn, "HD texture coordinates inside the atlas");
    }
    // a host built before osd_canvas: the same canvas, from libfpv's own frame
    {
        fpv_frame old = s.f;
        old.struct_size = (uint32_t)offsetof(fpv_frame, osd_canvas_cols);
        std::memset(old.osd_canvas, 0, sizeof(old.osd_canvas));
        old.osd_canvas_cols = old.osd_canvas_rows = 0;
        const fpv_draw_data *o = fpv_osd_draw_data(&old, 1920, 1080, FPV_OSD_STYLE_ANALOG);
        CHECK(o && o->total_vertex_count == (uint32_t)chars * 4, "an older host's frame draws the HD canvas (%u)",
              o ? o->total_vertex_count : 0);
    }
    // the CPU raster: smooth edges (more than the font's two colours) on the
    // right side too
    std::vector<uint8_t> img(960 * 540 * 4);
    CHECK(fpv_osd_render_rgba(&s.f, img.data(), 960, 540, 0, FPV_OSD_STYLE_ANALOG) == FPV_OK, "HD raster");
    size_t rightPx = 0, partial = 0;
    for (int y = 0; y < 540; y++)
        for (int x = 0; x < 960; x++) {
            uint8_t a = img[((size_t)y * 960 + x) * 4 + 3];
            rightPx += x > 768 && a;
            partial += a > 0 && a < 200;
        }
    CHECK(rightPx > 200 && partial > 200, "HD raster: right side %zu, anti-aliased %zu pixels", rightPx, partial);
    // the goggles' link warning: a yellow (weak) or red (lost) line along the
    // bottom of their 16:9 screen, only with the video noise effect on
    {
        fpv_frame w = s.f;
        w.video_feed.flags |= FPV_VIDEO_FEED_NOISE;
        const uint32_t colors[3] = {0, 0xEB00CCFFu, 0xEB2828EBu};
        for (uint32_t warning : {(uint32_t)FPV_VIDEO_LINK_WEAK, (uint32_t)FPV_VIDEO_LINK_LOST}) {
            w.video_link_warning = warning;
            const fpv_draw_data *b = fpv_osd_draw_data(&w, 1920, 1080, FPV_OSD_STYLE_ANALOG);
            bool bar = b && b->list_count == 2 && b->lists[1].vertex_count == 4 &&
                       b->lists[1].commands[0].texture_id == FPV_TEXTURE_OSD_FONT;
            CHECK(bar, "link warning %u: a line of its own", warning);
            if (bar) {
                const fpv_draw_vertex *v = b->lists[1].vertices;
                CHECK(v[0].color == colors[warning], "link warning %u: colour %08x", warning, v[0].color);
                CHECK(v[0].pos[0] <= 1 && v[2].pos[0] >= 1919 && v[2].pos[1] == 1080 && v[0].pos[1] >= 1070,
                      "link warning %u: along the bottom (%.0f,%.0f)-(%.0f,%.0f)", warning, v[0].pos[0], v[0].pos[1],
                      v[2].pos[0], v[2].pos[1]);
            }
            std::vector<uint8_t> px(320 * 180 * 4);
            fpv_osd_render_rgba(&w, px.data(), 320, 180, 0, FPV_OSD_STYLE_ANALOG);
            const uint8_t *bottom = &px[((size_t)179 * 320 + 160) * 4];
            CHECK(bottom[0] > 200 && bottom[3] > 200 && (warning == FPV_VIDEO_LINK_LOST ? bottom[1] < 80 : bottom[1] > 150),
                  "link warning %u in the raster: %u,%u,%u,%u", warning, bottom[0], bottom[1], bottom[2], bottom[3]);
        }
        w.video_feed.flags &= ~(uint32_t)FPV_VIDEO_FEED_NOISE;
        const fpv_draw_data *off = fpv_osd_draw_data(&w, 1920, 1080, FPV_OSD_STYLE_ANALOG);
        CHECK(off && off->list_count == 1, "no link warning with the noise effect off");
        w.video_feed.flags |= FPV_VIDEO_FEED_NOISE;
        w.struct_size = (uint32_t)offsetof(fpv_frame, video_link_warning);
        const fpv_draw_data *older = fpv_osd_draw_data(&w, 1920, 1080, FPV_OSD_STYLE_ANALOG);
        CHECK(older && older->list_count == 1, "no link warning for a host built before it");
    }
    // the crosshairs at their default place (row 9 of 20, columns 25 to 27)
    // are at the picture's very centre: their dot the most opaque pixel
    // around it, the vertical arm's gap at the dot's height
    {
        auto alpha = [&](int x, int y) { return (int)img[((size_t)y * 960 + x) * 4 + 3]; };
        int best = 0, bx = 0, by = 0;
        for (int y = 270 - 20; y < 270 + 20; y++)
            for (int x = 480 - 6; x < 480 + 6; x++)
                if (alpha(x, y) > best) best = alpha(x, y), bx = x, by = y;
        CHECK(best > 100 && std::abs(by - 270) <= 2 && std::abs(bx - 480) <= 2,
              "crosshair dot at the centre (%d, %d), alpha %d: expected (480, 270)", bx, by, best);
    }
    s.destroy();

    // an analog quad after it: 30 x 16 and PAL again
    Session a;
    a.spawn(p, "freestyler-5");
    a.run(5.0f);
    CHECK(a.f.osd_canvas_cols == 30 && a.f.osd_canvas_rows == 16, "analog canvas again (%u x %u)", a.f.osd_canvas_cols,
          a.f.osd_canvas_rows);
    CHECK(cli("get vcd_video_system\n").find("vcd_video_system = PAL") != std::string::npos, "PAL again");
    CHECK(pos("osd_vbat_pos") == shown(23, 2), "the 4:3 layout: %d", pos("osd_vbat_pos"));
    dd = fpv_osd_draw_data(&a.f, 1280, 720, FPV_OSD_STYLE_ANALOG);
    CHECK(dd && dd->list_count == 1 && dd->lists[0].commands[0].texture_id == FPV_TEXTURE_OSD_FONT,
          "analog canvas in the analog font");
    a.destroy();
}

// The whoops play the sound measured on a real one (the propeller's "sound",
// docs/DECISIONS.md D66), mostly hiss; the 5" keeps the generic drone, mostly
// its blades' beat. Told apart by how much the sound changes from sample to
// sample: 0.8 to 1.15 for the hiss, 0.2 to 0.45 for the same whoops with the
// generic sound.
void testMeasuredSound() {
    CHECK(fpv_audio_configure(48000, 2) == FPV_OK, "audio configure");
    fpv_audio_set_volume(1.0f);
    fpv_audio_set_beep_volume(0.0f);
    fpv_audio_set_wind_noise_volume(0.0f);
    std::vector<float> buf(960);
    for (const char *preset : {"betafpv-air65-ii", "fluid75", "freestyler-5"}) {
        Session s;
        float p[3] = {0, 0, 0};
        s.spawn(p, preset);
        s.run(0.3f);
        s.arm();
        s.rc.ch[2] = -0.1f;
        double sum = 0, second = 0;
        for (int i = 0; i < 100; i++) {
            s.run(0.01f);
            fpv_audio_read(buf.data(), 480);
            if (i < 40) continue;  // the last quad's sound glides away
            for (size_t k = 1; k + 1 < 480; k++) {
                double x = buf[2 * k], d = buf[2 * k - 2] - 2 * x + buf[2 * k + 2];
                sum += x * x, second += d * d;
            }
        }
        double bright = std::sqrt(second / std::fmax(sum, 1e-12));
        bool whoop = std::strcmp(preset, "freestyler-5") != 0;
        std::printf("    %s: brightness %.2f\n", preset, bright);
        CHECK(sum > 1e-4, "%s is heard", preset);
        CHECK(whoop ? bright > 0.6 : bright < 0.6, "%s plays the %s sound (%.2f)", preset, whoop ? "measured" : "generic",
              bright);
        s.destroy();
    }
    fpv_audio_set_beep_volume(0.1f);
    fpv_audio_set_wind_noise_volume(0.1f);
}

void testOsdAudioOverlay() {
    Session s;
    float p[3] = {0, 0, 0};
    s.spawn(p);
    // past the boot logo (4 s after a reboot) and the GPS coming alive, which
    // adds the GPS elements: the counts below compare a settled OSD
    s.run(5.0f);
    int chars = 0;
    for (uint8_t c : s.f.osd) chars += (c != 0 && c != ' ');
    CHECK(chars > 10, "Betaflight OSD has content (%d characters)", chars);
    CHECK(!(s.f.flags & FPV_DRONE_OSD_DISABLED), "OSD enabled by default");
    // the OSD disable switch (AUX6) blanks it and tells the host
    auto osdChars = [&] {
        int n = 0;
        for (uint8_t c : s.f.osd) n += (c != 0 && c != ' ');
        return n;
    };
    s.rc.ch[9] = 1;
    s.run(0.5f);
    CHECK(s.f.flags & FPV_DRONE_OSD_DISABLED, "OSD disabled flag on AUX6");
    CHECK(osdChars() == 0, "OSD blank while disabled (%d characters)", osdChars());
    s.rc.ch[9] = -1;
    s.run(0.5f);
    CHECK(!(s.f.flags & FPV_DRONE_OSD_DISABLED), "OSD disabled flag cleared");
    CHECK(osdChars() == chars, "OSD back after the switch (%d of %d characters)", osdChars(), chars);
    fpv_texture tex{};
    CHECK(fpv_texture_get(FPV_TEXTURE_OSD_FONT, &tex) == FPV_OK && tex.width > 0 && tex.rgba, "OSD font texture");
    {
        // the font loaded (embedded, or from libfpv-fonts/ in split builds):
        // each half of the atlas has opaque glyph pixels
        int opaque[2] = {0, 0};
        for (uint32_t y = 0; tex.rgba && y < tex.height; y++)
            for (uint32_t x = 0; x < tex.width; x++)
                if (tex.rgba[((size_t)y * tex.width + x) * 4 + 3] != 0) opaque[x < tex.width / 2 ? 0 : 1]++;
        CHECK(opaque[0] > 1000 && opaque[1] > 1000, "OSD font loaded (%d, %d opaque pixels)", opaque[0], opaque[1]);
    }
    for (int style = 0; style < 2; style++) {
        const fpv_draw_data *dd = fpv_osd_draw_data(&s.f, 1280, 720, (fpv_osd_style)style);
        // a quad per glyph, sampling its whole cell of the atlas
        CHECK(dd && dd->list_count == 1 && dd->total_index_count == (uint32_t)chars * 6,
              "OSD quads style %d (%u indices, %d glyphs)", style, dd ? dd->total_index_count : 0, chars);
        if (dd && dd->list_count) {
            const fpv_draw_list &l = dd->lists[0];
            CHECK(l.commands[0].texture_id == FPV_TEXTURE_OSD_FONT, "OSD texture id");
            bool wholeGlyph = true;
            for (uint32_t v = 0; v + 3 < l.vertex_count; v += 4) {
                const float du = (l.vertices[v + 2].uv[0] - l.vertices[v].uv[0]) * 192.0f;
                const float dv = (l.vertices[v + 2].uv[1] - l.vertices[v].uv[1]) * 288.0f;
                wholeGlyph = wholeGlyph && std::fabs(du - 12.0f) < 0.01f && std::fabs(dv - 18.0f) < 0.01f;
            }
            CHECK(wholeGlyph, "OSD quads each one whole glyph (style %d)", style);
        }
    }
    {
        // kept while the grid stays the same (the OSD redraws at 12 Hz, the
        // host at its frame rate); a changed character is drawn at once
        fpv_frame g = s.f;
        const fpv_draw_data *a = fpv_osd_draw_data(&g, 1280, 720, FPV_OSD_STYLE_ANALOG);
        const uint32_t before = a ? a->total_vertex_count : 0;
        const fpv_draw_data *b = fpv_osd_draw_data(&g, 1280, 720, FPV_OSD_STYLE_ANALOG);
        CHECK(b && b->total_vertex_count == before, "OSD quads kept for the same grid");
        int cell = -1;
        for (int i = 0; i < FPV_OSD_ROWS * FPV_OSD_COLS && cell < 0; i++)
            if (g.osd[i] == 0 || g.osd[i] == ' ') cell = i;
        CHECK(cell >= 0, "a blank OSD cell");
        if (cell >= 0) {
            g.osd[cell] = '8';
            const fpv_draw_data *c = fpv_osd_draw_data(&g, 1280, 720, FPV_OSD_STYLE_ANALOG);
            CHECK(c && c->total_vertex_count > before, "OSD quads rebuilt for a new character (%u, was %u)",
                  c ? c->total_vertex_count : 0, before);
            g.osd[cell] = ' ';
            const fpv_draw_data *d = fpv_osd_draw_data(&g, 1280, 720, FPV_OSD_STYLE_ANALOG);
            CHECK(d && d->total_vertex_count == before, "OSD quads rebuilt when it goes");
        }
    }
    std::vector<uint8_t> img(640 * 480 * 4);
    CHECK(fpv_osd_render_rgba(&s.f, img.data(), 640, 480, 0, FPV_OSD_STYLE_ANALOG) == FPV_OK, "OSD raster");
    size_t opaque = 0;
    for (size_t i = 3; i < img.size(); i += 4) opaque += img[i] != 0;
    CHECK(opaque > 500, "OSD raster has pixels (%zu)", opaque);

    // audio: silent when disarmed, motor sound when spinning
    CHECK(fpv_audio_configure(48000, 2) == FPV_OK, "audio configure");
    fpv_audio_set_volume(1.0f);  // full scale, so the check below does not follow the default volume
    std::vector<float> buf(4800 * 2);
    auto energy = [&] {
        fpv_audio_read(buf.data(), 4800);
        double e = 0;
        for (float v : buf) e += v * v;
        return e / buf.size();
    };
    energy();
    double quiet = energy();
    // wind noise alone (motors and beeps muted), the drone at rest on the
    // ground: the air over the camera's mic is the simulated wind's, so
    // still air is silent and a strong wind is heard without any throttle
    fpv_audio_set_volume(0.0f);
    fpv_audio_set_beep_volume(0.0f);
    fpv_audio_set_wind_noise_volume(1.0f);
    auto longEnergy = [&] {  // a second: the buffeting averages out
        double e = 0;
        for (int i = 0; i < 10; i++) e += energy();
        return e / 10;
    };
    double calm = longEnergy();
    fpv_wind w;
    fpv_wind_defaults(&w);
    w.velocity[0] = 15.0f;
    w.reference_height = 0.5f;  // near the ground the wind's profile would weaken it
    w.turbulence = 0;
    w.flags = FPV_WIND_NO_SHELTER;
    CHECK(fpv_wind_set(&w) == FPV_OK, "wind_set: %s", fpv_last_error());
    s.run(1.0f);
    energy();
    double windy = longEnergy();
    float air = std::sqrt(s.f.wind[0] * s.f.wind[0] + s.f.wind[1] * s.f.wind[1] + s.f.wind[2] * s.f.wind[2]);
    std::printf("    wind noise at rest: still air %.2e, %.1f m/s of wind %.2e\n", calm, air, windy);
    CHECK(calm < 1e-6, "no wind noise in still air at rest");
    CHECK(air > 10 && windy > 1e-4, "wind noise in the wind at rest (%.1f m/s, %.2e)", air, windy);
    fpv_wind_set(nullptr);
    s.run(1.0f);
    energy();
    double after = longEnergy();
    CHECK(after < windy * 0.01, "quiet again once the wind drops (%.2e)", after);
    fpv_audio_set_wind_noise_volume(0.1f);
    fpv_audio_set_beep_volume(0.1f);
    fpv_audio_set_volume(1.0f);
    s.arm();
    s.rc.ch[2] = 0.0f;
    s.run(0.5f);
    energy();
    double loud = energy();
    std::printf("    audio energy disarmed %.2e, flying %.2e\n", quiet, loud);
    CHECK(quiet < 1e-6, "silent when the motors are stopped");
    CHECK(loud > 1e-3, "motor sound when flying");
    for (float v : buf) {
        if (!(std::fabs(v) <= 1.0f)) {
            CHECK(false, "audio sample out of range %f", v);
            break;
        }
    }

    // overlay
    CHECK(fpv_overlay_render(0.016f) == nullptr, "closed overlay draws nothing");
    fpv_overlay_set_display(1280, 720, 1.0f);
    fpv_overlay_set_open(1);
    CHECK(fpv_overlay_wants_input(), "open overlay wants input");
    const fpv_draw_data *od = nullptr;
    for (int i = 0; i < 3; i++) od = fpv_overlay_render(0.016f);
    CHECK(od && od->total_vertex_count > 100, "overlay draw data (%u vertices)", od ? od->total_vertex_count : 0);
    CHECK(!fpv_overlay_wants_text(), "no text field has the focus on opening");
    bool fontCmd = false;
    for (uint32_t l = 0; od && l < od->list_count; l++)
        for (uint32_t c = 0; c < od->lists[l].command_count; c++) {
            const fpv_draw_cmd &cmd = od->lists[l].commands[c];
            fontCmd |= cmd.texture_id == FPV_TEXTURE_OVERLAY_FONT;
            CHECK(cmd.index_offset + cmd.index_count <= od->lists[l].index_count, "command within index buffer");
        }
    CHECK(fontCmd, "overlay uses its font texture");
    CHECK(fpv_texture_get(FPV_TEXTURE_OVERLAY_FONT, &tex) == FPV_OK && tex.width >= 256, "overlay font %ux%u", tex.width,
          tex.height);
    // host buttons render in the Fly tab; nothing is clicked yet
    fpv_overlay_set_action(7, "Move player here");
    fpv_overlay_set_action(7, "Move the player here");
    CHECK(fpv_overlay_render(0.016f) != nullptr, "renders with a host button");
    CHECK(fpv_overlay_poll_action() == 0, "no host button clicked");
    fpv_overlay_set_action(7, nullptr);
    CHECK(fpv_overlay_render(0.016f) != nullptr, "renders after removing the host button");
    // click through every tab (the tab bar is at the top of the centred window)
    for (int tab = 0; tab < 10; tab++) {
        fpv_overlay_mouse_move(0, 0);
        od = fpv_overlay_render(0.016f);
        CHECK(od != nullptr, "renders with tab %d", tab);
    }
    // the toggle key closes it; flight keys do not leak while it is open
    fpv_input_key(FPV_KEY_F8, 1);
    fpv_input_key(FPV_KEY_F8, 0);
    CHECK(!fpv_overlay_is_open(), "F8 closes the overlay");
    fpv_overlay_set_open(1);
    fpv_overlay_render(0.016f);
    fpv_input_key(FPV_KEY_ESCAPE, 1);
    fpv_input_key(FPV_KEY_ESCAPE, 0);
    CHECK(!fpv_overlay_is_open(), "Esc closes the overlay");
    // notices: the lost signal hint draws with the overlay closed and takes
    // no input; the runtime's dialog takes it, and Esc closes it
    fpv_overlay_preview_notice(FPV_OVERLAY_NOTICE_SIGNAL_LOST);
    CHECK(fpv_overlay_render(0.016f) != nullptr, "the lost signal hint draws with the overlay closed");
    CHECK(!fpv_overlay_wants_input(), "the lost signal hint takes no input");
    for (int i = 0; i < 50; i++) fpv_overlay_render(0.25f);
    CHECK(fpv_overlay_render(0.016f) == nullptr, "the lost signal hint goes after a while");
    fpv_overlay_preview_notice(FPV_OVERLAY_NOTICE_RUNTIME_MISSING);
    CHECK(fpv_overlay_wants_input(), "the runtime's dialog takes input");
    for (int i = 0; i < 2; i++) od = fpv_overlay_render(0.016f);
    CHECK(od && od->total_vertex_count > 100, "the runtime's dialog draws");
    fpv_input_key(FPV_KEY_ESCAPE, 1);
    fpv_overlay_render(0.016f);
    fpv_input_key(FPV_KEY_ESCAPE, 0);
    fpv_overlay_render(0.016f);
    CHECK(!fpv_overlay_wants_input() && !fpv_overlay_is_open(), "Esc closes the runtime's dialog, not the overlay");
    CHECK(fpv_overlay_render(0.016f) == nullptr, "nothing left to draw");
    s.destroy();
}

// --- the kamikaze feature -----------------------------------------------------------------

constexpr int kBomb = 10, kExplode = 11;  // AUX7, AUX8

int osdPosOf(const char *setting) {
    char *o = nullptr;
    fpv_cli_exec((std::string("get ") + setting + "\n").c_str(), &o);
    std::string text = o ? o : "";
    fpv_free(o);
    size_t at = text.find(std::string(setting) + " = ");
    return at == std::string::npos ? -1 : std::atoi(text.c_str() + at + std::strlen(setting) + 3);
}

bool osdHas(const fpv_frame &f, const char *text) {
    for (int r = 0; r < FPV_OSD_ROWS; r++) {
        std::string row((const char *)&f.osd[r * FPV_OSD_COLS], FPV_OSD_COLS);
        if (row.find(text) != std::string::npos) return true;
    }
    return false;
}

bool osdBlank(const fpv_frame &f) {
    for (int i = 0; i < FPV_OSD_ROWS * FPV_OSD_COLS; i++)
        if (f.osd[i] != ' ') return false;
    return true;
}

// libfpv's aiming dot (Betaflight font 0x09) in the OSD's centre
// the crosshairs' row: 7 of 16 rows, 6 of an NTSC camera's 13
bool osdAimDot(const fpv_frame &f) {
    const int col = FPV_OSD_COLS / 2 - 1;
    return f.osd[6 * FPV_OSD_COLS + col] == 0x09 || f.osd[7 * FPV_OSD_COLS + col] == 0x09;
}

fpv_kamikaze_state warhead(fpv_drone *d) {
    fpv_kamikaze_state k{};
    k.struct_size = sizeof k;
    fpv_kamikaze_get_state(d, &k);
    return k;
}

// Takes off in angle mode with a short climb, then throttles back to
// about a slow climb or hover, arm switch on.
void takeOff(Session &s, float seconds) {
    s.rc.ch[5] = 1;  // angle
    s.arm();
    s.rc.ch[2] = -0.2f;
    s.run(seconds);
    s.rc.ch[2] = -0.45f;
}

// Betaflight's post-flight stats cover the OSD (bomb line too) for 60 s
// after a disarm; pitch up dismisses them, as on a real quad.
void skipStats(Session &s) {
    s.rc.ch[1] = 1;
    s.run(0.2f);
    s.rc.ch[1] = 0;
    s.run(0.5f);
}

int drainDetonations(fpv_detonation *last = nullptr) {
    int n = 0;
    fpv_detonation d{};
    d.struct_size = sizeof d;
    while (fpv_kamikaze_next_detonation(&d)) {
        n++;
        if (last) *last = d;
        d.struct_size = sizeof d;
    }
    return n;
}

// The motors do not arm with the bomb arm switch on; after it is turned
// off, the arm switch must be cycled.
void testKamikazeArmingBlock() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(1.0f);  // past Betaflight's boot logo
    skipStats(s);  // an earlier test may have flown
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_SAFE, "new drone: warhead safe");
    CHECK(osdHas(s.f, "BOMB_SAFE"), "OSD shows BOMB_SAFE");
    s.rc.ch[kBomb] = 1;
    s.run(0.3f);
    s.arm();
    CHECK(!s.armed(), "does not arm with the bomb arm switch on");
    fpv_kamikaze_state k = warhead(s.drone);
    CHECK(k.flags & FPV_KAMIKAZE_BLOCKS_ARMING, "BLOCKS_ARMING set (flags %x)", k.flags);
    CHECK(k.warhead == FPV_WARHEAD_SAFE, "a disarmed drone does not arm its warhead (%d)", k.warhead);
    CHECK(std::strstr(s.f.arming_disable_text, "BOMB") != nullptr, "reports BOMB: \"%s\"", s.f.arming_disable_text);
    bool shown = false;
    s.run(1.0f, [&](float) { shown |= osdHas(s.f, "BOMB SW ON"); });
    CHECK(shown, "OSD warns BOMB SW ON");
    s.rc.ch[kBomb] = -1;  // bomb safe, arm switch still on
    s.run(0.5f);
    CHECK(!s.armed(), "still not armed until the arm switch is cycled");
    s.arm();
    CHECK(s.armed(), "arms after cycling the arm switch (%s)", s.f.arming_disable_text);
    CHECK(drainDetonations() == 0, "nothing exploded");
    s.destroy();
}

// In flight: bomb arm switch -> ARMING countdown -> live ("!ACTIVE!"); the
// warhead stays live when the motors disarm, and the fall detonates it.
void testKamikazeImpact() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(0.3f);
    drainDetonations();
    fpv_kamikaze_config cfg;
    fpv_kamikaze_config_defaults(&cfg);
    CHECK(cfg.arming_delay == 0.0f, "no arming delay by default (%.1f)", cfg.arming_delay);
    cfg.arming_delay = 2.0f;  // a short flight: this quad climbs fast
    fpv_kamikaze_set_config(&cfg);
    takeOff(s, 0.4f);
    CHECK(s.armed() && h.up(s.f.position) > 0.5f, "flying, %.1f m up", h.up(s.f.position));
    s.rc.ch[kBomb] = 1;
    s.run(0.45f);  // Betaflight redraws the OSD every ~0.3 s
    fpv_kamikaze_state k = warhead(s.drone);
    CHECK(k.warhead == FPV_WARHEAD_ARMING && k.arming_remaining > 1.5f && k.arming_remaining < 1.6f,
          "arming, %.2f s left (state %d)", k.arming_remaining, k.warhead);
    CHECK(osdHas(s.f, "ARMING 2"), "OSD counts down ARMING 2");
    // switching off during the countdown safes it
    s.rc.ch[kBomb] = -1;
    s.run(0.1f);
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_SAFE, "safed during the countdown");
    s.rc.ch[kBomb] = 1;
    s.run(2.5f);
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_ARMED, "live after the delay (%d)", warhead(s.drone).warhead);
    CHECK(osdHas(s.f, "!ACTIVE!"), "OSD shows !ACTIVE!");
    CHECK(drainDetonations() == 0, "nothing exploded in the air");
    float height = h.up(s.f.position);
    CHECK(height > 2, "high enough for the fall, %.1f m", height);
    s.rc.ch[4] = -1;  // motors off: it falls
    bool sawDisarmedLive = false;
    s.run(6.0f, [&](float) {
        if (!s.armed() && warhead(s.drone).warhead == FPV_WARHEAD_ARMED) sawDisarmedLive = true;
    });
    CHECK(sawDisarmedLive, "warhead stays live with the motors disarmed");
    fpv_detonation d{};
    CHECK(drainDetonations(&d) == 1, "one detonation");
    CHECK(d.cause == FPV_DETONATION_IMPACT, "cause impact (%d)", d.cause);
    CHECK(std::fabs(h.up(d.position)) < 0.3f, "exploded on the ground, %.2f m", h.up(d.position));
    CHECK(h.dir(d.normal, h.U) > 0.9f, "ground normal");
    CHECK(s.f.flags & FPV_DRONE_DETONATED, "DETONATED flag");
    CHECK(s.f.flags & FPV_DRONE_CRASHED, "CRASHED flag");
    CHECK(s.f.video.signal_strength == 0 && s.f.video.noise == 1, "no video signal");
    CHECK(s.f.motors[0].rpm < 1, "motors stopped (%.0f rpm)", s.f.motors[0].rpm);
    CHECK(warhead(s.drone).detonation_count >= 1, "counted");
    CHECK(osdBlank(s.f), "OSD blank after the explosion");
    float frozen[3];
    std::memcpy(frozen, s.f.position, sizeof frozen);
    s.rc.ch[4] = 1;
    s.rc.ch[kBomb] = -1;
    s.run(0.5f);
    CHECK(!s.armed(), "a destroyed drone does not arm");
    CHECK(std::fabs(s.f.position[1] - frozen[1]) < 1e-3f, "the wreck stays put");
    // repair = new drone with a new, safe warhead
    fpv_drone_repair(s.drone);
    fpv_drone_reset(s.drone, p, nullptr);
    s.rc.ch[kBomb] = 1;
    s.run(0.3f);
    k = warhead(s.drone);
    CHECK(k.warhead == FPV_WARHEAD_SAFE && !(s.f.flags & FPV_DRONE_DETONATED), "repaired: safe, not destroyed");
    s.rc.ch[kBomb] = -1;
    s.rc.ch[4] = -1;
    s.run(0.3f);
    s.arm();
    CHECK(s.armed(), "repaired drone arms (%s)", s.f.arming_disable_text);
    fpv_kamikaze_config_defaults(&cfg);
    fpv_kamikaze_set_config(&cfg);
    s.destroy();
}

// On an HD canvas the warhead's aiming dot is where the crosshairs' dot is:
// their centre cell (column 26, row 9 of 20), drawn half a row down as they
// are, so it lands on the picture's very centre.
void testKamikazeHdAimDot() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p, "freestyler-hd-5");
    s.run(0.3f);
    fpv_kamikaze_config cfg;
    fpv_kamikaze_config_defaults(&cfg);
    cfg.arming_delay = 1.0f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set config: %s", fpv_last_error());
    takeOff(s, 0.4f);
    s.rc.ch[kBomb] = 1;
    s.run(1.3f);
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_ARMED, "live after the 1 s delay");
    CHECK(s.f.osd_canvas_cols == 53 && s.f.osd_canvas_rows == 20, "HD canvas (%u x %u)", s.f.osd_canvas_cols,
          s.f.osd_canvas_rows);
    CHECK(s.f.osd_canvas[9 * FPV_OSD_MAX_COLS + 26] == 0x09, "aiming dot in the crosshairs' centre cell (26, 9)");
    std::vector<uint8_t> img(960 * 540 * 4);
    CHECK(fpv_osd_render_rgba(&s.f, img.data(), 960, 540, 0, FPV_OSD_STYLE_ANALOG) == FPV_OK, "HD raster");
    // the dot's centroid (its opaque pixels near the centre) on (480, 270),
    // as the crosshairs' dot is (osd_hd_canvas)
    double sx = 0, sy = 0, n = 0;
    for (int y = 270 - 30; y < 270 + 30; y++)
        for (int x = 480 - 20; x < 480 + 20; x++) {
            double a = img[((size_t)y * 960 + x) * 4 + 3] / 255.0;
            if (a < 0.5) continue;
            sx += (x + 0.5) * a, sy += (y + 0.5) * a, n += a;
        }
    CHECK(n > 3 && std::abs(sx / n - 480) < 1.0 && std::abs(sy / n - 270) < 1.0,
          "aiming dot at the centre (%.2f, %.2f): expected (480, 270)", n ? sx / n : 0.0, n ? sy / n : 0.0);
    fpv_kamikaze_config_defaults(&cfg);
    fpv_kamikaze_set_config(&cfg);
    s.destroy();
}

// The explode switch works only on a live warhead; host detonation too,
// unless forced. Without the bomb switch, crashes do not explode.
void testKamikazeExplodeSwitch() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(0.3f);
    drainDetonations();
    fpv_kamikaze_config cfg;
    fpv_kamikaze_config_defaults(&cfg);
    cfg.arming_delay = 1.0f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set config: %s", fpv_last_error());
    takeOff(s, 0.4f);
    s.rc.ch[kExplode] = 1;  // bomb safe: refused
    bool refused = false;
    s.run(1.2f, [&](float) { refused |= osdHas(s.f, "NOT ARMED"); });
    CHECK(refused, "OSD shows NOT ARMED");
    s.rc.ch[kExplode] = -1;
    CHECK(fpv_kamikaze_detonate(s.drone, 0) == FPV_ERROR_NOT_FOUND, "host detonation refused while safe");
    CHECK(drainDetonations() == 0 && !(s.f.flags & FPV_DRONE_DETONATED), "nothing exploded");
    s.rc.ch[kBomb] = 1;
    s.run(1.3f);
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_ARMED, "live after the 1 s delay");
    CHECK(osdAimDot(s.f), "aiming dot in the centre while live");
    s.rc.ch[kExplode] = 1;
    for (int i = 0; i < 10 && warhead(s.drone).warhead != FPV_WARHEAD_IGNITING; i++) s.run(0.01f);
    s.run(0.01f);
    // the fuse is lit: motors cut, "!...BOOM...!" alone on the OSD, the blast 0.075 s later
    fpv_kamikaze_state k = warhead(s.drone);
    CHECK(k.warhead == FPV_WARHEAD_IGNITING && k.ignition_remaining > 0.0f && k.ignition_remaining < 0.075f,
          "igniting, %.3f s left (state %d)", k.ignition_remaining, k.warhead);
    CHECK(drainDetonations() == 0 && !(s.f.flags & FPV_DRONE_DETONATED), "no blast yet");
    CHECK(osdHas(s.f, "!...BOOM...!") && !osdHas(s.f, "!ACTIVE!") && !osdAimDot(s.f), "OSD shows only !...BOOM...!");
    float rpm = 0;
    for (const fpv_motor_state &m : s.f.motors) rpm = std::max(rpm, m.rpm);
    CHECK(rpm < 1, "motors cut while igniting (%.0f rpm)", rpm);
    CHECK(s.f.video.signal_strength > 0, "video still on while igniting");
    s.rc.ch[kExplode] = -1;  // too late: nothing stops it
    s.rc.ch[kBomb] = -1;
    bool boom = false;
    s.run(0.25f, [&](float) { boom |= osdBlank(s.f); });
    fpv_detonation d{};
    CHECK(drainDetonations(&d) == 1 && d.cause == FPV_DETONATION_SWITCH, "explode switch detonates (cause %d)", d.cause);
    CHECK(h.up(d.position) > 0.5f, "in the air, %.1f m", h.up(d.position));
    CHECK(boom, "OSD blank after the explosion");

    // forced host detonation of a safe warhead
    fpv_drone_repair(s.drone);
    fpv_drone_reset(s.drone, p, nullptr);
    s.rc.ch[kBomb] = s.rc.ch[kExplode] = -1;
    s.run(0.3f);
    CHECK(fpv_kamikaze_detonate(s.drone, 1) == FPV_OK, "forced detonation");
    s.run(0.05f);
    CHECK(drainDetonations(&d) == 1 && d.cause == FPV_DETONATION_HOST, "host cause (%d)", d.cause);
    CHECK(s.f.flags & FPV_DRONE_DETONATED, "destroyed");

    // a crash with the bomb safe does not explode
    fpv_drone_repair(s.drone);
    fpv_drone_reset(s.drone, p, nullptr);
    s.rc.ch[4] = -1;
    s.run(0.3f);
    takeOff(s, 0.4f);
    s.rc.ch[4] = -1;
    s.run(5.0f);
    CHECK(drainDetonations() == 0 && !(s.f.flags & FPV_DRONE_DETONATED), "safe crash: no explosion");
    fpv_kamikaze_config_defaults(&cfg);
    fpv_kamikaze_set_config(&cfg);
    s.destroy();
}

// A contact fuse: a light tap on the ground sets it off, resting does not.
void testKamikazeGroundTap() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    s.run(0.3f);
    drainDetonations();
    s.arm();  // motors idle on the ground
    s.rc.ch[kBomb] = 1;
    s.run(3.5f);
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_ARMED, "live on the ground (%d)", warhead(s.drone).warhead);
    s.run(1.0f);
    CHECK(drainDetonations() == 0 && !(s.f.flags & FPV_DRONE_DETONATED), "resting on the ground does not fire it");
    float up[3];
    h.pos(0, 0.03f, 0, up);  // a 3 cm drop: ~0.75 m/s, below the reported-impact speed
    // a less sensitive fuse (the overlay's "Impact fuse") ignores the tap
    fpv_kamikaze_config cfg;
    fpv_kamikaze_config_defaults(&cfg);
    CHECK(std::fabs(cfg.min_impact_speed - 0.25f) < 1e-4f, "default fuse 0.25 m/s (%.2f)", cfg.min_impact_speed);
    cfg.min_impact_speed = 2.0f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set fuse: %s", fpv_last_error());
    fpv_drone_reset(s.drone, up, nullptr);
    s.run(0.5f);
    CHECK(drainDetonations() == 0, "a 2 m/s fuse ignores the tap");
    cfg.min_impact_speed = 0.01f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_ERROR_INVALID_ARGUMENT, "fuse below 0.1 m/s refused");
    // the ending duration (the overlay's "Ending"): stored for the game, kept by older hosts
    fpv_kamikaze_config_defaults(&cfg);
    CHECK(cfg.ending_duration == 2.0f, "default ending 2 s (%.1f)", cfg.ending_duration);
    cfg.ending_duration = 5.0f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set ending: %s", fpv_last_error());
    fpv_kamikaze_config_defaults(&cfg);
    cfg.struct_size = offsetof(fpv_kamikaze_config, ending_duration);  // a host built before it
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set an old config: %s", fpv_last_error());
    fpv_kamikaze_config got{};
    got.struct_size = sizeof got;
    CHECK(fpv_kamikaze_get_config(&got) == FPV_OK && got.ending_duration == 5.0f,
          "an old host keeps the player's ending (%.1f)", got.ending_duration);
    cfg.struct_size = sizeof cfg;
    cfg.ending_duration = 31.0f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_ERROR_INVALID_ARGUMENT, "ending over 30 s refused");
    // the ignition delay (the overlay's, in ms): 0.075 s by default, 0..1 s, kept by older hosts
    fpv_kamikaze_config_defaults(&cfg);
    CHECK(cfg.ignition_delay == 0.075f, "default ignition delay 0.075 s (%.2f)", cfg.ignition_delay);
    cfg.ignition_delay = 1.5f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_ERROR_INVALID_ARGUMENT, "ignition delay over 1 s refused");
    cfg.ignition_delay = 0.6f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set ignition delay: %s", fpv_last_error());
    fpv_kamikaze_config_defaults(&cfg);
    cfg.struct_size = offsetof(fpv_kamikaze_config, ignition_delay);
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set an old config: %s", fpv_last_error());
    got.struct_size = sizeof got;
    CHECK(fpv_kamikaze_get_config(&got) == FPV_OK && got.ignition_delay == 0.6f,
          "an old host keeps the player's ignition delay (%.2f)", got.ignition_delay);
    fpv_kamikaze_config_defaults(&cfg);
    cfg.ignition_delay = 0;  // the blast on the touch itself
    fpv_kamikaze_set_config(&cfg);
    fpv_drone_reset(s.drone, up, nullptr);
    uint32_t reported = 0;
    bool ignited = false;
    s.run(0.5f, [&](float) {
        reported += s.f.impact_count;
        ignited |= warhead(s.drone).warhead == FPV_WARHEAD_IGNITING;
    });
    fpv_detonation d{};
    CHECK(drainDetonations(&d) == 1 && d.cause == FPV_DETONATION_IMPACT, "a tap on the ground detonates");
    CHECK(!ignited, "0 ms: no ignition, the blast at once");
    CHECK(reported == 0, "too soft for fpv_frame.impacts (%u reported)", reported);
    fpv_kamikaze_config_defaults(&cfg);
    fpv_kamikaze_set_config(&cfg);
    s.destroy();
}

// Without the bomb installed the drone is a plain quad; installed, it is
// live at once (no arming delay by default), its OSD line is a Betaflight
// element, and it is saved per quad: the next drone of the quad carries it,
// another quad does not, and it survives a restart.
void testKamikazeInstall() {
    g_bomb = -1;  // this test installs it itself
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    float p[3];
    h.pos(0, 0, 0, p);
    auto cli = [](const char *cmd) {
        char *o = nullptr;
        fpv_cli_exec(cmd, &o);
        fpv_free(o);
    };
    CHECK(fpv_kamikaze_set_installed(0) == FPV_OK && !fpv_kamikaze_is_installed(), "uninstalled");
    Session s;
    s.spawn(p);
    s.run(0.5f);
    drainDetonations();
    fpv_kamikaze_state k = warhead(s.drone);
    CHECK(!(k.flags & FPV_KAMIKAZE_INSTALLED) && k.payload_mass == 0, "no bomb, no payload (%.3f kg)", k.payload_mass);
    CHECK(!osdHas(s.f, "BOMB_SAFE") && !osdHas(s.f, "CUSTOM"), "no bomb OSD");
    s.rc.ch[kBomb] = 1;
    s.run(0.2f);
    takeOff(s, 0.4f);
    CHECK(s.armed(), "arms with the bomb arm switch on (%s)", s.f.arming_disable_text);
    s.rc.ch[kExplode] = 1;
    s.run(0.5f);
    k = warhead(s.drone);
    CHECK(k.warhead == FPV_WARHEAD_SAFE && !(k.flags & FPV_KAMIKAZE_BOMB_SWITCH), "switches ignored (%d, %x)", k.warhead,
          k.flags);
    CHECK(!osdHas(s.f, "NOT ARMED") && !osdHas(s.f, "!ACTIVE!"), "nothing on the OSD");
    CHECK(fpv_kamikaze_detonate(s.drone, 1) == FPV_ERROR_NOT_FOUND, "nothing to detonate");
    CHECK(drainDetonations() == 0, "nothing exploded");
    s.rc.ch[kExplode] = -1;

    // installed in flight, with the bomb switch left on: it must be cycled
    CHECK(fpv_kamikaze_set_installed(1) == FPV_OK && fpv_kamikaze_is_installed(), "installed");
    s.run(0.3f);
    k = warhead(s.drone);
    CHECK((k.flags & FPV_KAMIKAZE_INSTALLED) && k.payload_mass > 0, "carries the payload (%.3f kg)", k.payload_mass);
    CHECK(k.warhead == FPV_WARHEAD_SAFE && (k.flags & FPV_KAMIKAZE_NEEDS_SWITCH_CYCLE), "switch left on: safe");
    s.rc.ch[kBomb] = -1;
    s.run(0.1f);
    s.rc.ch[kBomb] = 1;
    s.run(0.5f);
    CHECK(warhead(s.drone).warhead == FPV_WARHEAD_ARMED, "live at once (%d)", warhead(s.drone).warhead);
    CHECK(osdHas(s.f, "!ACTIVE!"), "OSD shows !ACTIVE!");
    // the OSD line is the custom message 1 element: it moves, and the OSD
    // disable switch hides it
    cli("set osd_custom_msg0_pos = 2338\nsave");  // column 2, row 9: free in the NTSC and PAL layouts
    s.run(0.5f);
    std::string row9((const char *)&s.f.osd[9 * FPV_OSD_COLS], FPV_OSD_COLS);
    CHECK(row9.find("!ACTIVE!") != std::string::npos, "moved to row 9: \"%s\"", row9.c_str());
    s.rc.ch[9] = 1;
    s.run(0.5f);
    CHECK(!osdHas(s.f, "!ACTIVE!"), "hidden by the OSD disable switch");
    CHECK(osdAimDot(s.f), "the aiming dot stays with the OSD disabled");
    s.rc.ch[9] = -1;
    // removed: safe and light again
    fpv_kamikaze_set_installed(0);
    s.run(0.2f);
    k = warhead(s.drone);
    CHECK(k.warhead == FPV_WARHEAD_SAFE && k.payload_mass == 0, "removed: safe, no payload (%d)", k.warhead);
    CHECK(drainDetonations() == 0, "nothing exploded");
    s.destroy();

    // kept for the next drone
    fpv_kamikaze_set_installed(1);
    Session s2;
    s2.spawn(p);
    s2.run(1.0f);
    skipStats(s2);  // the first drone flew: Betaflight shows its stats
    k = warhead(s2.drone);
    CHECK((k.flags & FPV_KAMIKAZE_INSTALLED) && k.payload_mass > 0, "a new drone carries it too");
    CHECK(osdHas(s2.f, "BOMB_SAFE"), "OSD shows BOMB_SAFE");

    // per quad: another quad has none, and switching back brings it again
    CHECK(fpv_drone_set_preset(s2.drone, "propeater-5") == FPV_OK, "set preset: %s", fpv_last_error());
    s2.run(0.3f);
    k = warhead(s2.drone);
    CHECK(!fpv_kamikaze_is_installed() && !(k.flags & FPV_KAMIKAZE_INSTALLED) && k.payload_mass == 0,
          "another quad has no bomb (%.3f kg)", k.payload_mass);
    CHECK(fpv_drone_set_preset(s2.drone, "freestyler-5") == FPV_OK, "set preset: %s", fpv_last_error());
    s2.run(0.3f);
    k = warhead(s2.drone);
    CHECK(fpv_kamikaze_is_installed() && (k.flags & FPV_KAMIKAZE_INSTALLED) && k.payload_mass > 0,
          "back on the first quad, it carries it again");
    s2.destroy();

    // saved: a restart keeps it on that quad only
    fpv_global_terminate();
    init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(Host(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1)), 100, 0));
    Session s3;
    s3.spawn(p, "propeater-5");
    s3.run(0.3f);
    CHECK(!fpv_kamikaze_is_installed(), "after a restart the other quad still has none");
    s3.destroy();
    s3.spawn(p);
    s3.run(0.3f);
    k = warhead(s3.drone);
    CHECK(fpv_kamikaze_is_installed() && (k.flags & FPV_KAMIKAZE_INSTALLED) && k.payload_mass > 0,
          "after a restart the quad still carries it");
    s3.destroy();
}

// The payload is real weight: reported, configurable, and it slows the climb.
void testKamikazePayload() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    float p[3];
    h.pos(0, 0, 0, p);
    fpv_kamikaze_config cfg;
    auto climb = [&](float payloadKg, float &total) {
        fpv_kamikaze_config_defaults(&cfg);
        cfg.payload_mass = payloadKg;
        CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set payload: %s", fpv_last_error());
        Session s;
        s.spawn(p);
        s.run(0.5f);
        fpv_kamikaze_state k = warhead(s.drone);
        total = k.total_mass;
        if (payloadKg >= 0)
            CHECK(std::fabs(k.payload_mass - payloadKg) < 1e-4f, "payload %.3f kg reported (%.3f)", payloadKg, k.payload_mass);
        CHECK(std::fabs(h.up(s.f.position)) < 0.15f, "rests on its payload, %.3f m", h.up(s.f.position));
        s.rc.ch[5] = 1;
        s.arm();
        s.rc.ch[2] = 0.0f;
        s.run(0.8f);
        float up = h.up(s.f.position);
        s.destroy();
        return up;
    };
    float autoTotal = 0, bareTotal = 0, heavyTotal = 0;
    climb(-1, autoTotal);
    fpv_kamikaze_config got{};
    got.struct_size = sizeof got;
    CHECK(fpv_kamikaze_get_config(&got) == FPV_OK && got.payload_mass < 0, "automatic payload by default");
    float bare = climb(0, bareTotal);
    float heavy = climb(0.4f, heavyTotal);
    CHECK(autoTotal > bareTotal * 1.5f, "automatic payload is 60%% of the quad: %.3f vs %.3f kg", autoTotal, bareTotal);
    CHECK(std::fabs(heavyTotal - bareTotal - 0.4f) < 1e-3f, "all-up mass %.3f = %.3f + 0.4", heavyTotal, bareTotal);
    CHECK(heavy < bare * 0.8f, "the loaded drone climbs less: %.1f m vs %.1f m", heavy, bare);
    fpv_kamikaze_config_defaults(&cfg);
    fpv_kamikaze_set_config(&cfg);
}

// The ending options (view, duration, then): stored for the game, saved in
// settings.json, kept by older hosts, and limited to what the host can do.
void testKamikazeEnding() {
    auto get = [] {
        fpv_kamikaze_config c{};
        c.struct_size = sizeof c;
        CHECK(fpv_kamikaze_get_config(&c) == FPV_OK, "get config: %s", fpv_last_error());
        return c;
    };
    auto settingsText = [] {
        std::ifstream in(std::filesystem::path(g_dataDir) / "settings.json");
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    auto reinit = [] {
        fpv_global_terminate();
        init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    };
    const uint32_t allViews = 0x3, allThens = 0x7;
    fpv_kamikaze_config cfg;
    fpv_kamikaze_config_defaults(&cfg);
    CHECK(cfg.ending_view == FPV_KAMIKAZE_VIEW_SIGNAL_LOST && cfg.ending_then == FPV_KAMIKAZE_THEN_RESPAWN &&
              cfg.ending_duration == 2.0f,
          "defaults: signal lost, 2 s, respawn (%u, %.1f, %u)", cfg.ending_view, cfg.ending_duration, cfg.ending_then);
    cfg.ending_view = FPV_KAMIKAZE_VIEW_CUTSCENE;
    cfg.ending_then = FPV_KAMIKAZE_THEN_RECALL;
    cfg.ending_duration = 0;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set ending: %s", fpv_last_error());
    fpv_kamikaze_config c = get();
    CHECK(c.ending_view == FPV_KAMIKAZE_VIEW_CUTSCENE && c.ending_then == FPV_KAMIKAZE_THEN_RECALL &&
              c.ending_duration == 0,
          "cutscene, 0 s, recall (%u, %.1f, %u)", c.ending_view, c.ending_duration, c.ending_then);
    // a host built before the view and then fields keeps the player's
    fpv_kamikaze_config_defaults(&cfg);
    cfg.struct_size = offsetof(fpv_kamikaze_config, ending_view);
    cfg.ending_duration = 4.0f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_OK, "set an old config: %s", fpv_last_error());
    c = get();
    CHECK(c.ending_view == FPV_KAMIKAZE_VIEW_CUTSCENE && c.ending_then == FPV_KAMIKAZE_THEN_RECALL &&
              c.ending_duration == 4.0f,
          "an old host keeps the player's view and then (%u, %.1f, %u)", c.ending_view, c.ending_duration,
          c.ending_then);
    fpv_kamikaze_config older{};
    older.struct_size = offsetof(fpv_kamikaze_config, ending_view);
    CHECK(fpv_kamikaze_get_config(&older) == FPV_OK && older.struct_size == offsetof(fpv_kamikaze_config, ending_view),
          "an old host reads the old size (%u)", older.struct_size);
    cfg = get();
    cfg.ending_view = 2;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_ERROR_INVALID_ARGUMENT, "unknown view refused");
    cfg.ending_view = FPV_KAMIKAZE_VIEW_CUTSCENE;
    cfg.ending_then = 3;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_ERROR_INVALID_ARGUMENT, "unknown then refused");
    cfg.ending_then = FPV_KAMIKAZE_THEN_RECALL;
    cfg.ending_duration = 30.5f;
    CHECK(fpv_kamikaze_set_config(&cfg) == FPV_ERROR_INVALID_ARGUMENT, "duration over 30 s refused");

    // saved in settings.json, by name
    std::string text = settingsText();
    CHECK(text.find("\"cutscene\"") != std::string::npos && text.find("\"recall\"") != std::string::npos,
          "settings.json has the view and then by name");
    reinit();
    c = get();
    CHECK(c.ending_view == FPV_KAMIKAZE_VIEW_CUTSCENE && c.ending_then == FPV_KAMIKAZE_THEN_RECALL &&
              c.ending_duration == 4.0f,
          "kept across a restart (%u, %.1f, %u)", c.ending_view, c.ending_duration, c.ending_then);

    // a host without the cutscene nor recall (the standalone example)
    CHECK(fpv_kamikaze_set_ending_support(1u << FPV_KAMIKAZE_VIEW_SIGNAL_LOST,
                                          (1u << FPV_KAMIKAZE_THEN_RESPAWN) | (1u << FPV_KAMIKAZE_THEN_NOTHING),
                                          FPV_KAMIKAZE_VIEW_SIGNAL_LOST, FPV_KAMIKAZE_THEN_NOTHING) == FPV_OK,
          "set support: %s", fpv_last_error());
    c = get();
    CHECK(c.ending_view == FPV_KAMIKAZE_VIEW_SIGNAL_LOST && c.ending_then == FPV_KAMIKAZE_THEN_NOTHING,
          "unsupported choices read back as the host's defaults (%u, %u)", c.ending_view, c.ending_then);
    fpv_kamikaze_config_defaults(&cfg);
    CHECK(cfg.ending_then == FPV_KAMIKAZE_THEN_NOTHING, "defaults use the host's then (%u)", cfg.ending_then);
    // ... without forgetting them: a host that supports them sees them again
    CHECK(fpv_kamikaze_set_ending_support(allViews, allThens, FPV_KAMIKAZE_VIEW_SIGNAL_LOST,
                                          FPV_KAMIKAZE_THEN_NOTHING) == FPV_OK,
          "set support: %s", fpv_last_error());
    c = get();
    CHECK(c.ending_view == FPV_KAMIKAZE_VIEW_CUTSCENE && c.ending_then == FPV_KAMIKAZE_THEN_RECALL,
          "a supported saved choice wins over the host default (%u, %u)", c.ending_view, c.ending_then);
    // a player who never chose gets the host's default, even if it supports others
    fpv_global_terminate();
    std::ofstream(std::filesystem::path(g_dataDir) / "settings.json") << "{}";
    init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    CHECK(fpv_kamikaze_set_ending_support(allViews, allThens, FPV_KAMIKAZE_VIEW_CUTSCENE,
                                          FPV_KAMIKAZE_THEN_NOTHING) == FPV_OK,
          "set support: %s", fpv_last_error());
    c = get();
    CHECK(c.ending_view == FPV_KAMIKAZE_VIEW_CUTSCENE && c.ending_then == FPV_KAMIKAZE_THEN_NOTHING,
          "no saved choice: the host's defaults (%u, %u)", c.ending_view, c.ending_then);
    CHECK(settingsText().find("kamikazeEndingThen") == std::string::npos, "nothing saved for a default");
    // signal lost and nothing are always possible; defaults must be supported
    CHECK(fpv_kamikaze_set_ending_support(0, 0, FPV_KAMIKAZE_VIEW_SIGNAL_LOST, FPV_KAMIKAZE_THEN_NOTHING) == FPV_OK,
          "empty masks still allow signal lost and nothing: %s", fpv_last_error());
    CHECK(fpv_kamikaze_set_ending_support(0, 0, FPV_KAMIKAZE_VIEW_CUTSCENE, FPV_KAMIKAZE_THEN_NOTHING) ==
              FPV_ERROR_INVALID_ARGUMENT,
          "unsupported default view refused");
    CHECK(fpv_kamikaze_set_ending_support(0, 0, FPV_KAMIKAZE_VIEW_SIGNAL_LOST, FPV_KAMIKAZE_THEN_RESPAWN) ==
              FPV_ERROR_INVALID_ARGUMENT,
          "unsupported default then refused");
    CHECK(fpv_kamikaze_set_ending_support(allViews, allThens, 5, 0) == FPV_ERROR_INVALID_ARGUMENT,
          "unknown default view refused");

    // back to the defaults for the other tests
    fpv_kamikaze_set_ending_support(allViews, allThens, FPV_KAMIKAZE_VIEW_SIGNAL_LOST, FPV_KAMIKAZE_THEN_RESPAWN);
    fpv_kamikaze_config_defaults(&cfg);
    fpv_kamikaze_set_config(&cfg);
    loadWorld(makeLevel(Host(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1)), 100, 0));
}

struct Test {
    const char *name;
    std::function<void()> fn;
};

// --- flight recording and replay (D52) --------------------------------------------------

// A short flight, every live frame kept: arm, climb and roll for 3 s, land
// with the throttle cut, disarm, and wait out the recorder's post-roll.
// The game's data (a frame counter) goes with each frame.
RecordedFlight flyAndRecord(Session &s) {
    RecordedFlight out;
    float p[3] = {0, 0, 0};
    s.spawn(p);
    s.run(0.5f);
    s.arm();
    CHECK(s.armed(), "armed for the recording");
    uint32_t counter = 1000;
    auto fly = [&](float seconds, float thr, float roll) {
        s.rc.ch[0] = roll;
        s.rc.ch[2] = thr;
        int n = (int)std::lround(seconds / 0.01f);
        for (int i = 0; i < n; i++) {
            counter++;
            fpv_record_host_data(7, &counter, sizeof counter);
            s.rc.send();
            fpv_step(0.01f);
            fpv_drone_tick(s.drone, 0.01f, &s.f);
            out.frames.push_back(s.f);
            out.hostData.push_back(counter);
        }
    };
    fly(1.5f, 0.1f, 0.0f);
    fly(1.5f, -0.1f, 0.25f);
    fly(1.5f, -1.0f, 0.0f);
    s.rc.ch[4] = -1;  // disarm
    fly(2.5f, -1.0f, 0.0f);
    CHECK(!s.armed(), "disarmed");
    return out;
}

void testReplayRoundTrip() {
    Session s;
    RecordedFlight live = flyAndRecord(s);
    // saved when the drone disarmed (after its post-roll)
    CHECK(fpv_recording_count() == 1, "one flight saved (%u)", fpv_recording_count());
    fpv_recording *rec = nullptr;
    CHECK(fpv_recording_open(nullptr, &rec) == FPV_OK, "the last flight opens: %s", fpv_last_error());
    if (!rec) return;
    fpv_recording_info info{};
    info.struct_size = sizeof info;
    CHECK(fpv_recording_get_info(rec, &info) == FPV_OK, "info");
    std::printf("    %.2f s, %u markers, %llu bytes, quad \"%s\", %s\n", info.duration, info.marker_count,
                (unsigned long long)info.file_size, info.quad, info.path);
    CHECK(info.duration > 4.5 && info.duration < 9, "the flight with its pre- and post-roll (%.2f s)", info.duration);
    CHECK(info.file_size > 0 && std::string(info.libfpv_version) == fpv_version_string(), "file and version");
    bool arm = false, disarm = false;
    for (uint32_t i = 0; i < info.marker_count; i++) {
        fpv_recording_marker m;
        fpv_recording_get_marker(rec, i, &m);
        arm |= m.kind == FPV_MARKER_ARM;
        disarm |= m.kind == FPV_MARKER_DISARM;
        CHECK(m.time >= 0 && m.time <= info.duration, "marker %u in the flight", i);
    }
    CHECK(arm && disarm, "arm and disarm on the timeline");
    // Betaflight's blackbox log of it, next to it: one whole log (its
    // header, then its end at the disarm)
    {
        std::string bbl(info.path);
        bbl = bbl.substr(0, bbl.find_last_of('.')) + ".bbl";
        std::ifstream in(bbl, std::ios::binary);
        std::string log((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        CHECK((info.flags & FPV_RECORDING_BLACKBOX) != 0, "the recording says it has a blackbox log");
        CHECK(log.rfind("H Product:Blackbox flight data recorder", 0) == 0, "the .bbl starts with its header (%zu bytes)",
              log.size());
        CHECK(log.find("End of log") != std::string::npos, "the .bbl ends the log at the disarm");
        CHECK(log.size() > 20000, "the .bbl holds the flight's frames (%zu bytes)", log.size());
    }

    // The replay matches the live frames: pose, OSD, motors, flags.
    static fpv_frame f, g;
    f.struct_size = sizeof f;
    fpv_replay_sample(rec, 0, nullptr, &f);
    const double start = f.sim_time;
    int compared = 0, poseOff = 0, osdOff = 0;
    float worstPos = 0;
    for (size_t k = 0; k < live.frames.size(); k += 7) {
        const fpv_frame &l = live.frames[k];
        double t = l.sim_time - start;
        if (t < 0 || t > info.duration) continue;
        f.struct_size = sizeof f;
        CHECK(fpv_replay_sample(rec, t, nullptr, &f) == FPV_OK, "sample at %.2f", t);
        CHECK((f.flags & FPV_DRONE_REPLAY) && f.replay_time == t, "a replay frame");
        float d = 0;
        for (int i = 0; i < 3; i++) d = std::max(d, std::fabs(f.position[i] - l.position[i]));
        float qd = std::fabs(f.rotation[0] * l.rotation[0] + f.rotation[1] * l.rotation[1] +
                             f.rotation[2] * l.rotation[2] + f.rotation[3] * l.rotation[3]);
        worstPos = std::max(worstPos, d);
        if (d > 0.01f || qd < 0.9999f) poseOff++;
        if (std::memcmp(f.osd, l.osd, sizeof f.osd) != 0) osdOff++;
        CHECK((f.flags & FPV_DRONE_ARMED) == (l.flags & FPV_DRONE_ARMED), "armed as live at %.2f", t);
        CHECK(std::fabs(f.camera.fov_y_degrees - l.camera.fov_y_degrees) < 1e-3f && f.camera_kind == FPV_CAMERA_FPV,
              "the goggles' camera at %.2f", t);
        for (int i = 0; i < 3; i++)
            CHECK(std::fabs(f.camera.position[i] - l.camera.position[i]) < 0.01f, "the camera where it was at %.2f", t);
        for (int m = 0; m < 4; m++)
            CHECK(std::fabs(f.motors[m].rpm - l.motors[m].rpm) <= 0.02f * std::fabs(l.motors[m].rpm) + 50,
                  "motor %d rpm %.0f, live %.0f at %.2f", m, f.motors[m].rpm, l.motors[m].rpm, t);
        uint32_t got = 0;
        CHECK(fpv_replay_host_data(rec, t, 7, &got, sizeof got) == sizeof got && got == live.hostData[k],
              "the game's data at %.2f: %u, sent %u", t, got, live.hostData[k]);
        compared++;
    }
    std::printf("    %d frames compared, worst position %.4f m\n", compared, worstPos);
    CHECK(compared > 50, "most of the flight compared (%d)", compared);
    CHECK(poseOff == 0, "%d frames' pose differ from the live ones", poseOff);
    CHECK(osdOff == 0, "%d frames' OSD differ from the live ones", osdOff);
    CHECK(fpv_replay_host_data(rec, 0, 99, nullptr, 0) == 0, "no data under another tag");

    // Every replay of a file is the same: sampled twice, opened twice.
    fpv_recording *again = nullptr;
    CHECK(fpv_recording_open(info.path, &again) == FPV_OK, "opens by path");
    for (double t : {0.0, 1.234, 2.5, info.duration * 0.9}) {
        f.struct_size = g.struct_size = sizeof f;
        fpv_replay_sample(rec, t, nullptr, &f);
        fpv_replay_sample(again, t, nullptr, &g);
        CHECK(std::memcmp(&f, &g, sizeof f) == 0, "the same frame at %.3f s, every time", t);
    }

    // The free camera: clean (no OSD, no feed); sampled, the chase camera
    // (a game sampling a replay flies its own).
    fpv_replay_options o;
    fpv_replay_options_defaults(&o);
    CHECK(o.struct_size == sizeof o && o.camera == FPV_CAMERA_FPV, "the player's replay camera: %u", o.camera);
    o.camera = FPV_CAMERA_FREE;
    f.struct_size = sizeof f;
    CHECK(fpv_replay_sample(rec, 2.5, &o, &f) == FPV_OK, "the free camera");
    {
        bool blank = true;
        for (uint8_t c : f.osd) blank = blank && c == ' ';
        CHECK(f.camera_kind == FPV_CAMERA_FREE && blank && (f.flags & FPV_DRONE_OSD_DISABLED) &&
                  f.video_feed.flags == 0,
              "a clean picture");
        CHECK(std::memcmp(&f.camera, &f.chase_camera, sizeof f.camera) == 0, "sampled: the chase camera");
    }
    // A game built for libfpv 1.7.0 to 1.7.2: its larger options, and 1 (its
    // action camera) seen as the goggles'.
    {
        struct {
            fpv_replay_options o;
            uint8_t more[64];
        } old{};
        old.o.struct_size = sizeof old;
        old.o.camera = 1;
        f.struct_size = sizeof f;
        CHECK(fpv_replay_sample(rec, 2.5, &old.o, &f) == FPV_OK, "older options");
        CHECK(f.camera_kind == FPV_CAMERA_FPV, "camera 1 is the goggles' (%u)", f.camera_kind);
    }
    // its sound, for a game rendering a replay itself: the motors mid-flight,
    // the same from every open of the file
    {
        static float a1[48000 / 4 * 2], a2[48000 / 4 * 2];
        CHECK(fpv_replay_audio_read(rec, 2.0, a1, 12000, 48000, 2) == 12000, "sound read");
        fpv_replay_audio_read(again, 2.0, a2, 12000, 48000, 2);
        double energy = 0;
        for (float v : a1) energy += (double)v * v;
        CHECK(energy / 24000 > 1e-6, "the motors heard (rms %.5f)", std::sqrt(energy / 24000));
        CHECK(std::memcmp(a1, a2, sizeof a1) == 0, "the same sound every time");
    }
    fpv_recording_close(again);
    CHECK(!(info.flags & FPV_RECORDING_CHEATS), "a game without cheats marks no flight cheated");
    fpv_recording_close(rec);

    // Cheats off (a game with cheats): a replay would pause the flight, so
    // it plays only while disarmed; a ghost flies along any time.
    fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
    fpv_cheats_set_enabled(0);
    s.arm();
    CHECK(s.armed(), "armed again");
    CHECK(fpv_replay_play(nullptr) == FPV_ERROR_BUSY, "no replay while armed with cheats off: %s", fpv_last_error());
    CHECK(fpv_replay_ghost(nullptr) == FPV_OK, "a ghost while armed: %s", fpv_last_error());
    fpv_replay_stop();
    fpv_cheats_set_enabled(1);
    CHECK(fpv_replay_play(nullptr) == FPV_OK, "cheats on: a replay while armed: %s", fpv_last_error());
    fpv_replay_stop();
    fpv_cheats_set_enabled(0);
    s.rc.ch[4] = -1;  // disarm
    s.run(0.5f);
    CHECK(!s.armed(), "disarmed");
    CHECK(fpv_replay_play(nullptr) == FPV_OK, "cheats off, disarmed: a replay: %s", fpv_last_error());
    fpv_replay_stop();
    fpv_cheats_set_enabled(1);
    fpv_cheats_set_support(0);

    // A newer format, or not a recording at all: refused with a reason.
    std::string bad = g_dataDir + "/not-a-recording.fpvrec";
    std::ofstream(bad, std::ios::binary) << "hello";
    fpv_recording *none = nullptr;
    CHECK(fpv_recording_open(bad.c_str(), &none) == FPV_ERROR_PARSE && !none, "refused: %s", fpv_last_error());
    s.destroy();
}

// A replay moves the game's world elsewhere (it streams in around the
// replayed drone): when it ends, the ground under the live drone may be
// gone. libfpv holds the drone where it was, with
// FPV_DRONE_WAITING_FOR_GROUND, for as long as it takes, until the ground
// is back or the pilot arms. A drone in the air when the replay started
// isn't held.
void testReplayGroundHold() {
    {
        Session rec;
        flyAndRecord(rec);  // a flight to replay
        rec.destroy();
    }
    fpv_world_set_raycast_callback_ex(raycastLedgeLate, nullptr);
    for (int pass = 0; pass < 3; pass++) {
        g_ledgeLoaded = true;
        Session s;
        float p[3] = {0, pass == 2 ? 80.0f : 50.0f, 0};
        s.spawn(p);
        s.rc.send();
        if (pass < 2) s.run(1.0f);
        CHECK(pass == 2 || std::fabs(s.f.position[1] - 50) < 0.1f, "pass %d: rests on the ledge at y %.2f", pass,
              s.f.position[1]);
        CHECK(fpv_replay_play(nullptr) == FPV_OK, "pass %d: a replay: %s", pass, fpv_last_error());
        s.run(0.5f);
        g_ledgeLoaded = false;  // the world went to the replay
        s.run(0.5f);
        fpv_replay_stop();
        if (pass == 0) {
            // held past the overlay Respawn's 10 s, still and flagged
            s.run(12.0f);
            CHECK(s.f.flags & FPV_DRONE_WAITING_FOR_GROUND, "waits for the ground after the replay");
            CHECK(std::fabs(s.f.position[1] - 50) < 0.1f, "held where it was: y %.2f", s.f.position[1]);
            g_ledgeLoaded = true;  // the game loaded it again
            s.run(1.0f);
            CHECK(!(s.f.flags & FPV_DRONE_WAITING_FOR_GROUND), "the ground is back: no more waiting");
            CHECK(std::fabs(s.f.position[1] - 50) < 0.1f, "rests on it at y %.2f", s.f.position[1]);
        } else if (pass == 1) {
            s.run(1.0f);
            CHECK(s.f.flags & FPV_DRONE_WAITING_FOR_GROUND, "pass 1: waits for the ground");
            s.arm();  // the pilot's call: let go
            s.run(1.0f);
            CHECK(!(s.f.flags & FPV_DRONE_WAITING_FOR_GROUND), "arming lets it go");
            CHECK(s.f.position[1] < 49, "and it falls with no ground (y %.2f)", s.f.position[1]);
        } else {
            s.run(1.0f);
            CHECK(!(s.f.flags & FPV_DRONE_WAITING_FOR_GROUND), "in the air before the replay: not held");
        }
        s.destroy();
    }
    fpv_world_set_raycast_callback(nullptr, nullptr);
    g_ledgeLoaded = false;
}

void testReplayPlayback() {
    Session s;
    flyAndRecord(s);
    s.run(0.5f);
    CHECK(s.f.camera_kind == FPV_CAMERA_FPV, "live: the FPV camera");

    // the live drone, still sliding after its landing: it goes on from here
    // when the replay stops, as if no time had passed
    static fpv_frame before;
    before = s.f;
    CHECK(fpv_replay_play(nullptr) == FPV_OK, "plays the last flight: %s", fpv_last_error());
    fpv_replay_state st{};
    st.struct_size = sizeof st;
    s.run(1.0f);
    fpv_replay_get_state(&st);
    CHECK(st.playing && !st.paused && std::fabs(st.time - 1.0) < 0.02, "playing, 1 s in (%.3f)", st.time);
    CHECK((s.f.flags & FPV_DRONE_REPLAY) && std::fabs(s.f.replay_time - st.time) < 1e-9, "fpv_drone_tick returns the replay");
    // the game's data, from a second into the flight (fpv_record_host_data
    // starts once the drone is armed)
    fpv_recording *rec = nullptr;
    CHECK(fpv_recording_open(nullptr, &rec) == FPV_OK, "opens");
    double armAt = -1;
    for (uint32_t i = 0; rec && i < 16; i++) {
        fpv_recording_marker m;
        if (fpv_recording_get_marker(rec, i, &m) == FPV_OK && m.kind == FPV_MARKER_ARM) armAt = m.time;
    }
    fpv_recording_close(rec);
    CHECK(armAt >= 0, "an arm marker");
    fpv_replay_seek(armAt + 2.0);
    s.run(0.05f);
    uint32_t got = 0, sampled = 0;
    CHECK(fpv_replay_host_data(nullptr, 0, 7, &got, sizeof got) == sizeof got && got > 1000,
          "the game's data now (%u)", got);
    CHECK(fpv_recording_open(nullptr, &rec) == FPV_OK, "opens");
    fpv_replay_host_data(rec, s.f.replay_time, 7, &sampled, sizeof sampled);
    fpv_recording_close(rec);
    CHECK(got == sampled, "the same as fpv_replay_host_data at its time (%u, %u)", got, sampled);
    // slow motion: the pose moves smoothly, a quarter as fast
    fpv_replay_set_speed(0.25f);
    double t0 = s.f.replay_time;
    s.run(0.4f);
    CHECK(std::fabs(s.f.replay_time - t0 - 0.1) < 0.005, "a quarter speed (%.4f s in 0.4 s)", s.f.replay_time - t0);
    fpv_replay_set_speed(1);
    // the free camera, at once: from the chase camera, flown with the sticks
    // (they still reach libfpv while the replay holds the simulation)
    fpv_replay_options o;
    fpv_replay_options_defaults(&o);
    o.camera = FPV_CAMERA_FREE;
    CHECK(fpv_replay_set_options(&o) == FPV_OK, "set options");
    fpv_replay_set_paused(1);
    s.run(0.01f);  // its first frame
    CHECK(s.f.camera_kind == FPV_CAMERA_FREE && (s.f.flags & FPV_DRONE_OSD_DISABLED), "the free camera");
    CHECK(s.f.flags & FPV_DRONE_HEARD_FROM_PILOT, "the free camera hears the drone from where it is, not onboard");
    float d0 = 0;
    for (int i = 0; i < 3; i++) d0 = std::max(d0, std::fabs(s.f.camera.position[i] - s.f.chase_camera.position[i]));
    CHECK(d0 < 1e-3f, "it starts at the chase camera (%.4f)", d0);
    fpv_camera c0 = s.f.camera;
    s.rc.ch[2] += 1.0f;  // the throttle up from where it was: forwards
    s.run(0.5f);
    float moved = 0;
    for (int i = 0; i < 3; i++) moved += (s.f.camera.position[i] - c0.position[i]) * c0.forward[i];
    CHECK(moved > 3.0f && moved < 6.0f, "forwards at its speed, paused (%.2f m in 0.5 s)", moved);
    s.rc.ch[2] -= 1.0f;
    s.rc.ch[0] = 0.8f;  // roll: looks to the side
    c0 = s.f.camera;
    s.run(0.5f);
    s.rc.ch[0] = 0;
    float turned = std::acos(std::min(1.0f, c0.forward[0] * s.f.camera.forward[0] + c0.forward[1] * s.f.camera.forward[1] +
                                                c0.forward[2] * s.f.camera.forward[2]));
    CHECK(turned > 0.3f, "turns with the right stick (%.2f rad)", turned);
    // the keyboard: W forwards (Shift: four times as fast), Space up
    auto dist = [](const fpv_camera &a, const fpv_camera &b, const float *axis) {
        float d = 0;
        for (int i = 0; i < 3; i++) d += (b.position[i] - a.position[i]) * axis[i];
        return d;
    };
    c0 = s.f.camera;
    fpv_input_key('W', 1);
    s.run(0.5f);
    fpv_input_key('W', 0);
    moved = dist(c0, s.f.camera, c0.forward);
    CHECK(moved > 3.0f && moved < 6.0f, "W: forwards (%.2f m in 0.5 s)", moved);
    c0 = s.f.camera;
    fpv_input_key(FPV_KEY_LSHIFT, 1);
    fpv_input_key('W', 1);
    s.run(0.5f);
    fpv_input_key('W', 0);
    fpv_input_key(FPV_KEY_LSHIFT, 0);
    moved = dist(c0, s.f.camera, c0.forward);
    CHECK(moved > 15.0f && moved < 25.0f, "Shift+W: four times as fast (%.2f m in 0.5 s)", moved);
    c0 = s.f.camera;
    fpv_input_key(FPV_KEY_LALT, 1);
    fpv_input_key('W', 1);
    s.run(0.5f);
    fpv_input_key('W', 0);
    fpv_input_key(FPV_KEY_LALT, 0);
    moved = dist(c0, s.f.camera, c0.forward);
    CHECK(moved > 0.8f && moved < 1.6f, "Alt+W: four times slower (%.2f m in 0.5 s)", moved);
    c0 = s.f.camera;
    fpv_input_key(FPV_KEY_SPACE, 1);
    s.run(0.5f);
    fpv_input_key(FPV_KEY_SPACE, 0);
    float rise = 0, along = std::fabs(dist(c0, s.f.camera, c0.forward));
    for (int i = 0; i < 3; i++) rise += (s.f.camera.position[i] - c0.position[i]) * (s.f.camera.position[i] - c0.position[i]);
    rise = std::sqrt(rise);
    CHECK(rise > 3.0f && rise < 6.0f, "Space: up (%.2f m in 0.5 s)", rise);
    CHECK(rise - along > 0.5f, "up, not forwards (%.2f of %.2f m)", along, rise);
    // the mouse looks around: 100 pixels right turn it 0.3 rad about up
    c0 = s.f.camera;
    fpv_input_mouse_look(100, 0);
    s.run(0.01f);
    turned = std::acos(std::min(1.0f, c0.forward[0] * s.f.camera.forward[0] + c0.forward[1] * s.f.camera.forward[1] +
                                          c0.forward[2] * s.f.camera.forward[2]));
    CHECK(turned > 0.1f && turned < 0.32f, "the mouse turns it (%.3f rad)", turned);
    // the sound: from the free camera's place, not onboard. Backed 100 m
    // away (Shift+S, 2.5 s), the motors are far quieter than in the goggles.
    {
        fpv_input_key(FPV_KEY_LSHIFT, 1);
        fpv_input_key('S', 1);
        s.run(2.5f);
        fpv_input_key('S', 0);
        fpv_input_key(FPV_KEY_LSHIFT, 0);
        fpv_audio_configure(48000, 2);
        fpv_audio_set_volume(1.0f);
        std::vector<float> buf(4800 * 2);
        auto energy = [&] {
            double e = 0;
            for (int i = 0; i < 4; i++) {  // 0.4 s of the replay going on
                s.run(0.1f);
                fpv_audio_read(buf.data(), 4800);
                for (float v : buf) e += v * v;
            }
            return e;
        };
        fpv_replay_set_paused(0);
        fpv_replay_seek(st.duration * 0.5);
        energy();  // the synth settles
        double away = energy();
        o.camera = FPV_CAMERA_FPV;
        fpv_replay_set_options(&o);
        fpv_replay_seek(st.duration * 0.5);
        energy();
        double onboard = energy();
        CHECK(onboard > 0 && away < onboard * 0.05, "100 m away it is quieter than onboard (%.3g vs %.3g)", away,
              onboard);
        fpv_replay_set_paused(1);
        o.camera = FPV_CAMERA_FREE;
        fpv_replay_set_options(&o);
    }
    fpv_replay_set_paused(0);
    o.camera = FPV_CAMERA_FPV;
    fpv_replay_set_options(&o);
    // to the end: it holds the last frame, paused
    fpv_replay_seek(st.duration - 0.2);
    s.run(0.5f);
    fpv_replay_get_state(&st);
    CHECK(st.paused && std::fabs(st.time - st.duration) < 1e-6, "held at the end (%.2f of %.2f)", st.time, st.duration);
    CHECK(s.f.flags & FPV_DRONE_PAUSED, "a paused replay says so");
    // the game's own pause meanwhile stays the game's
    CHECK(!fpv_is_paused(), "the game is not paused");
    fpv_replay_stop();
    CHECK(fpv_drone_tick(s.drone, 0, &s.f) == FPV_OK && !(s.f.flags & FPV_DRONE_REPLAY), "live again");
    CHECK(s.f.sim_time == before.sim_time, "no simulation while the replay played (%.4f, %.4f)", s.f.sim_time,
          before.sim_time);
    float d = 0;
    for (int i = 0; i < 3; i++) d = std::max(d, std::fabs(s.f.position[i] - before.position[i]));
    CHECK(d < 1e-4f, "the live drone where it was (%.5f m)", d);
    fpv_replay_get_state(&st);
    CHECK(!st.playing, "stopped");

    // a ghost: the live drone flies on, the recorded one next to it
    double simBefore = s.f.sim_time;
    CHECK(fpv_replay_ghost(nullptr) == FPV_OK, "a ghost: %s", fpv_last_error());
    s.run(1.0f);
    fpv_replay_get_state(&st);
    CHECK(st.playing && st.ghost && !(s.f.flags & FPV_DRONE_REPLAY), "live, with a ghost");
    CHECK(s.f.sim_time - simBefore > 0.95, "the simulation runs (%.3f s)", s.f.sim_time - simBefore);
    CHECK(s.f.ghost.active && std::fabs(s.f.ghost.time - 1.0) < 0.02, "the ghost 1 s in (%.3f)", s.f.ghost.time);
    {
        fpv_recording *gr = nullptr;
        fpv_recording_open(nullptr, &gr);
        static fpv_frame gf;
        gf.struct_size = sizeof gf;
        fpv_replay_sample(gr, s.f.ghost.time, nullptr, &gf);
        fpv_recording_close(gr);
        float gd = 0;
        for (int i = 0; i < 3; i++) gd = std::max(gd, std::fabs(gf.position[i] - s.f.ghost.position[i]));
        CHECK(gd < 1e-4f, "where the recording has it (%.5f)", gd);
        CHECK(std::fabs(s.f.ghost.motor_rpm[0] - gf.motors[0].rpm) < 1 &&
                  std::fabs(s.f.ghost.motor_position[2][0] - gf.motors[2].position[0]) < 1e-5f,
              "its motors");
    }
    float here[3];
    std::memcpy(here, s.f.position, sizeof here);
    fpv_drone_reset(s.drone, here, nullptr);  // a new attempt
    s.run(0.1f);
    CHECK(s.f.ghost.active && s.f.ghost.time < 0.15, "a respawn starts it again (%.3f)", s.f.ghost.time);
    fpv_replay_stop();
    s.run(0.05f);
    CHECK(!s.f.ghost.active, "no ghost once stopped");
    // no recording of the replay itself
    CHECK(fpv_recording_count() == 1, "still one flight (%u)", fpv_recording_count());
    // the player's "Save flight" after landing keeps it from the size limit
    char *path = nullptr;
    CHECK(fpv_record_save(&path) == FPV_OK && path, "save flight: %s", fpv_last_error());
    rec = nullptr;
    if (path) CHECK(fpv_recording_open(path, &rec) == FPV_OK, "the kept flight opens");
    fpv_recording_info info{};
    info.struct_size = sizeof info;
    if (rec) fpv_recording_get_info(rec, &info);
    CHECK(info.flags & FPV_RECORDING_KEPT, "kept");
    fpv_recording_close(rec);
    // the player's name for it: in the file, and the flight kept
    char *named = nullptr;
    CHECK(path && fpv_recording_rename(path, "Best line", &named) == FPV_OK && named, "renamed: %s", fpv_last_error());
    rec = nullptr;
    if (named) fpv_recording_open(named, &rec);
    fpv_recording_info ni{};
    ni.struct_size = sizeof ni;
    if (rec) fpv_recording_get_info(rec, &ni);
    CHECK(std::string(ni.title) == "Best line" && (ni.flags & FPV_RECORDING_KEPT), "named \"%s\", kept", ni.title);
    CHECK(ni.duration == info.duration, "the same flight");
    fpv_recording_close(rec);
    fpv_free(path);
    path = named;
    CHECK(path && fpv_recording_delete(path) == FPV_OK && fpv_recording_count() == 0, "deleted");
    fpv_free(path);
    s.destroy();
}

}  // namespace

// FPV_SIM_NO_BATTERY_DRAIN keeps the charge but not the sag; FPV_SIM_NO_DAMAGE
// makes the props immune, also to the game's fpv_drone_damage_props.
void testSimOptions() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    float p[3], rot[4] = {0, 0, 0, 1};
    h.pos(0, 0, 0, p);
    auto punches = [&](uint32_t options, float &fresh, float &after, float &minCell) {
        fpv_sim_set_options(options);
        CHECK(fpv_sim_get_options() == options, "options read back %u", fpv_sim_get_options());
        Session s;
        s.spawn(p);
        // The pack's own voltage is read disarmed: armed on the ground with
        // air mode, the PID loop spins the motors up unpredictably (up to
        // full command), and that sag would hide whether charge was lost.
        s.run(0.5f);
        fresh = s.f.battery.cell_voltage;
        s.arm();
        minCell = fresh;
        for (int i = 0; i < 12; i++) {
            fpv_drone_reset(s.drone, p, rot);
            s.rc.ch[2] = 1.0f;
            s.run(1.5f, [&](float) { minCell = std::min(minCell, s.f.battery.cell_voltage); });
            s.rc.ch[2] = -1.0f;
            s.run(0.5f);
        }
        fpv_drone_reset(s.drone, p, rot);
        s.rc.ch[4] = -1.0f;  // disarm
        s.run(1.0f);
        after = s.f.battery.cell_voltage;
        s.destroy();
    };
    float fresh, after, minCell;
    punches(0, fresh, after, minCell);
    std::printf("    drain on: idle %.2f -> %.2f V/cell, %.2f in the punches\n", fresh, after, minCell);
    CHECK(fresh - after > 0.05f, "the pack drains (%.2f -> %.2f V/cell)", fresh, after);
    punches(FPV_SIM_NO_BATTERY_DRAIN, fresh, after, minCell);
    std::printf("    drain off: idle %.2f -> %.2f V/cell, %.2f in the punches\n", fresh, after, minCell);
    CHECK(std::fabs(fresh - after) < 0.02f, "no drain: same idle voltage (%.2f -> %.2f V/cell)", fresh, after);
    CHECK(fresh - minCell > 0.15f, "no drain: still sags in a punch (%.2f -> %.2f V/cell)", fresh, minCell);

    // turning drain off keeps the charge the pack has; a respawn is full
    {
        fpv_sim_set_options(0);
        Session s;
        s.spawn(p);
        s.arm();
        for (int i = 0; i < 6; i++) {
            fpv_drone_reset(s.drone, p, rot);
            s.rc.ch[2] = 1.0f;
            s.run(1.5f);
            s.rc.ch[2] = -1.0f;
            s.run(0.5f);
        }
        fpv_drone_reset(s.drone, p, rot);
        s.rc.ch[4] = -1.0f;  // disarm
        s.run(1.0f);
        float drained = s.f.battery.cell_voltage, mah = s.f.battery.mah_drawn;
        fpv_sim_set_options(FPV_SIM_NO_BATTERY_DRAIN);
        s.rc.ch[4] = 1.0f;
        s.arm();
        for (int i = 0; i < 4; i++) {
            fpv_drone_reset(s.drone, p, rot);
            s.rc.ch[2] = 1.0f;
            s.run(1.5f);
            s.rc.ch[2] = -1.0f;
            s.run(0.5f);
        }
        fpv_drone_reset(s.drone, p, rot);
        s.rc.ch[4] = -1.0f;
        s.run(1.0f);
        std::printf("    drain turned off: %.2f -> %.2f V/cell, %.1f -> %.1f mAh\n", drained, s.f.battery.cell_voltage, mah,
                    s.f.battery.mah_drawn);
        CHECK(fresh - drained > 0.03f, "drained before (%.2f -> %.2f V/cell)", fresh, drained);
        CHECK(std::fabs(s.f.battery.cell_voltage - drained) < 0.02f, "keeps the drained level (%.2f, %.2f V/cell)", drained,
              s.f.battery.cell_voltage);
        CHECK(std::fabs(s.f.battery.mah_drawn - mah) < 1.0f, "no more mAh drawn (%.1f -> %.1f)", mah, s.f.battery.mah_drawn);
        s.destroy();
        s.spawn(p);
        s.run(0.5f);
        CHECK(std::fabs(s.f.battery.cell_voltage - fresh) < 0.02f && s.f.battery.mah_drawn < 1.0f,
              "a respawned drone has a full pack (%.2f V/cell, %.1f mAh)", s.f.battery.cell_voltage, s.f.battery.mah_drawn);
        s.destroy();
        fpv_sim_set_options(0);
    }

    Session s;
    s.spawn(p);
    fpv_sim_set_options(FPV_SIM_NO_DAMAGE);
    CHECK(fpv_drone_damage_props(s.drone, -1, 1.0f) == FPV_OK, "damage call");
    CHECK(fpv_drone_damage_props(s.drone, 4, 1.0f) == FPV_ERROR_INVALID_ARGUMENT, "motor index checked");
    s.run(0.1f);
    CHECK(!(s.f.flags & FPV_DRONE_CRASHED) && s.f.motors[0].prop_damage == 0, "immune props stay intact");
    fpv_sim_set_options(0);
    fpv_drone_damage_props(s.drone, 2, 0.4f);
    s.run(0.1f);
    CHECK(s.f.motors[2].prop_damage == 0, "a new drone's respawn grace ignores the game's damage");
    s.run(0.2f);  // past the grace
    fpv_drone_damage_props(s.drone, 2, 0.4f);
    s.run(0.1f);
    CHECK(std::fabs(s.f.motors[2].prop_damage - 0.4f) < 1e-4f && s.f.motors[0].prop_damage == 0, "one prop damaged (%.2f)",
          s.f.motors[2].prop_damage);
    fpv_drone_damage_props(s.drone, -1, 1.0f);
    s.run(0.1f);
    CHECK(s.f.flags & FPV_DRONE_CRASHED, "all props broken by the game: crashed");
    fpv_drone_repair(s.drone);
    s.run(0.1f);
    CHECK(!(s.f.flags & FPV_DRONE_CRASHED), "repaired");
    s.destroy();
}

// A respawn out of water: the game repairs, the simulation steps on with
// the drone still in the water, then the game resets it somewhere dry, and
// its own damage for the old spot arrives a frame late. The new drone
// starts whole; left in the water, it breaks its props again.
void testRespawnFromWater() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    fpv_material water{};
    water.restitution = 0.05f;
    water.friction = 0.9f;
    water.flags = FPV_MATERIAL_KILLS_PROPS;
    CHECK(fpv_material_set(7, &water) == FPV_OK, "material");
    World w = makeLevel(h, 100, 0);
    float a[3], b[3], c[3], d[3];
    h.pos(10, 0.5f, -5, a);  // a pond's surface over the ground at right 10..20
    h.pos(20, 0.5f, -5, b);
    h.pos(20, 0.5f, 5, c);
    h.pos(10, 0.5f, 5, d);
    w.quad(a, b, c, d);
    std::vector<uint8_t> mats(w.idx.size() / 3, 0);
    mats[2] = mats[3] = 7;
    fpv_mesh m = w.mesh();
    m.materials = mats.data();
    CHECK(fpv_static_surfaces_load(&m, 1) == FPV_OK, "load");
    float dry[3], wet[3];
    h.pos(0, 0, 0, dry);
    h.pos(15, 1.5f, 0, wet);  // it falls onto the pond
    Session s;
    s.spawn(wet);
    s.run(0.5f);
    bool broken = true;
    for (auto &mo : s.f.motors) broken = broken && mo.prop_damage >= 1.0f;
    CHECK(broken, "the water breaks the props (%.2f)", s.f.motors[0].prop_damage);
    fpv_drone_repair(s.drone);
    s.run(0.03f);  // the simulation keeps stepping before the game's reset
    fpv_drone_reset(s.drone, dry, nullptr);
    fpv_drone_damage_props(s.drone, -1, 0.5f / 30.0f);  // the game's water damage, a frame late
    s.run(0.5f);
    float worst = 0;
    for (auto &mo : s.f.motors) worst = std::max(worst, mo.prop_damage);
    CHECK(worst == 0 && !(s.f.flags & FPV_DRONE_CRASHED), "the respawned drone is whole (damage %.2f)", worst);
    fpv_drone_reset(s.drone, wet, nullptr);
    s.run(0.5f);
    CHECK(s.f.flags & FPV_DRONE_CRASHED, "put back in the water, it breaks again");
    s.destroy();
    fpv_material def{0.2f, 0.6f, 0};
    fpv_material_set(7, &def);
}

// Cheats (fpv_cheats_*): a game that has them locks the flight to the real
// thing while the player has them off, and gives the player's own choices
// back when they turn them on.
void testCheats() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    float p[3];
    h.pos(0, 0, 0, p);
    CHECK(fpv_cheats_enabled() == 1, "a game without cheats always has them on");
    // the player turned everything off before
    fpv_sim_set_options(FPV_SIM_NO_DAMAGE | FPV_SIM_NO_BATTERY_DRAIN);
    fpv_rc_link_config rc, rcBefore;
    fpv_rc_link_config_defaults(&rcBefore);
    fpv_rc_link_get_config(&rcBefore);
    fpv_rc_link_config_defaults(&rc);
    rc.enabled = 0;
    fpv_rc_link_set_config(&rc);
    CHECK(fpv_cheats_set_support(FPV_CHEATS_SUPPORTED) == FPV_OK, "support");
    CHECK(fpv_cheats_enabled() == 0, "cheats are off by default");
    CHECK(fpv_sim_get_options() == (FPV_SIM_NO_DAMAGE | FPV_SIM_NO_BATTERY_DRAIN), "the player's choice is kept (%u)",
          fpv_sim_get_options());
    Session s;
    s.spawn(p);
    s.run(0.5f);
    fpv_drone_damage_props(s.drone, 0, 1.0f);
    s.run(0.3f);
    CHECK(s.f.motors[0].prop_damage >= 1, "cheats off: props break whatever the player chose (%.2f)",
          s.f.motors[0].prop_damage);
    fpv_rc_link_state st{};
    st.struct_size = sizeof st;
    fpv_rc_link_get_state(&st);
    CHECK(st.enabled, "cheats off: the RC link is simulated");
    CHECK(fpv_cheats_set_enabled(1) == FPV_OK && fpv_cheats_enabled() == 1, "the player turns cheats on");
    fpv_drone_repair(s.drone);
    s.run(0.5f);
    fpv_drone_damage_props(s.drone, 1, 1.0f);
    s.run(0.3f);
    CHECK(s.f.motors[1].prop_damage < 0.01f, "cheats on: the player's no-damage is back (%.2f)",
          s.f.motors[1].prop_damage);
    fpv_rc_link_get_state(&st);
    CHECK(!st.enabled, "cheats on: the player's perfect link is back");
    fpv_cheats_set_enabled(0);
    if (g_kamikaze) {
        fpv_kamikaze_set_installed(0);
        fpv_kamikaze_config k;
        fpv_kamikaze_config_defaults(&k);
        k.ending_view = FPV_KAMIKAZE_VIEW_CUTSCENE;
        k.ending_then = FPV_KAMIKAZE_THEN_RESPAWN;
        fpv_kamikaze_set_config(&k);
        fpv_kamikaze_get_config(&k);
        CHECK(k.ending_view == FPV_KAMIKAZE_VIEW_SIGNAL_LOST && k.ending_then == FPV_KAMIKAZE_THEN_RESPAWN,
              "cheats off: no cutscene, the respawn stays (a new drone) (%u, %u)", k.ending_view, k.ending_then);
        CHECK(fpv_kamikaze_is_installed() == 0, "the bomb is the player's without FPV_CHEATS_BOMB_ALWAYS");
        fpv_cheats_set_support(FPV_CHEATS_SUPPORTED | FPV_CHEATS_BOMB_ALWAYS);
        CHECK(fpv_kamikaze_is_installed() == 1, "FPV_CHEATS_BOMB_ALWAYS: every quad carries it");
        fpv_cheats_set_enabled(1);
        CHECK(fpv_kamikaze_is_installed() == 0, "cheats on: the player's choice again");
        fpv_kamikaze_get_config(&k);
        CHECK(k.ending_view == FPV_KAMIKAZE_VIEW_CUTSCENE && k.ending_then == FPV_KAMIKAZE_THEN_RESPAWN,
              "cheats on: the player's ending again (%u, %u)", k.ending_view, k.ending_then);
        fpv_kamikaze_config_defaults(&k);
        fpv_kamikaze_set_config(&k);
        fpv_cheats_set_enabled(0);
    }
    // the overlay with cheats locked, and the game's notice
    fpv_overlay_set_display(1280, 720, 1.0f);
    fpv_overlay_show_notice(FPV_OVERLAY_NOTICE_NO_RESPAWN);
    const fpv_draw_data *dd = nullptr;
    for (int i = 0; i < 3; i++) dd = fpv_overlay_render(0.016f);
    CHECK(dd && dd->total_vertex_count > 100, "the no-respawn notice shows");
    fpv_overlay_show_notice(FPV_OVERLAY_NOTICE_ABANDONED);
    for (int i = 0; i < 3; i++) dd = fpv_overlay_render(0.016f);
    CHECK(dd && dd->total_vertex_count > 100, "the abandoned notice shows");
    fpv_overlay_set_open(1);
    for (int i = 0; i < 3; i++) dd = fpv_overlay_render(0.016f);
    fpv_overlay_set_open(0);
    s.destroy();
    fpv_cheats_set_support(0);
    CHECK(fpv_cheats_enabled() == 1, "support withdrawn: cheats on again");
    fpv_cheats_set_enabled(0);  // the saved choice back to its default
    fpv_cheats_set_support(0);
    fpv_sim_set_options(0);
    fpv_rc_link_set_config(&rcBefore);
}

// The overlay's next tab.
// F8 > Fly > "Disable collisions": the drone falls through every kind of
// ground, the host's raycast is left alone, and all of it counts again after.
void testDisableCollisions() {
    const fpv_coord_system cs = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    auto restart = [&] {
        fpv_global_terminate();
        return init(cs);
    };
    const char *flip = "Disable collisions";
    World level = makeLevel(Host(cs), 100, 0);
    const char *how[] = {"static surfaces", "surface object", "raycast callback"};
    for (int c = 0; c < 3; c++) {
        const float y = c == 2 ? 50.0f : 0.0f;
        uint32_t object = 0;
        fpv_static_surfaces_clear();
        if (c == 0) loadWorld(level);
        if (c == 1) {
            fpv_mesh m = level.mesh();
            fpv_transform at{};
            at.rotation[3] = 1;
            at.scale[0] = at.scale[1] = at.scale[2] = 1;
            CHECK(fpv_surface_object_create(&m, &at, &object) == FPV_OK, "object: %s", fpv_last_error());
        }
        if (c == 2) fpv_world_set_raycast_callback(raycastLedgeLogged, nullptr);
        Session s;
        float p[3] = {0, y, 0};
        s.spawn(p);
        s.run(0.5f);
        CHECK(std::fabs(s.f.position[1] - y) < 0.1f, "%s: rests at y %.2f", how[c], s.f.position[1]);
        flipOverlayCheckbox(flip, true);
        g_rayFrom.clear();
        s.run(1.0f);
        CHECK(s.f.position[1] < y - 2, "%s, disabled: falls through, y %.2f", how[c], s.f.position[1]);
        fpv_drone_reset(s.drone, p, nullptr);
        CHECK(g_rayFrom.empty(), "%s, disabled: %zu rays asked of the host", how[c], g_rayFrom.size());
        flipOverlayCheckbox(flip, true);
        s.run(1.0f);
        CHECK(std::fabs(s.f.position[1] - y) < 0.1f, "%s, enabled again: rests at y %.2f", how[c], s.f.position[1]);
        s.destroy();
        fpv_world_set_raycast_callback(nullptr, nullptr);
        if (object) fpv_surface_object_delete(object);
    }
    loadWorld(level);
    Session s;
    float p[3] = {0, 0, 0};
    s.spawn(p);
    flipOverlayCheckbox(flip, true);
    s.run(0.5f);
    CHECK(s.f.position[1] < -0.5f, "disabled: falls, y %.2f", s.f.position[1]);
    // cheats off: collisions are back, and the checkbox is locked
    fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
    fpv_cheats_set_enabled(0);
    fpv_drone_reset(s.drone, p, nullptr);
    s.run(0.5f);
    CHECK(std::fabs(s.f.position[1]) < 0.1f, "cheats off: rests at y %.2f", s.f.position[1]);
    flipOverlayCheckbox(flip, true);
    fpv_cheats_set_support(0);  // the player's choice again: still disabled
    s.run(0.5f);
    CHECK(s.f.position[1] < -0.5f, "cheats on again: falls, y %.2f", s.f.position[1]);
    fpv_overlay_set_open(0);
    s.destroy();
    // not kept by a new start
    if (!restart()) return;
    loadWorld(level);
    s.spawn(p);
    s.run(0.5f);
    CHECK(std::fabs(s.f.position[1]) < 0.1f, "a new start: rests at y %.2f", s.f.position[1]);
    s.destroy();
}

// F8 > Fly > "Keep the pilot in range": out of range a virtual pilot takes
// the links over, the quad stays armed, and the real pilot gets them back.
void testKeepPilotInRange() {
    const fpv_coord_system cs = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    const char *flip = "Keep the pilot in range";
    auto start = [&] {
        fpv_global_terminate();
        fpv_global_config cfg;
        fpv_global_config_defaults(&cfg);
        cfg.data_dir = g_dataDir.c_str();
        cfg.coords = cs;
        cfg.timing = FPV_TIMING_MANUAL;
        cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR | FPV_INIT_VIDEO_FEED | kamikazeFlag();
        cfg.log = logCb;
        CHECK(fpv_global_init(&cfg) == FPV_OK, "init: %s", fpv_last_error());
    };
    start();
    loadWorld(makeLevel(Host(cs), 100, 0));
    fpv_rc_link_config before, rc;
    fpv_rc_link_config_defaults(&before);
    fpv_rc_link_get_config(&before);
    rc = before;
    rc.enabled = 1;
    fpv_rc_link_set_config(&rc);

    Session s;
    const float at[3] = {0, 0, 0};
    s.spawn(at);
    char *out = nullptr;
    const std::string cmd = "set osd_home_dist_pos = " + std::to_string(1 | (3 << 5) | (1 << 11)) + "\nsave";
    CHECK(fpv_cli_exec(cmd.c_str(), &out) == FPV_OK, "osd setup: %s", fpv_last_error());
    fpv_free(out);
    auto homeM = [&] {
        std::string digits;
        for (int x = 1; x < 9; x++) {
            uint8_t c = s.f.osd[3 * FPV_OSD_COLS + x];
            if ((c >= '0' && c <= '9') || (c == '.' && !digits.empty())) digits += (char)c;
            else if (!digits.empty()) break;
        }
        return digits.empty() ? -1.0f : (float)std::atof(digits.c_str());
    };
    auto pilotAt = [&](float z) {
        const float p[3] = {0, 0, z};
        fpv_drone_set_pilot_position(s.drone, p);
    };
    fpv_rc_link_state st{};
    st.struct_size = sizeof st;
    // armed on the ground, the pilot 20 m away
    auto ready = [&] {
        s.rc.ch[4] = -1;
        pilotAt(20);
        s.run(1.0f);
        fpv_drone_reset(s.drone, at, nullptr);
        s.run(1.0f);
        s.arm();
        s.rc.ch[2] = -0.8f;
        s.run(2.5f);
        CHECK(s.armed(), "armed: %s", s.f.arming_disable_text);
    };
    // the real pilot 60 km away for 4 s: whether the quad came through
    auto outOfRange = [&](const char *what, bool kept) {
        pilotAt(60000);
        bool failsafe = false;
        s.run(4.0f, [&](float) { failsafe |= (s.f.flags & FPV_DRONE_FAILSAFE) != 0; });
        fpv_rc_link_get_state(&st);
        std::printf("    %s: armed %d, failsafe %d, LQ %.0f, video %.2f, home %g\n", what, s.armed(), failsafe,
                    st.link_quality, s.f.video.signal_strength, homeM());
        CHECK(failsafe == !kept, "%s: failsafe %d", what, failsafe);
        CHECK(kept == (s.f.video.signal_strength > 0.3f), "%s: video %.2f", what, s.f.video.signal_strength);
        if (!kept) return;
        CHECK(s.armed(), "%s: stays armed", what);
        CHECK(st.connected && st.link_quality > 95, "%s: the link is back, LQ %.0f", what, st.link_quality);
        CHECK(homeM() >= 0 && homeM() <= 2, "%s: home is under the drone, %g m", what, homeM());
        CHECK(std::fabs(s.f.los_camera.position[2] - 60000) < 1, "%s: the real pilot stays, z %.0f", what,
              s.f.los_camera.position[2]);
    };

    ready();
    outOfRange("off", false);

    flipOverlayCheckbox(flip, true);
    fpv_overlay_set_open(0);
    ready();
    CHECK(std::fabs(homeM() - 20) <= 1, "on: home is the real pilot, %g m", homeM());
    outOfRange("on", true);
    pilotAt(20);
    s.run(4.0f);
    CHECK(s.armed() && std::fabs(homeM() - 20) <= 1, "in range again: home is the real pilot, %g m", homeM());

    // the video alone
    rc.enabled = 0;
    fpv_rc_link_set_config(&rc);
    pilotAt(60000);
    s.run(3.0f);
    CHECK(s.f.video.signal_strength > 0.3f && homeM() <= 2, "video only: signal %.2f, home %g m",
          s.f.video.signal_strength, homeM());
    pilotAt(20);
    s.run(4.0f);
    CHECK(std::fabs(homeM() - 20) <= 1, "video only, in range again: home %g m", homeM());

    // at any distance the pilot settles in one place
    int worst = 0;
    for (float z = 500; z < 60000; z *= 1.4f) {
        pilotAt(z);
        s.run(1.5f);
        int changes = 0;
        bool under = homeM() <= 2;
        s.run(6.0f, [&](float) {
            const float m = homeM();
            if (m < 0 || (m <= 2) == under) return;
            under = !under;
            changes++;
        });
        worst = std::max(worst, changes);
    }
    CHECK(worst <= 1, "the pilot moved %d times at one distance", worst);

    // the game's own home comes back when the option goes off
    rc.enabled = 1;
    fpv_rc_link_set_config(&rc);
    pilotAt(20);
    const float pad[3] = {0, 0, 70};
    fpv_gps_set_home(pad);
    ready();
    CHECK(std::fabs(homeM() - 20) <= 1, "over the game's home: %g m", homeM());
    // cheats off: the option isn't in effect
    fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
    fpv_cheats_set_enabled(0);
    s.run(1.0f);
    CHECK(std::fabs(homeM() - 70) <= 1, "cheats off: the game's home again, %g m", homeM());
    outOfRange("cheats off", false);
    fpv_cheats_set_support(0);
    fpv_gps_set_home(nullptr);
    s.destroy();

    // kept by a new start
    start();
    s.spawn(at);
    ready();
    outOfRange("a new start", true);
    flipOverlayCheckbox(flip, true);
    fpv_overlay_set_open(0);
    s.run(1.0f);
    CHECK(homeM() <= 2, "off while armed: home is the arming point, %g m", homeM());
    fpv_rc_link_set_config(&before);
    s.destroy();
    fpv_global_terminate();
    init(cs);
}

// The Fly tab's simulation options (moved there from the Drone tab): each
// checkbox works, and does nothing with cheats off.
void testFlyTabOptions() {
    Session s;
    const float at[3] = {0, 0, 0};
    s.spawn(at);
    fpv_rc_link_config rc;
    fpv_rc_link_config_defaults(&rc);
    auto rcOn = [&] {
        fpv_rc_link_get_config(&rc);
        return rc.enabled != 0;
    };
    const uint32_t before = fpv_sim_get_options();
    const bool rcBefore = rcOn();
    const char *labels[] = {"Battery drains", "Props, motors and VTX take damage", "Simulate the radio link (ExpressLRS)"};
    const uint32_t bits[] = {FPV_SIM_NO_BATTERY_DRAIN, FPV_SIM_NO_DAMAGE, 0};
    for (int locked = 0; locked < 2; locked++) {
        if (locked) {
            fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
            fpv_cheats_set_enabled(0);
        }
        for (int i = 0; i < 3; i++) {
            flipOverlayCheckbox(labels[i], true);
            CHECK(fpv_sim_get_options() == (locked ? before : before ^ bits[i]), "%s%s: options %u", labels[i],
                  locked ? ", cheats off" : "", fpv_sim_get_options());
            CHECK(rcOn() == (!locked && i == 2 ? !rcBefore : rcBefore), "%s%s: RC link %d", labels[i],
                  locked ? ", cheats off" : "", rc.enabled);
            if (!locked) flipOverlayCheckbox(labels[i], true);
        }
    }
    fpv_cheats_set_support(0);
    fpv_overlay_set_open(0);
    s.destroy();
}

// Flight profiles (D68): switched by their keys and from the overlay; the
// active one keeps every change.
void testFlightProfiles() {
    const fpv_coord_system cs = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    fpv_global_terminate();
    const std::string original = readSettings();
    // from before the profiles: "Default", with the settings as they are
    writeSettings(R"({"version": 1, "preset": "freestyler-5", "batteryDrain": false, "beepVolume": 0.3})");
    if (!init(cs)) return;
    loadWorld(makeLevel(Host(cs), 100, 0));
    CHECK(fpv_sim_get_options() == FPV_SIM_NO_BATTERY_DRAIN, "old settings are kept: %u", fpv_sim_get_options());
    fpv_global_terminate();
    CHECK(readSettings().find("\"Default\"") != std::string::npos, "old settings become the profile Default");

    // 1: all on, analog. 2: all off, HD. 3: as 1, no damage. 4: its drone is gone.
    writeSettings(R"({"version": 1, "preset": "freestyler-5", "batteryDrain": true, "chaseDistance": 2.5, "flightProfile": 1,
        "controlKeys": {"libfpv.flight_profile.1": 71, "libfpv.flight_profile.2": 72,
                        "libfpv.flight_profile.3": 74, "libfpv.flight_profile.4": 68},
        "flightProfiles": [{"id": 1, "name": "Default"},
            {"id": 2, "name": "Free", "preset": "freestyler-hd-5", "batteryDrain": false, "damage": false,
             "rcLink": false, "rcLinkMode": 1, "rcLinkMaxPowerMw": 100, "rcLinkDynamic": false,
             "keepPilotInRange": true, "windEnabled": false, "windStrength": 0.5, "videoNoise": false,
             "videoResolution": false, "cameraUptilt": 12, "cameraFov": 101, "cameraFisheye": 0.25,
             "cameraRealLens": false, "audioVolume": 0.5, "beepVolume": 0.75, "windNoiseVolume": 0.25,
             "hearFrom": "pilot"},
            {"id": 3, "name": "No damage", "preset": "freestyler-5", "damage": false},
            {"id": 4, "name": "Gone", "preset": "no-such-quad", "batteryDrain": false},
            {"id": 3, "name": "Twice"}, {"id": 5, "name": 7}]})");
    if (!init(cs)) return;
    loadWorld(makeLevel(Host(cs), 100, 0));
    Session s;
    const float at[3] = {0, 0, 0};
    fpv_drone_desc d;
    fpv_drone_desc_defaults(&d);
    std::memcpy(d.position, at, sizeof at);
    CHECK(fpv_drone_create(&d, &s.drone) == FPV_OK, "drone: %s", fpv_last_error());
    s.run(0.5f);
    auto press = [&](int k) {
        fpv_input_key(k, 1);
        s.run(0.03f);
        fpv_input_key(k, 0);
        s.run(0.03f);
    };
    auto top = [](const char *key) {  // the live settings: the file's top level, two spaces in
        const std::string t = readSettings(), k = std::string("\n  \"") + key + "\": ";
        size_t p = t.find(k);
        if (p == std::string::npos) return std::string("?");
        p += k.size();
        return t.substr(p, t.find_first_of(",\n", p) - p);
    };
    auto preset = [&] {
        const std::string q = top("preset");
        return q.size() > 2 ? q.substr(1, q.size() - 2) : q;
    };
    const uint32_t none = FPV_SIM_NO_BATTERY_DRAIN | FPV_SIM_NO_DAMAGE;
    CHECK(fpv_sim_get_options() == 0, "starts in Default");
    // the game's own camera: the keys are the character's
    fpv_set_view(FPV_VIEW_PILOT);
    press('H');
    CHECK(fpv_sim_get_options() == 0, "pilot view: no key switches, options %u", fpv_sim_get_options());
    fpv_input_key('H', 1);  // held when the drone view comes back: no press
    s.run(0.03f);
    fpv_set_view(FPV_VIEW_CHASE);
    s.run(0.03f);
    fpv_input_key('H', 0);
    s.run(0.03f);
    CHECK(fpv_sim_get_options() == 0, "a key held since the pilot view: no switch, options %u", fpv_sim_get_options());
    fpv_set_view(FPV_VIEW_FPV);
    // the keyboard flies: a key it steers with (D, yaw) is off, the others work
    fpv_input_clear_channels();
    auto keyRun = [&](float seconds) {  // no rc.send(): the game's channels stay off
        for (int i = 0, n = (int)std::lround(seconds / 0.01f); i < n; i++) {
            fpv_step(0.01f);
            fpv_drone_tick(s.drone, 0.01f, &s.f);
        }
    };
    auto keyPress = [&](int k) {
        fpv_input_key(k, 1);
        keyRun(0.03f);
        fpv_input_key(k, 0);
        keyRun(0.03f);
    };
    keyRun(0.03f);
    fpv_input_status ist{};
    ist.struct_size = sizeof ist;
    fpv_input_get_status(&ist);
    // a gamepad or radio plugged into the machine running the tests flies instead
    if (ist.source == FPV_INPUT_SOURCE_KEYBOARD) {
        keyPress('D');
        CHECK(fpv_sim_get_options() == 0, "keyboard flies: D steers, no switch, options %u", fpv_sim_get_options());
        keyPress('H');
        CHECK(fpv_sim_get_options() == none, "keyboard flies: H still switches, options %u", fpv_sim_get_options());
        keyPress('G');
        CHECK(fpv_sim_get_options() == 0, "keyboard flies: G back, options %u", fpv_sim_get_options());
    }
    press('H');
    CHECK(preset() == "freestyler-hd-5" && fpv_sim_get_options() == none, "to Free: %s, options %u", preset().c_str(),
          fpv_sim_get_options());
    const char *const all[][2] = {{"rcLink", "false"}, {"rcLinkMode", "1"}, {"rcLinkMaxPowerMw", "100"},
        {"rcLinkDynamic", "false"}, {"keepPilotInRange", "true"}, {"windEnabled", "false"}, {"windStrength", "0.5"},
        {"videoNoise", "false"}, {"videoResolution", "false"}, {"cameraUptilt", "12.0"}, {"cameraFov", "101.0"},
        {"cameraFisheye", "0.25"}, {"cameraRealLens", "false"}, {"audioVolume", "0.5"}, {"beepVolume", "0.75"},
        {"windNoiseVolume", "0.25"}, {"hearFrom", "\"pilot\""}, {"chaseDistance", "2.5"}};
    for (auto &kv : all) CHECK(top(kv[0]) == kv[1], "Free: %s is %s, not %s", kv[0], top(kv[0]).c_str(), kv[1]);
    char *out = nullptr;
    fpv_cli_exec("get fpv_mix_degrees", &out);
    CHECK(out && std::strstr(out, "fpv_mix_degrees = 12"), "Betaflight's camera angle follows: %s", out ? out : "");
    fpv_free(out);

    // live: a change stays in its profile
    fpv_sim_set_options(FPV_SIM_NO_DAMAGE);
    press('G');
    CHECK(preset() == "freestyler-5" && fpv_sim_get_options() == 0, "back to Default: %s, %u", preset().c_str(),
          fpv_sim_get_options());
    CHECK(top("rcLink") == "true" && top("chaseDistance") == "2.5", "Default's own, and nothing else changed");
    press('H');
    CHECK(fpv_sim_get_options() == FPV_SIM_NO_DAMAGE, "Free kept its change: %u", fpv_sim_get_options());

    // a drone that is gone
    press('D');
    CHECK(preset() == "freestyler-hd-5" && fpv_sim_get_options() == FPV_SIM_NO_BATTERY_DRAIN,
          "Gone: the current drone stays, %s, %u", preset().c_str(), fpv_sim_get_options());
    press('G');

    // armed: the same drone only
    s.arm();
    CHECK(s.armed(), "armed: %s", s.f.arming_disable_text);
    fpv_overlay_render(0.016f);
    press('H');
    CHECK(preset() == "freestyler-5" && fpv_sim_get_options() == 0 && s.armed(), "armed: no other drone");
    CHECK(fpv_overlay_render(0.016f) != nullptr, "the overlay closed, a line says why");
    press('J');
    CHECK(fpv_sim_get_options() == FPV_SIM_NO_DAMAGE && s.armed(), "armed: the same drone's other profile");
    s.rc.ch[4] = -1;
    s.run(0.3f);

    // cheats off with a drone out: locked
    fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);
    fpv_cheats_set_enabled(0);
    press('G');
    CHECK(top("flightProfile") == "3", "cheats off: stays, %s", top("flightProfile").c_str());
    fpv_cheats_set_support(0);

    // closed with Esc, let go with the overlay closed: it isn't held when the
    // overlay opens again, or it would close the popups below
    fpv_overlay_set_open(1);
    fpv_overlay_render(0.016f);
    fpv_input_key(FPV_KEY_ESCAPE, 1);
    fpv_overlay_render(0.016f);
    fpv_input_key(FPV_KEY_ESCAPE, 0);
    CHECK(!fpv_overlay_is_open(), "Esc closes the overlay");

    // from the overlay: rename (the key stays), new, delete (its key goes)
    auto click = [](const char *open, const char *accept) {
        const std::string before = readSettings();
        // on the Fly tab, wherever the overlay is now; the popup's button
        // before another tab closes it
        for (int t = 0; t < 20 && readSettings() == before; t++) {
            flipOverlayCheckbox(open, false);
            flipOverlayCheckbox(accept, false);
            if (readSettings() == before) nextOverlayTab();
        }
        CHECK(readSettings() != before, "%s, %s: nothing happened", open, accept);
        fpv_overlay_set_open(0);
    };
    auto renameTyped = [&](const char *name) {
        // the popup selects nothing: the new text goes after the old
        const std::string before = readSettings();
        for (int t = 0; t < 20 && readSettings() == before; t++) {
            flipOverlayCheckbox("Rename", false);
            fpv_overlay_text(name);
            for (int i = 0; i < 3; i++) fpv_overlay_render(0.016f);
            flipOverlayCheckbox("Save name", false);
            if (readSettings() == before) nextOverlayTab();
        }
        fpv_overlay_set_open(0);
        CHECK(readSettings().find(name) != std::string::npos && readSettings().find("\"No damage\"") == std::string::npos,
              "renamed to %s", name);
    };
    auto count = [] {
        const std::string t = readSettings();
        int n = 0;
        for (size_t p = 0; (p = t.find("\"id\": ", p)) != std::string::npos; p++) n++;
        return n;
    };
    click("New", "Create");
    fpv_overlay_set_open(0);
    CHECK(count() == 5 && top("flightProfile") == "5" && fpv_sim_get_options() == FPV_SIM_NO_DAMAGE,
          "new: a copy, active: %d, %s", count(), top("flightProfile").c_str());
    click("Delete", "Delete it");
    CHECK(count() == 4 && top("flightProfile") == "4", "deleted: its neighbour, %d, %s", count(),
          top("flightProfile").c_str());
    press('J');
    renameTyped("Practice");
    press('G');
    press('J');
    CHECK(top("flightProfile") == "3", "renamed: its key still works, %s", top("flightProfile").c_str());
    CHECK(count() == 4, "%d profiles", count());
    press('J');
    click("Delete", "Delete it");
    CHECK(count() == 3 && readSettings().find("flight_profile.3") == std::string::npos, "deleted, with its key: %d", count());
    CHECK(top("flightProfile") == "2" && preset() == "freestyler-hd-5", "deleted: its neighbour, %s",
          top("flightProfile").c_str());
    s.destroy();

    // a new start keeps the active one
    fpv_global_terminate();
    if (!init(cs)) return;
    CHECK(preset() == "freestyler-hd-5" && top("flightProfile") == "2", "a new start: %s", preset().c_str());
    fpv_global_terminate();
    writeSettings(original);
    init(cs);
}

// The OSD tab moves an element by a click on its preview only with "Allow
// editing" ticked.
void testOsdAllowEditing() {
    auto cli = [](const char *cmd) {
        char *out = nullptr;
        CHECK(fpv_cli_exec(cmd, &out) == FPV_OK, "%s: %s", cmd, fpv_last_error());
        std::string s = out ? out : "";
        fpv_free(out);
        return s;
    };
    auto vbatPos = [&] {
        std::string s = cli("get osd_vbat_pos");
        size_t at = s.find("osd_vbat_pos = ");
        return at == std::string::npos ? -1 : std::atoi(s.c_str() + at + 15);
    };
    Session s;
    float p[3] = {0, 0, 0};
    s.spawn(p);
    const int before = vbatPos();
    CHECK(before >= 0, "osd_vbat_pos reads");
    const int start = (1 << 11) | (2 << 5) | 2;
    cli(("set osd_vbat_pos = " + std::to_string(start)).c_str());
    s.run(5.0f);  // past the boot logo
    fpv_overlay_set_display(1280, 720, 1.0f);
    fpv_overlay_set_embedded(1);
    fpv_overlay_set_open(1);
    // the last glyph of the OSD preview, drawn with the OSD's font
    auto glyph = [](float at[2]) {
        const fpv_draw_data *od = fpv_overlay_render(0.016f);
        bool any = false;
        for (uint32_t l = 0; od && l < od->list_count; l++) {
            const fpv_draw_list &dl = od->lists[l];
            for (uint32_t c = 0; c < dl.command_count; c++) {
                const fpv_draw_cmd &cmd = dl.commands[c];
                if (cmd.texture_id != FPV_TEXTURE_OSD_FONT || cmd.index_count < 6) continue;
                float lo[2] = {1e9f, 1e9f}, hi[2] = {-1e9f, -1e9f};
                for (uint32_t i = cmd.index_count - 6; i < cmd.index_count; i++) {
                    const float *q = dl.vertices[cmd.vertex_offset + dl.indices[cmd.index_offset + i]].pos;
                    for (int k = 0; k < 2; k++) lo[k] = std::min(lo[k], q[k]), hi[k] = std::max(hi[k], q[k]);
                }
                for (int k = 0; k < 2; k++) at[k] = (lo[k] + hi[k]) * 0.5f;
                any = true;
            }
        }
        return any;
    };
    float at[2] = {0, 0};
    bool found = false;
    for (int t = 0; t < 20 && !(found = glyph(at)); t++) nextOverlayTab();
    CHECK(found, "the OSD tab's preview shows");
    auto click = [&] {
        for (int i = 0; i < 3; i++) glyph(at);  // where it is now
        fpv_overlay_mouse_move(at[0], at[1]);
        fpv_overlay_render(0.016f);
        fpv_overlay_mouse_button(0, 1);
        fpv_overlay_render(0.016f);
        fpv_overlay_mouse_button(0, 0);
        for (int i = 0; i < 3; i++) fpv_overlay_render(0.016f);
        s.run(0.1f);
    };
    if (found) {
        click();
        CHECK(vbatPos() == start, "editing off: a click moves nothing (%d, was %d)", vbatPos(), start);
        flipOverlayCheckbox("Allow editing", false);
        click();
        CHECK(vbatPos() != start, "editing on: a click moves the element (%d)", vbatPos());
        flipOverlayCheckbox("Allow editing", false);
    }
    fpv_overlay_set_open(0);
    fpv_overlay_render(0.016f);
    fpv_overlay_set_embedded(0);
    cli(("set osd_vbat_pos = " + std::to_string(before) + "\nsave").c_str());
    s.run(1.0f);
    s.destroy();
}

// The pilot's features: only what the game supports, the player's choice.
void testPilotConfig() {
    fpv_pilot_config c{};
    c.struct_size = sizeof(c);
    CHECK(fpv_pilot_get_config(&c) == FPV_OK && c.features == 0, "no features without support (%u)", c.features);
    CHECK(fpv_pilot_set_support(FPV_PILOT_STAND_IN | FPV_PILOT_POSE, 30, 15) == FPV_OK, "support");
    fpv_pilot_get_config(&c);
    CHECK(c.features == (FPV_PILOT_STAND_IN | FPV_PILOT_POSE), "both on by default (%u)", c.features);
    CHECK(std::fabs(c.stand_in_distance - 30) < 1e-3f && std::fabs(c.stand_in_return_distance - 15) < 1e-3f,
          "the game's distances (%.1f, %.1f)", c.stand_in_distance, c.stand_in_return_distance);
    fpv_pilot_set_support(FPV_PILOT_POSE, 0, 0);
    fpv_pilot_get_config(&c);
    CHECK(c.features == FPV_PILOT_POSE && std::fabs(c.stand_in_distance - 20) < 1e-3f, "defaults (%u, %.1f)", c.features,
          c.stand_in_distance);
    // the Fly tab draws the Pilot section
    fpv_overlay_set_display(1280, 720, 1.0f);
    fpv_overlay_set_open(1);
    const fpv_draw_data *dd = nullptr;
    for (int i = 0; i < 3; i++) dd = fpv_overlay_render(0.016f);
    CHECK(dd && dd->total_vertex_count > 100, "overlay with the Pilot section");
    fpv_overlay_set_open(0);
    fpv_pilot_set_support(0, 0, 0);

    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    float p[3];
    h.pos(0, 0, 0, p);
    Session s;
    s.spawn(p);
    s.arm();
    s.run(0.1f);
    CHECK(s.f.flags & FPV_DRONE_RADIO_ACTIVE, "armed: the radio is in use");
    s.destroy();
}

// Heard from the pilot: quieter far away, quieter still behind a wall; the
// beeper switch beeps through the motors' volume.
// The video link sees the game's world through the raycast callback too
// (frame.cpp refreshVideoProbe): a wall only the callback knows of, between
// the pilot and the drone, costs signal.
struct LinkWall {
    bool on = false;
};
static int linkWallCast(void *user, const float o[3], const float d[3], float maxDist, fpv_raycast_hit *hit) {
    const LinkWall &w = *static_cast<const LinkWall *>(user);
    float best = maxDist;
    bool any = false;
    if (d[1] < -1e-6f) {  // the ground, y = 0
        float t = -o[1] / d[1];
        if (t >= 0 && t < best) {
            best = t;
            any = true;
            hit->normal[0] = 0, hit->normal[1] = 1, hit->normal[2] = 0;
        }
    }
    if (w.on && std::fabs(d[2]) > 1e-6f) {  // the wall: z = -50, 60 m wide, 20 m tall
        float t = (-50.0f - o[2]) / d[2];
        float x = o[0] + d[0] * t, y = o[1] + d[1] * t;
        if (t >= 0 && t < best && std::fabs(x) < 30 && y > 0 && y < 20) {
            best = t;
            any = true;
            hit->normal[0] = 0, hit->normal[1] = 0, hit->normal[2] = d[2] > 0 ? -1.0f : 1.0f;
        }
    }
    if (!any) return 0;
    hit->distance = best;
    hit->material = 0;
    hit->object_id = 0;
    return 1;
}

void testVideoHostRaycast() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    World deep;  // the callback is the only floor
    float a[3], b[3], c[3], d[3];
    h.pos(-200, -50, -200, a);
    h.pos(200, -50, -200, b);
    h.pos(200, -50, 200, c);
    h.pos(-200, -50, 200, d);
    deep.quad(a, b, c, d);
    loadWorld(deep);
    LinkWall wall;
    fpv_world_set_raycast_callback(linkWallCast, &wall);
    Session s;
    float p[3] = {0, 0.05f, 0};
    s.spawn(p);
    const float pilot[3] = {0, 0, -100};
    fpv_drone_set_pilot_position(s.drone, pilot);
    auto rssi = [&] {
        s.run(1.0f);
        double sum = 0;
        for (int i = 0; i < 20; i++) {
            s.run(0.05f);
            sum += s.f.video_feed.rssi_dbm;
        }
        return (float)(sum / 20);
    };
    float open = rssi();
    wall.on = true;
    float behind = rssi();
    wall.on = false;
    float again = rssi();
    std::printf("    rssi 100 m away: open %.1f dBm, behind the wall %.1f dBm, open again %.1f dBm\n", open, behind, again);
    CHECK(behind < open - 9.0f, "the callback's wall costs signal: %.1f -> %.1f dBm", open, behind);
    CHECK(std::fabs(again - open) < 2.0f, "back in the open: %.1f dBm (was %.1f)", again, open);
    s.destroy();
    fpv_world_set_raycast_callback(nullptr, nullptr);
}

// The overlay's one-time hints: only once a situation has been in the
// player's way for a good while, drawn with the overlay closed.
void testHints() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 100, 0));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    fpv_overlay_set_display(1280, 720, 1.0f);
    fpv_overlay_set_open(0);
    auto drawn = [] { return fpv_overlay_render(0.01f) != nullptr; };
    auto settle = [] {
        for (int i = 0; i < 60; i++) fpv_overlay_render(0.25f);
    };
    s.run(1.0f);
    settle();
    CHECK(!drawn(), "nothing drawn at the start");

    // won't arm: the arm switch on with the throttle up
    s.rc.ch[2] = 0.5f;
    s.rc.ch[4] = 1;
    s.run(5.0f);
    CHECK(!s.armed() && s.f.arming_disable_text[0], "refuses to arm: %s", s.f.arming_disable_text);
    CHECK(!drawn(), "refused for 5 s: no hint yet");
    s.run(11.0f);
    CHECK(drawn(), "refused for 16 s: the won't arm hint");
    s.rc.ch[4] = -1;
    s.rc.ch[2] = -1;
    s.run(0.5f);
    settle();
    CHECK(!drawn(), "the won't arm hint goes once that is over");

    // on its back
    float q[4] = {1, 0, 0, 0};  // half a turn about X
    h.pos(0, 0.3f, 0, p);
    fpv_drone_reset(s.drone, p, q);
    s.run(5.0f);
    CHECK(!drawn(), "on its back for 5 s: no hint yet");
    s.run(7.0f);
    CHECK(drawn(), "on its back for 12 s: the upside down hint");
    h.pos(0, 0, 0, p);
    fpv_drone_reset(s.drone, p, nullptr);
    s.run(0.5f);
    settle();
    CHECK(!drawn(), "upright again: the hint goes");

    // crashed
    fpv_drone_damage_props(s.drone, -1, 1.0f);
    s.run(0.5f);
    CHECK(s.f.flags & FPV_DRONE_CRASHED, "all props broken: crashed");
    s.run(5.0f);
    CHECK(!drawn(), "crashed for 5 s: no hint yet");
    s.run(6.0f);
    CHECK(drawn(), "crashed for 11 s: the crash hint");
    fpv_drone_repair(s.drone);
    s.run(0.5f);
    settle();
    CHECK(!drawn(), "repaired: the hint goes");

    // the goggles: a round of the camera views, back in FPV
    fpv_set_view(FPV_VIEW_CHASE);
    s.run(0.5f);
    fpv_set_view(FPV_VIEW_FPV);
    s.run(4.0f);
    CHECK(!drawn(), "chase and back: no pilot view hint");
    fpv_set_view(FPV_VIEW_CHASE);
    s.run(0.5f);
    fpv_set_view(FPV_VIEW_LOS);
    s.run(0.5f);
    fpv_set_view(FPV_VIEW_FPV);
    s.run(2.0f);
    CHECK(!drawn(), "2 s back in FPV after every view: no hint yet");
    s.run(1.5f);
    CHECK(drawn(), "3.5 s back in FPV after every view: the pilot view hint");
    settle();
    CHECK(!drawn(), "the pilot view hint goes by itself");
    s.destroy();
    fpv_set_view(FPV_VIEW_FPV);
}

// The ears, heard from the pilot with no listener (the pilot view, Auto
// hearing): the pilot faces north (the host's forward axis) and keeps facing
// it, so the side is the drone's real side of the pilot, whichever way the
// drone points or flies. Checked in two conventions (north and east are
// different host axes in each). In the LOS view the ear is the LOS camera,
// the pilot's eyes turned to the drone: it is in the middle, as on screen.
void testPilotEars(fpv_coords_preset_id preset, float upm) {
    Host h(fpv_coords_preset(preset, upm));
    fpv_global_terminate();
    init(h.cs);
    loadWorld(makeLevel(h, 300, 0));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    CHECK(fpv_audio_configure(48000, 2) == FPV_OK, "audio configure");
    fpv_audio_set_volume(1.0f);
    fpv_audio_set_beep_volume(0.0f);
    fpv_audio_set_wind_noise_volume(0.0f);
    fpv_audio_set_listener(nullptr, nullptr);
    fpv_set_view(FPV_VIEW_PILOT);
    s.arm();
    s.rc.ch[2] = -0.5f;  // about a hover: the drone stays near the spawn
    std::vector<float> buf(2400 * 2);
    // left and right energy, once the pan and the travel time have glided to
    // the new pilot (moving the pilot 15 m glides the delay line, not a jump)
    auto ears = [&](double &l, double &r) {
        for (int i = 0; i < 10; i++) {
            s.run(0.05f);
            fpv_audio_read(buf.data(), 2400);
        }
        l = r = 0;
        for (int i = 0; i < 2400; i++) {
            l += buf[2 * i] * buf[2 * i];
            r += buf[2 * i + 1] * buf[2 * i + 1];
        }
    };
    struct Case {
        float right, fwd;  // the pilot, metres east and north of the drone
        float yaw;         // the drone's heading, degrees (it must not matter)
        int side;          // the ear expected louder: -1 left, 1 right
        const char *what;
    } cases[] = {
        {15, 0, 0, -1, "drone west of the pilot: left"},
        {15, 0, 90, -1, "drone west of the pilot, turned east: left"},
        {-15, 0, 0, 1, "drone east of the pilot: right"},
        {-15, 0, 180, 1, "drone east of the pilot, turned south: right"},
    };
    for (const Case &c : cases) {
        float pilot[3];
        h.pos(c.right, 0, c.fwd, pilot);
        fpv_drone_set_pilot_position(s.drone, pilot);
        s.rc.ch[3] = 0;
        // turn the drone to the heading (yaw rate in acro and angle: about
        // the time it takes is enough, the exact angle doesn't matter)
        if (c.yaw > 0) {
            s.rc.ch[3] = 0.5f;
            s.run(c.yaw / 180.0f);
            s.rc.ch[3] = 0;
        }
        double l, r;
        ears(l, r);
        double db = 10 * std::log10((r + 1e-12) / (l + 1e-12));
        std::printf("    %s: right - left %.1f dB\n", c.what, db);
        CHECK(l + r > 1e-6, "%s: the motors are heard (%.2e)", c.what, l + r);
        CHECK(c.side < 0 ? db < -3 : db > 3, "%s (%.1f dB)", c.what, db);
        // the same drone from the LOS view: the eyes on it, both ears alike,
        // even with a listener set (it is for the other views)
        fpv_set_view(FPV_VIEW_LOS);
        float away[3], q[4] = {0, 0, 0, 1};
        h.pos(c.right + 50, 0, c.fwd, away);
        fpv_audio_set_listener(away, q);
        ears(l, r);
        double los = 10 * std::log10((r + 1e-12) / (l + 1e-12));
        std::printf("    %s, LOS view: right - left %.1f dB\n", c.what, los);
        CHECK(std::fabs(los) < 1.0, "%s, LOS view: in the middle (%.1f dB)", c.what, los);
        fpv_audio_set_listener(nullptr, nullptr);
        fpv_set_view(FPV_VIEW_PILOT);
    }
    s.destroy();
    fpv_set_view(FPV_VIEW_FPV);
}

// The RC link (D36): on by default (1 W, dynamic power); on, Betaflight's OSD shows ELRS's
// link statistics, and out of range the packets stop: RXLOSS, failsafe.
void testRcLink() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    loadWorld(makeLevel(h, 300, 0));
    fpv_rc_link_config c;
    fpv_rc_link_config_defaults(&c);
    CHECK(fpv_rc_link_get_config(&c) == FPV_OK && c.enabled, "the RC link is on by default");
    CHECK(c.mode == FPV_RC_LINK_2G4_500HZ && c.max_power_mw == 1000 && c.dynamic_power,
          "default: 500 Hz, 1 W max, dynamic power (%u, %u mW, %d)", c.mode, c.max_power_mw, c.dynamic_power);
    c.enabled = 0;
    CHECK(fpv_rc_link_set_config(&c) == FPV_OK, "turn the link off: %s", fpv_last_error());
    fpv_rc_link_state st{};
    st.struct_size = sizeof st;
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    float pilot[3];
    h.pos(0, 0, -20, pilot);
    fpv_drone_set_pilot_position(s.drone, pilot);
    auto osdPos = [](int x, int y) { return (x & 31) | ((y & 31) << 5) | (1 << 11); };
    // the RSSI dBm alarm (-60 dBm by default) off: at 20 m the RSSI is about
    // that, and a blinking element is blank on every other frame
    std::string cmd = "set osd_link_quality_pos = " + std::to_string(osdPos(1, 3)) + "\n" +
                      "set osd_rssi_dbm_pos = " + std::to_string(osdPos(1, 4)) + "\n" +
                      "set osd_link_tx_power_pos = " + std::to_string(osdPos(1, 5)) + "\nset osd_rssi_dbm_alarm = -120\nsave";
    char *out = nullptr;
    CHECK(fpv_cli_exec(cmd.c_str(), &out) == FPV_OK, "osd setup: %s", fpv_last_error());
    fpv_free(out);
    auto row = [&](int y) {
        std::string t;
        for (int x = 1; x < 14; x++) {
            uint8_t ch = s.f.osd[y * FPV_OSD_COLS + x];
            t += ch >= 0x20 && ch < 0x7f ? (char)ch : ' ';
        }
        return t;
    };
    // the elements' own columns (warnings such as DISARMED reach further in)
    auto blank = [](const std::string &t) { return t.substr(0, 7).find_first_not_of(' ') == std::string::npos; };
    s.run(0.5f);
    CHECK(fpv_rc_link_get_state(&st) == FPV_OK && !st.enabled, "off: no link state");
    CHECK(blank(row(3)) && blank(row(4)) && blank(row(5)), "off: the OSD hides the link elements: [%s] [%s] [%s]",
          row(3).c_str(), row(4).c_str(), row(5).c_str());

    fpv_rc_link_config_defaults(&c);
    c.enabled = 1;
    c.mode = FPV_RC_LINK_2G4_500HZ;
    c.max_power_mw = 250;
    c.dynamic_power = 0;
    CHECK(fpv_rc_link_set_config(&c) == FPV_OK, "set config: %s", fpv_last_error());
    s.arm();
    s.rc.ch[2] = -0.8f;
    s.run(3.0f);  // past the ARMED splash, every element drawn
    fpv_rc_link_get_state(&st);
    std::printf("    20 m: LQ %.0f, RSSI %.0f dBm, SNR %.0f dB, %.0f mW; OSD [%s] [%s] [%s]\n", st.link_quality,
                st.rssi_dbm, st.snr_db, st.tx_power_mw, row(3).c_str(), row(4).c_str(), row(5).c_str());
    CHECK(st.enabled && st.connected && st.link_quality >= 99, "close: a perfect link, LQ %.0f", st.link_quality);
    CHECK(st.tx_power_mw == 250 && st.packet_rate_hz == 500, "fixed 250 mW at 500 Hz");
    CHECK(row(3).find("29:") != std::string::npos, "the OSD's link quality shows RFMD 29: [%s]", row(3).c_str());
    CHECK(row(4).find("-") != std::string::npos, "the OSD shows RSSI dBm: [%s]", row(4).c_str());
    CHECK(row(5).find("250") != std::string::npos, "the OSD shows the TX power: [%s]", row(5).c_str());
    CHECK(s.armed() && !(s.f.flags & FPV_DRONE_FAILSAFE), "armed, no failsafe");

    // 60 km away: nothing gets through, Betaflight goes to failsafe
    h.pos(0, 0, -60000, pilot);
    fpv_drone_set_pilot_position(s.drone, pilot);
    bool failsafe = false;
    s.run(3.0f, [&](float) { failsafe |= (s.f.flags & FPV_DRONE_FAILSAFE) != 0; });
    fpv_rc_link_get_state(&st);
    CHECK(failsafe, "out of range: failsafe");
    CHECK(!fpv_overlay_is_open() && fpv_overlay_render(0.016f) != nullptr,
          "failsafe from the link shows the lost signal hint, the overlay closed");
    CHECK(!st.connected && st.link_quality == 0, "out of range: no link, LQ %.0f", st.link_quality);

    // the link off again: every packet arrives
    c.enabled = 0;
    fpv_rc_link_set_config(&c);
    s.rc.ch[4] = -1;
    s.run(2.0f);
    fpv_rc_link_get_state(&st);
    CHECK(!st.enabled, "off again");
    CHECK(blank(row(3)) && blank(row(4)) && blank(row(5)), "off again: the link elements hidden: [%s] [%s] [%s]",
          row(3).c_str(), row(4).c_str(), row(5).c_str());
    CHECK(!(s.f.flags & FPV_DRONE_FAILSAFE), "off: the failsafe ends");
    s.destroy();
}


// --- portals, pushes, cargo, game controls -----------------------------------------

// Host quaternion of the rotation that takes the host axes (right, up,
// forward) to r2, u2, f2 (host vectors, unit, same handedness).
void quatFromAxes(const Host &h, const float r2[3], const float u2[3], const float f2[3], float q[4]) {
    // M = [r2 u2 f2] * [R U F]^T
    float m[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) m[i][j] = r2[i] * h.R[j] + u2[i] * h.U[j] + f2[i] * h.F[j];
    float tr = m[0][0] + m[1][1] + m[2][2];
    if (tr > 0) {
        float s = std::sqrt(tr + 1.0f) * 2;
        q[3] = 0.25f * s;
        q[0] = (m[2][1] - m[1][2]) / s;
        q[1] = (m[0][2] - m[2][0]) / s;
        q[2] = (m[1][0] - m[0][1]) / s;
    } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
        float s = std::sqrt(1.0f + m[0][0] - m[1][1] - m[2][2]) * 2;
        q[3] = (m[2][1] - m[1][2]) / s;
        q[0] = 0.25f * s;
        q[1] = (m[0][1] + m[1][0]) / s;
        q[2] = (m[0][2] + m[2][0]) / s;
    } else if (m[1][1] > m[2][2]) {
        float s = std::sqrt(1.0f + m[1][1] - m[0][0] - m[2][2]) * 2;
        q[3] = (m[0][2] - m[2][0]) / s;
        q[0] = (m[0][1] + m[1][0]) / s;
        q[1] = 0.25f * s;
        q[2] = (m[1][2] + m[2][1]) / s;
    } else {
        float s = std::sqrt(1.0f + m[2][2] - m[0][0] - m[1][1]) * 2;
        q[3] = (m[1][0] - m[0][1]) / s;
        q[0] = (m[0][2] + m[2][0]) / s;
        q[1] = (m[1][2] + m[2][1]) / s;
        q[2] = 0.25f * s;
    }
}

// An opening on a wall: centre (right, up, forward) metres, facing `out`
// (host unit vector), upright.
fpv_portal makePortal(const Host &h, float r, float u, float f, const float out[3], float halfW, float halfH) {
    fpv_portal p{};
    h.pos(r, u, f, p.position);
    float up[3] = {h.U[0], h.U[1], h.U[2]};
    // right = k * (up x out), with k the host's handedness (R = k * U x F)
    float uxf[3] = {h.U[1] * h.F[2] - h.U[2] * h.F[1], h.U[2] * h.F[0] - h.U[0] * h.F[2], h.U[0] * h.F[1] - h.U[1] * h.F[0]};
    float k = h.R[0] * uxf[0] + h.R[1] * uxf[1] + h.R[2] * uxf[2];
    float right[3] = {k * (up[1] * out[2] - up[2] * out[1]), k * (up[2] * out[0] - up[0] * out[2]),
                      k * (up[0] * out[1] - up[1] * out[0])};
    quatFromAxes(h, right, up, out, p.rotation);
    p.half_width = halfW * h.upm;
    p.half_height = halfH * h.upm;
    return p;
}

// A drone thrown at an opening on a wall comes out of the linked one on
// another wall, moving out of it; the wall around a too small opening stops it.
void testPortals() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    World w = makeLevel(h, 100, 10);  // the wall across forward at 10 m
    {
        // a second wall: across right at 30 m
        float a[3], b[3], c[3], d[3];
        h.pos(30, -1, -50, a);
        h.pos(30, -1, 50, b);
        h.pos(30, 60, 50, c);
        h.pos(30, 60, -50, d);
        w.quad(a, b, c, d);
    }
    loadWorld(w);
    float back[3] = {-h.F[0], -h.F[1], -h.F[2]}, left[3] = {-h.R[0], -h.R[1], -h.R[2]};
    fpv_portal_link link{};
    link.a = makePortal(h, 0, 3, 10, back, 0.8f, 1.4f);   // on the wall ahead, facing the drone
    link.b = makePortal(h, 30, 3, 0, left, 0.8f, 1.4f);   // on the wall to the right, facing back left
    CHECK(fpv_portals_set(&link, 1) == FPV_OK, "portals_set: %s", fpv_last_error());

    // the lens sits ahead of the centre: with the centre 3 cm before the
    // opening, the camera already looks out of the other one
    Session c;
    float p[3], v[3];
    h.pos(0, 3, 9.97f, p);
    c.spawn(p);
    c.run(0.02f);
    std::printf("    centre at fwd %.3f, camera at right %.2f fwd %.2f\n", h.fwd(c.f.position),
                h.right(c.f.camera.position), h.fwd(c.f.camera.position));
    CHECK(c.f.portal_passes == 0 && h.fwd(c.f.position) < 10, "the centre has not passed yet");
    CHECK(h.right(c.f.camera.position) > 25 && h.dir(c.f.camera.forward, h.R) < -0.9f,
          "the camera looks out of the right wall's opening, to the left");
    c.destroy();

    // thrown at the opening at 15 m/s
    auto thrown = [&](Session &s, int &impactsBefore, float pos[3], float vel[3]) {
        h.pos(0, 5, 0, p);
        s.spawn(p);
        for (int i = 0; i < 3; i++) v[i] = h.F[i] * 15 * h.upm;
        s.run(0.02f);
        fpv_drone_push(s.drone, v, 1);
        impactsBefore = 0;
        bool seen = false;
        s.run(1.2f, [&](float) {
            if (s.f.portal_passes == 0) impactsBefore += (int)s.f.impact_count;
            else if (!seen) {
                seen = true;
                std::memcpy(pos, s.f.position, sizeof(float) * 3);
                std::memcpy(vel, s.f.velocity, sizeof(float) * 3);
            }
        });
    };
    Session s;
    int impacts;
    float at[3] = {0, 0, 0}, vel[3] = {0, 0, 0};
    thrown(s, impacts, at, vel);
    std::printf("    out of the portal at right %.2f up %.2f fwd %.2f, velocity right %.2f up %.2f m/s, last %d\n",
                h.right(at), h.up(at), h.fwd(at), h.dir(vel, h.R) / h.upm, h.dir(vel, h.U) / h.upm, s.f.last_portal);
    CHECK(s.f.portal_passes == 1 && s.f.last_portal == 0, "one pass, into side a (%u, %d)", s.f.portal_passes,
          s.f.last_portal);
    CHECK(h.right(at) < 30 && h.right(at) > 29, "came out just in front of the right wall (%.2f)", h.right(at));
    CHECK(std::fabs(h.fwd(at)) < 0.8f && std::fabs(h.up(at) - 3) < 1.4f, "within the exit (fwd %.2f, up %.2f)",
          h.fwd(at), h.up(at));
    CHECK(h.dir(vel, h.R) / h.upm < -11, "moving out of the exit at speed, to the left (%.2f m/s)",
          h.dir(vel, h.R) / h.upm);
    CHECK(std::fabs(h.dir(vel, h.F)) / h.upm < 1, "no forward speed left (%.2f m/s)", h.dir(vel, h.F) / h.upm);
    CHECK(impacts == 0, "nothing hit on the way through (%d impacts)", impacts);
    s.destroy();

    // too narrow for the quad: the wall around it stops it
    link.a.half_width = link.a.half_height = 0.03f * h.upm;
    fpv_portals_set(&link, 1);
    Session t;
    thrown(t, impacts, at, vel);
    CHECK(t.f.portal_passes == 0, "no pass through a 6 cm opening");
    CHECK(impacts > 0 && h.fwd(t.f.position) < 10, "hit the wall instead (%d impacts, fwd %.2f)", impacts,
          h.fwd(t.f.position));
    t.destroy();
    fpv_portals_set(nullptr, 0);
}

// fpv_drone_push sets or adds velocity at once.
void testPush() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3], v[3];
    h.pos(0, 20, 0, p);
    s.spawn(p);
    s.run(0.05f);
    for (int i = 0; i < 3; i++) v[i] = h.F[i] * 6;
    CHECK(fpv_drone_push(s.drone, v, 1) == FPV_OK, "push: %s", fpv_last_error());
    s.run(0.03f);
    CHECK(std::fabs(h.dir(s.f.velocity, h.F) - 6) < 0.3f, "forward 6 m/s after a replacing push (%.2f)",
          h.dir(s.f.velocity, h.F));
    fpv_drone_push(s.drone, v, 0);
    s.run(0.03f);
    CHECK(std::fabs(h.dir(s.f.velocity, h.F) - 12) < 0.5f, "12 m/s after an added push (%.2f)",
          h.dir(s.f.velocity, h.F));
    s.destroy();
}

// Cargo: hangs under the quad (it rests on it), and its weight slows a climb.
void testCargo() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    auto climb = [&](const fpv_cargo *cargo, float &rest) {
        Session s;
        float p[3];
        h.pos(0, 1.5f, 0, p);  // picked up in the air, then it settles on the cargo
        s.spawn(p);
        if (cargo) CHECK(fpv_drone_set_cargo(s.drone, cargo) == FPV_OK, "set_cargo: %s", fpv_last_error());
        s.run(1.5f);
        rest = h.up(s.f.position);
        s.arm();
        float y0 = h.up(s.f.position);
        s.rc.ch[2] = 1;
        s.run(0.6f);
        float gained = h.up(s.f.position) - y0;
        s.destroy();
        return gained;
    };
    float restBare, restCargo;
    float bare = climb(nullptr, restBare);
    fpv_cargo c;
    fpv_cargo_defaults(&c);
    c.mass = 1.0f;
    h.pos(0, -0.4f, 0, c.offset);
    c.radius = 0.25f;
    float loaded = climb(&c, restCargo);
    std::printf("    rest height %.2f m bare, %.2f m on its cargo; full-throttle climb in 0.6 s: %.2f m bare, %.2f m "
                "with 1 kg\n", restBare, restCargo, bare, loaded);
    CHECK(restCargo > restBare + 0.5f, "rests on the cargo's sphere (%.2f vs %.2f)", restCargo, restBare);
    CHECK(loaded < bare * 0.8f, "the cargo's weight slows the climb (%.2f vs %.2f m)", loaded, bare);
    CHECK(fpv_drone_set_cargo(nullptr, &c) != FPV_OK, "no drone, no cargo");
}

// Cargo on a line: picked up off the ground next to the quad, it rests there
// with the line slack, the winch reels it in, a climb lifts it (the line
// taut, the climb slower than bare) without the quad tumbling, it swings
// back under the quad, and a drop lets it go.
void testCargoOnLine() {
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    float bare;  // the same climb without cargo
    {
        Session b;
        float bp[3];
        h.pos(0, 0.5f, 0, bp);
        b.spawn(bp);
        b.run(3.2f);
        b.arm();
        float y = h.up(b.f.position);
        b.rc.ch[2] = 1;
        b.run(0.8f);
        bare = h.up(b.f.position) - y;
        b.destroy();
    }
    Session s;
    float p[3];
    h.pos(0, 0.5f, 0, p);
    s.spawn(p);
    s.run(1.0f);  // settled on the ground
    float drone0[3];
    std::memcpy(drone0, s.f.position, sizeof drone0);
    fpv_cargo c;
    fpv_cargo_defaults(&c);
    c.mass = 0.35f;
    c.radius = 0.15f * h.upm;
    float cube[3];
    h.pos(0, 0.15f, 0.6f, cube);  // resting on the ground 0.6 m ahead
    for (int i = 0; i < 3; i++) c.offset[i] = cube[i] - drone0[i];
    c.line_length = 0.25f * h.upm;
    CHECK(fpv_drone_set_cargo(s.drone, &c) == FPV_OK, "set_cargo on a line: %s", fpv_last_error());
    s.run(0.2f);
    CHECK((s.f.cargo_flags & (FPV_CARGO_CARRIED | FPV_CARGO_ON_LINE)) == (FPV_CARGO_CARRIED | FPV_CARGO_ON_LINE),
          "carried on a line (flags %x)", s.f.cargo_flags);
    CHECK(std::fabs(h.up(s.f.cargo_position) - 0.15f) < 0.05f, "resting on the ground (%.2f m)",
          h.up(s.f.cargo_position));
    s.run(2.0f);  // the winch reels it in: dragged to under the quad
    float gap[3];
    for (int i = 0; i < 3; i++) gap[i] = s.f.cargo_position[i] - s.f.position[i];
    float horiz = std::hypot(h.right(gap), h.fwd(gap));
    CHECK(horiz < 0.3f, "reeled in under the quad (%.2f m off)", horiz);

    s.arm();
    float y0 = h.up(s.f.position);
    s.rc.ch[2] = 1;
    float minUp = 1;
    s.run(0.8f, [&](float) {
        float up[3], q[4];
        std::memcpy(q, s.f.rotation, sizeof q);
        // the quad's up axis: rotation of (0,1,0) in this frame
        up[1] = 1 - 2 * (q[0] * q[0] + q[2] * q[2]);
        minUp = std::min(minUp, up[1]);
    });
    float gained = h.up(s.f.position) - y0;
    float cargoUp = h.up(s.f.cargo_position);
    std::printf("    climb with 0.35 kg on the line in 0.8 s: %.2f m, cargo at %.2f m, quad's up >= %.2f\n", gained,
                cargoUp, minUp);
    CHECK(gained > 1.0f, "it climbs (%.2f m)", gained);
    CHECK(gained < bare * 0.95f, "slower than bare: the cargo weighs (%.2f vs %.2f m)", gained, bare);
    CHECK(cargoUp > 0.6f, "the cargo is lifted (%.2f m)", cargoUp);
    CHECK(s.f.cargo_flags & FPV_CARGO_LINE_TAUT, "the line is taut while lifting");
    CHECK(minUp > 0.9f, "the quad stays level, no tumbling (up %.2f)", minUp);
    for (int i = 0; i < 3; i++) gap[i] = s.f.position[i] - s.f.cargo_position[i];
    float dist = std::sqrt(gap[0] * gap[0] + gap[1] * gap[1] + gap[2] * gap[2]) / h.upm;
    CHECK(dist < 0.25f + 0.2f + 0.05f, "within its line of the hook (%.2f m)", dist);
    s.rc.ch[2] = -1;
    CHECK(fpv_drone_set_cargo(s.drone, nullptr) == FPV_OK, "drop");
    s.run(0.05f);
    CHECK(s.f.cargo_flags == 0, "nothing carried after the drop");
    c.line_length = -1;
    CHECK(fpv_drone_set_cargo(s.drone, &c) != FPV_OK, "a negative line is refused");
    s.destroy();
}

// Game controls from the keyboard: a button acts while held, a switch flips
// on each press; presses are counted between polls; keys don't count while
// the overlay is open.
void testGameControls() {
    fpv_control_desc c[2];
    std::memset(c, 0, sizeof c);
    c[0].struct_size = c[1].struct_size = sizeof(fpv_control_desc);
    c[0].id = 1;
    c[0].name = "test.fire";
    c[0].label = "Fire";
    c[0].kind = FPV_CONTROL_INSTANT;
    c[0].key = 'G';
    c[0].gamepad_button = FPV_GAMEPAD_NONE;
    c[1] = c[0];
    c[1].id = 2;
    c[1].name = "test.grab";
    c[1].label = "Grab";
    c[1].kind = FPV_CONTROL_SWITCH;
    c[1].key = 'H';
    CHECK(fpv_controls_set(c, 2) == FPV_OK, "controls_set: %s", fpv_last_error());
    c[1].id = 1;
    CHECK(fpv_controls_set(c, 2) != FPV_OK, "duplicate ids refused");
    c[1].id = 2;
    fpv_controls_set(c, 2);
    Host h(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
    Session s;
    float p[3];
    h.pos(0, 0, 0, p);
    s.spawn(p);
    uint32_t n = 0;
    auto key = [&](int k, int down) {
        fpv_input_key(k, down);
        s.run(0.02f);
    };
    key('G', 1);
    CHECK(fpv_control_poll(1, &n) == 1 && n == 1, "fire held, one press (%u)", n);
    CHECK(fpv_control_poll(1, &n) == 1 && n == 0, "still held, no new press (%u)", n);
    key('G', 0);
    key('G', 1);
    key('G', 0);
    CHECK(fpv_control_poll(1, &n) == 0 && n == 1, "a tap between two polls counts (%u)", n);
    key('H', 1);
    key('H', 0);
    CHECK(fpv_control_poll(2, &n) == 1 && n == 1, "grab on after a press (%u)", n);
    key('H', 1);
    key('H', 0);
    CHECK(fpv_control_poll(2, &n) == 0 && n == 0, "grab off after the next one (%u)", n);
    fpv_overlay_set_open(1);
    key('G', 1);
    CHECK(fpv_control_poll(1, &n) == 0 && n == 0, "no game keys while the overlay is open");
    key('G', 0);
    fpv_overlay_set_open(0);
    CHECK(fpv_control_poll(99, &n) == 0 && n == 0, "unknown control is off");
    fpv_controls_set(nullptr, 0);
    s.destroy();
}

// A game that didn't ask for the feature, on a data folder a kamikaze game
// used: no bomb, no switches, and the kamikaze game's choices survive it.
void testKamikazeOff() {
    const fpv_coord_system cs = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    const bool was = g_kamikaze;
    const int bomb = g_bomb;
    g_bomb = -1;  // as the quad has it
    // a data folder no game used yet, whatever made the test's own
    const std::string dataDir = g_dataDir;
    g_dataDir += "/plain-first";
    float p[3] = {0, 0, 0};
    auto restart = [&](bool on) {
        fpv_global_terminate();
        g_kamikaze = on;
        init(cs);
        loadWorld(makeLevel(Host(cs), 100, 0));
    };
    // a plain game makes the quad's EEPROM: no warhead state on its OSD
    restart(false);
    {
        Session s;
        s.spawn(p);
        s.run(0.2f);
        s.destroy();
    }
    CHECK(!(osdPosOf("osd_custom_msg0_pos") & 0x800), "plain game: the element is hidden");
    // the same quad in a kamikaze game: shown, once
    restart(true);
    CHECK(osdPosOf("osd_custom_msg0_pos") & 0x800, "kamikaze game: the element is shown on a plain game's EEPROM");
    CHECK(fpv_kamikaze_set_installed(1) == FPV_OK, "install: %s", fpv_last_error());
    fpv_kamikaze_config c;
    fpv_kamikaze_config_defaults(&c);
    c.payload_mass = 0.123f;
    CHECK(fpv_kamikaze_set_config(&c) == FPV_OK, "config: %s", fpv_last_error());
    {
        Session s;
        s.spawn(p);
        s.run(1.0f);  // past Betaflight's boot logo
        skipStats(s);
        CHECK(osdHas(s.f, "BOMB_SAFE"), "kamikaze game: the bomb's OSD line");
        s.destroy();
    }

    // the plain game again
    restart(false);
    {
        Session s;
        s.spawn(p);
        s.run(1.0f);
        skipStats(s);
        CHECK(!fpv_kamikaze_is_installed(), "no bomb in a plain game");
        CHECK(!osdHas(s.f, "BOMB"), "no bomb on the OSD");
        s.rc.ch[kBomb] = 1;
        s.rc.ch[kExplode] = 1;
        s.run(0.3f);
        CHECK(!std::strstr(s.f.arming_disable_text, "BOMB"), "the bomb switch blocks nothing: %s",
              s.f.arming_disable_text);
        takeOff(s, 0.5f);
        CHECK(s.armed() && !(s.f.flags & FPV_DRONE_DETONATED), "it flies (%s)", s.f.arming_disable_text);

        fpv_kamikaze_state k{};
        k.struct_size = sizeof k;
        CHECK(fpv_kamikaze_get_state(s.drone, &k) == FPV_ERROR_NOT_ENABLED, "state refused");
        CHECK(fpv_kamikaze_set_installed(0) == FPV_ERROR_NOT_ENABLED, "install refused");
        CHECK(fpv_kamikaze_set_config(&c) == FPV_ERROR_NOT_ENABLED, "config refused");
        CHECK(fpv_kamikaze_get_config(&c) == FPV_ERROR_NOT_ENABLED, "reading the config refused");
        CHECK(fpv_kamikaze_detonate(s.drone, 1) == FPV_ERROR_NOT_ENABLED, "detonation refused");
        CHECK(fpv_kamikaze_set_bomb_switch_setup(1) == FPV_ERROR_NOT_ENABLED, "bomb switch setup refused");
        CHECK(fpv_kamikaze_set_ending_support(1, 4, 0, 2) == FPV_ERROR_NOT_ENABLED, "ending support refused");
        fpv_detonation d{};
        d.struct_size = sizeof d;
        CHECK(fpv_kamikaze_next_detonation(&d) == 0, "no detonation");
        fpv_cheats_set_support(FPV_CHEATS_SUPPORTED | FPV_CHEATS_BOMB_ALWAYS);
        CHECK(!fpv_kamikaze_is_installed(), "FPV_CHEATS_BOMB_ALWAYS does nothing");
        fpv_cheats_set_support(0);

        // frames of kamikaze builds before 1.13.0 (another layout)
        for (uint32_t size : {4632u, 4872u, 4888u, 6208u}) {
            std::vector<uint64_t> old(size / 8 + 1);
            fpv_frame *f = reinterpret_cast<fpv_frame *>(old.data());
            f->struct_size = size;
            CHECK(fpv_drone_tick(s.drone, 0.01f, f) == FPV_ERROR_ABI_MISMATCH, "a %u byte frame is refused", size);
        }
        s.destroy();
    }
    // back to defaults in the plain game: the element is hidden again
    char *o = nullptr;
    fpv_cli_exec("defaults\nsave\n", &o);
    fpv_free(o);
    CHECK(!(osdPosOf("osd_custom_msg0_pos") & 0x800), "plain defaults: the element is hidden");

    // the kamikaze game: everything as it was left
    restart(true);
    CHECK(fpv_kamikaze_is_installed(), "the quad still has its bomb");
    c.struct_size = sizeof c;
    CHECK(fpv_kamikaze_get_config(&c) == FPV_OK && std::fabs(c.payload_mass - 0.123f) < 1e-4f, "its payload (%.3f)",
          c.payload_mass);
    CHECK(osdPosOf("osd_custom_msg0_pos") & 0x800, "the element is shown after the plain game's defaults");
    // hidden by the player: it stays hidden
    fpv_cli_exec("set osd_custom_msg0_pos = 0\nsave\n", &o);
    fpv_free(o);
    restart(true);
    CHECK(!(osdPosOf("osd_custom_msg0_pos") & 0x800), "the player's hidden element stays hidden");
    g_bomb = bomb;
    g_dataDir = dataDir;
    restart(was);
}

// The settings are the data folder's: a new start on another folder, or on
// one whose settings.json is gone, takes nothing from the last one (the quads
// with a bomb came along, so a quad had one in a folder that never installed it).
void testSettingsPerFolder() {
    namespace fs = std::filesystem;
    const fpv_coord_system cs = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1);
    const bool was = g_kamikaze;
    const int bomb = g_bomb;
    const std::string dataDir = g_dataDir;
    g_kamikaze = true;
    g_bomb = -1;  // as the quad has it
    auto restart = [&](const char *folder) {
        fpv_global_terminate();
        g_dataDir = dataDir + folder;
        init(cs);
        loadWorld(makeLevel(Host(cs), 100, 0));
    };
    fpv_control_desc c;
    std::memset(&c, 0, sizeof c);
    c.struct_size = sizeof c;
    c.id = 1;
    c.name = "test.fire";
    c.label = "Fire";
    c.kind = FPV_CONTROL_INSTANT;
    c.key = 'G';
    c.gamepad_button = FPV_GAMEPAD_NONE;
    CHECK(fpv_controls_set(&c, 1) == FPV_OK, "controls_set: %s", fpv_last_error());
    // the bomb on the quad, and the player's key for "Fire" (K, not G)
    auto check = [&](const char *what, bool theirs) {
        const float p[3] = {0, 0, 0};
        Session s;
        s.spawn(p);
        s.run(0.2f);
        const fpv_kamikaze_state k = warhead(s.drone);
        CHECK((fpv_kamikaze_is_installed() != 0) == theirs, "%s: bomb installed %d", what, fpv_kamikaze_is_installed());
        CHECK(((k.flags & FPV_KAMIKAZE_INSTALLED) != 0) == theirs && (k.payload_mass > 0) == theirs,
              "%s: the drone's bomb (flags %x, %.3f kg)", what, k.flags, k.payload_mass);
        for (int key : {'K', 'G'}) {
            uint32_t n = 0;
            fpv_input_key(key, 1);
            s.run(0.02f);
            fpv_input_key(key, 0);
            s.run(0.02f);
            fpv_control_poll(1, &n);
            CHECK((n == 1) == ((key == 'K') == theirs), "%s: %c fires %u times", what, key, n);
        }
        CHECK(fpv_sim_get_options() == (theirs ? (uint32_t)FPV_SIM_NO_BATTERY_DRAIN : 0u), "%s: options %u", what,
              fpv_sim_get_options());
        s.destroy();
    };

    fpv_global_terminate();
    g_dataDir = dataDir + "/one";
    fs::create_directories(g_dataDir);
    writeSettings(R"({"version": 1, "preset": "freestyler-5", "batteryDrain": false,
        "controlKeys": {"test.fire": 75}, "kamikazeInstalled": ["freestyler-5"]})");
    restart("/one");
    check("the first folder", true);
    fpv_overlay_set_toggle_key(FPV_KEY_F8 + 1);
    restart("/two");
    check("a new folder", false);
    restart("/one");
    check("the first folder again", true);
    fpv_global_terminate();
    fs::remove(fs::path(g_dataDir) / "settings.json");
    restart("/one");
    check("its settings.json deleted", false);
    // but the overlay stays reachable with the key the game chose
    fpv_sim_set_options(0);  // saves
    CHECK(readSettings().find("\"overlayToggleKey\": " + std::to_string(FPV_KEY_F8 + 1)) != std::string::npos,
          "the overlay's key is kept");

    fpv_overlay_set_toggle_key(FPV_KEY_F8);
    fpv_controls_set(nullptr, 0);
    g_kamikaze = was;
    g_bomb = bomb;
    restart("");
}

// The camera's field of view before the first start: no drone presets yet and
// no data folder, so nothing to read past and no settings.json to leave in the
// folder the game runs in.
void testFovBeforeInit() {
    namespace fs = std::filesystem;
    const fs::path stray = "settings.json";
    std::error_code ec;
    CHECK(!fs::exists(stray, ec), "a settings.json in the folder the tests run in: delete it");
    CHECK(fpv_camera_set_fov(100) == FPV_OK && fpv_camera_get_fov() == 100, "set before init: %.1f", fpv_camera_get_fov());
    CHECK(fpv_camera_set_fov(0) == FPV_OK, "back to the preset's: %s", fpv_last_error());
    CHECK(!fs::exists(stray, ec), "no settings.json without a data folder");
}

int main(int argc, char **argv) {
    std::setvbuf(stdout, nullptr, _IONBF, 0);  // keep output if a test crashes
    std::string filter = argc > 1 ? argv[1] : "";
    // tests to leave out, comma-separated (a CI job that can't run them yet)
    const char *skipEnv = std::getenv("LIBFPV_TEST_SKIP");
    std::string skip = skipEnv ? skipEnv : "";
    const char *kamikazeEnv = std::getenv("LIBFPV_TEST_KAMIKAZE");
    const bool allKamikaze = kamikazeEnv && std::strcmp(kamikazeEnv, "1") == 0;
    namespace fs = std::filesystem;
    g_dataDir = makeTempDir("libfpv-test", allKamikaze ? "-k" : "").string();
    std::string corpus = LIBFPV_TEST_DIFF_DIR;
    // tests built on one machine and run on another (CI's Windows runner)
    if (const char *dir = std::getenv("LIBFPV_TEST_DIFF_DIR")) corpus = dir;

    testVersionAndErrors();
    testFovBeforeInit();
    testSharedDataDir();
    // the shared folder's files (Time on sticks) in the test's folder, not
    // the player's
    setEnv("LIBFPV_DATA_DIR", g_dataDir.c_str());
    if (!init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1))) return 1;

    std::vector<Test> tests = {
        {"arm_disarm", testArmDisarm},
        {"paused_sticks_ignored", testPausedSticksIgnored},
        {"turtle", testTurtle},
        {"turtle_disarmed", testTurtleDisarmed},
        {"camera_clearance", testCameraClearance},
        {"eeprom_upgrade", testEepromUpgrade},
        {"pid_profile_cells", testPidProfileByCells},
        {"default_diff", testDefaultDiff},
        {"diff_transfer", testDiffTransfer},
        {"first_run_small_angle_camera_angle", testFirstRunSmallAngleCameraAngle},
        {"second_drone_rejected", testSecondDroneRejected},
        {"hover", testHover},
        {"keyboard_hover", testKeyboardHover},
        {"punch_out", testPunchOut},
        {"flight_realism", testFlightRealism},
        {"high_speed_throttle_cut", testHighSpeedThrottleCut},
        {"idle_attitude", testIdleAttitude},
        {"battery_endurance", testBatteryEndurance},
        {"dead_battery", testDeadBattery},
        {"air65_blackbox", testAir65Blackbox},
        {"wall_crash", testWallCrash},
        {"thirty_mps_thin_wall", testThirtyMetersPerSecond},
        {"motor_burnout", testMotorBurnout},
        {"respawn_from_water", testRespawnFromWater},
        {"presets", testPresets},
        {"preset_switch_battery", testPresetSwitchBattery},
        {"preset_switch_rest", testPresetSwitchRest},
        {"preset_switch_air", testPresetSwitchAir},
        {"import_after_armed", testImportAfterArmed},
        {"cli", testCli},
        {"rpm_filter", testRpmFilter},
        {"osd_element_names", testOsdElementNames},
        {"live_save", testLiveSave},
        {"diff_import", [&] { testDiffImport(corpus); }},
        {"axes_y_up_right", [] { testAxes(FPV_COORDS_Y_UP_RIGHT_HANDED, 1, "Y-up right-handed"); }},
        {"axes_y_up_left", [] { testAxes(FPV_COORDS_Y_UP_LEFT_HANDED, 1, "Y-up left-handed"); }},
        {"axes_z_up_left_cm", [] { testAxes(FPV_COORDS_Z_UP_LEFT_HANDED, 100, "Z-up left-handed (cm)"); }},
        {"axes_z_up_right_in", [] { testAxes(FPV_COORDS_Z_UP_RIGHT_HANDED, 39.37f, "Z-up right-handed (in)"); }},
        {"wind_drift", testWindDrift},
        {"wind_shelter", testWindShelter},
        {"wind_sources", testWindSources},
        {"resting_yaw", testRestingYaw},
        {"slow_far_from_origin", testSlowFarFromOrigin},
        {"perch_logic_rate", testPerchLogicRate},
        {"perch_carried", testPerchCarried},
        {"spawn_on_slope", testSpawnOnSlope},
        {"perch_moving", testPerchMoving},
        {"perch_moving_threaded", testPerchMovingThreaded},
        {"perch_moving_raycast", testPerchMovingRaycast},
        {"perch_explore", testPerchExplore},
        {"gps", testGps},
        {"gps_elements_after_reboot", testGpsElementsAfterReboot},
        {"osd_profiles", testOsdProfiles},
        {"osd_audio_overlay", testOsdAudioOverlay},
        {"measured_sound", testMeasuredSound},
        {"osd_hd_canvas", testOsdHdCanvas},
        {"boot_logo_on_spawn", testBootLogoOnSpawn},
        {"osd_refresh", testOsdRefresh},
        {"sim_options", testSimOptions},
        {"cheats", testCheats},
        {"disable_collisions", testDisableCollisions},
        {"keep_pilot_in_range", testKeepPilotInRange},
        {"fly_tab_options", testFlyTabOptions},
        {"flight_profiles", testFlightProfiles},
        {"osd_allow_editing", testOsdAllowEditing},
        {"pilot_config", testPilotConfig},
        {"video_host_raycast", testVideoHostRaycast},
        {"rc_link", testRcLink},
        // before anything that opens the pilot view without a new
        // fpv_global_init after it: once the goggles have come off
        // (pilotViewUsed, kept for the session), the pilot view hint never
        // shows again
        {"hints", testHints},
        {"pilot_ears_y_up_right", [] { testPilotEars(FPV_COORDS_Y_UP_RIGHT_HANDED, 1); }},
        {"pilot_ears_z_up_right_in", [] { testPilotEars(FPV_COORDS_Z_UP_RIGHT_HANDED, 39.37f); }},
        {"replace_props", testReplaceProps},
        {"camera_fov", testCameraFov},
        {"real_lens", testRealLens},
        {"chase_camera", testChaseCamera},
        {"gravity_feel", testGravityFeel},
        {"overlay_embedded", testOverlayEmbedded},
        {"overlay_layout", testOverlayLayout},
        {"raycast_ground_at_spawn", testRaycastGroundAtSpawn},
        {"raycast_ground_after_recreate", testRaycastGroundAfterRecreate},
        {"raycast_ground_held_by_reset", testRaycastGroundHeldByReset},
        {"raycast_ground_two_sided_at_spawn", testRaycastGroundTwoSidedAtSpawn},
        {"pinned", testPinned},
        {"real_time_overrun", testRealTimeOverrun},
        {"terminate_reinit", testTerminateReinit},
        {"settings_per_folder", testSettingsPerFolder},
        {"threaded", testThreadedMode},
        {"portals", testPortals},
        {"push", testPush},
        {"cargo", testCargo},
        {"cargo_on_line", testCargoOnLine},
        {"game_controls", testGameControls},
        {"replay_round_trip", testReplayRoundTrip},
        {"replay_playback", testReplayPlayback},
        {"replay_ground_hold", testReplayGroundHold},
        {"kamikaze_arming_block", testKamikazeArmingBlock},
        {"kamikaze_impact", testKamikazeImpact},
        {"kamikaze_explode_switch", testKamikazeExplodeSwitch},
        {"kamikaze_hd_aim_dot", testKamikazeHdAimDot},
        {"kamikaze_ground_tap", testKamikazeGroundTap},
        {"kamikaze_payload", testKamikazePayload},
        {"kamikaze_install", testKamikazeInstall},
        {"kamikaze_ending", testKamikazeEnding},
        {"kamikaze_overlay_layout", testOverlayLayout},
        {"no_kamikaze", testKamikazeOff},
    };
    int ran = 0;
    const std::string dataRoot = g_dataDir;
    for (auto &t : tests) {
        if (!filter.empty() && ("," + filter + ",").find("," + std::string(t.name) + ",") == std::string::npos) continue;
        if (!skip.empty() && ("," + skip + ",").find("," + std::string(t.name) + ",") != std::string::npos) {
            std::printf("[ SKIP ] %s (LIBFPV_TEST_SKIP)\n", t.name);
            continue;
        }
        // Every test starts from a fresh libfpv in a folder of its own: no
        // test sees what an earlier one left behind (the quads' EEPROMs,
        // settings, sim state), so the results do not depend on which tests
        // ran before or in what order a platform lists the diff corpus.
        fpv_global_terminate();
        g_dataDir = (fs::path(dataRoot) / t.name).string();
        const bool kamikazeTest = std::string(t.name).rfind("kamikaze", 0) == 0;
        g_kamikaze = allKamikaze || kamikazeTest;
        g_bomb = kamikazeTest;
        if (std::string(t.name) != "threaded" && std::string(t.name) != "perch_moving_threaded") init(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1));
        if (fpv_is_initialized()) {
            // a plain 200 m ground in the default convention
            loadWorld(makeLevel(Host(fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1)), 100, 0));
            // the other tests fly a bare quad and read Betaflight's own OSD
            // (the bomb is not installed by default)
            fpv_kamikaze_config kc;
            fpv_kamikaze_config_defaults(&kc);
            if (g_kamikaze) fpv_kamikaze_set_config(&kc);
        }
        int before = g_failures;
        auto t0 = std::chrono::steady_clock::now();
        std::printf("[ RUN  ] %s\n", t.name);
        std::fflush(stdout);
        t.fn();
        double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::printf("[ %s ] %s (%.0f ms)\n", g_failures == before ? " OK " : "FAIL", t.name, ms);
        ran++;
    }
    fpv_global_terminate();
    std::error_code ec;
    fs::remove_all(dataRoot, ec);
    std::printf("\n%d tests, %d checks, %d failures\n", ran, g_checks, g_failures);
    return g_failures ? 1 : 0;
}
