// libfpv - the bridge's collision with gaps (src/bridge/ray_hits.h).
//
// Plays a game that talks to libfpv-bridge: a wall with a window-sized gap,
// raycasts around the drone every frame, as a mod casts them (see GameRays),
// and libfpv's own rays answered from those through ray_hits.h, a frame late.
// The bridge program itself isn't needed, so this runs on every platform
// (tests/bridge_client.c drops the drone through a hatch in the real one).
//
// The drone must pass a gap it fits through, in the middle or not, slow, fast
// and in slow frames. The solid wall must still stop it, and the ground must
// carry it: spawned, respawned, landing.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <string>
#include <vector>

#include "bridge/ray_hits.h"
#include "libfpv.h"

namespace {

int g_failures = 0, g_checks = 0;
#define CHECK(cond, ...)                      \
    do {                                      \
        g_checks++;                           \
        if (!(cond)) {                        \
            g_failures++;                     \
            std::printf("  FAIL: " __VA_ARGS__); \
            std::printf("\n");                \
        }                                     \
    } while (0)

struct V {
    float x = 0, y = 0, z = 0;  // right, forward, up (m)
};
V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator*(V a, float s) { return {a.x * s, a.y * s, a.z * s}; }
float dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
float len(V a) { return std::sqrt(dot(a, a)); }
V norm(V a) { return a * (1 / len(a)); }
V vec(const float *p) { return {p[0], p[1], p[2]}; }

// --- the game's level ---------------------------------------------------------------

struct Hit {
    V point, normal;
};
struct Level {
    std::vector<V> tri;  // 3 per triangle
    void quad(V a, V b, V c, V d) { tri.insert(tri.end(), {a, b, c, a, c, d}); }
    void box(V lo, V hi) {
        V p[8];
        for (int i = 0; i < 8; i++) p[i] = {i & 1 ? hi.x : lo.x, i & 2 ? hi.y : lo.y, i & 4 ? hi.z : lo.z};
        quad(p[0], p[1], p[3], p[2]), quad(p[4], p[5], p[7], p[6]);
        quad(p[0], p[1], p[5], p[4]), quad(p[2], p[3], p[7], p[6]);
        quad(p[0], p[2], p[6], p[4]), quad(p[1], p[3], p[7], p[5]);
    }
    // The game's line test, from a to b: the normal faces the ray.
    bool cast(V a, V b, Hit &out) const {
        V d = b - a;
        float best = 1;
        bool found = false;
        for (size_t i = 0; i < tri.size(); i += 3) {
            V e1 = tri[i + 1] - tri[i], e2 = tri[i + 2] - tri[i], p = cross(d, e2);
            float det = dot(e1, p);
            if (std::fabs(det) < 1e-9f) continue;
            V s = a - tri[i], q = cross(s, e1);
            float u = dot(s, p) / det, v = dot(d, q) / det, t = dot(e2, q) / det;
            if (u < 0 || v < 0 || u + v > 1 || t < 0 || t > best) continue;
            best = t;
            found = true;
            V n = norm(cross(e1, e2));
            out = {a + d * t, dot(n, d) > 0 ? n * -1 : n};
        }
        return found;
    }
};

// Ground at z = 0, and across the way at y = 0 a wall 0.2 m thick with a
// `w` x `h` opening, its middle at x = 0 and z = kMid.
constexpr float kMid = 2.0f;
Level wallLevel(float w, float h) {
    Level l;
    l.quad({-200, -200, 0}, {200, -200, 0}, {200, 200, 0}, {-200, 200, 0});
    const float b = 0.1f, side = 6, top = 6;
    if (w <= 0) {
        l.box({-side, -b, 0}, {side, b, top});
        return l;
    }
    l.box({-side, -b, 0}, {-w / 2, b, top});
    l.box({w / 2, -b, 0}, {side, b, top});
    l.box({-w / 2, -b, 0}, {w / 2, b, kMid - h / 2});
    l.box({-w / 2, -b, kMid + h / 2}, {w / 2, b, top});
    return l;
}

// --- the game's rays -----------------------------------------------------------------

// What a mod sends each frame, cast from the drone's last known position: a
// fan of 26 directions, a third of it recast per frame, 3 m + 0.15 s of
// flight long; the velocity's ray, and four around it that pass kSide to
// the side of the drone where it will be in a moment; and the ground straight
// below. Of every ray it keeps the hit and the free path before it.
struct GameRays {
    static constexpr float kSide = 0.3f;
    struct Ray {
        V from, to;
        bool hit = false;
        V normal;
        bool cast = false;
    };
    const Level *level = nullptr;
    std::vector<V> dirs;
    std::vector<Ray> fan;
    int frame = 0;
    V stillPos;  // where the drone was when the whole fan was last fresh
    bool still = false;
    std::vector<fpv_bridge_ray_hit> out;

    explicit GameRays(const Level &l) : level(&l) {
        for (int x = -1; x <= 1; x++)
            for (int y = -1; y <= 1; y++)
                for (int z = -1; z <= 1; z++)
                    if (x || y || z) dirs.push_back(norm({(float)x, (float)y, (float)z}));
        fan.resize(dirs.size());
    }
    void reset() {
        std::fill(fan.begin(), fan.end(), Ray{});
        still = false;
    }
    Ray cast(V from, V to) {
        Ray r{from, to, false, {}, true};
        Hit h;
        if (level->cast(from, to, h)) r.hit = true, r.to = h.point, r.normal = h.normal;
        return r;
    }
    void add(V p, V n) { out.push_back({{p.x, p.y, p.z}, {n.x, n.y, n.z}}); }
    void add(const Ray &r) {
        if (r.hit) add(r.to, r.normal);
        add(r.from, {}), add(r.to, {});
    }
    void around(V pos, V vel, float dt) {
        out.clear();
        frame++;
        float speed = len(vel), reach = 3 + speed * 0.15f;
        if (!(speed < 0.3f && still && len(pos - stillPos) < 0.1f)) {  // at rest the fan stays as it is
            for (size_t i = 0; i < dirs.size(); i++)
                if (!fan[i].cast || (int)(i % 3) == frame % 3) fan[i] = cast(pos, pos + dirs[i] * reach);
            if (frame % 3 == 0) stillPos = pos, still = true;
        }
        for (const Ray &r : fan) add(r);
        if (speed > 1) {
            V d = vel * (1 / speed);
            // from this frame to the end of the next two
            float ahead = std::min(reach, std::max(1.0f, speed * dt * 2));
            V s = norm(std::fabs(d.z) < 0.9f ? cross(d, {0, 0, 1}) : cross(d, {1, 0, 0})), u = cross(s, d);
            for (V o : {s, s * -1, u, u * -1}) add(cast(pos, pos + (d * ahead + o * kSide) * (reach / ahead)));
            add(cast(pos, pos + d * reach));
        }
        add(cast(pos, pos - V{0, 0, 100}));
    }
    // The surfaces around a spot the drone is about to be put at.
    void spot(V pos) {
        out.clear();
        for (V d : dirs) add(cast(pos + V{0, 0, 0.1f}, pos + V{0, 0, 0.1f} + d * 3));
    }
};

// --- the bridge --------------------------------------------------------------------------

ray_hits g_hits;

int raycast(void *, const float o[3], const float d[3], float reach, fpv_raycast_hit *hit) {
    return ray_hits_cast(&g_hits, o, d, reach, hit);
}

struct Flight {
    GameRays rays;
    fpv_drone *drone = nullptr;
    fpv_frame f{};
    V vel;  // held, while `hold`
    bool hold = false;
    int impacts = 0;
    V firstImpact, firstNormal;

    Flight(const Level &l, V at) : rays(l) {
        fpv_world_set_gravity(nullptr);
        send(at);
        fpv_drone_desc d;
        fpv_drone_desc_defaults(&d);
        d.position[0] = at.x, d.position[1] = at.y, d.position[2] = at.z;
        d.preset = "freestyler-5";
        fpv_result r = fpv_drone_create(&d, &drone);
        CHECK(r == FPV_OK, "fpv_drone_create: %s", fpv_last_error());
        f.struct_size = sizeof f;
        f.position[0] = at.x, f.position[1] = at.y, f.position[2] = at.z;
    }
    ~Flight() {
        fpv_drone_delete(drone);
        fpv_world_set_gravity(nullptr);
    }
    void send(V spot) {
        rays.spot(spot);
        rays.reset();
        take();
    }
    void take() {
        const float up[3] = {0, 0, 1};
        ray_hits_set(&g_hits, rays.out.data(), (uint32_t)rays.out.size(), 1, up);
    }
    void respawn(V at) {
        send(at);
        const float p[3] = {at.x, at.y, at.z};
        fpv_drone_reset(drone, p, nullptr);
        std::memcpy(f.position, p, sizeof p);
        f.velocity[0] = f.velocity[1] = f.velocity[2] = 0;
    }
    // Flies on at `v`, without gravity. Betaflight is disarmed: nothing steers.
    void fly(V v) {
        const float none[3] = {0, 0, 0};
        fpv_world_set_gravity(none);
        vel = v;
        hold = true;
        push();
        f.velocity[0] = v.x, f.velocity[1] = v.y, f.velocity[2] = v.z;
    }
    void push() {
        const float v[3] = {vel.x, vel.y, vel.z};
        fpv_drone_push(drone, v, 1);
    }
    // One frame of the game, `dt` long. The simulation runs on meanwhile; the
    // rays start where the drone was in the last reply.
    void frame(float dt) {
        fpv_step(dt);
        rays.around(vec(f.position), vec(f.velocity), dt);
        take();
        fpv_drone_tick(drone, dt, &f);
        for (uint32_t i = 0; i < f.impact_count && i < FPV_MAX_IMPACTS; i++)
            if (!impacts++) firstImpact = vec(f.impacts[i].position), firstNormal = vec(f.impacts[i].normal);
        if (hold && !impacts) push();  // the air slows it
    }
    V pos() const { return vec(f.position); }
};

const float kFrames[] = {1 / 144.0f, 1 / 60.0f, 1 / 30.0f, 0.12f};
const float kSpeeds[] = {1.5f, 5, 12, 22};

// Through a gap `w` x `h` at (x, z) from its middle, `yaw` off the straight way.
void throughGap(float w, float h) {
    Level l = wallLevel(w, h);
    // the drone's props reach 0.15 m from its middle
    const float mx = w / 2 - 0.27f, mz = h / 2 - 0.25f;
    const V offs[] = {{0, 0, 0}, {mx, 0, 0}, {-mx, 0, 0}, {0, 0, mz}, {0, 0, -mz}, {mx * 0.6f, 0, mz * 0.6f}};
    int flights = 0, collided = 0;
    for (float dt : kFrames)
        for (float speed : kSpeeds)
            for (V o : offs)
                for (float yaw : {0.0f, 0.5f})
                    for (float phase : {0.0f, 0.5f}) {
                        if (yaw != 0 && len(o) > 0) continue;  // slanted only through the middle
                        V d = {std::sin(yaw), std::cos(yaw), 0};
                        V start = V{o.x, 0, kMid + o.z} - d * (4 + speed * 0.25f + phase * speed * dt);
                        Flight fl(l, start);
                        fl.fly(d * speed);
                        int n = (int)std::ceil((len(start - V{o.x, 0, kMid + o.z}) + 1.5f) / speed / dt) + 1;
                        for (int i = 0; i < n && !fl.impacts; i++) fl.frame(dt);
                        flights++;
                        V p = fl.pos();
                        bool ok = !fl.impacts && p.y > 0.5f;
                        if (!ok) collided++;
                        CHECK(ok,
                              "%.1f x %.1f m gap, %.1f %.1f m off the middle, %.0f deg, %.1f m/s, %.0f ms frames: hit nothing at "
                              "%.2f %.2f %.2f (normal %.2f %.2f %.2f), ended at y %.2f",
                              w, h, o.x, o.z, yaw * 57.3f, speed, dt * 1000, fl.firstImpact.x, fl.firstImpact.y,
                              fl.firstImpact.z, fl.firstNormal.x, fl.firstNormal.y, fl.firstNormal.z, p.y);
                    }
    std::printf("%.1f x %.1f m gap: %d of %d flights collided\n", w, h, collided, flights);
}

// Into the solid part, beside a gap and in a wall without one.
void intoWall() {
    int flights = 0, through = 0;
    for (float w : {0.0f, 1.2f}) {
        Level l = wallLevel(w, w);
        for (float dt : kFrames)
            for (float speed : kSpeeds)
                for (float x : {w / 2 + 0.1f, w / 2 + 0.4f, 2.0f})
                    for (float yaw : {0.0f, 0.7f, -0.7f}) {
                        V d = {std::sin(yaw), std::cos(yaw), 0};
                        V start = V{x, 0, kMid} - d * (4 + speed * 0.25f);
                        // slanted, next to the gap: that is a flight through it
                        if (w > 0 && yaw != 0 && x < 1.5f) continue;
                        Flight fl(l, start);
                        fl.fly(d * speed);
                        float most = -100;
                        for (float t = 0; t < 8 / speed + 1; t += dt) {
                            fl.frame(dt);
                            most = std::max(most, fl.pos().y);
                        }
                        flights++;
                        bool ok = fl.impacts > 0 && most < 0.1f;
                        if (!ok) through++;
                        CHECK(ok, "wall (gap %.1f m), %.1f m from the middle, %.0f deg, %.1f m/s, %.0f ms frames: %d impacts, got to y %.2f",
                              w, x, yaw * 57.3f, speed, dt * 1000, fl.impacts, most);
                    }
    }
    std::printf("solid wall: %d of %d flights got through\n", through, flights);
}

// Pushed against the wall and along it, frame after frame: it holds.
void alongWall() {
    Level l = wallLevel(0, 0);
    for (float dt : kFrames)
        for (float speed : {1.0f, 4.0f, 8.0f}) {
            Flight fl(l, {-4, -0.6f, kMid});
            fl.fly({speed, 1.5f, 0});
            float most = -100;
            for (float t = 0; t < 7 / speed; t += dt) {
                fl.frame(dt);
                fl.push();
                if (fl.pos().x < 5) most = std::max(most, fl.pos().y);
            }
            CHECK(most < 0, "along the wall at %.0f m/s, %.0f ms frames: got to y %.2f", speed, dt * 1000, most);
        }
}

// The ground carries a drone spawned, respawned and landing on it, also
// beside the wall and on the opening's sill.
void ground() {
    Level l = wallLevel(1.2f, 1.2f);
    for (float dt : kFrames) {
        Flight fl(l, {1, -3, 0.02f});
        auto settle = [&](const char *what, float x, float y, float z, float seconds, float slack) {
            float lowest = 100;
            for (float t = 0; t < seconds; t += dt) {
                fl.frame(dt);
                lowest = std::min(lowest, fl.pos().z);
            }
            V p = fl.pos();
            CHECK(lowest > z && p.z < z + 0.15f && std::fabs(p.x - x) < slack && std::fabs(p.y - y) < slack,
                  "%s, %.0f ms frames: lowest %.3f, rests at %.2f %.2f %.3f", what, dt * 1000, lowest, p.x, p.y, p.z);
        };
        settle("spawned", 1, -3, 0, 1.5f, 0.3f);
        fl.respawn({30, 5, 0.02f});
        settle("respawned", 30, 5, 0, 1.5f, 0.3f);
        fl.respawn({30, 5, 1});
        settle("respawned 1 m up", 30, 5, 0, 2.5f, 1.0f);
        fl.respawn({2, -0.4f, 0.02f});
        settle("respawned by the wall", 2, -0.4f, 0, 1.5f, 0.3f);
        for (V v : {V{0, 0, -2}, V{0, 0, -9}, V{12, 0, -4}, V{20, 0, -8}}) {
            fl.respawn({30, 30, 3});
            const float push[3] = {v.x, v.y, v.z};
            fpv_drone_push(fl.drone, push, 1);
            std::memcpy(fl.f.velocity, push, sizeof push);
            float lowest = 100;
            for (float t = 0; t < 5; t += dt) {
                fl.frame(dt);
                lowest = std::min(lowest, fl.pos().z);
            }
            CHECK(lowest > -0.02f && fl.pos().z < 0.15f, "landing at %.0f %.0f m/s, %.0f ms frames: lowest %.3f, last %.3f", v.x, v.z,
                  dt * 1000, lowest, fl.pos().z);
        }
    }
}

}  // namespace

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::string data = (std::filesystem::temp_directory_path() / ("libfpv-gaps-" + std::to_string((long long)std::time(nullptr)))).string();
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = data.c_str();
    cfg.coords.right = FPV_AXIS_POS_X;
    cfg.coords.up = FPV_AXIS_POS_Z;
    cfg.coords.forward = FPV_AXIS_POS_Y;
    cfg.coords.units_per_meter = 1;
    cfg.timing = FPV_TIMING_MANUAL;
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR;
    if (fpv_global_init(&cfg) != FPV_OK) {
        std::printf("fpv_global_init: %s\n", fpv_last_error());
        return 1;
    }
    fpv_world_set_raycast_callback(raycast, nullptr);
    throughGap(1.0f, 1.0f);
    throughGap(1.5f, 1.2f);
    intoWall();
    alongWall();
    ground();
    fpv_global_terminate();
    std::error_code ec;
    std::filesystem::remove_all(data, ec);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}
