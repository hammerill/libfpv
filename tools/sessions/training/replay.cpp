// Flies a real flight's sticks in libfpv and samples what the simulated quad does
// (docs/SESSIONS.md, "Physics training"). Built by tools/sessions/training/build.sh against a
// Linux libfpv; driven by replay.py, which writes the input and reads the output.
//
//   replay <data_dir> <preset> <cli_script|-> <input.bin> <output.bin> [free] [scene=<collision.bin>]
//
// "scene=": the field rebuilt from open data (tools/sessions/scene/scene.py) as the ground instead
// of a flat plane; the world is then the scene's (X east, Y north, Z up, metres from its origin).
// "free": no ground at all. The quad is held where the real one rests (put back every 20 ms
// while the input says so) and flies freely in between, so its height where the real quad lands is
// the whole hop's error in vertical force (it may go below 0, nothing stops it).
//
// input.bin, little endian: uint32 rows, uint32 cols (17 or 24), then rows of float32
//   t (s), roll, pitch, throttle, yaw (-1..1, AETR as the radio sent them), arm (0/1),
//   ground (1 = the real quad rests on the ground: the simulated one is put there),
//   up_x, up_y, up_z (the body's up as the real accelerometer sees it, Betaflight axes),
//   qx, qy, qz, qw (the real quad's attitude, world X forward, Y left, Z up),
//   align (1 = turn the simulated quad to that attitude now, keeping its velocity),
//   wind_x, wind_y (m/s, the air's mean motion in the simulated quad's world; no gusts)
// and with 24 columns (where the real quad was, from tools/sessions/scene/locate.py):
//   pos_x, pos_y, pos_z, vel_x, vel_y, vel_z (the real quad, world), pos_align (1 = put the
//   simulated quad there now: that position and velocity, and the attitude q as it is, heading
//   included: q is then the real quad's attitude in the world, not only its tilt)
// Rows are 1 ms apart: one simulation step each. Time jumps (between two logs of one
// battery) are flown disarmed on the ground.
//
// output.bin: uint32 rows, uint32 cols (= 34), then per row, float32 (world: X forward,
// Y left, Z up, metres):
//   0 t, 1-3 position, 4-6 velocity, 7-10 rotation xyzw, 11-13 angular velocity (rad/s),
//   14-17 rpm, 18-21 ESC command, 22-25 thrust (N), 26 cell volts, 27 amps, 28 mAh,
//   29 fpv_drone_flags, 30 altitude, 31 ground (the input's), 32 speed (m/s), 33 arming disable flags
#include <libfpv.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

static void logCb(void *, fpv_log_level level, const char *msg) {
    if (level >= FPV_LOG_WARN) std::fprintf(stderr, "libfpv: %s\n", msg);
}

static bool readAll(const char *path, std::vector<char> &out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

// the quad's rotation (x, y, z, w) when its accelerometer sees `up` (the world's up in the
// body), at heading `yaw`
static void uprightFrom(const float up[3], float yaw, float q[4]) {
    // yaw about +Z, then tilt from +Z to `up` (body up seen in the world is the inverse of the
    // world up seen in the body; with yaw applied first the result is good to a few degrees)
    float ux = up[0], uy = up[1], uz = up[2];
    float n = std::sqrt(ux * ux + uy * uy + uz * uz);
    if (n < 1e-3f) ux = 0, uy = 0, uz = 1, n = 1;
    ux /= n, uy /= n, uz /= n;
    // tilt: rotate world up (0,0,1) seen in the body (ux,uy,uz) back: the body rotation is the
    // one taking (ux,uy,uz) to (0,0,1)
    float ax = uy, ay = -ux;  // (ux,uy,uz) x (0,0,1)
    float s = std::sqrt(ax * ax + ay * ay);
    float tq[4] = {0, 0, 0, 1};
    if (s > 1e-6f) {
        float ang = std::atan2(s, uz);
        tq[0] = ax / s * std::sin(ang / 2), tq[1] = ay / s * std::sin(ang / 2), tq[2] = 0, tq[3] = std::cos(ang / 2);
    } else if (uz < 0) {
        tq[0] = 1, tq[3] = 0;
    }
    float yq[4] = {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)};
    // q = yq * tq
    q[0] = yq[3] * tq[0] + yq[0] * tq[3] + yq[1] * tq[2] - yq[2] * tq[1];
    q[1] = yq[3] * tq[1] - yq[0] * tq[2] + yq[1] * tq[3] + yq[2] * tq[0];
    q[2] = yq[3] * tq[2] + yq[0] * tq[1] - yq[1] * tq[0] + yq[2] * tq[3];
    q[3] = yq[3] * tq[3] - yq[0] * tq[0] - yq[1] * tq[1] - yq[2] * tq[2];
}

static float yawOf(const float q[4]) {
    return std::atan2(2 * (q[3] * q[2] + q[0] * q[1]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
}

int main(int argc, char **argv) {
    if (argc < 6) {
        std::fprintf(stderr, "usage: replay <data_dir> <preset> <cli_script|-> <input.bin> <output.bin>\n");
        return 2;
    }
    std::vector<char> in;
    if (!readAll(argv[4], in) || in.size() < 8) {
        std::fprintf(stderr, "cannot read %s\n", argv[4]);
        return 1;
    }
    uint32_t rows, cols;
    std::memcpy(&rows, in.data(), 4);
    std::memcpy(&cols, in.data() + 4, 4);
    if ((cols != 17 && cols != 24) || in.size() < 8 + size_t(rows) * cols * 4) {
        std::fprintf(stderr, "bad input\n");
        return 1;
    }
    const float *X = reinterpret_cast<const float *>(in.data() + 8);

    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = argv[1];
    cfg.coords = fpv_coords_preset(FPV_COORDS_Z_UP_RIGHT_HANDED, 1);
    cfg.timing = FPV_TIMING_MANUAL;
    cfg.sim_rate_hz = 1000;
    cfg.flags = FPV_INIT_NO_DEVICE_INPUT | FPV_INIT_NO_CONFIGURATOR;
    cfg.log = logCb;
    cfg.host_name = "sessions-training";
    if (fpv_global_init(&cfg) != FPV_OK) {
        std::fprintf(stderr, "init: %s\n", fpv_last_error());
        return 1;
    }
    fpv_sim_set_options(FPV_SIM_NO_DAMAGE);
    // the logged sticks are what the real receiver got: a perfect link
    fpv_rc_link_config link;
    fpv_rc_link_config_defaults(&link);
    link.enabled = 0;
    fpv_rc_link_set_config(&link);
    bool freeAir = false;
    const char *scenePath = nullptr;
    for (int a = 6; a < argc; a++) {
        if (std::strcmp(argv[a], "free") == 0) freeAir = true;
        else if (std::strncmp(argv[a], "scene=", 6) == 0) scenePath = argv[a] + 6;
    }

    // the field: a flat ground, 2 km across (none in free air), or the rebuilt scene
    float g[12] = {-1000, -1000, 0, 1000, -1000, 0, 1000, 1000, 0, -1000, 1000, 0};
    uint32_t gi[6] = {0, 1, 2, 0, 2, 3};
    fpv_mesh mesh{};
    mesh.positions = g;
    mesh.vertex_count = 4;
    mesh.indices = gi;
    mesh.triangle_count = 2;
    std::vector<char> sceneBin;
    if (scenePath) {
        // u32 vertex count, u32 triangle count, f32 xyz[], u32 index[]
        uint32_t nv = 0, nt = 0;
        if (!readAll(scenePath, sceneBin) || sceneBin.size() < 8) {
            std::fprintf(stderr, "cannot read %s\n", scenePath);
            return 1;
        }
        std::memcpy(&nv, sceneBin.data(), 4);
        std::memcpy(&nt, sceneBin.data() + 4, 4);
        if (sceneBin.size() < 8 + size_t(nv) * 12 + size_t(nt) * 12) {
            std::fprintf(stderr, "bad scene %s\n", scenePath);
            return 1;
        }
        mesh.positions = reinterpret_cast<const float *>(sceneBin.data() + 8);
        mesh.vertex_count = nv;
        mesh.indices = reinterpret_cast<const uint32_t *>(sceneBin.data() + 8 + size_t(nv) * 12);
        mesh.triangle_count = nt;
    }
    if (!freeAir) fpv_static_surfaces_load(&mesh, 1);

    fpv_drone_desc d;
    fpv_drone_desc_defaults(&d);
    d.preset = argv[2];
    d.pilot_position[0] = 0.5f;  // the pilot sits next to the take-off spot
    fpv_drone *drone = nullptr;
    if (fpv_drone_create(&d, &drone) != FPV_OK) {
        std::fprintf(stderr, "drone_create: %s\n", fpv_last_error());
        return 1;
    }
    if (std::strcmp(argv[3], "-") != 0) {
        std::vector<char> cli;
        if (readAll(argv[3], cli)) {
            cli.push_back(0);
            char *out = nullptr;
            if (fpv_cli_exec(cli.data(), &out) != FPV_OK) std::fprintf(stderr, "cli: %s\n", fpv_last_error());
            if (out) fpv_free(out);
        }
    }

    fpv_frame f;
    std::memset(&f, 0, sizeof f);
    f.struct_size = sizeof f;
    float ch[FPV_INPUT_CHANNEL_COUNT];
    for (int i = 0; i < FPV_INPUT_CHANNEL_COUNT; i++) ch[i] = (i == 2 || i >= 4) ? -1.0f : 0.0f;

    const float origin[3] = {0, 0, 0}, level[4] = {0, 0, 0, 1};
    // settle disarmed on the ground: Betaflight boots, gyro calibration
    for (int i = 0; i < 3000; i++) {
        if (freeAir && i % 20 == 0) fpv_drone_reset(drone, origin, level);
        fpv_input_set_channels(ch, FPV_INPUT_CHANNEL_COUNT);
        fpv_step(0.001f);
        fpv_drone_tick(drone, 0.001f, &f);
    }

    const int OUTC = 34;
    std::vector<float> out;
    out.reserve(size_t(rows) * OUTC);
    float tPrev = X[0];
    bool groundPrev = false;
    float lastGroundReset = -1e9f, lastCycle = -1e9f;
    float windNow[2] = {0, 0};
    for (uint32_t r = 0; r < rows; r++) {
        const float *x = X + size_t(r) * cols;
        float t = x[0];
        float dt = t - tPrev;
        tPrev = t;
        if (dt > 0.01f) {
            // between two logs: disarmed on the ground for the gap (at most 10 minutes)
            for (int i = 0; i < 4; i++) ch[i] = i == 2 ? -1.0f : 0.0f;
            ch[4] = -1;
            int n = int(std::fmin(dt, 600.0f) / 0.001f);
            const float here[3] = {f.position[0], f.position[1], 0};
            for (int i = 0; i < n; i++) {
                if (freeAir && i % 20 == 0) fpv_drone_reset(drone, here, level);
                fpv_input_set_channels(ch, FPV_INPUT_CHANNEL_COUNT);
                fpv_step(0.001f);
                fpv_drone_tick(drone, 0.001f, &f);
            }
            // the real quad armed at once: let Betaflight be ready to arm (a gyro calibration
            // after the quad was put down, the arm guard) before the switch goes up, else it
            // waits for the switch to be cycled (up to 5 s more, outside the log's time)
            if (std::getenv("REPLAY_DEBUG")) std::fprintf(stderr, "t %.2f gap end flags %u armdis %u\n", t, f.flags, f.arming_disable_flags);
            for (int i = 0; i < 5000 && f.arming_disable_flags != 0; i++) {
                if (freeAir && i % 20 == 0) fpv_drone_reset(drone, here, level);
                fpv_input_set_channels(ch, FPV_INPUT_CHANNEL_COUNT);
                fpv_step(0.001f);
                fpv_drone_tick(drone, 0.001f, &f);
            }
        }
        if (x[15] != windNow[0] || x[16] != windNow[1]) {
            windNow[0] = x[15], windNow[1] = x[16];
            fpv_wind w{};
            w.struct_size = sizeof w;
            w.velocity[0] = x[15], w.velocity[1] = x[16];
            w.turbulence = 0;
            fpv_wind_set(&w);
        }
        ch[0] = x[1], ch[1] = x[2], ch[2] = x[3], ch[3] = x[4];
        ch[4] = x[5] > 0.5f ? 1.0f : -1.0f;
        // the real quad is armed but Betaflight refuses until the switch is cycled (it was
        // up while something else blocked arming, or after a failsafe): cycle it, 100 ms down
        constexpr uint32_t ARMING_DISABLED_ARM_SWITCH = 1u << 28;
        if (ch[4] > 0 && !(f.flags & FPV_DRONE_ARMED) && (f.arming_disable_flags & ARMING_DISABLED_ARM_SWITCH) &&
            t - lastCycle > 0.3f) {
            lastCycle = t;
            if (std::getenv("REPLAY_DEBUG")) std::fprintf(stderr, "t %.2f arm switch cycled\n", t);
            ch[4] = -1;
            for (int i = 0; i < 100; i++) {
                fpv_input_set_channels(ch, FPV_INPUT_CHANNEL_COUNT);
                fpv_step(0.001f);
                fpv_drone_tick(drone, 0.001f, &f);
            }
            ch[4] = 1;
        }
        bool ground = x[6] > 0.5f;
        const bool posAlign = cols >= 24 && x[23] > 0.5f;
        if (posAlign) {
            // where the real quad was: its position, velocity and attitude in the world
            fpv_drone_reset(drone, x + 17, x + 10);
            if (!ground) fpv_drone_push(drone, x + 20, 1);
            if (ground) lastGroundReset = t;
        } else if (ground && (!groundPrev || t - lastGroundReset > (freeAir ? 0.02f : 0.5f))) {
            // the real quad rests: put the simulated one on the ground in the same attitude
            float pos[3] = {f.position[0], f.position[1], scenePath ? f.position[2] : 0.0f}, q[4];
            uprightFrom(x + 7, yawOf(f.rotation), q);
            fpv_drone_reset(drone, pos, q);
            lastGroundReset = t;
        } else if (!ground && x[14] > 0.5f && (f.flags & FPV_DRONE_ARMED)) {
            // lava's resets: the real attitude, the simulated quad's own position and velocity
            // (a heading of its own: only the tilt is the real one's, about the sim's yaw)
            float pos[3] = {f.position[0], f.position[1], f.position[2]}, vel[3] = {f.velocity[0], f.velocity[1], f.velocity[2]};
            const float *qr = x + 10;
            float dyaw = yawOf(f.rotation) - yawOf(qr);
            float yq[4] = {0, 0, std::sin(dyaw / 2), std::cos(dyaw / 2)}, q[4];
            q[0] = yq[3] * qr[0] + yq[0] * qr[3] + yq[1] * qr[2] - yq[2] * qr[1];
            q[1] = yq[3] * qr[1] - yq[0] * qr[2] + yq[1] * qr[3] + yq[2] * qr[0];
            q[2] = yq[3] * qr[2] + yq[0] * qr[1] - yq[1] * qr[0] + yq[2] * qr[3];
            q[3] = yq[3] * qr[3] - yq[0] * qr[0] - yq[1] * qr[1] - yq[2] * qr[2];
            fpv_drone_reset(drone, pos, q);
            fpv_drone_push(drone, vel, 1);
        }
        groundPrev = ground;
        fpv_input_set_channels(ch, FPV_INPUT_CHANNEL_COUNT);
        fpv_step(0.001f);
        fpv_drone_tick(drone, 0.001f, &f);

        float row[OUTC] = {t, f.position[0], f.position[1], f.position[2], f.velocity[0], f.velocity[1],
                           f.velocity[2], f.rotation[0], f.rotation[1], f.rotation[2], f.rotation[3],
                           f.angular_velocity[0], f.angular_velocity[1], f.angular_velocity[2]};
        for (int m = 0; m < 4; m++) {
            row[14 + m] = f.motors[m].rpm;
            row[18 + m] = f.motors[m].command;
            row[22 + m] = f.motors[m].thrust_newton;
        }
        row[26] = f.battery.cell_voltage;
        row[27] = f.battery.current_amp;
        row[28] = f.battery.mah_drawn;
        row[29] = float(f.flags);
        row[30] = f.altitude;
        row[31] = ground ? 1.0f : 0.0f;
        row[32] = f.speed_kmh / 3.6f;
        row[33] = float(f.arming_disable_flags);
        out.insert(out.end(), row, row + OUTC);
    }

    std::FILE *o = std::fopen(argv[5], "wb");
    if (!o) return 1;
    uint32_t hdr[2] = {rows, uint32_t(OUTC)};
    std::fwrite(hdr, 4, 2, o);
    std::fwrite(out.data(), 4, out.size(), o);
    std::fclose(o);
    fpv_drone_delete(drone);
    fpv_global_terminate();
    return 0;
}
