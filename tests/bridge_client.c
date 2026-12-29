// bridge_client - tests libfpv-bridge the way a game's mod uses it, and
// shows what a client of include/libfpv_bridge.h does.
//
// It starts the bridge given on the command line on a free port, with a data
// folder of its own, then:
//   1. a hello for another libfpv version: refused with a message for the
//      player (no runtime of that version here) and no redirect;
//   2. a hello whose types don't match: refused;
//   3. a hello with a texture folder not named "libfpv": refused;
//   4. a game: hello, a drone on flat ground (sent as ray hits every tick,
//      as a game sends its own raycasts), ticks for a few seconds with the
//      overlay, a respawn 1 m up halfway, stop. Passes when every reply came,
//      every frame's draw lists add up, the OSD came as glyph rects, the font
//      PNGs are on disk and the drone rests on the ground near its spawn.
//
// Usage: bridge_client <libfpv-bridge.exe> [--seconds S]   (Windows only)
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "libfpv_bridge.h"

static SOCKET s = INVALID_SOCKET;
static uint32_t seq;
static int g_port;

static int send_all(const void *p, size_t n) {
    const char *c = (const char *)p;
    while (n) {
        int r = send(s, c, (int)n, 0);
        if (r <= 0) return 0;
        c += r;
        n -= (size_t)r;
    }
    return 1;
}

static int recv_all(void *p, size_t n) {
    char *c = (char *)p;
    while (n) {
        int r = recv(s, c, (int)n, 0);
        if (r <= 0) return 0;
        c += r;
        n -= (size_t)r;
    }
    return 1;
}

static int connect_bridge(int tries) {
    if (s != INVALID_SOCKET) closesocket(s);
    for (int i = 0; i < tries; i++) {
        s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof addr);
        addr.sin_family = AF_INET;
        addr.sin_port = htons((u_short)g_port);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (connect(s, (struct sockaddr *)&addr, sizeof addr) == 0) return 1;
        closesocket(s);
        s = INVALID_SOCKET;
        Sleep(200);
    }
    return 0;
}

// Sends a message and returns the reply body (malloc'd) or NULL.
static char *roundtrip(uint16_t type, const void *body, uint32_t size, uint16_t *reply_type, uint32_t *reply_size) {
    fpv_bridge_header h = {FPV_BRIDGE_MAGIC, size, type, 0, ++seq};
    if (!send_all(&h, sizeof h) || (size && !send_all(body, size))) return NULL;
    if (!recv_all(&h, sizeof h) || h.magic != FPV_BRIDGE_MAGIC || h.seq != seq) return NULL;
    char *r = (char *)malloc(h.size + 1);
    if (h.size && !recv_all(r, h.size)) {
        free(r);
        return NULL;
    }
    *reply_type = h.type;
    *reply_size = h.size;
    return r;
}

// Sends a request and returns its fpv_bridge_status (result -1000: no reply).
static fpv_bridge_status request(uint16_t type, const void *body, uint32_t size, const char *what) {
    fpv_bridge_status st;
    memset(&st, 0, sizeof st);
    st.result = -1000;
    uint16_t t = 0;
    uint32_t n = 0;
    char *reply = roundtrip(type, body, size, &t, &n);
    if (reply && t == FPV_BRIDGE_STATUS && n >= sizeof st) memcpy(&st, reply, sizeof st);
    free(reply);
    printf("%s: result %d, redirect %u, \"%s\"\n", what, st.result, st.redirect_port, st.message);
    return st;
}

// Walks the draw lists after the fpv_bridge_frame: their sizes must add up to
// the body. Counts the OSD's glyph rects. 0 on a bad body.
static int check_lists(const char *body, uint32_t size, uint32_t lists, uint32_t *glyph_rects) {
    size_t off = sizeof(fpv_bridge_frame);
    *glyph_rects = 0;
    for (uint32_t l = 0; l < lists; l++) {
        if (off + sizeof(fpv_bridge_draw_list) > size) return 0;
        fpv_bridge_draw_list h;
        memcpy(&h, body + off, sizeof h);
        off += sizeof h;
        size_t cmds = off + h.rect_count * sizeof(fpv_bridge_rect) + h.vertex_count * sizeof(fpv_draw_vertex);
        off = cmds + h.command_count * sizeof(fpv_bridge_draw_cmd);
        if (off > size) return 0;
        for (uint32_t c = 0; c < h.command_count; c++) {
            fpv_bridge_draw_cmd cmd;
            memcpy(&cmd, body + cmds + c * sizeof cmd, sizeof cmd);
            if (cmd.rect_offset + cmd.rect_count > h.rect_count || cmd.vertex_offset + cmd.vertex_count > h.vertex_count) return 0;
            if (cmd.rect_count && cmd.vertex_count) return 0;  // a command is rects or triangles
            if (cmd.texture_id >= FPV_BRIDGE_TEXTURE_COUNT) return 0;
            if (cmd.texture_id == FPV_BRIDGE_TEXTURE_OSD_GLYPHS) *glyph_rects += cmd.rect_count;
        }
    }
    return off == size;
}

static void hello_defaults(fpv_bridge_hello *h, const char *texture_dir) {
    memset(h, 0, sizeof *h);
    snprintf(h->libfpv_version, sizeof h->libfpv_version, "%s", LIBFPV_VERSION_STRING);
    h->sizes[FPV_BRIDGE_SIZE_HELLO] = sizeof(fpv_bridge_hello);
    h->sizes[FPV_BRIDGE_SIZE_TICK] = sizeof(fpv_bridge_tick);
    h->sizes[FPV_BRIDGE_SIZE_FRAME] = sizeof(fpv_bridge_frame);
    h->sizes[FPV_BRIDGE_SIZE_FPV_FRAME] = sizeof(fpv_frame);
    h->sizes[FPV_BRIDGE_SIZE_BOX] = sizeof(fpv_bridge_box);
    h->sizes[FPV_BRIDGE_SIZE_RAY_HIT] = sizeof(fpv_bridge_ray_hit);
    h->sizes[FPV_BRIDGE_SIZE_RECT] = sizeof(fpv_bridge_rect);
    h->sizes[FPV_BRIDGE_SIZE_DRAW_CMD] = sizeof(fpv_bridge_draw_cmd);
    snprintf(h->host_title, sizeof h->host_title, "libfpv bridge test");
    snprintf(h->host_name, sizeof h->host_name, "bridge-test");
    snprintf(h->host_build, sizeof h->host_build, "test");
    h->coords.right = FPV_AXIS_POS_X;  // Z up
    h->coords.up = FPV_AXIS_POS_Z;
    h->coords.forward = FPV_AXIS_POS_Y;
    h->coords.units_per_meter = 1;
    h->init_flags = FPV_INIT_NO_LENS_DISTORTION;
    h->options = FPV_BRIDGE_RECTS | FPV_BRIDGE_OSD_GLYPHS | FPV_BRIDGE_PAD_POW2 | FPV_BRIDGE_IMPACT_SOUND;
    snprintf(h->texture_dir, sizeof h->texture_dir, "%s", texture_dir);
    h->wind_floor = 0.5f;
    h->material_count = 1;
    h->materials[0].id = 1;
    h->materials[0].material.restitution = 0.2f;
    h->materials[0].material.friction = 0.5f;
    h->object_material = 1;
    h->control_count = 1;
    snprintf(h->controls[0].name, sizeof h->controls[0].name, "bridgetest.respawn");
    snprintf(h->controls[0].label, sizeof h->controls[0].label, "Respawn");
    h->controls[0].kind = FPV_CONTROL_INSTANT;
    h->controls[0].key = 'R';
    h->controls[0].gamepad_button = FPV_GAMEPAD_NONE;
    h->action_count = 1;
    snprintf(h->actions[0], sizeof h->actions[0], "Put the drone away");
    h->key_count = 1;
    h->keys[0] = FPV_KEY_F7;
}

static int file_exists(const char *dir, const char *prefix) {
    char pattern[MAX_PATH + 32];
    snprintf(pattern, sizeof pattern, "%s%s*.png", dir, prefix);
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return 0;
    FindClose(h);
    return 1;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: bridge_client <libfpv-bridge.exe> [--seconds S]\n");
        return 2;
    }
    double seconds = 3;
    for (int i = 2; i + 1 < argc; i += 2)
        if (!strcmp(argv[i], "--seconds")) seconds = atof(argv[i + 1]);
    setvbuf(stdout, NULL, _IONBF, 0);
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);

    // a free port, a data folder and a texture folder of our own
    SOCKET probe = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    int len = sizeof a;
    bind(probe, (struct sockaddr *)&a, sizeof a);
    getsockname(probe, (struct sockaddr *)&a, &len);
    g_port = ntohs(a.sin_port);
    closesocket(probe);
    char tmp[MAX_PATH], root[MAX_PATH], data[MAX_PATH + 16], textures[MAX_PATH + 32], wrong[MAX_PATH + 32];
    GetTempPathA(sizeof tmp, tmp);
    snprintf(root, sizeof root, "%slibfpv-bridge-test-%lu\\", tmp, (unsigned long)GetCurrentProcessId());
    CreateDirectoryA(root, NULL);
    snprintf(data, sizeof data, "%sdata", root);
    snprintf(textures, sizeof textures, "%sgame\\temp\\libfpv\\", root);
    snprintf(wrong, sizeof wrong, "%sgame\\temp\\notlibfpv\\", root);
    char game[MAX_PATH + 16];  // the game's own folder exists; temp\libfpv\ in it may not
    snprintf(game, sizeof game, "%sgame", root);
    CreateDirectoryA(game, NULL);

    char cmd[3 * MAX_PATH];
    snprintf(cmd, sizeof cmd, "\"%s\" --port %d --data-dir \"%s\"", argv[1], g_port, data);
    STARTUPINFOA si;
    memset(&si, 0, sizeof si);
    si.cb = sizeof si;
    PROCESS_INFORMATION pi;
    if (!CreateProcessA(NULL, cmd, NULL, NULL, FALSE, 0, NULL, NULL, &si, &pi)) {
        printf("FAIL: can't start %s (error %lu)\n", argv[1], GetLastError());
        return 1;
    }
    int ok = 1;
#define CHECK(cond, ...)               \
    do {                               \
        if (!(cond)) {                 \
            printf("FAIL: " __VA_ARGS__); \
            printf("\n");              \
            ok = 0;                    \
            goto done;                 \
        }                              \
    } while (0)

    fpv_bridge_hello hello;
    fpv_bridge_status st;

    // 1. another version: refused, nothing installed to redirect to
    CHECK(connect_bridge(50), "no bridge on port %d", g_port);
    hello_defaults(&hello, textures);
    snprintf(hello.libfpv_version, sizeof hello.libfpv_version, "0.0.1");
    st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello 0.0.1");
    CHECK(st.result != FPV_OK && st.result != -1000 && st.redirect_port == 0 && st.message[0],
          "another version must be refused with a message");

    // 2. types that don't match
    CHECK(connect_bridge(10), "bridge gone after a refused hello");
    hello_defaults(&hello, textures);
    hello.sizes[FPV_BRIDGE_SIZE_FPV_FRAME] += 8;
    st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello, wrong sizes");
    CHECK(st.result != FPV_OK && st.result != -1000, "mismatched types must be refused");

    // 3. a texture folder not named libfpv
    CHECK(connect_bridge(10), "bridge gone after a refused hello");
    hello_defaults(&hello, wrong);
    st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello, wrong texture folder");
    CHECK(st.result != FPV_OK && st.result != -1000, "a texture folder not named libfpv must be refused");

    // 4. a game
    CHECK(connect_bridge(10), "bridge gone after a refused hello");
    hello_defaults(&hello, textures);
    st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello");
    CHECK(st.result == FPV_OK && st.redirect_port == 0 && !strcmp(st.message, LIBFPV_VERSION_STRING), "hello refused");

    // Spawn 1 m east of the origin, ground at z = 0, pilot 5 m south.
    fpv_bridge_start start = {{1, 0, 0}, {0, 0, 0, 1}, {1, -5, 1.7f}};
    st = request(FPV_BRIDGE_START, &start, sizeof start, "start");
    CHECK(st.result == FPV_OK, "start refused");

    struct {
        fpv_bridge_tick tick;
        fpv_bridge_ray_hit hit;
        fpv_bridge_box box;
    } msg;
    memset(&msg, 0, sizeof msg);
    msg.tick.dt = 1.0f / 60;
    msg.tick.display_width = 1920;
    msg.tick.display_height = 1080;
    msg.tick.flags = FPV_BRIDGE_TICK_DRAW_OVERLAY;
    msg.tick.hit_count = 1;
    msg.tick.box_count = 1;
    // a parked car 10 m north
    msg.box.id = 7;
    msg.box.center[1] = 10;
    msg.box.center[2] = 0.8f;
    msg.box.half_extents[0] = 1;
    msg.box.half_extents[1] = 2.2f;
    msg.box.half_extents[2] = 0.8f;
    msg.box.rotation[3] = 1;
    int frames = (int)(seconds * 60), flying = 0, last_lists = 0, bad_lists = 0;
    uint32_t glyphs = 0, max_glyphs = 0;
    float z = -1, x = 0;
    for (int i = 0; i < frames; i++) {
        // The "game" found the ground straight under the drone.
        msg.hit.point[0] = x;
        msg.hit.normal[2] = 1;
        uint16_t t = 0;
        uint32_t n = 0;
        char *r = roundtrip(FPV_BRIDGE_TICK, &msg, sizeof msg, &t, &n);
        CHECK(r && t == FPV_BRIDGE_FRAME && n >= sizeof(fpv_bridge_frame), "tick %d: no frame", i);
        fpv_bridge_frame f;
        memcpy(&f, r, sizeof f);
        if (f.flags & FPV_BRIDGE_FRAME_FLYING) {
            flying++;
            x = f.frame.position[0];
            z = f.frame.position[2];
        }
        last_lists = (int)f.draw_list_count;
        if (!check_lists(r, n, f.draw_list_count, &glyphs)) bad_lists++;
        if (glyphs > max_glyphs) max_glyphs = glyphs;
        if (i % 60 == 0 || i == frames - 1)
            printf("tick %3d: result %d flags %x pos %.3f %.3f %.3f lists %u bytes %u glyphs %u (tex %u)\n", i, f.result,
                   f.flags, f.frame.position[0], f.frame.position[1], f.frame.position[2], f.draw_list_count, n, glyphs,
                   f.texture_revision[FPV_BRIDGE_TEXTURE_OSD_GLYPHS]);
        free(r);
        Sleep(16);
        if (i == frames / 2) {
            // Respawn 1 m up at the spawn point: repair + reset, then it settles again.
            fpv_bridge_start re = {{1, 0, 1}, {0, 0, 0, 1}, {0, 0, 0}};
            st = request(FPV_BRIDGE_RESPAWN, &re, sizeof re, "respawn");
            CHECK(st.result == FPV_OK, "respawn refused");
        }
    }
    // 5. Slow frames: the simulation runs in real time, and the ground at a new
    // spot only comes with the tick after START or RESPAWN. The drone must not
    // fall through it meanwhile, and without any ground it is let go.
    // The spots are apart, so the last tick's hit never covers the next one.
    for (int k = 0; k < 6; k++) {
        const float spot = 20.0f * (float)(k + 1);
        const int mid_air = k == 5;
        fpv_bridge_start at = {{spot, 0, mid_air ? 50.0f : 0.02f}, {0, 0, 0, 1}, {1, -5, 1.7f}};
        if (k % 2 == 0) {
            st = request(FPV_BRIDGE_STOP, NULL, 0, "stop");
            CHECK(st.result == FPV_OK, "stop refused");
            st = request(FPV_BRIDGE_START, &at, sizeof at, "start, slow frame");
        } else {
            st = request(FPV_BRIDGE_RESPAWN, &at, sizeof at, "respawn, slow frame");
        }
        CHECK(st.result == FPV_OK, "slow frames: placing refused");
        Sleep(150);
        float lowest = 1e9f, last = 1e9f;
        for (int i = 0; i < 60; i++) {
            msg.hit.point[0] = spot;
            uint16_t t = 0;
            uint32_t n = 0;
            char *r = roundtrip(FPV_BRIDGE_TICK, &msg, sizeof msg, &t, &n);
            CHECK(r && t == FPV_BRIDGE_FRAME && n >= sizeof(fpv_bridge_frame), "slow frames: no frame");
            fpv_bridge_frame f;
            memcpy(&f, r, sizeof f);
            free(r);
            // a respawn's first replies can still show the old spot
            if ((f.flags & FPV_BRIDGE_FRAME_FLYING) && fabsf(f.frame.position[0] - spot) < 5) {
                last = f.frame.position[2];
                if (last < lowest) lowest = last;
            }
            Sleep(i < 4 ? 120 : 16);
        }
        printf("slow frames, %s at %.0f m%s: lowest z %.3f, last %.3f\n", k % 2 ? "respawn" : "start", spot,
               mid_air ? ", mid-air" : "", lowest, last);
        if (mid_air)
            CHECK(last < 49.0f, "a drone placed in mid-air must be let go (z %.3f)", last);
        else
            CHECK(lowest > 0 && last < 0.3f, "the drone fell into the ground (lowest z %.3f, last %.3f)", lowest, last);
    }

    st = request(FPV_BRIDGE_STOP, NULL, 0, "stop");
    CHECK(st.result == FPV_OK, "stop refused");
    CHECK(file_exists(textures, "tex1_"), "no overlay font PNG in %s", textures);
    CHECK(file_exists(textures, "tex2_"), "no OSD font PNG in %s", textures);
    CHECK(file_exists(textures, "tex4_"), "no OSD glyph PNG in %s", textures);
    CHECK(flying > 0 && fabsf(z) < 0.2f && fabsf(x - 1) < 0.5f, "the drone isn't resting by its spawn point (x %.3f z %.3f)", x, z);
    CHECK(last_lists > 0 && max_glyphs > 0 && !bad_lists, "draw lists: %d lists, %u glyphs, %d malformed frames",
          last_lists, max_glyphs, bad_lists);
    printf("PASS: %d flying frames, resting at z %.3f, %d draw lists, %u OSD glyphs\n", flying, z, last_lists, max_glyphs);

done:
    if (s != INVALID_SOCKET) closesocket(s);
    // The bridge serves games until it is closed.
    TerminateProcess(pi.hProcess, 0);
    WaitForSingleObject(pi.hProcess, 5000);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return ok ? 0 : 1;
}
