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
//      Then slow frames, and a floor with a hatch it must fall through.
//
//   5. slow frames, whose ground comes late;
//   6. Linux: a hello for a version whose bridge the runtime's folder has: it
//      is started and the game is sent to its port (its folder here holds this
//      same bridge, which then refuses the other version instead of passing
//      the game on again).
//
// With --input (Linux, on an X server of its own: xvfb-run), instead of the
// flight: this program opens the game's window and presses keys and the mouse
// through XTEST; the bridge must see them while that window is in front, and
// not otherwise.
//
// Usage: bridge_client <libfpv-bridge> [--seconds S] [--input]
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  include <winsock2.h>
#  include <windows.h>
#  define SEP "\\"
typedef int socklen_t;
#else
#  include <arpa/inet.h>
#  include <dirent.h>
#  include <netinet/in.h>
#  include <signal.h>
#  include <spawn.h>
#  include <sys/socket.h>
#  include <sys/stat.h>
#  include <sys/wait.h>
#  include <unistd.h>
#  define SEP "/"
#  define MAX_PATH 400
#  define INVALID_SOCKET (-1)
#  define closesocket close
typedef int SOCKET;
extern char **environ;
#endif

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "libfpv_bridge.h"

// The layouts a game's types are checked against (hello.sizes): the same on
// every platform the bridge runs on, so a mod's generated types fit them all.
_Static_assert(sizeof(fpv_bridge_header) == 16, "fpv_bridge_header");
_Static_assert(sizeof(fpv_bridge_status) == 264, "fpv_bridge_status");
_Static_assert(offsetof(fpv_bridge_hello, sizes) == 16, "fpv_bridge_hello.sizes");
// (these change with the types: put the new size here, the same for all)
_Static_assert(sizeof(fpv_bridge_hello) == 3376, "fpv_bridge_hello");
_Static_assert(sizeof(fpv_bridge_tick) == 132, "fpv_bridge_tick");
_Static_assert(sizeof(fpv_bridge_frame) == 6264, "fpv_bridge_frame");
_Static_assert(sizeof(fpv_frame) == 6200, "fpv_frame");
_Static_assert(sizeof(fpv_bridge_box) == 48, "fpv_bridge_box");
_Static_assert(sizeof(fpv_bridge_ray_hit) == 24, "fpv_bridge_ray_hit");
_Static_assert(sizeof(fpv_bridge_rect) == 36, "fpv_bridge_rect");
_Static_assert(sizeof(fpv_bridge_draw_cmd) == 36, "fpv_bridge_draw_cmd");

static SOCKET s = INVALID_SOCKET;
static uint32_t seq;
static int g_port;

// --- the system ---

static void sleep_ms(int ms) {
#if defined(_WIN32)
    Sleep((DWORD)ms);
#else
    usleep((useconds_t)ms * 1000);
#endif
}

// 1 when this call made it, 0 when it was there (or can't be made).
static int make_dir(const char *path) {
#if defined(_WIN32)
    return CreateDirectoryA(path, NULL) != 0;
#else
    return mkdir(path, 0755) == 0;
#endif
}

#if defined(_WIN32)
static PROCESS_INFORMATION g_bridge;
#else
static pid_t g_bridge;
#endif

static int bridge_start(const char *exe, int port, const char *data) {
#if defined(_WIN32)
    char cmd[3 * MAX_PATH];
    snprintf(cmd, sizeof cmd, "\"%s\" --port %d --data-dir \"%s\"", exe, port, data);
    STARTUPINFOA si;
    memset(&si, 0, sizeof si);
    si.cb = sizeof si;
    if (CreateProcessA(NULL, cmd, NULL, NULL, FALSE, 0, NULL, NULL, &si, &g_bridge)) return 1;
    printf("FAIL: can't start %s (error %lu)\n", exe, GetLastError());
    return 0;
#else
    char port_text[16];
    snprintf(port_text, sizeof port_text, "%d", port);
    char *args[] = {(char *)exe, "--port", port_text, "--data-dir", (char *)data, NULL};
    int err = posix_spawn(&g_bridge, exe, NULL, NULL, args, environ);
    if (err) printf("FAIL: can't start %s (%s)\n", exe, strerror(err));
    return err == 0;
#endif
}

// The bridge serves games until it is closed.
static void bridge_stop(void) {
#if defined(_WIN32)
    TerminateProcess(g_bridge.hProcess, 0);
    WaitForSingleObject(g_bridge.hProcess, 5000);
    CloseHandle(g_bridge.hThread);
    CloseHandle(g_bridge.hProcess);
#else
    kill(g_bridge, SIGTERM);
    waitpid(g_bridge, NULL, 0);
#endif
}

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
        sleep_ms(200);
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

// A game with a floor at z = 5 above the ground (z = 0), and a 1.2 m hatch in
// it around x = 200, y = 0. One ray of the game's: the hit, if any, and the
// free path before it. Returns the entries written.
static uint32_t hatch_ray(fpv_bridge_ray_hit *out, const float from[3], const float dir[3], float reach) {
    float t = reach;
    int hit = 0;
    for (int plane = 0; plane < 2; plane++) {
        float h = (float)(plane * 5);
        if (fabsf(dir[2]) < 1e-6f) continue;
        float at = (h - from[2]) / dir[2];
        if (at < 0 || at > t) continue;
        if (plane && fabsf(from[0] + dir[0] * at - 200) < 0.6f && fabsf(from[1] + dir[1] * at) < 0.6f) continue;
        t = at;
        hit = 1;
    }
    uint32_t n = 0;
    float end[3] = {from[0] + dir[0] * t, from[1] + dir[1] * t, from[2] + dir[2] * t};
    memset(out, 0, 3 * sizeof *out);
    if (hit) {
        memcpy(out[n].point, end, sizeof end);
        out[n++].normal[2] = dir[2] < 0 ? 1.0f : -1.0f;
    }
    memcpy(out[n++].point, from, 3 * sizeof(float));
    memcpy(out[n++].point, end, sizeof end);
    return n;
}

// Drops the drone 1.5 m above that floor at (x, 0). Returns the height it
// ends at, or -1000 on a protocol error; *hits: collisions at the floor's height.
static float drop_on_hatch(fpv_bridge_tick tick, float x, int *hits) {
    static struct {
        fpv_bridge_tick tick;
        fpv_bridge_ray_hit entries[26 * 3 + 3];
    } msg;
    fpv_bridge_start at = {{x, 0, 6.5f}, {0, 0, 0, 1}, {0, 0, 0}};
    float pos[3] = {x, 0, 6.5f};
    msg.tick = tick;
    msg.tick.box_count = 0;
    *hits = 0;
    for (int i = -1; i < 60; i++) {
        uint32_t n = 0;
        for (int d = 0; d < 27; d++) {
            float v[3] = {(float)(d % 3 - 1), (float)(d / 3 % 3 - 1), (float)(d / 9 - 1)};
            float l = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
            if (l < 0.5f) continue;
            for (int k = 0; k < 3; k++) v[k] /= l;
            n += hatch_ray(msg.entries + n, pos, v, 4);
        }
        const float down[3] = {0, 0, -1};
        n += hatch_ray(msg.entries + n, pos, down, 100);
        msg.tick.hit_count = n;
        uint16_t t = 0;
        uint32_t size = 0;
        char *r = roundtrip(FPV_BRIDGE_TICK, &msg, (uint32_t)(sizeof msg.tick + n * sizeof msg.entries[0]), &t, &size);
        if (!r || t != FPV_BRIDGE_FRAME || size < sizeof(fpv_bridge_frame)) {
            free(r);
            return -1000;
        }
        fpv_bridge_frame f;
        memcpy(&f, r, sizeof f);
        free(r);
        // the tick before the respawn brings the floor there
        if (i < 0) {
            if (request(FPV_BRIDGE_RESPAWN, &at, sizeof at, "respawn above the hatch").result != FPV_OK) return -1000;
        } else if (fabsf(f.frame.position[0] - x) < 5) {
            memcpy(pos, f.frame.position, sizeof pos);
            for (uint32_t k = 0; k < f.frame.impact_count && k < FPV_MAX_IMPACTS; k++)
                if (fabsf(f.frame.impacts[k].position[2] - 5) < 0.5f) ++*hits;
        }
        sleep_ms(50);  // 20 fps: it falls 0.3 m between the game's rays
    }
    return pos[2];
}

static int file_exists(const char *dir, const char *prefix) {
#if defined(_WIN32)
    char pattern[MAX_PATH + 32];
    snprintf(pattern, sizeof pattern, "%s%s*.png", dir, prefix);
    WIN32_FIND_DATAA fd;
    HANDLE h = FindFirstFileA(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return 0;
    FindClose(h);
    return 1;
#else
    int found = 0;
    DIR *d = opendir(dir);
    for (struct dirent *e; d && (e = readdir(d)) != NULL;)
        if (!strncmp(e->d_name, prefix, strlen(prefix))) found = 1;
    if (d) closedir(d);
    return found;
#endif
}

// --- the keyboard, the mouse and the window in front ---
#if defined(BRIDGE_CLIENT_X11)
#include <X11/Xatom.h>
#include <X11/Xlib.h>
#include <X11/extensions/XTest.h>
#include <X11/keysym.h>

static Display *g_x;

static Window open_window(long pid) {
    Window w = XCreateSimpleWindow(g_x, DefaultRootWindow(g_x), 100, 50, 1280, 720, 0, 0, 0);
    XChangeProperty(g_x, w, XInternAtom(g_x, "_NET_WM_PID", False), XA_CARDINAL, 32, PropModeReplace, (unsigned char *)&pid, 1);
    XSelectInput(g_x, w, StructureNotifyMask);
    XMapWindow(g_x, w);
    for (XEvent e; XNextEvent(g_x, &e), e.type != MapNotify;) {
    }
    return w;
}

static void focus(Window w) {
    XSetInputFocus(g_x, w, RevertToParent, CurrentTime);
    XSync(g_x, False);
    sleep_ms(50);
}

static int g_replies;  // to the last ticks()

// A few ticks; what the bridge reported in them, together.
static fpv_bridge_frame ticks(int n) {
    fpv_bridge_frame all;
    memset(&all, 0, sizeof all);
    g_replies = 0;
    for (int i = 0; i < n; i++) {
        fpv_bridge_tick tick;
        memset(&tick, 0, sizeof tick);
        tick.dt = 1.0f / 60;
        tick.display_width = 1280;
        tick.display_height = 720;
        tick.flags = FPV_BRIDGE_TICK_DRAW_OVERLAY;
        uint16_t t = 0;
        uint32_t size = 0;
        char *r = roundtrip(FPV_BRIDGE_TICK, &tick, sizeof tick, &t, &size);
        if (r && t == FPV_BRIDGE_FRAME && size >= sizeof all) {
            fpv_bridge_frame f;
            memcpy(&f, r, sizeof f);
            f.keys_pressed |= all.keys_pressed;
            f.controls_pressed |= all.controls_pressed;
            all = f;
            g_replies++;
        }
        free(r);
        sleep_ms(16);
    }
    return all;
}

static fpv_bridge_frame press(KeySym key) {
    KeyCode code = XKeysymToKeycode(g_x, key);
    XTestFakeKeyEvent(g_x, code, True, 0);
    XSync(g_x, False);
    fpv_bridge_frame f = ticks(4), g;
    XTestFakeKeyEvent(g_x, code, False, 0);
    XSync(g_x, False);
    g = ticks(4);
    g.keys_pressed |= f.keys_pressed;
    g.controls_pressed |= f.controls_pressed;
    return g;
}

static int input_test(const char *textures) {
    int ok = 1;
#define EXPECT(cond, what)                                  \
    do {                                                    \
        int good = (cond);                                  \
        printf("%s: %s\n", good ? "ok" : "FAIL", what);     \
        if (!good) ok = 0;                                  \
    } while (0)
    g_x = XOpenDisplay(NULL);
    if (!g_x) {
        printf("FAIL: no X server\n");
        return 0;
    }
    fpv_bridge_hello hello;
    hello_defaults(&hello, textures);
    if (!connect_bridge(50) || request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello").result != FPV_OK) return 0;
    Window game = open_window((long)getpid()), other = open_window(1);
    focus(game);
    ticks(4);  // the keys' baseline
    fpv_bridge_frame f = press(XK_F7);
    EXPECT(f.keys_pressed == 1, "F7 reaches the game, once");
    f = press(XK_r);
    EXPECT(f.controls_pressed == 1, "R presses the game's control");
    focus(other);
    f = press(XK_F7);
    EXPECT(f.keys_pressed == 0, "F7 in another program's window isn't the game's");
    f = press(XK_F8);
    EXPECT(!(f.flags & FPV_BRIDGE_FRAME_OVERLAY_OPEN), "F8 there doesn't open the overlay");
    focus(game);
    ticks(4);
    f = press(XK_F8);
    EXPECT(f.flags & FPV_BRIDGE_FRAME_OVERLAY_OPEN, "F8 opens the overlay");
    f = press(XK_F7);
    EXPECT(f.keys_pressed == 0, "the open overlay keeps F7 from the game");
    // A click on the overlay's window, wherever its close button is, isn't
    // checked here: only that the mouse arrives without a complaint.
    XTestFakeMotionEvent(g_x, -1, 100 + 640, 50 + 360, 0);
    XTestFakeButtonEvent(g_x, 1, True, 0);
    XSync(g_x, False);
    ticks(3);
    XTestFakeButtonEvent(g_x, 1, False, 0);
    XSync(g_x, False);
    ticks(3);
    f = press(XK_Escape);
    f = ticks(30);
    EXPECT(!(f.flags & FPV_BRIDGE_FRAME_OVERLAY_OPEN), "Esc closes the overlay");
    XDestroyWindow(g_x, game);  // a window gone between two ticks
    XSync(g_x, False);
    f = press(XK_F7);
    EXPECT(f.keys_pressed == 0 && g_replies == 4, "the bridge outlives the game's window");
    XCloseDisplay(g_x);
    printf("%s\n", ok ? "PASS" : "FAILED");
    return ok;
}
#else
static int input_test(const char *textures) {
    (void)textures;
    printf("FAIL: built without X11 and XTEST\n");
    return 0;
}
#endif

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: bridge_client <libfpv-bridge> [--seconds S] [--input]\n");
        return 2;
    }
    double seconds = 3;
    int input = 0;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--seconds") && i + 1 < argc) seconds = atof(argv[++i]);
        else if (!strcmp(argv[i], "--input")) input = 1;
    }
    setvbuf(stdout, NULL, _IONBF, 0);
#if defined(_WIN32)
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
#else
    signal(SIGPIPE, SIG_IGN);
#endif

    // a free port, a data folder and a texture folder of our own
    SOCKET probe = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof a;
    bind(probe, (struct sockaddr *)&a, sizeof a);
    getsockname(probe, (struct sockaddr *)&a, &len);
    g_port = ntohs(a.sin_port);
    closesocket(probe);
    char tmp[MAX_PATH], root[MAX_PATH + 48], data[MAX_PATH + 64], textures[MAX_PATH + 80], wrong[MAX_PATH + 80];
#if defined(_WIN32)
    GetTempPathA(sizeof tmp, tmp);
    unsigned long pid = GetCurrentProcessId();
#else
    snprintf(tmp, sizeof tmp, "%.300s/", getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp");
    unsigned long pid = (unsigned long)getpid();
#endif
    // a new folder: an earlier run with the same process id left its own
    int made = 0;
    for (int n = 0; n < 1000 && !made; n++) {
        snprintf(root, sizeof root, "%slibfpv-bridge-test-%lu-%d" SEP, tmp, pid, n);
        made = make_dir(root);
    }
    if (!made) {
        printf("no temporary folder in %s\n", tmp);
        return 1;
    }
    snprintf(data, sizeof data, "%sdata", root);
    snprintf(textures, sizeof textures, "%sgame" SEP "temp" SEP "libfpv" SEP, root);
    snprintf(wrong, sizeof wrong, "%sgame" SEP "temp" SEP "notlibfpv" SEP, root);
    char game[MAX_PATH + 64];  // the game's own folder exists; temp/libfpv/ in it may not
    snprintf(game, sizeof game, "%sgame", root);
    make_dir(game);

#if !defined(_WIN32)
    // a runtime of our own, with a bridge for version 0.0.2: this one
    char runtime[MAX_PATH + 80], installed[MAX_PATH + 112];
    snprintf(runtime, sizeof runtime, "%slibfpv", root);
    make_dir(runtime);
    snprintf(runtime, sizeof runtime, "%slibfpv/0.0.2", root);
    make_dir(runtime);
    snprintf(installed, sizeof installed, "%s/libfpv-bridge", runtime);
    char *self = realpath(argv[1], NULL);
    if (!self || symlink(self, installed) != 0) printf("no runtime folder for the redirect\n");
    free(self);
    setenv("XDG_DATA_HOME", root, 1);
#endif
    if (!bridge_start(argv[1], g_port, data)) return 1;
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

    if (input) {
        ok = input_test(textures);
        goto done;
    }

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
        sleep_ms(16);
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
        sleep_ms(150);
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
            sleep_ms(i < 4 ? 120 : 16);
        }
        printf("slow frames, %s at %.0f m%s: lowest z %.3f, last %.3f\n", k % 2 ? "respawn" : "start", spot,
               mid_air ? ", mid-air" : "", lowest, last);
        if (mid_air)
            CHECK(last < 49.0f, "a drone placed in mid-air must be let go (z %.3f)", last);
        else
            CHECK(lowest > 0 && last < 0.3f, "the drone fell into the ground (lowest z %.3f, last %.3f)", lowest, last);
    }

    // 6. A gap the drone fits through: the hits around it must not close it.
    const float drops[] = {200, 200.3f, 202};
    for (int k = 0; k < 3; k++) {
        int hits = 0;
        float end = drop_on_hatch(msg.tick, drops[k], &hits);
        printf("dropped %.1f m from a hatch's middle: %d hits on the floor, ends at z %.3f\n", drops[k] - 200, hits, end);
        CHECK(end > -999, "hatch: no frame");
        if (k < 2)
            CHECK(!hits && fabsf(end) < 0.3f, "the drone hit air in a 1.2 m hatch (z %.3f)", end);
        else
            CHECK(hits && fabsf(end - 5) < 0.3f, "the floor beside the hatch must hold the drone (z %.3f)", end);
    }

    st = request(FPV_BRIDGE_STOP, NULL, 0, "stop");
    CHECK(st.result == FPV_OK, "stop refused");
    CHECK(file_exists(textures, "tex1_"), "no overlay font PNG in %s", textures);
    CHECK(file_exists(textures, "tex2_"), "no OSD font PNG in %s", textures);
    CHECK(file_exists(textures, "tex4_"), "no OSD glyph PNG in %s", textures);
    CHECK(flying > 0 && fabsf(z) < 0.2f && fabsf(x - 1) < 0.5f, "the drone isn't resting by its spawn point (x %.3f z %.3f)", x, z);
    CHECK(last_lists > 0 && max_glyphs > 0 && !bad_lists, "draw lists: %d lists, %u glyphs, %d malformed frames",
          last_lists, max_glyphs, bad_lists);
#if !defined(_WIN32)
    // 6. a version the runtime has a bridge for (a dev build never redirects)
    closesocket(s);
    s = INVALID_SOCKET;
    CHECK(connect_bridge(50), "bridge gone after a game");
    hello_defaults(&hello, textures);
    snprintf(hello.libfpv_version, sizeof hello.libfpv_version, "0.0.2");
    st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello 0.0.2");
    if (!strstr(st.message, "development bridge")) {
        CHECK(st.result == FPV_OK && st.redirect_port != 0, "no redirect to the runtime's bridge");
        const int first = g_port;
        g_port = (int)st.redirect_port;
        CHECK(connect_bridge(1), "the other version's bridge doesn't listen");
        st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello 0.0.2 there");
        CHECK(st.result != FPV_OK && st.result != -1000 && st.redirect_port == 0, "a game must not be passed on twice");
        CHECK(connect_bridge(1), "the started bridge must wait for its game");
        hello_defaults(&hello, textures);
        st = request(FPV_BRIDGE_HELLO, &hello, sizeof hello, "hello there");
        CHECK(st.result == FPV_OK, "the started bridge refused its game");
        closesocket(s);  // it exits with its game
        s = INVALID_SOCKET;
        sleep_ms(1500);
        CHECK(!connect_bridge(1), "a bridge started for one game must end with it");
        g_port = first;
    }
#endif
    printf("PASS: %d flying frames, resting at z %.3f, %d draw lists, %u OSD glyphs\n", flying, z, last_lists, max_glyphs);

done:
    if (s != INVALID_SOCKET) closesocket(s);
    bridge_stop();
    return ok ? 0 : 1;
}
