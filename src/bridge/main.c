// libfpv-bridge - runs libfpv for a game that can't load native code.
//
// Some games sandbox their mods' scripts: no native libraries, no FFI
// function calls, but TCP sockets to 127.0.0.1. This program owns libfpv
// instead and serves the game over 127.0.0.1:FPV_BRIDGE_PORT
// (include/libfpv_bridge.h, docs/INTEGRATION.md "Games that can't load
// native code: the bridge"). It ships in the libfpv runtime, one per libfpv
// version, and the player starts it from the Start menu
// (the applications menu on Linux). What the system does for it (windows,
// keys, sound, paths) is in platform_win32.c and platform_linux.c. The game says
// hello with everything libfpv needs to know about it (its coordinates, its
// About tab, its controls...), then sends one tick per rendered frame and
// gets the drone's frame and the OSD and overlay draw data back.
//
// libfpv hooks (docs/INTEGRATION.md) and where they happen here:
//   fpv_global_init / _terminate        hello / disconnect (session_start, session_end)
//   fpv_world_set_raycast_callback      raycast(): answered from the surfaces the
//                                       game found around the drone this tick
//   fpv_surface_object_*                sync_boxes(): the game's moving objects
//   fpv_drone_create / _delete          FPV_BRIDGE_START / _STOP / disconnect
//   fpv_drone_tick                      every FPV_BRIDGE_TICK
//   fpv_osd_draw_data, overlay          sent to the game as draw lists
//   fpv_input_key, overlay mouse        polled here, only while the game's window
//                                       (the process at the other end of the
//                                       connection) has the focus
//   fpv_controls_set, overlay actions   the game's, from the hello; presses sent back
//   fpv_set_view, fpv_wind_set,         every tick, from the game's state
//     fpv_drone_damage_props, fpv_drone_push (water),
//     fpv_drone_set_pilot_position,
//     fpv_audio_set_listener
//   fpv_audio_read                      the platform's sound thread
//
// Versions: a hello naming another libfpv version starts that version's
// bridge from the runtime on a port of its own (--port N --once) and
// redirects the game there (fpv_bridge_status.redirect_port).
//
// Files, in libfpv's shared data folder (fpv_shared_data_dir: %APPDATA%\libfpv, or
// ~/.config/libfpv on Linux):
//   libfpv-bridge-<version>.log            the log (also on the console)
//   libfpv-bridge-profile.on               while it exists, every flying tick goes to
//                                          libfpv-bridge-profile.csv (also --profile or
//                                          LIBFPV_BRIDGE_PROFILE=1); there at start, it also
//                                          sets LIBFPV_PROFILE=1 for libfpv-server ("sim
//                                          timing:" every 5 s in the log)
//   libfpv-bridge-retime.off               turns the retiming off (see "retime")
//
// Usage: libfpv-bridge [--port N] [--data-dir PATH] [--profile] [--once]
//
// No game is named here (AGENTS.md): everything about the game comes from it.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "libfpv_bridge.h"
#include "platform.h"
#include "png_write.h"
#include "ray_hits.h"

// --- log -----------------------------------------------------------------------------

static FILE *g_log_file;

// Lines are queued and written by their own thread: printing to the console
// and flushing the file takes milliseconds, and libfpv's log callback runs on
// the thread that answers libfpv-server's radio reads, once per 1 ms
// simulation step. A log line written there in place stalls the simulation.
#define LOG_QUEUE 256
static char g_log_queue[LOG_QUEUE][1024];
static unsigned g_log_head, g_log_tail, g_log_dropped;
static int g_log_started;

static void log_thread(void) {
    static char line[1024];
    for (;;) {
        plat_log_wait();
        for (;;) {
            unsigned dropped = 0;
            plat_log_lock();
            int have = g_log_tail != g_log_head;
            if (have) {
                memcpy(line, g_log_queue[g_log_tail % LOG_QUEUE], sizeof line);
                g_log_tail++;
            }
            dropped = g_log_dropped;
            g_log_dropped = 0;
            plat_log_unlock();
            if (dropped) {
                printf("(%u log lines dropped)\n", dropped);
                if (g_log_file) fprintf(g_log_file, "(%u log lines dropped)\n", dropped);
            }
            if (!have) break;
            printf("%s\n", line);
            if (g_log_file) fprintf(g_log_file, "%s\n", line);
        }
        fflush(stdout);
        if (g_log_file) fflush(g_log_file);
    }
}

// At exit: what the thread hasn't written yet.
static void log_drain(void) {
    plat_log_lock();
    while (g_log_tail != g_log_head) {
        printf("%s\n", g_log_queue[g_log_tail % LOG_QUEUE]);
        if (g_log_file) fprintf(g_log_file, "%s\n", g_log_queue[g_log_tail % LOG_QUEUE]);
        g_log_tail++;
    }
    fflush(stdout);
    if (g_log_file) fflush(g_log_file);
    plat_log_unlock();
}

static void log_start(void) {
    atexit(log_drain);
    g_log_started = 1;
    plat_log_thread_start(log_thread);
}

void bridge_log(const char *level, const char *fmt, ...) {
    char clock[32];
    plat_clock_text(clock, sizeof clock);
    char line[1024];
    int n = snprintf(line, sizeof line, "%s %s ", clock, level);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line + n, sizeof line - (size_t)n, fmt, ap);
    va_end(ap);
    plat_log_lock();
    if (!g_log_started) {  // before log_start: in place
        printf("%s\n", line);
        fflush(stdout);
        if (g_log_file) {
            fprintf(g_log_file, "%s\n", line);
            fflush(g_log_file);
        }
    } else if (g_log_head - g_log_tail < LOG_QUEUE) {
        memcpy(g_log_queue[g_log_head % LOG_QUEUE], line, sizeof line);
        g_log_head++;
    } else {
        g_log_dropped++;
    }
    plat_log_unlock();
    plat_log_wake();
}

// Called from libfpv's threads too.
static void fpv_log_cb(void *user, fpv_log_level level, const char *message) {
    (void)user;
    static const char *names[] = {"D", "I", "W", "E"};
    bridge_log(names[level & 3], "libfpv: %s", message);
}

static void log_fpv_error(const char *what, fpv_result r) {
    LOGE("%s: %s (%s)", what, fpv_result_string(r), fpv_last_error());
}

// --- paths ---------------------------------------------------------------------------

static char g_data_dir[PLAT_PATH];  // libfpv's data folder, with a trailing separator

// The path of a file in the data folder.
static void data_path(const char *name, char *out, size_t cap) { snprintf(out, cap, "%s%s", g_data_dir, name); }

// --- the session: what the game said in its hello -------------------------------------

static fpv_bridge_hello g_hello;
static int g_session;       // fpv_global_init succeeded for this connection
static int g_kamikaze;      // the game passed FPV_INIT_KAMIKAZE
static unsigned long g_game_pid;    // the process at the other end of the connection (0: unknown)
static int g_once;          // --once: started by another bridge for one game

// --- keyboard and mouse -------------------------------------------------------------

// The keys libfpv takes, as the platform reads them (plat_key_down).
static const int g_keys[] = {
    'Q', 'W', 'E', 'R', 'T', 'Y', 'U', 'I', 'O', 'P', 'A', 'S', 'D', 'F', 'G', 'H', 'J', 'K', 'L', 'Z', 'X',
    'C', 'V', 'B', 'N', 'M', '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', FPV_KEY_TAB, FPV_KEY_ENTER,
    FPV_KEY_ESCAPE, FPV_KEY_SPACE, FPV_KEY_LEFT, FPV_KEY_RIGHT, FPV_KEY_UP, FPV_KEY_DOWN, FPV_KEY_PAGE_UP,
    FPV_KEY_PAGE_DOWN, FPV_KEY_HOME, FPV_KEY_END, FPV_KEY_INSERT, FPV_KEY_DELETE, FPV_KEY_BACKSPACE,
    FPV_KEY_LSHIFT, FPV_KEY_RSHIFT, FPV_KEY_LCTRL, FPV_KEY_RCTRL, FPV_KEY_LALT, FPV_KEY_RALT, FPV_KEY_F1,
    FPV_KEY_F2, FPV_KEY_F3, FPV_KEY_F4, FPV_KEY_F5, FPV_KEY_F6, FPV_KEY_F7, FPV_KEY_F8, FPV_KEY_F9,
    FPV_KEY_F10, FPV_KEY_F11, FPV_KEY_F12,
};
#define KEY_COUNT (sizeof g_keys / sizeof g_keys[0])

static signed char g_key_state[KEY_COUNT]; // -1 = no baseline yet, 0 up, 1 down
static int g_mouse_buttons;
static uint32_t g_keys_pressed, g_controls_pressed, g_actions_pressed, g_events;  // since the last frame
static uint64_t g_overlay_open_ms;  // last time the overlay was seen open
static int g_escape_down;

// The bit of one of the keys the game handles itself (hello.keys), or 0.
static uint32_t game_key_bit(int fpv_key) {
    for (uint32_t i = 0; i < g_hello.key_count; i++)
        if (g_hello.keys[i] == fpv_key) return 1u << i;
    return 0;
}

static void input_release_all(void) {
    for (unsigned i = 0; i < KEY_COUNT; i++) {
        if (g_key_state[i] == 1 && g_session) fpv_input_key(g_keys[i], 0);
        g_key_state[i] = -1;  // a new baseline when the game has focus again
    }
    for (int b = 0; b < 3; b++)
        if ((g_mouse_buttons & (1 << b)) && g_session) fpv_overlay_mouse_button(b, 0);
    g_mouse_buttons = 0;
    g_escape_down = 0;
    plat_typing_reset();
}

// Forwards key edges and the overlay mouse while the game has the focus. The
// first reading of a key is its baseline, not a press (INTEGRATION.md, Input).
static void input_poll(void) {
    if (!plat_input_begin(g_game_pid)) {
        input_release_all();
        return;
    }
    for (unsigned i = 0; i < KEY_COUNT; i++) {
        int down = plat_key_down(g_keys[i]);
        if (g_key_state[i] < 0) {
            g_key_state[i] = (signed char)down;
        } else if (down != g_key_state[i]) {
            g_key_state[i] = (signed char)down;
            // Read before forwarding: the press that closes the overlay is not the game's.
            if (down && !fpv_overlay_wants_input()) g_keys_pressed |= game_key_bit(g_keys[i]);
            fpv_input_key(g_keys[i], down);
        }
        if (g_keys[i] == FPV_KEY_ESCAPE) g_escape_down = g_key_state[i] == 1;
    }
    float x, y;
    int b;
    plat_mouse(&x, &y, &b);
    fpv_overlay_mouse_move(x, y);
    for (int i = 0; i < 3; i++)
        if ((b ^ g_mouse_buttons) & (1 << i)) fpv_overlay_mouse_button(i, (b >> i) & 1);
    g_mouse_buttons = b;
    if (fpv_overlay_wants_text())
        plat_typing_poll();
    else
        plat_typing_reset();
}

// --- the game's controls and overlay buttons ---------------------------------------
// Control i of the hello is libfpv's control id i + 1, action i is action i + 1.

static void controls_init(void) {
    fpv_control_desc c[FPV_BRIDGE_MAX_CONTROLS];
    memset(c, 0, sizeof c);
    uint32_t n = g_hello.control_count;
    for (uint32_t i = 0; i < n; i++) {
        const fpv_bridge_control *g = &g_hello.controls[i];
        c[i].struct_size = sizeof c[i];
        c[i].id = i + 1;
        c[i].name = g->name;
        c[i].label = g->label;
        c[i].kind = g->kind;
        c[i].key = g->key;
        c[i].gamepad_button = g->gamepad_button;
    }
    fpv_result r = fpv_controls_set(c, n);
    if (r != FPV_OK) LOGW("fpv_controls_set: %s", fpv_result_string(r));
    for (uint32_t i = 0; i < g_hello.action_count; i++) fpv_overlay_set_action(i + 1, g_hello.actions[i]);
}

static void controls_poll(void) {
    for (uint32_t i = 0; i < g_hello.control_count; i++) {
        uint32_t presses = 0;
        fpv_control_poll(i + 1, &presses);
        if (presses) g_controls_pressed |= 1u << i;
    }
    for (uint32_t a; (a = fpv_overlay_poll_action()) != 0;)
        if (a >= 1 && a <= g_hello.action_count) g_actions_pressed |= 1u << (a - 1);
}

// --- world: ray hits from the game --------------------------------------------------

static ray_hits g_hits;  // the last tick's

static float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// libfpv's rays, answered from the hits the game sent with this tick (the
// game's raycasts can only run in the game). Runs inside fpv_drone_tick.
static int raycast(void *user, const float origin[3], const float direction[3], float max_distance,
                   fpv_raycast_hit *out_hit) {
    (void)user;
    return ray_hits_cast(&g_hits, origin, direction, max_distance, out_hit);
}

// Collisions with that world, for finding false ones in the log afterwards:
// a surface far from what the game's rays hit is a guess. One line per 0.2 s
// (`now` in us).
static void log_impacts(const fpv_frame *f, double now) {
    static double last;
    const float units = g_hits.units > 0 ? g_hits.units : 1.0f;
    for (uint32_t i = 0; i < f->impact_count && i < FPV_MAX_IMPACTS; i++) {
        const fpv_impact *m = &f->impacts[i];
        if (m->object_id || m->speed < 1.0f * units) continue;
        if (now - last < 200e3) return;
        last = now;
        float nearest2 = -1;
        for (uint32_t k = 0; k < g_hits.hit_count; k++) {
            float d2 = ray_dist2(g_hits.hits[k].point, m->position);
            if (nearest2 < 0 || d2 < nearest2) nearest2 = d2;
        }
        LOGI("impact at %.2f %.2f %.2f, normal %.2f %.2f %.2f, %.1f m/s, the game's closest ray hit %.2f m away",
             m->position[0], m->position[1], m->position[2], m->normal[0], m->normal[1], m->normal[2],
             m->speed / units, nearest2 < 0 ? -1.0f : sqrtf(nearest2) / units);
        return;
    }
}

// --- world: the game's moving objects ----------------------------------------------

// Objects are their own collision triangles (FPV_BRIDGE_MESH) once the game
// has sent them, oriented boxes until then. Both use hello.object_material.
#define MAX_BOXES 128

typedef struct box_object {
    uint32_t game_id;
    uint32_t fpv_id;
    uint32_t mesh;  // fpv_bridge_box.mesh it was made from
    int seen;
} box_object;

typedef struct object_mesh {
    uint32_t id, revision;
    uint32_t vertex_count, triangle_count;
    float *positions;
    uint32_t *indices;
} object_mesh;

static object_mesh g_meshes[MAX_BOXES];
static int g_mesh_count;

static void clear_meshes(void) {
    for (int i = 0; i < g_mesh_count; i++) {
        free(g_meshes[i].positions);
        free(g_meshes[i].indices);
    }
    g_mesh_count = 0;
}

static const object_mesh *find_mesh(uint32_t id, uint32_t revision) {
    for (int i = 0; i < g_mesh_count; i++)
        if (g_meshes[i].id == id && g_meshes[i].revision == revision) return &g_meshes[i];
    return NULL;
}

// FPV_BRIDGE_MESH: stores (or replaces) an object's triangles. The surface
// object is made from them at the next tick that names this revision.
static fpv_result add_mesh(const char *body, uint32_t size) {
    fpv_bridge_mesh m;
    if (size < sizeof m) return FPV_ERROR_INVALID_ARGUMENT;
    memcpy(&m, body, sizeof m);
    if (!m.revision || !m.vertex_count || !m.triangle_count || m.vertex_count > 1000000 || m.triangle_count > 1000000)
        return FPV_ERROR_INVALID_ARGUMENT;
    size_t pos_bytes = (size_t)m.vertex_count * 3 * sizeof(float);
    size_t idx_bytes = (size_t)m.triangle_count * 3 * sizeof(uint32_t);
    if (size < sizeof m + pos_bytes + idx_bytes) return FPV_ERROR_INVALID_ARGUMENT;
    uint32_t *idx = (uint32_t *)malloc(idx_bytes);
    float *pos = (float *)malloc(pos_bytes);
    if (!idx || !pos) {
        free(idx);
        free(pos);
        return FPV_ERROR_INVALID_ARGUMENT;
    }
    memcpy(pos, body + sizeof m, pos_bytes);
    memcpy(idx, body + sizeof m + pos_bytes, idx_bytes);
    for (size_t i = 0; i < (size_t)m.triangle_count * 3; i++) {
        if (idx[i] >= m.vertex_count) {
            free(idx);
            free(pos);
            return FPV_ERROR_INVALID_ARGUMENT;
        }
    }
    int slot;
    for (slot = 0; slot < g_mesh_count; slot++)
        if (g_meshes[slot].id == m.id) break;
    if (slot == g_mesh_count) {
        if (g_mesh_count == MAX_BOXES) {
            free(idx);
            free(pos);
            return FPV_ERROR_INVALID_ARGUMENT;
        }
        g_mesh_count++;
    } else {
        free(g_meshes[slot].positions);
        free(g_meshes[slot].indices);
    }
    object_mesh *v = &g_meshes[slot];
    v->id = m.id;
    v->revision = m.revision;
    v->vertex_count = m.vertex_count;
    v->triangle_count = m.triangle_count;
    v->positions = pos;
    v->indices = idx;
    LOGI("object %u: %u collision triangles (revision %u)", m.id, m.triangle_count, m.revision);
    return FPV_OK;
}

static box_object g_boxes[MAX_BOXES];
static int g_box_count;

// Unit cube (-1..1); the transform's scale makes it the object's half extents.
static const float g_cube_pos[8 * 3] = {
    -1, -1, -1, 1, -1, -1, 1, 1, -1, -1, 1, -1, -1, -1, 1, 1, -1, 1, 1, 1, 1, -1, 1, 1,
};
static const uint32_t g_cube_idx[12 * 3] = {
    0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 1, 2, 6, 1, 6, 5, 3, 0, 4, 3, 4, 7,
};

static void box_transform(const fpv_bridge_box *b, fpv_transform *t) {
    memcpy(t->position, b->center, sizeof t->position);
    memcpy(t->rotation, b->rotation, sizeof t->rotation);
    if (b->mesh)
        t->scale[0] = t->scale[1] = t->scale[2] = 1;
    else
        memcpy(t->scale, b->half_extents, sizeof t->scale);
}

static void clear_boxes(void) {
    for (int i = 0; i < g_box_count; i++) fpv_surface_object_delete(g_boxes[i].fpv_id);
    g_box_count = 0;
}

// Creates, moves and deletes surface objects so they match this tick's
// objects. One whose shape changed (box to mesh, or a new mesh) gets a new one.
static void sync_boxes(const fpv_bridge_box *boxes, uint32_t count) {
    for (int i = 0; i < g_box_count; i++) g_boxes[i].seen = 0;
    for (uint32_t n = 0; n < count; n++) {
        fpv_bridge_box b;
        memcpy(&b, &boxes[n], sizeof b);  // the tick's body may be unaligned
        fpv_transform t;
        box_transform(&b, &t);
        int i;
        for (i = 0; i < g_box_count; i++)
            if (g_boxes[i].game_id == b.id) break;
        if (i < g_box_count && g_boxes[i].mesh != b.mesh) {
            fpv_surface_object_delete(g_boxes[i].fpv_id);
            g_boxes[i] = g_boxes[--g_box_count];
            i = g_box_count;
        }
        if (i < g_box_count) {
            fpv_surface_object_move(g_boxes[i].fpv_id, &t);
            g_boxes[i].seen = 1;
        } else if (g_box_count < MAX_BOXES) {
            fpv_mesh mesh = {0};
            mesh.material = (uint8_t)g_hello.object_material;
            if (b.mesh) {
                const object_mesh *v = find_mesh(b.id, b.mesh);
                if (!v) continue;  // not sent (the game sends it before naming it)
                mesh.positions = v->positions;
                mesh.vertex_count = v->vertex_count;
                mesh.indices = v->indices;
                mesh.triangle_count = v->triangle_count;
            } else {
                mesh.positions = g_cube_pos;
                mesh.vertex_count = 8;
                mesh.indices = g_cube_idx;
                mesh.triangle_count = 12;
            }
            uint32_t id;
            if (fpv_surface_object_create(&mesh, &t, &id) == FPV_OK) {
                g_boxes[g_box_count].game_id = b.id;
                g_boxes[g_box_count].fpv_id = id;
                g_boxes[g_box_count].mesh = b.mesh;
                g_boxes[g_box_count].seen = 1;
                g_box_count++;
            }
        }
    }
    for (int i = 0; i < g_box_count;) {
        if (g_boxes[i].seen) {
            i++;
            continue;
        }
        fpv_surface_object_delete(g_boxes[i].fpv_id);
        g_boxes[i] = g_boxes[--g_box_count];
    }
}

// --- textures -----------------------------------------------------------------------

#define TEX_COUNT FPV_BRIDGE_TEXTURE_COUNT
static char g_tex_dir[PLAT_PATH];        // hello.texture_dir, with a trailing separator; empty: none
static uint32_t g_tex_written[TEX_COUNT];  // revision on disk + 1 (0 = none)
static float g_tex_u_scale[TEX_COUNT] = {1, 1, 1, 1, 1};

// FPV_BRIDGE_PAD_POW2: a power-of-two width is written one column wider, and
// every u that samples it is scaled by tex_u_scale().
static int is_pow2(uint32_t v) { return v && !(v & (v - 1)); }
static uint32_t padded_width(uint32_t w) {
    return (g_hello.options & FPV_BRIDGE_PAD_POW2) && is_pow2(w) ? w + 1 : w;
}

static int write_texture(uint32_t id, uint32_t revision, const uint8_t *rgba, uint32_t w, uint32_t h) {
    char path[PLAT_PATH + 32];
    snprintf(path, sizeof path, "%stex%u_%u.png", g_tex_dir, (unsigned)id, (unsigned)revision);
    uint32_t pw = padded_width(w);
    uint8_t *padded = NULL;
    if (pw != w) {
        padded = (uint8_t *)calloc((size_t)pw * h, 4);
        if (!padded) return 0;
        for (uint32_t y = 0; y < h; y++) memcpy(padded + (size_t)y * pw * 4, rgba + (size_t)y * w * 4, (size_t)w * 4);
    }
    int ok = png_write_rgba(path, padded ? padded : rgba, pw, h);
    free(padded);
    if (!ok) {
        LOGE("cannot write tex%u_%u.png into the game's texture folder", (unsigned)id, (unsigned)revision);
        return 0;
    }
    g_tex_written[id] = revision + 1;
    return 1;
}

// The u scale for texture `id` as written (1 when it was not padded).
static float tex_u_scale(uint32_t id) {
    if (id >= 1 && id <= 3) {
        fpv_texture t;
        if (fpv_texture_get(id, &t) == FPV_OK && t.width) g_tex_u_scale[id] = (float)t.width / (float)padded_width(t.width);
    }
    return id < TEX_COUNT ? g_tex_u_scale[id] : 1.0f;
}

// Texture file names never repeat, also across bridge restarts: a game may
// cache textures by file name for as long as it runs. Revisions sent to the
// game are this session's base plus libfpv's own.
static uint32_t g_tex_session;

// Writes libfpv's texture `id` (1..3) as tex<id>_<revision>.png if that
// revision is not on disk yet, and returns the revision the game uses.
static uint32_t texture_sync(uint32_t id) {
    fpv_texture t;
    if (id < 1 || id > 3 || !g_tex_dir[0] || fpv_texture_get(id, &t) != FPV_OK || !t.rgba) return 0;
    uint32_t revision = g_tex_session + t.revision;
    if (g_tex_written[id] != revision + 1) write_texture(id, revision, t.rgba, t.width, t.height);
    return revision;
}

// --- the OSD, a rect per character ---------------------------------------------------

#define GLYPH_W 12  // libfpv's OSD font: 12 x 18 glyphs, 16 to a row
#define GLYPH_H 18

typedef struct osd_layout {
    float vx, vy, vw, vh;  // the picture: 4:3 analog (or the feed's display aspect), centred
    float ox, oy, cw, ch;  // cell (0, 0) and the cell size
    int rows;
} osd_layout;

// libfpv's OsdRenderer::drawData layout for the analog grid
// (src/client/osd/osd.cpp); keep in step.
static void osd_layout_get(const fpv_frame *f, float width, float height, osd_layout *L) {
    const fpv_video_feed *vf = &f->video_feed;
    int rows = vf->osd_rows ? (int)vf->osd_rows : vf->system == FPV_VIDEO_NTSC ? 13 : FPV_OSD_ROWS;
    if (rows < 1) rows = 1;
    if (rows > FPV_OSD_ROWS) rows = FPV_OSD_ROWS;
    float aspect = vf->display_aspect > 0.5f ? vf->display_aspect : 4.0f / 3.0f;
    L->vw = width;
    L->vh = width / aspect;
    if (L->vh > height) {
        L->vh = height;
        L->vw = height * aspect;
    }
    L->vx = (width - L->vw) * 0.5f;
    L->vy = (height - L->vh) * 0.5f;
    int ntsc = rows < FPV_OSD_ROWS;
    int fitted = !ntsc && vf->system == FPV_VIDEO_NTSC;  // osdNtscLines(): analog NTSC camera
    float mx = fitted ? L->vw * 0.025f : L->vw * (8.0f / 720.0f);
    float my = fitted ? L->vh * 0.025f : ntsc ? L->vh * (-4.25f / 480.0f) : 0.0f;
    L->cw = fitted ? (L->vw - 2 * mx) / FPV_OSD_COLS : L->vw * (24.0f / 720.0f);
    L->ch = fitted ? (L->vh - 2 * my) / rows : ntsc ? L->vh * (18.0f / 240.0f) : L->vh / FPV_OSD_ROWS;
    L->ox = L->vx + mx;
    L->oy = L->vy + my;
    L->rows = rows;
}

static struct {
    int gw, gh;
    uint32_t source_revision, revision;
    int valid;
} g_glyphs;

// Rebuilds FPV_BRIDGE_TEXTURE_OSD_GLYPHS when the cell size or libfpv's font
// texture changed: each glyph nearest-scaled to gw x gh pixels.
static int glyphs_sync(int gw, int gh) {
    fpv_texture t;
    if (!g_tex_dir[0] || fpv_texture_get(FPV_TEXTURE_OSD_FONT, &t) != FPV_OK || !t.rgba) return 0;
    if (g_glyphs.valid && g_glyphs.gw == gw && g_glyphs.gh == gh && g_glyphs.source_revision == t.revision &&
        g_tex_written[FPV_BRIDGE_TEXTURE_OSD_GLYPHS])
        return 1;
    uint32_t aw = (uint32_t)gw * 16, ah = (uint32_t)gh * 16;
    uint8_t *rgba = (uint8_t *)calloc((size_t)aw * ah, 4);
    if (!rgba) return 0;
    for (uint32_t y = 0; y < ah; y++) {
        uint32_t g_row = y / (uint32_t)gh, sy = g_row * GLYPH_H + ((y % gh) * 2 + 1) * GLYPH_H / (2 * gh);
        for (uint32_t x = 0; x < aw; x++) {
            uint32_t g_col = x / (uint32_t)gw;
            uint32_t sx = g_col * GLYPH_W + ((x % gw) * 2 + 1) * GLYPH_W / (2 * gw);
            if (sx < t.width && sy < t.height) memcpy(rgba + ((size_t)y * aw + x) * 4, t.rgba + ((size_t)sy * t.width + sx) * 4, 4);
        }
    }
    static uint32_t next_revision;  // see g_tex_session
    if (next_revision < g_tex_session + 500) next_revision = g_tex_session + 500;
    uint32_t revision = next_revision++;
    int ok = write_texture(FPV_BRIDGE_TEXTURE_OSD_GLYPHS, revision, rgba, aw, ah);
    free(rgba);
    if (!ok) return 0;
    g_tex_u_scale[FPV_BRIDGE_TEXTURE_OSD_GLYPHS] = (float)aw / (float)padded_width(aw);
    g_glyphs.gw = gw;
    g_glyphs.gh = gh;
    g_glyphs.source_revision = t.revision;
    g_glyphs.revision = revision;
    g_glyphs.valid = 1;
    LOGI("OSD glyphs %dx%d, revision %u", gw, gh, revision);
    return 1;
}

// --- network ------------------------------------------------------------------------

typedef struct buffer {
    char *data;
    size_t size, cap;
} buffer;

static void buf_put(buffer *b, const void *p, size_t n) {
    if (b->size + n > b->cap) {
        size_t cap = (b->size + n) * 2;
        char *d = (char *)realloc(b->data, cap);
        if (!d) abort();
        b->data = d;
        b->cap = cap;
    }
    memcpy(b->data + b->size, p, n);
    b->size += n;
}

static int recv_all(SOCKET s, void *p, size_t n) {
    char *c = (char *)p;
    while (n) {
        int r = recv(s, c, (int)(n > 1 << 30 ? 1 << 30 : n), 0);
        if (r <= 0) return 0;
        c += r;
        n -= (size_t)r;
    }
    return 1;
}

static int send_all(SOCKET s, const void *p, size_t n) {
    const char *c = (const char *)p;
    while (n) {
        int r = send(s, c, (int)n, 0);
        if (r <= 0) return 0;
        c += r;
        n -= (size_t)r;
    }
    return 1;
}

static int send_msg(SOCKET s, uint16_t type, uint32_t seq, const void *body, size_t size) {
    fpv_bridge_header h = {FPV_BRIDGE_MAGIC, (uint32_t)size, type, 0, seq};
    return send_all(s, &h, sizeof h) && (!size || send_all(s, body, size));
}

static int send_status(SOCKET s, uint32_t seq, fpv_result r, uint32_t redirect_port, const char *message) {
    fpv_bridge_status st;
    memset(&st, 0, sizeof st);
    st.result = r;
    st.redirect_port = redirect_port;
    snprintf(st.message, sizeof st.message, "%s", message ? message : "");
    return send_msg(s, FPV_BRIDGE_STATUS, seq, &st, sizeof st);
}

static buffer g_rects, g_verts, g_cmds;  // one list being converted

static void put_list(buffer *b, uint32_t *list_count) {
    fpv_bridge_draw_list h = {(uint32_t)(g_rects.size / sizeof(fpv_bridge_rect)),
                              (uint32_t)(g_verts.size / sizeof(fpv_draw_vertex)),
                              (uint32_t)(g_cmds.size / sizeof(fpv_bridge_draw_cmd))};
    if (!h.command_count) return;
    buf_put(b, &h, sizeof h);
    if (g_rects.size) buf_put(b, g_rects.data, g_rects.size);
    if (g_verts.size) buf_put(b, g_verts.data, g_verts.size);
    buf_put(b, g_cmds.data, g_cmds.size);
    (*list_count)++;
}

static int same2(const float *a, float x, float y) { return a[0] == x && a[1] == y; }

// An ImGui PrimRect/PrimRectUV quad at indices i[0..5]: TL, TR, BR / TL, BR,
// BL, one colour. Fills `r` if so.
static int as_rect(const fpv_draw_vertex *v, const uint32_t *i, fpv_bridge_rect *r) {
    if (i[3] != i[0] || i[4] != i[2]) return 0;
    const fpv_draw_vertex *tl = &v[i[0]], *tr = &v[i[1]], *br = &v[i[2]], *bl = &v[i[5]];
    if (tl->color != tr->color || tl->color != br->color || tl->color != bl->color) return 0;
    if (!same2(tr->pos, br->pos[0], tl->pos[1]) || !same2(bl->pos, tl->pos[0], br->pos[1])) return 0;
    if (!same2(tr->uv, br->uv[0], tl->uv[1]) || !same2(bl->uv, tl->uv[0], br->uv[1])) return 0;
    memcpy(r->a, tl->pos, sizeof r->a);
    memcpy(r->b, br->pos, sizeof r->b);
    memcpy(r->uv_a, tl->uv, sizeof r->uv_a);
    memcpy(r->uv_b, br->uv, sizeof r->uv_b);
    r->color = tl->color;
    return 1;
}

// libfpv's draw lists as rects (FPV_BRIDGE_RECTS) and triangles, in libfpv's
// order: a run of rects or of triangles is one fpv_bridge_draw_cmd.
static void put_draw_data(buffer *b, const fpv_draw_data *dd, uint32_t *list_count) {
    if (!dd) return;
    int rects = (g_hello.options & FPV_BRIDGE_RECTS) != 0;
    for (uint32_t l = 0; l < dd->list_count; l++) {
        const fpv_draw_list *list = &dd->lists[l];
        g_rects.size = g_verts.size = g_cmds.size = 0;
        for (uint32_t c = 0; c < list->command_count; c++) {
            const fpv_draw_cmd *cmd = &list->commands[c];
            fpv_bridge_draw_cmd out;
            memset(&out, 0, sizeof out);
            memcpy(out.clip_rect, cmd->clip_rect, sizeof out.clip_rect);
            out.texture_id = (uint32_t)cmd->texture_id;
            const fpv_draw_vertex *v = list->vertices + cmd->vertex_offset;
            const uint32_t *idx = list->indices + cmd->index_offset;
            float us = tex_u_scale(out.texture_id);
            int run = -1;  // 0 rects, 1 triangles
            for (uint32_t i = 0; i + 3 <= cmd->index_count;) {
                fpv_bridge_rect r;
                int is_rect = rects && i + 6 <= cmd->index_count && as_rect(v, idx + i, &r);
                if (is_rect != (run == 0)) {
                    if (out.rect_count || out.vertex_count) buf_put(&g_cmds, &out, sizeof out);
                    out.rect_offset = (uint32_t)(g_rects.size / sizeof(fpv_bridge_rect));
                    out.vertex_offset = (uint32_t)(g_verts.size / sizeof(fpv_draw_vertex));
                    out.rect_count = out.vertex_count = 0;
                    run = is_rect ? 0 : 1;
                }
                if (is_rect) {
                    r.uv_a[0] *= us;
                    r.uv_b[0] *= us;
                    buf_put(&g_rects, &r, sizeof r);
                    out.rect_count++;
                    i += 6;
                } else {
                    for (int k = 0; k < 3; k++) {
                        fpv_draw_vertex t = v[idx[i + k]];
                        t.uv[0] *= us;
                        buf_put(&g_verts, &t, sizeof t);
                    }
                    out.vertex_count += 3;
                    i += 3;
                }
            }
            if (out.rect_count || out.vertex_count) buf_put(&g_cmds, &out, sizeof out);
        }
        put_list(b, list_count);
    }
}

// The OSD: with FPV_BRIDGE_OSD_GLYPHS, the analog grid as one rect per
// character on FPV_BRIDGE_TEXTURE_OSD_GLYPHS at whole pixels; otherwise (and
// for an HD canvas) libfpv's own OSD draw data.
static void put_osd(buffer *b, const fpv_frame *f, float width, float height, uint32_t *list_count) {
    int glyphs = (g_hello.options & (FPV_BRIDGE_OSD_GLYPHS | FPV_BRIDGE_RECTS)) == (FPV_BRIDGE_OSD_GLYPHS | FPV_BRIDGE_RECTS);
    if (!glyphs || f->osd_canvas_cols > FPV_OSD_COLS) {
        put_draw_data(b, fpv_osd_draw_data(f, width, height, FPV_OSD_STYLE_ANALOG), list_count);
        return;
    }
    osd_layout L;
    osd_layout_get(f, width, height, &L);
    int gw = (int)lroundf(L.cw), gh = (int)lroundf(L.ch);
    if (gw < 1 || gh < 1 || !glyphs_sync(gw, gh)) return;
    g_rects.size = g_verts.size = g_cmds.size = 0;
    fpv_bridge_draw_cmd cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.clip_rect[0] = L.vx;
    cmd.clip_rect[1] = L.vy;
    cmd.clip_rect[2] = L.vx + L.vw;
    cmd.clip_rect[3] = L.vy + L.vh;
    cmd.texture_id = FPV_BRIDGE_TEXTURE_OSD_GLYPHS;
    float us = g_tex_u_scale[FPV_BRIDGE_TEXTURE_OSD_GLYPHS];
    for (int r = 0; r < L.rows; r++) {
        for (int c = 0; c < FPV_OSD_COLS; c++) {
            uint8_t g = f->osd[r * FPV_OSD_COLS + c];
            if (g == 0 || g == ' ') continue;
            fpv_bridge_rect q;
            q.a[0] = roundf(L.ox + c * L.cw);
            q.a[1] = roundf(L.oy + r * L.ch);
            q.b[0] = q.a[0] + (float)gw;
            q.b[1] = q.a[1] + (float)gh;
            q.uv_a[0] = (float)(g % 16) / 16.0f * us;
            q.uv_a[1] = (float)(g / 16) / 16.0f;
            q.uv_b[0] = q.uv_a[0] + us / 16.0f;
            q.uv_b[1] = q.uv_a[1] + 1.0f / 16.0f;
            q.color = 0xFFFFFFFFu;
            buf_put(&g_rects, &q, sizeof q);
            cmd.rect_count++;
        }
    }
    if (cmd.rect_count) buf_put(&g_cmds, &cmd, sizeof cmd);
    put_list(b, list_count);
}

// --- the drone ------------------------------------------------------------------------

static fpv_drone *g_drone;
static void profile_break(void);  // the profile's pose continuity starts afresh
static void retime_reset(void);   // the game clock starts afresh
static double g_retime_shift;     // s: this frame's move onto the game's clock (retime_frame)
static fpv_frame g_last_frame;    // the previous tick's, for water()
static int g_have_last_frame;
static double g_first_sim_time = -1;
static int g_hold;  // ticks a placed drone still waits for its ground (hold_begin); 0: not held

// The ending after a detonation (INTEGRATION.md, Kamikaze): the player's
// choice, read at the blast, timed here with the game's frames (it stops
// while the game's menu is open). The player's own respawn or put away
// cancels it.
static struct { int active; float remaining; uint32_t then; } g_ending;

static void drone_delete(void) {
    g_ending.active = 0;
    if (!g_drone) return;
    plat_audio_stop();
    fpv_drone_delete(g_drone);
    g_drone = NULL;
    g_hold = 0;
    g_have_last_frame = 0;
    clear_boxes();
    LOGI("drone removed");
    profile_break();
}

// --- a placed drone waits for its ground -------------------------------------------------
// libfpv casts rays around the spot as it places the drone, but raycast()
// only has the last tick's hits, and the game may send those of the new spot
// after START or RESPAWN. The simulation runs in real time meanwhile: in a
// slow frame the drone fell through the ground. So without ground under the
// spot the simulation is held until a tick brings it, or for HOLD_TICKS ticks
// (a drone placed in mid-air).
#define HOLD_TICKS 3
static float g_hold_spot[3];

static float up_of(const float v[3]);

// Whether the last hits have ground from 0.5 m above the spot to 2 m below it.
static int ground_under(const float spot[3]) {
    float units = g_hello.coords.units_per_meter > 0 ? g_hello.coords.units_per_meter : 1.0f;
    float origin[3], down[3];
    for (int i = 0; i < 3; i++) {
        float axis[3] = {0, 0, 0};
        axis[i] = 1;
        down[i] = -up_of(axis);
        origin[i] = spot[i] - down[i] * 0.5f * units;
    }
    fpv_raycast_hit hit;
    return raycast(NULL, origin, down, 2.5f * units, &hit);
}

// Before the drone is placed, so it never steps without the ground.
static void hold_begin(const float spot[3]) {
    g_hold = 0;
    if (ground_under(spot)) return;
    g_hold = HOLD_TICKS;
    memcpy(g_hold_spot, spot, sizeof g_hold_spot);
    fpv_set_paused(1);
}

// With this tick's hits in place, before the simulation goes on. `paused`:
// the game's own pause, which doesn't use up the hold.
static void hold_update(int paused) {
    if (!g_hold) return;
    int ground = ground_under(g_hold_spot);
    if (!ground && (paused || --g_hold > 0)) return;
    g_hold = 0;
    // Set again, the callback is asked for the surfaces around the drone now:
    // fpv_drone_tick doesn't ask before the drone has moved.
    fpv_world_set_raycast_callback(raycast, NULL);
    if (!ground) LOGI("no ground under the drone's spot in %d ticks: let go", HOLD_TICKS);
}

static fpv_result drone_start(const fpv_bridge_start *s) {
    drone_delete();
    hold_begin(s->position);
    fpv_drone_desc desc;
    fpv_drone_desc_defaults(&desc);
    memcpy(desc.position, s->position, sizeof desc.position);
    memcpy(desc.rotation, s->rotation, sizeof desc.rotation);
    memcpy(desc.pilot_position, s->pilot_position, sizeof desc.pilot_position);
    fpv_result r = fpv_drone_create(&desc, &g_drone);
    if (r != FPV_OK) {
        log_fpv_error("fpv_drone_create", r);
        g_drone = NULL;
        g_hold = 0;
        g_have_last_frame = 0;
        return r;
    }
    // Home is where the pilot stands.
    fpv_gps_set_home(s->pilot_position);
    g_first_sim_time = -1;
    plat_audio_start();
    profile_break();
    LOGI("drone created at %.2f %.2f %.2f", s->position[0], s->position[1], s->position[2]);
    return FPV_OK;
}

static fpv_result drone_respawn(const fpv_bridge_start *s) {
    if (!g_drone) return FPV_ERROR_INVALID_ARGUMENT;
    g_ending.active = 0;
    fpv_drone_repair(g_drone);
    // The pilot may have moved with it: home follows the pilot.
    const float *p = s->pilot_position;
    if (p[0] != 0.0f || p[1] != 0.0f || p[2] != 0.0f) {
        fpv_drone_set_pilot_position(g_drone, p);
        fpv_gps_set_home(p);
    }
    hold_begin(s->position);
    fpv_result r = fpv_drone_reset(g_drone, s->position, s->rotation);
    if (r != FPV_OK) {
        g_hold = 0;
        log_fpv_error("fpv_drone_reset", r);
    } else {
        profile_break();
        LOGI("drone respawned at %.2f %.2f %.2f", s->position[0], s->position[1], s->position[2]);
    }
    return r;
}

// The weather's wind, never quite still with hello.wind_floor (INTEGRATION.md,
// Case study: GTA San Andreas). The horizontal axes are libfpv's world axes
// other than up.
static void apply_wind(const float wind[3]) {
    fpv_wind w;
    fpv_wind_defaults(&w);
    memcpy(w.velocity, wind, sizeof w.velocity);
    float floor_mps = g_hello.wind_floor;
    if (floor_mps > 0) {
        int up = (int)g_hello.coords.up / 2;  // fpv_axis: 0/1 X, 2/3 Y, 4/5 Z
        int a = up == 0 ? 1 : 0, c = up == 2 ? 1 : 2;
        float h = sqrtf(wind[a] * wind[a] + wind[c] * wind[c]);
        float scale = g_hello.coords.units_per_meter > 0 ? g_hello.coords.units_per_meter : 1.0f;
        float fl = floor_mps * scale;
        if (h < fl) {
            if (h > 1e-3f * scale) {
                w.velocity[a] = wind[a] / h * fl;
                w.velocity[c] = wind[c] / h * fl;
            } else {
                w.velocity[a] = fl * 0.8f;  // a light breeze
                w.velocity[c] = fl * 0.6f;
            }
        }
    }
    fpv_wind_set(&w);
}

// The bridge's own share of a frame, logged every 5 s while a drone flies.
static struct { double sum_us, max_us, drone_us; uint32_t n; uint64_t since; } g_tick_time;

// --- water ----------------------------------------------------------------------------------
// Water is no obstacle (INTEGRATION.md, Damage: water and other liquids): a
// game's raycasts often don't hit it, so the drone goes in. Under the surface
// the water holds it back (it sinks slowly, and full throttle still gets it
// out), and each prop under the surface wears away, a whole prop in about a
// second. From the previous frame's pose, before this tick's simulation.
#define WATER_DAMAGE_PER_S 1.0f  // on each prop under the surface
#define WATER_DRAG 6.0f          // 1/s

static void quat_rotate(const float q[4], const float v[3], float out[3]) {
    // v + 2w (u x v) + 2 u x (u x v), q = {x, y, z, w}
    float t[3] = {2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0])};
    out[0] = v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1];
    out[1] = v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2];
    out[2] = v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0];
}

// Height along the game's up axis (hello.coords.up), signed.
static float up_of(const float v[3]) {
    int a = (int)g_hello.coords.up;
    float x = v[a / 2];
    return a % 2 ? -x : x;
}

static void water(float level, float dt) {
    const fpv_frame *f = &g_last_frame;
    if (!g_have_last_frame || dt <= 0) return;
    float height = up_of(f->position);
    if (height < level) {
        float k = -(1.0f - expf(-WATER_DRAG * dt));
        float dv[3] = {f->velocity[0] * k, f->velocity[1] * k, f->velocity[2] * k};
        fpv_drone_push(g_drone, dv, 0);
    }
    for (int i = 0; i < 4; i++) {
        float w[3];
        quat_rotate(f->rotation, f->motors[i].position, w);
        if (height + up_of(w) < level) fpv_drone_damage_props(g_drone, i, WATER_DAMAGE_PER_S * dt);
    }
}

// --- profile --------------------------------------------------------------------------------
// One CSV row per tick while a drone flies (see the top of this file). The
// columns, in the order of the header:
//   t_ms      bridge clock since the profile started, at the tick's arrival
//   arr_ms    since the previous tick's arrival: the game's frame interval as seen here
//   game_ms   fpv_bridge_tick.dt, the game's own frame time
//   host_us   the bridge's whole handling of the tick; drone_us: fpv_drone_tick alone
//   sim_t     fpv_frame.sim_time (the newest simulation step); sim_ms: its advance since the last tick
//   lag_ms    how stale that newest step is, against the freshest it was in the last 2 s
//   step_m    how far the drawn pose moved since the last tick; exp_m: the speed times arr_ms
//   judder    step_m / exp_m (1 = smooth; 0 = a held pose; 2 = a jump), empty when slow
//   speed     m/s; view: fpv_view; flags: 1 paused, 2 overlay open, 4 armed
//   thr, roll the radio's throttle and roll as Betaflight sees them (-1..1)
//   retime_ms how far the pose was moved in time onto the game's clock (see "retime")
//   jud_g     step_m against the speed times game_ms: smoothness on the game's own clock
//   rot_jud   the drawn rotation's turn against the angular velocity times game_ms
#define PROFILE_FILE "libfpv-bridge-profile.csv"
#define PROFILE_FLAG "libfpv-bridge-profile.on"
#define PROFILE_WINDOW 512  // ticks of wall - sim_time kept for lag_ms

static struct {
    int forced;          // --profile or LIBFPV_BRIDGE_PROFILE
    FILE *f;
    uint64_t checked_ms, flushed_ms;
    double t0_us, last_us;
    int have_last;
    float last_pos[3];
    float last_vel[3];
    float last_rot[4];
    float last_angvel[3];
    double last_sim;
    double off_t[PROFILE_WINDOW], off_v[PROFILE_WINDOW];
    unsigned off_n, off_i;
} g_prof;

static int data_file_present(const char *name) {
    char path[PLAT_PATH + 64];
    data_path(name, path, sizeof path);
    return plat_file_exists(path);
}

// Opens or closes the CSV as asked (the flag file is looked for every second).
static void profile_update(double now_us_) {
    uint64_t now = plat_ms();
    if (now - g_prof.checked_ms >= 1000) {
        g_prof.checked_ms = now;
        int want = g_prof.forced || data_file_present(PROFILE_FLAG);
        if (want && !g_prof.f) {
            char path[PLAT_PATH + 64];
            data_path(PROFILE_FILE, path, sizeof path);
            g_prof.f = plat_create(path, 0);
            if (g_prof.f) {
                setvbuf(g_prof.f, NULL, _IOFBF, 1 << 16);
                fprintf(g_prof.f, "t_ms,arr_ms,game_ms,host_us,drone_us,sim_t,sim_ms,lag_ms,step_m,exp_m,judder,speed,view,flags,thr,roll,"
                               "retime_ms,jud_g,rot_jud\n");
                fflush(g_prof.f);
                g_prof.t0_us = now_us_;
                g_prof.have_last = 0;
                g_prof.off_n = g_prof.off_i = 0;
                LOGI("profile: writing libfpv-bridge-profile.csv");
            } else {
                LOGW("profile: can't write libfpv-bridge-profile.csv");
                g_prof.forced = 0;
            }
        } else if (!want && g_prof.f) {
            fclose(g_prof.f);
            g_prof.f = NULL;
            LOGI("profile: stopped");
        }
    }
    if (g_prof.f && now - g_prof.flushed_ms >= 250) {
        g_prof.flushed_ms = now;
        fflush(g_prof.f);
    }
}

// The pose's continuity starts afresh (a new drone, a respawn, a pause).
static void profile_break(void) {
    retime_reset();
    g_prof.have_last = 0;
    g_prof.off_n = g_prof.off_i = 0;
}

static void profile_tick(double arrive_us, const fpv_bridge_tick *tick, const fpv_bridge_frame *reply, double host_us,
                         double drone_us) {
    if (!g_prof.f) return;
    const fpv_frame *f = &reply->frame;
    int flying = (reply->flags & FPV_BRIDGE_FRAME_FLYING) != 0;
    if (!flying) {
        profile_break();
        return;
    }
    int paused = (tick->flags & FPV_BRIDGE_TICK_PAUSED) || (f->flags & FPV_DRONE_PAUSED);
    double t_ms = (arrive_us - g_prof.t0_us) / 1000.0;
    double arr_ms = g_prof.have_last ? (arrive_us - g_prof.last_us) / 1000.0 : 0;
    double wall_s = arrive_us / 1e6;
    // wall - sim_time over the last 2 s: its minimum is the freshest the snapshot was
    double off = wall_s - f->sim_time;
    if (paused) profile_break();
    g_prof.off_t[g_prof.off_i] = wall_s;
    g_prof.off_v[g_prof.off_i] = off;
    g_prof.off_i = (g_prof.off_i + 1) % PROFILE_WINDOW;
    if (g_prof.off_n < PROFILE_WINDOW) g_prof.off_n++;
    double mn = off;
    for (unsigned i = 0; i < g_prof.off_n; i++)
        if (wall_s - g_prof.off_t[i] <= 2.0 && g_prof.off_v[i] < mn) mn = g_prof.off_v[i];
    double lag_ms = (off - mn) * 1000.0;
    double speed = sqrt(dot3(f->velocity, f->velocity));
    char jud[32] = "", step[32] = "", exp_[32] = "", sim_ms[32] = "", jud_g[32] = "", rot_jud[32] = "";
    if (g_prof.have_last && !paused) {
        float d[3] = {f->position[0] - g_prof.last_pos[0], f->position[1] - g_prof.last_pos[1],
                      f->position[2] - g_prof.last_pos[2]};
        float v[3] = {(f->velocity[0] + g_prof.last_vel[0]) * 0.5f, (f->velocity[1] + g_prof.last_vel[1]) * 0.5f,
                      (f->velocity[2] + g_prof.last_vel[2]) * 0.5f};
        double s = sqrt(dot3(d, d));
        double e = sqrt(dot3(v, v)) * arr_ms / 1000.0;
        snprintf(step, sizeof step, "%.4f", s);
        snprintf(exp_, sizeof exp_, "%.4f", e);
        if (speed > 2.0 && e > 1e-4) snprintf(jud, sizeof jud, "%.3f", s / e);
        snprintf(sim_ms, sizeof sim_ms, "%.2f", (f->sim_time - g_prof.last_sim) * 1000.0);
        double eg = sqrt(dot3(v, v)) * tick->dt;
        if (speed > 2.0 && eg > 1e-4) snprintf(jud_g, sizeof jud_g, "%.3f", s / eg);
        float w[3] = {(f->angular_velocity[0] + g_prof.last_angvel[0]) * 0.5f,
                      (f->angular_velocity[1] + g_prof.last_angvel[1]) * 0.5f,
                      (f->angular_velocity[2] + g_prof.last_angvel[2]) * 0.5f};
        double wr = sqrt(dot3(w, w));
        double c = fabs((double)f->rotation[0] * g_prof.last_rot[0] + (double)f->rotation[1] * g_prof.last_rot[1] +
                        (double)f->rotation[2] * g_prof.last_rot[2] + (double)f->rotation[3] * g_prof.last_rot[3]);
        double ang = 2.0 * acos(c > 1.0 ? 1.0 : c);
        if (wr > 1.0 && tick->dt > 0) snprintf(rot_jud, sizeof rot_jud, "%.3f", ang / (wr * tick->dt));
    }
    unsigned flags = (paused ? 1u : 0u) | ((reply->flags & FPV_BRIDGE_FRAME_OVERLAY_OPEN) ? 2u : 0u) |
                     ((f->flags & FPV_DRONE_ARMED) ? 4u : 0u);
    fprintf(g_prof.f, "%.3f,%.3f,%.3f,%.0f,%.0f,%.4f,%s,%.3f,%s,%s,%s,%.2f,%u,%u,%.3f,%.3f,%.3f,%s,%s\n", t_ms, arr_ms,
            tick->dt * 1000.0, host_us, drone_us, f->sim_time, sim_ms, lag_ms, step, exp_, jud, speed, tick->view, flags,
            f->channels[2], f->channels[0], g_retime_shift * 1000.0, jud_g, rot_jud);
    memcpy(g_prof.last_rot, f->rotation, sizeof g_prof.last_rot);
    memcpy(g_prof.last_angvel, f->angular_velocity, sizeof g_prof.last_angvel);
    memcpy(g_prof.last_pos, f->position, sizeof g_prof.last_pos);
    memcpy(g_prof.last_vel, f->velocity, sizeof g_prof.last_vel);
    g_prof.last_sim = f->sim_time;
    g_prof.last_us = arrive_us;
    g_prof.have_last = 1;
}

// --- retime: the pose on the game's clock -------------------------------------------------
// libfpv picks the pose for the wall time of fpv_drone_tick, but the game
// shows it on its own frame clock (fpv_bridge_tick.dt). When the tick comes
// after more or less of the game's frame work, the two disagree by a few ms
// each frame: measured in one game, against its dt the pose moved 0.8x one
// frame and 1.2x the next (17 % of frames off by >15 %), a micro-stutter of
// the whole picture. So the bridge keeps a game clock (the sum of dt), locked
// slowly to wall time, and moves the frame from the wall time to that clock
// with its own velocity and angular velocity (a few ms, at most RETIME_MAX).
// libfpv-bridge-retime.off in the data folder turns it off, to compare.
#define RETIME_MAX 0.008  // s: the most the pose is moved in time
#define RETIME_LOCK 0.02  // per frame: how fast the game clock follows wall time

static struct {
    int off;
    uint64_t checked_ms;
    int valid;
    double game;    // the game's clock, s
    double offset;  // wall - game, smoothed
} g_retime;

static void retime_reset(void) {
    g_retime.valid = 0;
    g_retime_shift = 0;
}

static void quat_mul(const float a[4], const float b[4], float out[4]) {
    float r[4] = {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
                  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
                  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
    memcpy(out, r, sizeof r);
}

// The world turn by angular velocity w (rad/s, world axes) over t seconds.
static void quat_from_angvel(const float w[3], double t, float q[4]) {
    double a = sqrt((double)dot3(w, w));
    double h = a * t * 0.5;
    double s = a > 1e-9 ? sin(h) / a : t * 0.5;
    q[0] = (float)(w[0] * s);
    q[1] = (float)(w[1] * s);
    q[2] = (float)(w[2] * s);
    q[3] = (float)cos(h);
}

static void retime_camera(fpv_camera *c, const float pivot[3], const float dp[3], const float dq[4], int turn) {
    if (turn) {
        float r[3] = {c->position[0] - pivot[0], c->position[1] - pivot[1], c->position[2] - pivot[2]}, rr[3];
        quat_rotate(dq, r, rr);
        for (int i = 0; i < 3; i++) c->position[i] = pivot[i] + rr[i] + dp[i];
        float v[3];
        quat_rotate(dq, c->forward, v);
        memcpy(c->forward, v, sizeof v);
        quat_rotate(dq, c->up, v);
        memcpy(c->up, v, sizeof v);
        quat_rotate(dq, c->right, v);
        memcpy(c->right, v, sizeof v);
        quat_mul(dq, c->rotation, c->rotation);
    } else {
        for (int i = 0; i < 3; i++) c->position[i] += dp[i];
    }
}

// wall: the wall time fpv_drone_tick ran at (s). Moves `f` to the game's clock.
static void retime_frame(fpv_frame *f, double wall, float game_dt, int paused) {
    uint64_t now = plat_ms();
    if (now - g_retime.checked_ms >= 1000) {
        g_retime.checked_ms = now;
        int off = data_file_present("libfpv-bridge-retime.off");
        if (off != g_retime.off) LOGI("retime: %s", off ? "off (libfpv-bridge-retime.off)" : "on");
        g_retime.off = off;
    }
    g_retime_shift = 0;
    if (g_retime.off || paused || game_dt <= 0) {
        retime_reset();
        return;
    }
    if (!g_retime.valid) {
        g_retime.valid = 1;
        g_retime.game = wall;
        g_retime.offset = 0;
        return;
    }
    g_retime.game += game_dt;
    double e = wall - g_retime.game;
    if (fabs(e - g_retime.offset) > 0.05) {  // a hitch or a clamped dt: start the clock again here
        g_retime.game = wall - g_retime.offset;
        return;
    }
    g_retime.offset += (e - g_retime.offset) * RETIME_LOCK;
    double t = g_retime.game + g_retime.offset - wall;
    if (t > RETIME_MAX) t = RETIME_MAX;
    if (t < -RETIME_MAX) t = -RETIME_MAX;
    g_retime_shift = t;
    float dp[3] = {(float)(f->velocity[0] * t), (float)(f->velocity[1] * t), (float)(f->velocity[2] * t)};
    float dq[4];
    quat_from_angvel(f->angular_velocity, t, dq);
    float pivot[3];
    memcpy(pivot, f->position, sizeof pivot);
    for (int i = 0; i < 3; i++) f->position[i] += dp[i];
    quat_mul(dq, f->rotation, f->rotation);
    retime_camera(&f->camera, pivot, dp, dq, 1);
    retime_camera(&f->chase_camera, pivot, dp, dq, 0);
    if (f->cargo_flags)
        for (int i = 0; i < 3; i++) f->cargo_position[i] += (float)(f->cargo_velocity[i] * t);
}

// --- a tick ---------------------------------------------------------------------------------

static int handle_tick(SOCKET s, uint32_t seq, const char *body, uint32_t size, buffer *out) {
    if (size < sizeof(fpv_bridge_tick)) return 0;
    double t0 = plat_us();
    profile_update(t0);
    fpv_bridge_tick tick;
    memcpy(&tick, body, sizeof tick);
    size_t need = sizeof tick + (size_t)tick.hit_count * sizeof(fpv_bridge_ray_hit) + (size_t)tick.box_count * sizeof(fpv_bridge_box);
    if (tick.hit_count > 1000000 || tick.box_count > 1000000 || size < need) return 0;
    float up[3];
    for (int i = 0; i < 3; i++) {
        float axis[3] = {0, 0, 0};
        axis[i] = 1;
        up[i] = up_of(axis);
    }
    ray_hits_set(&g_hits, body + sizeof tick, tick.hit_count, g_hello.coords.units_per_meter, up);
    const fpv_bridge_box *boxes = (const fpv_bridge_box *)(body + sizeof tick + (size_t)tick.hit_count * sizeof(fpv_bridge_ray_hit));

    int paused = (tick.flags & FPV_BRIDGE_TICK_PAUSED) != 0;
    hold_update(paused);
    fpv_set_paused(paused || g_hold);
    input_poll();
    controls_poll();
    fpv_overlay_set_display(tick.display_width, tick.display_height, 1.0f);
    if (tick.mouse_wheel[0] != 0.0f || tick.mouse_wheel[1] != 0.0f) fpv_overlay_mouse_wheel(tick.mouse_wheel[0], tick.mouse_wheel[1]);
    fpv_set_view((fpv_view)tick.view);
    if (tick.flags & FPV_BRIDGE_TICK_OPEN_OVERLAY) fpv_overlay_set_open(1);
    apply_wind(tick.wind);
    if (tick.flags & FPV_BRIDGE_TICK_LISTENER)
        fpv_audio_set_listener(tick.listener_position, tick.listener_rotation);
    else
        fpv_audio_set_listener(NULL, NULL);

    fpv_bridge_frame reply;
    memset(&reply, 0, sizeof reply);
    reply.frame.struct_size = sizeof reply.frame;
    out->size = 0;
    buf_put(out, &reply, sizeof reply);  // filled in at the end
    uint32_t lists = 0;
    double drone_us = 0;
    if (g_drone) {
        if (g_box_count || tick.box_count) sync_boxes(boxes, tick.box_count);
        // It waits for the simulation thread (~0.6 ms measured): only on a move.
        static float last_pilot[3] = {1e30f, 0, 0};
        if (tick.flags & FPV_BRIDGE_TICK_PILOT) {
            float d[3] = {tick.pilot_position[0] - last_pilot[0], tick.pilot_position[1] - last_pilot[1],
                          tick.pilot_position[2] - last_pilot[2]};
            float units = g_hello.coords.units_per_meter > 0 ? g_hello.coords.units_per_meter : 1.0f;
            if (dot3(d, d) > 0.01f * units * units) {
                fpv_drone_set_pilot_position(g_drone, tick.pilot_position);
                memcpy(last_pilot, tick.pilot_position, sizeof last_pilot);
            }
        }
        if (tick.flags & FPV_BRIDGE_TICK_WATER) water(tick.water_level, tick.dt);
        if (tick.flags & FPV_BRIDGE_TICK_TEST_CHANNELS) fpv_input_set_channels(tick.test_channels, 10);
        if ((tick.flags & FPV_BRIDGE_TICK_TEST_DETONATE) && g_kamikaze) {
            int installed = fpv_kamikaze_is_installed();
            if (!installed) fpv_kamikaze_set_installed(1);
            fpv_result r = fpv_kamikaze_detonate(g_drone, 1);
            if (!installed) fpv_kamikaze_set_installed(0);
            LOGI("test detonation: %s", fpv_result_string(r));
        }
        double td = plat_us();
        reply.result = fpv_drone_tick(g_drone, tick.dt, &reply.frame);
        if (reply.result == FPV_OK)
            retime_frame(&reply.frame, td / 1e6, tick.dt,
                         (tick.flags & FPV_BRIDGE_TICK_PAUSED) || (reply.frame.flags & FPV_DRONE_PAUSED));
        g_last_frame = reply.frame;
        g_have_last_frame = reply.result == FPV_OK;
        drone_us = plat_us() - td;
        g_tick_time.drone_us += drone_us;
        if (g_have_last_frame) log_impacts(&reply.frame, td);
        if (g_kamikaze) {
            fpv_detonation d;
            memset(&d, 0, sizeof d);
            d.struct_size = sizeof d;
            while (fpv_kamikaze_next_detonation(&d)) {
                g_events |= FPV_BRIDGE_EVENT_DETONATION;
                memcpy(reply.detonation, d.position, sizeof reply.detonation);
                fpv_wind_add_blast(d.position, 4.0f);
                fpv_kamikaze_config c;
                fpv_kamikaze_config_defaults(&c);
                fpv_kamikaze_get_config(&c);
                g_ending.active = 1;
                g_ending.remaining = c.ending_duration;
                g_ending.then = c.ending_then;
                LOGI("detonation (cause %d) at %.1f %.1f %.1f, object %u; ending: %.1f s, then %u", (int)d.cause,
                     d.position[0], d.position[1], d.position[2], d.object_id, c.ending_duration, c.ending_then);
            }
            if (g_ending.active && !(tick.flags & FPV_BRIDGE_TICK_PAUSED)) {
                g_ending.remaining -= tick.dt;
                if (g_ending.remaining <= 0 && g_ending.then != FPV_KAMIKAZE_THEN_NOTHING) {
                    g_events |= g_ending.then == FPV_KAMIKAZE_THEN_RECALL ? FPV_BRIDGE_EVENT_ENDING_RECALL
                                                                          : FPV_BRIDGE_EVENT_ENDING_RESPAWN;
                    g_ending.active = 0;
                }
            }
        }
        // The first frames after fpv_drone_create can still show the origin.
        if (reply.result == FPV_OK) {
            if (g_first_sim_time < 0) g_first_sim_time = reply.frame.sim_time;
            if (reply.frame.sim_time - g_first_sim_time >= 0.05) reply.flags |= FPV_BRIDGE_FRAME_FLYING;
        }
        // The OSD belongs to the goggles only, not to the other views.
        if ((reply.flags & FPV_BRIDGE_FRAME_FLYING) && tick.view == FPV_VIEW_FPV && !(tick.flags & FPV_BRIDGE_TICK_OSD_IN_FEED))
            put_osd(out, &reply.frame, tick.display_width, tick.display_height, &lists);
    }
    if (tick.flags & FPV_BRIDGE_TICK_DRAW_OVERLAY) {
        const fpv_draw_data *dd = fpv_overlay_render(tick.dt);
        put_draw_data(out, dd, &lists);
    }
    uint64_t now = plat_ms();
    if (fpv_overlay_is_open()) {
        reply.flags |= FPV_BRIDGE_FRAME_OVERLAY_OPEN;
        g_overlay_open_ms = now;
    }
    if (fpv_overlay_wants_input()) reply.flags |= FPV_BRIDGE_FRAME_OVERLAY_WANTS_INPUT;
    if (g_escape_down && now - g_overlay_open_ms < 300) {
        reply.flags |= FPV_BRIDGE_FRAME_ESCAPE_HELD;
        g_overlay_open_ms = now;  // until it is released
    }
    reply.events = g_events;
    reply.keys_pressed = g_keys_pressed;
    reply.controls_pressed = g_controls_pressed;
    reply.actions_pressed = g_actions_pressed;
    g_events = g_keys_pressed = g_controls_pressed = g_actions_pressed = 0;
    // The OSD font always: a game's video feed may draw the OSD with it too.
    reply.texture_revision[FPV_TEXTURE_OSD_FONT] = texture_sync(FPV_TEXTURE_OSD_FONT);
    if (lists) {
        reply.texture_revision[FPV_TEXTURE_OVERLAY_FONT] = texture_sync(FPV_TEXTURE_OVERLAY_FONT);
        reply.texture_revision[FPV_TEXTURE_OSD_FONT_HD] = texture_sync(FPV_TEXTURE_OSD_FONT_HD);
        reply.texture_revision[FPV_BRIDGE_TEXTURE_OSD_GLYPHS] = g_glyphs.valid ? g_glyphs.revision : 0;
    }
    reply.draw_list_count = lists;
    memcpy(out->data, &reply, sizeof reply);
    if (g_drone) {
        double us = plat_us() - t0;
        profile_tick(t0, &tick, &reply, us, drone_us);
        g_tick_time.sum_us += us;
        if (us > g_tick_time.max_us) g_tick_time.max_us = us;
        if (++g_tick_time.n >= 2 && now - g_tick_time.since > 5000) {
            if (g_tick_time.since)
                LOGI("bridge tick %.0f us average (fpv_drone_tick %.0f), %.0f us max over %u frames, %u bytes",
                     g_tick_time.sum_us / g_tick_time.n, g_tick_time.drone_us / g_tick_time.n, g_tick_time.max_us,
                     g_tick_time.n, (unsigned)out->size);
            memset(&g_tick_time, 0, sizeof g_tick_time);
            g_tick_time.since = now;
        }
    }
    return send_msg(s, FPV_BRIDGE_FRAME, seq, out->data, out->size);
}

// --- other versions: the runtime's bridges --------------------------------------------------

#define RELEASES_URL "https://github.com/hammerill/libfpv/releases"

static int valid_version(const char *v) {
    int dots = 0, digits = 0;
    for (const char *c = v; *c; c++) {
        if (*c >= '0' && *c <= '9') {
            if (++digits > 4) return 0;
        } else if (*c == '.' && digits) {
            dots++;
            digits = 0;
        } else {
            return 0;
        }
    }
    return dots == 2 && digits;
}

// Starts `exe` on a free loopback port and waits until it listens. Returns
// the port, or 0 with `why`.
static uint32_t start_bridge(const char *exe, const char *dir, char *why, size_t why_size) {
    SOCKET probe = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof a;
    if (probe == INVALID_SOCKET || bind(probe, (struct sockaddr *)&a, sizeof a) != 0 ||
        getsockname(probe, (struct sockaddr *)&a, &len) != 0) {
        if (probe != INVALID_SOCKET) closesocket(probe);
        snprintf(why, why_size, "no free port for the bridge");
        return 0;
    }
    uint32_t port = ntohs(a.sin_port);
    closesocket(probe);

    return plat_start_bridge(exe, dir, port, why, why_size) ? port : 0;
}

// A hello for another libfpv version: start that version's bridge and send
// the game there, or tell the player what to install.
static int redirect(SOCKET s, uint32_t seq, const char *version) {
    char why[256];
    if (!valid_version(version)) return send_status(s, seq, FPV_ERROR_INVALID_ARGUMENT, 0, "not a libfpv version");
    if (g_once) {
        // started for a game of our own version: never pass a game on twice
        snprintf(why, sizeof why, "the runtime's bridge for libfpv %s is libfpv %s's: reinstall the libfpv runtime",
                 version, LIBFPV_VERSION_STRING);
        LOGE("%s", why);
        return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, why);
    }
#if defined(LIBFPV_DEV_RUNTIME)
    snprintf(why, sizeof why, "this is a development bridge of libfpv %s; the mod is built for %s",
             LIBFPV_VERSION_STRING, version);
    LOGE("%s", why);
    return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, why);
#else
    char dir[PLAT_PATH], exe[PLAT_PATH + 32];
    if (!plat_runtime_dir(version, dir, sizeof dir)) return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, "no runtime folder");
    snprintf(exe, sizeof exe, "%s" PLAT_BRIDGE_EXE, dir);
    if (!plat_file_exists(exe)) {
        snprintf(why, sizeof why, "this mod needs the libfpv runtime %s or newer: install it from %s", version, RELEASES_URL);
        LOGW("a game asked for libfpv %s, which isn't installed with a bridge", version);
        return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, why);
    }
    uint32_t port = start_bridge(exe, dir, why, sizeof why);
    if (!port) {
        LOGE("libfpv %s: %s", version, why);
        return send_status(s, seq, FPV_ERROR_IO, 0, why);
    }
    LOGI("a game for libfpv %s: its bridge listens on 127.0.0.1:%u", version, port);
    snprintf(why, sizeof why, "libfpv %s's bridge", version);
    return send_status(s, seq, FPV_OK, port, why);
#endif
}

// --- the session ----------------------------------------------------------------------------

static void cstr(char *s, size_t n) { s[n - 1] = 0; }

static int g_profile_at_start;  // asked for before the first session: the server logs its timing

// Checks the game's hello and starts libfpv for it. On failure, `why` is for the player.
static fpv_result session_start(const char *body, uint32_t size, char *why, size_t why_size) {
    const fpv_bridge_hello *h = (const fpv_bridge_hello *)body;
    const uint32_t mine[FPV_BRIDGE_SIZE_COUNT] = {
        sizeof(fpv_bridge_hello), sizeof(fpv_bridge_tick), sizeof(fpv_bridge_frame), sizeof(fpv_frame),
        sizeof(fpv_bridge_box), sizeof(fpv_bridge_ray_hit), sizeof(fpv_bridge_rect), sizeof(fpv_bridge_draw_cmd)};
    uint32_t theirs[FPV_BRIDGE_SIZE_COUNT];
    memcpy(theirs, h->sizes, sizeof theirs);
    if (size != sizeof(fpv_bridge_hello) || memcmp(theirs, mine, sizeof mine) != 0) {
        snprintf(why, why_size, "the mod's libfpv %s types don't match this bridge's (another build of libfpv?)",
                 LIBFPV_VERSION_STRING);
        LOGE("%s: sizes %u/%u %u/%u %u/%u %u/%u (theirs/mine...)", why, theirs[0], mine[0], theirs[1], mine[1],
             theirs[2], mine[2], theirs[3], mine[3]);
        return FPV_ERROR_INVALID_ARGUMENT;
    }
    memcpy(&g_hello, body, sizeof g_hello);
    fpv_bridge_hello *g = &g_hello;
    cstr(g->host_title, sizeof g->host_title);
    cstr(g->host_name, sizeof g->host_name);
    cstr(g->host_build, sizeof g->host_build);
    cstr(g->host_url, sizeof g->host_url);
    cstr(g->texture_dir, sizeof g->texture_dir);
    if (g->material_count > FPV_BRIDGE_MAX_MATERIALS) g->material_count = FPV_BRIDGE_MAX_MATERIALS;
    if (g->control_count > FPV_BRIDGE_MAX_CONTROLS) g->control_count = FPV_BRIDGE_MAX_CONTROLS;
    if (g->action_count > FPV_BRIDGE_MAX_ACTIONS) g->action_count = FPV_BRIDGE_MAX_ACTIONS;
    if (g->key_count > FPV_BRIDGE_MAX_KEYS) g->key_count = FPV_BRIDGE_MAX_KEYS;
    for (uint32_t i = 0; i < FPV_BRIDGE_MAX_CONTROLS; i++) {
        cstr(g->controls[i].name, sizeof g->controls[i].name);
        cstr(g->controls[i].label, sizeof g->controls[i].label);
    }
    for (uint32_t i = 0; i < FPV_BRIDGE_MAX_ACTIONS; i++) cstr(g->actions[i], sizeof g->actions[i]);
    if (g->object_material > 255) g->object_material = 0;
    if (g->coords.up > FPV_AXIS_NEG_Z) g->coords.up = FPV_AXIS_POS_Y;

    g_tex_dir[0] = 0;
    if (g->texture_dir[0] && !plat_texture_dir(g->texture_dir, g_tex_dir, sizeof g_tex_dir, why, why_size))
        return FPV_ERROR_INVALID_ARGUMENT;

    const uint32_t passed = FPV_INIT_NO_LENS_DISTORTION | FPV_INIT_VIDEO_FEED | FPV_INIT_KAMIKAZE | FPV_INIT_KAMIKAZE_PROMOTE;
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = g_data_dir;
    cfg.coords = g->coords;
    cfg.log = fpv_log_cb;
    cfg.log_level = FPV_LOG_INFO;
    cfg.flags = g->init_flags & passed;
    cfg.host_title = g->host_title;
    cfg.host_name = g->host_name;
    cfg.host_build = g->host_build;
    cfg.host_url = g->host_url;
    if (g_profile_at_start) plat_setenv("LIBFPV_PROFILE", "1");
    fpv_result r = fpv_global_init(&cfg);
    if (r != FPV_OK) {
        log_fpv_error("fpv_global_init", r);
        snprintf(why, why_size, "%s", fpv_last_error());
        return r;
    }
    g_session = 1;
    g_kamikaze = (cfg.flags & FPV_INIT_KAMIKAZE) != 0;
    fpv_world_set_raycast_callback(raycast, NULL);
    fpv_audio_set_impact_sound((g->options & FPV_BRIDGE_IMPACT_SOUND) ? 1 : 0);
    for (uint32_t i = 0; i < g->material_count; i++)
        if (g->materials[i].id <= 255) fpv_material_set((uint8_t)g->materials[i].id, &g->materials[i].material);
    controls_init();
    plat_input_open();
    if (g_kamikaze && g->kamikaze_view_mask && g->kamikaze_then_mask)
        fpv_kamikaze_set_ending_support(g->kamikaze_view_mask, g->kamikaze_then_mask, g->kamikaze_default_view,
                                        g->kamikaze_default_then);
    g_tex_session = (uint32_t)(time(NULL) % 1000000) * 1000 + 1;
    // what a previous run left (files the game still holds stay)
    if (g_tex_dir[0]) plat_delete_textures(g_tex_dir);
    memset(g_tex_written, 0, sizeof g_tex_written);
    g_glyphs.valid = 0;
    memset(g_key_state, -1, sizeof g_key_state);
    g_keys_pressed = g_controls_pressed = g_actions_pressed = g_events = 0;
    LOGI("game: %s (%s, %s), pid %lu%s, textures %s", g->host_title[0] ? g->host_title : g->host_name, g->host_build,
         g->host_url, g_game_pid, g_kamikaze ? ", kamikaze" : "", g->texture_dir[0] ? g->texture_dir : "none");
    return FPV_OK;
}

static void session_end(void) {
    if (!g_session) return;
    drone_delete();
    clear_meshes();
    input_release_all();
    fpv_overlay_set_open(0);
    fpv_global_terminate();
    g_session = 0;
    g_kamikaze = 0;
    memset(&g_hello, 0, sizeof g_hello);
}

// One game's connection, until it closes. Returns 1 if a session ran.
static int serve(SOCKET s) {
    buffer body = {0}, out = {0};
    fpv_bridge_header h;
    int served = 0;
    g_game_pid = plat_peer_pid(s);
    while (recv_all(s, &h, sizeof h)) {
        if (h.magic != FPV_BRIDGE_MAGIC || h.size > (256u << 20)) {
            LOGE("not a libfpv bridge message (magic %08x): closing", h.magic);
            break;
        }
        if (h.size > body.cap) {
            char *d = (char *)realloc(body.data, h.size);
            if (!d) break;
            body.data = d;
            body.cap = h.size;
        }
        if (h.size) plat_ack_now(s);
        if (h.size && !recv_all(s, body.data, h.size)) break;
        int ok = 1;
        if (h.type == FPV_BRIDGE_HELLO) {
            if (g_session || h.size < 16 + 4 * FPV_BRIDGE_SIZE_COUNT) {
                send_status(s, h.seq, FPV_ERROR_INVALID_ARGUMENT, 0, "bad hello");
                break;
            }
            char version[16];
            memcpy(version, body.data, sizeof version);
            version[sizeof version - 1] = 0;
            if (strcmp(version, LIBFPV_VERSION_STRING) != 0) {
                redirect(s, h.seq, version);
                break;  // the game says hello again where it was sent
            }
            char why[256] = "";
            fpv_result r = session_start(body.data, h.size, why, sizeof why);
            ok = send_status(s, h.seq, r, 0, r == FPV_OK ? LIBFPV_VERSION_STRING : why);
            if (r != FPV_OK) break;
            served = 1;
        } else if (!g_session) {
            LOGE("message %u before the hello: closing", h.type);
            break;
        } else {
            switch (h.type) {
            case FPV_BRIDGE_START: {
                fpv_bridge_start st;
                fpv_result r = FPV_ERROR_INVALID_ARGUMENT;
                if (h.size >= sizeof st) {
                    memcpy(&st, body.data, sizeof st);
                    r = drone_start(&st);
                }
                ok = send_status(s, h.seq, r, 0, r == FPV_OK ? "" : fpv_last_error());
                break;
            }
            case FPV_BRIDGE_RESPAWN: {
                fpv_bridge_start st;
                fpv_result r = FPV_ERROR_INVALID_ARGUMENT;
                if (h.size >= sizeof st) {
                    memcpy(&st, body.data, sizeof st);
                    r = drone_respawn(&st);
                }
                ok = send_status(s, h.seq, r, 0, r == FPV_OK ? "" : fpv_last_error());
                break;
            }
            case FPV_BRIDGE_STOP:
                drone_delete();
                ok = send_status(s, h.seq, FPV_OK, 0, "");
                break;
            case FPV_BRIDGE_TICK:
                ok = handle_tick(s, h.seq, body.data, h.size, &out);
                break;
            case FPV_BRIDGE_MESH: {
                fpv_result r = add_mesh(body.data, h.size);
                ok = send_status(s, h.seq, r, 0, r == FPV_OK ? "" : "bad mesh");
                break;
            }
            default:
                LOGW("unknown message type %u", h.type);
                ok = send_status(s, h.seq, FPV_ERROR_INVALID_ARGUMENT, 0, "unknown message");
            }
        }
        if (!ok) break;
    }
    free(body.data);
    free(out.data);
    session_end();
    return served;
}

// --- main ---------------------------------------------------------------------------

static void fatal_box(int quiet, const char *fmt, ...) {
    char text[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    LOGE("%s", text);
    if (!quiet) plat_error_box(text);
}

int main(int argc, char **argv) {
    plat_init();
    int port = FPV_BRIDGE_PORT, once = 0;
    const char *data_dir = NULL;
    unsigned long long ready_event = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--port") && i + 1 < argc)
            port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--data-dir") && i + 1 < argc)
            data_dir = argv[++i];
        else if (!strcmp(argv[i], "--profile"))
            g_prof.forced = 1;
        else if (!strcmp(argv[i], "--once"))
            once = g_once = 1;
        else if (!strcmp(argv[i], "--ready-event") && i + 1 < argc)
            ready_event = strtoull(argv[++i], NULL, 10);
        else {
            printf("usage: libfpv-bridge [--port N] [--data-dir PATH] [--profile] [--once]\n");
            return 2;
        }
    }

    char shared[1024];
    if (!data_dir) {
        if (fpv_shared_data_dir(shared, sizeof shared) != FPV_OK) {
            fatal_box(once, "No data folder for libfpv: pass --data-dir.");
            return 1;
        }
        data_dir = shared;
    }
    if (!plat_path_ok(data_dir)) {
        fatal_box(once, "Bad data folder: %s", data_dir);
        return 1;
    }
    size_t dn = strlen(data_dir);
    snprintf(g_data_dir, sizeof g_data_dir, "%s%s", data_dir,
             dn && (data_dir[dn - 1] == PLAT_SEP[0] || data_dir[dn - 1] == '/') ? "" : PLAT_SEP);
    plat_mkdir(g_data_dir);
    log_start();
    {
        const char *e = getenv("LIBFPV_BRIDGE_PROFILE");
        if (e && (*e == '1' || *e == 't')) g_prof.forced = 1;
    }
    g_profile_at_start = g_prof.forced || data_file_present(PROFILE_FLAG);
    if (g_profile_at_start) LOGI("profile: on (libfpv-server logs \"sim timing\" every 5 s)");
    memset(g_key_state, -1, sizeof g_key_state);

    SOCKET ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    plat_not_inherited(ls);
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    plat_listen_options(ls);
    if (bind(ls, (struct sockaddr *)&addr, sizeof addr) != 0 || listen(ls, 4) != 0) {
        if (port == FPV_BRIDGE_PORT)
            fatal_box(once, "The libfpv bridge is already running (127.0.0.1:%d is taken).", port);
        else
            fatal_box(once, "Can't listen on 127.0.0.1:%d.", port);
        return 1;
    }
    {
        // Only once the port is ours: a second copy started by mistake
        // must not empty the running one's log.
        char path[PLAT_PATH + 64];
        data_path("libfpv-bridge-" LIBFPV_VERSION_STRING ".log", path, sizeof path);
        plat_log_lock();
        g_log_file = plat_create(path, 0);
        plat_log_unlock();
    }
    if (ready_event) plat_signal_ready(ready_event);
    if (!once) plat_title("libfpv bridge " LIBFPV_VERSION_STRING);
    LOGI("libfpv bridge %s (" PLAT_LIBRARY " %s), data in %s", LIBFPV_VERSION_STRING, fpv_version_string(), data_dir);
    LOGI("waiting for a game on 127.0.0.1:%d%s", port,
         once ? " (once)" : ". Leave this window open while you play; close it to stop the bridge.");
    for (;;) {
        if (once) {
            // A bridge started for one game: gone if that game never comes.
            fd_set rd;
            FD_ZERO(&rd);
            FD_SET(ls, &rd);
            struct timeval tv = {30, 0};
            if (select((int)ls + 1, &rd, NULL, NULL, &tv) <= 0) {
                LOGW("no game connected within 30 s: exiting");
                return 0;
            }
        }
        SOCKET s = accept(ls, NULL, NULL);
        if (s == INVALID_SOCKET) continue;
        plat_not_inherited(s);
        int nodelay = 1;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&nodelay, sizeof nodelay);
        int served = serve(s);
        closesocket(s);
        if (served) LOGI("game disconnected%s", once ? ": exiting" : ", waiting again");
        if (once && served) return 0;
    }
}
