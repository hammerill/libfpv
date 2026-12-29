/* libfpv bridge - the wire protocol of libfpv-bridge(.exe).
 *
 * For games whose mods can't load native code but can open a TCP socket
 * (a sandboxed scripting language, LuaJIT's FFI with ffi.load disabled):
 * libfpv-bridge, part of the libfpv runtime (Windows and Linux), runs libfpv for the game
 * and serves it over 127.0.0.1:FPV_BRIDGE_PORT (docs/INTEGRATION.md, "Games
 * that can't load native code: the bridge"). The player starts it from the
 * Start menu (Linux: the applications menu); the game connects by itself.
 *
 * Every message is an fpv_bridge_header followed by `size` bytes of body.
 * All structs are plain C, little endian, natural alignment (the same on
 * Windows x64 and Linux x86_64), with no pointers, so a game's scripting language reads them
 * with types only (tools/bridge/gen_luajit_cdef.py writes them out for
 * LuaJIT's ffi.cdef). Keep this file free of functions and of macros a
 * game needs: constants are enums.
 *
 * One request, one reply. The game drives everything, once per rendered
 * frame:
 *   game -> bridge  FPV_BRIDGE_HELLO    fpv_bridge_hello. Reply FPV_BRIDGE_STATUS.
 *                                       First, and once per connection.
 *   game -> bridge  FPV_BRIDGE_TICK     fpv_bridge_tick, fpv_bridge_ray_hit[hit_count],
 *                                       fpv_bridge_box[box_count]. Reply FPV_BRIDGE_FRAME:
 *                                       fpv_bridge_frame, then draw_list_count times
 *                                       fpv_bridge_draw_list, fpv_bridge_rect[],
 *                                       fpv_draw_vertex[], fpv_bridge_draw_cmd[]
 *   game -> bridge  FPV_BRIDGE_START / _RESPAWN / _STOP / _MESH, as below
 *
 * Versions. The structs that go as their bytes (fpv_frame above all) change
 * between libfpv versions, so a game talks to the bridge of exactly the
 * libfpv version its types came from. The runtime holds one per version.
 * The game always connects to FPV_BRIDGE_PORT and names its version in the
 * hello. A bridge of another version starts that version's bridge from the
 * runtime and replies with its port (fpv_bridge_status.redirect_port): the
 * game closes the connection and says hello again there. So the parts the
 * redirect reads never change: fpv_bridge_header, the head of
 * fpv_bridge_hello (up to and including `sizes`), fpv_bridge_status and
 * the values of FPV_BRIDGE_MAGIC, FPV_BRIDGE_PORT, FPV_BRIDGE_HELLO and
 * FPV_BRIDGE_STATUS. Everything else may change with any libfpv version.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef LIBFPV_BRIDGE_H
#define LIBFPV_BRIDGE_H

#include <stdint.h>

#include "libfpv.h"

enum fpv_bridge_constants {
    FPV_BRIDGE_MAGIC = 0x5242464C, /* "LFBR" (frozen) */
    FPV_BRIDGE_PORT = 47610,       /* on 127.0.0.1 (frozen) */
    FPV_BRIDGE_MAX_CONTROLS = 8,
    FPV_BRIDGE_MAX_ACTIONS = 8,
    FPV_BRIDGE_MAX_KEYS = 8,
    FPV_BRIDGE_MAX_MATERIALS = 8,
    /* The OSD as glyphs on a texture of the bridge's own
     * (FPV_BRIDGE_OSD_GLYPHS), after libfpv's FPV_TEXTURE_* ids. */
    FPV_BRIDGE_TEXTURE_OSD_GLYPHS = 4,
    FPV_BRIDGE_TEXTURE_COUNT = 5,
    /* fpv_bridge_hello.sizes[]: what the game's types measure, checked
     * against the bridge's own so a mismatch is refused, not misread. */
    FPV_BRIDGE_SIZE_HELLO = 0,
    FPV_BRIDGE_SIZE_TICK = 1,
    FPV_BRIDGE_SIZE_FRAME = 2,       /* fpv_bridge_frame */
    FPV_BRIDGE_SIZE_FPV_FRAME = 3,   /* fpv_frame */
    FPV_BRIDGE_SIZE_BOX = 4,
    FPV_BRIDGE_SIZE_RAY_HIT = 5,
    FPV_BRIDGE_SIZE_RECT = 6,
    FPV_BRIDGE_SIZE_DRAW_CMD = 7,
    FPV_BRIDGE_SIZE_COUNT = 8
};

enum fpv_bridge_type {
    FPV_BRIDGE_HELLO = 1,    /* fpv_bridge_hello. Reply FPV_BRIDGE_STATUS. (frozen) */
    /* fpv_bridge_start: create the drone. Reply FPV_BRIDGE_STATUS. Before it (and
     * before a RESPAWN), send a tick with the ray hits around the new spot: without
     * ground there the drone is held still for a few ticks, then let go. */
    FPV_BRIDGE_START = 2,
    FPV_BRIDGE_STOP = 3,     /* no body: delete the drone. Reply FPV_BRIDGE_STATUS. */
    FPV_BRIDGE_TICK = 4,     /* see above. Reply FPV_BRIDGE_FRAME. */
    FPV_BRIDGE_RESPAWN = 5,  /* fpv_bridge_start: repair, then reset there. Reply FPV_BRIDGE_STATUS. */
    FPV_BRIDGE_MESH = 6,     /* fpv_bridge_mesh, float[3 * vertex_count], uint32_t[3 * triangle_count].
                              * Reply FPV_BRIDGE_STATUS. */
    FPV_BRIDGE_STATUS = 100, /* (frozen) */
    FPV_BRIDGE_FRAME = 101
};

/* (frozen) */
typedef struct fpv_bridge_header {
    uint32_t magic;     /* FPV_BRIDGE_MAGIC */
    uint32_t size;      /* bytes of body after this header */
    uint16_t type;      /* fpv_bridge_type */
    uint16_t reserved;  /* 0 */
    uint32_t seq;       /* the game's; echoed in the reply */
} fpv_bridge_header;

/* (frozen) The reply to everything but a tick. */
typedef struct fpv_bridge_status {
    int32_t result;          /* fpv_result */
    /* Non-zero: this bridge is another libfpv version's. It started the
     * bridge of the hello's version on this port (127.0.0.1): close this
     * connection and say hello there. */
    uint32_t redirect_port;
    /* The libfpv version on success, otherwise why not, meant for the
     * player as it is ("this mod needs the libfpv runtime 1.14.0 ..."). */
    char message[256];
} fpv_bridge_status;

enum fpv_bridge_options {
    /* Send every axis-aligned one-colour quad of the draw lists as an
     * fpv_bridge_rect, the rest as triangles (for a game whose 2D drawing
     * costs a call per primitive). Without it, everything is triangles. */
    FPV_BRIDGE_RECTS = 1u << 0,
    /* Draw the analog OSD as one rect per character on
     * FPV_BRIDGE_TEXTURE_OSD_GLYPHS, each glyph scaled (nearest) to its cell
     * on screen, so it stays crisp whatever the game's sampler. Needs
     * FPV_BRIDGE_RECTS. Without it (and for an HD canvas), the OSD is
     * fpv_osd_draw_data's. */
    FPV_BRIDGE_OSD_GLYPHS = 1u << 1,
    /* Write power-of-two texture widths one column wider (u scaled to
     * match): some games load power-of-two textures at a lower resolution
     * at low texture quality, other sizes as they are. */
    FPV_BRIDGE_PAD_POW2 = 1u << 2,
    /* libfpv knocks for the drone's impacts (fpv_audio_set_impact_sound):
     * for a game whose own collision sounds don't fit a drone of a few hundred grams. */
    FPV_BRIDGE_IMPACT_SOUND = 1u << 3
};

/* A material slot (fpv_material_set). */
typedef struct fpv_bridge_material {
    uint32_t id;  /* 0..255; 0 is every surface the game doesn't name */
    fpv_material material;
} fpv_bridge_material;

/* One of the game's controls (fpv_controls_set): bindable to a key, a
 * gamepad button or a radio switch in the overlay. Presses come back in
 * fpv_bridge_frame.controls_pressed, bit = index in hello.controls. */
typedef struct fpv_bridge_control {
    char name[48];    /* stable, prefixed with the game: "mygame.respawn" */
    char label[96];
    uint32_t kind;    /* fpv_control_kind */
    int32_t key;      /* fpv_key or an uppercase ASCII letter/digit, 0 = none */
    int32_t gamepad_button;
} fpv_bridge_control;

typedef struct fpv_bridge_hello {
    /* --- frozen: what a bridge of another version reads --- */
    char libfpv_version[16];  /* LIBFPV_VERSION_STRING the game's types are from */
    uint32_t sizes[8];        /* FPV_BRIDGE_SIZE_*: sizeof of the game's types */
    /* --- this version's --- */
    /* fpv_global_config's, for the overlay's About tab and the recordings */
    char host_title[128];
    char host_name[64];
    char host_build[128];
    char host_url[256];
    fpv_coord_system coords;
    /* fpv_init_flags: FPV_INIT_NO_LENS_DISTORTION, FPV_INIT_VIDEO_FEED,
     * FPV_INIT_KAMIKAZE and FPV_INIT_KAMIKAZE_PROMOTE are passed on; the
     * others are the bridge's. */
    uint32_t init_flags;
    uint32_t options;         /* fpv_bridge_options */
    /* Where to write libfpv's textures as PNGs, UTF-8, with a trailing
     * separator; its last folder must be named "libfpv". The bridge
     * creates it (and its parent) if missing, deletes the tex*.png files
     * an earlier run left and writes only tex<id>_<revision>.png there:
     * <texture_dir>tex<id>_<revision>.png, the revision in
     * fpv_bridge_frame.texture_revision[id]. Empty: no textures. */
    char texture_dir[512];
    /* The weather's wind is never quite still: a game wind slower than this
     * (m/s) is raised to it, a still one becomes a light breeze. 0 = as sent. */
    float wind_floor;
    uint32_t material_count;
    fpv_bridge_material materials[8];
    uint32_t object_material;  /* the material of the game's boxes and meshes */
    uint32_t control_count;
    fpv_bridge_control controls[8];
    /* Buttons on the overlay's Fly tab (fpv_overlay_set_action). Presses
     * come back in fpv_bridge_frame.actions_pressed, bit = index. */
    uint32_t action_count;
    char actions[8][96];
    /* libfpv's standard keys the game handles itself (fpv_key: F7, 'F'...).
     * Presses while the overlay doesn't want input come back in
     * fpv_bridge_frame.keys_pressed, bit = index. */
    uint32_t key_count;
    int32_t keys[8];
    /* With FPV_INIT_KAMIKAZE: fpv_kamikaze_set_ending_support's arguments.
     * The bridge times the ending with the ticks' dt (FPV_BRIDGE_EVENT_ENDING_*). */
    uint32_t kamikaze_view_mask;
    uint32_t kamikaze_then_mask;
    uint32_t kamikaze_default_view;
    uint32_t kamikaze_default_then;
} fpv_bridge_hello;

typedef struct fpv_bridge_start {
    float position[3];  /* the game's coordinates (hello.coords) */
    float rotation[4];
    float pilot_position[3];  /* all zero on a respawn: the pilot stays */
} fpv_bridge_start;

enum fpv_bridge_tick_flags {
    /* The game's menu is open: pause the drone. */
    FPV_BRIDGE_TICK_PAUSED = 1u << 0,
    /* Draw the overlay this frame. */
    FPV_BRIDGE_TICK_DRAW_OVERLAY = 1u << 1,
    /* pilot_position is valid: move the pilot there. */
    FPV_BRIDGE_TICK_PILOT = 1u << 2,
    /* listener_* is valid (a view from the pilot's side): hear the drone
     * from the game's camera. Clear: from the pilot's head. */
    FPV_BRIDGE_TICK_LISTENER = 1u << 3,
    /* test_channels fly the drone (fpv_input_set_channels): scripted tests. */
    FPV_BRIDGE_TICK_TEST_CHANNELS = 1u << 4,
    /* Open the overlay, as its key does. */
    FPV_BRIDGE_TICK_OPEN_OVERLAY = 1u << 5,
    /* Test, with FPV_INIT_KAMIKAZE: detonate now. */
    FPV_BRIDGE_TICK_TEST_DETONATE = 1u << 6,
    /* The game drew the OSD into its video feed itself last frame: send no
     * OSD draw list. */
    FPV_BRIDGE_TICK_OSD_IN_FEED = 1u << 7,
    /* water_level is valid: there is water under or around the drone. The
     * bridge lets the drone in, holds it back with drag and wears away each
     * prop under the surface. */
    FPV_BRIDGE_TICK_WATER = 1u << 8
};

/* What the game's own raycasts around the drone found this frame; libfpv's
 * rays are answered from it. Two kinds of entries, 256 at most together:
 *   - a surface: the point a ray hit, and the normal there;
 *   - a free path, two entries in a row with a zero normal: where a ray
 *     started, and where it hit or ended.
 * Send the path of every ray, hit or not: a hit beside a window stands for the
 * wall around it, and only the paths through the window say it is open. Put
 * one cast this frame from the drone last. Without any path, every hit is a
 * disc of 1.5 m around its point, which closes smaller gaps. */
typedef struct fpv_bridge_ray_hit {
    float point[3];
    float normal[3];
} fpv_bridge_ray_hit;

/* A moving object's collision triangles, in its own frame. The bridge keeps
 * them by `id` and `revision` until the game disconnects; a newer revision
 * replaces them. */
typedef struct fpv_bridge_mesh {
    uint32_t id;           /* the game's object id */
    uint32_t revision;     /* non-zero, new for every mesh of this id */
    uint32_t vertex_count;
    uint32_t triangle_count;
} fpv_bridge_mesh;

/* A moving object (a vehicle), collided as a libfpv surface object. With
 * `mesh` 0 an oriented box; otherwise the FPV_BRIDGE_MESH of that id and
 * revision, placed at `center` and `rotation` (half_extents unused). An
 * object missing from a tick is removed. */
typedef struct fpv_bridge_box {
    uint32_t id;
    float center[3];
    float half_extents[3];
    float rotation[4];
    uint32_t mesh;
} fpv_bridge_box;

typedef struct fpv_bridge_tick {
    float dt;              /* real seconds since the previous frame */
    float display_width;   /* the game's viewport, pixels */
    float display_height;
    uint32_t flags;        /* fpv_bridge_tick_flags */
    uint32_t hit_count;
    uint32_t box_count;
    uint32_t view;         /* fpv_view the game shows */
    float wind[3];         /* the weather's wind, m/s */
    float water_level;     /* FPV_BRIDGE_TICK_WATER */
    float pilot_position[3];
    float listener_position[3];
    float listener_rotation[4];
    float test_channels[10];  /* AETR, AUX1 arm, AUX2 angle, AUX3..AUX6 */
    /* The mouse wheel's turn since the previous tick, in notches (x right,
     * y away from the player), as the game's window received it: the bridge
     * can't read the wheel itself. 0 when the game doesn't pass it. */
    float mouse_wheel[2];
} fpv_bridge_tick;

enum fpv_bridge_frame_flags {
    FPV_BRIDGE_FRAME_FLYING = 1u << 0,  /* a drone exists and `frame` is valid */
    FPV_BRIDGE_FRAME_OVERLAY_OPEN = 1u << 1,
    FPV_BRIDGE_FRAME_OVERLAY_WANTS_INPUT = 1u << 2,
    /* Esc is held, or was within the last 0.3 s while the overlay was
     * open: the press that closed the overlay must not open the game's menu. */
    FPV_BRIDGE_FRAME_ESCAPE_HELD = 1u << 3
};

enum fpv_bridge_events {
    /* FPV_INIT_KAMIKAZE: the warhead went off at fpv_bridge_frame.detonation. */
    FPV_BRIDGE_EVENT_DETONATION = 1u << 0,
    /* The ending after a detonation is over: respawn the drone, or end the
     * flight (the player's choice in the overlay). */
    FPV_BRIDGE_EVENT_ENDING_RESPAWN = 1u << 1,
    FPV_BRIDGE_EVENT_ENDING_RECALL = 1u << 2
};

typedef struct fpv_bridge_frame {
    int32_t result;          /* fpv_result of fpv_drone_tick */
    uint32_t flags;          /* fpv_bridge_frame_flags */
    /* Revisions of the textures, by id (FPV_TEXTURE_*, FPV_BRIDGE_TEXTURE_*):
     * hello.texture_dir + "tex<id>_<revision>.png". 0 = none. */
    uint32_t texture_revision[5];
    uint32_t draw_list_count;  /* the OSD's first, then the overlay's */
    /* Since the previous frame: */
    uint32_t events;           /* fpv_bridge_events */
    uint32_t keys_pressed;     /* bit i: hello.keys[i] */
    uint32_t controls_pressed; /* bit i: hello.controls[i] */
    uint32_t actions_pressed;  /* bit i: hello.actions[i] */
    float detonation[3];
    fpv_frame frame;
} fpv_bridge_frame;

typedef struct fpv_bridge_draw_list {
    uint32_t rect_count;
    uint32_t vertex_count;   /* triangles: 3 per triangle, no indices */
    uint32_t command_count;
} fpv_bridge_draw_list;

typedef struct fpv_bridge_rect {
    float a[2], b[2];        /* top left, bottom right, pixels */
    float uv_a[2], uv_b[2];
    uint32_t color;          /* as fpv_draw_vertex.color */
} fpv_bridge_rect;

/* Rects or triangles, never both: drawing the commands in order keeps
 * libfpv's order. */
typedef struct fpv_bridge_draw_cmd {
    float clip_rect[4];      /* x0, y0, x1, y1 */
    uint32_t texture_id;     /* FPV_TEXTURE_* or FPV_BRIDGE_TEXTURE_* */
    uint32_t rect_offset;    /* into this list's rects */
    uint32_t rect_count;
    uint32_t vertex_offset;  /* into this list's vertices */
    uint32_t vertex_count;
} fpv_bridge_draw_cmd;

#endif
