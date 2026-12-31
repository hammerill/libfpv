/*
 * libfpv - drop-in Betaflight-flown FPV quadcopter for any game.
 *
 * Copyright (C) 2026 libfpv contributors
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 *
 * libfpv embeds Betaflight (via SimITL), so a default build, one library
 * holding all of it, is GPL-3.0: any mod or program that links it must be
 * distributed under GPL-3.0 compatible terms. Split builds
 * (LIBFPV_SPLIT_PROCESS) run Betaflight in libfpv-server instead, and the
 * library itself is then under MIT as well (docs/PUBLISHING.md#licensing).
 *
 * Every build carries the kamikaze feature (a warhead with bomb arm and
 * explode switches), hidden and off unless the game passes
 * FPV_INIT_KAMIKAZE. See the "Kamikaze" section below and
 * docs/INTEGRATION.md#kamikaze.
 *
 * ---------------------------------------------------------------------------
 * Integration in five calls (see docs/INTEGRATION.md for the full guide):
 *
 *   fpv_global_config cfg;
 *   fpv_global_config_defaults(&cfg);
 *   cfg.data_dir = "<writable folder>";
 *   cfg.coords   = fpv_coords_preset(FPV_COORDS_Y_UP_RIGHT_HANDED, 1.0f);
 *   fpv_global_init(&cfg);                               // once
 *   fpv_static_surfaces_load(&level_mesh, 1);             // world collision
 *   fpv_drone* d; fpv_drone_create(NULL, &d);              // spawn
 *   every frame:  fpv_drone_tick(d, frame_dt, &frame);     // pose, camera, OSD
 *                 place the game camera at frame.camera, draw the drone at
 *                 frame.pose, draw fpv_osd_draw_data() and fpv_overlay_render()
 *   fpv_global_terminate();                                // on unload / exit
 *
 * Threading: every function is thread-safe (serialised internally) unless
 * stated otherwise. libfpv runs its own simulation thread, so flight and
 * radio input keep their own rate whatever the game's frame rate.
 * Web builds (Emscripten) have no thread: the same 1 kHz loop runs inside
 * fpv_drone_tick() and fpv_overlay_render(), so call them every frame from
 * the browser's main thread (docs/WEB.md).
 * Callbacks are always invoked on the thread that called into libfpv
 * (never on the simulation thread) unless stated otherwise.
 *
 * Memory: every pointer returned by libfpv is owned by libfpv. Pointers in
 * returned structs stay valid until the next call of the same function,
 * except strings returned through `char**`, which must be released with
 * fpv_free().
 *
 * Structs passed in or out carry `struct_size`. Set it to sizeof(the struct)
 * (the *_defaults() helpers do this) so newer libfpv versions stay ABI
 * compatible with mods built against older headers.
 * ---------------------------------------------------------------------------
 */
#ifndef LIBFPV_H
#define LIBFPV_H

#include <stddef.h>
#include <stdint.h>

/* The one place the version is set: CMakeLists.txt reads these three. */
#define LIBFPV_VERSION_MAJOR 1
#define LIBFPV_VERSION_MINOR 15
#define LIBFPV_VERSION_PATCH 4
#define LIBFPV_STRINGIFY_(x) #x
#define LIBFPV_STRINGIFY(x) LIBFPV_STRINGIFY_(x)
#define LIBFPV_VERSION_STRING                                                  \
    LIBFPV_STRINGIFY(LIBFPV_VERSION_MAJOR) "." LIBFPV_STRINGIFY(              \
        LIBFPV_VERSION_MINOR) "." LIBFPV_STRINGIFY(LIBFPV_VERSION_PATCH)
/* Bumped on any incompatible ABI change. Compare with fpv_abi_version(). */
#define LIBFPV_ABI_VERSION 1

#if defined(_WIN32)
#  if defined(LIBFPV_BUILD)
#    define FPV_API __declspec(dllexport)
#  elif defined(LIBFPV_STATIC)
#    define FPV_API
#  else
#    define FPV_API __declspec(dllimport)
#  endif
#elif defined(__GNUC__) && __GNUC__ >= 4
#  define FPV_API __attribute__((visibility("default")))
#else
#  define FPV_API
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ===========================================================================
 * Versions, results, memory
 * ======================================================================== */

typedef enum fpv_result {
    FPV_OK = 0,
    FPV_ERROR_INVALID_ARGUMENT = -1,
    FPV_ERROR_NOT_INITIALIZED = -2,
    FPV_ERROR_ALREADY_INITIALIZED = -3,
    /* Only one drone can exist per process (Betaflight is a singleton). */
    FPV_ERROR_DRONE_EXISTS = -4,
    FPV_ERROR_NOT_FOUND = -5,
    FPV_ERROR_IO = -6,
    /* The Betaflight CLI is in use by the Configurator; retry later. */
    FPV_ERROR_BUSY = -7,
    FPV_ERROR_ABI_MISMATCH = -8,
    FPV_ERROR_PARSE = -9,
    FPV_ERROR_TIMEOUT = -10,
    FPV_ERROR_INTERNAL = -11,
    /* The game did not ask for the feature (FPV_INIT_KAMIKAZE). */
    FPV_ERROR_NOT_ENABLED = -12
} fpv_result;

FPV_API uint32_t fpv_abi_version(void);
FPV_API const char *fpv_version_string(void);
/* Name of a result code, e.g. "FPV_ERROR_DRONE_EXISTS". */
FPV_API const char *fpv_result_string(fpv_result result);
/* Human readable detail of the last error raised on the calling thread. */
FPV_API const char *fpv_last_error(void);
/* Releases memory returned through `char **` out parameters. */
FPV_API void fpv_free(void *ptr);

/* ===========================================================================
 * Host world conventions
 *
 * libfpv works in metres, Y up, X right, Z forward internally. The host
 * describes its own world by naming which host axis points right, up and
 * forward, and how many host units make a metre. Every position, direction
 * and rotation crossing the API is in host conventions.
 *
 * Rotations are quaternions {x, y, z, w}. An object's rotation maps its
 * local axes (host right/up/forward) to world axes. So the camera rotation
 * turns the host's "forward" axis to where the camera looks. For an OpenGL
 * style host (forward = -Z) that is exactly the camera's world rotation.
 * ======================================================================== */

typedef enum fpv_axis {
    FPV_AXIS_POS_X = 0,
    FPV_AXIS_NEG_X = 1,
    FPV_AXIS_POS_Y = 2,
    FPV_AXIS_NEG_Y = 3,
    FPV_AXIS_POS_Z = 4,
    FPV_AXIS_NEG_Z = 5
} fpv_axis;

typedef struct fpv_coord_system {
    fpv_axis right;
    fpv_axis up;
    fpv_axis forward;
    float units_per_meter; /* e.g. 1 (Unity, Godot), 100 (Unreal), 39.37 (Source) */
} fpv_coord_system;

typedef enum fpv_coords_preset_id {
    /* X right, Y up, -Z forward: OpenGL, Godot, three.js, Blender glTF. */
    FPV_COORDS_Y_UP_RIGHT_HANDED = 0,
    /* X right, Y up, +Z forward: Unity, Direct3D samples, SimITL. */
    FPV_COORDS_Y_UP_LEFT_HANDED = 1,
    /* X forward, Y right, Z up: Unreal Engine. */
    FPV_COORDS_Z_UP_LEFT_HANDED = 2,
    /* X forward, Y left, Z up: Source, ROS, many id Tech derived engines. */
    FPV_COORDS_Z_UP_RIGHT_HANDED = 3
} fpv_coords_preset_id;

FPV_API fpv_coord_system fpv_coords_preset(fpv_coords_preset_id preset, float units_per_meter);

/* ===========================================================================
 * Global init
 * ======================================================================== */

typedef enum fpv_log_level {
    FPV_LOG_DEBUG = 0,
    FPV_LOG_INFO = 1,
    FPV_LOG_WARN = 2,
    FPV_LOG_ERROR = 3
} fpv_log_level;

/* May be called from libfpv's internal threads; must be thread-safe. */
typedef void (*fpv_log_fn)(void *user, fpv_log_level level, const char *message);

typedef enum fpv_timing_mode {
    /* Default. A libfpv thread steps the simulation in real time at
     * sim_rate_hz and polls the radio at the same rate. Web builds step it
     * in real time from fpv_drone_tick() and fpv_overlay_render() instead,
     * polling the radio once per frame. */
    FPV_TIMING_THREAD = 0,
    /* No thread. The host advances time explicitly with fpv_step().
     * Deterministic; used by tests, replays and lockstep engines. */
    FPV_TIMING_MANUAL = 1
} fpv_timing_mode;

enum fpv_init_flags {
    /* Do not open radios/gamepads (SDL). Use fpv_input_set_channels(). */
    FPV_INIT_NO_DEVICE_INPUT = 1u << 0,
    /* Do not start the Betaflight Configurator WebSocket server. Always set
     * in web builds: a web page cannot accept connections. */
    FPV_INIT_NO_CONFIGURATOR = 1u << 1,
    /* Keep simulating when the host stops calling fpv_drone_tick(). By default
     * libfpv auto-pauses after `auto_pause_seconds` without a tick, so a game
     * pause menu or loading screen freezes the drone too. */
    FPV_INIT_NO_AUTO_PAUSE = 1u << 2,
    /* The host does not draw the lens distortion post-process: frame.camera
     * keeps the chosen FOV with k1 = k2 = 0, and the overlay's fisheye
     * setting is shown as unavailable. */
    FPV_INIT_NO_LENS_DISTORTION = 1u << 3,
    /* The host draws the video feed (frame.video_feed: analog noise, the
     * camera's resolution and aspect; docs/renderers/fpv_video_gl3.h). Only
     * then does the overlay offer the player those settings; without it
     * they are shown as unavailable and frame.video_feed.flags stays 0. */
    FPV_INIT_VIDEO_FEED = 1u << 4,
    /* Since libfpv 1.13.0. The game uses the kamikaze feature (the
     * "Kamikaze" section below): the overlay's Kamikaze tab, the bomb
     * switches and fpv_kamikaze_*. Without it all of that is hidden and
     * off, whatever the player's saved settings say. An older libfpv
     * ignores the flag. */
    FPV_INIT_KAMIKAZE = 1u << 5,
    /* Since libfpv 1.13.0. Without FPV_INIT_KAMIKAZE, the overlay shows a
     * Kamikaze tab that only points to the mod's Kamikaze version. */
    FPV_INIT_KAMIKAZE_PROMOTE = 1u << 6
};

typedef struct fpv_global_config {
    uint32_t struct_size;
    /* UTF-8 path of a writable folder for EEPROM, presets and radio
     * mappings. Created if missing. Required. Web builds: FPV_WEB_DATA_DIR
     * (or a folder inside it), which the browser keeps across visits. */
    const char *data_dir;
    fpv_coord_system coords;
    fpv_log_fn log;
    void *log_user;
    fpv_log_level log_level;
    /* WebSocket port of UART1 for Betaflight Configurator ("Manual"
     * connection to ws://localhost:<port>). 0 = 5761. */
    int configurator_port;
    fpv_timing_mode timing;
    float sim_rate_hz;         /* outer simulation rate, default 1000 */
    float auto_pause_seconds;  /* default 0.5 */
    uint32_t flags;            /* fpv_init_flags */
    /* The game integration, shown in the overlay's About tab next to
     * libfpv's own build so a player's bug report names both. UTF-8, copied
     * during fpv_global_init; NULL or "" hides a line, and all four empty
     * hide the section. Fill in all four (docs/INTEGRATION.md "The About
     * tab"). */
    /* The integration's short name, "<game>-fpv" in lower case
     * ("skydart-fpv"): the folder its flights are saved in,
     * <data_dir>/recordings/<host_name>/, and the game each recording names
     * (fpv_recording_info.host_name). Keep it stable. */
    const char *host_name;
    const char *host_build;  /* CI build number and commit, e.g. "build-42 (3f2a9c1e, dirty)" */
    const char *host_url;    /* project page, shown as a link */
    /* The mod's full title as players know it, "libfpv for SkyDart", shown
     * as its name in the About tab (host_name there when this is empty).
     * Added after host_url: an older host's smaller struct_size leaves it
     * NULL. */
    const char *host_title;
} fpv_global_config;

FPV_API void fpv_global_config_defaults(fpv_global_config *config);

/* A per-user folder that every libfpv game can pass as data_dir, so the
 * radio mappings, the Betaflight tune (EEPROM) and the settings follow the
 * pilot from game to game:
 *   Windows  %APPDATA%\libfpv
 *   macOS    ~/Library/Application Support/libfpv
 *   others   $XDG_CONFIG_HOME/libfpv (default ~/.config/libfpv)
 * The LIBFPV_DATA_DIR environment variable overrides it. Writes the UTF-8
 * path with its terminating zero into out. FPV_ERROR_INVALID_ARGUMENT when
 * out_size is too small, FPV_ERROR_NOT_FOUND when no home folder is known
 * (and in web builds: use FPV_WEB_DATA_DIR). Games that share the folder
 * should ship the same libfpv version, because each one upgrades the shared
 * EEPROM to its own Betaflight. Does not need fpv_global_init. */
FPV_API fpv_result fpv_shared_data_dir(char *out, uint32_t out_size);

/* Web builds: the folder kept in the browser's IndexedDB, mounted and loaded
 * before main() runs (Module.libfpvDataDir changes it). */
#define FPV_WEB_DATA_DIR "/libfpv"

/* Initialises libfpv and Betaflight. Pins the libfpv module in memory so a
 * host unloading the mod cannot unmap code that internal threads still use.
 * Calling it again after fpv_global_terminate() is allowed (Betaflight keeps
 * its state). Returns FPV_ERROR_ALREADY_INITIALIZED if already running. */
FPV_API fpv_result fpv_global_init(const fpv_global_config *config);

/* Stops the simulation thread and the Configurator server, saves pending
 * settings and releases the radio. Safe to call more than once, and safe
 * to skip: game exit with libfpv still running is handled. */
FPV_API void fpv_global_terminate(void);

FPV_API int fpv_is_initialized(void);

/* ===========================================================================
 * World collision
 *
 * Hand over static triangles once, and create, move and delete dynamic
 * surface objects (moving platforms, doors, gates). libfpv
 * collides the drone against them, feeds contact and ground effect to the
 * flight model, and reports impacts in fpv_frame.
 * ======================================================================== */

enum fpv_material_flags {
    /* Touching this surface destroys the propellers (water, saw, lava...). */
    FPV_MATERIAL_KILLS_PROPS = 1u << 0,
    /* Not collided with, but still occludes the video signal. */
    FPV_MATERIAL_NO_COLLISION = 1u << 1,
    /* Does not degrade the video signal (glass, foliage, nets). */
    FPV_MATERIAL_TRANSPARENT_TO_VIDEO = 1u << 2,
    /* A game's platform that carries what stands on it, as the game's own
     * characters ride it whatever its speed or turn (a rotating ring, a
     * fast lift). A drone resting on it grips it, `friction` aside: it no
     * longer slides off a fast turntable or blows off a moving deck. Leave
     * it off real things (cars, boats), where sliding off is right. See
     * docs/INTEGRATION.md#moving-surfaces-cars-lifts-platforms. */
    FPV_MATERIAL_CARRIES = 1u << 3
};

typedef struct fpv_material {
    float restitution; /* bounce 0..1, default 0.2 */
    float friction;    /* Coulomb coefficient, default 0.55 (concrete, asphalt) */
    uint32_t flags;    /* fpv_material_flags */
} fpv_material;

/* 256 material slots. Slot 0 is the default for unspecified triangles. */
FPV_API fpv_result fpv_material_set(uint8_t material_id, const fpv_material *material);

typedef struct fpv_mesh {
    const float *positions;      /* xyz per vertex, host units */
    uint32_t vertex_count;
    uint32_t vertex_stride;      /* bytes between vertices, 0 = 12 */
    const uint32_t *indices;     /* 3 per triangle; NULL = non-indexed */
    uint32_t triangle_count;
    const uint8_t *materials;    /* per-triangle material id, or NULL */
    uint8_t material;            /* used when `materials` is NULL */
} fpv_mesh;

typedef struct fpv_transform {
    float position[3];
    float rotation[4];           /* quaternion x, y, z, w */
    float scale[3];              /* 0 entries are treated as 1 */
} fpv_transform;

/* Replaces all static geometry. Data is copied. Building takes about 1 s
 * per million triangles; keep collision meshes simplified (see the guide). */
FPV_API fpv_result fpv_static_surfaces_load(const fpv_mesh *meshes, uint32_t mesh_count);
FPV_API fpv_result fpv_static_surfaces_clear(void);

/* Dynamic objects. Geometry is in object space. Move them every frame with
 * the pose the game draws, before fpv_drone_tick (or fpv_step): the move is
 * timed by that frame's frame_dt, and the object follows a smooth path
 * through its moves, so fast platforms stay solid and a landed drone rides
 * along (see the guide, "Moving surfaces"). Scale is taken at creation only. */
FPV_API fpv_result fpv_surface_object_create(const fpv_mesh *mesh, const fpv_transform *transform,
                                             uint32_t *out_object_id);
FPV_API fpv_result fpv_surface_object_move(uint32_t object_id, const fpv_transform *transform);
FPV_API fpv_result fpv_surface_object_delete(uint32_t object_id);

/* Optional, for worlds too large or too dynamic to export as triangles.
 * Called on the host thread (never on the simulation thread): inside
 * fpv_drone_tick(), and also inside fpv_drone_create(), fpv_drone_reset()
 * and fpv_world_set_raycast_callback() (or _ex) while a drone exists, to put
 * ground under the drone before its first tick. Each hit becomes a temporary
 * collision plane around the drone until the next cast. Return non-zero
 * on hit. */
typedef struct fpv_raycast_hit {
    float distance;    /* host units along the ray */
    float normal[3];   /* host coords, facing the ray origin */
    uint8_t material;
    uint32_t object_id;
} fpv_raycast_hit;
typedef int (*fpv_raycast_fn)(void *user, const float origin[3], const float direction[3],
                              float max_distance, fpv_raycast_hit *out_hit);
FPV_API void fpv_world_set_raycast_callback(fpv_raycast_fn callback, void *user);

/* The same, for worlds whose rays can hit moving things (cars, lifts,
 * trains): a hit can also say where the thing it hit is this frame. Its
 * planes then ride with it between ticks, on the same smooth path as a
 * surface object's moves, and carry a drone perched on it along (see the
 * guide, "Moving surfaces"). Replaces the plain callback, and the other way
 * round. libfpv sets `struct_size` before each call: write no field past it
 * (since libfpv 1.1.2). */
#define FPV_RAYCAST_HIT_POSE 1u /* object_position and object_rotation are set */
typedef struct fpv_raycast_hit_ex {
    uint32_t struct_size;      /* set by libfpv */
    fpv_raycast_hit hit;
    uint32_t flags;            /* FPV_RAYCAST_HIT_* */
    /* With FPV_RAYCAST_HIT_POSE: the pose of what was hit as the game draws it
     * this frame, host coords (any point fixed to it). hit.object_id must
     * then be non-zero and stay the same for it, and every ray that hits it
     * in a tick must give the same pose. Set it for parked cars too: a car
     * settling on its springs moves. */
    float object_position[3];
    float object_rotation[4];  /* quaternion x, y, z, w */
} fpv_raycast_hit_ex;
typedef int (*fpv_raycast_ex_fn)(void *user, const float origin[3], const float direction[3],
                                 float max_distance, fpv_raycast_hit_ex *out_hit);
FPV_API void fpv_world_set_raycast_callback_ex(fpv_raycast_ex_fn callback, void *user);

/* ===========================================================================
 * Drone
 * ======================================================================== */

typedef struct fpv_drone fpv_drone;

typedef struct fpv_drone_desc {
    uint32_t struct_size;
    /* Preset name ("PropEater 5") or file name in <data_dir>/presets/quad,
     * NULL = the player's last choice or the built-in default. */
    const char *preset;
    float position[3];  /* host coords; bottom of the frame rests here */
    float rotation[4];  /* quaternion x, y, z, w; zero quaternion = identity */
    /* Where the pilot stands (LOS camera, video range). Zero vector = spawn. */
    float pilot_position[3];
} fpv_drone_desc;

FPV_API void fpv_drone_desc_defaults(fpv_drone_desc *desc);

/* Creates the drone. NULL desc = defaults at the origin. Only one drone can
 * exist: a second call returns FPV_ERROR_DRONE_EXISTS. */
FPV_API fpv_result fpv_drone_create(const fpv_drone_desc *desc, fpv_drone **out_drone);
/* Removes the drone (Betaflight keeps running so the Configurator and the
 * overlay keep working). A new drone can be created afterwards. */
FPV_API fpv_result fpv_drone_delete(fpv_drone *drone);

/* Teleports to a pose with zero velocity. The drone stays armed only if the
 * player's arm switch is still on. NULL rotation keeps the current yaw upright. */
FPV_API fpv_result fpv_drone_reset(fpv_drone *drone, const float position[3], const float rotation[4]);
/* Fresh battery, cool undamaged motors, new propellers and an undamaged
 * video transmitter.
 * A repaired or reset drone takes no prop damage for 0.25 s (from the
 * world or fpv_drone_damage_props): repair then reset a drone that sits in
 * water and the new one starts whole, while the game's world still
 * describes the old spot for a frame or two. */
FPV_API fpv_result fpv_drone_repair(fpv_drone *drone);
/* The game damages the drone: fire, water, a bullet through the props, an
 * explosion, anything that would hurt a real one (docs/INTEGRATION.md#damage).
 * `motor_index` 0..3, or -1 for all four; `amount` 0..1 is added to each
 * one's prop_damage (1 breaks it). The video transmitter takes it too
 * (`amount` for -1, a quarter of it for one prop): a damaged one loses up
 * to 20 dB, the picture breaks up much closer, until fpv_drone_repair().
 * Does nothing while the player has damage off (FPV_SIM_NO_DAMAGE), so the
 * game can call it whatever the setting. */
FPV_API fpv_result fpv_drone_damage_props(fpv_drone *drone, int32_t motor_index, float amount);
/* Moves the pilot (the LOS camera, the video link's receiver and the ear
 * when the drone is heard from the pilot), host coords of the feet. For a
 * game whose character walks while the drone flies (FPV_VIEW_PILOT). */
FPV_API fpv_result fpv_drone_set_pilot_position(fpv_drone *drone, const float position[3]);
/* New propellers only, as after a crash in the field: the battery and the
 * motors stay as they are. */
FPV_API fpv_result fpv_drone_replace_props(fpv_drone *drone);
/* Switches the physical preset (frame, motors, props, battery, camera). */
FPV_API fpv_result fpv_drone_set_preset(fpv_drone *drone, const char *preset);

/* Changes the drone's velocity at once, host units / s: a launch pad, a
 * bouncy surface, a blast of air the game simulates itself. `replace`
 * non-zero sets the velocity to `velocity`; zero adds `velocity` to it.
 * The attitude and spin are kept, and Betaflight flies on from there. */
FPV_API fpv_result fpv_drone_push(fpv_drone *drone, const float velocity[3], int replace);

/* Gravity, host units / s^2, where the host's gravity is not 9.81 m/s^2
 * down: a planet that pulls towards its centre, the Moon, a ship's spin.
 * NULL = the default, 9.81 m/s^2 along the coordinate system's down. The
 * drone, its accelerometer (so angle mode levels to it), the cargo, what
 * counts as the ground, and the chase and line-of-sight cameras' up all
 * follow it. Cheap: for gravity that changes with the position, call it
 * every frame before fpv_drone_tick. Kept across drones. */
FPV_API fpv_result fpv_world_set_gravity(const float gravity[3]);

/* Cargo: something the drone carries (a crate, a parcel, a cube).
 *
 * On a line (line_length > 0, the usual choice for picking things up): it
 * hangs from under the frame on a winch line, as a body of its own. It
 * falls, swings, rests on the ground with the line slack and slides along
 * the world (its sphere collides); only the line's pull reaches the quad,
 * through its centre of mass, so the quad keeps its own inertia and the
 * flight controller stays in charge. The line starts as long as the cargo
 * is far from the hook at the pickup, and the winch reels it to
 * line_length. The game draws it at frame.cargo_position.
 *
 * Rigid (line_length 0): strapped to the frame. Its mass and inertia add
 * to the quad's (the centre of mass stays where it is) and its sphere
 * collides as part of the quad. Keep it small and close: a big sphere or
 * a long offset adds a lot of inertia, and the quad flies like a brick.
 *
 * Either way its impacts report motor_index FPV_IMPACT_CARGO. */
typedef struct fpv_cargo {
    uint32_t struct_size;
    float mass;       /* kg; 0 = nothing carried */
    /* Its centre, drone-local host coords and units: where it stays
     * (rigid), or where it is at the pickup (on a line). */
    float offset[3];
    float radius;     /* host units, the collision sphere; 0 = it collides with nothing */
    /* Host units. > 0: it hangs on a line reeled to this length from under
     * the frame (0.5 m/s); a later call with the cargo already on a line
     * only changes its length and mass. 0: rigidly attached. */
    float line_length;
} fpv_cargo;

FPV_API void fpv_cargo_defaults(fpv_cargo *cargo);
/* Picks up, changes or (NULL, or mass 0) drops the cargo. Applies at once,
 * also in flight. A new drone (fpv_drone_create) carries nothing. */
FPV_API fpv_result fpv_drone_set_cargo(fpv_drone *drone, const fpv_cargo *cargo);

typedef struct fpv_camera {
    float position[3];
    float rotation[4];      /* local forward = view direction, local up = screen up */
    float forward[3];       /* unit vectors, host coords */
    float up[3];
    float right[3];
    float fov_y_degrees;    /* vertical field of view */
    float aspect_hint;      /* 4:3 analog, 16:9 HD; the host may ignore it */
    float near_plane;       /* host units */
    /* Brown-Conrady radial distortion (the fisheye lens) for the optional
     * post-process, see docs/INTEGRATION.md#lens-distortion. For each output
     * pixel, with c its offset from the image centre scaled so |c| = 1 at the
     * corners and r2 = dot(c, c), sample the rendered scene at
     * c * (1 + k1 * r2 + k2 * r2 * r2) / zoom. k1 = k2 = 0 = no distortion.
     * When the player enables the fisheye (F8 > Camera, on by default)
     * fov_y_degrees is already widened to make up for the zoom, unless the
     * host passed FPV_INIT_NO_LENS_DISTORTION. */
    float distortion_k1;
    float distortion_k2;
    float distortion_zoom;  /* scale applied after distortion, 1 = none */
} fpv_camera;

enum fpv_motor_flags {
    FPV_MOTOR_BURNED_OUT = 1u << 0,
    FPV_MOTOR_DAMAGED = 1u << 1,
    FPV_MOTOR_PROP_BROKEN = 1u << 2
};

typedef struct fpv_motor_state {
    float rpm;
    float thrust_newton;     /* negative in turtle mode (props spin backwards) */
    float current_amp;
    float temperature_c;
    float command;           /* ESC command 0..1 */
    float prop_damage;       /* 0 = intact, 1 = destroyed */
    float position[3];       /* motor hub in drone-local host coords */
    float spin_direction;    /* +1 clockwise, -1 counter-clockwise seen from above */
    uint32_t flags;          /* fpv_motor_flags */
} fpv_motor_state;

typedef struct fpv_battery_state {
    float voltage;
    float cell_voltage;
    float current_amp;
    float mah_drawn;
    float capacity_mah;
    uint32_t cell_count;
} fpv_battery_state;

enum fpv_drone_flags {
    FPV_DRONE_ARMED = 1u << 0,
    FPV_DRONE_FAILSAFE = 1u << 1,
    /* All props broken or a motor burned out: it will not fly until repaired. */
    FPV_DRONE_CRASHED = 1u << 2,
    FPV_DRONE_BEEPER = 1u << 3,
    FPV_DRONE_PAUSED = 1u << 4,
    FPV_DRONE_ON_GROUND = 1u << 5,
    FPV_DRONE_MODE_ANGLE = 1u << 6,
    FPV_DRONE_MODE_HORIZON = 1u << 7,
    /* Armed in turtle (crash flip) mode: the props spin backwards. */
    FPV_DRONE_TURTLE = 1u << 8,
    /* The pilot's OSD disable switch is on: Betaflight draws no OSD, and the
     * game must hide any UI it still shows over the FPV view too. See
     * docs/INTEGRATION.md#osd-disable-switch. */
    FPV_DRONE_OSD_DISABLED = 1u << 9,
    /* The pilot is using the radio: the drone is armed, or a channel moved
     * in the last 3 s by more than a stick's jitter (0.05 of the -1..1 range,
     * so the noise of an AUX switch or pot doesn't count). For the pilot
     * character's piloting pose, see docs/INTEGRATION.md#the-pilot. */
    FPV_DRONE_RADIO_ACTIVE = 1u << 10,
    /* The drone is heard from the pilot (the player's "Hear the drone from"
     * setting and the view, see fpv_set_view). The game's own sounds should
     * then be heard from the pilot too: in the FPV and chase views put the
     * game's listener where fpv_audio_set_listener's ear is (the pilot
     * character's head, facing the way their body faces); in the LOS and
     * pilot views its camera is already there.
     * See docs/INTEGRATION.md#audio. */
    FPV_DRONE_HEARD_FROM_PILOT = 1u << 12,
    /* The frame comes from a flight recording (a replay: F8 > Replay,
     * fpv_replay_play, fpv_replay_sample), not from the simulation. See
     * docs/INTEGRATION.md#replays. */
    FPV_DRONE_REPLAY = 1u << 13,
    /* The player pressed Respawn in the overlay and there is no ground at
     * the spawn point yet (the game's collision there hasn't loaded: an
     * open world that streamed it out while the drone flew far away). The
     * drone is held there, still, until a ray down finds the ground (static
     * surfaces, objects or the raycast callback), for 10 s at most. A
     * streaming game loads the area around frame.position meanwhile. See
     * docs/INTEGRATION.md#spawning-flights-and-the-world-around-the-drone. */
    FPV_DRONE_WAITING_FOR_GROUND = 1u << 14,
    /* Kamikaze (FPV_INIT_KAMIKAZE): the warhead exploded. The drone is destroyed (frozen
     * where it exploded, no video signal) until fpv_drone_repair(). */
    FPV_DRONE_DETONATED = 1u << 11
};

typedef struct fpv_impact {
    float position[3];       /* host coords */
    float normal[3];         /* surface normal pointing towards the drone */
    float speed;             /* relative normal speed, host units / s */
    float impulse;           /* N*s */
    uint8_t material;
    uint32_t object_id;      /* 0 = static world or raycast */
    int32_t motor_index;     /* -1 = frame, 0..3 = a propeller hit, FPV_IMPACT_CARGO = the cargo */
} fpv_impact;

#define FPV_IMPACT_CARGO (-2)

#define FPV_MAX_IMPACTS 16
#define FPV_OSD_ROWS 16
#define FPV_OSD_COLS 30
/* The biggest OSD canvas (fpv_frame.osd_canvas): HD systems' 53 x 20 and
 * up to 60 x 22. */
#define FPV_OSD_MAX_COLS 60
#define FPV_OSD_MAX_ROWS 22
/* fpv_frame.channels: AETR + AUX1..AUX6. */
#define FPV_CHANNEL_COUNT 10
/* The most fpv_input_set_channels takes: AETR + AUX1..AUX8 (AUX7 bomb arm,
 * AUX8 explode; both ignored without FPV_INIT_KAMIKAZE). */
#define FPV_INPUT_CHANNEL_COUNT 12

typedef struct fpv_video_state {
    /* 0 = perfect, 1 = unwatchable. Derived from distance to the pilot,
     * obstructions between them and the transmitter type. */
    float noise;
    float breakup;           /* probability of a torn/rolling frame */
    float signal_strength;   /* 0..1, RSSI-like */
    uint32_t is_digital;     /* digital links freeze/pixelate instead */
} fpv_video_state;

/* ---------------------------------------------------------------------------
 * The video feed: what the goggles show, for the optional post-process that
 * draws the analog link's noise and the camera's resolution and aspect (see
 * docs/INTEGRATION.md#the-video-feed, and docs/renderers/fpv_video_gl3.h,
 * which draws all of it with OpenGL 3 / GLES 3 / WebGL 2). A game that
 * draws it passes FPV_INIT_VIDEO_FEED; the player can then turn the effects
 * off in F8 > Camera. Both are on by default; while they are off (or the
 * game did not opt in) `flags` is 0 and the FPV view is drawn as before.
 * ------------------------------------------------------------------------- */
enum fpv_video_feed_flags {
    /* Draw the link's noise: analog snow, sparkles, torn and rolling lines,
     * colour loss; digital broken blocks and freezes. */
    FPV_VIDEO_FEED_NOISE = 1u << 0,
    /* Draw the picture at the signal's resolution (raster_width x
     * raster_height, analog bandwidth) and at the camera's aspect
     * (display_aspect), with black bars around it like in goggles. */
    FPV_VIDEO_FEED_RESOLUTION = 1u << 1,
    /* Analog: the flight controller's OSD chip writes the OSD into the
     * video before the transmitter, so it gets the noise, tears and rolls
     * too, and the decoder's softness and false colour. Draw it into the
     * picture, not over it (docs/renderers/fpv_video_osd.h). */
    FPV_VIDEO_FEED_OSD_IN_SIGNAL = 1u << 2
};

typedef enum fpv_video_system {
    FPV_VIDEO_NTSC = 0,     /* analog, 525 lines, 59.94 fields/s */
    FPV_VIDEO_PAL = 1,      /* analog, 625 lines, 50 fields/s */
    FPV_VIDEO_DIGITAL = 2   /* digital HD systems */
} fpv_video_system;

/* fpv_frame.video_link_warning: the warning the goggles of a digital system
 * show for a weak link (most HD systems, the ones that hold the frame; not
 * HDZero, never analog), with the video noise effect on. */
typedef enum fpv_video_link_warning {
    FPV_VIDEO_LINK_OK = 0,
    FPV_VIDEO_LINK_WEAK = 1,  /* the bitrate has dropped, the picture is soft: yellow */
    FPV_VIDEO_LINK_LOST = 2   /* no link: the goggles hold the last picture until it is back: red */
} fpv_video_link_warning;

/* Rows of fpv_video_feed.lines: an analog field's lines with its blanking. */
#define FPV_VIDEO_MAX_LINES 320

typedef struct fpv_video_feed {
    uint32_t flags;            /* fpv_video_feed_flags; 0 = draw the view as it is */
    uint32_t system;           /* fpv_video_system */
    float picture_aspect;      /* the camera's picture, width / height (4:3, 16:9) */
    /* The signal's pixels: analog 720 x 480 (NTSC) or 720 x 576 (PAL), whatever
     * the aspect (non-square pixels); digital the transmitted mode, e.g. 960 x 720. */
    uint32_t raster_width;
    uint32_t raster_height;
    /* Analog: the finest detail across the picture's width, in cycles (black +
     * white line pairs): the camera's TVL limited by the link's bandwidth;
     * the colour's, much less; the colour subcarrier's cycles per line
     * (fine detail turns into rainbows); the camera's edge enhancement 0..1. */
    float luma_cycles;
    float chroma_cycles;
    float subcarrier_cycles;
    float sharpening;
    /* Counts the fields (analog) or frames (digital) received: redraw the
     * signal only when it changes, so the feed runs at the link's rate.
     * field_parity: which lines of the interlaced frame this field carries. */
    uint32_t field;
    uint32_t field_parity;
    /* Vertical roll of a picture that lost vertical sync, a fraction of the
     * frame (0 = locked); the blanking shows as a black bar. */
    float roll;
    float seed;                /* changes every field, seeds the noise */
    /* Interference from the motors and ESCs on the power wiring, a luma
     * offset of amplitude * sin(2 pi (x * cycles_per_line + line * step + phase))
     * (x 0..1 across the line): diagonal stripes that crawl with throttle,
     * only from a VTX with a poorly filtered supply (0 on most). */
    float interference[4];     /* amplitude, cycles per line, step per line, phase (cycles) */
    /* Digital links: the share of macroblocks lost in this frame, how much the
     * low bitrate smears the picture (0..1), and whether the goggles hold the
     * last picture (1) instead. */
    float block_errors;
    float softness;
    uint32_t frozen;
    /* The link, for display: received power and carrier-to-noise ratio. */
    float rssi_dbm;
    float cnr_db;
    uint32_t osd_style;        /* fpv_osd_style: always FPV_OSD_STYLE_ANALOG since libfpv 1.10.0 */
    /* Analog, per line of the field (line_count rows, the picture's lines
     * first, then the blanking), 8 bytes = two RGBA8 texels per row:
     *   texel 0: R grain amplitude (* 0.5), G sparkle density (cubed: the
     *            chance per click cell), B colour gain, A picture (0 = snow)
     *   texel 1: R, G horizontal shift (16 bits, R high: v / 65535 * 0.5 - 0.25
     *            of the width), B luma offset (- 0.5), A hue shift ((- 0.5) * 2 pi)
     * Upload it as a 2 x line_count texture, nearest filtering. */
    uint32_t line_count;
    uint8_t lines[FPV_VIDEO_MAX_LINES * 8];
    /* Analog: the goggles' colour decoder thrown off by a hit on the colour
     * burst, for a few fields after it. All 0 while it holds (and from a
     * libfpv older than these fields: check struct_size). The colour's extra
     * gain (gain = 1 + chroma_boost: oversaturated), a tint added in
     * proportion to luma (I, Q per unit of luma: highlights go green or
     * magenta), and the hue's sweep across the line in turns (the decoder's
     * subcarrier off frequency: rainbows across the picture). */
    float chroma_boost;
    float chroma_tint[2];
    float hue_sweep;
    /* The aspect the goggles (or a DVR) show the picture at, width / height:
     * fit this rectangle to the screen and stretch the camera's
     * picture_aspect picture into it (a 720 x 480 DVR shows a 4:3 NTSC
     * camera at 3:2). Equal to picture_aspect for most cameras; 0 from a
     * libfpv older than this field (check struct_size): use picture_aspect. */
    float display_aspect;
    /* Analog: the OSD rows the picture shows. 13 when Betaflight's video
     * system is NTSC (the chip's own grid, as a DVR records it), else 16
     * (FPV_OSD_ROWS): on NTSC's 240 lines the 16 rows are scaled to fit.
     * 0 from a libfpv older than this field (check struct_size): 13 on NTSC,
     * 16 on PAL. */
    uint32_t osd_rows;
} fpv_video_feed;

/* A recorded flight flying with the live one (fpv_replay_ghost, since
 * libfpv 1.7.0): the recorded drone's pose, to draw as a second drone, a
 * little see-through or tinted. It touches nothing: no collision, no
 * sound, no game logic. Units and axes are the host's, as the frame's. */
typedef struct fpv_ghost {
    uint32_t active;             /* 0: no ghost now (the rest is zero) */
    uint32_t flags;              /* the recorded FPV_DRONE_ARMED, _CRASHED... */
    double time;                 /* seconds into its recording */
    float position[3];
    float rotation[4];           /* x, y, z, w */
    float velocity[3];
    float motor_rpm[4];          /* spin the props (frame.motors' order) */
    float motor_position[4][3];  /* the recorded quad's, in its body */
    float prop_damage[4];        /* 0..1; 1 = broken */
} fpv_ghost;

typedef struct fpv_frame {
    uint32_t struct_size;
    double sim_time;          /* seconds of simulated time */
    uint32_t flags;           /* fpv_drone_flags */
    uint32_t arming_disable_flags; /* Betaflight's bitmask, 0 = armable */
    /* Why it does not arm, e.g. "THROTTLE ANGLE", empty when armable. */
    char arming_disable_text[96];

    /* Interpolated for rendering. */
    float position[3];
    float rotation[4];
    float velocity[3];         /* host units / s */
    float angular_velocity[3]; /* rad/s, host world axes */
    float speed_kmh;
    float altitude;            /* above the ground below (along gravity), host units; -1 = none */

    fpv_camera camera;         /* FPV camera */
    fpv_camera chase_camera;   /* third person suggestion */
    fpv_camera los_camera;     /* line of sight from the pilot position */

    fpv_motor_state motors[4];
    fpv_battery_state battery;
    fpv_video_state video;

    uint32_t impact_count;     /* impacts since the previous tick */
    fpv_impact impacts[FPV_MAX_IMPACTS];

    /* Betaflight OSD, row major, character codes of the Betaflight font.
     * osd_revision changes whenever any character changes. */
    uint8_t osd[FPV_OSD_ROWS * FPV_OSD_COLS];
    uint32_t osd_revision;

    /* Radio channels as Betaflight sees them, AETR + AUX1..6, -1..1:
     * AUX1 arm, AUX2 angle, AUX3 beeper, AUX4 turtle, AUX5 air mode,
     * AUX6 OSD disable. The kamikaze switches (AUX7, AUX8) are in
     * fpv_kamikaze_state.flags. */
    float channels[FPV_CHANNEL_COUNT];

    /* The air's velocity at the drone (wind, gusts, rotor downwash, blasts),
     * host units / s; zero in still air or with wind off. */
    float wind[3];

    /* Portals (fpv_portals_set): how many times the drone went through one
     * since it was created, and the last: link index * 2 + the side it
     * entered (0 = a, 1 = b), -1 = none yet. A change of portal_passes is
     * the moment for the game's own "through a portal" effects. */
    uint32_t portal_passes;
    int32_t last_portal;

    /* Cargo (fpv_drone_set_cargo): FPV_CARGO_* flags (0 = nothing carried),
     * and its centre and velocity, host coords and units, interpolated like
     * the drone. Draw the carried object there; give it the velocity when
     * it is dropped. */
    uint32_t cargo_flags;
    float cargo_position[3];
    float cargo_velocity[3];

    /* What the goggles show: the optional video feed post-process
     * (fpv_video_feed above). */
    fpv_video_feed video_feed;

    /* Since libfpv 1.7.0: check struct_size (see "Flight recording and
     * replay" below). replay_time: seconds into the recording while
     * FPV_DRONE_REPLAY is set, else 0. camera_kind: what frame.camera is
     * (fpv_camera_kind): the FPV camera, or in a replay the free camera if
     * the player chose it. ghost: a recorded flight flying next to the live
     * drone (fpv_replay_ghost): draw a second drone there while
     * ghost.active. reserved: unused, always zero (it keeps `ghost` where
     * games built for libfpv 1.7.0 to 1.7.2 read it). */
    double replay_time;
    uint32_t camera_kind;
    fpv_camera reserved;
    fpv_ghost ghost;

    /* Since libfpv 1.10.0: check struct_size. Betaflight's whole OSD canvas,
     * osd_canvas_cols x osd_canvas_rows cells, row major in rows of
     * FPV_OSD_MAX_COLS: 30 x 16 for an analog video system (the same grid
     * as `osd`), 53 x 20 for an HD one (a quad whose VTX preset is an HD
     * system: the goggles draw its OSD in their own font). On an HD canvas
     * `osd` holds only the top left 30 x 16. Changes with osd_revision.
     * fpv_osd_draw_data and fpv_osd_render_rgba draw either. */
    uint32_t osd_canvas_cols;
    uint32_t osd_canvas_rows;
    uint8_t osd_canvas[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS];

    /* Since libfpv 1.10.0: check struct_size. The goggles' warning for a
     * weak digital link (fpv_video_link_warning), with the video noise
     * effect on; fpv_osd_draw_data and fpv_osd_render_rgba draw it as a
     * line along the bottom of the goggles' screen. With that effect on, a
     * digital system's osd_canvas (and `osd`) is what its goggles receive
     * over the link: pieces of it lag, are held with a frozen picture and
     * cleared when the link has been lost a while, or come out mangled on a
     * system that breaks up (HDZero). */
    uint32_t video_link_warning;
} fpv_frame;

typedef enum fpv_camera_kind {
    FPV_CAMERA_FPV = 0,    /* the FPV camera: the goggles' picture, video feed and OSD */
    /* 1 is unused (libfpv 1.7.0 to 1.7.2 had an action camera there): read
     * as FPV_CAMERA_FPV. */
    /* A replay's free camera: the player flies it around the replay with
     * the sticks (left: move, right: look), the drone in front of it. Draw
     * the drone model, as in the chase view; no video feed, no OSD
     * (frame.osd blank and FPV_DRONE_OSD_DISABLED), no lens. fpv_replay_sample gives the chase camera for it. */
    FPV_CAMERA_FREE = 2
} fpv_camera_kind;

enum fpv_cargo_flags {
    FPV_CARGO_CARRIED = 1u << 0,
    FPV_CARGO_ON_LINE = 1u << 1,  /* hanging on its line */
    FPV_CARGO_LINE_TAUT = 1u << 2 /* the line pulls: the cargo is lifted or dragged */
};

/* Advances presentation by frame_dt seconds of host time and fills `frame`.
 * In FPV_TIMING_MANUAL mode it does not advance the simulation (use
 * fpv_step). Call once per rendered frame. `frame->struct_size` must be set. */
FPV_API fpv_result fpv_drone_tick(fpv_drone *drone, float frame_dt, fpv_frame *frame);

/* The view the game shows. libfpv hears the drone from it (the player's
 * "Hear the drone from" setting, F8 > Camera & sound: in Auto, onboard in
 * FPV and chase, from the pilot in LOS and pilot views). Cheap; call it
 * whenever the view changes. Default FPV_VIEW_FPV. */
typedef enum fpv_view {
    FPV_VIEW_FPV = 0,    /* frame.camera, the goggles */
    FPV_VIEW_CHASE = 1,  /* a camera following the drone (frame.chase_camera) */
    FPV_VIEW_LOS = 2,    /* frame.los_camera, the pilot watching the drone */
    /* The game's own camera on the pilot character (F), the drone left
     * flying or standing in the world, see docs/INTEGRATION.md#the-pilot. */
    FPV_VIEW_PILOT = 3
} fpv_view;

FPV_API void fpv_set_view(fpv_view view);

/* ===========================================================================
 * Portals
 *
 * Two linked openings in the world that are one, as in a game with portals
 * or seamless teleporters. When the drone's centre crosses an opening from
 * its front, the drone comes out of the linked opening's front, with its
 * attitude, velocity and spin turned with it (decided on the simulation
 * thread, at its rate). The surface around an opening does not stop the
 * drone inside it, but its frame still hits the edge, so a wide quad
 * through a narrow opening clips the rim. Rays of the raycast callback that
 * hit inside an opening are cast on from the linked one, so the world
 * beyond is solid too.
 *
 * frame.camera looks through the opening the lens has already passed (the
 * camera sits ahead of the centre): it can be on the far side of the link
 * before the drone is. The frame is not interpolated across a pass.
 * See docs/INTEGRATION.md#portals.
 * ======================================================================== */

typedef struct fpv_portal {
    float position[3];  /* centre of the opening, on the surface, host coords */
    /* local forward = out of the surface (the side the drone enters from),
     * local up = the opening's up, local right = its width */
    float rotation[4];
    float half_width;   /* host units */
    float half_height;
} fpv_portal;

typedef struct fpv_portal_link {
    fpv_portal a, b;
} fpv_portal_link;

/* Replaces every link (NULL or 0 = none). Only linked openings exist here:
 * an opening without a partner is a wall. Cheap; call it whenever a portal
 * opens, moves or closes. At most FPV_MAX_PORTAL_LINKS. */
#define FPV_MAX_PORTAL_LINKS 16
FPV_API fpv_result fpv_portals_set(const fpv_portal_link *links, uint32_t count);

/* ===========================================================================
 * Simulation options
 *
 * The player's choices (F8 > Fly), saved in <data_dir>/settings.json. Games
 * normally leave them to the player.
 * ======================================================================== */

enum fpv_sim_options {
    /* The battery stops draining: it keeps the charge it has when the
     * option is turned on (a drone spawned or repaired after it gets a full
     * pack) and still sags under load (the OSD voltage dips in a punch). */
    FPV_SIM_NO_BATTERY_DRAIN = 1u << 0,
    /* Props, motors and the video transmitter are never damaged: no broken
     * props from hits, prop-killing materials or fpv_drone_damage_props, no
     * burned motors, no lasting VTX damage from hard hits or
     * fpv_drone_damage_props. A hit still shakes the picture for a moment. */
    FPV_SIM_NO_DAMAGE = 1u << 1
};

FPV_API void fpv_sim_set_options(uint32_t options);  /* fpv_sim_options */
FPV_API uint32_t fpv_sim_get_options(void);

/* ===========================================================================
 * Cheats
 *
 * For a game where the drone is part of the rules (each drone is spent, a
 * mission is flown with what the player has). The game opts in once after
 * fpv_global_init; the overlay's Fly tab then shows "Enable cheats", off by
 * default and saved in settings.json. While cheats are off, libfpv keeps the
 * flight real whatever the player chose before:
 *   - props, motors and the VTX take damage, the battery drains, the RC link
 *     is simulated, the wind blows at the weather's strength (1x), and the
 *     video feed's noise and resolution effects are on (where the game
 *     draws the feed);
 *   - no replay while the drone is armed (fpv_replay_play: it would pause
 *     the flight; a ghost is fine), and its flights flown with cheats on
 *     are marked (FPV_RECORDING_CHEATS);
 *   - the overlay offers no Repair, Respawn or Pause, no collision view, and
 *     no change of quad while a drone is out; its hints tell the player to
 *     dispose of a dead drone (abandon it: F7 while flying, or hold R, in
 *     the PC ports) and launch a new one.
 * The game enforces its own part, reading fpv_cheats_enabled(): no respawn
 * or repair key (R), no moving the pilot to the drone (Y), no chase view.
 * The player's own choices are kept and come back when cheats are on.
 * A game that never calls fpv_cheats_set_support plays with cheats always on
 * and never shows the checkbox (every game before this API).
 * See docs/INTEGRATION.md#cheats.
 * ======================================================================== */

enum fpv_cheats_flags {
    /* The game has cheats: show "Enable cheats" and apply the locks above
     * while it is off. Without it, the other flags do nothing. */
    FPV_CHEATS_SUPPORTED = 1u << 0,
    /* Kamikaze (FPV_INIT_KAMIKAZE). While cheats are off, the ending's cutscene view is
     * not offered (fpv_kamikaze_get_config reads signal lost); its respawn
     * stays (the blast spent the drone: a new one, not a repair). The hints
     * offer blowing a dead drone up as well as abandoning it. With this flag, while cheats are off every quad carries the warhead
     * (the overlay's "Bomb installed" is locked on), as in a game whose
     * drones are all strike drones. */
    FPV_CHEATS_BOMB_ALWAYS = 1u << 1
};

/* Says whether the game has cheats (fpv_cheats_flags), once after
 * fpv_global_init. 0 = none (cheats always on, the default). */
FPV_API fpv_result fpv_cheats_set_support(uint32_t flags);
/* Non-zero while cheats are on: always in a game without them, else the
 * player's choice. Cheap; read it whenever a rule needs it. */
FPV_API int fpv_cheats_enabled(void);
/* Sets and saves the player's choice (for the game's own menu or console). */
FPV_API fpv_result fpv_cheats_set_enabled(int enabled);

/* ===========================================================================
 * The RC link
 *
 * On by default (the player can turn it off): the link between the
 * pilot's radio and the drone's receiver simulated like ExpressLRS.
 * Distance, the antennas,
 * the ground, walls and trees between the pilot position
 * (fpv_drone_set_pilot_position) and the drone (the same rays as the video
 * link, the raycast callback included) and fading decide which packets
 * arrive. Lost packets leave Betaflight with the sticks of the last one;
 * when nothing arrives for long, Betaflight shows RXLOSS and goes to
 * failsafe. Betaflight's OSD shows the link quality (RFMD:LQ), RSSI dBm,
 * RSNR and the transmitter's power, which follows ELRS's dynamic power;
 * with the link off, those elements are hidden.
 * The player's choice (F8 > Fly > RC link), saved in settings.json; games
 * normally leave it to the player. See docs/INTEGRATION.md#the-rc-link.
 * ======================================================================== */

typedef enum fpv_rc_link_mode {
    FPV_RC_LINK_2G4_F1000 = 0,  /* 2.4 GHz FLRC 1000 Hz, racing: -104 dBm */
    FPV_RC_LINK_2G4_500HZ = 1,  /* 2.4 GHz LoRa 500 Hz, freestyle: -105 dBm (default) */
    FPV_RC_LINK_2G4_250HZ = 2,  /* -108 dBm */
    FPV_RC_LINK_2G4_150HZ = 3,  /* -112 dBm */
    FPV_RC_LINK_2G4_50HZ = 4,   /* 2.4 GHz long range: -115 dBm */
    FPV_RC_LINK_900_200HZ = 5,  /* 900 MHz (868/915) 200 Hz: -112 dBm */
    FPV_RC_LINK_900_100HZ = 6,  /* -117 dBm */
    FPV_RC_LINK_900_50HZ = 7,   /* 900 MHz long range: -120 dBm */
    FPV_RC_LINK_900_25HZ = 8,   /* -123 dBm */
    FPV_RC_LINK_MODE_COUNT = 9
} fpv_rc_link_mode;

typedef struct fpv_rc_link_config {
    uint32_t struct_size;
    int32_t enabled;          /* 1 = simulated (the default), 0 = a perfect link */
    uint32_t mode;            /* fpv_rc_link_mode */
    /* The transmitter's (maximum) power, mW: 10, 25, 50, 100, 250, 500 or
     * 1000; other values round down to one of those. Default 1000. */
    uint32_t max_power_mw;
    /* ELRS dynamic power: from 10 mW up to max_power_mw as the link needs
     * it (default on); off = always max_power_mw. */
    int32_t dynamic_power;
} fpv_rc_link_config;

typedef struct fpv_rc_link_state {
    uint32_t struct_size;
    int32_t enabled;
    int32_t connected;        /* the receiver is in sync with the transmitter */
    float link_quality;       /* % of the last 100 packets received */
    float rssi_dbm;           /* the receiver's, averaged */
    float snr_db;
    float tx_power_mw;        /* the transmitter's power now */
    float sensitivity_dbm;    /* the mode's sensitivity limit */
    float packet_rate_hz;
} fpv_rc_link_state;

FPV_API void fpv_rc_link_config_defaults(fpv_rc_link_config *config);
/* Sets and saves the player's RC link setting. */
FPV_API fpv_result fpv_rc_link_set_config(const fpv_rc_link_config *config);
FPV_API fpv_result fpv_rc_link_get_config(fpv_rc_link_config *config);
/* The link as the simulation left it at its last step. */
FPV_API fpv_result fpv_rc_link_get_state(fpv_rc_link_state *state);

/* ===========================================================================
 * The pilot (the game's character)
 *
 * What the game does with its pilot character, as the player chose in the
 * overlay (F8 > Fly > Pilot). The game says what it can do once, after
 * fpv_global_init, and reads the player's choice when it needs it (cheap).
 * See docs/INTEGRATION.md#the-pilot.
 * ======================================================================== */

enum fpv_pilot_features {
    /* The game moves the character along with a far drone (streaming,
     * the world's reactions) and leaves a stand-in at the piloting spot. */
    FPV_PILOT_STAND_IN = 1u << 0,
    /* The character plays a piloting pose (standing, holding a radio)
     * with FPV_DRONE_RADIO_ACTIVE, while the drone is flown from its own
     * views. Never in FPV_VIEW_PILOT: there the character is the game's. */
    FPV_PILOT_POSE = 1u << 1
};

typedef struct fpv_pilot_config {
    uint32_t struct_size;
    uint32_t features;  /* fpv_pilot_features the player has on (and the game supports) */
    /* The stand-in takes over once the drone is farther than this from the
     * piloting spot, host units, and the character is itself again once the
     * drone is back within stand_in_return_distance (smaller). */
    float stand_in_distance;
    float stand_in_return_distance;
} fpv_pilot_config;

/* `features`: what the game supports (fpv_pilot_features); the overlay only
 * offers those, on by default. The distances (host units) are the game's
 * defaults, which the player can change; <= 0 = 20 m and 10 m. Not calling
 * it = no features (a game without a character). */
FPV_API fpv_result fpv_pilot_set_support(uint32_t features, float stand_in_distance,
                                         float stand_in_return_distance);
FPV_API fpv_result fpv_pilot_get_config(fpv_pilot_config *config);

/* ===========================================================================
 * GPS
 *
 * The drone carries a simulated GPS, so Betaflight's GPS features work:
 * speed, home arrow and distance, distance flown, altitude, vario,
 * efficiency, their post-flight statistics, the GPS lap timer and GPS
 * Rescue. North is
 * the host's forward axis and east its right axis (fpv_coord_system), for
 * the GPS and for the heading and compass elements alike.
 * See docs/INTEGRATION.md#gps-and-the-home-point.
 * ======================================================================== */

/* Sets the home point (host coords) that the home arrow, home distance and
 * GPS Rescue use, for every flight until changed. It replaces the point
 * Betaflight would set when the drone arms. NULL hands home back to
 * Betaflight: like a real quad, home is then where the drone last armed
 * (the default). Cheap; call it every frame if home moves. */
FPV_API fpv_result fpv_gps_set_home(const float position[3]);

/* ===========================================================================
 * Wind
 *
 * The air moves and the drone flies in it: its drag, rotor drag, prop
 * inflow and prop wash work on the airspeed, so Betaflight has to hold the
 * quad against the wind and its gusts like on a real one. The game gives
 * the weather's wind; libfpv adds what changes it around the drone: more
 * wind higher up, gusts, the lee of buildings and walls (found with the
 * same collision as the drone: static surfaces, objects and the raycast
 * callback), updrafts in front of walls, and calm air indoors. The player
 * turns it off or scales it in the overlay (F8 > Fly > Wind); it is on by
 * default. See docs/INTEGRATION.md#wind.
 * ======================================================================== */

enum fpv_wind_flags {
    /* Skip libfpv's obstacle probes (the wind is the same everywhere). */
    FPV_WIND_NO_SHELTER = 1u << 0,
    /* The drone is somewhere no weather reaches (an interior): only the
     * sources and blasts below move the air. */
    FPV_WIND_ENCLOSED = 1u << 1
};

typedef struct fpv_wind {
    uint32_t struct_size;
    /* The weather's mean wind, host units / s: the way the air moves (a
     * north wind points south), in the open at reference_height above the
     * ground. Give it horizontal; libfpv adds the vertical air motion. */
    float velocity[3];
    /* Host units above the ground; 0 = 10 m, the weather stations' height. */
    float reference_height;
    /* Gust strength as the standard deviation over the mean, 0..1 (about
     * 0.15 open country, 0.3 a city street); < 0 = automatic from the
     * height above the ground (the default). */
    float turbulence;
    uint32_t flags; /* fpv_wind_flags */
} fpv_wind;

FPV_API void fpv_wind_defaults(fpv_wind *wind);
/* Sets the weather's wind. Cheap: call it every frame as the weather
 * changes. NULL = still air (the default). */
FPV_API fpv_result fpv_wind_set(const fpv_wind *wind);

enum fpv_wind_source_type {
    /* A rotor (helicopter): `speed` is the induced velocity at the disc,
     * sqrt(thrust / (2 * 1.2 kg/m3 * disc area)) in host units / s, and
     * `radius` the rotor's radius. The wake contracts to twice that speed
     * below the disc and spreads out along the ground where it lands. */
    FPV_WIND_SOURCE_ROTOR = 0,
    /* A jet or fan (jet exhaust, VTOL nozzle, big fan): `speed` at the
     * outlet, `radius` the outlet's; it spreads like a turbulent jet. */
    FPV_WIND_SOURCE_JET = 1
};

typedef struct fpv_wind_source {
    float position[3];  /* host coords: rotor hub or outlet */
    float direction[3]; /* where the air is blown (a hovering rotor: down) */
    float speed;        /* host units / s, see fpv_wind_source_type */
    float radius;       /* host units */
    uint32_t type;      /* fpv_wind_source_type */
} fpv_wind_source;

#define FPV_MAX_WIND_SOURCES 32
/* Replaces the air movers near the drone (at most FPV_MAX_WIND_SOURCES,
 * the rest are ignored). Call it every frame they move or change; count 0
 * clears them. They blow whatever the weather and the shelter, but not
 * with wind turned off by the player. */
FPV_API fpv_result fpv_wind_set_sources(const fpv_wind_source *sources, uint32_t count);

/* An explosion's blast wave: a gust that runs outwards from `position` and
 * is gone within about a second. `radius` is the explosion's size in host
 * units: the gust is about 40 m/s at that distance and weakens with the
 * distance (to a fifth at three times it). Once per explosion. */
FPV_API fpv_result fpv_wind_add_blast(const float position[3], float radius);

/* ===========================================================================
 * Kamikaze (only with FPV_INIT_KAMIKAZE)
 *
 * Off by default: without the flag in fpv_global_config.flags nothing of it
 * shows or runs, and these functions return FPV_ERROR_NOT_ENABLED (0 for
 * the ones that return an int).
 *
 * The drone can carry a warhead with two switches: bomb arm (AUX7) and
 * explode (AUX8). The bomb is not installed by default: the drone then
 * flies like in any other game (no extra weight, no warhead OSD, the
 * bomb switches do nothing). The player installs it in the overlay
 * (F8 > Kamikaze), or the game with fpv_kamikaze_set_installed(), on each
 * quad (preset) separately; it is saved, and every new, respawned or repaired
 * drone of that quad carries it. With it, the
 * rules, as on the real thing:
 *
 *   - The motors do not arm while the bomb arm switch is on. Arm the
 *     motors with it off, then turn it on in flight. After a refused arm,
 *     the arm switch must be cycled, like Betaflight's ARMSWITCH safety.
 *   - Bomb arm switch on with the motors armed makes the warhead live
 *     (FPV_WARHEAD_ARMED, OSD "!ACTIVE!"), after the arming delay if one is
 *     set (none by default; FPV_WARHEAD_ARMING, OSD "ARMING 3"). Off at any
 *     time safes it ("BOMB_SAFE"). The OSD line is Betaflight's "Custom message
 *     1" element: players move or hide it in the overlay (F8 > OSD) or the
 *     Betaflight Configurator, and other elements can draw over it.
 *   - Only a live warhead explodes: on any touch (a contact fuse: every
 *     collision approaching faster than min_impact_speed, 0.25 m/s by
 *     default, so also a light tap on the ground that fpv_frame.impacts
 *     does not report; resting on the ground does not fire it), on the explode
 *     switch (off to on), or on fpv_kamikaze_detonate(). With the bomb arm switch off, nothing
 *     explodes; the explode switch only shows "NOT ARMED".
 *   - An impact or the explode switch lights the fuse (FPV_WARHEAD_IGNITING):
 *     the motors are cut at once (silent, it falls and bounces) and the
 *     blast comes ignition_delay seconds later (0.075 s by default, 0..1),
 *     where the drone is then. Nothing stops it, the switches included; the
 *     video still works (with the impact's jolt) and the OSD shows only
 *     "!...BOOM...!" in its centre, even with the OSD disable switch on.
 *     fpv_kamikaze_detonate() still blows it up at once.
 *   - While the warhead is live (or igniting) the OSD hides the crosshairs
 *     and the artificial horizon and shows an aiming dot in its centre,
 *     even with the OSD disable switch on.
 *   - A switch that is already on when the drone spawns or is repaired
 *     must be turned off first.
 *   - After the explosion (OSD blank) the drone is destroyed: frame.flags
 *     has FPV_DRONE_DETONATED and FPV_DRONE_CRASHED, the wreck stays where
 *     it exploded, the motors stop, frame.video reports no signal (noise 1,
 *     signal_strength 0), and it does not arm. fpv_drone_repair() gives a
 *     new drone with a new, safe warhead (then fpv_drone_reset() to move it).
 *
 * The game reacts to fpv_kamikaze_next_detonation(): play the explosion
 * at its position, damage what is around, then show the ending the player
 * chose (fpv_kamikaze_config: ending_view for ending_duration seconds, then
 * ending_then), timed with the game's own clock. While the view shows, the
 * player's own respawn / recall / move-the-pilot commands work at once and
 * replace ending_then. See docs/INTEGRATION.md#kamikaze.
 * ======================================================================== */

typedef enum fpv_warhead_state {
    FPV_WARHEAD_SAFE = 0,      /* bomb arm switch off (or not cycled yet) */
    FPV_WARHEAD_ARMING = 1,    /* switch on, arming delay running */
    FPV_WARHEAD_ARMED = 2,     /* live: explodes on impact or the explode switch */
    FPV_WARHEAD_DETONATED = 3, /* exploded; the drone is destroyed until repaired */
    FPV_WARHEAD_IGNITING = 4   /* fuse lit (impact, explode switch): motors cut, blast after ignition_delay */
} fpv_warhead_state;

enum fpv_kamikaze_state_flags {
    FPV_KAMIKAZE_BOMB_SWITCH = 1u << 0,     /* bomb arm switch (AUX7) is on */
    FPV_KAMIKAZE_EXPLODE_SWITCH = 1u << 1,  /* explode switch (AUX8) is on */
    /* The motors cannot arm now: the bomb arm switch is on (or the drone is
     * destroyed). arming_disable_text also says "BOMB". */
    FPV_KAMIKAZE_BLOCKS_ARMING = 1u << 2,
    /* The bomb arm switch is on but must be turned off before it can arm. */
    FPV_KAMIKAZE_NEEDS_SWITCH_CYCLE = 1u << 3,
    FPV_KAMIKAZE_INSTALLED = 1u << 4  /* the drone carries the bomb */
};

typedef struct fpv_kamikaze_state {
    uint32_t struct_size;
    fpv_warhead_state warhead;
    float arming_remaining;     /* seconds until live, while ARMING */
    uint32_t flags;             /* fpv_kamikaze_state_flags */
    uint32_t detonation_count;  /* since fpv_global_init */
    float payload_mass;         /* kg, the warhead the drone carries */
    float total_mass;           /* kg, all-up weight with the payload */
    float ignition_remaining;   /* seconds to the blast, while IGNITING */
} fpv_kamikaze_state;

/* State as of the last fpv_drone_tick(). */
FPV_API fpv_result fpv_kamikaze_get_state(fpv_drone *drone, fpv_kamikaze_state *state);

typedef enum fpv_detonation_cause {
    FPV_DETONATION_IMPACT = 0,  /* hit something */
    FPV_DETONATION_SWITCH = 1,  /* the pilot's explode switch */
    FPV_DETONATION_HOST = 2     /* fpv_kamikaze_detonate() */
} fpv_detonation_cause;

typedef struct fpv_detonation {
    uint32_t struct_size;
    double sim_time;     /* the blast (after the ignition delay) */
    fpv_detonation_cause cause;
    /* host coords: the impact point (moved along with the drone during the
     * ignition delay), or the drone */
    float position[3];
    float velocity[3];   /* drone velocity at the boom command, host units / s */
    float normal[3];     /* surface hit, towards the drone; zero unless an impact */
    uint8_t material;    /* surface hit (impacts) */
    uint32_t object_id;  /* surface object hit, 0 = static world, raycast or none */
    int32_t motor_index; /* -1 = frame, 0..3 = a propeller hit, -1 unless an impact */
} fpv_detonation;

/* Takes the oldest detonation not returned yet. Returns 1 and fills `out`
 * (struct_size set by the caller), or 0 when there is none. Call it every
 * frame; a detonation is also visible as FPV_DRONE_DETONATED. (Named
 * fpv_kamikaze_poll_detonation in the kamikaze builds before libfpv 1.13.0,
 * whose fpv_frame was laid out differently.) */
FPV_API int fpv_kamikaze_next_detonation(fpv_detonation *out);

/* Installs (non-zero) or removes (0) the bomb on the current quad (preset),
 * at once, also in flight. Each quad keeps its own choice (none by default),
 * saved in <data_dir>/settings.json: switching the quad applies its own, and
 * a new or respawned drone of the quad carries it too. Removing it from a
 * destroyed drone leaves the wreck until fpv_drone_repair(). The player can
 * do the same in the overlay (F8 > Kamikaze). fpv_kamikaze_is_installed()
 * tells about the current quad (0 before fpv_global_init). */
FPV_API fpv_result fpv_kamikaze_set_installed(int installed);
FPV_API int fpv_kamikaze_is_installed(void);

/* The game blows the warhead up (shot down, scripted, a timer). Only a live
 * (ARMED) warhead explodes unless `even_if_safe` is non-zero (a bullet hit
 * the explosive), and never without the bomb installed.
 * FPV_ERROR_NOT_FOUND when nothing exploded. */
FPV_API fpv_result fpv_kamikaze_detonate(fpv_drone *drone, int even_if_safe);

enum fpv_kamikaze_config_flags {
    /* Do not draw the warhead state into frame.osd (state line, aiming dot,
     * "!...BOOM...!") nor blank it after the explosion; the game shows it. */
    FPV_KAMIKAZE_NO_OSD = 1u << 0
};

/* What the game shows right after the explosion (ending_view). */
typedef enum fpv_kamikaze_ending_view {
    FPV_KAMIKAZE_VIEW_SIGNAL_LOST = 0,  /* default: full static, OSD blank */
    FPV_KAMIKAZE_VIEW_CUTSCENE = 1      /* external game camera on the blast */
} fpv_kamikaze_ending_view;

/* What the game does when the view's time is up (ending_then). */
typedef enum fpv_kamikaze_ending_then {
    FPV_KAMIKAZE_THEN_RESPAWN = 0,      /* default: fpv_drone_repair + fpv_drone_reset */
    FPV_KAMIKAZE_THEN_RECALL = 1,       /* end the flight, back to the pilot */
    FPV_KAMIKAZE_THEN_NOTHING = 2       /* keep the view until the player acts (also with 0 s) */
} fpv_kamikaze_ending_then;

typedef struct fpv_kamikaze_config {
    uint32_t struct_size;
    float arming_delay;      /* seconds from bomb arm switch on to live, default 0 (none) */
    /* Contact fuse threshold: the slowest touch that sets it off, host
     * units / s, 0.1..30 m/s. Default 0.25 m/s (a light tap). Players can
     * tune it in the overlay (F8 > Kamikaze). */
    float min_impact_speed;
    uint32_t flags;          /* fpv_kamikaze_config_flags */
    /* The warhead is real weight: it adds to the quad's mass and inertia
     * (it hangs below the frame) and is the lowest collision point, so a
     * loaded drone climbs slower and turns lazier. kg; -1 (default) = the
     * preset's "payload" { "mass": kg, "drop": m }, or else 60% of the
     * quad's own mass. 0 = no extra weight. */
    float payload_mass;
    /* How far below the frame centre it hangs, host units; -1 (default) =
     * the preset's, or just under the frame. */
    float payload_drop;
    /* The ending, the player's choice in the overlay (F8 > Kamikaze): after
     * a detonation the game shows ending_view for ending_duration seconds
     * (0..30, default 2), then does ending_then. 0 s skips the view for
     * RESPAWN and RECALL (they happen at once). With
     * FPV_KAMIKAZE_THEN_NOTHING the view shows and stays until the player
     * acts, whatever the duration (also 0).
     * During the view the player's own respawn / recall / move-the-pilot
     * commands work at once and replace ending_then. libfpv never times the
     * ending itself: the game reads these (fpv_kamikaze_get_config) when
     * the warhead goes off and times it with its own clock. Leave them out
     * (a smaller struct_size) to keep the player's. */
    float ending_duration;
    uint32_t ending_view;   /* fpv_kamikaze_ending_view, default SIGNAL_LOST */
    uint32_t ending_then;   /* fpv_kamikaze_ending_then, default RESPAWN */
    /* Seconds from the boom command (an impact or the explode switch) to
     * the blast, 0..1, default 0.075; 0 = at once. Players set it in the
     * overlay (F8 > Kamikaze, in ms). Leave it out (a smaller struct_size)
     * to keep the player's. */
    float ignition_delay;
} fpv_kamikaze_config;

/* Fills the defaults (struct_size included): the ending is the host's
 * default (fpv_kamikaze_set_ending_support). Call it after fpv_global_init
 * so min_impact_speed is in host units. */
FPV_API void fpv_kamikaze_config_defaults(fpv_kamikaze_config *config);
/* Applies at once (the payload also in flight), for every drone and preset
 * until changed. Players can tweak the same values in the overlay (F8 > Kamikaze);
 * both are saved in <data_dir>/settings.json, so set it at startup only if
 * the game wants to override the player. */
FPV_API fpv_result fpv_kamikaze_set_config(const fpv_kamikaze_config *config);
FPV_API fpv_result fpv_kamikaze_get_config(fpv_kamikaze_config *config);

/* The host says which endings it can do and its own default "then", once at
 * startup after fpv_global_init. Masks are bit sets of (1u << FPV_KAMIKAZE_VIEW_*)
 * and (1u << FPV_KAMIKAZE_THEN_*). The overlay only offers supported choices;
 * a saved player choice the host doesn't support reads back as the host
 * default. It never overrides a supported saved choice. Not calling it =
 * everything supported, default view SIGNAL_LOST, default then RESPAWN.
 * SIGNAL_LOST and NOTHING must always be in the masks (libfpv forces them).
 * FPV_ERROR_INVALID_ARGUMENT for an unknown or unsupported default. */
FPV_API fpv_result fpv_kamikaze_set_ending_support(uint32_t view_mask,
                                                   uint32_t then_mask,
                                                   uint32_t default_view,
                                                   uint32_t default_then);

/* The bomb switches are part of the game's radio setup (non-zero): the
 * full setup in F8 > Radio asks for the bomb arm (AUX7) and explode (AUX8)
 * switches after the flight switches, and a radio that is set up without
 * them shows as something to finish (F8 > Fly, a hint), from F8 > Kamikaze
 * or a new full setup. For a game whose drones are strike drones, so the
 * player doesn't take off without them. Off by default: they have their
 * own setup in F8 > Kamikaze. Once at startup, after fpv_global_init. */
FPV_API fpv_result fpv_kamikaze_set_bomb_switch_setup(int in_radio_setup);

/* ===========================================================================
 * Flight recording and replay
 *
 * libfpv records every flight, as goggles' DVR does: what it hands the game
 * in fpv_frame (the drone's pose 500 times a second, its motors, the OSD,
 * the video feed, impacts, the sound's inputs), not the sticks, so a replay
 * shows the very same flight every time. The last minutes stay in memory;
 * each flight is saved when the drone disarms and stays disarmed 15 s (a
 * re-arm sooner, after a crash, is the same flight; the file ends 1.5 s
 * after the disarm), or sooner when the flights are listed or opened, to
 * <data_dir>/recordings/<host_name>/, and the oldest are deleted once the
 * folder passes the player's size limit (F8 > Replay, 200 MB by default).
 * Flights the player keeps are apart from it: never deleted, not counted.
 * Web builds keep them in the browser (FPV_WEB_DATA_DIR) and offer a
 * download.
 *
 * Replays come through fpv_drone_tick: while one plays (the player picks a
 * flight in F8 > Replay, or the game calls fpv_replay_play) the simulation
 * is paused and fpv_drone_tick returns the recording's frames, with
 * FPV_DRONE_REPLAY set. The game draws them like any frame: the drone at
 * frame.position, the view from frame.camera (or the chase and LOS
 * cameras), the OSD and the video feed. frame.camera is the camera the
 * player chose for the replay: the goggles' (the feed and the OSD as they
 * were seen, like a DVR) or the free camera (frame.camera_kind), a clean
 * view flown around the drone. fpv_audio_read plays the recorded sound. The world is the
 * game's own: live, unless the game also replays it from its own data
 * (fpv_record_host_data). See docs/INTEGRATION.md#replays.
 * ======================================================================== */

/* The game's own data for the recording, at this frame's time: its clock,
 * the weather, the time of day, where its moving things are, whatever it
 * needs to replay its world along with the drone (fpv_replay_host_data).
 * `tag` is the game's, non-zero, to tell its streams apart; at most 64 KiB
 * a call. Call it before fpv_drone_tick, every frame or whenever it
 * changes: it is kept with that frame's time. Ignored while a replay plays. */
FPV_API fpv_result fpv_record_host_data(uint32_t tag, const void *data, uint32_t size);

/* The level (map, mission, area) being flown, for the flights list and the
 * recording. UTF-8, copied; NULL or "" = none. */
FPV_API void fpv_record_set_level(const char *level);

/* The player's "Save flight" (F8 > Replay, or its key or radio switch in
 * F8 > Controls): while the drone is armed, the flight so far is saved now;
 * otherwise the last saved flight is. Either way the file is kept: the size
 * limit never deletes it. `out_path` (optional, release with fpv_free)
 * receives its path. FPV_ERROR_NOT_FOUND when there is no flight to save. */
FPV_API fpv_result fpv_record_save(char **out_path);

typedef struct fpv_recording fpv_recording;

enum fpv_recording_flags {
    FPV_RECORDING_KEPT = 1u << 0,       /* saved by the player: never cleaned up */
    FPV_RECORDING_VIDEO_FEED = 1u << 1, /* holds the goggles' video feed */
    /* Betaflight's blackbox log of the flight is next to it: the same path
     * with .bbl for its extension (Blackbox Explorer opens it). It goes
     * with the recording when that is renamed, kept or deleted. */
    FPV_RECORDING_BLACKBOX = 1u << 2,
    /* Flown with cheats on at some moment, in a game that has cheats
     * (fpv_cheats_set_support): a game whose ghosts are races or challenges
     * can refuse it. Never set in a game without cheats. */
    FPV_RECORDING_CHEATS = 1u << 3
};

typedef struct fpv_recording_info {
    uint32_t struct_size;
    double duration;          /* seconds */
    int64_t recorded_at;      /* the start, Unix seconds (UTC) */
    uint32_t flags;           /* fpv_recording_flags */
    uint32_t marker_count;    /* fpv_recording_get_marker */
    uint64_t file_size;       /* bytes */
    char path[512];           /* UTF-8 */
    char quad[64];            /* the quad (preset) flown */
    char level[128];          /* fpv_record_set_level */
    char host_name[64];       /* the game that recorded it (fpv_global_config.host_name, its short name) */
    char libfpv_version[16];  /* the libfpv that recorded it */
    char title[128];          /* the player's name for it (UTF-8), "" = none */
} fpv_recording_info;

typedef enum fpv_marker_kind {
    FPV_MARKER_ARM = 0,
    FPV_MARKER_DISARM = 1,
    FPV_MARKER_IMPACT = 2,   /* a hard hit; value = its speed, host units / s */
    FPV_MARKER_CRASH = 3,    /* props broken or a motor burned out */
    FPV_MARKER_PORTAL = 4,   /* through a portal */
    FPV_MARKER_RESPAWN = 5,  /* put elsewhere (fpv_drone_reset, a respawn) */
    FPV_MARKER_DETONATION = 6  /* kamikaze: the warhead went off */
} fpv_marker_kind;

typedef struct fpv_recording_marker {
    double time;    /* seconds into the recording */
    uint32_t kind;  /* fpv_marker_kind */
    float value;
} fpv_recording_marker;

/* The folder this game's recordings are saved in (UTF-8). */
FPV_API const char *fpv_recording_directory(void);
/* The saved recordings, newest first (the folder is read again by
 * fpv_recording_count): the UTF-8 path of the one at `index`, with its
 * terminating zero. */
FPV_API uint32_t fpv_recording_count(void);
FPV_API fpv_result fpv_recording_path(uint32_t index, char *out, uint32_t out_size);
/* Opens a recording. NULL `path` = the last flight saved. A recording of an
 * older libfpv opens in newer ones; FPV_ERROR_PARSE for a file that is not
 * one, or from a newer libfpv. Close it with fpv_recording_close. */
FPV_API fpv_result fpv_recording_open(const char *path, fpv_recording **out_recording);
FPV_API void fpv_recording_close(fpv_recording *recording);
FPV_API fpv_result fpv_recording_get_info(fpv_recording *recording, fpv_recording_info *info);
FPV_API fpv_result fpv_recording_get_marker(fpv_recording *recording, uint32_t index, fpv_recording_marker *out);
/* Deletes a saved recording's file. */
FPV_API fpv_result fpv_recording_delete(const char *path);
/* Names a saved recording (UTF-8, up to 127 bytes; "" removes the name),
 * as F8 > Replay's Rename does. The name is kept in the file. A named
 * flight is kept: its file gets "-kept" and the size limit never deletes
 * it, so the path may change: `out_path` (optional, release with
 * fpv_free) is the new one. */
FPV_API fpv_result fpv_recording_rename(const char *path, const char *title, char **out_path);

typedef struct fpv_replay_options {
    uint32_t struct_size;
    uint32_t camera;              /* fpv_camera_kind: frame.camera in the replay */
} fpv_replay_options;

/* The player's choices (F8 > Replay), struct_size included. */
FPV_API void fpv_replay_options_defaults(fpv_replay_options *options);
/* Sets and saves the player's choices: the replay playing follows them at
 * once. A larger struct from a game built for libfpv 1.7.0 to 1.7.2 is
 * accepted; only `camera` is read. */
FPV_API fpv_result fpv_replay_set_options(const fpv_replay_options *options);

/* The recording's frame at `time` seconds (0..duration), seen through
 * `options` (NULL = the player's): what fpv_drone_tick returns in a replay,
 * for a game that plays recordings itself (its own replay editor, a video
 * export at any frame rate). Changes nothing: not the simulation, the
 * sound or a replay playing. frame->struct_size must be set. */
FPV_API fpv_result fpv_replay_sample(fpv_recording *recording, double time, const fpv_replay_options *options,
                                     fpv_frame *frame);
/* The game's data with `tag` (fpv_record_host_data) last recorded at or
 * before `time`: copies up to `capacity` bytes into `buffer` and returns
 * its whole size, 0 when there is none. NULL `recording` = the replay
 * playing now, at its time (`time` is then ignored). */
/* The recording's sound from `time` on, re-synthesized as it was heard
 * (motors, beeps, wind, from the drone or the pilot), for a game that
 * samples a replay itself (a video export): `frames` frames of
 * interleaved float samples at `sample_rate` and `channels` (1 or 2),
 * at the player's volumes. Reading on from where the last call ended
 * continues the sound; another time starts it afresh. Returns the frames
 * written. A replay fpv_drone_tick plays sounds through fpv_audio_read. */
FPV_API uint32_t fpv_replay_audio_read(fpv_recording *recording, double time, float *out, uint32_t frames,
                                       uint32_t sample_rate, uint32_t channels);
FPV_API uint32_t fpv_replay_host_data(fpv_recording *recording, double time, uint32_t tag, void *buffer,
                                      uint32_t capacity);

/* Plays a recording through fpv_drone_tick (NULL = the last flight saved),
 * from its start, as the player does from F8 > Replay. The simulation is
 * paused until fpv_replay_stop, which goes back to the live drone where it
 * was. Needs a drone (fpv_drone_create). With cheats off (a game with
 * cheats, fpv_cheats_set_support) it would pause a flight: refused with
 * FPV_ERROR_BUSY while the drone is armed. fpv_replay_ghost isn't. */
FPV_API fpv_result fpv_replay_play(const char *path);
/* A ghost: the flight at `path` (NULL = the last one) flies next to the
 * live drone, in frame.ghost, while the simulation goes on as usual: race
 * your own best line. It starts at once from its beginning, and again on
 * fpv_drone_reset (a respawn: a new attempt). fpv_replay_stop ends it;
 * pause, speed and seek act on it as on a replay. */
FPV_API fpv_result fpv_replay_ghost(const char *path);
FPV_API void fpv_replay_stop(void);

typedef struct fpv_replay_state {
    uint32_t struct_size;
    int32_t playing;   /* fpv_drone_tick returns the replay */
    int32_t paused;    /* held at `time` */
    float speed;       /* 1 = real time */
    double time;       /* seconds into the recording */
    double duration;
    int32_t ghost;     /* playing as a ghost: the live drone flies (fpv_replay_ghost) */
} fpv_replay_state;

FPV_API fpv_result fpv_replay_get_state(fpv_replay_state *state);
FPV_API void fpv_replay_set_paused(int paused);
/* 0.1..4; 1 = real time. The pose is interpolated, so slow motion is smooth;
 * the OSD and the video feed hold still between their fields, as in goggles. */
FPV_API void fpv_replay_set_speed(float speed);
FPV_API void fpv_replay_seek(double time);

/* ===========================================================================
 * Time
 * ======================================================================== */

FPV_API void fpv_set_paused(int paused);
FPV_API int fpv_is_paused(void);
/* Slow motion / fast forward. 1 = real time, clamped to 0.05..4. */
FPV_API void fpv_set_time_scale(float scale);
/* FPV_TIMING_MANUAL only: advances the simulation by `seconds`, polling
 * input and stepping at sim_rate_hz. */
FPV_API fpv_result fpv_step(float seconds);

/* ===========================================================================
 * Input
 *
 * libfpv reads radios (EdgeTX/OpenTX/ELRS/Crossfire handsets in USB joystick
 * mode, simulator dongles) and gamepads itself, in the background, with no
 * window focus required (web builds: through the browser's Gamepad API,
 * which lists a device once a button or stick on it has been moved). The
 * overlay's setup wizard maps them. The host only forwards keyboard events
 * (fpv_input_key), which drive both the overlay and the keyboard fallback.
 * ======================================================================== */

typedef enum fpv_input_source {
    FPV_INPUT_SOURCE_NONE = 0,
    FPV_INPUT_SOURCE_RADIO = 1,
    FPV_INPUT_SOURCE_GAMEPAD = 2,   /* degraded: no proper throttle */
    FPV_INPUT_SOURCE_KEYBOARD = 3,  /* degraded: digital sticks */
    FPV_INPUT_SOURCE_HOST = 4       /* fpv_input_set_channels */
} fpv_input_source;

typedef struct fpv_input_status {
    uint32_t struct_size;
    fpv_input_source source;
    char device_name[128];
    int needs_setup;        /* a radio is connected but not mapped yet */
    int device_count;
} fpv_input_status;

FPV_API fpv_result fpv_input_get_status(fpv_input_status *status);

/* Host-injected channels (AETR, AUX1..AUX6, or AUX1..AUX8 in kamikaze
 * builds, -1..1, throttle -1 = idle; missing AUX channels are off).
 * While injected channels are fresher than 0.5 s they take precedence over
 * devices. Use for scripted tests, replays or a host-side input system. */
FPV_API void fpv_input_set_channels(const float *channels, uint32_t count);
FPV_API void fpv_input_clear_channels(void);

/* Keys, as forwarded by the host. Letters/digits use their ASCII uppercase
 * code ('A', '0'); the rest use these values. Letters and digits name a
 * physical key position on a US QWERTY keyboard, not the label on the key:
 * forward scancodes (SDL_Scancode, KeyboardEvent.code, Windows scan codes
 * rather than virtual-key codes), so the
 * keyboard sticks stay under the left hand on AZERTY, QWERTZ or Dvorak.
 * Typed text goes through fpv_overlay_text, which follows the layout. */
typedef enum fpv_key {
    FPV_KEY_NONE = 0,
    FPV_KEY_TAB = 9, FPV_KEY_ENTER = 13, FPV_KEY_ESCAPE = 27, FPV_KEY_SPACE = 32,
    FPV_KEY_LEFT = 256, FPV_KEY_RIGHT, FPV_KEY_UP, FPV_KEY_DOWN,
    FPV_KEY_PAGE_UP, FPV_KEY_PAGE_DOWN, FPV_KEY_HOME, FPV_KEY_END,
    FPV_KEY_INSERT, FPV_KEY_DELETE, FPV_KEY_BACKSPACE,
    FPV_KEY_LSHIFT, FPV_KEY_RSHIFT, FPV_KEY_LCTRL, FPV_KEY_RCTRL, FPV_KEY_LALT, FPV_KEY_RALT,
    FPV_KEY_F1, FPV_KEY_F2, FPV_KEY_F3, FPV_KEY_F4, FPV_KEY_F5, FPV_KEY_F6,
    FPV_KEY_F7, FPV_KEY_F8, FPV_KEY_F9, FPV_KEY_F10, FPV_KEY_F11, FPV_KEY_F12
} fpv_key;

FPV_API void fpv_input_key(int key, int down);

/* The mouse's motion, in pixels (right and down positive), for the
 * replay's free camera to look around with. While frame.camera_kind is
 * FPV_CAMERA_FREE and the overlay does not want input, the game captures the
 * mouse (hidden, relative: SDL_SetWindowRelativeMouseMode, the Pointer Lock
 * API) and sends its motion here; ignored otherwise. The free camera's keys
 * come through fpv_input_key: W S forward and back, A D sideways, Space up,
 * Ctrl down, Shift faster, Alt slower. */
FPV_API void fpv_input_mouse_look(float dx, float dy);

/* ---------------------------------------------------------------------------
 * Game controls
 *
 * The game's own actions for the pilot (open a door, fire, grab, change the
 * camera), on the radio as on the keyboard and gamepad. The game declares
 * them once; the player puts them on switches or buttons of their radio in
 * F8 > Radio > "Set up game controls" (or one by one in F8 > Controls),
 * next to the flight modes and without touching them, and can change the
 * keys there. They never reach Betaflight. The radio bindings are saved in
 * radio_mappings.json by `name`, so every game keeps its own, and keys in
 * settings.json. See docs/INTEGRATION.md#game-controls.
 * ------------------------------------------------------------------------ */

typedef enum fpv_control_kind {
    /* An instant action (fire, use, jump, take a photo): it happens once,
     * at the moment of the press, and holding it does nothing more. The
     * default. On a radio push button (or a spring-loaded switch) each
     * press does it; on a 2- or 3-position switch each flip does it, to its
     * ON position and back again, so the pilot never flips a switch back
     * for nothing. Act on `presses` from fpv_control_poll. */
    FPV_CONTROL_INSTANT = 0,
    /* On or off: a 2- or 3-position switch, or a key or button whose each
     * press flips it. */
    FPV_CONTROL_SWITCH = 1,
    /* Acts for as long as it is held (a winch, a boost, zoom): a push
     * button or a spring-loaded switch, or a switch while it is ON. */
    FPV_CONTROL_HOLD = 2
} fpv_control_kind;

/* The old name of FPV_CONTROL_INSTANT. */
#define FPV_CONTROL_BUTTON FPV_CONTROL_INSTANT

/* Gamepad buttons (SDL_GamepadButton). The default gamepad layout flies
 * with SOUTH (arm), EAST (beeper) and NORTH (turtle): use the others. */
enum fpv_gamepad_button {
    FPV_GAMEPAD_NONE = -1,
    FPV_GAMEPAD_SOUTH = 0, FPV_GAMEPAD_EAST, FPV_GAMEPAD_WEST, FPV_GAMEPAD_NORTH,
    FPV_GAMEPAD_BACK, FPV_GAMEPAD_GUIDE, FPV_GAMEPAD_START,
    FPV_GAMEPAD_LEFT_STICK, FPV_GAMEPAD_RIGHT_STICK, FPV_GAMEPAD_LEFT_SHOULDER, FPV_GAMEPAD_RIGHT_SHOULDER,
    FPV_GAMEPAD_DPAD_UP, FPV_GAMEPAD_DPAD_DOWN, FPV_GAMEPAD_DPAD_LEFT, FPV_GAMEPAD_DPAD_RIGHT,
    FPV_GAMEPAD_LEFT_TRIGGER = 32,  /* pressed past half travel */
    FPV_GAMEPAD_RIGHT_TRIGGER = 33
};

typedef struct fpv_control_desc {
    uint32_t struct_size;  /* of each element: the array's stride */
    uint32_t id;           /* the game's own, non-zero, unique */
    /* Stable key for the saved bindings, unique across games: prefix it
     * with the game ("mygame.use"). Renaming it loses the bindings. */
    const char *name;
    const char *label;     /* shown to the player ("Use") */
    uint32_t kind;         /* fpv_control_kind */
    int32_t key;           /* default key (fpv_key or an uppercase ASCII letter/digit), 0 = none */
    int32_t gamepad_button;/* fpv_gamepad_button, FPV_GAMEPAD_NONE = none */
} fpv_control_desc;

/* Replaces the game's controls (count 0 = none). Strings are copied. Call
 * it after fpv_global_init. A control keeps its state across calls if its
 * id and name stay. */
FPV_API fpv_result fpv_controls_set(const fpv_control_desc *controls, uint32_t count);
/* Whether control `id` is on now (held, or switched on), and in `presses`
 * (optional) how many times it went from off to on since the last poll
 * (for an INSTANT control on a radio switch: how many times the switch was
 * flipped, either way): read it every frame and act on presses, so a tap
 * shorter than a frame is never lost. The first reading of a radio switch
 * is where it is, not a press. Keys only count while the overlay is closed. */
FPV_API int fpv_control_poll(uint32_t id, uint32_t *presses);

/* ===========================================================================
 * Overlay (Dear ImGui, rendered by the host)
 *
 * libfpv owns an ImGui context and returns backend-agnostic draw data. The
 * host draws it with its own renderer (snippets for D3D11, D3D12, OpenGL and
 * Vulkan in docs/renderers/). While the overlay is open,
 * fpv_overlay_wants_input() is non-zero and the game should ignore mouse
 * and keyboard.
 * ======================================================================== */

typedef struct fpv_draw_vertex {
    float pos[2];       /* pixels, origin top-left */
    float uv[2];
    uint32_t color;     /* RGBA8, R in the lowest byte (ImGui's IM_COL32) */
} fpv_draw_vertex;

typedef struct fpv_draw_cmd {
    float clip_rect[4];      /* x1, y1, x2, y2 in pixels */
    uint64_t texture_id;     /* FPV_TEXTURE_* */
    uint32_t index_offset;   /* into the list's index buffer */
    uint32_t index_count;
    uint32_t vertex_offset;  /* added to each index */
} fpv_draw_cmd;

typedef struct fpv_draw_list {
    const fpv_draw_vertex *vertices;
    uint32_t vertex_count;
    const uint32_t *indices;
    uint32_t index_count;
    const fpv_draw_cmd *commands;
    uint32_t command_count;
} fpv_draw_list;

typedef struct fpv_draw_data {
    float display_size[2];
    uint32_t list_count;
    const fpv_draw_list *lists;
    uint32_t total_vertex_count;
    uint32_t total_index_count;
} fpv_draw_data;

/* Texture ids that can appear in draw commands. */
#define FPV_TEXTURE_OVERLAY_FONT 1u
#define FPV_TEXTURE_OSD_FONT 2u
/* Since libfpv 1.10.0: the HD OSD font (an HD canvas, fpv_frame.osd_canvas),
 * smooth anti-aliased glyphs: sample it with linear filtering. libfpv draws
 * with it only once the host asked for it with fpv_texture_get (do so when
 * the renderer starts): until then an HD canvas is drawn with
 * FPV_TEXTURE_OSD_FONT, so a renderer that knows only ids 1 and 2 keeps
 * working. */
#define FPV_TEXTURE_OSD_FONT_HD 3u

typedef struct fpv_texture {
    uint32_t width;
    uint32_t height;
    const uint8_t *rgba;     /* width * height * 4 bytes, straight alpha */
    uint32_t revision;       /* re-upload when it changes */
} fpv_texture;

FPV_API fpv_result fpv_texture_get(uint64_t texture_id, fpv_texture *out);

FPV_API void fpv_overlay_set_open(int open);
FPV_API int fpv_overlay_is_open(void);
FPV_API int fpv_overlay_wants_input(void);
/* Non-zero while a text field of the open overlay has the focus (the
 * Betaflight CLI, a name): a host without a physical keyboard shows its
 * on-screen keyboard then, and types its text in with fpv_overlay_text
 * (and FPV_KEY_ENTER to submit a CLI line). */
FPV_API int fpv_overlay_wants_text(void);
/* Key that toggles the overlay (default FPV_KEY_F8). Players can rebind it
 * in the overlay; the host does not need to handle it. FPV_KEY_ESCAPE also
 * closes the overlay (after any open popup or text field): if Esc opens the
 * game's own pause menu, hide it from the game while fpv_overlay_is_open(). */
FPV_API void fpv_overlay_set_toggle_key(int key);

/* width/height in the coordinates mouse positions use (window points), and
 * ui_scale the OS content scale in those coordinates (1.0 on a Retina Mac,
 * 1.5 at Windows 150%), not the framebuffer/window pixel ratio. */
FPV_API void fpv_overlay_set_display(float width, float height, float ui_scale);
/* Embedded: the overlay fills the whole display area with no title bar,
 * border or close button, for a host that shows it inside its own panel
 * (for example ReShade's add-on settings). Off by default: a movable window. */
FPV_API void fpv_overlay_set_embedded(int embedded);
FPV_API void fpv_overlay_mouse_move(float x, float y);
FPV_API void fpv_overlay_mouse_button(int button, int down);   /* 0 left, 1 right, 2 middle */
FPV_API void fpv_overlay_mouse_wheel(float dx, float dy);
FPV_API void fpv_overlay_text(const char *utf8);

/* Host buttons, drawn in the overlay's Fly tab (for example "Move the player
 * here"). `id` is the host's choice (non-zero); setting a NULL or empty label
 * removes the button. Clicks are queued: fpv_overlay_poll_action() returns
 * the id of the next clicked button, or 0. Any thread. */
FPV_API void fpv_overlay_set_action(uint32_t id, const char *label);
FPV_API uint32_t fpv_overlay_poll_action(void);

/* Builds the overlay for this frame. Returns NULL when there is nothing to
 * draw. Call it every frame, also while the overlay is closed: the
 * collision view (F8 > Camera & sound) and the one-time hints draw with it
 * closed. Valid until the next call.
 *
 * Split builds: when fpv_global_init failed because the libfpv runtime has
 * no libfpv-server for this version, the overlay still renders a dialog
 * telling the player to install or update the runtime. Keep calling this,
 * fpv_texture_get(FPV_TEXTURE_OVERLAY_FONT) and the input functions above
 * to show it; fpv_overlay_wants_input() is non-zero while it is up. */
FPV_API const fpv_draw_data *fpv_overlay_render(float frame_dt);

/* The overlay's notices. The hints show once each, the first time their
 * situation has gone on long enough to be in the player's way, until the
 * player acknowledges them in the overlay. */
enum fpv_overlay_notice {
    /* "Lost signal?": the simulated RC link dropped into failsafe, or the
     * picture is gone (analog snow, digital frozen or in blocks). */
    FPV_OVERLAY_NOTICE_SIGNAL_LOST = 1,
    /* Split builds: the libfpv runtime must be installed or updated. */
    FPV_OVERLAY_NOTICE_RUNTIME_MISSING = 2,
    /* "Won't arm?": the arm switch held on, or flipped again and again,
     * while Betaflight refuses to arm; with its reasons. */
    FPV_OVERLAY_NOTICE_ARMING = 3,
    /* "Upside down?": lying on its back; turtle mode or Respawn. */
    FPV_OVERLAY_NOTICE_UPSIDE_DOWN = 4,
    /* "Crashed": broken props or a burned motor; Repair. */
    FPV_OVERLAY_NOTICE_CRASHED = 5,
    /* "Battery empty?": the pack drained flat; Repair. */
    FPV_OVERLAY_NOTICE_BATTERY_EMPTY = 6,
    /* "Take the goggles off": 3 s back in FPV after the player went
     * through the chase and LOS views (fpv_set_view) without ever using
     * FPV_VIEW_PILOT; the game's pilot view key (F on PC). */
    FPV_OVERLAY_NOTICE_PILOT_VIEW = 7,
    /* "No respawns": cheats are off (fpv_cheats_set_support) and the player
     * asked for a respawn or a repair. The game shows it with
     * fpv_overlay_show_notice when its respawn key is pressed: the drone
     * has to be blown up or abandoned, then a new one launched. */
    FPV_OVERLAY_NOTICE_NO_RESPAWN = 8,
    /* "Drone abandoned": cheats are off and the game just abandoned the
     * drone (its launch key, F7 on PC, pressed while flying, or its
     * respawn key held): the drone lost its radio link, dropped, and stays
     * where it fell; the launch key launches a new one where the pilot
     * stands. The game shows it with fpv_overlay_show_notice. */
    FPV_OVERLAY_NOTICE_ABANDONED = 10,
    /* "Did you know": the drone can be tuned in the real Betaflight
     * Configurator (F8 > Configurator). 1 s after the overlay is closed for
     * the first time in a session; never where the Configurator can't
     * connect (web builds, FPV_INIT_NO_CONFIGURATOR). */
    FPV_OVERLAY_NOTICE_CONFIGURATOR = 11,
    /* "Bomb switches": the game's radio setup includes them
     * (fpv_kamikaze_set_bomb_switch_setup), and the radio in use is set up
     * without them. */
    FPV_OVERLAY_NOTICE_BOMB_SWITCHES = 9
};
/* Shows a notice for a few seconds, as the hints show, from the game's own
 * event (FPV_OVERLAY_NOTICE_NO_RESPAWN on its respawn key,
 * FPV_OVERLAY_NOTICE_ABANDONED when it abandons the drone). Unlike the
 * hints it shows every time, whether the player saw it before or not. */
FPV_API void fpv_overlay_show_notice(int notice);
/* Shows a notice (fpv_overlay_notice) now, whether the player saw it
 * before or not: for testing how the game draws it and passes it input. */
FPV_API void fpv_overlay_preview_notice(int notice);

/* ===========================================================================
 * OSD
 * ======================================================================== */

/* The look follows the quad's video system (its VTX preset), not the style:
 * an analog OSD chip's font, or an HD system's canvas in the goggles' own
 * font. Before libfpv 1.10.0 FPV_OSD_STYLE_HD drew the analog grid in a
 * bolder font; it is now the same as FPV_OSD_STYLE_ANALOG. */
typedef enum fpv_osd_style {
    FPV_OSD_STYLE_ANALOG = 0,
    FPV_OSD_STYLE_HD = 1  /* deprecated: same as FPV_OSD_STYLE_ANALOG */
} fpv_osd_style;

/* Quads for the current OSD canvas, scaled to fill a viewport of width x
 * height pixels at the aspect the goggles show it at, centred, so the OSD
 * keeps the proportions it has inside the video feed. Draw it with the
 * overlay renderer.
 *   Analog: a quad per glyph of FPV_TEXTURE_OSD_FONT; the viewport at the
 *   aspect the goggles show the camera's signal at
 *   (fpv_video_feed.display_aspect: 4:3, or 3:2 for a 4:3 camera shown as
 *   a 720 x 480 DVR does).
 *   HD (osd_canvas_cols > 30): the goggles' 16:9 screen, a quad per glyph of
 *   FPV_TEXTURE_OSD_FONT_HD (see there; FPV_TEXTURE_OSD_FONT before the host
 *   asked for it). */
FPV_API const fpv_draw_data *fpv_osd_draw_data(const fpv_frame *frame, float width, float height,
                                              fpv_osd_style style);
/* Alternatively, rasterises the OSD into an RGBA buffer (CPU). */
FPV_API fpv_result fpv_osd_render_rgba(const fpv_frame *frame, uint8_t *rgba, uint32_t width,
                                       uint32_t height, uint32_t stride_bytes, fpv_osd_style style);

/* The FPV camera's vertical field of view in degrees: the player's setting
 * (the overlay's Camera page), the camera's own measured lens ("Real camera
 * lens" there, on by default) or the quad preset's. The setter takes 60 to
 * 150, turns that lens off and saves both in settings.json; 0 goes back to
 * the camera's or the preset's. Any thread. */
FPV_API float fpv_camera_get_fov(void);
FPV_API fpv_result fpv_camera_set_fov(float degrees);

/* ===========================================================================
 * Audio
 * ======================================================================== */

/* Optional built-in drone sound: the motors and Betaflight's beeper. Pull
 * interleaved float samples from your audio thread; returns the number of
 * frames written (always `frames`). Heard onboard or from the pilot (with
 * distance, walls in between, Doppler, the ground's reflection and echoes,
 * and in stereo its side, left or right, and whether it is behind the ear),
 * see fpv_set_view and docs/INTEGRATION.md#audio. `channels`: 2 = stereo
 * (left, right; the default), 1 = a mono mix, more = channels 3 and up
 * silent. */
FPV_API fpv_result fpv_audio_configure(uint32_t sample_rate, uint32_t channels);
FPV_API uint32_t fpv_audio_read(float *out, uint32_t frames);
/* The motors, with the beeper switch's beeps: those come from the motors
 * (DShot beacon), so muting the beeper never hides a lost drone. 0..2. */
FPV_API void fpv_audio_set_volume(float volume);
/* Betaflight's other beeps (arming, low battery, failsafe...). 0..2. */
FPV_API void fpv_audio_set_beep_volume(float volume);
/* Wind noise: the air over the onboard camera's microphone, as a real
 * quad's DVR records it. Heard onboard only; it follows the airspeed
 * through the wind (fpv_wind_set) and the props' downwash. 0..2. */
FPV_API void fpv_audio_set_wind_noise_volume(float volume);
/* The impact sound, off by default: a short crash sound each time the drone
 * hits something (frame.impacts, from about 1 m/s, at most every 80 ms): a
 * thump of the quad's mass with the clatter of its frame and parts, and
 * the blades' chop for a prop strike, pitched by the quad's size,
 * heard where the drone is (onboard or from the pilot, with the motors and
 * at their volume), in replays too. For games with no fitting collision
 * sound of their own to play at the impact point; a game that plays its own
 * leaves it off. See docs/INTEGRATION.md#sound-effects-for-the-games-reactions. */
FPV_API void fpv_audio_set_impact_sound(int on);
/* The ear when the drone is heard from the pilot: host coords and rotation
 * (like a camera's); the drone is panned to where it is from there. What
 * the game passes depends on the view:
 * - FPV_VIEW_PILOT: its own camera, so the drone is heard as the game hears
 *   everything else, from where the picture is.
 * - FPV_VIEW_FPV and FPV_VIEW_CHASE (heard from the pilot only when the
 *   player chose "the pilot"): the pilot character, their head facing the
 *   way their body faces, level, not a camera away from them (a
 *   first-person game's camera is the head). While an animation turns
 *   the character to watch the drone, the facing they had before it.
 * - FPV_VIEW_LOS: unused, libfpv hears from its LOS camera (the pilot's
 *   eyes turned to the drone, so it is ahead as on the screen).
 * NULL position (the default) = 1.6 m above pilot_position, facing north
 * (the host's forward axis), for a pilot with no character: a drone west
 * of them is heard on the left, one south of them behind. See
 * docs/INTEGRATION.md#audio. */
FPV_API void fpv_audio_set_listener(const float position[3], const float rotation[4]);

/* ===========================================================================
 * Configuration
 * ======================================================================== */

/* Runs Betaflight CLI commands (newline separated) and returns the output.
 * "save" is applied without reboot. "defaults", "exit", "bl", "dfu" and
 * "msc" are refused. Returns FPV_ERROR_BUSY while the Configurator is in
 * CLI mode. */
FPV_API fpv_result fpv_cli_exec(const char *commands, char **out_output);

/* Betaflight's 8 debug values, as `debug_mode` (set with fpv_cli_exec) makes
 * them: what the blackbox records as debug[0..7]. A diagnostic: with
 * RPM_FILTER they are each motor's frequency in Hz, with GYRO_FILTERED the
 * filtered gyro in deg/s. The value of the last simulation step. */
FPV_API fpv_result fpv_betaflight_debug(int16_t out_values[8]);

/* Imports a real quad's `diff all` (or `dump`): drops hardware-specific
 * lines, sets DShot600 with bidirectional DShot and ARM on AUX1 (other
 * modes kept on AUX2-4), applies
 * the rest and saves. `out_report` (optional) lists what was skipped and
 * why. */
FPV_API fpv_result fpv_import_betaflight_diff(const char *diff_text, char **out_report);

/* The game's own `diff all` (cleaned up like fpv_import_betaflight_diff),
 * applied on top of libfpv's setup and a preset's tune whenever libfpv
 * creates a drone's Betaflight configuration: the first flight of each
 * drone, and after the player resets it in the overlay (F8 > Drone).
 * Existing configurations are left alone. Call it before fpv_global_init
 * to cover the drone that init creates; NULL or "" clears it. */
FPV_API void fpv_set_default_betaflight_diff(const char *diff_text);

/* Physical presets (frame, motor, prop, battery, camera). */
FPV_API uint32_t fpv_preset_count(void);
FPV_API const char *fpv_preset_name(uint32_t index);
/* Directory where JSON presets are read from (copied there on first run). */
FPV_API const char *fpv_preset_directory(void);

typedef struct fpv_configurator_info {
    uint32_t struct_size;
    int enabled;
    int port;
    int client_count;
    char url[64];           /* "ws://localhost:5761"; on the PS Vita the player
                               opens the port from the overlay, on the local
                               network ("ws://192.168.1.20:5761"), and url is
                               "" until then */
} fpv_configurator_info;

FPV_API fpv_result fpv_configurator_get_info(fpv_configurator_info *info);

#ifdef __cplusplus
}
#endif

#endif /* LIBFPV_H */
