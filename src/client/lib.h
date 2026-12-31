// libfpv - global library state shared by the C API implementation.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <cstdint>

#include "config/preset.h"
#include "input/input.h"
#include "libfpv.h"
#include "fpv_math.h"
#include "replay/recorder.h"
#include "replay/recording.h"
#include "simapi/portal.h"
#include "simapi/server.h"
#include "simapi/state.h"
#include "util/clock.h"
#include "util/time_on_sticks.h"
#include "video/video_link.h"
#include "world/collision.h"
#include "world/wind.h"

struct fpv_drone {
    uint32_t magic;
};

namespace fpv {

class Overlay;
class OsdRenderer;
class AudioSynth;

// Where the drone is heard from (F8 > Camera & sound). Auto: onboard in the
// FPV and chase views, from the pilot in the LOS and pilot views.
enum class HearFrom { Auto = 0, Drone = 1, Pilot = 2 };

// Settings::gravityScales' range (the overlay slider's, loadSettings clamps to it)
constexpr float kGravityScaleMin = 0.5f, kGravityScaleMax = 2.0f;

// What a flight profile holds (D68): everything here changes with it. A
// field added here also goes into readFlight and writeFlight (api.cpp).
struct FlightSettings {
    std::string preset;          // file name of the selected preset
    float audioVolume = 0.1f;  // the motors, with the beeper switch's beeps (DShot beacon)
    float beepVolume = 0.1f;   // Betaflight's other beeps
    float windNoiseVolume = 0.1f;  // the air over the onboard camera's mic
    HearFrom hearFrom = HearFrom::Auto;
    // camera overrides (< 0 = use the preset's value)
    float cameraUptilt = -1, cameraFov = -1;
    float cameraFisheye = 0.5f;  // lens strength 0..1, 0 = off (the preset's own k1/k2)
    // the camera model's measured lens instead of the two above, where the
    // picture is drawn at the camera's resolution and aspect (usesRealLens)
    bool cameraRealLens = true;
    // the video feed post-process (frame.video_feed), on by default in games that draw it
    bool videoNoise = true;        // the link's noise
    bool videoResolution = true;   // the camera's resolution and aspect
    bool windEnabled = true;  // the game's wind, sources and blasts move the air
    float windStrength = 1.0f;  // scales the weather's wind, 0..2
    bool batteryDrain = true;   // off: FPV_SIM_NO_BATTERY_DRAIN
    bool damage = true;         // off: FPV_SIM_NO_DAMAGE
    // the RC link (fpv_rc_link_*, D36): on by default; off = a perfect link
    bool rcLink = true;
    int rcLinkMode = FPV_RC_LINK_2G4_500HZ;
    int rcLinkMaxPowerMw = 1000;
    bool rcLinkDynamic = true;
    // "Keep the pilot in range" (D67), see Lib::LinkPilot
    bool keepPilotInRange = false;
};

struct FlightProfile {
    uint32_t id = 1;  // its control's (kFlightProfileControl), kept by a rename
    std::string name = "Default";
    FlightSettings saved;  // stale for the active one: Settings has its values
};
constexpr size_t kMaxFlightProfiles = 16;
constexpr size_t kFlightProfileName = 32;  // bytes, with the final 0

// The FlightSettings part is the active profile's, live.
struct Settings : FlightSettings {
    std::vector<FlightProfile> profiles{FlightProfile{}};  // never empty
    size_t profile = 0;                                    // the active one
    int overlayToggleKey = FPV_KEY_F8;
    bool chaseSmoothing = true;
    // Chase camera: metres behind and above the drone, and how fast it follows
    // (1/s). loadSettings clamps them to the overlay sliders' ranges.
    float chaseDistance = 1.3f, chaseHeight = 0.45f, chaseFollow = 6.0f;
    KeyboardHover keyboardHover = KeyboardHover::Auto;  // automatic hover throttle, see InputManager
    float keyboardThrottleExpo = kDefaultKeyboardThrottleExpo;  // 1/s, see InputManager
    float keyboardYawExpo = kDefaultKeyboardYawExpo;            // 1/s, see InputManager
    // "Gravity feel" (D54): each drone's factor on the game's gravity, 0.5..2,
    // by preset file name (a floaty quad drops faster above 1); absent = 1
    std::map<std::string, float> gravityScales;
    bool bootLogoOnSpawn = false;  // Betaflight's boot logo on every spawn (Configurator tab)
    // the player's "Enable cheats" (fpv_cheats_*), shown only in games that
    // have cheats; off by default
    bool cheats = false;
    // the pilot character (fpv_pilot_*): the player's choices, applied
    // only where the game supports them; distances in metres, < 0 = the game's
    bool pilotStandIn = true, pilotPose = true;
    float standInDistance = -1, standInReturnDistance = -1;
    // the player's keys for game controls (fpv_controls_set), by name; 0 = no key
    std::map<std::string, int> controlKeys;
    // the overlay's one-time hints the player acknowledged (overlay.cpp,
    // kHint*); "Reset everything" brings them back
    std::vector<std::string> hintsSeen;
    // flight recording and replay (F8 > Replay, D52): the recorder, its ring
    // buffer's minutes and the folder's size limit; the replay's camera
    // (fpv_camera_kind: the goggles' or the free one)
    bool recordFlights = true;
#if defined(__EMSCRIPTEN__) || defined(__vita__)
    float recordMemoryMinutes = 5;
#else
    float recordMemoryMinutes = 10;
#endif
    int recordDiskMb = 200;
    int replayCamera = FPV_CAMERA_FPV;
    float freeCameraSpeed = 10;  // m/s at full stick (the replay's free camera)
    float freeMouse = 1;         // its mouse look, x 0.003 rad a pixel
    // fpv_kamikaze_config, internal units (seconds, m/s, kg, metres)
    float kamikazeArmingDelay = 0.0f, kamikazeMinImpactSpeed = 0.25f;
    float kamikazePayloadKg = -1.0f, kamikazePayloadDrop = -1.0f;  // < 0 = automatic
    float kamikazeEndingDuration = 2.0f;  // the game's ending view after a detonation, s
    float kamikazeIgnitionDelay = 0.075f;  // s from the boom command (impact, explode switch) to the blast
    // the player's ending view / then (fpv_kamikaze_ending_*), -1 = the host's default
    int kamikazeEndingView = -1, kamikazeEndingThen = -1;
    bool kamikazeOsd = true;
    // file names of the quads (presets) that carry the bomb
    // (fpv_kamikaze_set_installed, overlay); none by default
    std::vector<std::string> kamikazeInstalled;
};

struct Lib {
    std::recursive_mutex mutex;  // serialises the public API
    bool initialized = false;
    bool everInitialized = false;
    fpv_global_config config{};
    std::string dataDir, presetDir, eepromDir;
    // fpv_global_config.host_*: About tab; hostName (short) also names the recordings folder
    std::string hostName, hostBuild, hostUrl, hostTitle;
    CoordConverter conv;

    // The client's collision world (the host's meshes, for its own rays);
    // the server mirrors every change.
    CollisionWorld world;
    // Surface moves wait for the host's clock to say when they are for
    // (D39): with FPV_TIMING_MANUAL the next fpv_step (a lockstep host moves
    // its surfaces for the time the coming step ends at), threaded the next
    // fpv_drone_tick (a game moves them for the frame it then ticks). Read
    // against the simulation's clock instead, a few ms of jitter at 36 m/s
    // were centimetres, and the surface had to be smoothed into lagging.
    std::vector<std::pair<uint32_t, RigidTransform>> pendingMoves;
    // Manual: the host's clock (the sum of its fpv_step lengths) and its
    // offset to the simulation's, which steps in whole sim_rate_hz steps.
    double manualClock = 0, manualOffset = 0;
    bool manualClockSet = false;
    // Threaded: the frames' clock (the sum of fpv_drone_tick's frame_dt),
    // where it puts this frame on the simulation's clock, and how fast the
    // simulation runs against it (a time scale), from the last second.
    struct FrameClock {
        bool set = false;
        double host = 0, stamp = 0, rate = 1;
        std::vector<std::pair<double, double>> history;  // (host, sim)
    } frameClock;
    InputManager input;
    // The simulation: Betaflight, the flight model, the real-time loop
    // (simapi/server.h). Never reached any other way. Split builds run it
    // in libfpv-server, started on first use.
#if defined(LIBFPV_SPLIT_PROCESS)
    std::unique_ptr<Server> server = createRemoteServer(input);
#else
    std::unique_ptr<Server> server = createLocalServer(input, &world);
#endif
    // Betaflight's arming disable flag names by bit (from the server at init)
    std::vector<std::string> armingFlagNames;

    std::vector<DronePreset> presets;
    std::string defaultDiff;  // fpv_set_default_betaflight_diff, applied to new EEPROMs
    int presetIndex = 0;
    Settings settings;

    fpv_drone drone{0};
    bool impactSound = false;   // fpv_audio_set_impact_sound
    double lastKnock = -1e9;    // sim time of the last knock
    float lastKnockStrength = 0;
    Vec3 spawnPos;  // internal frame, for "Respawn"
    Quat spawnRot;
    // After the overlay's Respawn: the drone is held at the spawn point until
    // the game's collision shows ground there (FPV_DRONE_WAITING_FOR_GROUND)
    struct GroundHold {
        bool active = false;
        Vec3 pos;  // the frame's bottom, internal frame
        Quat rot;
        double since = 0;  // wallSeconds()
        // Held where a replay left the live drone (not the overlay's
        // Respawn): no time limit, and the pilot arming lets it go.
        bool afterReplay = false;
    } groundHold;
    // The live drone when a replay (not a ghost) started: whether a ray down
    // found ground under it then, while its world was still loaded. When the
    // replay ends, a drone that had ground is held there until the ground is
    // back (the game streamed its world to the replay meanwhile).
    struct BeforeReplay {
        bool seen = false;    // a replay is playing and this was taken
        bool ground = false;
        Vec3 pos;  // the frame's bottom, internal frame
        Quat rot;
    } beforeReplay;
    Vec3 pilotPos;  // where the pilot stands (spawn, fpv_drone_set_pilot_position)
    // The virtual pilot of "Keep the pilot in range" (frame.cpp, D67): the
    // other end of the video and RC links, and the OSD's home. Everything
    // else uses pilotPos.
    struct LinkPilot {
        bool on = false;    // the option is in effect
        bool away = false;  // at `pos`, not with the real pilot
        Vec3 pos;           // the feet, internal frame
        double movedAt = -1e9;     // simulation time
        double nextCheck = 0;      // whether the real pilot is in range again
        int inRange = 0;           // checks in a row that said so
    } linkPilot;
    Vec3 linkPilotPos() const { return linkPilot.away ? linkPilot.pos : pilotPos; }
    // The home point: the game's (fpv_gps_set_home), and what the server has.
    struct HomePoint {
        bool set = false;
        Vec3 pos;
        bool sentSet = false;
        Vec3 sentPos;
        bool wasArmed = false;
        Vec3 armedAt;  // Betaflight's own home, to give back after the virtual pilot's
    } home;
    bool droneExists = false;
    // the uptilt changed in flight: Betaflight's copy follows when disarmed
    bool cameraAnglePending = false;
    std::vector<ControlDesc> gameControls;  // fpv_controls_set's

    // the host's raycast: one of the two (hostRay calls whichever is set)
    fpv_raycast_fn raycast = nullptr;
    fpv_raycast_ex_fn raycastEx = nullptr;
    void *raycastUser = nullptr;
    // The overlay's session switches: never saved, back to these at every
    // fpv_global_init.
    bool collisionsOff = false;  // "Disable collisions", as ticked (effCollisionsOff)
    bool osdEditing = false;     // "Allow editing" in the OSD tab
    // What is in effect (applyCollisions). Off, the host's raycast counts as
    // not there and is never called.
    bool collisionsOn = true;
    bool hasHostRaycast() const { return collisionsOn && (raycast || raycastEx); }
    // One host ray (host units); false on a miss. out.flags is 0 from the
    // plain callback.
    bool hostRay(const float origin[3], const float dir[3], float maxDist, fpv_raycast_hit_ex &out) const {
        out = fpv_raycast_hit_ex{};
        out.struct_size = sizeof out;
        if (!collisionsOn) return false;
        if (raycastEx) return raycastEx(raycastUser, origin, dir, maxDist, &out) != 0;
        if (raycast) return raycast(raycastUser, origin, dir, maxDist, &out.hit) != 0;
        return false;
    }
    // This tick's frame on the simulation's clock (what the surface moves
    // made before it are for, D39): the time the host's raycast poses are
    // for. Set by fpv_drone_tick.
    double frameStamp = 0;
    // the video link's obstruction probe through the host raycast, one ray
    // per fpv_drone_tick (frame.cpp, D34)
    struct HostVideoProbe {
        uint32_t slot = 0;
        bool centre = false;
        float tNear = 0, tFar = 0;
        int offsets = 0;
        bool on = false;  // a result was handed to the simulation
    } hostVideoProbe;

    // wind from the game (fpv_wind_*), internal units; probed and handed to
    // the simulation in fpv_drone_tick
    bool windSet = false;
    WindAmbient windAmbient;
    std::vector<WindSource> windSources;
    WindProbe windProbe;

    // the pilot character (fpv_pilot_set_support): what the game can do and
    // its default stand-in distances, metres
    uint32_t pilotFeatures = 0;
    float pilotStandInDefault = 20, pilotReturnDefault = 10;

    // cheats (fpv_cheats_set_support): fpv_cheats_flags, 0 = the game has none
    uint32_t cheatsFlags = 0;
    // the game uses the kamikaze feature (FPV_INIT_KAMIKAZE); without it
    // everything about it is off and hidden
    bool kamikaze = false;
    // no kamikaze, but a tab that points to the mod's Kamikaze version
    // (FPV_INIT_KAMIKAZE_PROMOTE)
    bool kamikazePromote = false;
    // the full radio setup asks for the bomb switches (fpv_kamikaze_set_bomb_switch_setup)
    bool bombSwitchSetup = false;

    // the view the game shows (fpv_set_view) and the ear for hearing the
    // drone from the pilot (fpv_audio_set_listener), internal frame
    int view = FPV_VIEW_FPV;
    bool listenerSet = false;
    Vec3 listenerPos;
    Quat listenerRot;
    // walls between the ear and the drone, and the echoes around the ear
    // (host thread, a few times a second)
    struct HearingProbe {
        float timer = 0;
        float walls = 0;           // smoothed obstacle count
        float enclosure = 0;       // 0 open .. 1 a closed room
        float reflectors = 0;      // share of the directions with a wall near
        float echoDistance = 0;    // mean distance to those walls, m
        float roomSize = 0;        // mean distance to all surfaces probed, m
        bool valid = false;
    } hearingProbe;

    // FPV_DRONE_RADIO_ACTIVE: channels at the last movement, and its time
    float radioRest[kChannelCount] = {};
    double radioMovedAt = -1e9;

    // the goggles' feed: fading, sync, the per-line table (host thread)
    VideoFeed videoFeed;
    GoggleOsd goggleOsd;  // a digital system's OSD as its goggles receive it

    // presentation state (host thread)
    Vec3 chasePos;
    bool chaseValid = false;

    // fpv_world_set_gravity, internal frame, m/s^2; gravityUp() is against it
    Vec3 gravity{0, -9.81f, 0};
    // what the server gets: the game's gravity times the current drone's
    // factor (effGravityScale); gravityUp() doesn't change with it
    Vec3 effGravity() const;
    Vec3 gravityUp() const {
        float g = length(gravity);
        return g > 1e-6f ? gravity / -g : Vec3{0, 1, 0};
    }
    std::vector<ImpactEvent> impactScratch;

    // linked portals (fpv_portals_set), internal frame
    std::vector<PortalLink> portals;
    uint32_t seenTeleports = 0;  // the snapshot's count at the last tick
    // Where fpv_drone_create or fpv_drone_reset last placed the drone
    // (internal frame), and the latest snapshot's simTime just after. Until
    // the server steps, its snapshots still show the old drone or spot.
    Vec3 placedPos;
    Quat placedRot;
    double placedSnapTime = -1;

    // host buttons in the Fly tab (fpv_overlay_set_action)
    struct HostAction {
        uint32_t id;
        std::string label;
    };
    std::vector<HostAction> hostActions;
    std::vector<uint32_t> clickedActions;  // oldest first

    // F8 > About's "Time on sticks": armed time, here and across games
    TimeOnSticks timeOnSticks;

    // flight recording and replay (src/client/replay, D52)
    Recorder recorder;
    std::string recordLevel;                          // fpv_record_set_level
    std::vector<PoseSample> sampleScratch;            // this tick's, from the server
    std::string blackboxScratch;                      // and Betaflight's blackbox log
    // the replay fpv_drone_tick plays (F8 > Replay, fpv_replay_play)
    struct Replay {
        std::shared_ptr<Recording> rec;
        bool playing = false, paused = false;
        bool ghost = false;  // next to the live drone (fpv_replay_ghost): the simulation runs
        float speed = 1;
        double time = 0;      // seconds into the recording
        double lastSim = -1;  // the last frame's simulated time: impacts since then
        bool simPaused = false;  // the game's own pause, restored at the end
        float frameDt = 0;       // the host's frame, for the free camera (not the replay's speed)
        float sticks[kChannelCount] = {};  // the sticks now (read while the pause holds the drone)
        // the free camera: where, which way (yaw about gravity's up, pitch
        // from level), and the throttle it was started at (its "still")
        bool freeValid = false;
        Vec3 freePos;
        float freeYaw = 0, freePitch = 0, freeThrottle0 = 0;
        Vec3 freeForward, freeRight;  // its axes now (the ear's)
        // its keyboard (W A S D, Space, Ctrl, Shift, Alt: freeKey) and the
        // mouse's motion since the last frame (fpv_input_mouse_look), in pixels
        bool keys[8] = {};
        float lookX = 0, lookY = 0;
    } replay;
    // the saved recordings' headers (recordingList), and what they were read at
    std::vector<RecordingMeta> recordings;
    uint32_t recordingsChanges = 0xffffffffu;
    double recordingsScanned = -1;

    // created lazily, never destroyed (see lib())
    Overlay *overlay = nullptr;
    OsdRenderer *osd = nullptr;
    AudioSynth *audio = nullptr;

    // the endings the host can do and its defaults (fpv_kamikaze_set_ending_support)
    uint32_t kamikazeViewMask = 0x3, kamikazeThenMask = 0x7;
    uint32_t kamikazeDefaultView = 0, kamikazeDefaultThen = 0;  // SIGNAL_LOST, RESPAWN
    // the OSD the frame shows (host thread): last composed canvas (the
    // warhead's, the goggles' over a digital link) and its revision
    uint8_t shownOsd[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS] = {};
    uint32_t shownOsdRevision = 0;

    // last frame for the overlay/audio (host thread)
    fpv_frame lastFrame{};
    bool lastFrameValid = false;
    // How long each of the overlay's one-time hints' situations has lasted,
    // s (fpv_drone_tick, updateHintTimers); 0 while it is not happening.
    struct HintTimers {
        // failsafe from the simulated RC link, or the picture gone (analog
        // all static, digital frozen or in blocks)
        float signalLost = 0;
        // Betaflight refusing to arm: the arm switch held on this long, or
        // this many flips of it in a row that did not arm
        float armHeld = 0;
        int armRefusals = 0;
        float sinceArmRefusal = 0;
        bool armSwitch = false, armedThisFlip = false, refusedThisFlip = false;
        std::string armingWhy;  // arming_disable_text of the last refusal
        float upsideDown = 0;   // lying on its back
        float crashed = 0;      // FPV_DRONE_CRASHED
        float batteryEmpty = 0; // the pack drained flat
        // the pilot view hint: the views seen since FPV (1 << fpv_view),
        // s back in FPV after a chase and a LOS view (-1: not counting),
        // and whether the player took the goggles off this session
        uint32_t viewsSince = 0;
        float backInFpv = -1;
        bool pilotViewUsed = false;
    } hints;
    // Split builds: fpv_global_init found no libfpv-server for this version,
    // neither next to the library nor in the libfpv runtime. The overlay
    // still renders, to tell the player to install or update the runtime.
    bool runtimeMissing = false;
};

Lib &lib();

// Threaded timing: applies the surface moves held since the last tick,
// stamped for the frame (`frame`: from fpv_drone_tick, frameDt its frame_dt;
// otherwise now, the frame clock restarting).
void applySurfaceMoves(double frameDt, bool frame);

// Errors
fpv_result setError(fpv_result r, const char *fmt, ...);
void clearError();

// `size` is the fpv_frame of a game built for a kamikaze libfpv before 1.13.0
// (another layout), and the error to give it (frame.cpp).
bool oldKamikazeFrame(uint32_t size);
extern const char *const kOldKamikazeFrame;

// Settings persistence (data dir/settings.json)
void loadSettings();
void saveSettings();

// Preset handling, called with the API mutex held.
const DronePreset &currentPreset();
// presetOsdTarget, with the warhead state's element in a kamikaze game.
OsdTarget currentOsdTarget();
// Betaflight's fpv_mix_degrees from the camera uptilt setting (the CLI
// through the server). Saving suspends RX briefly: disarm first.
void syncBetaflightCameraAngle();
// The OSD rows the current quad's video shows (13 when its camera preset asks
// for NTSC's 13 rows, an HD canvas's rows, else FPV_OSD_ROWS).
int osdVisibleRows();
// The frame's OSD: the canvas's cells (cols x rows in rows of
// FPV_OSD_MAX_COLS; nullptr: blank), its size, and `osd`, its top left.
void setOsdCanvas(fpv_frame &f, const uint8_t *canvas, int cols, int rows);
// The current quad has an analog NTSC camera: 240 lines a field.
bool osdNtscLines();
// The analog OSD's box, width / height: the aspect the goggles show an analog
// camera's signal at (its display aspect), 4:3 on digital links.
float osdAspect();
int findPreset(const std::string &key);  // its index in Lib::presets, or -1
fpv_result selectPreset(const std::string &nameOrFile, bool applyToFlight);
// Erases the current quad's Betaflight EEPROM and restores its shipped preset
// files, so it flies on libfpv's own configuration again. Disarm first.
fpv_result resetCurrentPreset();
// Puts every libfpv setting back as on first launch: settings, radio
// mappings, every quad's EEPROM and the shipped preset files (players' own
// presets are kept). Disarm first.
fpv_result resetEverything();

// Pushes the kamikaze settings to the warhead and the flight model, the
// bomb as the current quad has it.
void applyKamikazeSettings();
// The current quad carries the bomb (Settings::kamikazeInstalled, only with
// FPV_INIT_KAMIKAZE).
bool kamikazeInstalledOnCurrent();
// Cheats are off and the game puts the bomb on every quad (FPV_CHEATS_BOMB_ALWAYS).
bool kamikazeBombForced();
// The endings the overlay offers: the host's, less what cheats lock.
uint32_t kamikazeViewMask();
uint32_t kamikazeThenMask();
// The ending view / then in effect: the player's choice if the host
// supports it (and cheats allow it), else the host's default
// (fpv_kamikaze_ending_*).
uint32_t kamikazeEndingView();
uint32_t kamikazeEndingThen();

// --- flight recording and replay (api_replay.cpp, D52) ---------------------------
// libfpv's own game control: the player's "Save flight" on a key or a
// radio switch (F8 > Controls), next to the game's (fpv_controls_set).
constexpr uint32_t kSaveFlightControl = 0xF9F05AFEu;
// The game's controls with libfpv's own after them.
void applyControls(const std::vector<ControlDesc> &game);
// The same after the flight profiles changed.
void refreshControls();
// Flight profiles (api_profiles.cpp, D68): each has a control of libfpv's
// own, for a key or a radio switch, once there are two.
constexpr uint32_t kFlightProfileControl = 0xF9F10000u;  // + FlightProfile::id
constexpr const char *kFlightProfilePrefix = "libfpv.flight_profile.";
// Why the active profile can't change to the one at `index` now, or "".
std::string flightProfileBlocked(size_t index);
// Switches; false when blocked. `note`: why, or what didn't come with it.
bool switchFlightProfile(size_t index, std::string &note);
// A copy of the active one, and switches to it.
void addFlightProfile(const std::string &name);
void renameFlightProfile(size_t index, const std::string &name);
// Not the last one. The active one: switches to its neighbour first.
bool deleteFlightProfile(size_t index, std::string &note);
// The players' shortcuts, every tick and overlay frame.
void pollFlightProfiles();
// The recorder's folder and limits from the settings.
void applyRecorderSettings();
// The replay's camera (fpv_camera_kind): the player's choice (NULL) or the
// game's options.
int replayCamera(const fpv_replay_options *o);
// fpv_drone_tick's parts: the recorder's frame, and a replay's frame in
// place of the simulation's.
void recordLiveFrame(const FlightSnapshot &cur, const fpv_frame &f, const AudioParams &audio, Vec3 camOffset,
                     float uptiltRad);
void replayTick(float frameDt, fpv_frame &f);
// A ghost's pose into a live frame (frame.ghost), its clock on.
void ghostTick(float frameDt, fpv_frame &f);
// The replay is seen through the free camera (its keys and mouse are its).
bool freeCameraActive();
// Cheats are off and the live drone is armed: no replay (it would pause it).
bool replayLockedByCheats();
// A key for the free camera: its index in Replay::keys, -1 if not one.
int freeKey(int key);
void stopReplay();
// The saved recordings, newest first (headers only; read again when files
// change, or `rescan`).
const std::vector<RecordingMeta> &recordingList(bool rescan);
// Keeps a saved flight from the size limit ("-kept" in its name): the
// recorder's last one through Recorder::save, any other renamed. Its new
// path, or "" (error set).
std::string keepRecording(const std::string &path, std::string &error);
// Names a saved flight (in its header) and keeps it. Its new path, or "".
std::string renameRecording(const std::string &path, const std::string &title, std::string &error);
// A host-convention camera from internal position and look vectors (frame.cpp).
void makeCamera(fpv_camera &c, Vec3 pos, Vec3 fwd, Vec3 up, float fovY, float aspect, float nearM);

// Cheats (fpv_cheats_*). cheatsLocked: the game has cheats and the player
// has them off, so the settings below read as the real thing whatever the
// player chose (their choices stay saved). Use these, not Settings, wherever
// a setting takes effect.
bool cheatsLocked();
bool effBatteryDrain();
bool effDamage();
bool effRcLink();
bool effWindEnabled();
float effWindStrength();
float effGravityScale();
bool effVideoNoise();
bool effVideoResolution();
bool effCollisionsOff();
bool effKeepPilotInRange();
// The virtual pilot goes back to the real one (frame.cpp).
void resetLinkPilot();
// Sends the home point in effect to the server, if it changed.
void applyHome();
// After effCollisionsOff may have changed: the collision worlds follow it.
void applyCollisions();
// The FPV view goes through the camera model's measured lens (D64).
bool usesRealLens();
// The vertical field of view the FPV picture shows, degrees.
float shownFovY();
// Cheats changed (or the game's support): re-apply what they lock.
void applyCheats();

constexpr float kPilotEarHeight = 1.6f;  // m above the pilot's feet: the LOS eye and the ear

// Hearing the drone (frame.cpp, api_present.cpp): from the pilot (the
// player's setting and the view), the ear's position, and whether the host
// pulls any sound at all (no probes otherwise).
bool hearsFromPilot();
Vec3 earPosition();
// The pilot's facing when the game sets no listener (internal frame): north,
// level against `up`. The ear's forward and right.
void pilotFacing(Vec3 up, Vec3 &fwd, Vec3 &right);
// The impact sound (fpv_audio_set_impact_sound, D59): a knock for the
// strongest of this frame's impacts (internal m/s), at most every 80 ms
// (api_present.cpp). `simTime` paces it.
void knockForImpacts(const fpv_impact *impacts, uint32_t count, double simTime);
bool audioPulled();

// The host's raycast hits around the drone as collision planes (frame.cpp).
void refreshRaycastProxies(const FlightSnapshot &s);
// Puts the drone at the frame's bottom `pos` again, still, as fpv_drone_reset
// does, without a replay marker (api.cpp). For the ground hold.
void placeDrone(Vec3 pos, Quat rot);
// The frame's bottom (what placeDrone and fpv_drone_reset take) under a
// snapshot's centre pose, and the host's collision planes cast afresh around
// a drone at `bottom` (api.cpp).
Vec3 bottomUnder(Vec3 centre, Quat rot);
void planesAround(Vec3 bottom, Quat rot);

// Pushes the simulation options (battery drain, damage) to the flight model.
void applySimOptions();

// Runs a CLI script on the simulation thread.
CliResult runCli(const std::string &script, std::string &output);

}  // namespace fpv
