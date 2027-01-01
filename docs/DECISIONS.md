# libfpv design decisions

This is the log of decisions not fixed by the original brief. Each entry
gives the decision, why it was made and what it would take to reverse it.
Newest entries go at the bottom of their section.

## Dependencies and repository

### D1. Flattened HTTPS submodules, SimITL pinned, patches as a series

SimITL's own submodules use `git@github.com:` URLs and nest Betaflight,
libwebsockets and fmt inside SimITL. libfpv adds each of them as a top-level
submodule under `third_party/` with an HTTPS URL, pinned to exactly the commit
SimITL `c881d55` (2026-09-07) references:

| Submodule | Commit / tag |
|---|---|
| `third_party/SimITL` | `c881d55` |
| `third_party/betaflight` (AJ92 fork, 2025.12.0 pre-release) | `7bd98d8` |
| `third_party/libwebsockets` | `f69835e` |
| `third_party/fmt` | `9869971` |
| `third_party/SDL` | `release-3.4.18` |
| `third_party/imgui` | `v1.92.9` |
| `third_party/nlohmann/json.hpp` (vendored single header) | `v3.12.0` |

libfpv does not use SimITL's CMake files; `cmake/SimITLCore.cmake`
reproduces SimITL's Betaflight source list against the flattened paths. It
builds only a static, position-independent `simitl_core` library with hidden
symbols.

Changes to SimITL and Betaflight are kept as a patch series in
`patches/simitl/` and `patches/betaflight/`. CMake applies them at configure
time, and a patch that already reverse-applies is skipped. Patched
submodules are marked `ignore = dirty`. We use a patch series rather than a
GitHub fork so the changes stay reviewable in this repository and can be
offered upstream one at a time.

Betaflight upstream is at 2026.6.2 while SimITL's fork tracks 2025.12.0. The
brief fixes SimITL as the flight core, so libfpv stays on SimITL's fork.
Moving to a newer Betaflight means rebasing that fork, which is out of scope
for v1.

### D2. SimITL patches

* `0001-lifecycle-logging-failsafe.patch`
  * Root cause of "stopping corrupts memory": `wsStop()` destroyed the
    libwebsockets contexts while the WebSocket thread was still inside
    `lws_service()`. The new order is: signal, `lws_cancel_service()`,
    join, then destroy. Contexts can be re-created (`wsRestart`), so the
    Configurator service can be stopped and restarted without
    re-initialising Betaflight.
  * Root cause of "game exit crashes": the `Sim` singleton owns a joinable
    `std::thread` and its destructor neither joined nor detached it, so
    process exit ran `std::terminate` (reproduced: "terminate called without
    an active exception"). The destructor now detaches. It never joins,
    because on Windows the thread is already killed by `ExitProcess` and
    joining under the loader lock can deadlock.
  * The WebSocket base port is now configurable (`wsSetBasePort`; UART1 is
    base + 1, so the default stays at 5761). `lws_service` timeout was
    lowered from 1000 ms to 50 ms so shutdown is prompt.
  * Failsafe: `rxRcFrameStatus` can report `RX_FRAME_PENDING`, which makes
    Betaflight's own RX-loss and failsafe logic run when the radio
    disappears.
  * SimITL's `fmt::print` and Betaflight's `printf`/`fprintf` are routed to
    libfpv's log callback. Betaflight C files are compiled with a
    force-included header, `src/server/core/bf_log_redirect.h`. A game's stdout is
    never written to.
* `0002-exact-contact-velocity.patch`: `StateInput::contact == 2` makes
  SimITL take the host's linear and angular velocity exactly. The existing
  value 1 blends 75 %/50 %. libfpv resolves collisions with impulses and
  needs the result applied exactly, otherwise the drone sinks into the
  ground or tunnels.
* `0004-reversed-motors.patch`: `StateInput::motorsReversed` spins the
  props backwards for turtle mode (D21): thrust is negated and scaled by
  0.5 (an inverted airfoil), and the reaction torque flips sign.
* `0007-gps-from-host.patch`: SimITL's `updateGps` wrote `gpsSol`
  directly every step, which Betaflight's virtual GPS provider overwrote
  with its own (empty) solution at 10 Hz. It is no longer called; libfpv
  feeds the virtual GPS instead (D22).
* `0008-monotonic-clock-across-reboot.patch`: `systemInit` reset the clock
  to 0 on every in-process reboot (`systemReset`), while Betaflight's
  statics survive it. Timestamps they hold then lay in the future: the
  virtual GPS stayed silent for as long as the uptime before the reboot.
* `0011-rotor-drag-advance-ratio-thrust.patch`: thrust ∝ rpm² that falls
  off with the advance ratio, and rotor drag (D25).
* `0013-battery-draw-sag-duct-thrust.patch`: the motors' no-load current
  is drawn from the pack, the electronics draw on top of the motors,
  optional pack resistance for the sag, and duct thrust (D27).
* `0014-no-configurator-thread-on-the-web.patch`: in browser builds,
  `startServices` starts no WebSocket thread (D28).
* `0015-declare-init-for-reset.patch`: `target.c` calls Betaflight's
  `init()` from `systemReset` without a declaration, so C made it
  `int init()`. Native linkers ignore the difference. wasm-ld replaces a
  call through a mismatched signature with a trap, and every in-process
  reboot crashed (D28).
* `0017-wind-relative-airspeed.patch`: `StateInput::windVelocity` and
  `rotorWind[4]`, the air's velocity at the centre of mass and at each
  motor hub. Every aerodynamic term works on the airspeed, the motion on
  the ground velocity (D30).
* `0019-osd-rows-from-video-system.patch`: the fake OSD displayport has 13
  rows when `vcd_video_system` is NTSC, 16 otherwise, as the OSD chip does;
  Betaflight's `osdInit` then moves elements below the last row up to it
  (D15).
* `0021-esc-rpm-telemetry.patch`: the simulated ESCs report each motor's
  rpm to Betaflight as bidirectional DShot does, so dynamic idle and the
  RPM filter work (D38). The SITL target compiles `USE_DSHOT` and its
  telemetry. Patch `0031` adds the DShot ESCs.
* `0022-esc-start-from-standstill.patch`: an ESC starting a stopped motor
  drives nothing for 0.12 s first (D38).
* `0023-reversed-props-no-duct-thrust.patch`: props spun backwards (turtle
  mode) give 30 % of their forward thrust (was 50 %) and no duct lip
  thrust (D21, D38).
* `0024-rotor-turbulence.patch`: `StateInit::rotorTurbulence`, unsteady
  thrust per rotor (D38).
* `0025-osd-profiles.patch`: the simITL target defines
  `USE_OSD_PROFILES` (`common_pre.h` only does for targets that define
  `USE_OSD` before it), so Betaflight has three OSD profiles like a real
  quad, and the CLI's `osd_profile_2_name`/`_3_name` point at
  Betaflight patch `0019`'s fields (D15).
* `0031-dshot-motors.patch`: DShot ESCs for the simITL target. The rpm
  telemetry of `0021` only comes back with bidirectional DShot
  (`dshot_bidir = ON`), as from real ESCs (D48).
* `0034-battery-voltage-curve.patch`: `StateInit::batVoltageCurve`, a
  pack's own open-circuit curve from its preset (`"voltageCurve"`), and the
  electronics' current capped at 2.5 V a cell (D63).

### D37. Client, server and shared code

The source tree has three parts, built as separate CMake targets with
their own include roots:

| Part | Holds | Built as |
| --- | --- | --- |
| `src/shared` | libfpv's own code both sides use: presets (`config/`), collision (`world/`), the video and RC link models, the wall clock, logging, and `simapi/` (the `Server` interface and the snapshot types) | `fpv_shared` |
| `src/server` | the simulation server: `SimServer`, the flight model, the runner, the warhead and the Betaflight glue in `core/`; `main.cpp` is `libfpv-server` | `fpv_server`, plus `simitl_core` |
| `src/client` | the C API, the per-frame presentation, the overlay, OSD, audio and input | the `fpv` library itself |

`src/web/libfpv_web.js` stays where it was: non-CMake web builds pass it to
`--js-library` by that path.

**The `Server` interface** (`simapi/server.h`) is the only way the client
reaches the simulation, Betaflight or SimITL. Every argument and result is
a plain value, with no callbacks and no pointers into the other side, so
each call can be carried as a message. Betaflight's configuration logic
(one EEPROM per quad, the first-run setup, the EEPROM upgrades, syncing the
video system, the warm-up, reboots after an import) lives in `SimServer`.

* **Channels:** the simulation pulls them each step through `ChannelSource`
  (`input/channels.h`), which the client's `InputManager` implements.
  Devices are still started and polled on the simulation thread.
* **The collision world:** the client keeps its own `CollisionWorld` for its
  rays (chase camera, wind probes, hearing) and mirrors every change to the
  server, object ids included (`createObject(..., id)`). A server in the
  client's process shares the client's world and ignores the mirror calls.
* **Presets:** `DronePreset::physics` is libfpv's own `PhysicsParams`
  (`config/physics.h`). The server turns it into SimITL's `StateInit`
  (`toStateInit`, `flight.cpp`), so the preset code needs no SimITL header.
* **The pilot's position** is kept on both sides (`Lib::pilotPos`), and
  Betaflight's arming flag names are fetched once at init.

**The boundary is checked.** The client and the shared code have no
Betaflight, SimITL or `src/server` include roots. `tools/check-boundary.cmake`
(the `license_boundary` test) also rejects any include of them through
`third_party/`, and any client or shared file without the dual license
line below.

**Licenses.** The client and shared code (`src/client`, `src/shared`,
`src/web`), `include/libfpv.h`, `docs/renderers` and the examples are
`GPL-3.0-or-later OR MIT` (`LICENSE-MIT`); their contributors agreed to it.
The server, Betaflight and SimITL stay GPL-3.0-or-later only, so a default
build, one library holding all of it, is GPL as before.

**Split builds** (`LIBFPV_SPLIT_PROCESS`, off by default, not for the web)
run the server in `libfpv-server` (`src/server/main.cpp`). The library
then links only the client and the shared code (`--no-undefined` proves
nothing in it reaches the server), and `RemoteServer`
(`client/remote_server.cpp`) carries every `Server` call there.

* **Starting.** The first `Server` call (in `fpv_global_init` at the
  latest, earlier if the game loads its world first) listens on 127.0.0.1 at a port the system picks and
  starts `libfpv-server --port <p> --token <t>` from the library's folder
  (`LIBFPV_SERVER` overrides). It opens two connections back, each with a
  hello carrying the token and `wire::protocolId()`: the version
  and the sizes of the structs that go as they are, so a
  server from another build is refused instead of misread. A missing or
  refused server makes `start()`, and with it `fpv_global_init`, fail with
  the reason. One server per process: like the in-process one, it keeps
  Betaflight booted across terminate and init.
* **The control connection** (`simapi/wire.h`) carries the client's calls
  in order. Calls without a result (most of them: spawn, world changes,
  wind, heartbeat, `fpv_step`) are sent and not waited for. Calls with one
  (snapshots, impacts, the CLI, `start`, `stop`) wait for their reply.
  libfpv-server runs them one at a time on one thread, so a result always
  reflects every call sent before it, as with direct calls. Plain structs
  go as their bytes; the ones with strings or vectors (`DronePreset`,
  `ServerConfig`, `WindState`, `HoverFeedback`) have their fields listed in
  `wire.cpp`, which a new field must be added to.
* **The input connection** goes the other way. `RemoteChannelSource` in
  libfpv-server forwards each `ChannelSource` call, and a thread in the
  client answers them from the `InputManager`: each step's channels (with
  the previous step's hover feedback), starting and stopping the devices,
  the radio-lost latch. The devices are thus started, polled and stopped
  on that one thread, as on the simulation thread in-process, and the
  keyboard hover, failsafe and manual stepping behave exactly the same. It
  costs a round trip per step (about 0.07 ms on loopback under WSL): inside
  the 1 ms real-time step, but `fpv_step` gets that much slower per step,
  and the test suite takes about 4x as long. Without the game, a step gets
  idle channels with the radio lost (failsafe).
* **The wall clock.** The client sends its `wallEpoch()` (a
  `steady_clock` count, system-wide) in the hello reply, so the snapshots'
  wall times interpolate against the client's clock unchanged.
* **The collision world.** libfpv-server's `SimServer` has its own
  `CollisionWorld`, kept up to date by the mirror calls the client always
  makes.
* **Logs.** libfpv-server's lines (Betaflight's included) go over the
  input connection and out through the game's log callback, at the level
  the game asked for.
* **Ending.** When the connections close (the game exits, crashes or is
  killed), libfpv-server saves Betaflight's settings if it was running and
  exits. At a normal exit the client asks it to first, as the in-process
  build does. If libfpv-server dies, the client logs it once and keeps the
  last state; the simulation is gone until the game restarts.
* **Assets.** The analog OSD font (Betaflight Configurator's, GPL-3.0) is
  not compiled in (libfpv's HD font, OFL-1.1, is: D55). They are copied to `libfpv-fonts/` next to the library, with
  their README and the GPL text, and read from there at run time
  (`LIBFPV_FONT_DIR` overrides the folder). The same for the shipped presets
  (`assets/presets`, some exported from SimITL's own): `libfpv-presets/`,
  overridden by `LIBFPV_SHIPPED_PRESET_DIR`. libfpv copies them into the
  player's preset folder as before; with the folder missing, it logs an
  error and flies its built-in default quad.
* **Tested** by running the whole suite against libfpv-server: the split
  build's `fpv_tests` goes through it, natively and on Windows.

**Why:** libfpv embeds Betaflight and SimITL (GPL-3.0). A build that runs the
simulation in its own process (libfpv-server) and keeps the client free of
GPL code lets a mod's game-side part be under other terms. Default builds
keep one library in the game's process with direct calls, and behave as
before. The structure is the same in every build, so the split build cannot
drift from the default one.

**Nothing GPL-derived in the client:** the overlay's OSD element names
(`overlay/osd_element_names.h`) are libfpv's own short descriptions, not
the Betaflight Configurator's, and the GPL assets (fonts, shipped presets)
ship as files in split builds.

**Reversing it** means moving the files back under `src/` and calling the
flight model and `bfb_*` from the API again. Nothing outside libfpv depends
on the split: the public API and the exported symbols are unchanged.

### D43. Ground friction by surface

D38 set the default material friction to 0.3, so that a whoop perched on
a smooth indoor floor yaws like the logged Air65 II. But the default is
what every surface a game doesn't classify gets, and in most games that
is outdoor ground: the whole world became a polished floor, and quads
slid on concrete and asphalt after a landing or a crash.

The default is now 0.55: a polymer (PP, nylon, TPU) or carbon frame on
dry concrete or asphalt. Published coefficients for plastics and carbon
fibre on concrete are 0.5-0.6; on asphalt about the same; on rubber 0.6
and up. The single coefficient serves both static and sliding contact,
so it sits between the two. A table per surface is in INTEGRATION.md
("Give each surface its friction"), from engineering friction tables for
plastics on hard surfaces (glass and tiles 0.2-0.3, steel 0.3-0.4, wood
0.3-0.5), field values for grass, soil, sand and gravel (0.4-0.6), and
plastic on snow (0.1-0.2) and ice (0.02-0.1).

The D38 calibration still holds: it was made on a smooth floor, and a
game that has one sets 0.3 on it. On 0.55 the Air65 II yaws on the
ground more slowly than on the logged floor, as a real one does on
concrete.

**Reversing it** means setting `Material::friction` back to 0.3 in
`src/shared/world/collision.h` and the default in `include/libfpv.h`.

### D42. The libfpv runtime: libfpv-server installed once

Split builds (D37) ship `libfpv-server.exe` next to the mod. Some mod
platforms reject any upload holding an `.exe`: CurseForge's automated check
refuses `.exe`/`.sh`/`.bat`, and mod.io's scanner flags files a game
doesn't support. The libfpv runtime is a separately installed package that
holds the server and its GPL assets, so such a mod ships only its DLLs.

* **What it holds:** a folder per libfpv version under
  `%LOCALAPPDATA%\Programs\libfpv\` (`FOLDERID_UserProgramFiles`), each
  with `libfpv-server.exe`, `libfpv-fonts\` and `libfpv-presets\`. Every
  installer carries every version a mod uses, so each mod gets the exact
  server it was built and tested with, and the newest installer covers
  them all. That is every version from 1.13.0 on, plus any earlier one
  listed in `tools/runtime/earlier-versions.txt`. The list is empty: until
  1.13.0 each installer carried the whole history, but only old rdr2-fpv
  releases (1.2.1, 1.5.1, 1.5.4 and 1.8.0) used versions before it. Those
  servers were never signed, and rebuilding old tags to sign them would
  stretch the SignPath Foundation's rule that it signs what CI built from
  the source, for little gain (SmartScreen checks the signed installer, not
  the files it installs). So players of those releases update the mod; a
  runtime they already installed keeps its folders, since installing over
  it only adds. No compatibility across versions is promised: the wire
  protocol stays tied to one version (`wire::protocolId()`).
* **Only 64-bit servers.** A 32-bit game's libfpv starts the
  64-bit server. The structs that go over the wire as their bytes lay out
  the same on i686 and x86_64 MinGW (checked with clang's
  `-fdump-record-layouts` for both targets: same
  size, alignment and field offsets; everything holding a pointer or a
  container is already serialized field by field). So `protocolId()` leaves
  `sizeof(void *)` out on Windows. Elsewhere it stays in: the System V i386
  ABI aligns a `double` to 4, so `FlightSnapshot` would differ there.
* **One server for every game.** From 1.2.1 to 1.12.1 each version folder
  also held `libfpv-server-k.exe`, the server of kamikaze builds, which
  kamikaze `libfpv.dll`s looked for there. Since 1.13.0 there are no such
  builds (D61). The installer keeps the older folders as they were
  released, `-k` server included, for the mods built with them.
* **The lookup** (`splitBuildPath`, `client/util/platform.cpp`), for
  `libfpv-server`, `libfpv-fonts` and `libfpv-presets` alike: the override
  variable (`LIBFPV_SERVER`, `LIBFPV_FONT_DIR`,
  `LIBFPV_SHIPPED_PRESET_DIR`), then next to the library, then the
  runtime's folder for `LIBFPV_VERSION_STRING`. Mods that bundle the
  server keep working unchanged, and a bundled server wins over the
  runtime. With no server anywhere, `fpv_global_init` fails with "this mod
  needs the libfpv runtime X.Y.Z: install it from ...", which the game can
  show to the player.
* **Linux too, since the bridge needs it there** (D62). The same version
  folders, under `${XDG_DATA_HOME:-~/.local/share}/libfpv/<version>/`
  (`libfpv-dev` for dev builds), from
  `libfpv-runtime-<version>-linux-x86_64.tar.gz` and its `install.sh`
  (`tools/runtime/linux/`): per user, no root, no package manager. It is
  built in an AlmaLinux 8 container (glibc 2.28) with libstdc++ linked in,
  and `build.sh` fails if a binary asks for more, so one archive runs on
  every current distribution and in Steam's runtimes. x86_64 only: the wire
  structs differ on i386 (above). It carries the versions released for Linux
  only; there is none before the first. No signing exists there: the archive
  has a `.sha256`. Proton players still install the Windows runtime into the
  game's prefix, where `%LOCALAPPDATA%` points. A Steam from Flatpak gives its
  games a data folder of their own, so a split mod there doesn't see a runtime
  installed outside it (bundle the server); the bridge isn't concerned. macOS
  split builds ship the server next to the library as before
  (`runtimeDirectory()` is empty there).
* **Nothing is downloaded or updated in the background.** The library never
  fetches the runtime (Thunderstore forbids running downloaded code, and
  it is what droppers do), and the installer has no updater. Updating
  means running the newest installer. Renaming the server, hosting it in
  a DLL through `rundll32` or unpacking it at run time were turned down as
  evasion; loading it in-process would undo D37.
* **The installer** (`tools/runtime/libfpv-runtime.iss`, Inno Setup 6) is
  per-user (`PrivilegesRequired=lowest`, `{userpf}\libfpv`) with a fixed
  `AppId`. Installing over an older one adds folders and keeps the others.
  Uninstalling removes the whole `libfpv` folder; the player's settings in
  `%APPDATA%\libfpv` stay.
* **Dev builds** (`-DLIBFPV_DEV_RUNTIME=ON`, local only) look in
  `%LOCALAPPDATA%\Programs\libfpv-dev` instead of the version's folder, and
  add a per-configure id to the wire handshake. A checkout between releases
  still carries the last release's version, so a dev server put in that
  version's folder would replace the release's for every mod on the PC, and
  the handshake (version and struct sizes) wouldn't notice changed
  messages. The dev folder sits outside `libfpv\`, so the runtime's
  uninstaller leaves it alone. Integrations' `deploy.sh --dev` fills it
  (INTEGRATION.md, "The deploy script").
* **The pipeline** (`.github/workflows/runtime.yml`) runs only by hand
  (on main, "publish" ticked): a runtime release is the maintainer's call,
  while web.yml keeps tagging every version. A version never released this
  way has no folder in any later installer, since the earlier versions come
  only from the previous release. When `vX.Y.Z` exists without a release,
  it builds the tagged commit with MinGW: the x64 server, the split `libfpv.dll` for
  i686 and x64 with `libfpv.def`, and a source tarball with every
  submodule. It runs the whole suite on Windows through the server, as a
  64-bit client and as a 32-bit one, and checks the lookup in the
  runtime's folder. It then takes the earlier version folders from the
  previous release's portable ZIP (so they keep their signatures), builds
  the installer and publishes the release, with the workflow's `notes`
  input (the written release notes, AGENTS.md "Releasing") above the fixed
  file list. Signing through SignPath
  Foundation is wired in but stays off until the `SIGNPATH_ENABLED`
  repository variable is `true` (`tools/runtime/signpath/`). The new PE
  files are signed before the installer is built, and the installer after.
  SignPath enforces one product name and version in every signed file, so
  `ProductVersion` is the plain version and the commit is only in
  `FileVersion`. The installer is the exception: Inno Setup pads its version
  strings with spaces, which SignPath doesn't trim, so its configuration
  checks only the file name and `verify-signatures` checks the rest. A release needs signatures Windows trusts
  (`verify-signatures`): SignPath's self-signed test certificate, used until
  they import the real one, can't reach a release.

* **Mods that use the runtime build from a release tag** (INTEGRATION.md
  and PUBLISHING.md say how). The lookup takes only the folder of the DLL's
  exact version, and the runtime holds only released versions, so a mod
  built from `main` after a version bump would ask for a runtime that
  doesn't exist. Seen when rdr2-fpv first moved to the runtime (1.2.0,
  2026-11-30): its release CI built `main`. It now builds the latest
  release's tag, and its packaging refuses an untagged libfpv.
* **Before the runtime shipped the kamikaze server** (1.2.0), the
  integration dropped its own into the runtime's version folder as
  `libfpv-server-kamikaze.exe` and pointed `LIBFPV_SERVER` at it. First
  flown in rdr2-fpv on 1.2.0: the kamikaze server from the runtime folder,
  the runtime's OSD fonts and presets, and 21 detonations and respawns in
  one session. That proved the layout; from 1.2.1 to 1.12.1 libfpv found
  `libfpv-server-k.exe` itself, and since 1.13.0 one server does both (D61).

**Why:** a mod for a platform that refuses executables can't ship a split
build otherwise, and a closed-source mod must use the split build.
Bundling stays the default, and it is still right for Nexus Mods,
Thunderstore and GitHub, which accept the server. Default (in-process)
builds don't use any of this.

### D62. The libfpv bridge: libfpv for games whose mods can't load native code

Some games sandbox their mods' scripts: no native library, no FFI function
calls, only types and loopback sockets. One game's 0.40 update did exactly
that (`ffi.load` denied, function `ffi.cdef`s rejected), and its
integration ran libfpv in a companion program of its own, which the mod had
to ship next to itself as an `.exe`. That kept it off the game's official
mod repository, where every upload is reviewed and a mod must install by
dropping its ZIP into the mods folder.

**Decision.** `libfpv-bridge.exe` (`src/bridge/`) is that program, made
generic and shipped in the runtime (D42), one per libfpv version next to
`libfpv-server.exe`, with the 64-bit split `libfpv.dll` it loads. The
player starts it from the Start menu entry the installer adds; the mod then
holds only scripts. It serves one game at a time on `127.0.0.1:47610`
(`include/libfpv_bridge.h`).

* **Generic.** Nothing in it names a game (AGENTS.md). The game says hello
  with what a native integration hard-codes: its coordinates, its About tab
  (`host_*`), the init flags it may pass (lens, video feed, kamikaze), its
  materials, its game controls, its overlay buttons, the standard keys it
  handles itself, the kamikaze endings it supports, the wind floor and how
  it wants the draw data. Presses come back as bits per entry it named.
* **Built on the public API only**, like a game: it includes `libfpv.h`
  and links `libfpv.dll`, so the license boundary (D37) holds, and
  `tools/check-boundary.cmake` checks `src/bridge` as it checks the client.
  It is `GPL-3.0-or-later OR MIT` like the client. Windows and Linux split
  builds: `main.c` is the same, and what the system does for it is behind
  `platform.h`.
* **On Linux, keys and the mouse come from the X server.** `XQueryKeymap`
  and `XQueryPointer` answer any client, without permissions, for a window
  on X11 or XWayland; `_NET_ACTIVE_WINDOW` and `_NET_WM_PID` say whether it
  is the game's, and `/proc` which process is at the other end of the
  connection. Sound goes through SDL. **A native Wayland window is out of
  reach**: Wayland shows a program only its own input. Reading `/dev/input`
  instead needs the player in the `input` group and would read every
  program's keys, so it was turned down. The way there, if games need it, is
  the game sending the keys it gets, as an independent Linux port of the
  bridge before D62 did. **Not tested on real Linux hardware yet** (as of
  2026-12-29): only on Xvfb, and the flight without a game. Still to check on
  a real desktop, X11 and XWayland: keys, mouse, focus, sound, radios, a game;
  Steam Deck's Game Mode, whose games have an X server of their own, too.
* **Messages in two sends.** Linux delays acknowledgements up to 40 ms, so a
  client without `TCP_NODELAY` that sends the header and the body apart got
  14 ticks a second instead of 48. The bridge asks for the acknowledgement at
  once (`TCP_QUICKACK`).
* **Draw data for a scripting language.** A sandboxed script pays for every
  call into the game's renderer (about 1 µs a call in the first game), so
  axis-aligned quads go as one rect each (`FPV_BRIDGE_RECTS`) and the
  analog OSD as one rect per character on a glyph atlas of the bridge's own
  (`FPV_BRIDGE_OSD_GLYPHS`, texture id 4, after libfpv's 1 to 3). Textures
  go as PNG files into a folder the game names, because a sandboxed game
  loads textures from files; power-of-two widths can be padded
  (`FPV_BRIDGE_PAD_POW2`) for a game that shrinks those at low texture
  quality.
* **Versions.** The wire structs, `fpv_frame` above all, are one version's
  (as D42's server protocol). The game names its libfpv version and the
  sizes of its types in the hello. A bridge of another version starts the
  one in the runtime's folder for that version (`--port <free> --once`, an
  inheritable event it sets once it listens) and replies with its port; the
  game says hello again there. So the header, the hello's head (version and
  sizes), the status and the magic, port and the two message types the
  redirect uses are frozen. A `--once` bridge never redirects (no game is
  passed on twice), and a dev build (`LIBFPV_DEV_RUNTIME`) never does
  either, so it can't hand a game to a released runtime.
* **A placed drone waits for its ground.** libfpv casts rays around the spot
  in `fpv_drone_create` and `fpv_drone_reset`, but the bridge answers them
  from the last tick's hits, and a game may send those of the new spot only
  after START or RESPAWN. In a slow frame the drone fell through the ground
  meanwhile. So without ground under the spot the bridge pauses the
  simulation before placing the drone, until a tick brings the ground, or
  for 3 ticks (a drone placed in mid-air). Pausing alone isn't enough:
  `fpv_drone_tick` casts nothing until the drone has stepped, so the bridge
  sets the raycast callback again as it lets go, which casts the rays anew.
* **A gap is open when in doubt** (`src/bridge/ray_hits.h`). The game's hits
  are points, libfpv asks between them and a frame later, so each hit stands
  for the surface around it. It used to be a disc of 1.5 m, and the hits on
  the wall around a window closed the window: in a recorded flight through a
  building site, checked against the level's own collision mesh, 22 of the 39
  collisions with the building were with nothing, the wall in the same plane
  up to 1.3 m away. Now the game sends its rays' free paths too.
  A hit never reaches past a point where a path went through its plane
  (nearer to the path than to the hit), and only the ground keeps the 1.5 m:
  other surfaces reach 0.35 m, plus 0.25 m per metre of distance, plus the
  drone's way along them since the rays were cast (slow frames). Paths are
  pairs of entries with a zero normal, so the wire structs stay the same, and
  an older bridge ignores them. `tests/test_bridge_gaps.cpp` flies gaps, walls
  and the ground through it.
* **Focus.** Keys and the mouse are read only while the game's window is in
  front. The game's process is found from the connection itself
  (`GetExtendedTcpTable`: the process whose local port is the peer's), so
  the game sends no window or process name.
* **What it may write**, since a signed program takes paths from a socket:
  the texture folder must be absolute, its last folder named `libfpv`, not a
  reparse point or a symlink; it creates only that folder and its parent, and writes and
  deletes only `tex*.png` there. Its log, the profile flag and CSV, and the
  retime switch are in libfpv's shared data folder.
* **One session per connection.** `fpv_global_init` at the hello,
  `fpv_global_terminate` when the game disconnects, so the next game gets
  its own coordinates and About tab. libfpv-server stays up across them
  (D37), and Betaflight with it.
* **Not started by the game.** The sandbox is there on purpose; a mod that
  launched native code anyway (a URL scheme the runtime registers, a file
  association) would get around it. Whether a game's publisher accepts
  that is theirs to say, so the installer registers nothing of the kind.
* **Tested** by `tests/bridge_client.c` (`bridge_protocol`, Windows and Linux
  split builds and `runtime.yml`): the refused hellos (another version, other
  types, a texture folder not named `libfpv`), then a flight with a
  respawn, checking every frame's draw lists and the PNGs on disk, then
  starts and respawns in 120 ms frames whose ground comes late, and on Linux
  a redirect to another version's bridge. `bridge_input` (Linux, Xvfb)
  presses keys in the game's window and in another one.

**Reversing it** means dropping `src/bridge`, the header, the test and the
runtime's staging of the bridge; mods that use it go back to a program of
their own.

## Simulation

### D3. SimITL coordinate frame

Verified from `physics.cpp`, `bf.cpp` and the presets: X right, Y up,
Z forward, left-handed (Unity's convention), SI units, gravity −Y. Motor 1
(rear right in Betaflight's Quad X) is at (+x, −z), and motor 2 (front
right) is at (+x, +z). SimITL integrates velocities and orientation, but
**not position**. The host must feed the rotation back each update, because
`StateInput` overwrites it.

### D4. Betaflight configuration goes through Betaflight's own CLI, in-process

`src/server/core/bf_bridge.c` implements an in-memory `serialPort_t` and drives
`cliEnter`/`cliProcess` on the simulation thread. Preset defaults, overlay
edits and `diff all` imports are therefore just CLI commands. They go
through the same parameter-group code as the Configurator (which uses MSP
over the WebSocket), so there is one source of truth and no copy of any
Betaflight setting inside libfpv. `save` is always issued as
`save noreboot`. When the Configurator owns the CLI (`cliMode`), libfpv
reports "busy" instead of interleaving.

### D5. Default EEPROM settings

Measured: a fresh EEPROM does not arm. There is no ARM mode, there is a 5 s
power-on grace (`BOOTGRACE`), and gyro calibration (`CALIB`) takes about
4 s of sim time. libfpv's defaults set `pwr_on_arm_grace = 0`, DShot600
with bidirectional DShot (D48), and `aux 0 0 0 1700 2100 0 0` (ARM on
AUX1). The import puts the motor settings right after `defaults nosave`: a
`profile` line computes the mixer's output range for the protocol of that
moment.

A pilot can still pick PWM. With PWM and synced updates, Betaflight's
config validation raises `pid_process_denom` so the PID loop runs no faster
than the ESCs' 480 Hz, and the quad wobbles at about 20 Hz. On PWM,
`ensureEssentials` turns `use_unsynced_pwm` back on if it is off, with
`pid_process_denom` back to its default. DShot is always synced and has no
such limit.

### D6. Betaflight patches

* `0001-cli-array-set-null-deref.patch`: `cliSet` parsed array settings
  with `valPtr = strchr(valPtr, ',') + 1`. When a diff gives fewer values
  than the array length (common in diffs from older firmware), this turns
  NULL into `(char *)1` and the next iteration reads address 1.
  Found by importing the 4.0.6 corpus diff under AddressSanitizer.
* `0002-sitl-crash-flip.patch`: crash flip (turtle) mode is compiled only
  with `USE_DSHOT`, which SITL builds leave out. The patch enables the
  mode box, arming in crash flip and its beeper/disarm handling for SITL.
  The motor reversal a DShot command would do is applied by the simulator
  (D21).
* `0004-virtual-gps-keeps-feature.patch`: config validation turned
  `FEATURE_GPS` off on every save and boot when no serial port has the GPS
  function, exempting only the MSP provider. The virtual provider needs no
  port either.
* `0005-altitude-elapsed-time.patch`: the altitude estimate's filters and
  the vario's derivative assumed the ALTITUDE task runs at its nominal
  100 Hz. In the simulator it runs at about 33 Hz (D22), so altitude lagged
  and the vario read 3× too high. Both now use the measured interval.
* `0007-wasm-pg-registry.patch`: WebAssembly has no linker scripts. The
  parameter group registry and reset data use sections named like C
  identifiers there, so that wasm-ld provides `__start_`/`__stop_` symbols
  for them (D28).
* `0018-sitl-rpm-telemetry-analog-esc.patch`, for the SITL's DShot
  telemetry over PWM motors (D38): `initDshotTelemetry` also starts from
  the `useDshotTelemetry` flag the simulator sets; dynamic idle's zero
  drive is `mincommand` on analog protocols, not DShot's 48; the DShot
  beacon only runs on DShot (it stamped a beacon time anyway, and that
  held arming back for good); crash flip keeps working on SITL with
  `USE_DSHOT`; and in simulator builds a parameter group missing from the
  EEPROM starts from its defaults instead of making Betaflight reset the
  whole EEPROM. The RPM filter's group is new to the SITL, and without
  this every player's EEPROM, tunes and switches included, would be reset
  on upgrade. `dshot.c` skips its interrupt guard in a simulator.
* `0019-osd-profiles-keep-eeprom-layout.patch`: with three OSD profiles
  (SimITL patch `0025`, D15) `osdConfig_t` keeps only profile 1's name in
  place; the names of profiles 2 and 3 are `profileMore`, at the end of
  the struct, read through `OSD_PROFILE_NAME_BUF()`. Betaflight's own
  layout grows the name array in the middle, which would shift every
  later OSD setting (alarms, displayport device, canvas) of an EEPROM
  saved with one profile; appended, `pgLoad` keeps them all and the new
  names start empty.
* `0027-osd-restart-public.patch`: `osdRestartStateMachine()` is public,
  for the opt-in boot logo on every spawn (the overlay's Configurator
  tab, `bootLogoOnSpawn` in settings.json, off by default). The server's
  warm-up runs Betaflight forward a few simulated seconds before a drone
  appears, which uses up the logo's 4 s; with the option on, `SimServer`
  restarts the OSD after the warm-up and on every spawn.
* `0028-sitl-dshot-enable-time.patch`: in simulator builds the motors'
  enable time is at least 1 ms. 0 means "not enabled", and the simulator's
  clock reads 0 at its first boot, so DShot commands never started and
  `BOOTGRACE` never cleared: a quad on DShot did not arm (D48).
* `0029-crash-flip-motors-only-armed.patch`: the crash flip mixer runs
  only while armed. Betaflight keeps `crashFlipModeActive` after a disarm
  (it decides the quick re-arm when the switch goes off), and while it
  was set the crash flip mixer filled the motor outputs from the sticks
  and returned before `mixTable()` put the disarmed values in. So after
  arming in turtle mode and disarming with the switch still on, the
  sticks spun the motors of a disarmed quad, and forward, because the
  simulator reverses them only while armed (D21). The tilt at the start
  of a flip is now captured again on every arming in turtle mode.

### D7. One EEPROM per quad preset

Each preset has its own Betaflight EEPROM at
`<data_dir>/eeprom/<preset>.eeprom`, like one flight controller per real
quad. Switching presets saves pending changes and then re-reads the other
file (`initEEPROM` → `ensureEEPROMStructureIsValid` → `readEEPROM`). A
missing file is first reset to Betaflight defaults, so it never inherits
the previous quad's memory image. Then libfpv's first-run script and the
preset's own tune (`<preset>.diff.txt` next to the JSON, if present) are
applied. `diff all` imports go to the active preset's EEPROM.

### D8. Props follow `yaw_motors_reversed`

Measured: with SimITL's preset motor directions (−1, 1, 1, −1) and
Betaflight's default "props in" mixer, the yaw loop has positive feedback.
The drone spins up to 18 rad/s and runaway-takeoff prevention disarms it.
SimITL's own tools work because pr0p's EEPROMs set
`yaw_motors_reversed = ON`. libfpv does not force that setting, because an
imported real "props in" diff would then spin the wrong way. Instead the
simulated prop directions follow Betaflight's `yaw_motors_reversed`, read
every 64 steps so Configurator edits apply live. It flies stably both ways
(tested).

### D9. Collision shape

The collision shape is a sphere at the centre of mass plus one under each
motor bell, with level bottoms. With only a body sphere the drone rested
on a single point and ground friction could not stop yaw spin (measured:
12.8 rad/s forever). Prop strikes are tested on the propeller discs
separately and damage the props (`durability` from the prop JSON);
`FPV_MATERIAL_KILLS_PROPS` destroys them on contact. A prop touching
something also stops within a few revolutions and its ESC loses sync: the
motor stays stalled, without thrust, until the ESC starts it again
(about 0.1 s, D38).

Prop tips and duct rims (turtle flips and perches). Open props collide at
their tips: a ring of 12 small spheres (4 mm) at the prop's radius. A quad
coming over in a turtle flip, or landing tilted, touches down on them
first, as far out as they reach, and that far-out hit takes the spin out of
it. On motor feet alone (a 5" lands on them 6 cm out) it kept a third of
its spin and rolled on over. A ducted quad's ducts are rings, not balls: a
core sphere plus a ring of 8 small spheres at the duct's bottom and its
top, so it stands on flat rims and tips over an edge. These small spheres
are detail on larger parts (`Sphere::fine`): the collision substeps stay
sized by the large ones, and an Air65 II costs about 40 % more simulation
time than with its 10 spheres.

A second sphere sits on top of each motor (bell and prop nut, 6 mm above
the prop disc). Without them an upside-down drone balanced on the body
sphere: it rocked until a prop tip touched the ground, so props spun up in
turtle mode were destroyed by strikes, and a turtle flip pivoted on the
centre and spun far too easily. Now it rests on the motor tops with props
clear and pivots on an arm, like a real quad. Contacts on motor spheres
never bounce (restitution 0): arms and props soak up the hit. With the
material's restitution a quad landing on an arm after a flip cartwheeled
on over it.

The last sphere is the canopy, around the FPV camera. The quad JSON's
optional `"collision"` object sets the shape, in metres from the centre of
mass (+Y up, +Z forward):

```json
"collision": {
    "bodyRadius": 0.02,
    "motorRadius": 0.017,
    "canopy": { "offset": { "x": 0.0, "y": 0.016, "z": 0.014 }, "radius": 0.021 }
}
```

**Every drone model must keep its camera inside its collision shape:** the
lens (`camera.offset`) at least 13 mm (the 10 mm near plane plus 3 mm)
inside it in every direction. This applies to every new preset. Give a
real canopy where the quad has one, so it lands on its top like the real
one, and treat the "canopy did not keep the camera" warning as a bug in
the preset. The `camera_clearance` test drops every built-in preset on its
top, nose and side and fails if a camera gets closer to the ground than
its near plane.

Why: the camera sits ahead of and above the centre, outside
the body sphere on most frames: upside down the Fluid75's lens rested on
the ground (0 mm), the Air65 II's 4 mm and the 3" Slayer's 9.8 mm above
it, all inside the 10 mm near plane, so the ground was clipped away and the
FPV view looked through it. `ensureCameraClearance()` makes every preset
keep its lens `kCameraClearance` (near plane + 3 mm) inside the canopy:
without one it is a sphere of that radius on the lens, and a canopy too
small for its camera grows, with a warning. One sphere is enough for the
guarantee: a surface closer than that to the lens is inside the sphere,
so it is pushed out like any contact. The canopy is part of the body
(motor -1): it bounces with the material's restitution and its hits
damage all props. The Air65 II's own canopy stands above its ducts, so it
rests on its top tilted on the canopy and two ducts, as the real whoop
does; its tune's `small_angle = 180` then lets Betaflight arm it there,
which the turtle test allows.

### D10. Warm-up, so a fresh drone can arm immediately

Betaflight needs about 3.7 s of simulated time after boot for gyro, acc
and baro calibration, and RX is suspended briefly whenever an EEPROM is
read. `fpv_global_init`, EEPROM switches and the reboot after an import
step the parked simulation until `CALIBRATING`, `RXLOSS`, `FAILSAFE` and
`BOOTGRACE` clear. This costs about 40 ms of wall time.

The warm-up also runs with a drone out: the player switches to another quad,
imports a diff or resets the EEPROM. The drone is then held
(`Flight::setHeld`): Betaflight sees it motionless at its real attitude, and it
carries on with the velocity and spin it had. Before, it flew through the
warm-up, all within one frame of the game: a quad switched in the air fell
about 12 m, and went through the ground in games that answer raycasts, since
libfpv only casts them in `fpv_drone_tick`.

### D11. Timing model: dedicated simulation thread at 1 kHz

Measured: one 1 ms SimITL step (8 Betaflight PID loops) costs about 10 µs
on a desktop CPU, so a 1 kHz thread uses about 1 % of a core. Collision
substeps keep every sphere moving less than half its radius, so a 30 m/s
drone takes about 4 substeps per step.

* `FPV_TIMING_THREAD` (default): a libfpv thread steps the simulation at
  `sim_rate_hz` and polls the radio at the same rate. Pacing uses a
  high-resolution waitable timer on Windows and `sleep_until` elsewhere. A
  fixed-step accumulator gives frame-rate independence and is capped at
  50 ms, so a host hitch cannot cause a spiral. Each step carries the wall
  time it represents. `fpv_drone_tick` renders one step (1 ms) in the past
  and interpolates (pos lerp, rot slerp), so there is no visible jitter at
  any host frame rate and no extrapolation error.
* `FPV_TIMING_MANUAL`: the host calls `fpv_step` itself. This is
  deterministic and used by the tests and lockstep engines.
* Auto-pause: when the host stops calling `fpv_drone_tick` for 0.5 s (a
  pause menu, loading screen or debugger), the simulation stops, unless the
  drone is disarmed on the ground. In that case Betaflight keeps running so
  the Configurator stays responsive.
* All Betaflight access (CLI, EEPROM, presets) is queued to the simulation
  thread. The public API is serialised by one recursive mutex.

The alternative, stepping inside the host's tick, would tie radio sampling
and PID timing to the game's frame rate (16 ms at 60 FPS) and break the
"radio polled at sim rate" requirement.

### D49. Log lines never hold the simulation

Seen in BeamNG.drive (split build, 2026-12): every libfpv log line during a
flight held the simulation for about 8 ms. The drone's pose stopped, then
jumped when the catch-up pass came. libfpv-server reads the radio from the
game's libfpv once per step, over the input connection, and waits for the
answer. Its log lines come over the same connection, and the input thread
called the game's log callback for each one in place. That game's callback
printed to a console and flushed a file, which took milliseconds. In-process
builds had the same hazard on the simulation thread itself.

Threads the simulation waits on are now real-time for the log
(`logSetRealtimeThread`): the simulation thread, and a split build's input
thread. Their lines go to a queue, and one log thread writes them to the
callback, in order. Every other thread still writes in place, so a host's
own calls log before they return, as before. The queue holds 1000 lines.
Past that a line is dropped and counted, and a warning line says how many.
`logSetSink` writes the queued lines first, to the sink they were meant for,
and `fpv_global_terminate` writes them and joins the thread
(`logStopThread`). Platforms without threads write in place.
`tests/test_log.cpp` checks this: a callback that takes 20 ms a line must
not hold a real-time thread, and the lines must still arrive, in order.

Profiling: with `LIBFPV_PROFILE=1` in its environment,
the simulation thread logs its real-time loop every 5 s ("sim timing:").
The log covers late wake-ups, catch-up passes, time dropped at the 50 ms
cap, and step cost. A split build's libfpv-server inherits the variable from
the game. On a desktop with the game running, wake-ups are at most about
3 ms late. Time-critical thread priority and opting libfpv-server out of
Windows power throttling changed nothing measurable, so neither was kept.

### D12. libfpv does not retune SimITL's aerodynamics (superseded by D25)

Measured with PropEater 5" (6S, 1900 kV): hover at 14 % throttle, and a
vertical punch-out reaches about 275 km/h after 2 s (thrust-to-weight
about 15:1 from the prop JSON). That is high but within what real 6S
racing quads do, and the model is SimITL's by design. Tests check
plausibility ranges, not exact values. D25 replaced this: pilots found the
quads floaty, with a soft throttle.

### D13. `diff all` import rules

* The import starts from `defaults nosave`, then applies the diff, clears
  all 20 mode slots, applies libfpv's base settings, re-adds the modes and
  saves without reboot. If Betaflight then reports
  `REBOOT_REQUIRED`, libfpv reboots it in-process (Betaflight's own
  `systemReset` → `init()`, the same path as the Configurator's
  "Save and Reboot") and warms it up again.
* Dropped as hardware-specific, each with its reason in the report:
  resources, timers, DMA, serial ports, board identity, LED strip,
  VTX/vtxtable, beacon, receiver settings, sensor hardware and
  calibration, OSD chip, battery/current sensor scaling, and `map` and
  `rxrange` (libfpv's radio wizard owns channel order and endpoints).
* `profile`/`rateprofile` indices this Betaflight does not have (newer
  firmware has 6 rate profiles, the embedded one has 4) are skipped
  together with every `set` that follows them, so those settings cannot
  land in the wrong profile.
* ARM is moved to AUX1 with range 1700–2100, the wizard's "switch on". The
  other mode channels are packed into AUX2–AUX4 in order of appearance. A
  fifth distinct switch channel is dropped and reported.
* Settings Betaflight rejects (renamed since older firmware) are listed
  under "Rejected by Betaflight". They are not an error.
* Corpus: six real diffs from Betaflight 4.0.6 to 4.5.1
  (`tests/diffs/README.md`). Every one imports, arms and flies in the test
  suite.

### D25. Realistic thrust and rotor drag (patch `0011`)

Pilots of real 5" quads and tiny whoops reported that libfpv felt floaty.
With the throttle cut, the quad fell too slowly. Full throttle had the
opposite problem: it climbed endlessly. Reading SimITL's model against the
literature found three causes:

* Static thrust was `b·rpm + a·rpm²`. The linear term made idle thrust
  about 4× too high: 26 % of the weight on PropEater at Betaflight's 5.5 %
  idle. Real props follow rpm², about 7 %.
* Thrust fell with climb speed through a fixed quadratic that did not
  depend on rpm. It only reached zero at 142 m/s, so a punch reached
  240 km/h within a second.
* Nothing modelled rotor (induced) drag. That drag is linear in speed and
  is the main drag of a quadrotor at low and medium speed. NeuroBEM
  (Bauersfeld et al. 2021) calls it "the dominant source of drag".
  Without it, a quad that levels out at 40 km/h coasted for about 7 s
  (computed) before reaching 20 km/h.

The patch adds `propPitch`, `propDiameter` and `rotorDragFactor` to
`StateInit`. When a pitch is known, the model changes as follows:

* Static thrust is `Tmax·(rpm/propMaxRpm)²`, with `Tmax` =
  `propThrustFactor.z`.
* Thrust is scaled by `1 − (v/v0)²`, where `v` is the axial inflow
  (climbing along the thrust axis) and `v0` = 0.9 × pitch speed. That is
  the shape of measured small-prop CT(J) curves. Descending keeps static
  thrust.
* Prop torque keeps 25 % of its static value at zero thrust, so an
  unloaded prop speeds up the way a real one does.
* Rotor drag per motor is `F = −c·ω·v_inplane`. It acts at the motor, so
  flying forward also pitches the nose up a little. `c` is
  `rotorDragFactor` times the momentum drag of the air one disc pulls
  through at hover: `c = k·sqrt(ρ·A·Tmax/2)/ω_max`.
  * For open props `k = 0.6` (the quad JSON's default) matches Faessler et
    al. 2018: 0.45 s⁻¹ mass-normalised at hover on a 5"–6" racer, against
    a measured 0.39–0.54.
  * Ducted whoops use `k = 1`.

The pitch comes from `pitchInch` in the prop JSON, or from the name
("5.1x3x3"); `diameterInch` works the same way. A prop with no known pitch
keeps SimITL's curve, and `rotorDragFactor: 0` turns rotor drag off. Every
shipped prop name carries its pitch, so every shipped preset uses the new
model.

`flight_realism` measures each preset. The reference bands come from real
quads of the class:

| Measurement | Freestyler 5" (6S, 580 g) | Air65 II (1S, 26 g) | Nomade 7" (6S Li-ion, 940 g) |
|---|---|---|---|
| Hover throttle (stick) | 22 % | 33 % | 27 % |
| Drop 1 s after cutting throttle (free fall: 4.9 m) | 4.2 m | 3.8 m | 4.4 m |
| Climb speed 0.25 s into a full punch | 70 km/h | 23 km/h | 45 km/h |
| Climb speed 1 s into a full punch | 137 km/h | 49 km/h | 99 km/h |
| Top speed, level | 141 km/h | 56 km/h | 108 km/h |
| Coast from 40 to 20 km/h after levelling out | 1.3 s | 0.5 s | 1.2 s |

(Air65 II figures after D38, which calibrated it against a real Air65 II's
blackbox logs: its thrust, motors, pack and idle. The parts figures below
were its first build.)

The Freestyler and Air65 II presets were built from real parts.
Freestyler is the default and is a typical 5" freestyle quad: 2207
1950 kV motors, 5.1x3x3 props, a 6S 1100 pack and an HD air unit. The
Air65 II uses BetaFPV's published figures: 17.8 g dry, 0702 25000 kV
motors, Gemfan 1219S props, a LAVA II 1S 320 mAh LiHV pack (8.2 g) and
about 34 g of thrust per motor. Its `.diff.txt` carries the filters, PIDs and
rates from a pilot's own flying Air65 II (Betaflight 2026.6), plus
`vbat_max_cell_voltage = 440`; without that, Betaflight reports a full LiHV
cell as "NOT PRESENT". Only the tune is taken from that diff. The quad keeps
libfpv's defaults: air mode on, libfpv's OSD and switches.

The Nomade is a classic analog 7" long range build from typical parts, not
one product: a 315 mm frame (270 g with the stack, GPS, camera and VTX),
2806.5 1300 kV motors, 7x3.5x3 props (about 2.1 kgf each at 6S), a 6S1P
21700 Li-ion pack (4200 mAh, 440 g), a Caddx Ratel 2 at 20 degrees and a
Unify Pro32 HV at 1 W with 9 W of electronics. About 9:1 on a fresh pack;
`battery_endurance` measures 5.5 A at hover (over 30 minutes of hover on
the pack) and 64 A flat out. The pack uses the SimITL sag (`maxVoltageSag`
5 V) rather than an internal resistance: with `internalResistance` at a
Li-ion's ~0.12 ohm the sag fed back into the 6S current until the voltage
collapsed. The voltage curve is still a LiPo's, so the OSD reads a LiPo's
voltages; the energy and the weight are the Li-ion's. Its
`vtxAntennaShadowDb` is 10 dB (the big frame and pack, D34). No
`.diff.txt`: Betaflight's defaults fly it.

Zero throttle (patch `0012`). Pilots found the Air65 II rolling hard toward
belly-first as soon as they chopped the throttle. SimITL puts the frame's
centre of pressure a fixed 2 cm above the centre of mass. On a 5" that is
about a fifth of the arm. On a 65 mm whoop it is most of the quad, and the
torque from it at 30 km/h was larger than all four motors at full throttle
could answer. The offset is now 0.1 × the centre-to-motor distance (11 mm
on the Freestyler, 3 mm on the Air65 II). `idle_attitude` drops both from
rest at 45°, 90° and 135° with zero throttle. With air mode, both hold
within about 4° over 3 s. Without air mode, Betaflight resets the I-term at
zero throttle and halves the PID authority, and both quads still fall
belly-first, as real quads do.

Switching quads reboots Betaflight. Reading a quad's EEPROM only reloads
its PID and rate profiles. Features, gyro filters and the dynamic notch are
set up at boot. Before this change the next quad kept the previous quad's
features (air mode included) and filters until a reboot. The same applied
to a fresh quad's first-run tune, which is saved without a reboot.
`fpv_import_betaflight_diff` also reboots when a feature changed, because
Betaflight does not flag feature changes as needing a reboot.

Still open:

* Vortex ring state. SimITL's propwash noise stands in for it.
* Thrust gain in a fast descent.
* Validation against a logged flight. NeuroBEM's raw Betaflight logs with
  motion-capture positions are the reference to fit next.

### D47. Windmilling props past zero thrust (patch `0030`)

A pilot reported that the Freestyler lost control after 2 to 3 s above
about 130 km/h. Lowering the throttle did not slow it, and it yawed and
drifted until it slowed down. D25 clamped thrust at zero once the axial
inflow passed the zero-thrust speed `v0`. A lower throttle lowers `v0`, so
at speed every prop gave exactly zero thrust. Betaflight then had no
pitch or roll authority, and the props did not brake the quad.

A real prop past `v0` windmills: the blades see negative angles of attack,
thrust goes negative, and the airflow drives the rotor. Isolated-propeller
tests at negative thrust (Goyal, Sinnige et al., TU Delft, 2021 and 2024)
show both effects. The patch models them as follows:

* Past `v0`, thrust is `−CW·½ρv²A·(1 − (v0/v)²)`, with `A` the prop disc.
  It is zero at `v0` and largest for a stopped prop. `CW` = 0.3 lies
  between a stalled stopped 3-blade prop (solidity 0.15 × flat plate 1.2,
  about 0.18) and a freely windmilling disc (4a(1 − a) ≈ 0.36 for an axial
  induction a ≈ 0.1, momentum theory).
* Prop torque keeps 25 % of its static value at `v0` and falls to zero at
  1.2 `v0` (measured shaft power crosses zero a little past zero thrust).
  Past that, the airflow drives the rotor against the ESC's braking.
* The no-load rpm clamp in the motor step applies only when the prop loads
  the motor. Before, a windmilling rotor stuck at the no-load rpm.
* A prop with negative thrust adds no propwash noise.
* Ducts are unchanged: their lip thrust is gone at half `v0`.

The thrust stays monotonic in rpm, so differential rpm keeps its sign at
any speed. Real props stall deep past `v0` and lose some of that authority.
A measured CT(J) table past zero thrust would replace this model.

`high_speed_throttle_cut` flies the Freestyler in ACRO with air mode and
cuts the throttle twice. The first cut is level and nose down at about
130 km/h. The second is in a power dive, at about 140 km/h. In each case
it then flicks full roll and full yaw for 0.25 s. The checks ask for
1.6 g level and 1.2 g in the dive.

With the patch, on libfpv 1.2.4 with the 0.3 ms ESC latency (D46):

| | With the patch |
|---|---|
| Level, speed 1 s after the cut | 131 → 66 km/h (1.85 g) |
| Level, uncommanded rates | 3 °/s |
| Dive, speed 1 s after the cut | 140 → 82 km/h (1.64 g) |
| Dive, uncommanded rates | 8 °/s |
| Roll and yaw flick (both cases) | 571–618 °/s |

Without the patch, measured on libfpv 1.1.5 with the cuts at 120 and
134 km/h (the 2 ms ESC latency then capped the Freestyler near 125 km/h,
D46): 1.09 g level and 0.69 g in the dive, uncommanded rates up to 44 and
191 °/s. The test then fails both braking checks, and in the dive the
check on uncommanded rates. The flicks pass either way (549–611 °/s), so
they only show that the quad stays controllable.

On libfpv 1.0's physics, in ACRO with air mode, the old model kept roll
and yaw at 130 km/h: the inflow (about 37 m/s) was just under the
zero-thrust speed at full rpm (about 41 m/s), so the motor that air mode
speeds up still pushed. The loss of control showed in the dive and in
ANGLE mode, where the old model wobbled at up to 146 °/s after the cut and
then tumbled.

### D27. Battery draw and whoop punch (patch `0013`)

A pilot flew the Air65 II hard for 2:30 and still read 3.8 V at hover; the
real quad would have landed by then. It also took too long to reach its
top climb speed in a punch, where the real one gets there almost at once.

Battery. The Air65 II drew 1.2 A at hover against about 3 A on a real
65 mm 1S whoop; full throttle (14.5 A) was about right. Three causes:

* The motor current came from the output torque only. The no-load
  current `motorI0`, which the model already spends as friction torque,
  was never drawn from the pack. It now is (the Freestyler's hover went
  from 2.5 A to 4.1 A at 25 V, about 5.7 g/W against a real 4–5).
* SimITL took 5 W as a floor for the whole quad, not on top of the
  motors, so at hover it hid the whoop's motors entirely. The
  electronics now draw on top of the motors: `electronicsPower` in the
  quad JSON, 5 W by default (an HD air unit), 2 W on the Air65 II
  (analog VTX at 25 mW, camera, AIO board).
* Sag was `maxVoltageSag × throttle²`, 0.04 V at hover on 1S. A pack with
  `internalResistance` (ohms, pack plus plug and leads) now sags by
  `I × R × (1 + used²)`, the last factor being SimITL's growth as the
  pack empties. The LAVA II uses 35 mΩ: 0.1 V at hover, 0.65 V on a punch.

The 0702 now has `motorI0` 1.3 A and `motorR` 0.33 Ω (motor, ESC and
wiring). A 0702's bench no-load current is lower; the extra lumps the
iron and ESC losses that make a whoop far less efficient at hover than at
full throttle, which a prop with power ∝ rpm³ cannot do on its own. R
keeps full-throttle rpm, and so the top speed, where it was.

`battery_endurance` flies a hard pack as a repeating 4 s cycle (1 s full
throttle, 1 s at 60 %, 1 s at zero, 1 s hover) until the hover cell
voltage drops below 3.5 V:

| | Freestyler 5" | Air65 II |
|---|---|---|
| Hover draw | 4.1 A | 2.0 A |
| Full-throttle draw | 77 A | 18 A |
| Hard pack lands after | 124 s | 140 s (247 of 320 mAh) |

(Air65 II figures after D38. Its logs show 2.45 A at hover on a 3.7 V
cell, about 2.1 A on a fresh one, and replace the 3 A estimate above, the
1.3 A no-load current and the 0.33 ohm.)

Punch. BetaFPV's bench figures (32 g at 23000 kV and 35.4 g at 27000 kV
on the 1219S) give about 34 g per motor and a 5.2:1 thrust to weight.
Even without drag that needs 0.45 s to reach a 60 km/h climb, so the
punch could not be made quicker by drag or motor response alone. Those
figures are for a bare prop on a stand. A whoop's duct adds static thrust
through the suction on its lip, and loses it as the quad climbs.
`ductThrustGain` in the quad JSON is that extra static thrust (0.3 on the
Air65 II, the low end of measured whoop ducts). It fades linearly to zero
at half the zero-thrust inflow speed, about the top climb speed, so the
top speed stays the same. From a steady hover, 90 % of the climb speed now
comes after about 0.5 s instead of 0.7 s (34 km/h at 0.25 s instead of
27), and hover throttle drops from 32 % to 29 %. `flight_realism` now lets
the quad settle for 1 s after the teleport before it punches; the wobble
from the teleport had been costing about 10 % of the thrust.

D38 replaced the bench figures with the real quad's: about 6.5 g per prop
at hover (27000 rpm) and 24 g at 53000 rpm, about 4:1 with the duct. Its
punch builds to 23 km/h in 0.25 s.

### D30. Wind (patch `0017`, `src/shared/world/wind.*`)

Games have weather, and a quad in wind is a different thing to fly: it
leans into the wind to hold position, drifts in angle mode, gets bumped
by gusts, goes calm in the lee of a building and gets rough at its
corners. Pushing the drone with a force would get none of that right.
Real wind changes the *airspeed*, and everything aerodynamic follows from
it: drag, rotor drag, the props' inflow and prop wash. Betaflight then
has to fight the result through its own PID loop, as on a real quad.

**The flight model (patch `0017`).** `StateInput` carries the air's
velocity at the centre of mass and at each of the four motor hubs (world
frame). SimITL subtracts it wherever it used the ground velocity for
aerodynamics:

* each prop's axial inflow (the thrust and torque falloff of D25), prop
  wash and airspeed cooling use its own hub's air;
* frame drag, the Munk and centre-of-pressure moments and the flutter
  use the air at the centre of mass;
* rotor drag uses each hub's air in its prop plane.

Integration stays in the ground frame. Still air (all zero) is
bit-for-bit the old model. The hubs get their own samples so that a gust
that hits one side of the quad changes that side's thrust, and the
torque is what the gyro feels.

**What the host gives.** Only what a game knows: the weather's mean wind
at 10 m (`fpv_wind_set`), moving-air sources it simulates
(`fpv_wind_set_sources`: rotors and jets) and explosions
(`fpv_wind_add_blast`). Everything local is libfpv's job, so every game
gets it the same way.

**Local wind (`WindProbe`, host thread, 10 Hz).** Rays through the same
collision as the drone (static surfaces, objects and the host callback,
whichever is nearer), about 50 per probe:

* Height. The log profile `u(z) = u10·ln(z/z0)/ln(10/z0)` with
  z0 = 0.3 m, clamped to 0.3–2.2×. z is the height over the *lowest*
  ground within 25 m (five down rays): over a 50 m roof it is 50 m, not
  the 2 m to the roof, so a rooftop gets the wind of its height. On the
  ground in the open that is the 0.3× floor (2.4 m/s for an 8 m/s
  weather wind); at Maze Bank height, about 1.9×. Within 3 m of a roof
  that stands well above the ground it is halved at the surface (the air
  that separated at the roof's edge has not come back down), so a quad
  sitting on a skyscraper roof is not blown straight off it.
* Shelter upwind. Five headings ±30° around upwind; at each, horizontal
  rays at the drone's height and 3, 10, 25, 60 and 140 m above it. The
  nearest wall at the drone's height is the obstacle; the highest rung
  still hitting within 25 m of it gives its top. With x = distance /
  obstacle height, the mean wind kept is `1 − cover·deficit(x)`:
  deficit 0.85 from x = 1 (a little more, reversing the flow, right
  behind the wall), falling as `exp(−(x−1)/5)`, so it is mostly back by
  ten heights. `cover` (0..1) is how far below the top the drone is.
  Turbulence rises by up to 0.8× in the wake, most at about one height
  behind it (where the flow reattaches), less in the cavity. The
  numbers are round values from wind tunnel and field studies of
  building wakes (wake length about 10–15 H, recirculation about 1–2 H).
* Windward walls. Three rays downwind, 15 m: a wall ahead slows the
  wind (up to 60 %) and, if it is tall, turns part of it upwards.
* Enclosure. A roof within 60 m and walls within 30 m in at least half of
  eight directions scale the weather down to 5 % (halls, tunnels, car
  parks). Hosts that know about interiors pass `FPV_WIND_ENCLOSED`.
* All of it is low-passed with a 0.6 s time constant, and re-probed at
  once when the wind turns more than 15°. A new or reset drone starts
  without the old drone's memory.

**Gusts (sim thread).** Perlin noise in five octaves at fixed sizes, 60 m
down to 1.2 m, weighted like the von Kármán spectrum around the length
scale (0.6 × height + 5 m, up to 80 m). The size of each octave is
fixed and only its weight follows the length scale, so a changing
length scale never jumps the field. The field is carried along by the
wind (frozen turbulence) through a drift integrated every step, again so
that a changing mean wind never jumps it. It is carried by the *free*
wind, not by the calm air of a wake, otherwise gusts behind a building
would stand still. Each eddy also changes shape over its own turnover
time. The intensity is `1/ln(z/z0)` (0.1–0.35) unless the host gives
one. Across the wind the gusts are 0.8× as strong, vertically 0.55×.

**Sources and blasts.** A rotor wake follows momentum theory: it
contracts to 0.71 R and twice the induced speed one radius below the
disc, then spreads like a turbulent column. Where it lands (a ray from
0.6 R below the hub, past the aircraft's own body) it turns into a wall
jet along the ground. A jet spreads at about 6° and slows past a
potential core of six radii. Both carry gusts of about a quarter of
their speed. A blast is a front running out at 100 m/s (slower than a
real shock, so the push lasts long enough to feel), 40 m/s at the
explosion's radius and weakening as (R/r)^1.5, gone within about a
second.

**Cost.** About 50 host rays per probe at 10 Hz, plus one per rotor
source every frame. In the simulation, five wind samples per step (about
75 noise evaluations): microseconds. The player can turn wind off or
scale the weather's part (F8 > Fly > Wind), saved in `settings.json`. It
is on by default; with wind off, sources and blasts do nothing either.

**Not modelled.** Flow around individual corners (speed-up, corner
vortices), channelling along streets, thermals, and the drone's own prop
wash reflecting off walls. A real CFD solve around the drone (a local
lattice-Boltzmann grid on a heightfield from column rays) would give
corners and streets; the probes were chosen for being cheap and stable,
and they give most of the feel. To reverse: zero the wind inputs
(`fpv_wind_set(NULL)`, or the player's switch); the flight model is then
the D25 one exactly.

### D32. Simulation options: no battery drain, no damage

Players can turn off two parts of the simulation in F8 > Fly (saved in
`settings.json`, `fpv_sim_set_options` for the game): the battery's drain
and the damage to props and motors. Both are on by default.

- **No battery drain** puts back the charge each step drew
  (`Flight::keepBattery`), so the pack freezes at the level it had when
  drain was turned off: a half-flown pack stays half-flown, and the
  mAh counter holds its reading. A respawn or repair (SimITL's Repair
  command, run outside the step) still fits a full pack, which then stays
  full. Topping up to full every step was the first version, but it made
  turning drain off mid-flight refill the pack, which players read as
  a free charge. The sag is computed inside the step from its current
  (D27), so the OSD voltage still dips in a punch and comes back at hover.
- **No damage** ignores every source of prop damage in libfpv (strikes,
  `FPV_MATERIAL_KILLS_PROPS`, `fpv_drone_damage_props`) and keeps the
  windings 1 C under SimITL's burn-out temperature before and after each
  step, clearing the burned-out flag (`Flight::keepMotors`). The motors
  still warm up, so the OSD's ESC temperature reads true. A kamikaze
  warhead still destroys the drone: that is its own feature, not damage.
- `fpv_drone_damage_props` is how the game damages props from what libfpv
  cannot see (fire, a water volume, bullets, see INTEGRATION.md "Damage").
  It goes through the same switch, so the game never has to check it.

Reversing: drop the two checks; nothing else depends on them.

### D46. ESC latency of 0.3 ms (patch `0029`)

SimITL modelled the ESC with a 2 ms delay and a 100 Hz low-pass on the
motor voltage. At 35 Hz that is about 25 + 19 = 44 degrees of phase lag,
on top of the motor's own spin-up lag. Real latency is much smaller: a
DShot600 frame takes 27 us, and the ESC loop and one PWM period add a
fraction of a millisecond. The winding's L/R of a 5-inch motor is about
0.15 ms, a corner near 1 kHz. SimITL patch `0029-esc-latency.patch` sets
0.3 ms and 1 kHz.

The delay and the filter alone, run at SimITL's 8 kHz step with a sine on
the motor command:

| Frequency | Before: gain, lag | After: gain, lag |
|---|---|---|
| 10 Hz | 0.995, 12.7 deg | 1.000, 1.3 deg |
| 35 Hz | 0.944, 43.7 deg | 0.999, 4.5 deg |
| 100 Hz | 0.707, 114.8 deg | 0.995, 12.8 deg |

With this repository's Betaflight 2025.12 and its default filters, the
loop had enough margin, and the flight numbers change little: the
freestyler-5 tops out at 143 instead of 140 km/h, and its full-throttle
draw is 79 instead of 74 A (`flight_realism`, `battery_endurance`). The
margin matters as soon as Betaflight's filters add lag. Bidirectional
DShot, the RPM filter and 3 dynamic notches add that lag. With them and
the old latency, the quads oscillated on roll at about 35 Hz at full
throttle. The freestyler-5 then reached only 101 km/h and drew 95 A. With
0.3 ms it flies 144 km/h at 77 A. A sweep showed that either part of the
change alone also removes the oscillation: 0.5 ms with the 100 Hz filter,
or 2 ms with a 500 Hz filter.

### D38. The Air65 II against its own blackbox logs

The Air65 II preset was built from parts figures (D25, D27). Pilots of the
real quad found libfpv's less reactive and lively than flying it indoors.
It is now calibrated against a real Air65 II on the preset's own tune
(the `.diff.txt` is that quad's): 24 armed flights in a room, about
8 minutes at 810 Hz (gyro, setpoints, motor commands, eRPM, current,
voltage), and the goggles' DVR. Each finding was checked by replaying the
logged sticks into libfpv (manual timing, the log's pack voltage) and
comparing with the log.

**Thrust.** The accelerometer against the motors' rpm gives
8.5e-11 N per rpm² per prop, duct included. That is 6.5 g at the hover's
27000 rpm and 24 g at the 53000 rpm it reaches flat out, about 4:1. The
preset had 2.2 times that: it hovered at 18000 rpm with 7.4:1. Its
`propThrustFactor.z` went from 0.33 to 0.151; `ductThrustGain` stays 0.3.

**Motors.** rpm against motor command × voltage, and the pack current,
fit kV 25000 with `motorR` 0.226 ohm, `motorI0` 0.25 A and
`propTorqueFactor` 0.0065. The old 1.3 A no-load current was more than
5.5 % idle could drive: the props stood still at idle, where the real ones
turn at 3000-4000 rpm. eRPM follows the command about 25 ms behind going
up and 35 ms going down, after about 2.5 ms; `propInertia` 2.2e-8 gives
about 30 ms with SimITL's ESC delay and filter.

**Dynamic idle (rpm telemetry).** The real quad runs bidirectional DShot
with dynamic idle (`dyn_idle_min_rpm = 30`) and the RPM filter. With
dynamic idle on, Betaflight starts the motor range at zero drive instead of
`motor_idle` and holds the minimum rpm instead. Without rpm telemetry the
simulator kept the 5.5 % offset under every throttle: +0.036 motor command
throughout, about 10 % more thrust at hover. A replayed indoor flight
climbed 150-280 m. Now SimITL feeds every motor's rpm to Betaflight as
DShot telemetry (SimITL `0021`, Betaflight `0018`), and the replay stays at
room height, with motor commands and rpm within a few percent of the log.
Quads whose tune has no dynamic idle only gain the RPM filter.

**Inertia.** Angular acceleration against the rpm differences at flips
gives roll 8.5e-6 and pitch 1.2e-5 kg m²; a parts estimate gives 7.5e-6
and 9e-6. Both axes were 1e-5. `invInertia` is now 118000 (roll, z) and
83000 (pitch, x).

**Pack.** Voltage against current in five logs: 45 mOhm, not 35.

**ESC start.** Every motor starting from standstill (arming, each push of a
turtle flip) stays at 0 rpm for about 0.1 s, then spins up. SimITL `0022`
drives nothing for 0.12 s below 300 rpm. Real dynamic idle keeps motors
running in flight, and so does the simulator's.

**Turtle.** The logged flips: full power held (`crashflip_rate` 0, in the
Air65 II's tune, D21), about 60000 rpm backwards, about
14500 deg/s². Reversed props now give 30 % of their forward thrust, not
50 %, and no duct lip thrust (`0023`).

**Turbulence.** Indoors the real quad is bumped all the time: its rate
error in 3-30 Hz, as a median over half-second windows, is about twice
the clean simulator's. Its own wash comes back round in a room. Each rotor
now gets unsteady thrust, `rotorTurbulence` in the quad JSON (the share of
thrust, standard deviation; 0 by default, 0.015 on the Air65 II), as a
Gauss-Markov process with a 60 ms correlation time (`0024`). That matches
roll and pitch; 15 ms put the power above 10 Hz and overshot there.

**Perched yaw.** Sitting on the floor at zero throttle, full yaw turns the
real quad at about 500 deg/s after 0.2 s. The simulator does that on a
floor with friction 0.3-0.4; on 0.6 it turns slower. The default material
friction was then 0.3, a smooth floor, and rough ground 0.6 where the
game set it. D43 put the default back on outdoor ground.

Not changed:

* Air mode. The real quad flies with `feature -AIRMODE` (its logs show the
  non-air-mode mixer); the preset keeps libfpv's air mode on (D25). Without
  it, zero throttle is looser, and full yaw on the floor drives the motors
  half as hard: about 0.45 against 0.78. With air mode the simulated Air65
  II hops off the floor in that yaw, as a real one with air mode would.
* Heave. Thrust against vertical speed in the logs falls about 5 % at
  ±1.25 m/s; the model loses about 3 % climbing and nothing descending.
* Yaw buffeting stays below the log's. The unsteady thrust doesn't change
  the motors' reaction torque.

The `air65_blackbox` test checks the hover rpm and drive, the idle rpm and
the ESC start against the logs.

### D39. Perching on moving surfaces

A quad sitting on a surface object (a car roof, a lift, a deck) bounced
and fell off in almost every case. The `perch_moving` tests now put a
disarmed quad on a deck moved like a car (20, 50 and 130 km/h, speeding
up and braking, a 25 m bend, a bumpy road), a lift, the standalone's
platform, a turntable and a rocking boat deck. The host's frames are 12-24
ms with 40 ms hitches. `perch_moving_threaded` runs the same in real time.
Four causes, four fixes:

* **The path between moves.** A surface went from where it was to the new
  pose over the last move's interval, then stood still until the next
  one. Frames are uneven, so it kept stopping dead and jumping, and its
  velocity (distance over interval) was off by the jitter. At 36 m/s, 3 ms
  is 11 cm. It also always lagged one frame behind. Now each object keeps
  its last moves. The surface follows the least squares line through the
  last 60 ms of them (pose and turn), moved on at its velocity. Each new
  move bends the path over to its new line within 50 ms, as a cubic
  Hermite with no jump in velocity. Contacts get that path's own velocity.
  Without new moves it goes on for four of the host's intervals after the
  last one came (0.1-0.3 s), then stops; a gap of 0.5 s or a jump of 1 m
  (0.5 rad) off the path starts afresh.
  Positions are kept from an anchor near the object: rounding the path to
  float steps at 2.5 km made a slow deck carry the quad a third too far.
* **When a move is for.** The simulation's clock, read when the move
  comes, is a few ms early or late against the game's (and in whole
  `sim_rate_hz` steps). Smoothing that noise out needed a long fit and a
  slow blend, and the surface lagged the drawn car by 50-75 ms (2 cm on a
  bumpy road). Moves now wait for the host's own clock. Threaded, they wait
  for the next `fpv_drone_tick`: the frame's time is the sum of its
  `frame_dt`, mapped to the simulation's clock at the rate the simulation
  runs against it (the last second) and pulled to it over 0.5 s. Manual,
  they wait for the next `fpv_step`, stamped with the sum of the steps.
  `fpv_step` carries the remainder of a whole step to the next call, so
  the simulation's clock keeps to the host's. A host that moves its
  surfaces after it ticks or steps gives poses for the time already
  reached, not the coming one. Each move carries both times. On uneven
  frames only the right one lines the moves up on a smooth path (the
  residual of a parabola through the last 12), so one world-wide tally
  picks it. Moving after the tick costs one frame of latency, nothing else.
* **Substeps.** All the substeps of a step met the surfaces where they
  are at the step's end. Each now meets them at its own time.
* **Resting contact.** Penetration was pushed out all the way, so a
  sphere sat exactly on the surface and every other substep found no
  contact. In those, the pull down a slope or the deck's acceleration
  went unchecked. The quad crept down a 15 degree slope that friction 0.3
  holds, and off a roof that held it. The push now leaves 0.5 mm
  (`kContactSlop`, as Box2D's slop) and the contact persists.

What decides whether a quad stays on is then physics: friction × weight
against the deck's acceleration and the drag of the air it moves through.
On the tests' car paint (friction 0.5) the 580 g 5" stays at 50 km/h,
speeding up and braking at 2 m/s². At 130 km/h its frame drag (about 9 N)
blows it off. The 29 g Air65 II holds at 20 km/h; at 40-50 km/h its drag
beats its grip. That agrees with the research. Borowczyk et al. (2017)
landed a quad on a car roof at up to 50 km/h. The quadrotor perching
work (the Hitchhiker gripper, 2022; Sherbrooke's friction landing gear)
needs suction cups, grippers or reverse thrust for faster or steeper
surfaces. No air moves with the car: the quad feels the full airspeed,
not the slower air of a roof's boundary layer.

**Reversing it** means going back to interpolating each move over its
interval in `CollisionWorld::moveObject` and applying moves at once in
`fpv_surface_object_move`.

### D41. Perching on what the host's raycast hits

D39 covered surface objects. A game whose world is its own line test (GTA
SA, through `fpv_world_set_raycast_callback`) gives libfpv only ray hits:
each became a plane that stood still until the next tick. On a car at
20 km/h the quad stayed where the roof had been and fell off within a
second; on a parked car it sat still in some spots and bounced in others.
Two causes:

* **Planes didn't move.** A hit had no velocity and no frame: the plane
  froze between ticks and friction had nothing to carry the quad with.
  `fpv_world_set_raycast_callback_ex` lets a hit say where the thing it
  hit is (`FPV_RAYCAST_HIT_POSE`, keyed by `object_id`). Each such thing
  becomes a *mover*, an object with no triangles that follows the same
  D39 path through the poses, timed for the tick's frame
  (`Lib::frameStamp`). Its planes are kept in its frame and ride with it;
  contacts get its velocity and spin. A mover with no pose for 2 s is
  dropped. The `perch_moving_raycast` test runs every `perch_moving` deck
  through the callback only; without the pose a 20 km/h car loses the quad
  at once, with it the results match the surface object's.
* **Planes stood where the surface isn't.** A plane is the surface's
  tangent at one hit point, extended 0.75 m. On a curved roof that is
  centimetres off a few decimetres away: in GTA SA the centre's sideways
  rays met a Greenwood's raised roof rim 0.3 m out, with normals tilted up
  to 27°, and those planes stood 4 cm above the roof under the arms. The
  quad tipped onto them, fell, and kicked up again (2-8 % of frames off
  the roof in a turn, 6-9 cm up). As the car turned, the world-fixed rays
  swept the rim and the planes changed every tick. Two fixes:
  * *Cuts.* A ray that went into a plane's solid side on its way to
    something further proves the plane wrong there. Each plane keeps up to
    8 such crossings (`Contact::cuts`, or where a ray starts behind it: a
    sphere is there) and stands only where it is nearer its own hit point
    than any of them. That's a Voronoi split between evidence for and
    against, with nothing to tune. A flat surface gets no cuts (every ray
    ends on the plane, within 1 cm), and neither does a concave one (its
    tangents are under it). A convex one is cut back to around each hit.
  * *Probes from the spheres.* Near a surface (a hit within the drone's
    size + 15 cm), each sphere but the body's (whose rays are the centre's)
    casts six short rays (down, up and four level ways, plus its own down
    when tilted) of its radius + 12 cm. That's about 54 more rays a tick,
    1-7 µs each in GTA SA. Every support point then has a plane measured
    right under it, and the rays' free stretches give the cuts.

In GTA SA with the perch autotest (gtasa-fpv), the same 20 km/h turn at
15°/s went from 59-92 mm of lift, 11-33 cm of slip and 2-8 % of frames off
the roof to 0 mm, 3.8 cm and none. At 40 km/h the lift went from 126 mm to
1 mm. Parked, on five car models and near the roof's edges, the quad doesn't
move. The tests' decks (flat, a channel, a 1.5 m dome) never made phantom
planes, so they only guard against regressions; the evidence is the
game's.

**Reversing it** means dropping the probe block and the cut loop in
`refreshRaycastProxies` (frame.cpp) and the `standsAt` checks in
`CollisionWorld`; the movers are independent of them.

### D48. DShot ESCs and the RPM filter

The simulated ESCs take DShot (SimITL `0031`). A DShot throttle of 48 to
2047 drives the simulator like PWM's 1000 to 2000. DShot commands stop the
motor while they are sent and go out at Betaflight's pace, as the platform
drivers send them. The ESCs do not act on the commands themselves: turtle
mode still reverses the motors from `isCrashFlipModeActive()` (D21), and
the beeper switch's beeps are libfpv's own (D31).

**Telemetry.** The ESCs report their rpm (SimITL `0021`, D38) only with
bidirectional DShot (`dshot_bidir = ON`), as real ESCs do. With
`dshot_bidir = OFF` or PWM, Betaflight gets no rpm: no RPM filter, no
dynamic idle, and `dshot_telemetry_info` says it is off.

**Defaults.** The first-run setup, every preset and every import set
DShot600 with bidirectional DShot, so the RPM filter and dynamic idle work
without setup, as before. An EEPROM made by an older libfpv (PWM was
forced) gets them once, with the EEPROM upgrade `dshot-bidir-6`. After
that the pilot's choice stays: `ensureEssentials` accepts DShot with or
without telemetry, and PWM. Other protocols (OneShot, MultiShot, brushed)
go back to DShot600. A change of the protocol family or of `dshot_bidir`
reboots Betaflight at the next `ensureEssentials` or import
(`bfb_features_pending`), because the motor driver starts at boot.

**Flight.** Before this, the motors ran on PWM with the rpm telemetry
always on. On DShot with bidirectional DShot the same quads fly the same:
`flight_realism` gives the freestyler-5 126 km/h (125 on PWM), the
`air65_blackbox` idle 4470 rpm (4422).

**Proof that the filter filters.** `fpv_betaflight_debug` (the
`Server::debugValues` call) returns Betaflight's `debug[]`, as the blackbox
records it. The `rpm_filter` test hovers the freestyler-5 on slightly bent
props (damage 0.2), holding its height on the throttle:

* `debug_mode = RPM_FILTER`: each motor's notch frequency, 186 Hz, against
  the simulated rpm/60 (within 5 %).
* `debug_mode = GYRO_FILTERED`, roll and pitch sampled at 1 kHz for 1 s,
  amplitude within 6 Hz of the motor frequency and twice it: 0.06 to
  0.14 deg/s with the RPM filter, 3.4 to 6.0 deg/s with
  `rpm_filter_harmonics = 0`. SimITL adds gyro noise at 1, 2 and 3 times
  the motor frequency, in proportion to the props' damage + 0.05.
  - On straight props that noise stays under 1 deg/s at hover, and the
    debug values are whole deg/s, so it rounded to 0 on some runs and not
    on others. Bent props make it clear.
  - A plain RMS of the filtered gyro also counts the quad's slow motion (a
    few Hz), which the RPM filter is not for. After some earlier tests that
    motion alone reached 7 deg/s, so the test measures the motor band.
* `dshot_bidir = OFF`: no telemetry, and the quad still arms and hovers.

**Top speed.** From the rpm telemetry (D38) until the 0.3 ms ESC latency
(D46), the freestyler-5 topped out at 125 to 126 km/h. The gyro at full
throttle, 80 degrees of tilt (GYRO_FILTERED, every 2 ms over 4 s):

| | Top speed | Roll, RMS | Roll |
|---|---|---|---|
| RPM filter on, 2 ms ESC delay | 126 km/h | 54 deg/s | ±68 deg/s at 20 Hz |
| `rpm_filter_harmonics = 0` | 142 km/h | 7 deg/s | noise only |
| `dshot_bidir = OFF` | 142 km/h | 7 deg/s | noise only |
| RPM filter on, 0.3 ms ESC delay | 144 km/h | 0.1 deg/s | none |

So the cap is a roll oscillation at 20 Hz: the notches' phase lag on top
of SimITL's 2 ms ESC delay. Dynamic idle plays no part (the second row
keeps it). With the 0.3 ms ESC delay of D46 the RPM filter runs and the
oscillation is gone.

## Presentation

### D14. Overlay: libfpv is a "legacy" ImGui backend

Dear ImGui 1.92 supports dynamic font atlases (`RendererHasTextures`), but
that would push texture create/update/destroy requests onto every host
renderer. libfpv does not set the flag. It bakes ImGui's scalable default
font once at 32 px into one RGBA atlas (`FPV_TEXTURE_OVERLAY_FONT`) and
draws it at `16 px × ui_scale`. The host uploads at most two static
textures (overlay font, OSD font) and draws plain indexed triangles, so its
renderer snippet stays about 60 lines. The overlay draws its own mouse
cursor (`io.MouseDrawCursor`), because games usually hide the OS cursor.
No `imgui.ini` is written. ImGui is compiled inside libfpv with hidden
symbols, so it cannot clash with a game's own ImGui.

Overlay values for Betaflight settings are read and written with CLI
`get`/`set` on the simulation thread (`BfSettingsCache`) and refreshed
every second while the overlay is open. Configurator edits therefore show
up, and overlay edits show up in the Configurator after its next read.
Sliders write live and `save` on release.

### D15. OSD

Betaflight Configurator's MAX7456 font (`default.mcm`) is embedded and
parsed at runtime into a 192×288 atlas. `fpv_osd_draw_data` returns quads
in the same draw-data format as the overlay, so a host needs only one
renderer. `fpv_osd_render_rgba` rasterises on the CPU for hosts that
prefer a texture. An analog VTX's canvas is the 30×16 grid; an HD VTX's
is its own (53×20), drawn in libfpv's HD font (D55). The "HD look" (the
analog grid in Configurator's `bold.mcm` in a 16:9 box) is gone since
D55: it only swapped the font.

**NTSC shows 13 rows (2026-11).** A real OSD chip fits 13 rows of 18-line
glyphs in NTSC's 240 field lines, and Betaflight's displayport says so:
elements below row 12 move up to it at boot. libfpv used to draw 16 rows on
every camera, so an NTSC picture got its glyphs cut or squeezed (D34).
Betaflight's video system now follows the quad's camera: `vcd_video_system`
is NTSC for an analog NTSC camera, PAL otherwise (digital keeps the 16-row
canvas), set by the first-run configuration, a diff import (which starts
from `defaults`) and a check whenever a quad is activated or its camera
changes, which reboots Betaflight when it changes (SimITL patch `0019`
gives the displayport its rows). The first-run layout has an NTSC
version (rows 12-15 three rows up, rows 5-11 one), and a
layout still exactly libfpv's default for the other system is swapped for
it; a player's own layout is left to Betaflight, which moves what falls
below row 12 onto it, as a real flight controller does. The F8 OSD editor
and `fpv_osd_draw_data` (the same grid as the video feed draws it) follow
`osdVisibleRows()`, and so does the warhead's centred OSD.
`frame.osd` stays 30×16: rows 13 to 15 are blank on NTSC.

**The default layout is the maintainer's (2026-12).** A fresh EEPROM gets
the layout the maintainer flies their own 5" freestyler with: RSSI dBm, LQ
and TX power top left, cell and pack voltage, current and mAh top right,
the craft name and compass bar on the top row, throttle, flight mode and
the flight's distances bottom right, the GPS speed and home arrow and
distance bottom centre, timer 2 (total arming time) bottom right, the pilot
name bottom centre, and the warhead state bottom left in kamikaze games (D61).
G-force, altitude and "DISARMED" are hidden. `pilot_name` is literally
"pilot_name", a placeholder the player replaces. Existing EEPROMs keep their
layout.

A camera shown wider than 4:3 (`presetOsdWide`: an analog camera whose
`displayAspect`, or `aspect`, is above 1.4, such as a tiny whoop's 4:3 NTSC
camera on a 720 x 480 DVR at 3:2) gets the layout the maintainer flies their
Air65 II with instead, since the 4:3 one crowds its corners once stretched:
RSSI dBm, LQ and TX power top left, pack voltage, current and mAh top right,
the craft name in the corner, the flip arrow and warnings in the middle,
throttle, flight mode and timer 2 bottom right and the pilot name bottom
centre; cell voltage, crosshairs, compass, GPS speed, the home arrow and
distances are hidden. In kamikaze games the warhead state goes centred on
row 3. Both layouts set the same elements, so the check on quad activation
swaps a default layout for the camera's whenever the video system or the
aspect changes (a `defaults` in the CLI writes the camera's one directly),
and moves the warhead's element if it is still at another layout's default.

**Three OSD profiles (2026-11).** SimITL's target built Betaflight with
one OSD profile, so a real quad's diff with elements in profiles 2 and 3
lost them and `osd_profile` did not exist. It now has three (SimITL patch
`0025`), with the EEPROM layout kept (Betaflight patch `0019`): an
element shows in the profiles whose visibility bits (11 to 13) it has,
and the active one is `osd_profile`, switched by the CMS, the
Configurator, an OSD profile adjustment on a switch or the F8 OSD tab's
profile buttons. The tab edits the active profile, so its live preview
is what the pilot sees. libfpv's CLI `save` does not reboot, so
`bfb_cli_run` applies a changed `osd_profile` itself
(`changeOsdProfileIndex`), as the reboot does on a real quad. libfpv's
first-run layout stays in profile 1.

*Only where the camera preset asks (2026-11).* Making every NTSC camera
13 rows was wrong for most quads: the Freestyler and the Nomade (Caddx
Ratel 2) lost their bigger 16-row layout. NTSC's 13 rows are now a camera
preset's `"osdRows": 13` (only the BetaFPV C03, the Air65 II's, whose DVR
D34 measures); every other camera keeps 16 rows and Betaflight's video
system PAL, NTSC picture or not (`presetNtsc()`). The feed tells the
renderers in `fpv_video_feed.osd_rows`; a renderer reading a libfpv older
than it keeps 13 rows on NTSC.

**How often each element changes, measured on DVRs (2026-12).** Three
recordings of real Betaflight quads were stepped through frame by frame:
an Air65 analog DVR (720 × 480, 60 fields a second), and two HD goggle
recordings (30 fps), one of a 6S quad over a car park and one of a
mountain flight with GPS coordinates on screen.

- No element is refreshed on its own, slower schedule. Battery voltage
  (per cell and total), current, throttle, RSSI dBm, LQ, altitude, GPS
  speed and coordinates all change on one grid of OSD frames: every 5
  fields at 60 fps and every 2 or 3 frames at 30 fps, which is 12 Hz,
  Betaflight's `osd_framerate_hz`.
- What looks slower comes from the value's source, not the OSD. GPS
  values (speed, coordinates, distance) skip about one OSD frame in six,
  as a 10 Hz GPS seen through a 12 Hz OSD does. The flight timer changes
  once a second, and TX power, satellite count and temperature change
  only when the value does.
- On analog the elements of one frame land up to one field apart (the
  throttle a field after voltage and current). The OSD chip shows a frame
  as Betaflight draws it, an element at a time.

libfpv already behaves this way: it runs Betaflight's own OSD task, so a
headless flight shows the grid changing 12.0 times a second, every
element in the same OSD frame, with a 10 Hz GPS (`bfb_gps_update`). It
does not reproduce the analog stagger of a field. So nothing on the
Betaflight side needed slowing down. The cost was on the client:
`fpv_osd_draw_data` rebuilt its quads (about 5800 vertices of font
pixel runs for a full layout) on every rendered frame, while the grid
changes 12 times a second. It now keeps the last draw data while the
grid, size, style, rows and aspect stay the same, on every platform. The
console's glyph quads did this before. At 144 Hz this measured 12 µs a
frame before and 1.5 µs after (Apple M-series, release build). A host
that wants to skip re-uploading the mesh as well can compare
`frame.osd_revision` (the analog video renderers already keep their OSD
texture until the grid changes).

### D15b. RC packets at a link's rate; a fast Configurator (Betaflight patch `0011`, SimITL patch `0018`)

SimITL's receiver used to answer "new frame" on every scheduler pass.
Betaflight runs one non-realtime task per pass after the gyro and PID, so
its event-driven RX task took about 6000 slots a second (three states per
frame) and starved everything else. Measured per simulated second:
OSD 12 calls (0 to 3 finished frames, a full redraw every 0.3 to 0.5 s),
SERIAL (MSP) 33 instead of 100, ATTITUDE 50 instead of 100.

- RC packets now arrive at a packet rate, 500 Hz by default (ELRS
  freestyle; `SimITL::BF::setRcPacketRate`). Each packet is reported once
  and Betaflight keeps the last sticks between packets, like a real
  receiver, which adds 0 to 2 ms of realistic RC latency. Every task now
  runs at its rate, and the OSD redraws at `osd_framerate_hz` (Betaflight's
  default 12 Hz), like a real quad's.
- A lost packet (radio lost, or the link simulation's loss hook,
  `setRcPacketLossHook`) is reported as `RX_FRAME_DROPPED`. Betaflight
  patch `0011` keeps a pass with no packet from counting as a lost one, so
  Betaflight's own link quality is that of the packets.
- The Configurator sends one MSP request, waits for the reply, then sends
  the next, so the round trip sets how fast it navigates. It was 20 ms
  (measured with the RX fix already in): the websocket thread slept 10 ms
  between `lws_service()` calls, and a request waited for the next run of
  the SERIAL task (100 Hz). Now `wsWrite()` wakes the websocket thread with
  `lws_cancel_service()` once per reply (the thread sleeps only while no
  server runs), and simulator builds run the SERIAL task at
  `serial_update_rate_hz` or 1 kHz, whichever is higher. The setting and
  everyone's EEPROMs stay as they are. A round trip is now 1 ms, at about
  4 % of one core for the whole simulation.
- With the RX task at a real packet rate, Betaflight's stick commands work
  as on a real quad. Before, the RX task's interval rounded to 0 ms, so
  the 50 ms hold never added up. Disarmed in ANGLE mode, full throttle plus
  pitch or roll trims the accelerometer and saves; throttle low with yaw
  left, pitch down and roll right saves; and so on.

### D16. Audio

`fpv_audio_read` is called from the host's audio thread. It never takes
the API lock: parameters (RPM, load from current, prop damage, pan from
motor position) are copied under a small mutex once per host frame and
glided over 15 ms. Each motor mixes a band-limited blade-pass saw
(harmonics above Nyquist dropped), the motor's electrical whine (7 pole
pairs), RPM-tracking low-passed noise scaled by load, and a
once-per-revolution wobble from prop damage. Betaflight's beeper is a
2.7 kHz tone. The output is soft-clipped with `tanh`. The beeps and the
hearing from the pilot are D31. The whoops don't play this generic sound but
one measured on a real Air65 II (D66).

### D17. Motor state is cleared on spawn and despawn

SimITL's `Reset`/`Repair` commands keep the motor model (RPM, ESC filters,
2 ms delay line). A drone deleted at hover throttle came back with
spinning props, popped up 5 cm and tripped ANGLE (found by test ordering).
`Flight::stopMotors` clears that state.

### D18. Shipped presets use Betaflight's stock tune

SimITL's per-quad `.bin` EEPROMs load fine (version 178), but differ from
defaults only in `feature -GPS -TELEMETRY`: there are no modes and no
tune. So libfpv ships no per-preset tune. The `<preset>.diff.txt`
mechanism (D7) is there for preset authors.

### D31. Hearing the drone from the pilot, and two beepers

**Beeps.** Betaflight's beeper output is split by its reason. While the
pilot's BEEPER mode switch is on (`bfb_beeper_switch`) the beeps come from
the motors, as DShot beacon beeps do on a real quad (a 1.76 kHz tone through
the windings), and follow the motor volume. Every other beep (arming, low
battery, failsafe) is the 2.7 kHz piezo buzzer, with its own volume. So
muting the beeps never silences the lost-drone finder.

**Where it is heard.** The player picks Auto, the drone or the pilot (F8 >
Camera & sound). Auto hears it onboard in the FPV and chase views and from
the pilot in the LOS and pilot views; the game reports its view with
`fpv_set_view` (FPV_VIEW_PILOT is the F key, D33). Onboard is the sound as
before. The two are always both computed and cross-faded over 150 ms, so
switching views does not click.

**From the pilot.** The ear is the pilot's head (1.6 m above
`pilot_position`, facing north) or the game's listener
(`fpv_audio_set_listener`), which the game sets by the view:

- *The pilot view (F): the game's camera.* The player is back in the game,
  which hears everything else from its camera, so the drone is heard from
  there too: panned where it is on the screen, like any other sound of the
  game. In a third-person game that camera is behind the character or
  orbiting them; that is how the game sounds, and the drone fits in.
- *The FPV and chase views, with "the pilot" chosen: the pilot character.*
  The picture is the drone's, so no camera stands for the pilot; the ear
  is the character's head, facing the way their body faces, so a drone on
  their left is in the left ear. A first-person game's camera is the head,
  so it passes that. An animation that turns the character to watch the
  drone (SM64's Mario turns his head, then his body) doesn't turn the ear:
  the game keeps the facing the player gave them, or the drone would be
  centred whatever it does.
- *The LOS view: its own camera,* whatever listener the game passes. Its
  picture is the pilot's eyes turned to the drone (`frame.los_camera`), the
  pilot's own first-person view, so the drone is ahead, in the middle as on
  the screen; what the pilot hears of it is its distance, height and the
  walls in between, not a side.

The model, from the literature on outdoor sound propagation:

- *Travel time and Doppler.* The drone's mono signal goes through a delay
  line (2 s, 690 m). The read point is the emission time,
  `tau = r / (c + dr/dt)` with c = 343 m/s, so its change gives the moving
  source's shift `f c / (c - v)` exactly (checked: 1760 Hz at 40 m/s gives
  1993 / 1576 Hz approaching / receding, theory 1992 / 1576). The host sets
  tau once a frame, a staircase: the read point follows it through three
  one-pole stages of 40 ms, per sample. Following each step within one
  audio block instead (the first version) swung the pitch by 15 % at
  25 fps, heard as a wobbly drone; now the ripple is under 0.3 %
  (`fpv_synth_tests`: a drone receding at 20 m/s, hearing set at 25, 30 and
  60 fps). The lag, about 0.12 s, only delays the shift. It moves at most
  half a sample per sample; a jump of 17 m or more between two updates is a
  teleport and is taken at once.
- *Spreading.* 1/r (6 dB per doubling), with the onboard level equal to the
  level 2 m away, so a fly-by of the pilot matches the onboard sound.
- *Air absorption.* About proportional to the frequency squared (ISO 9613-1
  at 20 C, 70 % humidity: about 5, 10, 33 and 117 dB/km at 1, 2, 4 and
  8 kHz), so the highs go first: a one-pole low-pass at the frequency where
  the loss is 3 dB, `sqrt(3 / (2e-9 r))` (12 kHz at 10 m, 4 kHz at 100 m,
  1.7 kHz at 500 m).
- *Walls.* Rays from the ear to the drone, 10 times a second, through the
  drone's collision world and the game's raycast; hits within 0.5 m of the
  last one are the same wall (both faces), up to 4. Sound gets past an
  obstacle two ways, both losing the highs first: through it (the mass law,
  TL = 20 log10(f m) - 47 dB, so a wall passes the bass) and around its
  edges (Maekawa's barrier diffraction, 10 log10(3 + 20 N) dB with the
  Fresnel number N = 2 delta / lambda, capped at about 25 dB in practice).
  libfpv does not trace the edges; it takes the result: 6 log2(1 + n) dB
  for n walls (6, 9.5, 12, 14 dB) and a 12 dB/octave low-pass at
  20000 / (1 + 3 n^1.5) Hz (5 kHz, 2.1 kHz, 1.2 kHz, 770 Hz). A building
  is two walls (its two faces), so a drone behind a house loses about
  10 dB and its highs, keeping its blade-pass tone (around 1 kHz for a
  5"): duller, but clearly heard. It was 12 log2(1 + n) dB and
  20000 / (1 + 11.5 n^1.5) Hz (1.6 kHz behind one wall, 620 Hz behind a
  building), and players heard a drone behind a single wall as nearly
  gone: a real one isn't, as its sound bends round the edges and
  reaches the ear off everything else around. The room's reverberation
  loses only half the walls' dB (the square root of their gain): the
  diffuse sound comes from every side.
- *The ground.* The reflection off the ground under the ear (an image
  source), at half the level: a copy a little later, which comb-filters the
  direct sound and sweeps as the drone climbs or comes closer, the familiar
  "phasing" of a fly-by. Only below 1.5 kHz (a one-pole low-pass on the
  reflection): grass, dirt and asphalt are rough at the highs' wavelengths,
  so their reflection does not add up coherently. Unfiltered, the whole
  sound was comb-filtered into a flanger. Its delay is smoothed like the
  direct sound's, and so is the slap echo's.
- *The game's own sounds.* `FPV_DRONE_HEARD_FROM_PILOT` in `frame.flags`
  says the drone is heard from the pilot, so a game can hear everything
  else from there too: in the FPV and chase views its listener at the same
  ear as the drone's (the character's head and facing, what it passes to
  `fpv_audio_set_listener`), so the drone and the game's sounds pan alike.
  It was `frame.los_camera`, the head turned to the drone, which put the
  game's sounds on other sides than the drone's. Then the whole
  scene sounds as it does to a real pilot whose drone is far away, which
  the drone alone from the pilot, over the game's sounds at the drone,
  does not.
- *Echoes and reverberation.* Six horizontal rays and one up, 40 m, around
  the ear (or the drone, when heard onboard). The share of directions with a
  wall gives a slap echo (there and back to their mean distance, weaker
  farther away); a roof makes it a room. The reverberation is a Schroeder /
  Freeverb network (four damped combs, two all-passes) with RT60 0.3 s plus
  0.04 s per metre of mean room size indoors, 0.6 s outdoors. Its send falls
  with the square root of the distance while the direct sound falls with
  the distance, because a room's diffuse sound hardly depends on where the
  source is: far drones sound wetter, the main distance cue indoors.
  Onboard, a quarter of the send: a room around the drone is audible, but
  the props are close.

- *The two ears.* The output is stereo (`fpv_audio_configure(rate, 2)`).
  The drone's direction in the ear's frame (the listener's rotation, or
  the pilot's head) gives its side and whether it is ahead or behind.
  With no listener the pilot stands facing north (the host's forward axis,
  level against gravity) and keeps facing it, so the side is the drone's
  real side of the pilot: west is left, east right, south behind. (It was a
  head turning after the drone with a 0.3 s lag; a hovering drone was then
  always centred and a moving one was heard on the side it flew towards,
  which players heard as the pan following the drone's heading, not its
  place. A game whose pilot faces elsewhere passes its head as the
  listener.) Three cues,
  all on the direct sound (with its ground reflection and echo):
  - an equal-power pan, narrowed to 80 % so the far ear keeps -13 dB, as a
    real head lets the lows round to it;
  - the interaural time difference, Woodworth's `(a / c)(theta + sin theta)`
    with a head radius of 8.75 cm: up to 0.66 ms, the far ear reading a
    short delay line (fractional, linearly interpolated). The delay passes
    from one ear to the other through zero, so a crossing drone never
    jumps;
  - head shadow: the far ear loses up to half of what is above 2 kHz (a
    one-pole high-shelf cut, `x - k (x - lowpass(x))`). Behind the head
    both ears lose 40 % of the highs and the level 2 dB (the pinnae face
    forward): the front/back cue, which equal-power panning alone cannot
    give.

  The side and the front glide over 60 ms per audio block and are
  interpolated per sample within it, so moving them does not zipper
  (`fpv_synth_tests` checks the largest sample step while the drone jumps
  round the head stays the tone's own). Within 1 m of the ear the side
  fades out, so a listener at the drone (its own camera) hears it centred,
  like onboard. Onboard the left motors are a little left and the right ones
  a little right (30 % of the way, was 70 %: the arms' rpm differences
  pulled the whole drone a few dB to one side), so a damaged prop is heard
  on its side and the drone stays centred. With one channel there are no
  sides (the ears' delay would only comb-filter the sum); the behind cue
  stays. The reverberation's two outputs are two orthogonal sums of its
  combs, each through its own pair of all-passes (Freeverb's stereo spread,
  23 samples): one chain tapped after one and after two all-passes made the
  room 3 to 4 dB louder on the right.

Probing costs nothing until the host pulls audio (`fpv_audio_read`).
Directivity (the rotors are louder below), the pinnae's elevation cues and
HRTFs are left out. Sources: ISO 9613-1:1993; Z. Maekawa, "Noise reduction by
screens" (1965); the mass law of sound insulation; and quadcopter noise
measurements (blade-pass harmonics dominate up to about 6 kHz, broadband
above).

Reversing: `hearsFromPilot()` returning false is the old sound.

### D45. Wind noise

A real quad's DVR records the air rushing over the camera's microphone:
wind noise (the audio term; "air flow" or "air resistance" in a player's
words). It is a property of that mic, so it is heard onboard only, never
from the pilot (D31), and it has its own volume (F8 > Camera & sound,
`fpv_audio_set_wind_noise_volume`, 0.10 by default like the other two).

**Measured.** An analog DVR recording of a 7" long-range flight down a
mountainside, with throttle and GPS speed read off the OSD every second
(3-98 km/h, a long steady dive at 41 % throttle). Thanks to PlatyFPV
(u/dr_Alexpid) for reference audio.

- The mic has automatic gain: the total level stays about the same
  whatever the throttle or speed. So the wind noise can only be measured
  against the motors: the noise floor between the motors' tones (the 30th
  percentile of the spectrum, 60-1500 Hz) against the strongest tone. It
  sits about 24 dB below.
- Its spectrum: flat from 30 Hz to the mic's top, then falling: -13 dB at
  2 kHz and -29 dB at 4 kHz.
- Its level jumps around (buffeting) a little: the low band's envelope has
  a standard deviation of about 4 dB at 5-11 Hz, little more than
  band-limited noise's own.
- With the motors on, it did not grow with the GPS speed: 4 dB *lower*
  against the motors on the 96 km/h dive than at 25 km/h. The air over the
  mic is mostly the props' own downwash at mid throttle (a 5" at 50 %:
  about 4 N a motor, about 11 m/s through the disc, as fast as 40 km/h of
  flight).

**The model.** The flow over the mic is the airspeed and the downwash
combined, `u = sqrt(|v - wind|^2 + T / (2 rho A))` (the induced velocity of
momentum theory, rms over the motors, rho = 1.225 kg/m3, A the prop disc).
`wind` is the air's velocity at the drone from the wind simulation (D30:
the weather's wind with its gusts and shelter, rotor downwash, blasts), the
same one `frame.wind` reports: hovering in a gale is noisy, flying with the
wind is quiet, a helicopter's downwash roars. With wind off it is zero and
the ground speed is the airspeed. The amplitude grows with u, 6 dB per
doubling: the textbook u^2 (12 dB) would have outgrown the motors on the
dives, which neither recording does. White noise, a 25 Hz high-pass, the
mic's two-pole low-pass at its cutoff, and the buffeting as an
Ornstein-Uhlenbeck random walk of the log level (5 Hz, the preset's dB as
its standard deviation, mean power kept).

**Calibration.** The synth rendered onboard at the recording's conditions
and measured the same way: at 30 % throttle and 25 km/h the floor is 23.6
dB under the strongest tone (recorded: 24) with a gain of 0.222. Not
matched: the 96 km/h dive renders at 20 dB under the tones where the
recording has 28, so that mic is likely shielded from the head-on flow;
one level cannot hold both. The sim then plays it 50 % louder (+3.5 dB):
`kWindGain` is 0.222 times 1.5.

**Presets.** Every preset has this mic: level 1, a 750 Hz cutoff and 2 dB
of buffeting (the measured envelope's deviation minus band-limited noise's
own). A quad JSON can set its own, `"windNoise": {"level", "cutoffHz",
"buffetDb"}`; none does.

### D33. The pilot: the F key, the stand-in and the piloting pose

Games with a character get a standard F key (INTEGRATION.md "The pilot"):
the view goes back to the character while the drone stays in the world,
radio included, and F7 goes back to that drone instead of launching a new
one. libfpv treats that view like LOS (FPV_VIEW_PILOT): it is heard from the
pilot, and `fpv_drone_set_pilot_position` follows a character who walks.

The stand-in (the character carried with a far drone, a copy left at the
piloting spot) and the piloting pose are game code, but the player's choice
of them is libfpv's, so it is the same in every game and saved with the
other settings: `fpv_pilot_set_support` says what the game does and its
default distances, the overlay offers only those (F8 > Fly > Pilot, on by
default), and `fpv_pilot_get_config` reads the choice. Turning the stand-in
off keeps the real character at the spot, at the cost of the world loading
less far from it.

The pose needs to know that the pilot is flying. `FPV_DRONE_RADIO_ACTIVE` is
set while armed or for 3 s after any channel moved by more than 0.05 of its
range: noisy AUX pots and switches jitter by about 0.01-0.02, and the
threshold is the same for every game.

The pose is for the drone's views only, not the pilot view. Posing the
character again there whenever it stood still (as first advised) fought the
game: its own idle moves broke the pose, and the game had to suppress them.
In the pilot view the character is the game's, as if there were no drone,
and the radio in the player's hands is enough.

### D34. The video feed: a link budget, line-by-line fading, the goggles' raster

The old effect was one number (noise from range and one occlusion ray)
painted as uniform per-pixel static, which looks like no real feed. Real
analog FPV is FM video, and its look follows from that. Above the FM
threshold (CNR ~10-13 dB) the picture is clean. Below it come impulse
clicks ("sparklies"), then colour speckle and loss of the colour burst,
then hits on the sync pulses, then lost vertical sync and snow.
ImmersionRC measured first snow at about -94 dBm and lost sync at about
-106 dBm on a good receiver. libfpv measures CNR against a -104 dBm floor,
so those two points fall at +10 and -2 dB.

**Simulation thread (`Flight::updateVideo`).** The link budget:

- the VTX's power and a 7 dB system loss (polarisation, connectors,
  detuning), which puts a 25 mW VTX's first sparkles near 1.4 km in the
  open with the antenna in clear view, a 400 mW one's past 4 km;
- free-space loss at 5.8 GHz;
- the two-ray ground loss past `4 h1 h2 / λ` (0.7 of 40 dB/decade, rough
  ground): flying low and far is what kills range;
- a dipole VTX antenna up and back on the frame (its null along the axis,
  so flips that point it at the pilot dip), shaded toward the front by the
  frame, the stack and the battery (the frame shadow, below);
- a damaged VTX's loss: up to 20 dB, from hard hits (over 5 m/s) and
  `fpv_drone_damage_props` (fire, blasts), until the drone is repaired, and
  only with damage on. The impact jolt (the feed's) comes with every hit,
  damage on or off;
- the goggles' patch plus omni (weak right overhead).

**The frame shadow.** The VTX antenna is mounted at the back of the frame,
up and tilted back, which is what build guides recommend: carbon fibre and
a LiPo block 5.8 GHz, so the antenna is put where most of the sky behind
the quad is clear. The price is the other direction: toward the front the
signal goes through the plates, the stack, the camera and the battery.
Pilots know the pattern: the feed holds on the way out (the pilot behind
the quad, its nose tilted down, the antenna nearly vertical) and breaks up
on the way back, nose toward the goggles, especially when the quad comes
back low and level. `txAntennaGainDb` takes the shadow off the dipole's
gain: all of it straight ahead, about a quarter side-on, none behind, and
none for directions well above the top plate, where the antenna's tip
looks over the frame. Its size is the quad's `vtxAntennaShadowDb`, by
default from the arm length (about 4 dB on a whoop, 8 on a 5", 10 on a 7"
with its bigger pack). Vendor guides quote up to 20 dB through carbon; that
figure is unverified, so libfpv stays at about half of it. The frame and
battery used to be an all-round part of the system loss (10 dB, now 7):
the average over directions is about the same, but long range now plays
like the real thing. The way out is easy, and the way back needs height
(the pilot then sees the antenna over the top plate) or margin.

Obstruction uses rays spread over a 20-tick cycle. The direct ray is cast
from both ends, which gives the obstacle's depth (12 dB plus 0.6 dB/m,
capped at 45 dB). Four paths bend through the edge of the first Fresnel
zone, so the signal fades as the drone slides behind a corner instead of
switching off. Blockage also lowers the Rician K factor: behind a wall only
scattered paths remain (Rayleigh, deep fades). The thread reports the mean
received power, K and the Doppler `|v| / λ`.

Those rays only see libfpv's own collision world (static surfaces and
objects). A game whose world is reachable only through the raycast
callback (GTA San Andreas: its own collision, streamed) would leave every
building out of the link, a clean picture through a city at 800 m. So
`fpv_drone_tick` casts the same seven rays through the callback on the host
thread, one per call (the pilot's end starts 0.6 m out, past his own body
or car), and hands the loss and K to the simulation, which keeps whichever
blocks more.

**Host thread (`VideoFeed`).** It runs once per field (59.94 NTSC, 50 PAL,
the mode's frame rate for digital) on the host's clock. It generates
the fast fading line by line: Jakes' sum of eight sinusoids per antenna
with a direct path of K times their power, and selection diversity with
hysteresis. At 20 m/s a fade lasts ~40 lines, which gives the horizontal
bands of noise real feeds have, sweeping faster the faster the drone flies.
Slow log-normal shadowing (2.5 dB, 0.4 s) comes on top. Each line's CNR
maps to:

- grain from the FM improvement (video SNR ≈ CNR + 13 dB, fitted to a DVR:
  D70; it was 26 dB, a grain too fine to see);
- a click density from Rice's rate `B / (2√3) · erfc(√CNR)` (B = 18 MHz
  IF);
- colour gain and hue jitter;
- a horizontal sync kick that the line PLL pulls back over the next ~10
  lines (the classic torn edge);
- the antenna switch's glitch, a sideways kick visible only on weak lines.

Per field it decides the colour killer (with hysteresis), vertical lock
and the roll, impact jolts, the ESC's 48 kHz PWM
(`interference`: 2.5 cycles a line, stepping 0.05 a line, so diagonal
stripes that crawl) and the motors' electrical hum bars, both scaled by
throttle and the VTX's `powerNoise`. The result goes to the host as a
2 × lines RGBA8 table in the frame (no texture API: a frame is a
per-drone, thread-safe copy) plus a few scalars. Fades, sync and clicks
are all decided here, so every renderer shows the same feed, and the
shader only draws a table.

Digital links use a margin above `sensitivityDbm`. HDZero breaks into
macroblocks around 0 dB and holds below -8 dB. DJI and Walksnail
(`freezes`) lose bitrate first (mush), then stutter and hold frames; they
never show a lost block (`block_errors` stays 0: their decoder drops a
frame with one), and a hard hit only smears the picture for a moment.

Lost means lost (2026-12). The systems that hold the frame used to pick a
2 to 12 frame hold at random with a chance that only reached 1 at 4 dB
under, and released it for a frame between holds, so with the RC link
long in failsafe the goggles still showed a soft picture at a few frames
a second. Real HD goggles do not: once the link is gone they hold the
last picture, unchanged, until they have synced to the transmitter again.
Now the margin averaged over the fast fades (0.15 s) latches the link
lost below -3 dB (or with no transmitter) and lets go only after it has
stayed above +1 dB for 0.6 s; while lost, `frozen` is set on every frame.
Above that, short drops (1 to 4 frames) still come near the edge. The
goggles' warning (`fpv_frame.video_link_warning`, at the end of the frame
so the 1.10.0 layout keeps every field where it was) goes yellow under
5 dB (off over 7: the bitrate visibly down) and red while lost; libfpv's
OSD draw data puts it as a thin line along the bottom of the goggles'
16:9 screen, a separate draw list so the CPU raster's glyph list stays
glyphs only, a solid quad sampling one fully white texel of the analog
font, tinted. HDZero-like goggles show no such warning.

The OSD over a digital link (`GoggleOsd`). The flight controller sends
its canvas to the goggles over the link (displayport), and the goggles
draw it, so unlike an analog OSD chip's it does not tear with the picture,
but it is not immune either: Walksnail drops this side data even before
the video, DJI's canvas holds with a frozen picture and goes once the link
is gone. With the noise effect on, a digital canvas reaches the frame as
the goggles have it: a frame that does not arrive brings no OSD; one that
does brings it in pieces of six cells of a row (a displayport string),
each of which can be lost. Systems that hold the frame keep a lost
piece's old content (stale numbers, never garbage), at up to 85 % of the
pieces as the bitrate falls (`softness` 0.3 to 1), hold the OSD while the
link is lost and clear it after 1 s. HDZero-like links lose pieces with
`block_errors` and draw some of the rest broken: glyphs wrong, dropped,
or garbage on blanks, as their goggles do when the link breaks up. It is
applied in the frame (`osd_canvas`, counted in `osd_revision`), not only
in `fpv_osd_draw_data`, so hosts drawing the canvas themselves and flight
recordings show the same OSD.

> **Changed by D70 (2026-12-30).** How the OSD, the grain and the analog
> scaler look was measured again. The bob, the "sharp bilinear" scaler on
> analog, the crisp OSD pixels, the notch cross-colour and the noise in 2 × 2
> blocks described below are gone; the rest stands.

**Rendering (`fpv_video_gl3.h`).** Two passes (three on analog with the
resolution effect: the camera's sensor first, below). The signal is drawn at the
feed's raster: an analog field is 720 × 240/288, the 720 samples a goggle's
decoder takes, and luma is limited to the camera's TVL through a 5 MHz
baseband, about 250 cycles across, so every "1200TVL" camera looks about
400 TVL through the link, as on real goggles. It is redrawn only on a new
field, so it runs at 60 Hz whatever the game's rate, and the previous one
is the history for digital freezes and stale blocks. The goggles then
scale it bilinearly into the camera's aspect with black bars, bobbing the
interlaced fields half a line. On analog the OSD is drawn into the signal,
because the flight controller's OSD chip writes into the video before the
VTX, so it tears, rolls and drowns in snow with the picture. Pixelation
with nearest filtering was rejected for the picture: goggles interpolate,
and blocky pixels read as a retro game, not a video feed. The scaler keeps
each step between two samples to about a screen pixel ("sharp bilinear"),
so the OSD's pixels stay crisp.

The camera's sensor (2026-12). The signal used to sample the scene, which
the game renders at the screen's resolution, at one point a sample through
the lens, with a quarter frame line up and down: three to six of the
scene's rows fed each field line, and only one or two were read. An edge
then snapped to whole field lines, and a near-horizontal one (a roof
against the sky) became a ladder of hard steps that crawled as the drone
moved. A DVR's ladder (VID00013) has steps too, but each one is a blend of
its two sides, because the camera's sensor gathers the light over each
pixel's area and the camera scales that down. Making the goggles' scaler
plain bilinear over the picture (2026-11, with an alpha mark on the OSD's
samples to keep them sharp) only blurred the ladder: the steps were wrong
before the upscale, so it was the wrong place for the fix, and it was
taken out again. Now an analog field with the resolution effect is read
from the camera's own picture: the scene through the lens into 960 × 480
(576 PAL) pixels, each the average of 4 × 4 lens samples over its area
(enough for a 4K scene, a few pixels to each), and the field takes its
line between two of those frame lines, half of each (field integration,
as interlaced cameras do), with no lens again. The OSD still goes in after
it, as the flight controller's chip does after the camera. With the sharp
scaler a bobbed 240-line field still shows its lines as bands about four
pixels tall at 1080p, but each step of a ladder is now a blend instead of
a snap. In both renderers
(`fpv_video_gl3.h`, `fpv_video_gl2.h`) the signal shader is built as three
programs, one per mode (lens only, analog, digital; the camera's sensor is
a fourth, the link's noise a fifth), not one that branches
on the mode: as one, ANGLE's Direct3D 11 backend (Chrome and Edge on
Windows) hands FXC a shader too big for it, and the browser's GPU process
dies of a stack overflow while compiling it (found on an Intel UHD laptop,
2026-11; each mode alone compiles in about 0.1 s). If a program still
fails, init logs the reason and returns 0, and the host draws the FPV view
without it (the standalone example and sm64ex-fpv: their plain lens pass and
the OSD). After a GPU process crash the WebGL context is lost and stays lost,
so a fallback can't render either: in Emscripten builds even state queries
such as `glGetVertexAttribiv` throw on it (sm64ex-fpv's page crashed with
"Cannot read properties of null (reading 'length')"), which is why the
shader itself has to stay small enough.

Twice the raster (2026-12). Even with the sensor and the sharp scaler the
picture still read as blocky: a 720 × 240 field, bobbed, is a block of
about 2.7 × 4.5 screen pixels at 1080p, and every edge in the picture
showed those blocks, the more so with each commit that sharpened the
feed. Now an analog field with the resolution effect is drawn at twice
its samples and lines each way (1440 × 480 NTSC, 1440 × 576 PAL;
`FPV_VIDEO_GL3_UP` and its siblings, 2), and the camera's sensor at twice
its pixels (1920 × 960, 1920 × 1152). A field line's two rows read the
sensor's two frame lines it integrates, one each, so the picture gets the
frame's vertical detail while the field keeps its timing and its bob. The
link's bandwidth (`luma_cycles`, `chroma_cycles`) is a filter in picture
units and stays as it is: the doubling removes the blocks, not the
softness. What the signal itself carries stays at the signal's own
samples and lines: the OSD chip's pixels (a font pixel 4 × 2 of the
raster's, its 2 × 1 at 720 × 240 scaled exactly 2×), the grain, the
clicks, the snow, the colour speckle, the tears and the ESC stripes are
all computed at the sample's centre and the field line, the same over
each 2 × 2 block, so the noise looks as it did and is no finer.
Computing them in the field's shader would have run the noise's 30-odd
hashes at every pixel of the larger raster, four times the work for the
same values, so a pass of its own (signal `MODE 4`) draws them once a
field at the signal's samples and total lines (1440 × 263 NTSC: grain,
colour speckle and snow on the left half, the FM click over each sample on
the right), and the field reads two texels a pixel. A click depends on the
picture's brightness under it, so the pass stores the click's random draw
and the field compares it with the brightness; where two clicks overlap,
the one more likely to fire is kept (they used to add up). The field's
shader got smaller too, which matters for ANGLE and ps_3_0's 1024 slots.
With the resolution effect off the field reads the same texture at the
sample under the pixel, so the noise is at the signal's 720 samples there
too.

Both effects are on by default (settings `videoNoise`,
`videoResolution`; first off, turned on by default in 2026-11 so new
pilots see the feed as goggles show it), and offered only to games that
pass `FPV_INIT_VIDEO_FEED`. It is opt-in, unlike the lens's opt-out
`FPV_INIT_NO_LENS_DISTORTION`, because the feed came after the games: an
opt-out would have shown settings that do nothing in every integration
that has not ported the renderer yet. Presets name real parts: the Freestyler is a Caddx
Ratel 2 (4:3, NTSC) on a TBS Unify Pro32 HV at 400 mW, and the Air65 II a
BetaFPV C03 on its Matrix 1S AIO VTX at 25 mW. (Until D71 its video also
cut out under 2.9 V a cell.)

Reversing: both settings off is the old picture without its static. The
old `fpv_video_state` fields remain, derived from the new budget.

**Calibrated against a DVR (2026-11).** A five-minute DVR of an Air65 II
(25 mW, C03 camera, NTSC) flown around and inside a parked car, recorded
by Skyzone Cobra X V4 goggles, put next to the same conditions through the
model (a still from the DVR as the scene, the link scripted), showed five
things the first version got wrong. The goggles' look follows the Cobra X.

- *Never noisy up close.* At a few metres a whoop's carrier is 50-60 dB
  over the noise, so even a 30 dB fade stayed clean, while the real feed
  glitches near the pilot: a torn, sparkling band for a field, now and then,
  much more often among reflections (inside the car). That is multipath
  distortion: when echoes cancel the direct path, the FM demodulator's phase
  jumps (clicks) whatever the carrier's strength. Each line's CNR now adds,
  in power, a distortion `kVideoMultipathMarginDb` (17 dB) under the
  selected antenna's fade, so it is reached only in deep fades. At -50 dBm
  and 5 m/s: with K = 3.3 (a whoop 1 m over the ground) 1.6 % of the fields
  sparkle and the colour is thrown off every 7 s; among reflections (K = 1)
  7 % and every 2 s; with a clear line of sight (K = 10) hardly ever (none in
  two minutes). It drives clicks and sync kicks, not
  the FM grain, the antenna switch's glitch, the colour killer or vertical
  sync, which follow the thermal CNR (the burst and the vertical sync are
  long, averaged pulses that ride it out), so the picture never rolls or
  goes grey up close.
- *Colours too tame.* On a weak or hit signal the real decoder's colour goes
  wrong, not away. The colour killer now acts only once the burst is really
  gone (field CNR under -6 dB, back over -2), colour speckle is finer and
  stronger, and clicks come mostly in the bright parts of the picture
  (whites sparkle first; dark grass stays clean). A click is a speck a
  sample or two long, as often coloured as dark, not the comet with a
  fading tail it was: lone black dashes over a clean sky are not in the DVR.
  The goggles show clicks in dense bands, so a line with few of them
  (under ~1.5 per line) keeps fewer still, and the odd lone one is gone. A band of hit lines (25 of them two times in three), a hit or a
  surge throws the decoder's subcarrier and colour gain off: for 2-5 fields
  the colour is oversaturated (`chroma_boost`), turned (up to half a turn,
  drifting down the picture), sweeping across the line (`hue_sweep`) and the
  highlights tinted (`chroma_tint`), then it locks again within ~0.1 s, and
  not again for 0.25-0.75 s. The DVR shows exactly that after a glitch
  inside the car: red LEDs turned magenta, then a neon green and purple
  picture for four or five frames.
- *Dark lines across the picture.* The ESC's diagonal stripes and the
  motors' hum bars were on for every analog VTX and crawled over the whole
  picture. The DVR has none: a decent VTX filters its supply. They now
  start above `powerNoise` 0.35 (the cheap VTX keeps them).
- *Surges and hits.* A crash flip or a punch on a whoop's 1S supply tears a
  band of lines sideways for a field: the line PLL holds the offset over the
  band (it decays 0.5 % a line, not 14 %), and a line shifted past its end
  shows the black porch and then its own start, as the DVR's crash flip
  does. The chance follows the throttle's rise per second and `powerNoise`;
  a hit makes one band, not one per field while the jolt decays.
- *A soft picture and a mangled OSD.* The luma low-pass was twice too soft
  (its -6 dB point sat at half of `luma_cycles`), so edges now rise over
  about two samples like the DVR's. (The halos first added with it, the
  camera's `sharpening` plus a fixed goggle peaking, 1.56 times the edge
  for the C03, overshot each edge by 35 % on both sides and made the whole
  picture painfully sharp; see the soft-bleed entry below.) The OSD was drawn at 3 % / 4 % margins into a linear 640 × 480
  texture and then through the camera's filters: 16 rows of 18 glyph lines
  squeezed onto 13.8 field lines each, then blurred and sharpened, so
  glyphs lost rows and grew coloured garbage at the corners. It is now built
  the way the OSD chip (MAX7456 / AT7456E) writes it: 30 × 16 cells of 12 ×
  18 font pixels, one field line per glyph row, switched in after the
  camera (the picture's colour off under it), softened only a little by the
  link, with faint colour dots where its steps ring in the colour filter.
  The DVR's cells are 24 samples by 18 field lines, the 30 columns across
  the whole line (it starts 9 samples in, which cuts column 29), and NTSC
  shows 13 rows: 234 of the 240 lines.
  libfpv first squeezed its 16 rows into NTSC by cutting glyph rows, which
  cut icons (the battery's top, the LQ bars) and drew the glyphs too tall
  for their width; NTSC now has 13 rows like the real thing (D15), every
  glyph complete, PAL its 16 rows in 288 lines. The grid is looked up at
  each field's own frame line (interlaced, as the chip writes it) between
  the four nearest font pixels, each step kept to about a sample or a
  line, so it can take a scale across (`S.x`) and down (`S.y`) with every
  glyph row kept and the edges crisp.

  *The DVR's aspect (2026-11).* A scale of 0.95 around the centre (a margin
  all round) made the OSD look too tall next to the DVR. The DVR records
  720 × 480 with no aspect flag, so players show it at 3:2, a font pixel
  square: in its frame the cells are exactly 24 × 36 pixels (the chip's
  2 samples by 1 field line, unscaled), column 0 starts 9 pixels in
  (column 29 is cut at the right edge) and NTSC's row 0 4 frame lines
  above the top (a "0"'s white starts on line 402 of row 11). The grid is
  now drawn exactly that way (`S` = 1, 1), and a camera preset's
  `displayAspect` (3:2 on the BetaFPV C03 and the Caddx Ratel 2) sets
  `fpv_video_feed.display_aspect`: the renderers fit that rectangle and
  stretch the camera's 4:3 picture into it, keeping its field of view, as
  the DVR does. Measured on a libfpv screenshot scaled to 720 × 480, every
  glyph edge lands within a pixel of the DVR's. Without `displayAspect` the
  picture stays at the camera's aspect, the OSD the same grid. The field
  crosses the client/server wire, so its protocol is version 2.

  *Only on the Air65 II (2026-11).* The 3:2 picture and 13 rows suit the
  Air65 II's DVR, not the Caddx Ratel 2's quads, which show their 4:3
  picture again with all 16 rows (D15): `displayAspect` is now only on the
  BetaFPV C03. 16 rows (288 glyph lines) can't fit NTSC's 240 lines
  unscaled, so the grid is scaled to 0.95 of the picture across and down
  around its centre (a glyph row 1.58 frame lines, a font pixel 1.9
  samples), still looked up between the four nearest font pixels, so every
  glyph row stays and the edges stay crisp; `fpv_osd_draw_data` draws the
  same. 13 rows and PAL keep the chip's unscaled grid. The camera's
  `osdRows` crosses the wire: protocol version 3. The chip's white sits over the picture's
  peak (110 %), so the strokes clip to white as the DVR's do. No renderer draws the
  in-signal OSD with the host's OSD renderer any more: they build it from
  `frame.osd` and `fpv_texture_get(FPV_TEXTURE_OSD_FONT)`.

  *The OSD's aspect with the resolution off (2026-12).* With "Camera
  resolution and aspect" off the picture fills the screen, and the OSD
  (`fpv_osd_draw_data`, and the renderers' in-signal grid under noise
  alone) stayed 4:3: on the Air65 II it looked thin next to the 3:2 one it
  has with the option on. It now takes the camera's display aspect
  (`osdAspect()`, the shaders' `osdAspect`), so the OSD keeps the same
  proportions either way; a digital link's analog-style OSD stays 4:3.
- *Coloured glyphs.* In the DVR some glyphs come out a solid colour that
  flips to its complement every field: a green "4" then a magenta one, a
  magenta "mA" then a green one, while wide glyphs ("0", "8") stay white.
  It is NTSC cross-colour: the goggles' decoder separates colour with a
  notch, and the OSD's one-pixel strokes sit near the subcarrier's period,
  so they demodulate into a hue set by where they fall against the
  subcarrier, which turns half a cycle a field. The renderers demodulate
  the OSD's luma against the subcarrier over ±4 samples (σ 2.5) near a
  glyph and add 0.35 of it. Under noise the glyphs get tinted in patches on
  top (the noise's colour, three times stronger over the OSD's strokes).
- *Soft bleed, not halos (2026-11).* The picture's sharpening was then
  fitted to the DVR's strong edges (VID00013: 6,800 steps of over 110
  levels between flat sides, averaged). The real edge rises from 10 % to
  95 % over three samples with no halo worth the name, and a soft bleed of
  about 10 % reaches six samples out on both sides (the lens and the
  sensor). The low-pass alone already matched the rise; the sharpening on
  top (1.56 × the edge for the C03) undershot and overshot every edge by
  35 %, which made the whole picture hurt to watch. The luma is now
  sharpened by 0.6 × `sharpening` (0.36 for the C03) and mixed with 0.2 of
  the colour filter's wider blur (σ ≈ 5 samples, no extra taps), the
  closest fit to the DVR's edge. The OSD is switched in after this filter, so it
  stays crisp.

**Direct3D 9 (`fpv_video_d3d9.h`).** GTA San Andreas FPV had its own HLSL
port of the GL3 shaders, so every renderer change meant porting it again in
the mod. The port now lives in libfpv next to the GL headers, with what the
mod needed: shaders compiled by `d3dcompiler_47.dll` on any thread (about
1 s, which the mod spends on a thread at startup), the game's UI kept in
the picture as an optional premultiplied texture, the device's state saved
with a state block, and `FPV_VIDEO_D3D9_TEXTURE_GET` /
`FPV_VIDEO_D3D9_OSD_DRAW_DATA` / `FPV_VIDEO_D3D9_LOG` for a game that
loads libfpv at runtime. A renderer change is now made in libfpv's three
headers, and the mod only rebuilds. HLSL reserves `line`, so that shader
says `ln`.

Under all of it there is now the camera's and the receiver's own fine grain
(0.012), which the DVR shows even with the drone lying still a metre away.
The new fields sit after `lines`, so an older host's `struct_size` leaves
them out, and the renderers check that they are covered (an older libfpv:
no upsets). The Cobra's habit of brightening the picture while the OSD is
hidden (no OSD white to keep room for) is not reproduced.

### D35. The About tab: what the binary was built from

A bug report from a player has to name two builds: libfpv's and the game
integration's. F8 > About (the last tab) shows both, plus a "Copy build
info" button that puts the same lines on the clipboard as plain text.

**libfpv.** `cmake/BuildInfo.cmake` runs as a custom target on every build
(not only at configure time: a commit made without re-running CMake would
otherwise show the old hash) and writes `generated/build_info.cpp` only when
its text changed, so an unchanged tree recompiles and relinks nothing. It
records the version, the full commit hash, a dirty flag (tracked files
only), the commit date, and the commits of Betaflight and SimITL with the
number of libfpv patches on top. Those two submodules are always changed by
the patch series, so they get the patch count instead of a dirty flag. A
commit counts only from a repository rooted exactly at that folder: libfpv
vendored inside a game's repository would otherwise report the game's
commit. Without git it reads "unknown". The build date has day precision,
UTC (or `SOURCE_DATE_EPOCH`), because a finer one would relink libfpv on
every build. "Built for" comes from the compiler's own macros (OS,
architecture, compiler and version, the input backend) and the CMake
configuration (`LIBFPV_BUILD_CONFIG=$<CONFIG>`). Build options that are kept
private don't appear there.

**The integration.** `fpv_global_config.host_name`, `host_build` and
`host_url` are added after `flags`, and `host_title` after them, so an
older host's smaller `struct_size` leaves them NULL. They are copied
during `fpv_global_init`. `host_name` is the integration's short name
(`gtavc-fpv`): it names the recordings folder and is stored in each
recording, so a long title there made folders like
`libfpv-for-Grand-Theft-Auto-Vice-City`. The title players read
(`libfpv for <game>`) is `host_title`, shown as the name in the tab, with
the short name under it (alone when a host gives no title). The section
is hidden when all four are empty, as in the standalone example, which is
the integration itself. libfpv doesn't parse `host_build`:
each game builds it from whatever its own build system knows.

The tab ends with the credits and licenses: libfpv's GPL-3.0-or-later and
what it means for mods, Betaflight, SimITL, Dear ImGui, SDL3 (native),
libwebsockets (native), {fmt} and nlohmann/json.

### D36. The RC link: ExpressLRS packets, LQ and dynamic power (`src/shared/rc/rc_link.*`, patch `0013`)

Before this the radio link was perfect unless the radio was unplugged
(`radioLost`). The option (on by default, 1 W maximum with dynamic power;
it was off at first) simulates
an ExpressLRS link packet by packet. A real link degrades through stale
sticks and a falling LQ before it fails, and that is what pilots learn to
read.

**The budget** (`Flight::updateVideo`, every step, for the next step's
packets): TX power + 2 dBi (the radio's dipole, at the pilot's chest, 1.3 m)
+ the receiver's antenna − free-space loss − the two-ray ground loss (both
at the band's wavelength, the video link's functions) − obstruction − 8 dB
system loss (polarisation, the carbon frame detuning, hands round the
radio). The receiver's dipole sits at the back of the frame pointing back
and down. Its doughnut null is along that axis, and the frame, battery and
stack shadow it by up to 8 dB at 2.4 GHz (3 dB at 900 MHz) when the pilot
is ahead of the drone. 900 MHz bends round obstacles of the size of the
frame and a body, about 3 to 5 dB better than 2.4 GHz in the off-body
measurements. With these numbers, 100 mW at 2.4 GHz 500 Hz reaches the
sensitivity limit at about 4.5 km in the open (drone 30 m up). Fades take
packets before that, and pilots report a few km.

**Obstruction** reuses the video link's rays (D34), both the simulation's
own world and the host raycast probe in `fpv_drone_tick`: the direct ray's
blockage, the four Fresnel-zone paths and the obstacle's depth. Only the
cost is per band. At 2.4 GHz it is 8 dB plus 0.35 dB/m of depth, capped at
35 dB. At 900 MHz it is 4 dB plus 0.17 dB/m, capped at 25 dB. A wall at
2.4 GHz costs 2.5-4 dB for drywall, 3-8 for brick and 10-22 for concrete;
at 900 MHz about half (1-2, 2-3.5, 10-12). Vegetation is 0.34 dB/m at
2.1 GHz and 0.17 dB/m at 950 MHz (ITU-R P.833), which matches Weissberger's
~10 dB vs ~7.5 dB through 20 m of trees. The caps follow P.833's maximum
attenuation (26-34 dB). The Fresnel offsets are at the 5.8 GHz zone's
radius, narrower than 2.4 GHz's (1.5×) and 900 MHz's (2.5×), so partial
blockage at the lower bands is a little under-counted. That is the price
of sharing the rays.

**Packets** (`RcLink`). SimITL's receiver delivers one packet per interval
at the mode's rate (`setRcPacketRate`, patch SimITL `0018`) and asks libfpv
for each one (`setRcPacketLossHook`). The packet sees the mean received
power plus fading: a Gauss-Markov sum of scattered paths with the Doppler's
coherence time (Clarke, `0.423 / f_d`), the direct path on top with the
probe's Rician K, and 2 dB of log-normal shadowing over 0.5 s. Its chance
of arriving is a logistic of the margin over the mode's sensitivity limit,
84 % at the limit, 99 % 2 dB above, under 1 % 4 dB below. LoRa's
packet-error waterfall is about that steep. A lost packet reports
`RX_FRAME_DROPPED`, so Betaflight keeps the last sticks. Its own RXLOSS
(150 ms) and failsafe stages follow without libfpv doing anything more. As
in ELRS, the receiver drops the sync after 1 s without a packet, reports
LQ 0, and needs 0.3 s of good link to find it again.

The modes (`fpv_rc_link_mode`) are ELRS's: sensitivity limits and the RFMD
numbers the OSD shows come from the ELRS 4.x table on expresslrs.org
(Signal Health). F1000 is -104 dBm (RFMD 33). 2.4 GHz 500/250/150/50 Hz are
-105/-108/-112/-115 (29/27/24/21). 900 MHz 200/100/50/25 Hz are
-112/-117/-120/-123 (5/2/1/0). The SNR a LoRa packet needs follows the
spreading factor (SF5 -2.5 dB, each step 2.5 dB lower), so the reported SNR
is the RSSI over `sensitivity − that`, saturating at +13 dB like the
radios' estimate.

**Dynamic power** follows expresslrs.org (Dynamic Transmit Power). The TX
starts at the lowest level and acts on each telemetry packet the receiver
sends back. libfpv sends 4 a second, at the TX's power up to 100 mW, over
the same, reciprocal path, which can also be lost:

- it lowers one level when SNR ≥ the mode's down threshold (FLRC: RSSI ≥
  -83 dBm) at LQ ≥ 95;
- it raises one level when SNR ≤ the up threshold (FLRC: ≤ -89 dBm), or
  when LQ < 85;
- it jumps to the maximum when LQ < 50, on a sudden drop (15 points under
  its average), or when telemetry is lost while armed;
- after a missed telemetry packet, the next one changes nothing, and each
  miss after the second raises a level;
- while disarmed it holds its level without telemetry (a battery swap).

The thresholds for 500/250/150 Hz and 900 MHz 200 Hz are the documented
ones. The slower rates keep the same spacing above their lower SNR floor.
Fixed power (dynamic off) sits at the maximum. Levels are ELRS's: 10, 25,
50, 100, 250, 500, 1000 mW.

**Betaflight** gets the statistics like an ELRS receiver's CRSF link
statistics frame: `bfb_rc_link_stats` switches `rssiSource` and
`linkQualitySource` to CRSF while the link is simulated (restored when it
is off, so the default LQ stays the one Betaflight counts itself), then
sets LQ, the RF mode, RSSI %, RSSI dBm, RSNR and the uplink TX power. The
OSD's `RFMD:LQ`, RSSI dBm, RSNR and TX power elements, their warnings and
the post-flight minimums all work. The SITL target has no CRSF receiver, so
Betaflight compiled `USE_RX_RSSI_DBM` out. Patch `0013` keeps it in
simulator builds. It is one line in `common_post.h` and does not change
any parameter group's layout (the alarm field is unconditional).

With the link off, nothing reports these statistics, and the elements
would show Betaflight's defaults (-130 dBm, 0 mW). Patch `0014` adds
`osdHostLinkElementsHidden` (simulator builds only). While it is set,
`osdAddActiveElement` leaves out RSSI %, link quality, RSSI dBm, RSNR and
TX power. A change rebuilds the active list on the next canvas update, the
way a change of GPS state does. `bfb_rc_link_stats` clears the flag and
`bfb_rc_link_release` sets it. It starts set, until the first
statistics frame arrives. The
elements' positions and visibility in the EEPROM are left alone, so the
player's layout is kept for when the link is on. The flag is not a
parameter group, so it survives Betaflight's reboots.

Not modelled: the pilot's own body between the radio and the drone (libfpv
doesn't know which way he faces; up to ~10 dB at 2.4 GHz behind him),
antenna diversity, interference from other links, and ELRS's
switch/telemetry ratio settings.

Sources: expresslrs.org, "Signal Health" (packet rates, sensitivity
limits, RFMD, LQ/RSSI/SNR) and "Dynamic Transmit Power"; ITU-R P.833
(vegetation); Weissberger's model; wall losses from vendor and Wi-Fi
design tables (MaxStream 900 MHz note, NHS wireless building guidance,
Network World 2.4 GHz); Mellios et al. (Bristol), 2.4 GHz vs 868 MHz
off-body channels; SMU UAV ground-link measurements at 900 MHz / 2.5 GHz
(body effect on K).

### D40. The collision view (F8 > Camera & sound)

Integrators had no way to see what libfpv collides with: a wrong scale,
an axis flipped in the export, a missing mesh or a material without
`FPV_MATERIAL_KILLS_PROPS` only showed up as a drone flying through a wall
or living through lava. F8 > Camera & sound > "Show collision" draws it,
instead of the game's picture (solid) or over it (x-ray): static triangles
and surface objects at their pose for the frame, coloured by material
(red breaks props, green is clear to video, a violet outline is no
collision but blocks video, blue is a moving object), the raycast
callback's planes, the drone's collision spheres and prop discs, its
contacts at the drawn pose, and the impacts of the last 2 s (magenta and
"VTX" above `kVtxHitSpeed`, the speed that damages the video transmitter).
VTX damage has no material: it comes from hard hits and from the game's
`fpv_drone_damage_props`, so the impact colour is all the view can show.

libfpv draws it itself with Dear ImGui triangles in the overlay's
background draw list, so every game that draws the overlay has it with no
code of its own. The alternative, a 3D debug API the game draws with its
depth buffer, would be exact but needs a renderer in every integration.
The cost of the 2D route:

- No depth buffer. Triangles are sorted back to front (painter's
  algorithm). Sorted whole, a big triangle went wrong: the standalone's
  ground is two triangles hundreds of metres across, and facing south one
  of them had its centroid beside or behind the camera, so it was drawn
  last, over everything standing on it. Each triangle is now cut at its
  midpoints, up to 10 levels, until no piece is longer than its distance
  from the camera (not below 0.25 m), and every piece sorts by the centroid
  of its part in front of the near plane. Only the triangle's own sides
  are outlined. Hairline cracks between thin, far pieces showed the
  background, so opaque fills grow by 0.6 px, and in solid mode each cut
  triangle is first drawn whole under its pieces. Fog is per corner, by
  distance: per piece, it drew bands across the ground. Intersecting
  triangles can still come out in the wrong order.
- The CPU projects everything. Only triangles within the draw distance
  (150 m by default) and inside the frustum are drawn, at most the
  nearest 40 000 (both settings in the tab), and the gathering stops at
  400 000 near the camera.
- The camera is libfpv's: the one `fpv_set_view` selects (FPV, chase,
  LOS; in the pilot view the camera given to `fpv_audio_set_listener`,
  else the pilot's head). In the FPV view the picture follows the video
  feed's rectangle (camera aspect with bars) and the fisheye: each vertex
  goes through the inverse of the lens post-process (Newton on the radial
  polynomial), and triangles larger on screen are cut into up to 256
  pieces so their edges bend like the game's. A game that draws its own
  camera with another FOV will not line up exactly in x-ray.

The overlay now runs an ImGui frame while closed when the view is on (no
windows, no cursor), and `fpv_overlay_render` returns draw data then.
`ImDrawIdx` is 32-bit (a compile definition on the `fpv` target): one list
far exceeds 65 536 vertices, and the public `fpv_draw_cmd` indices were
32-bit already, so hosts see no change.

The drone's sphere layout moved from `Flight::buildShape` to
`world/drone_shape.cpp` (`buildDroneShape`), shared by the flight model and
the view, so the view draws exactly what collides. The flight model adds
the cargo and, in kamikaze games, the warhead itself; the view leaves
those out. The setting is not saved: a player who once turned it on would
otherwise start every session without the game's picture.
`LIBFPV_COLLISION_VIEW=solid` (or `xray`) starts with it on. The legend
shows for 10 s each time a view is chosen in "Show collision", then hides,
so it doesn't stay over the view.

Verified with `fpv_standalone --screenshot` (FPV with fisheye and bars,
chase, both modes). No automated test: the overlay reads the variable once,
when it is created, and `fpv_tests` creates it in an earlier test.

### D52. Flight recording and replay

**Decision.** libfpv records state, not inputs, and plays it back through
`fpv_drone_tick` (feasibility study: `data/libfpv-REPLAY.md`, kept out of
the repository).

- **What is recorded.** The server keeps a pose sample (`PoseSample`:
  position, velocity, rotation, angular velocity, rpm, prop damage, a
  teleport counter) every 2 ms (`kPoseSampleHz` = 500, a stride of
  simulation steps) in a queue the client drains on each tick
  (`Server::takeSamples`; capped at `kPoseSampleCap`). Split builds send
  them with the snapshots (`kSnapshots`'s reply, with the blackbox's bytes
  below; wire protocol "libfpv-wire 5", which includes
  `sizeof(PoseSample)`). Per host frame the
  client adds a frame record (flags, motors' thrust, current and
  temperature, battery, video link, channels, wind, portals, cargo, the FPV
  camera's lens and mount, the pilot's position, gravity), the OSD grid
  when its revision changes, the video feed's line table once per field
  (only when the game draws the feed), impacts, the synth's parameters at
  up to 100 Hz, markers and the game's opaque data
  (`fpv_record_host_data`, stamped with the frame it precedes). The frame
  record also carries the view the game showed (`view`), unused so far. The
  header carries the quad's whole preset (`presetSourceJson`: the quad,
  motor, battery and the rest, as JSON), so a recording says what flew
  even after the preset changes; the recorder caches it per quad file.
- **Format** (`src/client/replay/format.*`). "LIBFPVR\0", a format
  version, a JSON header (the quad, motor positions, level, game, libfpv
  version, OSD geometry, markers), then chunks of about a second: "CHNK",
  a kind (main or video, so a seek never inflates video it won't show),
  the time range, sizes, and a zstd frame (level 3). A chunk is a list of
  records: type, length, then explicit little-endian fields. Records only
  grow at the end, a reader takes the fields it knows and zeros for the
  ones an older file lacks, unknown types are skipped, and a damaged tail
  is ignored (the flight before it still plays). A newer format version is
  refused with a reason. Nothing depends on `fpv_frame`'s layout, so a
  game built for any kind of libfpv reads any file.
- **Zstandard** is vendored (`third_party/zstd`, v1.5.7, BSD-3-Clause) and
  built as an object library into libfpv only: no multithreading, no
  legacy formats, no assembly, hidden symbols (it never clashes with a
  game's own zstd). Measured in `replay_round_trip` (no video feed, 100
  frames a second): about 2.5 MB a minute, 2-3x smaller than the raw
  records, so the default 200 MB holds over an hour of flights. Delta
  coding the samples would shrink it further; it hasn't been needed.
- **The recorder** (`recorder.*`) keeps a ring of sealed chunks in memory
  (10 minutes on desktop, 5 on the web and the Vita; F8 > Replay), cuts
  flights from arming (2 s before) to disarming (1.5 s after), drops
  flights armed less than 2 s in all. **A disarm ends the flight only if
  the drone stays disarmed 15 s** (user, 2026-12-10): a crash, then
  re-arming to flip the quad over, is one flight, in one file with both
  arms. The file still ends 1.5 s after the last disarm (user): the window
  is cut off, the chunks it reaches into packed again without the records
  after the end (`trimChunk`, on the writer thread; every record starts
  with its time). Listing or opening the flights (`settle`) saves a
  waiting flight at once, so the player never misses the one just landed;
  arming after that starts a new one. **A flight is saved whole, however
  long** (user, 2026-12-13: a Vita flight was cut to its last 5 minutes,
  the ring's length): the chunks of a flight going on that leave the ring
  are appended to `flight-in-progress.fpvspill` in the recordings folder
  (the writer thread, in order), and its file is the header, those bytes as
  they are, then the ring's chunks, streamed (`writeRecording`'s
  `chunksBefore`), never the whole flight in memory. The spill is deleted
  once the flight is saved for good; the list and the size limit don't see
  it (not `.fpvrec`), and the next long flight overwrites one a crash left.
  The ring's minutes are now only how much stays in memory. It writes on a background thread (the web
  writes at once: there are no threads, and IDBFS persists it). **Every
  flight is saved when it ends (the window below); past the folder's size limit (200 MB) the
  oldest go** (user, 2026-12-10). Kept flights ("-kept" in the file name:
  "Save flight", F8 > Replay's Keep) are kept apart: never deleted and
  not counted toward the limit (user, 2026-12-10), so keeping flights
  never makes the automatic ones go sooner. The flight just saved counts
  but is never the one deleted. "Save flight" during a flight keeps
  it, and the whole flight goes into the same file when it ends. Files go
  in `<data_dir>/recordings/<host_name>/`, named by local time.
  Renaming (`fpv_recording_rename`, F8 > Replay's Name) writes the title
  into the header and keeps the flight: a player who named it wants it
  (the file is rewritten under its "-kept" name, the old one removed).
- **The blackbox log.** Betaflight's own blackbox runs: SimITL's device
  (`blackbox_io_fake.c`, one `blackbox.bbl` in the working folder) is
  replaced by `src/server/core/blackbox_io.c`, which keeps the log in
  memory ("serial" device to Betaflight, capped at 8 MB unread).
  `bfb_blackbox_enable` turns `blackbox_device` on at each step while
  disarmed (the player's EEPROM may say NONE; it only changes in memory
  until a save). The runner drains it after each step, `Server::takeBlackbox`
  hands it on, and the recorder keeps the bytes that arrive during a flight
  (Betaflight logs from the arm to just after the disarm, all inside the
  flight's post-roll) and writes them as `<flight>.bbl` with the
  recording, a real Blackbox Explorer log: about 60 KB a second at
  Betaflight's default rate (8 kHz loop, P interval 4). Like the chunks it
  goes on to disk as the flight goes on (past 1 MB in memory, into
  `flight-in-progress.bbl.fpvspill`), so it is never cut (user,
  2026-12-13; it was capped at 48 MB, 12 MB on the web and the Vita). It counts toward the size limit with its recording and goes
  with it when renamed, kept or deleted. Chosen over writing a `.bbl` from
  the 500 Hz samples: Betaflight's log has its PIDs, setpoints, filtered
  and raw gyro and eRPM, which is what pilots tune with, at no cost.
- **Playback through `fpv_drone_tick`** (user, 2026-12-10). The server is
  paused (the game's own pause is kept and given back), the chase camera
  restarts, and each tick samples the recording at the replay's clock:
  Hermite position from the samples' velocities, slerp rotation, no
  interpolation across a teleport (a portal, a respawn). The OSD, video
  field and synth parameters are the last at or before that time. The
  recorded sound goes to the synth, so a replay sounds as the flight did
  (`fpv_replay_audio_read` renders it offline for a game's editor, its
  own synth per opened recording).
  `fpv_replay_sample` does the same without changing anything, for a
  game's own replay UI. Replays never record. **Cheats** (user,
  2026-12-10): with cheats off a replay can't start while the drone is
  armed, since holding the simulation for a replay is a pause, which cheats
  off forbids (it would freeze a dying drone and the game's clock). A ghost
  stays allowed: the flight runs on. A flight with cheats on at any moment
  while flying is marked in its header (`cheats`, `FPV_RECORDING_CHEATS`),
  only in a game that has cheats, for games that race ghosts. While a replay holds the
  pause, the server still polls the player's sticks
  (`Server::setInputWhilePaused`, the runner's `pollHeld`: from the
  host's step in manual timing, every 4 ms otherwise), so the free camera
  moves on them. **Betaflight never gets them** (user, 2026-12-19: the
  hidden live drone opened Betaflight's OSD menu, throttle middle, yaw
  left, pitch up, while the free camera flew on the same sticks on a PS
  Vita): a pause still steps Betaflight with a disarmed drone on the
  ground, for the Configurator, and so does a world with no drone. Those
  steps (`Runner::heldChannels`) give Betaflight the throttle and
  switches of the last flown step, the sticks centred, so no stick
  command (the OSD menu, a profile switch, a calibration, a save) and no
  switch (arming, a mode, a kamikaze game's bomb) acts on a drone the
  player doesn't see. That covers a replay (goggles or free camera), the
  game's own pause (its menu walked with the sticks) and no drone (a
  character walking on them). The snapshot still carries the player's
  sticks for the free camera. The live views (FPV, chase, LOS, the pilot
  view) and the F8 overlay (its rates graph follows the sticks) fly as
  before: there the drone is the player's.
- **The free camera** ("noclip", `FPV_CAMERA_FREE`): starts at the chase
  camera looking at the drone, and moves on the sticks (the throttle from
  where it was, yaw sideways, roll and pitch to look) and on the keyboard
  and mouse: W A S D, Space up, Ctrl down, Shift four times as fast, Alt
  four times slower (for framing a shot close to the drone)
  (`fpv_input_key`; those keys don't reach the keyboard's sticks while
  it is on, releases do), and `fpv_input_mouse_look` (relative pixels,
  0.003 rad a pixel times the player's "Mouse"). The game captures the
  mouse for it: libfpv can't, and the overlay's absolute mouse positions
  can't turn a camera without the cursor hitting the window's edge. A
  sampled frame (`fpv_replay_sample`) has no free camera of its own: it
  gets the chase camera, the game's editor has its own. It hears the
  drone from where it is (user: "hearing own drone's sound in this view
  makes no sense"): `hearingAt` gives the travel time, Doppler, spreading,
  air absorption and direction from its position and axes, keeps the
  recorded reverberation, and leaves out the walls, the echoes and the
  ground's reflection, which are probed around the live ear only.
- **The sound follows today's view.** The recorded `AudioParams` hold how
  the flight was heard then (onboard or from the pilot). A replay hears it
  as the game's view says now: onboard, or from the pilot (`hearingAt` from
  the game's listener, or the recorded pilot's head facing the drone).
  `fpv_replay_audio_read` keeps the recorded hearing: an editor exports
  what the pilot heard.
- **The ghost** (`fpv_replay_ghost`, "Fly with it"): the recording plays
  next to the live drone, which flies on; `frame.ghost` is the recorded
  drone at the replay's clock, and `fpv_drone_reset` restarts it. It is
  only drawn, never simulated: a second drone in the simulation would be
  a second Betaflight, and racing a ghost needs no collisions. The spec's
  "spawn another drone" is this.
- **The action camera: removed** (user, 2026-12-13). libfpv 1.7.0 to 1.7.2
  had one: presets (sensor, barrel lens, crop, mount), electronic
  stabilization (smooth, horizon balancing, horizon lock), hard-mount jello
  and motion blur, a live `frame.action_camera` and its own renderers
  (`docs/renderers/fpv_action_*.h`). It is out of the core: the replay is
  seen through the goggles or the free camera. `fpv_frame` keeps its size
  and `ghost` its offset (`reserved` where `action_camera` was; the
  trailing `action_blur` dropped: libfpv writes no further than either
  side's `struct_size`), `FPV_CAMERA_ACTION` (1) reads as the goggles',
  and `fpv_replay_options` is only `struct_size` and `camera` (a larger
  one from an older game is accepted). The player's old settings
  (`actionCamera`, `stabilization`, `actionMount`...) are ignored and drop
  out at the next save. It may come back as a plugin (D53): the 500 Hz
  pose samples a recording keeps are what it worked from.

**Why.** Inputs can't be replayed: Betaflight runs in its own thread at
its own rate, the game's world isn't libfpv's, and a replay must survive a
libfpv update. State at 500 Hz is what a real flight controller's blackbox
logs, and it keeps the shake, not only the path. Playback through the tick lets a game that never heard of replays
show them: the drone, its camera and its OSD are already drawn from the
frame.

**Not done yet.** The replay of portal-crossing camera transforms, and a
use for the recorded per-frame view. The game integrations adopt
replays one by one ([Replays](INTEGRATION.md#replays)).

**Reversing it.** "Record flights" off in F8 > Replay stops recording;
nothing else depends on it. Taking it out of the code removes
`src/client/replay`, `api_replay.cpp`, the samples and the blackbox in the
server and the snapshots' reply (wire 3), `blackbox_io.c` (back to
SimITL's), and zstd.

### D53. Plugins (a future concept)

**Not decided yet, a direction** (user, 2026-12-13). Features that only
some players or some games want could live outside the core, as libfpv
plugins: loaded at run time next to libfpv, given the frame, the recording
or the overlay through a small interface of their own, and left out of
builds and games that don't want them.

- **The action camera** (D52, removed from the core in the release after
  1.7.2) is the first candidate: its presets, stabilization, jello, motion
  blur and renderers could come back as a plugin, working from the 500 Hz
  pose samples recordings already keep.
- **The kamikaze feature** (D24, D29, D51; an init flag today, D61) could
  become a plugin too, if that is confirmed feasible: it reaches into the
  simulation (the warhead's mass, the arm and explode switches on AUX7 and
  AUX8, the detonation and its ending, the overlay's tab), so the interface
  would have to cover those before it can leave the core.

Nothing is built for this yet. What it takes: a stable plugin ABI (like
the public API's `struct_size` rule), a way to find and load plugins on
every platform (the web and the Vita link statically, so there a plugin is
a build option), and hooks for the frame, the overlay and the server.

### D54. "Gravity feel": the player's gravity factor, per drone

**Decision.** F8 > Drone > Gravity feel scales the gravity the server gets,
for the selected drone only (`Settings::gravityScales`, by preset file name,
0.5x to 2x, 1x by default, saved in `settings.json`). It multiplies the
game's own gravity (`fpv_world_set_gravity`), so a planet's or the Moon's
gravity scales too. Its direction (`gravityUp()`) does not change. Cheats off
keeps it at 1x or above: more gravity is harder to fly, never easier, so it
stays fair; below 1x (a floatier quad) is a cheat. A saved factor under 1x
counts as 1x while cheats are off.

**Why.** Some players still find a quad floaty after D25, or prefer a
heavier feel. A factor tunes that without touching the quad's physics or the
game's gravity, and leaves the default realistic. How floaty a quad feels
depends on the quad, so each one has its own.

**Not extra mass.** The acceleration is `g + (thrust + drag) / m`. A factor
k on the gravity or on the mass gives the same steady flight: hover
throttle, thrust-to-weight, top and terminal speed. The accelerations
differ: with more gravity they are k times those with more mass. A 650 g 5"
with the throttle cut for 1 s drops about 4.8 m, 7.2 m at 1.5x gravity, but
4.9 m at 1.5x mass (estimated with the frame's drag alone). Mass makes a quad
sluggish and doesn't cure the floatiness, so the overlay calls the setting a
feel and never shows it in grams.

**From the global factor.** 1.10 to 1.14 had one factor for every drone
(F8 > Fly > Gravity, `gravityScale`). Where `settings.json` has it and no
`gravityScales`, every drone gets that value.

**Reversing it.** Drop the setting; the server gets `Lib::gravity` again.

### D55. The HD OSD: Betaflight's HD canvas, libfpv's own vector font

**Decision.** A VTX preset can give an HD OSD canvas
(`"osdCanvas": [53, 20]`, digital VTXs only). With it, Betaflight runs
with `vcd_video_system = HD` on a canvas that size, and the client draws
it in libfpv's own HD font, smooth and in 16:9, as HD goggles draw an MSP
displayport's canvas in theirs. The shipped quad "Freestyler HD" is
Freestyler with the "HD 1080p VTX" and "HD 1080p camera".

- **Betaflight.** Its SITL target has no MSP displayport toward goggles,
  so patch `0030` keeps the simulated MAX7456 displayport on HD (instead
  of MSP), and SimITL patch `0033` gives that displayport a canvas up to
  60×22 (`osdCanvas`, `osdCanvasCols/Rows`), its size from the OSD
  config's `canvas_cols/rows` as an MSP displayport takes it from the
  goggles. Those have no CLI setting outside Betaflight's debug builds, so
  `SimServer::syncVideoSystem` writes them directly (`bfb_osd_set_canvas_config`)
  next to `vcd_video_system`, and reboots Betaflight when either changes.
  `USE_OSD_HD` stays off: it would make HD (and MSP) the default for every
  quad.
- **Positions past column 31** use Betaflight's XHD bit (x's sixth bit in
  bit 10), in `osdPos`/`osdHidden` and the layout tables.
- **The layout.** The 4:3 layout spread over 53×20, as the maintainer set
  it for their own flying: link and radio top left (column 1, the craft
  name in column 0), battery top right (columns 45 to 47), craft name and compass on the top row,
  crosshairs in the middle with the warnings two rows under them, GPS
  speed and home bottom centre, throttle, mode, distance and timer bottom
  right, the pilot name at the bottom, and the warhead state bottom left
  in kamikaze games. Swapped in and out like the NTSC and wide layouts
  (D15) when the VTX changes.
- **The frame.** `fpv_frame` grows `osd_canvas_cols/rows` and
  `osd_canvas` (60×22, stride `FPV_OSD_MAX_COLS`) at its end; `osd` keeps
  the canvas's top-left 30×16 for hosts that read only it. A host built
  before them gets the canvas anyway: `fpv_osd_draw_data` takes it from
  libfpv's last frame when the revision matches. Recordings (D52) store
  the canvas after the old grid; older files play their grid.
- **The font.** `FPV_TEXTURE_OSD_FONT_HD` (id 3) is an RGBA atlas of
  16×16 glyphs at three sizes (24×36, 36×54 and 72×108 texels, the last
  for 4K, whose cells are about 100 pixels tall; 1792×1760 texels with
  the small sizes stacked beside the big one; the Vita loads only the
  first two), drawn with linear filtering. libfpv draws with it only once the host asked
  for that texture (`fpv_texture_get`): a renderer from before it knows
  ids 1 and 2 only, so until then an HD canvas comes in the analog font,
  font pixel by font pixel. `fpv_osd_style` is gone in effect: the VTX
  picks the look, `FPV_OSD_STYLE_HD` draws as `ANALOG`, and
  `video_feed.osd_style` is always analog. The F8 OSD tab's "HD look"
  went with it.
- **Drawing it.** `fpv_osd_draw_data` fits the canvas in a 16:9 box
  (margins 3 % across, 3.5 % down), picks the smallest glyph size at least
  0.9 of a cell tall, and gives a quad per glyph covering its whole cell.
  In the atlas every glyph sits in a slot with a one-texel border copying
  its own edge texels, so bilinear filtering at the cell's edge never
  reaches a neighbouring glyph, and a shape that runs on into the next
  cell (the crosshair's arms) meets it without a seam. (Quads cut half a
  texel in, as before, left a one-texel gap there.) The crosshairs'
  glyphs (0x72 to 0x74) go half a row down on an even row count, as HD
  goggles draw them: at the default row (9 of 20) and columns (25 to 27)
  their dot is on the picture's very centre.
  `fpv_osd_render_rgba` samples the same atlas bilinearly.

**The font (`assets/fonts/libfpv-hd.osdfont`).** Made for libfpv, to be
nice to fly with when a player turns the radio and damage off, and to
look like HD goggles' OSD: letters, digits and punctuation are Barlow
Semi Condensed SemiBold (OFL-1.1, a DIN-like grotesk close to the
goggles' lettering), capitals about half the cell as the goggles set
them, white over a soft shadow cast down and to the right as the
goggles' is (matched to their recordings' edge profiles); every symbol (bars, batteries, arrows, the
four-armed crosshair, units, the compass) is drawn as vectors by
`tools/osdfont-hd/build.py`, a `uv run` script with skia, after DJI
goggles' DVR recordings: what each symbol shows, its size and its place
in the cell were measured off them (their digits are as tall as ours, so
the cells match), the outlines are libfpv's own. The crosshair (about 30
units across its three 24-unit cells) is drawn whole and cut into cells,
so no shadow crosses an arm where two cells meet. The boot
logo spells libfpv in Inter, the website's typeface. It follows
Betaflight's character map, nothing else: it is not based on any goggles'
font, and the script fails if a symbol comes out too close to Betaflight's
analog glyph for the same slot. The script pins Barlow's and Inter's
releases by hash, writes the font (zstd-compressed luma and alpha per
size) and a preview, and `--check` fails when the committed font is
stale. The font is
OFL-1.1, so it is embedded in every build, split builds too; its
licence goes in `libfpv-fonts/`.

**Why.** HD systems are what most freestyle pilots fly now, and an HD
canvas changes the layout, not only the font: the old "HD look" put the
analog grid in a bolder font and did not survive later changes. Drawing
the canvas in a font of libfpv's own keeps it free of anyone else's
design and licence.

**Not done.** A player's own font (a goggles font image) and the goggles'
own HUD (their link bars, recording dot) are not drawn.

**Reversing it.** Drop `osdCanvas` from the VTX presets: every quad is on
the 30×16 canvas again and the HD font is never used.

## Platforms

### D56. Respawn waits for the ground at the spawn point

The overlay's Respawn puts the drone back where it was created, at once. In
an open world that streams its collision around the player or a focus the
mod moved with the drone, the take-off point may have no collision any more
after a far flight, and the drone fell through the map until Respawn was
pressed again. juricabi found it in LarpFPV and fixed it there first:
[LarpFPV PR #35](https://github.com/Printathan/LarpFPV/pull/35), "Respawn:
hold the drone until the world at the take-off point has loaded", holds the
drone after a jump home until the map's floor at the launch height is back.
This is that fix moved upstream; thanks to juricabi for it.

libfpv does it for every game now. After the overlay's Respawn the drone is
held at the spawn point, still (put there again every frame, without a
replay marker), until one ray down from 0.5 m above the spawn point to
0.5 m below it hits the drone's collision (static surfaces, objects) or the
game's raycast; `frame.flags` has `FPV_DRONE_WAITING_FOR_GROUND` meanwhile,
so a game can stream the area in (it is where `frame.position` is) and say
why the drone waits. After 10 s it is let go (a spawn point over the void,
which a launch with no ground under it is, falls as before). A game's own
`fpv_drone_reset` ends the hold: the game put the drone where it found
ground itself. Only the overlay's Respawn holds, because only there libfpv
picks the spot; a game's resets come with its own ground ray.

**After a replay too** (user, 2026-12-25). A replay pauses the simulation
(D52), but the game streams its world around the replayed drone, which can
be far from the live one. In rdr2-fpv, after a replay about 400 m away, the
live drone and the character fell through a street that had been
unloaded. libfpv now holds the live drone at the end of a replay the same
way, with the same flag, under three conditions:
- **Only if it had ground under it when the replay started.** On the first
  replay frame, a ray down from where the drone is (the placed pose if the
  server hasn't stepped it yet: a replay right after a launch) finds out,
  while the world there is still loaded. A drone in the air then isn't
  held: it was going to fall anyway.
- **No time limit, and arming lets go.** A replay can last any length, and
  the game may take long to load the area again. 10 s would let go too
  early for nothing. Instead, the player arming ends the hold: if the
  drone sat on a wagon that drove off meanwhile, the ground never comes
  back, and arming is the way out (`fpv_drone_reset` and Respawn too).
- **The host's planes are cast again when the hold starts.** The drone's
  world still has the proxy planes cast before the replay (D41). The ray
  below would hit them and end the hold at once, and the drone would fall
  as soon as they were refreshed. This was found by the
  `replay_ground_hold` test.

The character is the game's: libfpv can't hold it, so the integration
freezes it during the replay and the wait (INTEGRATION.md, Replays,
point 5).

### D57. Platforms that carry: `FPV_MATERIAL_CARRIES`

A quad resting on a surface object holds on by friction (D39), as a real
one does. Platformer games move their characters with a platform
kinematically, whatever its speed: Super Mario 64's hexagonal ring round
the volcano turns at 0.74 rad/s with its rim 10 to 18 m out, 5.5 to
9.7 m/s² towards the centre and 7 to 13 m/s of airspeed. Friction 0.55
holds 5.4 m/s², so a quad set on it slid off (the `perch_carried` test: 32
m off a plain ring in 8 s), where Mario stays.

A material flag says the surface carries: its contacts use a friction of
1000 (`Material::grip()`), for the sliding and the torsional friction
alike, and for the cargo. Friction stays an impulse bounded by the normal
impulse, so it holds only what rests on the surface: a quad lifting off
leaves freely, one flying into it stops dead against it, as a game's
character would. On the same ring with the flag the quad slips 0.15 m in
8 s (a logic frame of the ring's motion at 30 Hz, as the platform is
moved). A flag and not just a high friction, so the integration says what
it means, and so libfpv can change how it carries without games retuning
numbers.

### D58. Spawns lifted clear of uneven ground

`fpv_drone_create` and `fpv_drone_reset` put the frame's bottom at the
given point, upright (docs/INTEGRATION.md: one ray down, yaw only). On
uneven ground part of the frame then started inside it. The contact solver
pushes a shallow overlap out, but deep ones went wrong: the quad stayed
wedged in an 8 cm step 5 cm ahead or in a valley's sides, and sank 8.5 cm
under a 35 degree slope at a 45 degree heading. Sloped spawns in sm64ex-fpv
were "horrible" for that.

`Flight::clearOfGround` now lifts the centre against gravity until no
sphere of the shape has a contact with a ground-like normal (within about
70 degrees of up), a few rounds, 1 m at most. A sphere whose centre is
already under the surface has a two-sided contact pointing down; it is
lifted by its distance below the surface plus its radius. Walls beside the
frame do not lift it. The quad then tips onto the ground from there: about
10 rad/s for a moment and up to 1.5 m/s on a 35 degree slope, then rests
(`spawn_on_slope`: slopes, a step, a valley and bumps, spawned and reset,
three headings).

### D59. The impact sound: a synthesized knock

libfpv used to say it would never ship its own sounds, and each game played
the bump from its own collision sounds. That works where the engine has a
light collision sound a script can reach (SA's `ReportCollision` with
plastic, SM64's bonk). RDR2 has no script call for collision sounds: its
smallest mission sound was a barrel on wet ground for a whoop touching grass,
and the workaround (an invisible prop dropped into the surface so the
physics plays the sound) needs game objects for every bump. BeamNG's
sounds are a car's. So libfpv synthesizes one, opt in
(`fpv_audio_set_impact_sound`), the way it synthesizes the motors: no
sample ships.

The model is a quad crashing, not a part tapped. The first version was a
frame's three thin-plate modes from 520 Hz with a little of SM64's "bonk"
pitch drop at their start, and it sounded like a small plastic stick:
a 600 g quad with a dense battery hitting the ground is mostly a dull
thump with a clack on top. It has four parts, all synthesized, every hit a
little different (its modes detuned within 8 %, its rattles at random
times):

- *The thump:* the contact force, a raised-cosine pulse about 2 ms long on
  hard ground for a 5" (shorter for a harder hit, as Hertz contact goes
  with v^-1/5, and for a smaller quad), high-passed at 40 Hz. Its spectrum
  falls off above 1/contact, so a soft hit is dull and a hard one
  brighter (Avanzini and Rocchesso's contact time to spectral centroid).
- *The frame's two lowest modes:* an arm bending with its motor at the tip
  (a 5"'s 5 mm carbon arm with a 35 g motor: about 140 Hz) and 2.6 times
  that, decaying over 35 and 16 ms (carbon's loss factor of a few percent,
  more with the screwed and TPU joints), each scaled down by how much
  quicker than the contact it is.
- *The clatter:* noise band-passed between 500 Hz and 3.5 kHz, decaying
  over 12 ms, more of it the harder the hit (the plates', battery's and
  camera's own hits), and two rattles of loose parts (antenna, strap) 12
  to 100 ms later.
- *A prop strike:* the blades chopping the surface, a click per blade at
  the motor's blade-pass rate, which falls over 40 ms as the motor stalls,
  over a weaker thump; a prop standing still only ticks.

For a 5" the first 50 ms have their spectral centroid at about 200 Hz for
a soft hit and 400 Hz for a hard one. All its frequencies go with the
quad's size factor, its mass to the -1/4 power (a 30 g whoop's about
2.1 times higher), and its decays with the inverse square root of it.
Strength grows from 1 m/s (no knock below:
scrapes and landings on the skids) to full at about 7 m/s. One knock per
frame, the strongest impact, and none within 80 ms of the last unless it is
twice as strong (a graze then the real hit). It is mixed into the drone's
own signal before the hearing, so it is placed, delayed, filtered and
echoed like the motors, onboard or from the pilot, and follows the motor
volume. Replays knock for the recorded impacts as they play forward.

Left out: the surface (libfpv's materials carry no sound), and the hit
object's own sound (a can, a car's panel): a game that has those plays
them and leaves this off.

### Adding a platform: the player's data folder

Players move their libfpv folder between machines by copying it (VITA.md,
"Moving a configuration between a desktop and the Vita"). A new platform
has to keep that working:

1. **Find out whether its EEPROM layout is a desktop's.** Betaflight
   writes its parameter groups as they lie in memory, so the compiler's
   enum size, alignment and padding are in the file (the Vita's one-byte
   enums: D44). Two fresh EEPROMs alike say little, since defaults can
   differ (Windows builds' serial ports default to baud 0, Linux's to
   115200). The test: configure a quad on a desktop away from the
   defaults (modes on several AUX channels, rates, OSD elements), copy its
   `<quad>.eeprom` to the new platform under that platform's own EEPROM
   name, load it there and compare its `diff all` with the desktop's.
   Identical: the same layout. Checked so far: Linux x86_64, Windows
   x86_64 and Windows i686 share one ("desktop"; fresh Win32 and Win64
   EEPROMs are byte-identical, Linux's differ only in those serial
   defaults). macOS (x86_64 and arm64) is assumed to share it, not checked.
   The Vita does not.
2. **Another layout gets its own names, all of them:** the EEPROM file name
   in `SimServer::eepromPathFor` (as `<quad>.vita.eeprom`), the layout's
   name in `kEepromLayout`, which marks its texts, and its file names in
   `ownEepromName` and `diffPathFor`. A shared EEPROM name would let one
   side load the other's file and fly it with its modes scrambled, with no
   arming flag saying so.
3. **Keep the texts on (`kExportDiffs`)** unless the platform's storage
   never leaves it (a browser). Measure what `diff all` and the start-up
   pass cost there if its CPU is tight.
4. **Say where the data folder is** in the platform's doc, and that it
   copies to and from a desktop.
5. **Try a copy both ways:** a desktop's folder onto the platform, and the
   platform's folder onto a desktop that never ran libfpv. Each quad must
   fly with the configuration of the side the folder came from.

### D19. Windows: MinGW-w64 cross build, fully static runtimes

`cmake/toolchains/mingw-w64-x86_64.cmake` uses the `-posix` GCC
(winpthreads, needed for `std::thread`) and links libgcc, libstdc++ and
winpthreads statically into every binary. Without that, executables need
`libgcc_s_seh-1.dll`, `libstdc++-6.dll` and `libwinpthread-1.dll` and fail
to start silently: found when `fpv_tests.exe` exited with code 53. Now
`libfpv.dll` imports only Windows system DLLs. `libfpv.def` is emitted so
MSVC hosts can build an import library with `lib /def:libfpv.def
/machine:x64`. They can also `LoadLibrary` it, since the API is pure C.
The full test suite passes on Windows 11 (run from WSL interop).

SimITL's `string_light.c` re-implements libc's ctype and `strcasecmp`
functions. With whole-archive linking (D20) these collide with msvcrt, so
it is excluded on every platform and the platform libc is used. MinGW's
missing `strcasestr` comes from `src/server/core/bf_compat.c`. Betaflight C files
are compiled with `_GNU_SOURCE`, so `strcasestr` has a real prototype
rather than an implicit `int` that would truncate the pointer. Betaflight's
structs use GCC bitfield layout (`-mno-ms-bitfields`), applied to C and
C++ alike inside the core.

### D19b. 32-bit Windows (i686) for 32-bit host games

`cmake/toolchains/mingw-w64-i686.cmake` mirrors the x86_64 one for 32-bit
hosts such as GTA IV (a PE32 executable, so it can only load a 32-bit
DLL). It adds `-msse2 -mfpmath=sse`: with GCC's default x87 maths,
`wall_crash` failed (a 63 m/s drone tunnelled through the wall). With SSE2
the full suite passes (20 tests, 321 checks) on Windows 11 through WSL
interop. MSVC hosts use `lib /def:libfpv.def /machine:x86`.

### D20. Whole-archive linking of the core

Betaflight's parameter groups register themselves in a linker section that
no code references by name. `simitl_core` is therefore linked with
`$<LINK_LIBRARY:WHOLE_ARCHIVE,...>`, so no PG can be dropped by the linker.

### D28. Web builds (Emscripten)

A game with source code available can be compiled to WebAssembly with its
mod, so that players fly from a link (docs/WEB.md). libfpv builds for it
with `emcmake cmake`.

* **Static, one object.** The game's module is linked statically (dynamic
  linking in WebAssembly is slower and needs the game built as a main
  module). `libfpv.a` holds a single relocatable object (`emcc -r` with the
  whole core), so a plain link brings every parameter group (D20) and the
  game's build needs no `--whole-archive`. `tools/wasm-localize-hidden.py`
  then makes every hidden symbol of that object local, which
  llvm-objcopy cannot do for wasm. The object is then as sealed as the
  native shared library: Betaflight's `init`, `delay` or `debug`, Dear
  ImGui and fmt cannot clash with the game's symbols, and only `fpv_*` is
  visible. Weak symbols (templates, inline functions) stay global so that
  COMDAT deduplication works. The partial link treats warnings as errors,
  because a signature mismatch there becomes a trap at run time (SimITL
  patch 0015).
* **No threads.** WebAssembly threads need `SharedArrayBuffer`, which
  browsers only enable for pages served with COOP/COEP headers. GitHub
  Pages and itch.io cannot send them. The Gamepad API is only readable on
  the main thread anyway. `FPV_TIMING_THREAD` therefore keeps its meaning
  (real time, fixed 1 kHz steps, the 50 ms catch-up cap, auto-pause,
  interpolation one step in the past) but runs cooperatively:
  `Runner::advance` is the body of the thread's loop, and the host's
  per-frame calls run it (`fpv_drone_tick` before its heartbeat, so a gap
  in ticking still auto-pauses; `fpv_overlay_render`, so the radio wizard
  sees live sticks without a drone). `Runner::call` already ran jobs
  inline without a thread. Hosts need no change.
* **Gamepad API instead of SDL.** `src/client/input/web_backend.cpp` gives the same
  `RawDevice`s: devices with the browser's "standard" mapping have the
  gamepad layout (buttons renumbered to SDL's), the rest are raw axes,
  and the radio name list is shared with the SDL backend. A game that uses
  SDL on the web brings its own, so libfpv embedding one would only add
  size.
* **No Configurator.** Its WebSocket server cannot exist in a page.
  libwebsockets is left out, `src/server/core/serial_ws_web.c` opens Betaflight's
  UARTs with no transport, and `FPV_INIT_NO_CONFIGURATOR` is forced. The
  overlay's tab says why and points to the CLI and diff import. Making it
  work would mean hosting the Configurator in the same page with a
  transport bridged into the module.
* **Persistence.** `src/web/libfpv_web.js` mounts `FPV_WEB_DATA_DIR`
  (`/libfpv`, or `Module.libfpvDataDir`) on IDBFS with `autoPersist`
  before `main()`, as a run dependency. Every close, rename and unlink
  there is synced to IndexedDB, which covers libfpv's atomic writes and
  Betaflight's EEPROM, which is closed after each save (`configLock`).
* **Exceptions** are WebAssembly instructions (`-fwasm-exceptions`). They
  are the fast kind, and supported by every browser with WebGL 2.
  Emscripten's default would abort on a JSON parse error.
* **Clipboard.** SDL's browser backend cancels the default action of every
  key pressed with Ctrl, so no `paste` event ever fires. On Ctrl+V the
  overlay reads `navigator.clipboard` (asynchronous; the browser asks once)
  and types the text in. ImGui's own paste finds an empty clipboard, so
  nothing arrives twice.

`fpv_tests` runs on Node (`-sNODERAWFS`). All tests pass; `pinned` checks
less on the web, where nothing can unload the module.

### D44. PS Vita builds (VitaSDK)

A game with source code and a Vita port can fly the drone on the console
(docs/VITA.md). `VITA` (VitaSDK's toolchain file) turns on the same static
path as the web (`LIBFPV_STATIC_BUILD`), with these differences:

* **One object, ELF.** `gcc -r -nostdlib` with the whole core, then
  `cmake/LocalizeHiddenElf.cmake`, the native equivalent of
  `tools/wasm-localize-hidden.py`: hidden symbols become local except weak
  ones. Plain `objcopy --localize-hidden` localized those too, and the
  first build crashed at start: libstdc++'s vtable for `std::ctype<char>`
  refers weakly to the inline `do_widen` and `do_narrow`, whose only
  definitions were libfpv's now local copies, so its slots resolved to 0
  and `std::regex` (preset names) called address 0. For the same reason
  the game links pthread whole (`--whole-archive -lpthread`): libstdc++
  refers to `pthread_cond_wait`, `pthread_once` and the rest only weakly,
  which pulls nothing from a static library; the Runner's condition
  variable and `std::call_once` would call 0. Check a Vita build with
  `arm-vita-eabi-nm game.elf | grep " w "`: only toolchain hooks that are
  tested before use (`_ITM_*`, `__register_frame_info`, ...) may remain. Betaflight's parameter groups get their
  bounds from GNU ld's `__start_`/`__stop_` symbols for orphan sections
  with C-identifier names, as wasm-ld gives them (betaflight patch 0024:
  `__vita__` takes the wasm branch of `pg.h`). The game's final link
  provides them; the host linker script (`sitl.ld`) is not needed, and the
  sections land in the read-only segment, which `vita-elf-create` accepts.
  The registry's entries are 4-aligned on ARM, so no padding breaks the
  table (the reason for the script's `SUBALIGN(4)` on x86-64).
* **A thread with its own core.** The console has three application cores
  at 333 or 444 MHz. `std::thread` there gets pthread-embedded's default
  stack (32 KB) and any core, so the Runner's thread is a `SimThread`
  (`src/server/sim/sim_thread.h`): a pthread with a 1 MB stack that pins
  itself to application core 1 at priority 72, near the top of the user
  range (64 to 191, lower is more urgent); the game's main thread starts
  on core 0. Other
  platforms keep `std::thread` (the same type, aliased).
* **4 kHz inner loop.** `LIBFPV_SIM_LOOP_HZ` (default 4000 on the Vita,
  empty elsewhere) defines `SIMITL_LOOP_HZ` for the core: SimITL's
  `FREQUENCY` (simitl patch 0027) and the virtual gyro's sample rate in
  `gyroSetSampleRate`'s default branch (betaflight patch 0025) both take
  it, so Betaflight's `targetLooptime`, every filter and the PID's dT agree
  with the rate the loop actually runs. Changing only `FREQUENCY` would run
  an 8 kHz-tuned flight controller at half speed. Without the variable
  both stay at 8000, so desktop and web builds are unchanged. SimITL's
  scheduler needed one fix for any rate under 6.4 kHz (simitl patch
  0028): Betaflight polls for the gyro's next deadline, SimITL dropped the
  poll and only runs the gyro task when the deadline is under
  `schedLoopStartCycles` (at least 155 µs) away. The simulator calls the
  scheduler once per step, exactly one gyro period before the deadline, so
  at 4 kHz (250 µs) the gyro, filter and PID tasks never ran and arming
  failed on `DSHOT_TELEM`, the RPM telemetry never being decoded. A
  deadline within the period now runs at once, which at 8 kHz (125 µs) was
  already always true.
* **SceCtrl input** (`src/client/input/vita_backend.cpp`): one gamepad
  "PS Vita", buttons renumbered to SDL's layout like the web backend's, so
  mappings and the radio wizard work unchanged. Peek, not read: it never
  blocks and never takes samples from the game.
* **The Configurator on demand, on the local network**
  (`LIBFPV_CONFIGURATOR_ON_DEMAND`, `src/server/core/serial_ws_lan.c`).
  libwebsockets has no Vita port, so the Vita first had no Configurator
  (the web's `serial_ws_web.c`). A pilot sets the console's quad up from a
  computer, though, and the console has BSD sockets (newlib starts SceNet
  on the first `socket()`), so libfpv serves the UARTs itself: the
  WebSocket handshake (SHA-1, base64), binary frames, ping and close, one
  client per port (the newest wins, as on a desktop), on one pthread
  pinned off core 1 that polls Betaflight's replies every 2 ms while a
  client is connected (MSP round trips ~2 ms on a desktop over loopback,
  7-12 ms median over Wi-Fi on a Vita). The
  UART rings are single-producer, single-consumer with acquire/release
  indices, so the simulation thread never waits on the network. Unlike
  the desktop's loopback-only server (simitl patch 0026), this one listens
  on every interface, so it opens only when the player presses the
  overlay's button and closes on terminate. SimITL's own server thread
  stays off on the Vita (simitl patch 0027). Browsers block `ws://` from
  app.betaflight.com to any host but localhost (mixed content), so the
  Configurator is web-only now, so the overlay tells the player to run a
  relay on the computer (`websocat -E -b`; docs/VITA.md) and connect the
  page to `ws://localhost:5761`. The
  game links SceNet, SceNetCtl (the console's IP for the address) and
  SceSysmodule. ImGui's default shell functions are disabled (they fork a
  process).
* **Paths.** The shared data folder is `ux0:data/libfpv`, where homebrew
  keeps its files; there is no library directory (no `dladdr`) and
  nothing to pin.
* **EEPROMs of their own.** Betaflight writes its parameter groups to the
  EEPROM as they are in memory. VitaSDK's GCC (a bare-metal ARM EABI
  target) defaults to `-fshort-enums`: `modeActivationCondition_t` is 6
  bytes there and 16 on a desktop. An EEPROM copied from a PC loaded with
  every enum-holding group misread, and the first test console could not
  arm: no flag was raised, but ARM was no longer on AUX1. Building
  Betaflight with `-fno-short-enums` would not do, since the enums are
  shared with SimITL's C++ and with libstdc++ and newlib, built with short
  enums. So Vita EEPROMs are named `<quad>.vita.eeprom`, and a desktop
  setup comes over as text: `eeprom/<quad>.diff.txt`.
* **The data folder copies as it is,** both ways. Each build writes each
  quad's `diff all` next to its EEPROM, under a first line naming its
  layout ("desktop" or "vita"), whenever the quad is left and, at start,
  for every EEPROM newer than its text (one read per such quad, then the
  active one again and a reboot). Only on leaving and at start:
  Betaflight also saves from the Configurator, the OSD menu and stick
  commands, which libfpv does not see, and a check after each would cost
  a file stat on the simulation thread. `diff all` of a quad takes 0.03 ms
  on a desktop; not measured on the Vita yet. A build imports a quad's
  text when another layout (or no build: a real quad's) wrote it and its
  hash differs from the last import's, or when its own layout wrote it
  and the EEPROM was just made (a folder copied without its EEPROMs). The
  player's later edits stay until the text changes. `<eeprom>.source`
  holds the text's hash and the EEPROM's bytes' hash after the import
  settled (the reboot, libfpv's essentials): another build's text is
  replaced by this one's only once those bytes changed, not on its date,
  since Betaflight also saves unchanged settings, and a rewritten text
  would be imported back on the other side for nothing. libfpv's own text
  is replayed line by line over Betaflight's defaults
  (`buildLibfpvDiffRestore`), since it is the same simulated board; a
  real quad's goes through `buildDiffImport`. A browser writes none (its
  storage is never copied). Resetting one quad deletes its text and
  `.source`, or the new EEPROM would import it back.

* **No video feed.** The analog noise and the camera's resolution are a
  full-screen pass the console's GPU cannot afford at a playable rate:
  `FPV_INIT_VIDEO_FEED` is cleared at init, so `fpv_frame.video_feed`
  stays empty, and the overlay says so where its settings would be. The
  lens stays (one texture read per pixel).
* **The OSD, cheap to draw and redraw.** `Osd::drawData` gives the
  console one quad per glyph, its UVs and corners inset half a texel and
  half a font pixel, and returns the last mesh while the screen, the size
  and the style are unchanged; the desktop's per-pixel runs (crisp at any
  scale) cost the vitaGL game a frame's worth of vertices. (Since then
  every platform draws a quad per glyph: the runs are gone.) Betaflight
  redraws the OSD at most every 0.4 s on the Vita (betaflight patch 0026,
  `SIMITL_OSD_MIN_INTERVAL_US`): the full redraw rate before D15b, which
  the 12 Hz default brought back to a core with no time to spare.
* **A touch overlay.** The front screen is the mouse, and ImGui would
  drag the window with it. On the Vita a window moves only by its title
  bar (`ConfigWindowsMoveFromTitleBarOnly`), and `Overlay::touchScroll`
  turns a vertical drag into scrolling the window under the finger (or the
  nearest one round it that scrolls), dropping the press it began with so
  the button under it does not fire. A press on a window's empty space
  holds its move handle, which claims every arrow key as a slider does
  (`ActiveIdUsingNavDirMask`); the first version took it for one and
  never scrolled. Sliders, drags, text fields and scrollbars keep their
  drags, and the OSD layout grid places an element on release.
  `fpv_overlay_wants_text()` (every platform) tells a game with an
  on-screen keyboard when to show it.

**Contacts: one gather for the whole drone.** On the console, flying low was slow motion: the 1 kHz thread kept real
time in the open but fell to 45-75 % of it near the ground and under a
bridge. A per-part timer of `Flight::step` (2000-step averages, 444 MHz)
gave Betaflight and SimITL ~310 µs per 1 ms step, ground effect and wind
10-70 µs, the rest ~50 µs, and contacts 0 µs in the open but 400-2100 µs
near geometry. `resolveContacts` asked the collision world once per shape
sphere (about 60, 48 of them the 4 mm duct and prop-tip spheres), each
walking the static BVH from its root, at least twice a step (more with
substeps). A level of large triangles makes those walks long: big boxes
overlap a lot, and each overlapping leaf costs closest-point tests.

Now each `resolveContacts` gathers the static triangles that may reach the
box round every sphere once (`CollisionWorld::gatherStatic`), with each
triangle's box and plane, and every sphere reads that list: the box test,
then the plane's distance (a large slanted wall's box takes in much it
doesn't), then `addTri` as before. The tree's leaves come in the same
order for any smaller box inside the gather's, and both tests drop only
triangles `addTri` would (each with a 1 mm margin above rounding), so the
contacts, their order and the solver's result are unchanged: a scripted
flight skimming the ground, through a bridge's span and wedged against
its deck and pier gives bit-identical states before and after. On the
console the gather alone brought contacts to ~100-700 µs and real time
back except in short stretches by walls; the plane test came after
(contacts in that flight cost nothing measurable on a desktop since).
Objects and proxy planes keep their per-sphere path (cheap, and the
console's game has neither).

The motor synth's cost mattered here too: it evaluated about 30 double
precision sines per stereo sample. It now runs in single precision on
every platform, one `sin`/`cos` pair per motor and sample, the six
blade-pass harmonics by the recurrence sin(kx) = 2 cos(x) sin((k-1)x) -
sin((k-2)x), phases in turns in [0, 1), the wobble only for a damaged
prop, and the reverb's ring buffers wrap by comparison (the Cortex-A9 has
no integer divide). Against the double-precision synth, three scenarios
(hover, rpm sweep with a damaged prop, pilot view with reverb) give the
same RMS level per channel to four digits and spectra within 0.01 dB
from 50 Hz to 16 kHz; it is 1.6 times faster on an Apple M-series CPU,
more on CPUs with slow double-precision libm.

## Modes

### D21. Turtle mode (flip over after crash)

Betaflight decides crash flip when arming with the FLIP OVER AFTER CRASH
switch on, then reverses the motors with a DShot command. The simulated
ESCs do not act on DShot commands, and PWM has none (D5, D48), so instead
`bfb_crash_flip_active()` (armed and `isCrashFlipModeActive()`) feeds
`StateInput::motorsReversed` every step.
Betaflight's own crash flip mixer picks the motors from the sticks, only
while armed (Betaflight `0029`): disarmed, the motors never answer the
sticks, whatever the switch says (test `turtle_disarmed`).
Fresh EEPROMs get turtle on AUX4 (`aux 3 35 3 1700 2100 0 0`). The F8
radio wizard's turtle switch step binds AUX4, the keyboard fallback toggles
it with T and the gamepad fallback with Y / Triangle.
`FPV_DRONE_TURTLE` is set while armed in turtle mode.

AUX switches on an axis are positions, not ranges: a switch is on when the
axis is closer to its "on" value than half the way to any other known
position of that axis (rest, or another switch's "on"). So one 3-position
switch can carry beeper in the middle and turtle at the top, and a mode
mapped to the middle alone is off at the top. The wizard offers an axis
already used by a switch again only in a position no switch uses yet.
Saved mappings keep their format (on = `max`, or `min` when inverted).

libfpv sets `crashflip_rate = 30`, the default of Betaflight's Race Pro
builds (stock is 0). It cuts the turtle power as the quad spins faster and
once it has turned about 90°, so holding the stick works, and turning the
switch off re-arms in normal mode at once (quick restart). At stock 0 a 5"
launches off its pivot above about 60 % stick (two reversed props lift
1.4-2.9 times its weight) and rolls on. The Air65 II's tune keeps its real
firmware's 0: its reversed props lift a third of its weight, it pivots and
lands upright. The `turtle` test holds the stick until upright with the
cut-off, and with full power lets go after about 35°.

A real Air65 II's turtle flips (D38) show what the simulator now does too.
The ESCs take about 0.1 s to start a stopped motor before it turns at all
(SimITL `0022`). The flips turn it at about 14500 deg/s² at 60000 rpm
backwards: a reversed prop gives about 30 % of its forward thrust (SimITL
had 50 %), and a ducted one gets no lip thrust from its duct (`0023`).

EEPROMs made before this get, once, the turtle switch on AUX4 (if there is
no crash flip mode yet and AUX4 is free) and `crashflip_rate = 30` (if it
is 0). A quad whose tune sets `crashflip_rate` (the Air65 II) gets the
tune's value on an older EEPROM (upgrade `crashflip-tune-5`). A
`<eeprom>.upgrade` file records the last upgrade applied, so later edits
by the player stay.

### D23. Air mode and OSD disable switches (AUX5, AUX6)

Two more Betaflight modes that pilots keep on switches: AIR MODE (box 28)
on AUX5 and OSD DISABLE (box 19) on AUX6, both on the high position, in
mode slots 4 and 5 of fresh EEPROMs. The F8 radio wizard binds them after
turtle, both optional, with the same position logic as beeper and turtle
(D21): one 3-position switch can carry air mode in the middle and OSD
disable at the top. The keyboard and gamepad fallbacks leave both off.

libfpv now drives 10 channels (AETR + AUX1..6, `FPV_CHANNEL_COUNT`).
SimITL passed only 8 to Betaflight; `0009-sixteen-rc-channels.patch`
widens `StateInput::rcData` and `BF::setRcData` to Betaflight's
`SIMULATOR_MAX_RC_CHANNELS` (16). libfpv sends -1 on AUX7 and up.
`fpv_frame.channels` grew to 10 at the end of the struct, so hosts built
against the old header still get the first 8 (`struct_size`), and
`fpv_input_set_channels` with 8 channels leaves AUX5/AUX6 off.

Air mode: Betaflight's AIRMODE feature is on by default, and then air
mode is always on and the switch changes nothing, exactly like on a real
quad. The switch matters when the player turns the feature off
(`feature -AIRMODE`, or a `diff all` from a quad flown that way).

OSD disable: Betaflight clears the whole OSD while the mode is on
(including warnings and the post-flight statistics), so `frame.osd` is
blank. `FPV_DRONE_OSD_DISABLED` (from `IS_RC_MODE_ACTIVE(BOXOSD)`) tells
the host, which must then hide every bit of its own UI that it still
draws over the FPV view (INTEGRATION.md, "OSD disable switch"); the
player asked for a clean picture.

Older EEPROMs get both switches once, each only if that mode is not
configured yet and its channel is free, through the same `.upgrade` file.
Upgrades are now an ordered list and the file holds the last one applied
(`turtle-2`, then `air-osd-3`), so an EEPROM already upgraded for turtle
gets only the new switches, and turtle is never re-added after the player
removed it. A `diff all` import may now move modes to AUX2..AUX6.

### D26. Keyboard hover throttle

Auto, on or off (F8 > Controls, `keyboardHover` in settings.json, "auto"
by default; the old `true` reads as "on"). Auto turns it on while no radio
is detected, mapped or not, like the forced ANGLE mode of the fallbacks, so
a keyboard-only player gets it at once and it never surprises a radio pilot.
No key (or W and S together) hovers, S cuts the throttle, and W multiplies
it by e^(expo * dt) from at least the hover up to 100%
(`keyboardThrottleExpo`, 1/s, default 3).
The hover is a climb-rate hold: throttle = hover / sqrt(cos tilt) *
(1 - 3 * climb / 2g), since thrust grows about with the throttle squared.
`hover` is learned while holding (an integrator on the climb rate, clamped
to 2 m/s, frozen while the throttle is pinned at 0 or 100%), so it adapts to
each quad, its battery sag and payload without a thrust model; it is kept in
memory per preset (first guess 0.25; the presets hover at 0.16..0.31). On
the ground, upside down or in turtle mode no key means idle, so arming never
lifts off by itself. A/D yaw ramps the same way, always (not only with the
hover throttle): 15% right after the press, times e^(expo * dt) up to full
(`keyboardYawExpo`, default 4, so about half a second). The runner feeds the previous step's climb rate, tilt
and ground contact to the input manager (`HoverFeedback`).

### D50. Cheats: a game can make the flight real (`fpv_cheats_*`)

**Decision.** A game opts in with `fpv_cheats_set_support(FPV_CHEATS_SUPPORTED)`.
F8 > Fly then shows "Enable cheats", off by default and saved in
`settings.json`. While it is off, libfpv applies the locks at the point of use
(damage, battery drain, RC link, wind at 1x, the video feed's noise and
resolution effects; no repair, respawn, pause, time scale, collision view, or
quad/preset change with a drone out). The player's settings are never
overwritten: effective-value helpers (`Lib::eff*`) combine them with the lock,
so turning cheats on gives the old choices back. Games that never opt in
behave as if cheats were always on, ignore the saved value and never show
the checkbox. The game enforces its own part (no R respawn, Y, chase view),
reading `fpv_cheats_enabled()`. R with cheats off shows
`FPV_OVERLAY_NOTICE_NO_RESPAWN`; holding R, or F7 while flying, abandons
the drone (the game leaves a wreck with no radio link) and shows
`FPV_OVERLAY_NOTICE_ABANDONED`. F7 abandons rather than taking the goggles
off: with cheats off there is no recall, and a pilot who walked away and
pressed F7 expected a fresh drone where they stand, not the old one back
(user, 2026-12-08). F keeps the drone, as everywhere.

**Why.** The first game with drones as part of its rules (a military
shooter) needed every drone to be spent, while every other integration is a
sandbox. An opt-in keeps the sandbox games exactly as they were.

**Multiplayer (decided, not built).** The cheat state is a local setting.
A multiplayer game will send each player's `fpv_cheats_enabled()` to the
server and the other players, and the server will either block players with
cheats on or allow cheats for the session (a server setting). libfpv stays
out of the networking; the game carries the state.

**Reversing it.** Drop the call in the game: everything is as before.

## Sensors

### D22. GPS and barometer

Every simulated quad has a GPS and a barometer, so Betaflight's GPS and
altitude features work: speed, home arrow and distance, distance flown,
altitude, vario, efficiency, their post-flight statistics, the GPS lap
timer and GPS Rescue.

* `Flight::step` feeds Betaflight's virtual GPS provider (`setVirtualGPS`,
  the target's default) and its virtual barometer every step. Betaflight
  samples the GPS at 10 Hz like a real module. Satellites are always 12.
* The local frame is laid on a flat patch of earth at 0° N 0° E, with
  internal +Z (host forward) as north and +X (host right) as east. At the
  equator a degree of latitude and of longitude have the same length
  (`EARTH_ANGLE_TO_CM`), so Betaflight's distance and bearing maths gives
  exact metres. Latitude, longitude and plus code are therefore
  meaningless and not supported.
* Home is Betaflight's own (where the drone arms) until the host calls
  `fpv_gps_set_home`. The host's home is re-applied after every step,
  because arming moves it. When the arming point replaced it, the
  distance and direction to home are recomputed at once, so the OSD never
  shows the arming point for a GPS cycle. The value is kept behind a mutex
  rather than a simulation-thread job, so hosts can set a moving home
  every frame without waiting.
* GPS is a libfpv essential, like the motor protocol: `ensureEssentials` turns
  `feature GPS` back on and reboots Betaflight in-process when it is not
  running (features only apply at boot). The first-run script and every
  import include `feature GPS`.
* The barometer is fed too. Without it the virtual baro reads sea level,
  and Betaflight's altitude mix, which prefers the baro when the two
  disagree by more than 1 m, kept the altitude near 0.
* `bfb_cli_run` calls `osdAnalyzeActiveElements` after each CLI session.
  A real CLI `save` reboots, which rebuilds the list of elements to draw;
  libfpv's `save noreboot` did not, so elements moved or enabled through
  `fpv_cli_exec` stayed hidden until the next reboot.

Measured limits of the simulator's scheduler: SimITL calls Betaflight's
scheduler once per 125 µs gyro step, and each call runs at most one
non-realtime task. RX takes about half of those slots, so low-priority
tasks run below their rate (ALTITUDE 33 Hz instead of 100, GPS 50 instead
of 100), and each OSD element is redrawn only about every 0.4 s. Altitude
on the OSD trails the drone by up to about 0.9 s. Calling the scheduler
four times per step brought every task to its rate, but it changes
Betaflight's timing everywhere (RX then ran at 8 kHz) and was not
evaluated beyond that, so it was not kept. Patch 0005 fixes the part that
was wrong rather than late.

## Kamikaze

### D24. Warhead, bomb arm and explode switches

Kamikaze (strike) FPV is off by default, and a game turns it on with
`FPV_INIT_KAMIKAZE`. Until 1.13.0 it was a separate build,
`-DLIBFPV_KAMIKAZE=ON`; D61 says why that changed. "Kamikaze builds" in
the older entries are what is now a game with the flag.

**Installed or not.** The bomb is a per-quad choice, off by default:
`fpv_kamikaze_set_installed` or the overlay's "Bomb installed" (F8 >
Fly). Uninstalled, the drone is the plain quad of other games: no
payload weight or collision sphere, no warhead OSD, and `Warhead` ignores
AUX7 and AUX8 (it does not hold AUX1, reports both switches off, and
neither the switches nor `fpv_kamikaze_detonate` can fire it). The flag
is saved per quad: `Settings::kamikazeInstalled` lists the preset file
names that carry it (`"kamikazeInstalled"` in `settings.json`), and
selecting a preset pushes its choice to the `Warhead` of the one `Flight`,
which outlives drones, so a new, respawned or repaired drone keeps it. It
used to be a session-only flag, not saved, on the idea that a game decides
per mission; but a player who builds a strike quad expects it to stay one,
like any other part of the quad, and a game deciding per mission still
can by calling `fpv_kamikaze_set_installed` at spawn. Installing or removing it safes the warhead (a switch left
on must be cycled), except on a wreck, which stays one until repaired.

**Switches.** AUX7 is the bomb arm switch and AUX8 the explode switch.
They are channels 11 and 12 inside libfpv; the public frame keeps 10 (D61). Betaflight receives both
channels like any other (the Configurator's Receiver tab shows them) but
has no mode on them: on real strike drones the firing board, not the
flight controller, reads them. The radio wizard adds both steps after the
OSD switch, both skippable; the keyboard fallback uses K (bomb toggle) and
X (explode, held), the gamepad West (toggle) and the right shoulder.

**Rules,** in `src/server/sim/kamikaze.cpp` (`Warhead`, simulation thread):

* The motors do not arm while the bomb arm switch is on, and a destroyed
  drone never arms. libfpv holds AUX1 low towards Betaflight, and keeps
  holding it until the pilot cycles the arm switch, like Betaflight's own
  ARMSWITCH rule; otherwise turning the bomb off with the arm switch on
  would arm the motors at once. Betaflight has no arming-disable flag for
  this and none was patched in, so `arming_disable_flags` stays 0 and
  `arming_disable_text` reads "BOMB".
* Switch on with the motors armed: ARMED at once, or ARMING for
  `arming_delay` first when one is set (default 0: strike pilots fly with
  a live warhead the moment they flip it; a delay is a game's or a
  player's choice). Switch off at any time: SAFE. Motors disarmed while ARMING: SAFE
  and the switch must be cycled. Motors disarmed while ARMED: it stays
  live (a falling live drone is still a bomb).
* A switch that is on when the drone spawns or is repaired must be turned
  off first, so a respawn never comes with a live or arming warhead.
* Only ARMED explodes, on a contact, on the explode switch's off-to-on
  edge (an explode switch already on when it goes live does nothing until
  cycled), or on `fpv_kamikaze_detonate`.
* A contact or the explode switch lights the fuse: IGNITING for
  `ignition_delay` (default 0.075 s, 0..1, the player's in ms), then the
  blast. A real initiator does not go off in the same instant either, and
  the fraction of a second is the pilot's last look at the target: the OSD is
  cleared to `!...BOOM...!`, drawn by libfpv over the grid like
  Betaflight's `ARMED` screen, whatever the OSD disable switch. The motors
  are cut for it (the props get full damage towards SimITL so there is no
  thrust, the motor state is zeroed every step so there is no sound), so
  the drone can't escape the target in the last milliseconds and only
  falls or bounces. The video link is untouched until the blast, so the
  feed's impact jolt (D34) carries the message. Switches can't stop a lit
  fuse; `fpv_kamikaze_detonate` still fires at once (a game's bullet into
  a burning fuse). The queued event is made at the blast: the sim time
  then, the impact's normal, material and object, and the impact point
  moved by however far the drone went meanwhile, so it matches where the
  wreck freezes. 0 s keeps the old instant blast.
* The fuse is a contact fuse: every collision contact approaching faster
  than `min_impact_speed` (default 0.25 m/s, 0.1..30, tunable in the
  overlay) fires it, and so does a spinning prop striking something. That
  is far below the 1.5 m/s of `fpv_frame.impacts`, so a light tap on the
  ground counts. Contacts slower than 0.1 m/s never reach it: a drone
  resting on the ground with a live warhead does not explode.

**After the explosion** the drone is destroyed but not deleted, so every
kind of game can build on it: the wreck stays frozen where it exploded,
the props are broken (CRASHED), the motors are stopped, AUX1 is held low,
the video reports no signal (noise 1, signal 0), and the OSD is blank
until the repair: with the video transmitter gone, the goggles show only
static. libfpv used to write "SIGNAL LOST" in the middle of it; that was
dropped so the screen is just the static. With the video feed's noise on
(D34) the static is the feed's: the detonation sets the received power to
nothing, so the per-line table goes to snow with no sync. The blanking bar
and torn line starts mix into that snow by each line's signal, so a
missing transmitter shows uniform receiver noise edge to edge. Games paint
their own static only while the noise is off (the default). Games can still draw their own
OSD with `FPV_KAMIKAZE_NO_OSD`. `fpv_drone_repair` is the new drone with a
new, safe warhead. libfpv never respawns on its own: whether the game
cuts to a cutscene, respawns at once, or leaves the pilot on static until
they take the next drone is the game's choice (INTEGRATION.md,
"Kamikaze"). Detonations are queued (`fpv_kamikaze_next_detonation`, up to
16) rather than put in `fpv_frame`, so frames keep their layout and a
host polling less often loses nothing.

**OSD.** The warhead state is a Betaflight OSD element: `BOMB_SAFE`,
`BOMB SW ON` (blinking, the motors are blocked), `ARMING 3`, `!ACTIVE!`
(live) and `NOT ARMED` (explode switch on a safe bomb). The exact wording
of real firing boards is not public. `BOMB_SAFE` and `!ACTIVE!` were
`SAFE` and `STEADY` at first, then `!ACTIVE!` was `BOMB_ARMED`.
The aiming dot of a live warhead used to replace the crosshairs element's
glyphs, so it existed only if the player had the crosshairs on and
vanished with the OSD disable switch. Now Betaflight (patch 0016) hides the
crosshairs and the artificial horizon while it is live, and libfpv draws
the dot (the font's `0x09`) on the crosshairs' default centre, row 7
column 14, over the composed grid: always there, OSD disabled or not. With
`FPV_KAMIKAZE_NO_OSD` neither is done (the game draws its own).
At first libfpv wrote the text into `frame.osd` over Betaflight's grid,
which put it above everything, the post-flight stats included, and fixed
on row 3. It now takes Betaflight's "Custom message 1" (`OSD_CUSTOM_MSG0`,
meant for text sent over MSPv2): Betaflight patch 0006 lets the host
supply that element's text (`bfb_osd_set_host_message`, set every step by
`Flight`), and SimITL patch 0010 adds `osd_custom_msg0_pos`..`3_pos` to
the CLI, which upstream lacks (the Configurator moves it over MSP), so the
overlay's OSD tab ("Bomb status") and scripts can place it too. Betaflight
then layers it like any element, as the pilot name became one after
patch 0003. The text is centred in a 10-character field so it stays put as
it changes, the field defaults to columns 0..9 of the bottom row, or
columns 10..19 of row 3 with a 3:2 camera's layout (it was there on every
camera until the default layout became the maintainer's own, D15), and libfpv shows it there once per EEPROM unless the player
already placed it (D61). Without a bomb the element's host text is "" every
step: the players' data folder is shared between games, so an EEPROM a
kamikaze game set up can show the element in a plain one, where it would
otherwise draw Betaflight's own message.
Blinking is 1 Hz because Betaflight redraws the simulated OSD only every
~0.3 s. After the blast libfpv blanks the grid itself. Both can be
turned off (`FPV_KAMIKAZE_NO_OSD`) for games that draw their own, and
since Betaflight's `osd_revision` cannot see the blanked grid, libfpv
counts revisions of the composed grid instead.

**Payload.** The warhead is real weight. Its mass is added to the quad's
in SimITL, its inertia is added as a point mass `drop` below the centre
(parallel axis) plus its own solid sphere, and it adds a collision sphere.
The default is the preset's `"payload": {"mass", "drop"}`, or else 60 % of
the quad's own mass strapped under the frame, flush with the landing
points; a sphere hanging below them made the drone balance on it and tip
over (ANGLE). The centre of mass does not move, because SimITL has no
offset for it. Changing the payload patches SimITL's live `stateInit`
instead of re-initialising the physics, so it can change in flight.
`fpv_kamikaze_config` and the overlay (F8 > Fly at first, F8 > Kamikaze
since D29) edit the same values (payload, arming delay, fuse threshold,
ending, OSD), saved in `settings.json`. The
ending duration (3 s by default; 1 s was too short to see the blast) is
only a number libfpv stores for the game: the game times its own
cutscene or static, so it can still pick any ending, and the player tunes
one slider for every game. D29 turned it into three options.

Tests: `kamikaze_*` in `fpv_tests` (they pass the flag; the other
tests run without it, and with `LIBFPV_TEST_KAMIKAZE=1` a second time with
it but without the bomb installed, since they check a bare quad
and Betaflight's own OSD), the wizard test with both switches (their own
setup since D29),
and `fpv_standalone --kamikaze-demo`, which flies a scripted strike in the
real app and exits 1 if any rule fails.

### D29. The ending: view, duration, then (and the Kamikaze tab)

Games first offered two endings of their own, "arcade" (a cutscene, then
respawn) and "signal lost" (static until the pilot acts), with libfpv's
`ending_duration` as the only shared setting, and gtasa-fpv put a button
for the choice in F8 > Fly. Every game then had its own words and
defaults for the same thing. The ending is now three player options in
`fpv_kamikaze_config`: the **view** (`SIGNAL_LOST` or `CUTSCENE`), its
**duration** (0..30 s, 0 = no view before Respawn or Recall) and **then**
(`RESPAWN`, `RECALL` or `NOTHING`, which holds the view until the player
acts, also with 0 s). The player's own respawn, recall and "Move <pilot>
here" work at once during the view and replace "then": waiting out a
timer to take the next drone felt broken.

libfpv still only stores the choice; the game times the ending with its
own clock, so it pauses with the game and libfpv needs no ending state.
Not every game can do every ending (the standalone example has no pilot
to recall to), so `fpv_kamikaze_set_ending_support` declares the masks
and the game's defaults. A saved choice the game can't do reads back as
its default but is kept in `settings.json`, so it never overwrites the
player's choice; a supported saved choice always wins. A player who never
chose has nothing saved (`kamikazeEndingView`/`Then` absent, by name when
present), so each game's own default applies. Signal lost and Nothing need
nothing from the game and are always allowed. The new fields come after
`ending_duration`, so an older host (a smaller `struct_size`) keeps the
player's choice, as with the duration.

All kamikaze settings moved from F8 > Fly to a "Kamikaze" tab (shown
only in kamikaze games). The bomb switches left the main radio setup:
it asked for them only with the bomb installed, so a player who set up
the radio first and installed the bomb later had to redo the whole radio.
The tab has its own setup for AUX7 and AUX8 on a radio that is set up
already (`RadioWizard::startBombSwitches`). It avoids the positions the
other switches use and merges only those two channels into
`radio_mappings.json`. A new full setup keeps the bomb switches unless
their axis position or button is now taken (`mergeBombSwitches`).

Tests: `kamikaze_ending` in `fpv_tests` (defaults, old `struct_size`,
range checks, `settings.json` across a restart, support masks and
fallback), the bomb switches' setup and merge in `fpv_wizard_tests`, and
`fpv_standalone --kamikaze-demo`, which after the strike checks no view,
a held view, an early respawn cancelling the timer and 0 s with Nothing.

### D51. Cheats in strike games; bomb switches in the general radio setup

**Decision.** In kamikaze games, cheats off also removes the ending's
cutscene view (read as signal lost). The ending's respawn stays: the blast
spent the drone, so the one that follows is new, not repaired (changed
2026-12-08 at the maintainer's request; it was taken away at first, read as
recall or nothing).
`FPV_CHEATS_BOMB_ALWAYS` locks the warhead on while cheats are off. A game
can call `fpv_kamikaze_set_bomb_switch_setup(1)`: the full radio setup then
asks for AUX7/AUX8 after the flight switches, and a radio mapped without
them shows as needing setup (Fly tab prompt, `FPV_OVERLAY_NOTICE_BOMB_SWITCHES`
hint). Either the bomb switch setup or the full setup finishes it.

**Why.** In a game whose drones are all strike drones, a player who set up
the radio in another game would otherwise fly with no way to arm the
warhead, and only find out over the target.

**Reversing it.** Don't pass the flag or make the call.

### D61. Kamikaze is an init flag, not a build

**Decision.** Since 1.13.0 every libfpv contains the kamikaze feature,
hidden and off. A game turns it on with `FPV_INIT_KAMIKAZE`, and the tab
that promotes a Kamikaze version with `FPV_INIT_KAMIKAZE_PROMOTE`. The
CMake options `LIBFPV_KAMIKAZE` and `LIBFPV_KAMIKAZE_PROMOTE` do nothing but
warn, and the runtime no longer has a `-k` server.

**Why.** A second build meant a second DLL, a second server in the runtime,
a second CI configuration and a second `fpv_frame` layout. A game compiled
for one kind and loaded with the other misread every field after
`channels`, with no error. The code costs about 90 KB.

**The frame.** `fpv_frame.channels` stays at 10 (AUX6), byte for byte the
plain builds' frame, so existing plain games keep working and the version is
a minor one with the same `LIBFPV_ABI_VERSION`. Inside, `kChannelCount` is
always 12. The bomb switches are in `fpv_kamikaze_state`.

**Old kamikaze games** must not run on it with their longer frame:

- `fpv_kamikaze_poll_detonation` is now `fpv_kamikaze_next_detonation`,
  with no alias. The check INTEGRATION.md had games make looked for the old
  name, so an old kamikaze game refuses the new DLL, and an old plain game,
  which refused DLLs that had it, accepts it.
- `fpv_drone_tick` and `fpv_replay_sample` refuse the old kamikaze frames'
  sizes (4632, 4872, 4888, 6208). 1.10.0's was 6200 bytes, the size of the
  plain frame since 1.11.0, so that one can't be told apart. A
  `static_assert` keeps a grown `fpv_frame` off the refused sizes.

**Off means off** (`Lib::kamikaze`):

- The input holds AUX7 and AUX8 low, whatever is mapped, pressed or sent.
- `kamikazeInstalledOnCurrent()` is false, so `applyKamikazeSettings` takes
  the bomb off at init. That matters when a process terminates with it and
  starts again without: `Flight` outlives both.
- The settings and the radio's bomb switches are still loaded and saved, as
  the data folder is shared with kamikaze games. A radio setup in a plain
  game may use their switches for something else.

**The OSD element.** An EEPROM may be made by a plain game and flown later
in a kamikaze one, so showing the "Bomb status" element can't be a step of
the upgrade chain (it was `bomb-osd-4`, whose name stays in the list for
the EEPROMs marked with it). `SimServer::ensureBombOsd` shows it the first
time a game with the flag flies the EEPROM, and notes that in
`<eeprom>.bomb-osd`, so a player who hides it later keeps it hidden. A
plain game's `defaults` or diff import hides it and removes the note. An
EEPROM from an older kamikaze build has no note: if its player had hidden
the element, it shows once more.

Tests: `no_kamikaze` in `fpv_tests` goes plain, kamikaze, plain and
kamikaze again on one data folder.

**Reversing it.** Put the code behind a CMake option again, but keep the
one frame layout.

### D60. Time on sticks: armed time, counted by libfpv across games

F8 > About shows how long the player has flown with the drone armed, in
this game and across every libfpv game, with the other games in a list.
libfpv counts it itself, so every game shows it without a change to its
integration.

- **What counts:** the live drone armed, on the simulation's clock (as
  Betaflight's armed OSD timer, the default timer 2): a pause stops it, a
  replay doesn't count, a jump of the clock (a new simulation) of a second
  or more is left out.
- **Where:** `time_on_sticks.json` in the shared data folder
  (`fpv_shared_data_dir`: `LIBFPV_DATA_DIR`, else `<user config>/libfpv`),
  whatever `data_dir` the game passed, so games with their own folders
  still add to one total; a browser, which has no shared folder, keeps it
  in the game's own. Each game is an entry under its `host_name` (else
  `host_title`, else `libfpv`) with its title and seconds.
- **Saving:** when the drone disarms (or goes), every 30 s of flight and at
  `fpv_global_terminate`. Each save reads the file again and adds only
  the time not yet saved, so two games running at once both keep their
  time; a game killed mid-flight loses at most 30 s. A file that isn't
  readable JSON is moved aside as `time_on_sticks.broken.json`, not
  overwritten.
- `fpv_tests` sets `LIBFPV_DATA_DIR` to its own folder, so test flights
  never reach the player's file.

### D63. Air65 II trained on whole outdoor sessions

D38 calibrated the Air65 II on indoor blackbox logs alone. Two outdoor
sessions (2026-12-26 and -27: 13 flights, 10.5 minutes of blackbox, goggle
DVR, the pilot's audio on the second day) were synced (`docs/SESSIONS.md`)
and every log of every battery replayed whole in libfpv
(`tools/sessions/training`, "Physics training" in `docs/SESSIONS.md`).

**The replay.** A harness flies the logged sticks (rcCommand turned back
into channels) through the public API, the quad's own tune being the
preset's. Lava FPV's method, adapted to a quad with no GPS: wherever the
real quad rests, the simulated one is put down in the same attitude; once
a second in calm flight its attitude is set to the real one (the gyro
integrated from each rest) and it keeps its own velocity. With no ground in
the way, its height where the real quad lands is the whole hop's error in
vertical force.

**What the shipped preset did.** On the same sticks its motors spun 12-22 %
faster than the real ones, its pack read 0.12-0.39 V high and drew 1-2 A
more, and it was 60-250 m above the spot where the real quad landed. Most
of it was the battery: fed the measured voltage, the old motor model was
only 2 % fast (offline fit below).

**What changed** (each fitted to every sample of every flight; the
defective pack of the 27th, which browned out, only where its measured
voltage is the input):

* Pack (LAVA II 1S): a battery preset can now carry its own open-circuit
  curve, `"voltageCurve": [[share used, volts per cell], ...]` (SimITL
  `0034`; SimITL's one generic curve sits 0.2 V over this pack all the way
  down). 57 mOhm (was 45). Starts at its curve's full point
  (`batCapacityCharged` = capacity). Voltage error over six whole
  discharges: 0.04 V RMS (was 0.24 V, all of it bias).
* Motor (0702): 26900 kV, 0.41 Ohm, 0.135 A (was 25000, 0.226, 0.25),
  with prop torque factor 0.00493 and rotor inertia 1.31e-8 kg m² (were
  0.0065 and 2.2e-8). Pack current error 0.9 A RMS, no bias (was 1.7 A,
  +0.6 A).
* Electronics: 3.9 W (was 2): the logs draw 0.55-0.9 A disarmed, more with
  the VTX at 100 mW.
* Prop thrust: unchanged here, raised later with the drag (below). With the
  above, the replays' hops balance to 0.04 % of the weight (7 hops, 6-100 s
  each).
* Inertia: unchanged (D38's flip fit). A torque-against-angular-acceleration
  fit over outdoor flight is too noisy (r 0.2-0.4), and scaling the
  inertia 0.5-2x moves the replays' rate tracking by under 1 deg/s.
* SimITL `0034` also caps the electronics' current at 2.5 V a cell: an
  emptied pack (the old preset, replaying the 27th's longest battery) drew
  90 A through `electronicsPower / volts`.

**After.** rpm within 1-3.5 % of the real motors on every battery (RMS
about 10 %, mostly the real quad's unequal motors: fitted free, this
quad's four differ by -14 % to +15 % in effective kV), voltage within
0.03 V, current within 0.2 A, and the landings within 7-22 m of the
ground over hops of up to 100 s.

**Not identifiable from these data.** The frame drag and the wind: only
the distance from the pilot is known (from the audio), the replay's
heading drifts from the real one, and a fitted wind made the distance
match worse. A position reference (GPS, or DVR frames matched to the
mapped field) is the next step.

**Checked against a real path (2026-12-28).** One battery of the 27th was
placed around the pilot's car to a few centimetres (`docs/SESSIONS.md`,
"Points on the car") and replayed Lava's way, everything reset each second.
26 of 33 binned metrics are within 10 %.

**Drag, thrust and torque from four batteries (2026-12-28).** Three more
batteries placed the same way, fitted together, one wind per battery, moments
where the car's outline didn't fit the picture left out (`car_outline.py`):
`frameDragConstant` 0.67 (was 1.2), `rotorDragFactor` 0.62 (1.0),
`propThrustFactor.z` 0.167 (0.1506), `propTorqueFactor` 0.00507 (0.00493).
On each battery left out of its own fit, the median drift after 1 s goes from
0.55 to 0.51 m, 0.49 to 0.38, 0.75 to 0.49 and 1.02 to 0.51, and the worst
tenth shrinks on all four. Bins within 10 %: 28 of 32 before and after. Better:
sideways acceleration at 35-60 degrees of tilt (-14 to -4 %); worse: at 5-15
(+5 to +27 %, under 0.1 m/s2) and 15-25 (+3 to +15 %). Refitted after the pilot reviewed the outlines, the four values
move less than their spread between batteries. The
accelerometer still feels less sideways drag than this (-0.62 against
-0.93 m/s2 per m/s; -1.33 before). The whole-flight hops above still balance
(0.15 % of the weight), with rpm within 2.5 % on every healthy pack. They
balance as well with the old thrust and the new drag (-0.1 %), so the thrust
rests on the four placed batteries. One quad on one December day.

The D63 presets, before these four values, reach just under 20 km/h 0.25 s into a punch and fly hard for
96 s, under the tests' old limits (20 km/h, 110 s). The logs side with the
presets, but a cold December pack sags more than a warm one, so the
maintainer had `flight_realism` and `battery_endurance` accept both: from
18 km/h, and 90 to 165 s.

### D64. A camera's real lens, measured

The generic fisheye (a 100 degree vertical field and the slider's 0.5)
drew a direction 21 px RMS away from where the Air65 II's real camera puts
it, in a 720 x 480 picture. The C03's lens is now in its preset, measured on
a pilot's goggle DVR: 416 points and about 9500 edges of a car of known
shape in 27 frames, solved with every frame's pose (`docs/SESSIONS.md`).
The angle from the axis is `r (1 - 0.176 r^2 + 0.0501 r^4)`, r in units of
0.408 picture widths: 119 x 89.5 degrees, 148 corner to corner (the maker's
"160" is the bare lens). Solved on either half of the frames, the fields
agree within 2 degrees. The picture is 1.40:1, not 4:3.

* **Same post-process.** `"lens": {renderFovYDeg, k1, k2}` in the camera's
  JSON are the two coefficients every game already draws. A third would need
  every game rebuilt.
* **An even bend before pixel error.** The first fit to the measured curve
  (k1 -0.397, k2 1.296; 4 px RMS off it) bent lines inwards in the middle and
  outwards from about 40 % of the radius (a "moustache" lens), and the pilot
  saw the bending start at one place. The closest fit with neither
  coefficient below 0 (0, 1.001; 5 px) still kept the middle flat. The preset
  draws a lens that bends evenly from the centre instead: an angle `a` lands
  at `tan(0.623 a) / 0.623`, in units of 0.411 picture widths, which is k1
  0.356, k2 0.351. Solved on the same frames, that lens misses the edges by
  0.81 px (median) against the measured curve's 0.68.
* **What it costs.** 16 px RMS off the measured curve, up to 12 px inside
  90 % of the radius and 57 px in the very corners, where next to nothing was
  measured. It shows 119 x 91 degrees, 138 corner to corner instead of 148.
  `real_lens` holds the signs and the error inside 90 %.
* **On by default, only with "Camera resolution and aspect".** The centre
  is magnified 1.7 times, which a 720 x 480 raster hides and a sharp
  full-screen picture wouldn't. Without the video feed, with that option or
  "Real camera lens" off, or for a camera nobody measured, the generic
  lens stays. `fpv_camera_set_fov` turns the real lens off, 0 back on.
* The real optical axis sits 2.6 % right of the picture's centre and 1.5 %
  above it: this one camera's assembly, so it's left out.
* `CameraSettings` crosses the wire: protocol version 8.

### D65. The PID profile for the pack's cells, and its repair

The Air65 II's tune has `auto_profile_cell_count = 1` on PID profile 0: when
Betaflight counts the battery's cells it goes to the profile made for them.
libfpv ran the new quad's Betaflight for a moment before giving it the new
battery, so it counted the previous quad's: after a 5-inch, Betaflight went to
profile 1, untouched defaults whose count of 0 means "stay", and never came
back. On a new install, picking the Air65 II was enough to fly it on default
PIDs, and it was saved.

* `SimServer::activateEepromFor` applies the preset before
  `warmUpBetaflight()`.
* **Repair, once per EEPROM** (`pid-profile-7`, `pidProfileRepair`): if the
  selected profile has no setting of its own and the preset's profile for this
  cell count is still in the EEPROM, select that one. A profile the player
  changed anything in, or one without the preset's cell count, is left alone.
* The `pid_profile_cells` test covers both.

### D66. The whoops' sound, measured on a real Air65 II

The generic drone (D16) is a saw at the blades' beat with a little noise. The
Air65 II of 2026-12-27 was recorded by the pilot's phone, lying on the roof of
the car the flights went around, and its place against the phone is known to a
few centimetres (`docs/SESSIONS.md`), so the sound could be taken apart: each
order of each motor's shaft at its logged rpm, and the noise between them,
against rpm, distance and direction.

**What a whoop sounds like**, heard 1 m away (levels against each other):

- *Mostly hiss.* From 2 to 15 kHz the noise has more power than the blades'
  beat at hover. Matched at the blades' beat, the generic sound had 6 to 25 dB
  too little of it. It isn't chopped by the blades: its envelope has no line at
  their beat.
- *The blades' beat* (order 3): amplitude ~ rpm^2, the same in every direction.
- *Once a turn* (order 1), an unbalanced prop: ~ rpm^3.8, hidden at hover, as
  loud as the blades' beat on a punch. The generic sound had none.
- *Order 6* is mostly a dipole: about 7 dB quieter edge-on than from above or below.
  It is both the blades' second harmonic and the motor's electrical tone
  (12 poles, 6 pairs), which this recording can't tell apart. The rest, orders
  2, 4, 5 and 7 to 9, is 10 dB or more under the beat at hover.
- *Nothing measurable above order 9*, where the generic sound has harmonics up
  to 18.

**The model** (`MotorSound`, `src/shared/config/motor_sound.h`; `"sound"` in
the propeller JSON, `assets/presets/README.md`): up to 12 tones, each with its
order, level, power of the rpm and axial share (cos^2 of the angle from the
rotors' axis), and up to 6 bands of independent noise. Beyond twice the
reference rpm everything follows rpm^2: the steep tones were only measured up
to there. The ear's angle is `Hearing::axis`; onboard, between the motors, it
is the mean over all directions. Distance, air, walls, ground and ears stay
D31's. It costs no more CPU than the generic sound.

**How well it fits.** The synth itself played the logged flights and was
measured like the recording. On the four flights it wasn't tuned on:

- The blades' beat is within 1 dB at every rpm where it can be heard.
- Order 6 is 3.4 to 4.5 dB too quiet under 35000 rpm and within 2.5 dB above.
- Of 30 noise cells from 2 to 9 kHz (6 bands, 5 rpm ranges) 25 are within
  3 dB, the worst 4.4 dB off. The generic sound, matched at the blades' beat,
  is 6 to 22 dB too quiet in them.
- Above 10 kHz it is quieter than the recording on purpose, mostly by 3 to
  8 dB (next).

**The highs were turned down.** The first fit followed the recording up to
15 kHz, where its noise rises by 5 dB from 8 kHz on, and the last band spilled
past 16 kHz, where the phone's AAC cuts and nothing was measured. By ear that
was a "shh" on top of the quad, worst up close. A phone's microphone resonates
up there, so the rise is most likely its own: the noise is now level from 8 to
12 kHz and falls from there. Under 9 kHz nothing changed.

**Which quads.** The Air65 II's propeller, and the Fluid75's with its reference
rpm scaled to the same blade tip speed (21000 for its 40 mm props): a guess,
nothing was recorded. A propeller without `"sound"` keeps the generic drone,
bit for bit. Both whoops keep the loudness they had at hover (A-weighted).

**Recordings** carry the sound with the flight's audio parameters, so a replay
sounds the same with other presets installed. Older ones play the generic
drone they were flown with.

**Not from the data:**

- *Under 2 kHz the noise is an upper bound:* wind and voices cover it there.
- *The phone's microphone* has an unknown response: that the rise above
  10 kHz is its own, and how the noise falls above 12 kHz, are assumptions.
- *The level's slow wander* (4 dB, over about half a second) is left out: it
  can't be told from the errors of the path and of the roof's shadow.
- *Current at a given rpm* changes the noise above 2 kHz by at most 0.4 dB per
  dB, and is left out.
- *The sound onboard* was never recorded: it is the same source, undirected.

### D67. "Keep the pilot in range": a virtual pilot

Players who want the video noise and the RC link simulated, but also to fly
farther than both reach, had to turn them off. F8 > Fly > "Keep the pilot in
range" (`Settings::keepPilotInRange`, off by default, not in effect while
cheats are off) moves the links' other end instead (`Lib::linkPilot`,
`updateLinkPilot` in `frame.cpp`).

**One setting for every quad, in the Fly tab.** It is how the player wants to
fly, not a property of a quad. The other simulation options that every quad
shares (battery, damage, the RC link) moved there from the Drone tab for the
same reason: that tab keeps what belongs to the quad.

**Two pilots.** The virtual one is the other end of the video and RC links and
the OSD's home. The real one (`Lib::pilotPos`) stays for everything else: the
LOS camera, hearing, replays, the game. The OSD's home distance is the sign
that the option is on. GPS Rescue shares that home and flies to the virtual
pilot: accepted, since who practises it flies without this option.

**Leaving.** When a link is lost, at most once a second:

- *Video:* the lost signal hint's condition, without its timer.
- *RC:* 0.2 s without a packet. The hint waits for Betaflight's failsafe, which
  has disarmed the quad by then (1.5 s, DROP, by default). The server then
  runs the respawn's grace (`Server::recoverRcLink`): the link is up at once
  and Betaflight stays armed. A short RXLOSS on the OSD is expected.

The virtual pilot stands on the ground under the drone, at most 50 m below it:
right overhead both ends' antennas are weak, and a 25 mW VTX can lose its
picture from about 200 m up. With no ground found it is 50 m too. The goggles
are never above the drone, where a low ceiling could be in between.

**Coming back.** Once a second the real pilot's link budget is computed from
the same formulas as the live one (`videoRxPowerDbm`, `rcPathGainDb`), with one
ray for obstacles, and one back for their depth if it hits. There is never a
second video feed or packet simulation: the feed is far too expensive. Every
simulated link needs 10 dB to spare twice in a row, so the pilot doesn't jump
back and forth at the edge of the range.

**Home.** `applyHome` alone sends it to the server: the virtual pilot's, else
the game's, else Betaflight's own. Betaflight only takes its own when it arms,
so until the quad disarms the arming point is sent in its place.

### D68. Flight profiles

A player who flies two ways in one session (HD with nothing simulated, then
analog with everything on) had to change the drone and five settings in three
tabs. F8 > Fly > "Flight profile" switches them together. Always the full name:
Betaflight has PID and rate profiles, and a preset is a drone.

**What one holds** (`FlightSettings`, the base of `Settings`): the drone,
battery, damage, the RC link, "Keep the pilot in range", wind, video noise and
resolution, the FPV camera and the sound. Not what is saved per quad already
(rates, tune, OSD, gravity feel), nor the player's equipment (radio, keys),
nor cheats, which are the game's rule, nor "Disable collisions", which every
start resets.

**Live, not snapshots.** The active profile is the current settings, so every
change stays in it. Saved snapshots would need a "modified" state, a Save
button and an answer for forgotten changes.

**In settings.json** the active profile's values stay at the top level, where
older versions read them; `flightProfiles` holds the others. An older version
that saves its settings drops that list.

**Switching** needs no more than the overlay already did: `selectPreset` for
another drone (so not while armed), `applySimOptions` for the rest. The same
drone's profiles switch in flight. Betaflight's copy of the camera angle waits
for the disarm. With cheats off and a drone out it is locked, like the drone.

**Shortcuts** are controls of libfpv's own, as "Save flight" is, one for each
profile once there are two (`kFlightProfileControl`, named by the profile's id
so a rename keeps them). They are `Hold` controls: an instant one also fires
when its switch is flipped back, and two profiles on one switch would both
fire. "Set up game controls" leaves them out, so it doesn't get longer.

### D69. The radio's arm switch is filtered for 30 ms

On 2026-12-30 one flight disarmed twice in the air by itself. Betaflight's
blackbox gave the arm switch as the reason, while the recording had the arm
channel on in the frames right before and after, and the sticks never
stopped: AUX1 alone was off for less than a frame, most likely a single USB
report (that radio sends one every 8 ms). Betaflight wants 4 packets in a
row to disarm, but at 500 Hz they are all read from the same report.

So a change of AUX1 on a mapped radio counts once it has held for
`kControlDebounce` (30 ms), as the game controls' switches already did
(`ArmFilter`, `src/client/input/input.h`). Both ways: a spike can't arm a quad
on the ground either. Real arming and disarming come 30 ms later.

- **The clock itself**, not the wall time the runner gives each step: catching
  up after a hitch, many steps run at once on one reading, each with the
  later time it stands for, and would use the 30 ms up.
- **Only the arm switch.** A glitch of a mode switch lasts as long as the
  glitch; a disarm in the air is a crash. A game's own channels, the gamepad
  and the keyboard are not filtered, and an unplugged radio is a failsafe
  at once.
- **Logged**: every ignored change (at most one line a second) with its raw
  values, since the glitch itself is the radio's to fix.

### D70. The analog OSD and grain, measured field by field on a DVR

The OSD under the analog effects looked blocky and jumped up and down every
field; on the quads with 16 rows its text couldn't be read on a paused
picture. The DVRs of 2026-12-26 and 27 (Air65 II, Cobra X V4, 720 × 480, a
field a frame) were compared with the renderer drawing the same text over the
same picture (`tools/sessions/video`, `docs/SESSIONS.md`):

| | DVR | before | now |
|---|---|---|---|
| OSD's movement between fields | 0.00 px | 1.58 px | 0.00 px |
| glyphs' luma against the DVR (VID00033) | | 53.5 levels | 11.4 |
| the same on VID00031, not used for the fit, at its own column offset | | 26.0 | 17.9 |
| hue's signs over 4 fields | + − − + | + − + − | + − − + |
| grain's correlation at 1, 2, 3 samples, good signal | .35 .12 .17 | .65 .16 0 | .27 .08 .26 |
| the same near the signal's loss | −.32 −.38 .39 | | −.38 −.30 .38 |

- **The OSD holds still.** The chip writes the same glyph lines into both
  fields, so only the camera's picture alternates (by a frame line). libfpv
  looked the OSD up at each field's own frame line and bobbed the field on
  top. Now the glyphs' place doesn't depend on the field, and nothing is
  bobbed: the picture's alternation comes from the sensor's lines alone.
- **Soft, not crisp.** The luma goes through a 9-tap filter along the line
  fitted to known glyphs, with the faint ringing right of each edge, and
  field lines are interpolated onto the frame's rows. The scaler is plain
  bilinear on analog; digital keeps the sharp one.
- **Colour from a comb, not a notch.** The decoder takes the difference
  between neighbouring lines for colour, since the subcarrier turns half a
  cycle a line. So an upright stroke stays white, and a diagonal, a serif or a
  stroke's end is coloured. That explains 63 to 70 % of the DVR's false colour,
  the notch model none of it. The hue follows the subcarrier: 4 fields on NTSC,
  8 on PAL, with a slow turn of 0.009 a field.
- **Where it is worked out.** All of this depends only on the glyphs, so
  `docs/renderers/fpv_video_osd.h` (plain C, shared by the four renderers)
  bakes it into a texture when the OSD changes, only for the rows that did.
  The shaders got smaller.
- **Grain, by strength.** Near the FM threshold it was about four times too
  weak, and as strong in colour as in luma (the comb leaves about
  0.3 of it in the colour, in soft blotches a dozen samples by a few lines). Its texture first came out as wavy vertical
  lines at every strength: the correlation along a row and down a column
  matched, but only the weakest signal's texture had been measured, and a
  codec's unevenness doesn't show in a correlation. 177 flat, still patches of all
  the clips, sorted by strength, gave: on a good signal (about 1 level) broad,
  irregular blotches with no period; in between, short dashes in patches with
  calm around them (kurtosis 8, against 3 for even noise); near the signal's
  loss the dense vertical streaks, a third of a cycle a sample. The shaders
  move between the three with the line's grain (`weak`, `dense`, `cut`,
  `patchy`).

  In the last few dB the DVR's noise climbs to about 37 levels while the
  picture and its colour still hold (VID00031 at 346 s, VID00035 at 46 s),
  dense everywhere. libfpv stayed near 16 there, then burst into saturated
  colour speckle no DVR shows. The grain now starts climbing at 14 dB CNR
  (it was 9) and stops at 0.32 until the snow takes over, and the speckle is
  gone. Dark ground looks calmer only because black clips; the same happens
  in the shader by itself.

  The antenna switch also used to flash its whole line brighter or darker,
  an even line across the picture in about half the weak fields. The
  strongest full-width line events of the DVR's noisy moments were looked
  at one by one (horizons, a dropout, a band of clicks, snow), and none was
  such a line, so the flash is gone and only the sideways kick is left.
- **16 rows on NTSC** (the Freestyler 5" and others) can't exist on a real
  chip: 288 glyph lines in 240. We kept them, squeezed as before, but drawn
  over the frame's 480 rows, so every glyph line shows in every field.
  Switching these quads to PAL or to 13 rows was the alternative; it would
  have changed the camera or everybody's OSD layouts.

What is not modelled: the chip's column 0 wanders between 8 and 9 samples
into the line, even within a clip (libfpv uses 8); the DVR's own compression;
some of the false colour over even areas (5.5 levels against 10.1). PAL's
colour is from theory: there is no PAL DVR to compare.

### D71. A dead battery takes the whole quad down

The Air65's VTX used to reset for 0.4 to 1 s whenever its cell sagged under
2.9 V, with Betaflight flying on, and no other quad ever lost power, even at
0 V. Real quads do neither: the video holds until the pack can't feed the
board, then the flight controller goes with it. The per-VTX `minCellVoltage`
is gone (old preset files that have it still load).

Now every quad has one power state (`Flight::updatePower`), from the loaded
voltage of the whole pack:

| | Off, under (for 20 ms) | On again, over (for 0.3 s) |
|---|---|---|
| 1S | 1.8 V | 2.4 V |
| 2S and up | 4.5 V | 5.5 V |

- **Where the numbers come from.** They are estimates; no measured cutoff of
  a whole board was found. ST's datasheets put the lowest reset level at
  1.64 V falling on an STM32G473 and 1.68 V on an STM32F405, to which the
  3.3 V regulator adds a little. BetaFPV rates a similar Matrix 1S board's
  5 V supply down to 2.85 V, which is its rated limit, not where it dies.
  Boards for 2S and up step the pack down to 5 V, so it is the pack's total
  that counts, not volts a cell.
- **Off:** Betaflight's scheduler doesn't run and its clock stands still
  (SimITL patch 0035), the motors get no drive, and there is no video, OSD,
  beeper, receiver or electronics' draw. The physics goes on.
- **On again** is not random: without the load the pack's voltage comes back,
  or it doesn't. A pack that died on a punch usually boots again, a flat one
  stays dead. Betaflight boots in real time, disarmed. Its variables survive
  the in-process reboot, the armed flag too, so it is disarmed when the power
  goes, and `NOT_DISARMED` is set after the boot: the arm switch has to be
  cycled. Settings not saved yet are saved first, unlike on a real quad.
- **A fresh pack** (Repair, a respawn, another quad) boots at once, with the
  usual warm-up, so it can arm right away.
- **A parked simulation** (no drone) always has power, for the Configurator.
- The overlay's "Battery empty?" hint covers it, not the lost signal one, and
  "Keep the pilot in range" leaves it alone.
