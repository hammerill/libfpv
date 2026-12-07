# libfpv on the PS Vita

A game whose source code is available, and that runs on the PS Vita as
homebrew, can fly libfpv's drone there: libfpv is compiled with
[VitaSDK](https://vitasdk.org) into a static library the game links into
its executable, as for the web ([WEB.md](WEB.md)). The flight controller,
physics, OSD, sound, overlay and saved settings are the desktop ones.

This guide is for the developer of such a port: what libfpv does
differently there and why. The steps of an integration are in
[INTEGRATION.md](INTEGRATION.md#ps-vita-homebrew-games). The references
are `examples/vita/bench.c`, a headless benchmark packaged as a VPK, and
sm64ex-fpv's `vita` port (a GL ES 2 game under vitaGL).

## Building

VitaSDK with its `vitaGL` package (for the benchmark's dialogs):

```sh
export VITASDK=/usr/local/vitasdk PATH=$VITASDK/bin:$PATH
cmake -S . -B build/vita -DCMAKE_TOOLCHAIN_FILE=$VITASDK/share/vita.toolchain.cmake
cmake --build build/vita -j
```

This makes `build/vita/libfpv.a`, one object holding libfpv and the
flight controller (its other symbols made local, so the game's own never
meet Betaflight's), and `build/vita/examples/fpv_vita_bench.vpk`. The tests
are not built: they run on the host (`tools/run-tests.sh`), and a Vita
build changes nothing they check but the loop rate below
(`-DLIBFPV_SIM_LOOP_HZ=4000` runs them at 4 kHz on a desktop).

The game links `libfpv.a` before the libraries it calls, with a C++ link
(libfpv is C++), and pthread as a whole archive:

```make
LDFLAGS := path/to/libfpv.a $(LDFLAGS) -lSceCtrl_stub -lSceKernelThreadMgr_stub \
           -Wl,--whole-archive -lpthread -Wl,--no-whole-archive
```

libstdc++ refers to `pthread_cond_wait`, `pthread_once` and other pthread
functions only weakly, so a plain `-lpthread` leaves them at address 0 and
libfpv's simulation thread crashes on its first wait. Link pthread once:
a second, plain `-lpthread` in the same link gives duplicate definitions.
`arm-vita-eabi-nm game.elf | grep " w "` should list only toolchain hooks
(`_ITM_*`, `__register_frame_info`, `__cxa_pure_virtual` and the like).

Betaflight's parameter groups stay in their own sections (`pg_registry`,
`pg_resetdata`); GNU ld gives the game's executable their start and end
symbols, and they land in the read-only segment `vita-elf-create` expects.
Nothing in the game's link has to name them.

`vita-elf-create` puts its import and export tables (a few KiB) right
after the code, and the linker script starts the data at the next 64 KiB
boundary: whether they fit depends on the code's size, and a game that
grows by a few bytes can stop packaging ("Cannot allocate ... bytes for
SCE data at end of segment 0; segment 1 overlaps"). VitaSDK's script
leaves room when asked; the game links with
`-Wl,--defsym=__sce_headroom=0x4000`, as libfpv's bench does.

## What differs from a desktop build

| | Desktop | PS Vita |
|---|---|---|
| Code | `libfpv.so`/`.dll`/`.dylib` | `libfpv.a`, linked statically |
| Simulation | own 1 kHz thread | own 1 kHz thread, on application core 1 with a 1 MB stack, at high priority (72) |
| Inner loop (gyro, PID, physics) | 8 kHz | 4 kHz (`LIBFPV_SIM_LOOP_HZ`) |
| Radios and gamepads | embedded SDL3 | the console's own sticks and buttons (SceCtrl), as one gamepad |
| Shared data folder | per-user config folder | `ux0:data/libfpv` |
| Betaflight Configurator | `ws://localhost:5761` | `ws://<console's IP>:5761`, opened from the overlay |
| Video feed (noise, resolution) | with `FPV_INIT_VIDEO_FEED` | not available |

### The CPU

The Vita has three application cores at 333 MHz (444 MHz once the game sets
it with `scePowerSetArmClockFrequency(444)`). On a desktop CPU one simulated
millisecond costs 17-25 µs with the 8 kHz inner loop; on a Cortex-A9 at
444 MHz an 8 kHz loop would take more than the whole core (scalar
floating point with libm calls, an IPC well under one). So Vita builds run
the inner loop at 4 kHz, the rate
of many real F4 flight controllers: the virtual gyro samples at 4 kHz too,
so Betaflight's looptime, filters and PID gains match the rate it runs at
(changing only the simulation's rate would detune them). Expect the same
flight with a little less high-frequency detail; compare a hover, flips
and prop wash with a desktop build when tuning.

Measured in a game at 444 MHz, per simulated millisecond of a flying
drone: Betaflight and the physics ~310 µs, ground effect and wind
10-70 µs (more near the ground), the rest ~50 µs, and contacts from
nothing in open air to a few hundred µs along walls and under a bridge
(DECISIONS D44: they were 2 ms before the collision world gathered
triangles once per step). That leaves the thread room on its core, but
not much: whatever else runs there, and a level with dense collision, eat
into it.

**Check that the simulation keeps real time.** When a step costs more
than the time it simulates, the thread falls behind, catches up at most
50 ms at once and drops the rest: the drone flies in slow motion, as if
into a strong wind, and the pilot feels it before anything shows. Log
how far `fpv_frame.sim_time` advances against wall time every few seconds
of flight, near geometry above all; anything under ~98 % is a step that
does not fit.

`fpv_vita_bench.vpk` flies an armed drone
over an 8192-triangle ground in 5 m/s of wind and times the simulation and
the motor sound at 333 and 444 MHz on one core. The results show in a
dialog and are saved to `ux0:data/libfpv-bench/results.txt`. The
simulation's share must stay well under one core: a step that overruns
makes the real-time loop fall behind (it catches up, then drifts).

### The sound

`fpv_audio_read` synthesises the motors in single precision, one sine and
cosine per motor and sample (the harmonics by recurrence), on every
platform. It is the game's audio callback's cost, on the game's core: read
at the rate the game mixes at (32 kHz is enough; 22.05 kHz halves it).

### Input

Without SDL, libfpv reads the console's controls itself (SceCtrl, port 0)
and lists them as one gamepad named "PS Vita" with the SDL gamepad layout:
the player sets up the sticks, the arm switch and the rest in the overlay,
as for any gamepad on a desktop. libfpv only peeks the controller, so the
game keeps reading it too. There is no USB radio on the handheld (its port
is device-only).

The overlay has no keyboard to open it (F8 by default): the game gives it a
gesture or a button (`fpv_overlay_set_open`) and forwards the front touch
screen as the mouse (`fpv_overlay_mouse_move`, `fpv_overlay_mouse_button`).
While `fpv_overlay_wants_text()` is non-zero a text field has the focus
(the Betaflight CLI above all): the game shows the system keyboard (SDL2's
`SDL_StartTextInput` opens the IME dialog) and types its text in with
`fpv_overlay_text`, then `FPV_KEY_ENTER` to submit a CLI line. Open the
keyboard on a tap (a press and release) while the field has the focus, and
not again for a moment after it closes: the field keeps the focus behind
the dialog.

The overlay knows the screen is touched: dragging a finger up or down
scrolls the window it is on, and the press it began with does not click
the button under it. Windows move only by their title bar, and sliders,
text fields and scrollbars keep their own drags. Pass the touch as button
0 with its position before the press, as SDL2's touch mouse does
(`SDL_HINT_VITA_TOUCH_MOUSE_DEVICE` "0" for the front screen).

### Rendering

The game renders its scene into a framebuffer object and gives libfpv's
lens that texture. Don't copy the back buffer into a texture with
`glCopyTexSubImage2D`: vitaGL does it as `glReadPixels` and an upload,
which stalls the CPU on the GPU every frame (the FPV view stuttered while
other cameras ran smoothly).

libfpv draws the OSD as one textured quad per glyph on the console (a
desktop build draws pixel runs) and keeps the mesh while nothing on
screen changes, and Betaflight redraws it at most every 0.4 s, as it did
on desktops before (D44). Draw `fpv_osd_draw_data`'s mesh as it comes.

There is no video feed: the analog noise, digital breakup and camera
resolution are more than the console's GPU can draw at a playable frame
rate, so libfpv ignores `FPV_INIT_VIDEO_FEED` (`fpv_frame.video_feed.flags`
stay 0) and the overlay says they are not on the PS Vita. Leave
`fpv_video_gl2.h` out of the build. The lens (`frame.camera`'s distortion)
is one texture read per pixel and stays; keep its shader to that, without
the noise of the [INTEGRATION.md](INTEGRATION.md) example. The overlay and
the OSD draw as on a desktop. Under vitaGL a GL ES 2 game's GLSL is
translated to Cg at run time, which needs the runtime shader compiler
(`ur0:data/external/libshacccg.suprx`), extracted once from the console
as for every vitaGL game.

## Betaflight Configurator

The console serves the Configurator over Wi-Fi, only while the player
wants it:

1. Connect the Vita to Wi-Fi, on the same network as the computer.
2. In the game, open libfpv's overlay, go to the **Configurator** tab and
   press **Open the port on the local network**. The tab shows the address
   to connect to, `ws://<console's IP>:5761`, and whether a Configurator
   is connected.
3. Connect Betaflight Configurator from the computer (below).
4. Press **Close the port** when done. `fpv_global_terminate` and quitting
   the game close it too, and it is never open at start: while it is open,
   anyone on the network can change the quad's setup.

The port is `configurator_port` (5761 by default). A game that passes
`FPV_INIT_NO_CONFIGURATOR` has no button.

### Connecting from a computer

Betaflight Configurator is a web app (app.betaflight.com; there is no
desktop app any more). It is an HTTPS page, and browsers let a secure page
open `ws://` connections only to its own computer (mixed content), never
to the console's address. So run a relay on the computer, from
`ws://localhost:5761` to the console, and connect the page to localhost.
[websocat](https://github.com/vi/websocat) is one (a single binary from its
releases page):

```sh
websocat -E -b ws-l:127.0.0.1:5761 ws://<console's IP>:5761
```

`-b` passes the binary frames through, and `-E` closes the console's side
whenever the Configurator's side closes. Without `-E` websocat warns that
serving several clients "is prone to socket leak": a Configurator tab that
goes away abruptly can leave a connection to the console open. The relay
keeps running between connections; stop it with Ctrl+C.

On Windows the relay can run in WSL: WSL 2 forwards `localhost` to Windows,
so the browser on Windows reaches it at `ws://localhost:5761`, and WSL
reaches the console on the local network.

Then in the Configurator: Options, enable "manual connection mode", choose
"Manual Selection" as the port, enter `ws://localhost:5761` and press
Connect.

Everything changed there is the same configuration as the overlay's tabs.
Keep the motor protocol on PWM and ARM on AUX1, as on a desktop.

### Troubleshooting

- **"Not connected to a network"** in the tab: the console's Wi-Fi is off
  or not connected yet.
- **The Configurator says "Failed to connect to the selected port"**:
  find out how far the connection gets. Run the relay with `-v`: it logs
  `Incoming TCP connection` for every attempt. With no such line the
  browser never opened the connection: allow the page to reach localhost
  (the site's permissions in the address bar, such as Chrome's "Local
  network access"), and look at the page's console (F12) for the reason.
  With the line there, the relay is reached and the console is next.
- **The relay cannot reach the console**: the computer must reach the
  console's address (same network, no client isolation on the Wi-Fi). A
  second Configurator takes the port over from the first; reconnect the
  one you want.
- **"MSP" in the arming flags** while connected is normal: Betaflight
  blocks arming while the Configurator is connected, as on a real quad.

### How it works

The server is libfpv's own (`src/server/core/serial_ws_lan.c`, the CMake
option `LIBFPV_CONFIGURATOR_ON_DEMAND`, on for the Vita; DECISIONS D44):
plain sockets and one thread off the simulation's core. MSP round trips
measured 7-12 ms median over Wi-Fi on a Vita (50-80 ms at worst),
directly and through the relay. Betaflight still answers the Configurator's
requests on the simulation thread, so check real time (see The CPU) with
the Configurator connected.

## Moving a configuration between a desktop and the Vita

Copy the libfpv folder from one to the other, ideally with the game closed
on the side it comes from, and every quad flies as it did there:

- desktop to Vita: `%APPDATA%\libfpv`, `~/Library/Application Support/libfpv`
  or `~/.config/libfpv` to `ux0:data/libfpv`;
- Vita to desktop: `ux0:data/libfpv` back to that folder, the same desktop
  or another one, even one that never ran libfpv.

Betaflight keeps each quad's settings in its EEPROM file as the parameter
groups lie in memory, and the Vita's compiler lays them out differently
(its enums take one byte, a desktop's four). A desktop EEPROM would be
misread on the Vita, its flight modes scrambled without any arming flag
saying so, and the other way round, so the Vita's EEPROMs have their own
name (`<quad>.vita.eeprom`): each side loads only its own. `settings.json`,
the radio mappings and the presets are text and copy as they are.

So both keep each quad's configuration as text too:
`eeprom/<quad>.diff.txt`, its `diff all` under a first line naming the
EEPROM layout of the side that wrote it. It is written when the quad is
left (another quad picked, the game closed) and, for every quad whose text
is older than its EEPROM, when libfpv starts. When a quad loads, the text
is imported, every line as it is, if:

- the other side wrote it and it changed since the last import here, or
- this side wrote it and the quad has no EEPROM here (a folder copied
  without them, e.g. from the Vita to a new desktop).

Copying a folder brings the changes made on the side it comes from; a quad
changed on both since the last copy takes the copied side's
configuration, and the other quads keep theirs. The last import is in
`<quad>.<eeprom>.source` (the hashes of the text and of the EEPROM after
it): delete it to import the text again. Resetting a quad in the overlay
deletes its text as well.

A real quad's `diff all` comes over the same way: save it as
`eeprom/<quad>.diff.txt` (`<quad>` is the preset's file name, e.g.
`freestyler-5`). libfpv imports it as Import & CLI does (hardware lines
left out, ARM moved to AUX1) the next time the quad is loaded.

## Limits

- The CPU leaves little to spare (see The CPU): heavy collision, or
  other work on the simulation's core, still slows the flight.
- No USB radios on the handheld. A PS TV's USB host port is untested.
