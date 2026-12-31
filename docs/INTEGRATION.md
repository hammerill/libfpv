# Integrating libfpv into a game

The full hook sequence is shown in `examples/standalone/main.cpp` (the
comment at the top lists every call in order). This file holds the details
that need more than a comment. For a game compiled to run in a web browser,
read [WEB.md](WEB.md) as well; for a PS Vita homebrew game, [PS Vita
homebrew games](#ps-vita-homebrew-games) below and [VITA.md](VITA.md). To release the mod or get it onto mod
repositories ("prepare for publishing on mod repos"), follow
[PUBLISHING.md](PUBLISHING.md).

## The checklist: what a complete integration has

The features below are described in their own sections, which is easy to
read past: an MW2 integration flew, crashed and was called nearly done
while its journal listed none of the analog noise, wind, stand-in, piloting
pose, bullets against the drone or layout-independent keys. **Copy this
list into the mod's journal (MODLOG.md or the like) at the start, and keep
every line in one of three states: done (verified in game), to do, or not
applicable with the reason.** Nothing on it is dropped silently, and a
status report covers all of it, not only what was worked on. "Every game"
means every game; "with a character" means the game has a player character
who stays in the world as the pilot.

Every game:
- **First, before anything else works: [the overlay owns all input while
  it is open](#the-overlay-owns-all-input-while-it-is-open).** No mouse
  look, click, wheel or key may reach the game while F8 is open. Check
  each channel in game with the overlay open, in a level and in the menus,
  not only the one that leaked last time.
- [Lens distortion](#lens-distortion) on the FPV view.
- [The video feed](#the-video-feed): pass `FPV_INIT_VIDEO_FEED` and draw
  `frame.video_feed` (analog noise, digital breakup, the camera's
  resolution and aspect, the OSD in the signal). Direct3D 9 games use
  `docs/renderers/fpv_video_d3d9.h`, Direct3D 11 ones `fpv_video_d3d11.h`,
  OpenGL ones `fpv_video_gl3.h`/`gl2.h`, included from libfpv's
  `docs/renderers`, not copied into the game.
  Cheats off forces both effects on, so a game with cheats that skips the
  feed has a lock that does nothing.
- [The HD OSD](#the-hd-osd): ask for `FPV_TEXTURE_OSD_FONT_HD` once and
  draw it with linear filtering, so an HD VTX's OSD comes in its font.
- [World collision](#world-collision-through-fpv_world_set_raycast_callback),
  checked with [Seeing the collision](#seeing-the-collision) (x-ray).
- **No "pixelation" in flight: the game's anti-aliasing and motion blur
  work on the drone's camera**
  ([Coordinates and the camera](#coordinates-and-the-camera)). With the
  video feed's effects off, compare thin detail (wires, rigging, foliage)
  in a still hover, in slow, uneven flight and turns and in fast acro turns, against
  the game's own camera turned at the same rates. Jagged edges, dotted
  wires and dithered foliage mean TAA or DLSS is resetting its history, or
  motion blur is missing (a script camera may start with none).
- [No game UI in FPV](#no-game-ui-in-fpv), every source of it (HUD,
  subtitles, hints, objectives, notifications), and the
  [OSD disable switch](#osd-disable-switch).
- [Wind](#wind): the weather (`fpv_wind_set`), the things that blow
  (helicopters, jets, fans: `fpv_wind_set_sources`) and explosions
  (`fpv_wind_add_blast`).
- [Damage](#damage): everything that looks like it could damage a prop
  does, including [the game's weapons](#the-games-weapons-against-the-drone)
  (bullets, explosions, fire).
- [The drone model](#the-drone-model) in the chase and LOS views (and on
  the ground when the drone is left behind), and **in every other picture
  the game draws of the world, in every view, FPV included**: mirrors,
  reflections, shadows, security cameras, screens.
- [Input](#input): keys on edges, focus only, a baseline first reading, and
  **letters by physical position (scancodes), not by the layout's label**.
- [Spawning](#spawning-flights-and-the-world-around-the-drone): skip the
  first frames, spawn in front of the character, and **have the ground at
  the new spot ready before the drone is placed**
  ([why and how](#the-ground-has-to-be-there-before-the-drone)), checked at
  8 fps.
- [Audio](#audio) and [sound effects for the game's reactions](#sound-effects-for-the-games-reactions)
  (launch, recall, refused, camera switch, impact bump). **The ear**
  (`fpv_audio_set_listener` every frame): the game camera in the pilot
  view; in the FPV and chase views the character, their head and the way
  they face, not a third-person camera, and not turned by an animation
  that watches the drone.
- [Game controls](#game-controls) for anything the pilot does besides flying.
- **The mod's texts say "a radio", not "your own radio"**: README, install
  guide, mod pages and in-game text ("fly it with a radio, gamepad or
  keyboard"). If the mod already has "your own radio", replace it.
- **[Replays play](#replays) in every view, whatever else the
  integration does with them.** A game that doesn't replay its own world
  (as the SM64 one does through `fpv_record_host_data`) still must draw
  the replayed drone and cameras: no filter of the game's own may drop a
  frame with `FPV_DRONE_REPLAY` set. Its `sim_time` is the recording's, so
  a "skip until the sim clock moves past the launch" check drops every
  frame of a flight recorded before the current launch, and the game shows
  the live drone instead. Verify in game: land, launch a new drone, then
  play the earlier flight in FPV, chase and LOS.
- [Replays](#replays): replay frames drawn as replays (the game's world
  held still, no game logic on them), the drone's view on screen when one
  starts, the drone drawn for the free camera with the mouse captured for
  it (`fpv_input_mouse_look`), the ghost (`frame.ghost`), and the game's
  own moving state and sound effects through `fpv_record_host_data`.
- [The About tab](#the-about-tab-host_title-host_name-host_build-host_url):
  `host_title` the full title (`libfpv for <game>`), `host_name` the
  **short name** (`gtavc-fpv`: it names the recordings folder),
  `host_build` filled in, and **`host_url` empty until the user gives the
  exact link** (never a guessed repository).
- **Split builds and bridge mods:
  [the player is told on screen when the runtime is missing](#tell-the-player-when-the-runtime-is-missing)**,
  how to install it and, with a bridge, how to start it. F7 or F8 that does
  nothing, or a line in a log, isn't enough. Verify in game without the
  runtime (or with the bridge closed).
- [Version info in the binaries](#version-info-in-the-binaries) and
  [the `libfpv` label](#label-the-mod-libfpv-inside-the-game).
- [Testing without a human](#testing-without-a-human), with the scripted
  test's cleanup timeout.
- [A deploy script](#the-deploy-script) that builds what it deploys,
  checks libfpv's kind and version, replaces the files the running game
  holds and fails when the game folder doesn't end up with the new build,
  at the repository's root with `build.sh` and `package.sh`
  ([Where the scripts go](#where-the-scripts-go)).

With a character:
- [The pilot](#the-pilot): the F key, the RC and video links from the
  pilot (`fpv_drone_set_pilot_position`), [GPS home](#gps-and-the-home-point).
- [The piloting pose](#the-piloting-pose) and
  [the player's choices](#the-players-choices-fpv_pilot_set_support).
- [Standing in for the drone](#standing-in-for-the-drone): on by default in
  every game with a character, whether or not it was asked for.
- **[The drone never starts a mission by accident](#the-drone-must-not-start-missions)**:
  fly the stand-in through a mission marker and hover in it; nothing starts.

When the game has them: [portals](#portals), [pushes and cargo](#pushes-and-cargo)
(launch pads, things to carry), [gravity](#gravity) other than Earth's,
[moving surfaces](#moving-surfaces-cars-lifts-platforms) (platforms that
carry characters: `FPV_MATERIAL_CARRIES`),
[cheats](#cheats).

## Lens distortion

FPV cameras use wide fisheye lenses. libfpv gives the parameters to use and
the game draws the effect, as a post-process on the FPV view only (not the
chase or LOS cameras):

1. Render the scene from `frame.camera` into an offscreen texture, using
   `frame.camera.fov_y_degrees` as the vertical FOV.
2. Draw a full-screen pass that samples that texture with this shader
   (GLSL; port it to HLSL or anything else as needed):

```glsl
uniform sampler2D scene;
uniform vec2 k;       // frame.camera.distortion_k1, distortion_k2
uniform float zoom;   // frame.camera.distortion_zoom
uniform float aspect; // output width / height
in vec2 uv;           // 0..1 across the output
out vec4 o;
void main() {
  vec2 scale = vec2(aspect, 1.0) / (0.5 * sqrt(aspect * aspect + 1.0)); // r = 1 at the corners
  vec2 c = (uv - 0.5) * scale;
  float r2 = dot(c, c);
  vec2 suv = c * (1.0 + k.x * r2 + k.y * r2 * r2) / zoom / scale + 0.5;
  o = (any(lessThan(suv, vec2(0.0))) || any(greaterThan(suv, vec2(1.0))))
      ? vec4(0.0, 0.0, 0.0, 1.0) : texture(scene, suv);
}
```

3. Draw the OSD (`fpv_osd_draw_data`) and the overlay on top, undistorted.

Without shaders (for example fixed-function D3D9), draw the copied scene
through a grid of about 64x36 cells instead. Give each vertex at output
position `uv` the texture coordinate `suv` from the formula above. The warp
is smooth, so the result matches the shader to within a pixel.

The player turns the fisheye on or off and sets its strength in F8 > Camera >
"Fisheye lens". It is on by default. When it is on, libfpv picks `k1`, `k2`
and a `zoom` that keep the image's corners filled (no black borders), and
widens `fov_y_degrees` so the top and bottom edges of the distorted image
still show the FOV the player chose. This widening uses the camera's
`aspect_hint`, so the vertical FOV is only exact when the output has that
aspect. When the slider is at 0, the preset's own `camera.k1` / `k2` / `zoom`
are used (normally none).

A camera whose real lens was measured (the Air65 II's BetaFPV C03) uses it
by default instead of that slider and FOV ("Real camera lens"), in games that
draw the [video feed](#the-video-feed), while its "Camera resolution and
aspect" is on. The game does nothing for it: the same fields carry it, with a
wider `fov_y_degrees` (112 for the C03) and stronger `distortion_k1`
and `distortion_k2` (0.36 and 0.35). A game that skips the post-process still works, but
shows a slightly wider, undistorted view.

## The video feed

Real FPV is watched through a video link, and `frame.video_feed` describes
what the goggles show. A game that draws it passes `FPV_INIT_VIDEO_FEED` in
`fpv_global_config.flags`. Only then does the player get two effects in
F8 > Camera > "Video feed"; in other games the settings show as
unavailable. Both are on by default. While the player has them off (or the
game doesn't pass the flag) `flags` is 0 and the FPV view is drawn as above.

- **Analog video noise** (`FPV_VIDEO_FEED_NOISE`). A link budget runs on
  the simulation thread: the VTX's power, free-space loss at 5.8 GHz, the
  ground's reflection when flying low and far, the patterns of both antennas
  (a flip that points the VTX antenna at the pilot, or flying right
  overhead, costs a lot), and obstruction measured with rays through the
  first Fresnel zone, so the signal fades as the drone slides behind a
  corner. The rays test the static surfaces and objects, and the game's
  raycast callback if it set one (one ray per `fpv_drone_tick`, from the
  pilot position to the drone, which can be long: hundreds of metres). On the host thread, multipath fading runs line by line at the
  Doppler of the drone's speed through two diversity antennas. Each line's
  carrier-to-noise ratio then sets what that line looks like:
  - grain stretched along the line, over the camera's own fine grain;
  - FM clicks (sparklies) at Rice's rate below the threshold: specks a
    sample or two long, mostly in the bright parts of the picture, black or
    a colour on bright, white on dark, in dense bands (the odd lone click of
    a fair line doesn't show);
  - saturated colour speckle, and the colour killer only once the burst is
    really gone;
  - torn line starts from sync hits, which the PLL pulls back over the next
    lines;
  - a rolling picture with the black blanking bar once vertical sync goes;
  - snow when nothing is left.

  Close in, the signal is strong but not perfect: a deep multipath fade
  (low over the ground, among reflections) cancels the direct path, and FM
  clicks however strong the carrier is. So a whoop flying near the pilot
  still gets a torn, sparkling band now and then. A band of hit lines (or a
  hit, or a current surge on a whoop's supply) can throw the goggles' colour
  decoder off for a few fields: oversaturated colour, the hue turned and
  sweeping across the picture, highlights tinted (`chroma_boost`,
  `chroma_tint`, `hue_sweep`). Hard impacts jolt the feed and tear a band of
  lines sideways, a sagging 1S pack browns out a whoop's VTX, and a VTX with
  a poorly filtered supply (a cheap one) draws crawling diagonal stripes
  with throttle. Digital links lose bitrate (a softer picture) and hold
  frames instead; a low-latency one (HDZero) breaks into macroblocks.
- **Camera resolution and aspect** (`FPV_VIDEO_FEED_RESOLUTION`). The
  picture is drawn at the feed's resolution and at the camera's aspect, with
  black bars like in goggles: a 4:3 camera on a 16:9 screen gets bars at the
  sides. Analog is 720 samples by 240 (NTSC) or 288 (PAL) lines per field,
  interlaced and shown by bobbing; the renderers draw the picture at twice
  that each way so it isn't blocky, and the OSD and the noise at the
  signal's own samples and lines. Luma is limited to `luma_cycles` (the
  camera's TVL through the link's ~5 MHz, about 400 TVL whatever the
  camera claims). Colour is limited to `chroma_cycles`, and fine detail near
  the colour subcarrier decodes as rainbows. The camera's edge enhancement
  adds faint halos, and bright edges bleed softly. Digital uses the
  transmitted mode's pixels (e.g. 720 × 540 for a 4:3 camera in HDZero's
  540p90).

The easy way is `docs/renderers/fpv_video_gl3.h` (OpenGL 3.3, GLES 3,
WebGL 2). It replaces the lens shader above and draws the OSD too:

```c
fpv_video_gl3 v; fpv_video_gl3_init(&v);   // once
// every frame, the scene rendered from frame.camera into scene_tex:
fpv_video_gl3_draw(&v, &ui, &frame, scene_tex, scene_w, scene_h, fb_w, fb_h, 1);
fpv_gl3_render(&ui, fpv_overlay_render(dt), fb_w, fb_h);
```

A game whose renderer runs on an older context (OpenGL 2.1, which is all a
legacy macOS context gives, GLES 2 or WebGL 1) uses
`docs/renderers/fpv_video_gl2.h` instead: the same shaders in GLSL 1.20 /
GLSL ES 1.00, with no VAOs, `texelFetch` or `gl_VertexID`, and the OSD over
the picture drawn through a callback with the host's own OSD renderer
(Super Mario 64 FPV uses it). A Direct3D 9 game uses
`docs/renderers/fpv_video_d3d9.h` (C++, ps_3_0): the same shaders in HLSL,
compiled at runtime by `d3dcompiler_47.dll` on any thread, an optional
texture of the game's own UI kept in the picture, and macros to reach
libfpv through the game's own function pointers when it loads libfpv at
runtime (GTA San Andreas FPV uses it). A Direct3D 11 game (or a Direct3D 12
one through D3D11On12) uses `docs/renderers/fpv_video_d3d11.h` (C++, shader
model 5): the same shaders again, drawn into the host's render target view
from a shader resource view of the scene, with HDR10 and scRGB back buffers
decoded to SDR for the camera and encoded back, and the receiver's snow alone
(`no_signal`) for a lost transmitter with the noise off. It leaves the
context's state changed: a host that draws more after it saves and restores
it (Super Mario 64 FPV's Direct3D 11 build does). Keep the four headers'
shaders in step. All four include `fpv_video_osd.h`, from the same folder, for
the analog OSD.

**Include these headers from libfpv; don't copy them into the game's
tree.** Add `<libfpv>/docs/renderers` to the include path, next to
`<libfpv>/include`, and `#include "fpv_video_d3d9.h"` (or the one you use)
as it is:

```cmake
target_include_directories(my_mod PRIVATE "${LIBFPV_DIR}/include" "${LIBFPV_DIR}/docs/renderers")
```

A copy goes stale: every fix and new effect of the feed (the HD link's held
frames, the analog picture's resolution, the noise pass) reaches the game
only when someone remembers to copy the header again, and a copy of one
version next to the `libfpv.h` of another can draw a feed the frame no
longer describes. Included from the libfpv checkout or release the mod
builds against, the renderer always matches that libfpv. Adapt it through
its macros (`FPV_VIDEO_D3D11_TEXTURE_GET`, `FPV_VIDEO_D3D11_LOG`, ...), not
by editing it; a change the game needs belongs in libfpv's header. gtasa-fpv,
codmw2-fpv and portal-2-fpv include `fpv_video_d3d9.h` this way,
MarbleMarcher-fpv `fpv_video_gl3.h`, and rdr2-fpv `fpv_video_d3d11.h`.

Render the scene with `fov_y_degrees` as the vertical FOV at the screen's
aspect, as usual. When the picture is 4:3, its middle is used. With the
resolution effect on, the lens works on the camera's own aspect
(`aspect_hint`), so the FOV is exact as long as the scene is at least as wide
as the camera's picture (`picture_aspect`). On a narrower screen (a phone held
upright, a 16:9 camera on a 16:10 screen) the picture would lose its top and
bottom and look zoomed in. There, render the scene at `picture_aspect` into a
texture as wide as the screen and pass that texture's size, or, when the game
only renders at the screen's aspect, widen the vertical FOV:
`fov = 2·atan(tan(fov_y/2) · picture_aspect / screen_aspect)`.

A host with another renderer ports it in five steps (the first only for
analog with the resolution effect, the second only for analog with the
noise):

1. **The camera's sensor** (analog with the resolution effect). First draw
   the scene through the lens (the formula above, with the picture's
   aspect) into a texture of the camera's own pixels, doubled each way:
   `raster_width` × 4/3 × 2 by the frame's lines × 2 (1920 × 960 NTSC,
   1920 × 1152 PAL), linear filtering.
   Each of its pixels is the average of 4 × 4 lens samples spread over its
   area, the light the sensor's pixel gathers, so an edge crossing it gives
   a value in between. The scene is at the screen's resolution, several of
   its pixels to one of the sensor's, and one sample a pixel would snap
   edges to whole lines (hard stair steps that crawl). Redraw it with the
   signal.
2. **The link's noise** (analog with the noise). Draw the noise's random
   parts once per field into a texture of its own: two texels a sample
   across (`raster_width` × 2) by the field's total lines (263 NTSC, 313
   PAL), linear filtering. For each texel, take the line's shift from `lines` and
   the sample's place along the line (wrapped as in the next step), then
   hash: on the left half, the grain, the colour speckle and the snow; on
   the right half, the FM click covering the sample (its random draw, hue,
   saturation and polarity; a draw of 1 when none covers it). The signal
   then reads the grain interpolated between samples and averaged over three
   lines, makes it uneven (patches, and the faintest of it dropped), and the click at its sample's own texel (its centre), and decides a
   click by its draw and the picture's brightness there. `fpv_video_gl3.h`'s `FPV_VIDEO_MODE 4` has the hashes
   and the encoding.
3. **The signal.** Draw a full-screen pass into a texture of `raster_width`
   × an analog field's lines (240 NTSC, 288 PAL), both doubled (1440 × 480,
   1440 × 576), with the resolution effect on, or into a texture of the
   picture's size with it off. With it on, each 2 × 2 block of pixels is
   one of the signal's samples on one field line: the picture is drawn at
   every pixel, the OSD and the grain are interpolated between samples and
   lines, and the clicks, the snow's cut and the tears are worked out at the
   block's sample and field line. Redraw it only
   when `field` changes: the feed runs at 59.94 or 50 fields a second (the
   digital mode's frame rate), and the texture holds still in between, like
   goggles. For each pixel:
   - Find its field line. `roll` adds `roll × 263` (313 PAL) lines, wrapping;
     lines past the picture are the blanking, drawn black.
   - Read that line's two texels from `lines` (uploaded as a 2 ×
     `line_count` RGBA8 texture, nearest; the layout is in libfpv.h) and
     shift the sample by its horizontal shift. A sample shifted past the
     line's end shows a short black porch (0.035 of the line), then the
     line's start.
   - Sample the camera's picture: with the resolution effect on analog, the
     sensor texture as it is (edges clamped, no lens again), at the field's
     two frame lines, `2 × line + field_parity` and the next: the line's
     upper row of pixels reads the first, the lower one the second (the
     camera's field integration, at twice the field's lines); otherwise the
     scene through the lens.
   - With the resolution effect, low-pass the luma across the line to
     `luma_cycles` (about -6 dB there) and the colour (YIQ) to
     `chroma_cycles`, then sharpen the luma a little (`sharpening`: faint
     halos) and mix in a fifth of the colour filter's wider blur (the soft
     bleed around bright edges).
   - Add the line's grain and sparkles (denser on bright samples) from
     the noise texture at the pixel's sample and line, apply its
     colour gain and hue, the decoder's upset (`chroma_boost`, `chroma_tint`
     times luma, `hue_sweep` turns across the line; check `struct_size`
     covers them), and the `interference` stripes.
   - Mix toward snow by the line's picture value.

   Analog, with `FPV_VIDEO_FEED_OSD_IN_SIGNAL`: the OSD goes into the
   signal the way the flight controller's OSD chip writes it, after the
   camera, so it tears, rolls and sparkles with the picture.
   `docs/renderers/fpv_video_osd.h` (plain C, no graphics API) does the
   work; a port in another language translates it:
   - `fpv_video_osd_update(&osd, &frame, &font)` with libfpv's font
     (`fpv_texture_get`, `FPV_TEXTURE_OSD_FONT`) returns 1 when `osd.pixels`
     changed: upload it as an RGBA8 texture of 720 × `osd.height`, linear
     filtering, no sRGB.
   - `fpv_video_osd_map` gives the glyph line under a frame row, the same in
     both fields: don't add `field_parity`, the OSD holds still.
     `fpv_video_osd_phase` gives the subcarrier's phase in this field.
   - In the shader, after the camera's filters: `luma = luma * (1 - cover) +
     white`, and the colour fades by `cover` and gains the false colour,
     turned by the phase (the header's top comment has the texture's
     layout, `fpv_video_gl3.h`'s "OSD chip" block the code).

   With `FPV_VIDEO_FEED_RESOLUTION` off the picture fills the screen, but
   the OSD keeps the proportions it has with it on: centred, as wide as the
   screen's height times `display_aspect` (or `picture_aspect`).
4. **The goggles.** Draw that texture with bilinear filtering into the
   picture's rectangle: `display_aspect` (or `picture_aspect` when it is 0)
   fitted to the screen, black around it. The camera's picture keeps
   `picture_aspect` for the lens and stretches to fill that rectangle
   (a 720 × 480 DVR shows a 4:3 NTSC camera at 3:2). An analog field is
   drawn with that filtering alone, at the same place whatever its
   `field_parity` (no bob). A digital frame keeps each step between two
   pixels to about a screen pixel ("sharp bilinear").
5. **The OSD on top**, digital or with the effects off
   (`fpv_osd_draw_data`). It already gives an analog camera's OSD the
   aspect its signal is shown at (`display_aspect`), as in step 3, and an
   HD VTX's canvas its 16:9 ([The HD OSD](#the-hd-osd)).

`fpv_video_gl3.h`'s GLSL is the reference for every step. HLSL needs only
renames: `texelFetch` → `Load`, `fract` → `frac`, `mix` → `lerp`. Its hash
avoids `sin`, so it gives the same noise on every GPU. Pass
`FPV_INIT_VIDEO_FEED` once the port works.

Presets give the parts: a quad's `"camera": {"model": "Caddx Ratel 2"}`
names a file in `presets/camera` (`tvl`, `aspect` "4:3" or "16:9", `system`
NTSC or PAL, `sharpening`; a digital camera's `height` and `fps`). The VTX
file gives `powerMw`, `powerNoise` (0..1, motor noise reaching the video)
and, for digital links, `height`, `fps`, `freezes` and `sensitivityDbm`.

## The RC link

By default the radio link is a simulated ExpressLRS link (2.4 GHz 500 Hz,
1 W maximum with dynamic power). The player can turn it off in F8 > Fly >
"RC link", for a perfect link where every stick movement reaches
Betaflight, however far the drone flies. A game needs nothing for it
beyond what the video link uses: the pilot position
(`fpv_drone_set_pilot_position`) and, if it has one, the raycast callback.

With it on, each packet from the radio has to get through:

- **The link budget.** The transmitter's power, the antennas (the
  receiver's dipole at the back of the frame, with the frame, battery and
  stack shadowing it when the pilot is ahead of the drone), free-space loss
  at 2.4 GHz or 900 MHz, the ground's reflection when flying low and far,
  and what stands between the pilot and the drone. That last part comes
  from the same rays as the video link (static surfaces, objects and the
  raycast callback), costed at the link's band: walls and trees take less
  at 900 MHz than at 2.4 GHz.
- **Fading.** The signal fades with the drone's speed, deeper behind
  obstacles where only scattered paths remain.
- **Packets.** Each packet at the mode's rate (1000 to 25 Hz) arrives or
  is lost, depending on the signal against the mode's sensitivity
  (-104 dBm at F1000 down to -123 dBm at 900 MHz 25 Hz). A lost packet
  leaves Betaflight with the sticks of the last one. After 150 ms without
  packets Betaflight shows RXLOSS and starts its failsafe stages. After 1 s
  the receiver loses the sync and needs a moment of good signal to find it
  again.
- **Power.** The player picks the transmitter's maximum power (10 mW to
  1 W, 1 W by default) and ELRS's dynamic power (on by default). Dynamic power starts at 10 mW and steps up and
  down on the receiver's telemetry (SNR, or RSSI for F1000, and LQ). It
  jumps to the maximum when the LQ drops below 50 %, drops suddenly, or the
  telemetry is lost while armed.

Betaflight gets the link statistics the way it gets them from an ELRS
receiver over CRSF. The OSD's link quality element shows `RFMD:LQ` (for
example `29:100` at 500 Hz), and the RSSI dBm, RSNR and TX power
(`osd_link_tx_power_pos`) elements and the LQ, RSSI and RSNR warnings
work. The player places them in F8 > OSD or in the Configurator. With the
link off, the OSD leaves these elements (and RSSI %) out, since they would
show only defaults such as -130 dBm. They stay enabled in the settings and
come back when the link is turned on.

The packet rates, from the overlay or `fpv_rc_link_mode`:

| Mode | Rate | Sensitivity | For |
|---|---|---|---|
| 2.4 GHz F1000 | 1000 Hz | -104 dBm | racing |
| 2.4 GHz 500 Hz | 500 Hz | -105 dBm | freestyle (default) |
| 2.4 GHz 250 / 150 Hz | 250 / 150 Hz | -108 / -112 dBm | freestyle, more range |
| 2.4 GHz 50 Hz | 50 Hz | -115 dBm | long range |
| 900 MHz 200 / 100 Hz | 200 / 100 Hz | -112 / -117 dBm | through walls and trees |
| 900 MHz 50 / 25 Hz | 50 / 25 Hz | -120 / -123 dBm | long range |

In the open, with the drone 30 m up and 100 mW, packets start to drop at
about 4.5 km at 2.4 GHz 500 Hz, 9 km at 2.4 GHz 50 Hz and 15 km at 900 MHz
50 Hz. Indoors and behind buildings it is much less, as with a real link.

Games normally leave the setting to the player. A game can still read or
set it with `fpv_rc_link_get_config` and `fpv_rc_link_set_config` (it is
saved like the player's choice), and read the link's state (LQ, RSSI, SNR,
TX power, whether the receiver is in sync) with `fpv_rc_link_get_state`,
for its own HUD, for example.

## GPS and the home point

Every simulated quad has a GPS and a barometer, so Betaflight's GPS OSD
elements work with no work from the game: speed, home arrow, home
distance, distance flown, altitude, vario, efficiency (mAh/km), their
post-flight statistics and the GPS lap timer. GPS Rescue works too, if the
player sets it up in the Configurator. Players turn the elements on in
the Configurator's OSD tab, like on a real quad.

Not supported, because a game world has no real place on earth: latitude,
longitude and plus code (the world sits at 0° N 0° E). The satellite
count always shows 12.

### Which way is north

North is the host's `forward` axis and east is its `right` axis, as given
in `fpv_global_config.coords`. The heading number and compass bar use the
same directions as the GPS, so the home arrow is right whatever you pick.
Only the absolute heading depends on it. If the game's map has north along
another axis, choose `coords` so that `forward` points north (GTA IV:
`forward` = +Y, north). libfpv has no separate "north" setting.

### Telling libfpv where home is

By default home is Betaflight's: the point where the drone last armed, as
on a real quad. That is already right for a pilot who arms the quad at
their feet. To set home yourself, pass a position in host coordinates:

```c
float home[3] = { x, y, z };       /* host coords and units, like everything else */
fpv_gps_set_home(home);            /* home arrow, home distance, GPS Rescue */
fpv_gps_set_home(NULL);            /* back to Betaflight: the next arming point */
```

- The home stays until you change it: across disarm and re-arm,
  `fpv_drone_delete` / `fpv_drone_create` and preset changes. Arming no
  longer moves it.
- It is cheap and doesn't wait for the simulation thread, so a moving home
  (a pilot walking, a car, a boat) can be set every frame from the game
  thread. Any thread is fine, after `fpv_global_init`.
- Pick what "home" means in your game:
  - **The pilot.** If the game has a character who flies the drone, pass
    the character's position (the same point you would give as
    `fpv_drone_desc.pilot_position`). The arrow then always leads back to
    them, even if they walk away from the take-off spot.
  - **A landing pad or base.** Pass it once, after `fpv_drone_create`
    (examples/standalone sets its launch pad).
  - **Nothing.** Leave it alone. Respawning (`fpv_drone_reset`) does not
    move home, but re-arming does.
- With F8 > Fly > "Keep the pilot in range" on (off by default, not in
  effect while cheats are off), the OSD's home is libfpv's virtual pilot
  instead, and GPS Rescue flies there. Keep calling `fpv_gps_set_home` and
  `fpv_drone_set_pilot_position` with the real ones: your home comes back
  when the option goes off, and everything in `fpv_frame` still uses the real
  pilot.
- Altitude and the vario are relative to where the drone armed, not to
  home, as in Betaflight. GPS Rescue's climb and descent use that same
  zero.
- Moving the drone with `fpv_drone_reset` while it flies can add the jump
  to "distance flown", as carrying an armed quad would.

On the OSD, values update a few times a second and altitude trails the
drone by up to about a second (DECISIONS D22). Don't build gameplay on
reading them back; use `fpv_frame` (position, speed, altitude) instead.

## No game UI in FPV

**While the player flies in FPV, the game draws none of its own UI over
the view.** The FPV view is what the drone's camera sends to the goggles,
and the only thing a real pilot sees on top of it is the OSD. Hide the
HUD, the minimap or radar, health, money and wanted level, the crosshair,
the speedometer, district, street and vehicle names, radio station names,
pickup and notification text, help boxes, stats boxes and the mod's own
hint text. Engines draw these from many places (gtasa-fpv hooks the HUD,
the radio name, pickup text, garage messages and, inside SA's after-fade
pass, the district name, vehicle name and stats box separately), so check
every 2D pass the game runs, not only its main HUD call. Show it all again
when the view leaves FPV (the pilot view, a cutscene, the pause menu).

Leave an element on screen only when the user (the integration's
maintainer) explicitly asks to keep that element, such as mission
subtitles or a race timer the game can't be played without. Every element
kept this way:

- **goes through the video noise, under libfpv's OSD.** While the video
  feed is on ([The video feed](#the-video-feed)), the element is part of
  the signal: it gets the same grain, sparklies, softening, roll, digital
  breakup and colour as the rest of the picture, and goes to snow with it.
  It must never be drawn crisp on top of a noisy picture. libfpv's OSD
  stays on top of it.
- **does not go through the fisheye.** It is flat UI, not something the
  camera sees, so the lens must not bend it. Most engines draw their UI
  onto the frame before the integration's lens pass runs, and then it gets
  the fisheye with the scene. Draw the element into its own transparent
  screen-sized layer instead (redirect the game's 2D drawing of that
  element to a render target), and add that layer where the signal pass
  samples the picture: after the lens (sample the scene at the lens's
  coordinate, the layer at the undistorted picture coordinate), before
  the noise and before the OSD. In `fpv_video_gl3.h` terms, the layer is
  mixed into the colour that `tap()` returns, sampled at `p` rather than
  at `sceneUv(p)`. With the video feed off it goes over the lens's
  picture and under the OSD.
- **disappears with the OSD disable switch** ([OSD disable switch](#osd-disable-switch)).
- is listed in the mod's README with why it stays.

gtasa-fpv keeps one: the collectibles' message ("Oysters 3 of 50" and the
horseshoes, tags and snapshots), drawn by `CGarages::PrintMessages`. Its
hook points the render target at the layer, calls the original, flushes
`CFont`'s buffer and puts the back buffer back. A layer drawn with the
game's `SRCALPHA / INVSRCALPHA` blend and the alpha blended
`ONE / INVSRCALPHA` (`D3DRS_SEPARATEALPHABLENDENABLE`) comes out
premultiplied with its true coverage, ready to mix in.

The overlay (F8), the pause menu and loading screens are not game UI over
the flight and are unaffected.

## OSD disable switch

Pilots put Betaflight's OSD DISABLE mode on a switch to get a clean view
for recording or for looking at the scenery. libfpv maps it to AUX6 (the
radio wizard's "OSD disable switch"). While it is on, Betaflight draws no
OSD, so `frame.osd` is blank, and `frame.flags` has
`FPV_DRONE_OSD_DISABLED`.

**While `FPV_DRONE_OSD_DISABLED` is set, the game must hide all of its own
UI over the FPV view too.** The game's UI is already hidden in FPV
([No game UI in FPV](#no-game-ui-in-fpv)), but an element the maintainer
chose to keep (subtitles, a race timer, checkpoint markers) still draws
with the OSD. The switch means "nothing on top of the video", so hide
those too, every frame the flag is set, and show them again as soon as the
flag clears. The flag
follows the switch whether or not the drone is armed.

Keep showing:

- the overlay (F8). The player opened it on purpose, and it does not draw
  when closed.
- the game's pause menu and loading screens, which are not drawn over the
  flight.
- video effects that are part of the picture, such as the fisheye, the
  analog noise and breakup (`frame.video`) and a frozen digital image. They
  are not UI.

If the game cannot hide some element (it is baked into the engine), list it
in the mod's README, so players know why it stays.

## The HD OSD

A quad with an HD VTX (the shipped "Freestyler HD", or any VTX preset with
`"osdCanvas": [53, 20]`) flies Betaflight's HD OSD: a 53 × 20 canvas that
the goggles draw in their own font. libfpv draws it in its HD font, smooth
and in 16:9. The game does three things:

- **Ask for the font once**, at start-up, as for the other textures:
  `fpv_texture_get(FPV_TEXTURE_OSD_FONT_HD, &t)` (id 3). Until the game
  has asked, `fpv_osd_draw_data` draws HD canvases in the analog font
  (id 2), so an old renderer that knows ids 1 and 2 only keeps working.
- **Draw id 3 with linear filtering** (and clamp to edge). The analog OSD
  font (id 2) stays nearest; the overlay font (id 1) as before. A
  renderer keeping one slot per id needs a fourth slot.
- **Nothing else changes**: the same draw data, the same call, no style to
  pick (`fpv_osd_style` is ignored: the quad's VTX picks the look). An
  HD VTX is digital, so its OSD never goes into the video signal.

`frame.osd_canvas` holds the whole canvas (`osd_canvas_cols` ×
`osd_canvas_rows`, rows `FPV_OSD_MAX_COLS` apart); `frame.osd` keeps its
top-left 30 × 16, as on an analog quad, where the canvas is 30 × 16. A game
reading the OSD's characters itself (to find a word on it, say) reads
`osd_canvas`. The renderers in `docs/renderers` already ask for the font.

### A digital link's OSD and its warning

On a digital VTX the goggles draw the OSD from data that comes over the
video link, so with the video noise effect on (`FPV_VIDEO_FEED_NOISE`)
the OSD suffers with the link, as on real HD goggles:

- **`frame.osd_canvas` (and `frame.osd`) is what the goggles receive.**
  On systems that hold the frame (DJI- and Walksnail-like presets), parts
  of it lag as the bitrate drops, it holds with a frozen picture and it
  clears once the link has been lost for a second. On one that breaks up
  (HDZero-like) parts of it come out mangled. `osd_revision` follows the
  canvas shown. With the effect off, or on analog, it is Betaflight's.
- **`frame.video_link_warning`** (`fpv_video_link_warning`, since 1.10.0:
  check `struct_size`) is the warning such goggles show: `FPV_VIDEO_LINK_WEAK`
  when the bitrate has dropped, `FPV_VIDEO_LINK_LOST` while the picture
  is held until the link is back. `fpv_osd_draw_data` (and
  `fpv_osd_render_rgba`) draws it as a thin yellow or red line along the
  bottom of the goggles' screen, in a draw list of its own: draw every
  list of the draw data, with vertex colours (the line is the OSD font's
  texture, id 2, tinted). A game that draws the OSD itself can read the
  field instead.
- **While `frozen` is set, draw the last picture again** (the renderers in
  `docs/renderers` do): once the link is lost it stays set on every frame
  until the goggles have synced again.

## Wind

The drone flies in moving air. Its drag, rotor drag, prop inflow and prop
wash all work on the airspeed. In wind the quad leans to hold its place,
drifts in angle mode and gets bumped by gusts, and Betaflight's PID loop
has to deal with it like on a real quad. The game says what its weather
is doing. libfpv works out what that means where the drone is: more wind
higher up, gusts, calm air in the lee of buildings with rougher air
behind them, updrafts in front of walls, and almost nothing indoors. All
of that comes from rays into the same world the drone collides with
(static surfaces, surface objects and the raycast callback), so a game
that has collision gets shelter too.

The player turns wind off, or scales the weather's part, in F8 > Fly >
Wind. It is on by default. With it off, sources and blasts do nothing
either, and the drone flies exactly as in still air.

There are three calls, all optional. A game that makes none of them has
still air.

### The weather: `fpv_wind_set`

```c
fpv_wind w;
fpv_wind_defaults(&w);           /* still air, automatic gusts, 10 m reference */
w.velocity[0] = east_mps * upm;  /* host coords, host units per second: */
w.velocity[1] = north_mps * upm; /* the way the air MOVES (a north wind points south) */
w.flags = indoors ? FPV_WIND_ENCLOSED : 0;
fpv_wind_set(&w);                /* every frame is fine; NULL = still air */
```

- **Give the mean wind, not the gusts.** `velocity` is the steady wind in
  the open, 10 m above flat ground (`reference_height` changes that), as
  a weather station would report it. libfpv makes the gusts, the height
  profile and the shelter. If the game's wind value already wobbles,
  low-pass it over a few seconds first. Otherwise its gusts pile on top
  of libfpv's, and a game's scripted gusts tend to be periodic and the
  same everywhere.
- **Horizontal only.** libfpv adds the vertical air motion (gusts,
  updrafts along walls). A vertical part you give is added as it is.
- **Map the game's numbers to m/s.** Games often have a 0..1
  "windiness". For reference: 2–3 m/s is a light breeze, 5–8 m/s a
  breezy cloudy day, 10–12 m/s a storm. A 5" quad can still fly in about
  15 m/s; a 65 mm whoop is blown away by 5.
- **Interiors.** If the game knows the drone is indoors (a separate
  interior world, a room, a cave), set `FPV_WIND_ENCLOSED`: the weather
  stops, and only sources and blasts move the air. libfpv also detects
  enclosed spaces by itself (a roof overhead and walls nearly all round).
  But a game whose interiors float somewhere above the map would
  otherwise get the wind of that height through every open door.
- `turbulence`: leave it at -1 (automatic: about 0.35 near the ground,
  down to 0.15 high up), or give the gusts' standard deviation over the
  mean, 0..1. 0 is a perfectly steady wind (useful in tests).
- `FPV_WIND_NO_SHELTER` turns the probes off: the same wind everywhere,
  for games without collision, or to measure the probes' cost.

### Things that blow: `fpv_wind_set_sources`

These are the rotors and jets the game simulates: helicopter downwash, a
VTOL's nozzles, a jet's exhaust, a big fan. Pass the ones near the drone
every frame they move or change (at most `FPV_MAX_WIND_SOURCES`, 32).
`count` 0 clears them.

```c
fpv_wind_source s = {0};
/* position: the rotor hub (host coords); direction: where the air is blown */
s.radius = rotor_radius;                                /* host units */
s.speed = sqrtf(thrust_n / (2 * 1.2f * 3.14159f * r_m * r_m)) * upm;
s.type = FPV_WIND_SOURCE_ROTOR;
fpv_wind_set_sources(&s, 1);
```

- **Rotor.** `speed` is the induced velocity at the disc. With the
  thrust T in newtons (for a hovering helicopter, its weight: mass ×
  9.81) and the rotor radius r in metres, `v = sqrt(T / (2 · 1.2 · π ·
  r²))`. A 2.5 t helicopter with a 5 m rotor gives about 11 m/s, so about
  23 m/s in its wake. libfpv finds where the wake lands and spreads it
  out along the ground there. The ray it casts for that starts 0.6 radii
  below the hub, which skips the aircraft's own body under the rotor.
- **Check the mass you put into T.** The speed grows with the square root
  of the mass, so a wrong mass makes a wake that throws the drone around.
  A game's physics mass is not always the vehicle's real weight. Vice City
  gives its scripted police and news helicopters (`CHeli`) a mass of 10⁸ kg
  so that nothing can push them. reVC-mac-fpv took that mass as T, and their
  downwash came out at about 2 km/s instead of about 10 m/s. Vice City's RC
  Goblin is listed at 100 kg, which is far too heavy for a toy. Check each
  kind of aircraft against its real weight (or the game's handling data),
  cap the mass at the heaviest real one, and log the speed you pass.
- **Jet.** `speed` at the outlet, `radius` the outlet's.
- Scale `speed` with the rotor or engine speed: thrust ∝ rpm², so the
  induced velocity ∝ rpm. A parked helicopter with its rotor stopped is
  no source.
- Sources blow whatever the weather, the shelter or `FPV_WIND_ENCLOSED`.
  Each costs one ray per frame.

### Explosions: `fpv_wind_add_blast`

```c
fpv_wind_add_blast(explosion_pos, explosion_radius);  /* once, when it goes off */
```

A gust runs outwards from the point at 100 m/s and has passed within
about a second. It is about 40 m/s at `radius` from the centre, a fifth
of that at three radii, and nothing past twelve. The drone gets shoved
and has to recover. Use the game's own explosion radius, or about 2–5 m
for a grenade and 8–10 m for a car or a fuel tank.

### What it costs

When there is a weather wind and shelter is on: about 50 rays through the
raycast callback every 0.1 s, plus one per rotor source per frame. All of
them are cast on the host thread inside `fpv_drone_tick`. They are longer
than the collision probes (up to 80 m upwind and 400 m down). In the
simulation it costs a few microseconds per step. If the game's line test
is slow, give the callback a cheaper path for long rays, or set
`FPV_WIND_NO_SHELTER`.

### Seeing it

`frame.wind` is the air's velocity at the drone (host units / s) after
everything: weather, height, shelter, gusts, sources and blasts. Use it
for the game's own effects if you like (a wind sound in the goggles,
dust). F8 > Fly > Wind shows the speed, where the wind comes from and how
sheltered the drone is. DECISIONS D30 describes the model.

### Case study: GTA San Andreas

- The game has one wind for the whole map. `CWeather::Wind` (0xC812F0)
  is set by the weather type: 0 to 0.25 when sunny, 0.7 cloudy, 1.0 in
  the rain storms, 1.5 in the sandstorm. `CWeather::WindDir` (0xC813E0)
  always blows towards the north-east, with its own scripted 1–2 s
  wobble and gusts on top. The mod low-passes `WindDir` over 4 s for the
  direction and maps `Wind` 1.0 to 11 m/s.
- The extra sunny weathers have `Wind` 0: dead calm everywhere, even 300 m
  up, while the game's wind sound still blows there (it gets louder with
  the camera's height). Players noticed. The mod never gives less than
  0.5 m/s; real air is never that still, least of all high up. A floor of
  2 m/s felt too windy on calm days: libfpv's height profile and gusts
  already add to it up high. Do the same in any game whose weather can be
  perfectly calm, and keep the floor low.
- The game does apply its wind to its own aircraft
  (`CVehicle::FlyingControl` works on the airspeed), but without height
  or shelter. The stronger wind you hear on a rooftop is the wind sound
  scaling with the camera's height, not physics.
- Interiors are separate areas placed high above the map
  (`CGame::currArea != 0`), so the mod sets `FPV_WIND_ENCLOSED` there.
- Helicopters (`m_nVehicleSubType` 3) from the vehicle pool become rotor
  sources: the rotor speed at +0x84C (the game counts 0.15 or more as
  full power), the mass at +0x8C and the rotor radius from the model's
  collision box.
- New entries in `CExplosion::aExplosions` (0xC88950, 16 entries of 0x7C
  bytes) become blasts.

## The pilot

In a game with a character, the character is the pilot: the drone launches
from them, the LOS camera and the video link start from them, and they stay
in the world while the drone flies.

### The F key: back to the pilot, the drone left flying

Implementing **F** is standard for every libfpv game with a character:

- **F** puts the view back on the pilot character (the game's own camera and
  controls), while the drone stays intact and present in the world. Don't
  delete it, don't disarm it, keep calling `fpv_drone_tick` and keep drawing
  it. The radio still flies it: technically this is another line-of-sight
  view, from the character's own camera. If it is in the air when the player
  presses F, it keeps flying (or falls, if the player lets go of the sticks).
- **F7** launches a drone when there is none, as before. With a drone left
  in the world by F, F7 doesn't spawn a new one: it puts the view back on
  that drone. What F7 does while flying stays the game's (e.g. recall;
  with cheats off, abandon: see [Cheats](#cheats)).
- Tell libfpv: `fpv_set_view(FPV_VIEW_PILOT)` on F, and the view you go
  back to on F7 (`FPV_VIEW_FPV`, or the chase / LOS view the player had).
  The drone sound treats the pilot view like LOS (heard from the pilot, see
  [Audio](#audio)) from the game camera: pass it every frame with
  `fpv_audio_set_listener(camera_position, camera_rotation)`, so the drone
  is heard as the game hears everything else, panned where it is on the
  screen. In the FPV and chase views pass the character instead
  ([Audio](#audio)).
- The character walks and drives in the pilot view. Move the pilot with it,
  `fpv_drone_set_pilot_position(drone, feet)`, so the LOS camera, the video
  range and the ear follow (also the home point, if you set it to the pilot,
  see [GPS](#telling-libfpv-where-home-is)).
- While the drone is left in the world, keep the game's own reactions to it
  (impacts, damage, pedestrians) running as during a flight, and keep the
  game's HUD shown: the player is on foot.
- Y (move the pilot to the drone) can stay available from the pilot view.

### The piloting pose

While the player flies from the drone's views (FPV, chase, LOS) and the
radio is in use, the character at the piloting spot (or its stand-in) plays
an FPV piloting pose: standing, holding a radio transmitter in both hands.
"In use" is `FPV_DRONE_RADIO_ACTIVE` in `frame.flags`: armed, or a channel
moved in the last 3 s. A radio is never perfectly still (AUX pots and
switches jitter by 1-2 %), so the flag only counts moves of more than 5 % of
a channel's range; don't use your own threshold. Without it, release the
pose back to the game's own idle animation.

Not in the pilot view (F): there the character is the player's again and
behaves as if there were no drone, with the game's own animations (idles,
walking, driving), while the radio still flies the drone. Release the pose
when the player presses F, and don't play it again until they go back to a
drone view.

### The player's choices: `fpv_pilot_set_support`

The stand-in ([Standing in](#standing-in-for-the-drone))
and the pose are the game's code, but whether they happen is the player's
choice, the same in every game (F8 > Fly > Pilot, both on by default).
Once after `fpv_global_init`, say what the game does and its own stand-in
distances:

```c
// the stand-in takes over beyond 20 m and ends back within 10 m (host units)
fpv_pilot_set_support(FPV_PILOT_STAND_IN | FPV_PILOT_POSE, 20 * upm, 10 * upm);
```

Then read the choice whenever it is needed (cheap, every frame is fine):

```c
fpv_pilot_config pc = {sizeof pc};
fpv_pilot_get_config(&pc);
bool standIn = pc.features & FPV_PILOT_STAND_IN;  // distances: pc.stand_in_distance, pc.stand_in_return_distance
bool pose = pc.features & FPV_PILOT_POSE;
```

- Declare `FPV_PILOT_STAND_IN` in every game with a character and
  implement it fully ([Standing in](#standing-in-for-the-drone)): it is on
  by default for the player.
- Stand-in off: the character is not carried with the drone. It stays at
  the piloting spot as itself, whatever the distance (the world may then
  load less far from it, and that's the player's call).
- Pose off: the character keeps the game's idle animation, also as a
  stand-in. (In the pilot view it does either way.)
- The overlay only shows what the game supports; a game that doesn't call
  `fpv_pilot_set_support` shows no Pilot section.

## Damage

Make everything that looks like it could damage a prop damage it. That is
the rule for every integration, as on a real quad. `fpv_drone_damage_props`
damages the video transmitter as well (all of `amount` with motor -1, a
quarter of it for one prop), and libfpv's own hard hits (over 5 m/s) do too:
a damaged VTX loses up to 20 dB of link budget, so the picture breaks up
much closer to the pilot, until `fpv_drone_repair`. Every hit, damage on or
off, also shakes the analog picture for a moment.

- **Surfaces.** Lava, fire, saws, fans, spinning blades: give their
  triangles `FPV_MATERIAL_KILLS_PROPS` (or return such a material from the
  raycast callback). A prop touching one breaks. Water and other liquids
  are better not solid at all (below).
- **Everything libfpv can't see.** Fire and flames (also a burning car or
  a molotov's area), water volumes and the sea, bullets
  and shotgun pellets through the props, melee hits, explosions (with or
  without a warhead), a helicopter's rotor: call
  `fpv_drone_damage_props(drone, motor, amount)`, with the prop that was
  hit (the one nearest to the hit point, from `frame.motors[i].position`)
  or -1 for all four. A bullet through a prop: about 0.5 to 1 on that prop.
  Fire: about 0.5 per second on all four, every frame
  (`0.5 * frame_dt`); water: per prop, below. An explosion: 1 on all four within its radius.
- **Water and other liquids: let the drone in.** A real quad doesn't
  bounce off a lake: it goes in, and its props stop working. So leave water,
  mud, quicksand, slime and the like out of the collision (out of your
  surfaces and the raycast callback's hits) and do it from the game, every
  frame, with the previous `fpv_frame`:
  - **Drag.** While the drone's centre (`frame.position`) is under the
    surface, hold it back: `fpv_drone_push(drone, dv, 0)` with
    `dv = -frame.velocity * (1 - exp(-k * dt))`. With k about 6 per second
    a dead quad sinks at about 1.6 m/s, one at full throttle still climbs
    out, and a dive into the water stops within a metre or two instead of
    on an invisible floor. Thicker liquids take a bigger k.
  - **Damage per prop.** For each motor, the hub in the world is
    `frame.position + rotate(frame.rotation, frame.motors[i].position)`;
    when it is under the surface, `fpv_drone_damage_props(drone, i,
    rate * dt)`. About 1 per second for water (a whole prop in a second):
    a drone that only dips its tail loses the rear props, one that lands
    flat on the water loses all four, one that skims over it keeps them.
  - **The surface height.** Most games have a query for it (the water
    level at x, y; the camera's depth under water), or their water is a
    plane or a box with a top. Look it up at each hub, or once at the
    drone's x, y when the water is flat.
  - **Check that the query sees every kind of water.** Open worlds often
    keep the sea, lakes and rivers apart, and one query may know only some
    of them. Red Dead Redemption 2's `GET_WATER_HEIGHT` alone never
    reported the water a drone flew into, so the drone took no water
    damage at all, and nobody noticed until a player did. rdr2-fpv now asks
    several queries in turn (the vertical and segment water probes, a shape
    test against river water, the water height). Fly into the sea, a lake
    and a river before you call water done, and log the moment the drone
    goes in, with the surface height and the query that found it.
  - Hot or burning liquids (lava): keep the floor and damage the props near
    it instead (a prop within a few tens of centimetres, about 2 per
    second), since nothing should sink into lava either.
- **Don't check the setting.** The player can make the drone immune
  (F8 > Fly > "Props, motors and VTX take damage" off, `FPV_SIM_NO_DAMAGE`):
  libfpv then ignores all of it, including `fpv_drone_damage_props`. The game
  always calls it.
- Effects that are only the game's (sparks, smoke, sound) can still play
  when the drone is immune.
- **Respawns are safe.** After `fpv_drone_repair` or `fpv_drone_reset` the
  drone takes no prop damage for 0.25 s, from surfaces or from
  `fpv_drone_damage_props`. A respawn key that repairs then resets a drone
  sitting in water gives a whole new drone, even though the simulation
  steps between the two calls and the game's own damage checks still see
  the old spot for a frame. Keep calling the damage every frame as usual.

## Cheats

For a game where the drone is part of the rules: each drone is spent, and a
mission is flown with what the player has. Most games don't need this. A
game that never calls `fpv_cheats_set_support` plays with cheats always on,
ignores the saved choice, and never shows the checkbox.

```c
fpv_cheats_set_support(FPV_CHEATS_SUPPORTED);  /* once, after fpv_global_init */
...
if (key_pressed(R)) {
    if (fpv_cheats_enabled()) respawn_drone();
    else fpv_overlay_show_notice(FPV_OVERLAY_NOTICE_NO_RESPAWN);
}
if (key_pressed(F7) && flying && !fpv_cheats_enabled()) {
    abandon_drone();  /* no putting a drone away in the field */
    fpv_overlay_show_notice(FPV_OVERLAY_NOTICE_ABANDONED);
}
```

F8 > Fly then shows **"Enable cheats"**. It is off by default and saved in
`settings.json` (so it follows the player to other games that have cheats).
While it is off, libfpv keeps the flight real, whatever the player chose
before:

- props, motors and the VTX take damage, the battery drains, the RC link is
  simulated, the wind blows at the weather's strength (1x) and gravity is
  at least the game's (the player may still raise it above 1x, never lower);
- the video feed's noise and resolution effects are on, where the game draws
  the feed;
- no replay while the drone is armed (`fpv_replay_play` returns
  `FPV_ERROR_BUSY`): playing one holds the drone, a pause by another name.
  Flying with a ghost (`fpv_replay_ghost`) stays allowed. Flights flown
  with cheats on at some moment are marked (`FPV_RECORDING_CHEATS` in
  `fpv_recording_info.flags`): a game whose ghosts are races can refuse
  them;
- the overlay offers no Repair, Respawn or Pause, no time scale, no
  collision view, and no change of quad or preset while a drone is out;
- its hints (crashed, upside down, battery empty, signal lost) tell the
  player to dispose of the drone and launch a new one, instead of pressing R.

The player's own settings are kept, shown greyed out with the value in
effect, and come back when cheats are turned on. The audio views (auto,
drone, pilot) stay free.

**The game's part.** Read `fpv_cheats_enabled()` (cheap, any time after
`fpv_global_init`) wherever a rule of yours depends on it:

- No respawn or repair key. Show `FPV_OVERLAY_NOTICE_NO_RESPAWN` when the
  player presses it: the toast says why and what to do instead.
- **Abandon instead.** The launch key (F7) while flying, and holding the
  respawn key (R), abandon the drone: it disarms and drops, and the wreck
  stays in the world until the level changes, with no radio link (delete
  the libfpv drone and keep a model of your own there). Show
  `FPV_OVERLAY_NOTICE_ABANDONED` each time: the toast says where the drone
  went and that the launch key launches a fresh one, from where the pilot
  stands now. F still takes the goggles off with the drone kept, and F7
  from that pilot view goes back to it. How many drones the player has is
  up to the game.
- No moving the pilot to the drone (Y), and no chase view.

`fpv_cheats_set_enabled` sets and saves the choice, for a game's own menu or
console.

**Multiplayer (not built yet).** The checkbox is each player's local
setting, so a multiplayer game must not trust it blindly. The plan: the game
sends each player's `fpv_cheats_enabled()` to the server (and from there to
the other players) when they join and whenever it changes. The server then
either refuses a player who has cheats on, or allows cheats for the session;
which one is the server's setting. libfpv does no networking: the game
carries the state. Until a game does this, treat libfpv cheats as
single-player only.

## Kamikaze

> **Off by default, never advertised.** Every libfpv has the kamikaze
> feature, hidden and disabled until the game asks for it. Don't turn it on
> by default in a game integration or in its release builds, and don't
> mention it in a README, install guide, mod page, store page or changelog,
> unless the integration's maintainer decided to.

For kamikaze (strike) FPV, pass `FPV_INIT_KAMIKAZE` (since 1.13.0) to
`fpv_global_init`:

```c
cfg.flags |= FPV_INIT_KAMIKAZE;
```

The drone can then carry a warhead, and the "Kamikaze" section of
`libfpv.h` works. There is one `libfpv.dll`, one `libfpv-server` and one
runtime for every game: nothing to build differently, and the game can
decide at each start (a setting, a build option of its own).

Without the flag there is no Kamikaze tab, no bomb and no bomb switch, even
when the player set them up in another game that shares the data folder
(those settings are kept for that game). The `fpv_kamikaze_*` functions
return `FPV_ERROR_NOT_ENABLED`, and `fpv_kamikaze_is_installed` and
`fpv_kamikaze_next_detonation` return 0. To turn it on or off later, call
`fpv_global_terminate` and `fpv_global_init` again.

A game that loads `libfpv.dll` at runtime and may meet one older than
1.13.0 checks for the export `fpv_kamikaze_next_detonation`: without it,
play without the kamikaze feature.

`FPV_INIT_KAMIKAZE_PROMOTE`, also off by default, is for a mod without the
feature that has a separate Kamikaze version: the overlay shows a Kamikaze
tab that only says where to get it. `FPV_INIT_KAMIKAZE` wins over it.

### Moving a game from a kamikaze build of libfpv

Before 1.13.0 the feature was a separate build (`-DLIBFPV_KAMIKAZE=ON`)
with another `fpv_frame` layout. To move:

- Build libfpv without the option (it only prints a warning now), drop the
  `LIBFPV_KAMIKAZE` definition from the game, and pass `FPV_INIT_KAMIKAZE`.
- Rename `fpv_kamikaze_poll_detonation` to `fpv_kamikaze_next_detonation`.
  The old name is gone, so a game built for the old layout doesn't take the
  new DLL for its own. If one ticks anyway, `fpv_drone_tick` returns
  `FPV_ERROR_ABI_MISMATCH` (except for games built with 1.10.0, whose frame
  has the size of today's).
- `fpv_frame.channels` always has 10 channels. Read the bomb switches from
  `fpv_kamikaze_get_state` (`FPV_KAMIKAZE_BOMB_SWITCH`,
  `FPV_KAMIKAZE_EXPLODE_SWITCH`). A game that flies the drone itself passes
  up to `FPV_INPUT_CHANNEL_COUNT` (12) channels to `fpv_input_set_channels`.
- Remove the check that refused a `libfpv.dll` "of the other kind", in the
  game and in its deploy script, and any `libfpv-server-k.exe`: the plain
  `libfpv-server.exe` does it all.

### The switches


| Switch | Channel | Keyboard | Gamepad |
|---|---|---|---|
| Bomb arm | AUX7 | K (toggle) | West / X / Square (toggle) |
| Explode | AUX8 | X (hold) | right shoulder |

The bomb is not installed by default: until it is, the drone flies like in
any other game (no extra weight, no warhead OSD, the bomb switches do
nothing). The player installs it in the overlay (F8 > Kamikaze > "Bomb
installed"), or the game calls `fpv_kamikaze_set_installed(1)` (a
kamikaze mission, a drone picked up). The choice is per quad (preset) and
saved in `settings.json`: it applies to the current quad, switching quads
applies that quad's own choice, and a new, respawned or repaired drone of
the quad carries it too. A game that decides per mission sets it each time
it spawns the drone.

The motors only arm with the bomb switch off. Take off, flip it, and the
warhead is live (OSD `!ACTIVE!`; with an arming delay set, `ARMING 3` first).
While it is live, Betaflight's crosshairs and artificial horizon are hidden
(if the player has them on) and libfpv draws an aiming dot in the OSD's
centre, also with the OSD disable switch on. Any touch then lights the
fuse, even a light tap on the ground, and so does the explode switch. With
the bomb switch off nothing explodes.

A lit fuse (`FPV_WARHEAD_IGNITING`) is not yet the blast. The motors are
cut at once (no sound, no last-moment escape; the drone still falls and
bounces), the OSD is cleared to `!...BOOM...!` in the middle, like
Betaflight's own `ARMED` screen and also with the OSD disabled, and the
blast follows after the ignition delay: 75 ms by default, 0 to 1000 ms in
F8 > Kamikaze (`ignition_delay`, in seconds, in `fpv_kamikaze_config`).
Nothing stops it, the switches included. The video keeps working during
that time, so with the video feed's noise on, the impact's jolt shakes the
`!...BOOM...!` picture like any other hit. The detonation event comes at
the blast, at the drone's position then (an impact point moves along with
the drone). `fpv_kamikaze_detonate` blows it up at once, also while it
burns. 0 ms gives the blast on the impact itself, as before. The warhead
weighs something (by default 60 % of the quad), so a loaded drone climbs
and turns slower.

All kamikaze settings are in the overlay's own tab, F8 > Kamikaze (only with
`FPV_INIT_KAMIKAZE`): the bomb, the arming delay, the impact fuse, the ignition delay, the payload,
the warhead OSD line, the ending (below) and a **Bomb switches** setup.
That one works like the radio setup in F8 > Radio but binds only AUX7 and
AUX8, on a radio that is set up already, and merges them into
`radio_mappings.json` without touching the other bindings. The main radio
setup never asks for the bomb switches (a new full setup keeps the bomb
switches that still fit). Keyboard and gamepad keep their fixed keys.

### What the game does

libfpv tells the game what happened and leaves the consequences to it:

```c
fpv_detonation d;
d.struct_size = sizeof d;
while (fpv_kamikaze_next_detonation(&d)) {
    play_explosion(d.position);               /* host coords */
    damage_around(d.position, d.object_id);   /* object_id: a direct hit on a surface object */
    /* then one of the endings below */
}
```

While destroyed (`frame.flags & FPV_DRONE_DETONATED`), the wreck sits frozen
where it exploded, the props are broken, `frame.video` reports no signal,
the OSD is blank (whatever the OSD disable switch), and
the drone does not arm. Don't draw the drone model.

Then comes the **ending**, which the player chooses in F8 > Kamikaze (saved
in `settings.json`). Read it from `fpv_kamikaze_get_config(&c)` at the
moment `fpv_kamikaze_next_detonation` returns the detonation:

1. **View** (`c.ending_view`), what the screen shows:
   - `FPV_KAMIKAZE_VIEW_SIGNAL_LOST` (default): the FPV view, with full
     static while `FPV_DRONE_DETONATED` is set and a blank OSD, like a
     real lost feed. When the player has the video noise on
     (`frame.video_feed.flags & FPV_VIDEO_FEED_NOISE`), the feed already
     is that static: the link reports no transmitter, and
     [the video feed](#the-video-feed) draws the receiver's own snow (grey,
     streaked along the lines, no sync). Keep drawing the FPV view through
     it then, and paint your own static only while the noise is off.
     Consider hiding the game's own UI
     too, as while `FPV_DRONE_OSD_DISABLED` is set
     ([OSD disable switch](#osd-disable-switch)), so the screen shows only
     the static.
   - `FPV_KAMIKAZE_VIEW_CUTSCENE`: the game camera shows the explosion from
     another angle (an external shot of the blast).
2. **Duration** (`c.ending_duration`, 0..30 s, default 2): how long the view
   shows. 0 skips the view for Respawn and Recall: they happen right after
   the blast.
3. **Then** (`c.ending_then`), what the game does when the time is up:
   - `FPV_KAMIKAZE_THEN_RESPAWN` (default): `fpv_drone_repair(drone)` and
     `fpv_drone_reset(drone, spawn, rot)`, the next drone at the spawn.
   - `FPV_KAMIKAZE_THEN_RECALL`: end the flight, put the drone away, and
     give control back to the pilot (the character on foot, in a game that
     has one).
   - `FPV_KAMIKAZE_THEN_NOTHING`: keep the view on screen until the player
     acts. The view shows and stays whatever the duration, also with 0 s.

**The player's own commands work at once during the view**, timed or held:
their respawn, recall, and "Move <pilot> here" (Y, see [Input](#input))
cancel the timer and replace step 3. Never make the player wait for the
ending to finish.

libfpv never times the ending: the game does, with its own clock, so the
view pauses with the game (a pause menu stops the countdown). Keep the
values the game read at the detonation; the player may change the setting
during the view, which only counts for the next one.

**Declare what the game can do**, once at startup after `fpv_global_init`:

```c
fpv_kamikaze_set_ending_support(
    (1u << FPV_KAMIKAZE_VIEW_SIGNAL_LOST) | (1u << FPV_KAMIKAZE_VIEW_CUTSCENE),
    (1u << FPV_KAMIKAZE_THEN_RESPAWN) | (1u << FPV_KAMIKAZE_THEN_RECALL) | (1u << FPV_KAMIKAZE_THEN_NOTHING),
    FPV_KAMIKAZE_VIEW_SIGNAL_LOST, FPV_KAMIKAZE_THEN_RESPAWN);  /* the game's defaults */
```

The overlay then only offers those choices, and a saved choice the game
can't do reads back as the game's default (the saved choice itself is
kept, so it comes back where it is supported). A supported saved choice
always wins over the default. Not calling it means everything is
supported, with the defaults signal lost, 2 s, respawn. Signal lost and
Nothing need nothing from the game, so libfpv always allows them. A game
without a character to hand control back to leaves out Recall.

`fpv_drone_repair` always gives a new drone with a new, safe warhead. If the
pilot's bomb switch is still on, it must be turned off before the new
warhead can arm, so a respawn never starts with a live bomb.

The standalone example supports both views and then Respawn (the
default) or Nothing (it has no pilot to recall to); R respawns at any time, also
during the view. `fpv_standalone --kamikaze [--view signal|cutscene] [--duration S]
[--then respawn|nothing]` sets the ending as the overlay would, and
`fpv_standalone --kamikaze-demo` flies a scripted strike that checks every
rule and the ending options (no view, a held view, an early respawn that
cancels the timer), and exits 1 on failure.

### Tuning

`fpv_kamikaze_set_config` sets the arming delay (default 0, none), the contact fuse threshold
(`min_impact_speed`, default 0.25 m/s), the payload (`payload_mass` kg and
`payload_drop` below the frame, -1 = automatic), the ending
(`ending_view`, `ending_duration`, `ending_then`) and `FPV_KAMIKAZE_NO_OSD`.
Players edit the same values in the overlay (F8 > Kamikaze), and both are saved
in `settings.json`, so only set them at startup if the game must override
the player (a mission with a fixed payload, for example).
`fpv_kamikaze_get_state` reports the warhead state and the payload and
all-up mass for the game's own UI. A quad preset can carry its own default
payload:

```json
"payload": { "mass": 0.8, "drop": 0.04 }
```

Without `FPV_KAMIKAZE_NO_OSD`, the warhead state is part of `frame.osd`:
it is Betaflight's "Custom message 1" element, at the bottom left by
default. Without `FPV_INIT_KAMIKAZE` that element stays empty, even when the
player's (shared) configuration shows it. Players move or hide it like any other element, in the overlay
(F8 > OSD > "Bomb status") or in the Betaflight Configurator's OSD tab,
and other elements, the post-flight stats and the OSD disable switch
cover it as they do on a real quad. With the flag, the game draws its own,
from `fpv_kamikaze_get_state`.

### Cheats in a strike game

With cheats ([Cheats](#cheats)) and `FPV_INIT_KAMIKAZE`:

- While cheats are off, the ending's cutscene view is not offered:
  `fpv_kamikaze_get_config` reads `FPV_KAMIKAZE_VIEW_SIGNAL_LOST` instead of
  the cutscene. The player's choice comes back with cheats on. The ending's
  respawn stays: the blast spent the drone, so the drone that follows is a
  new one (like launching one after an abandon), not a repair. Respawn it
  when `ending_then` says so, whatever the cheats. The hints offer blowing a
  dead drone up as well as abandoning it.
- `FPV_CHEATS_BOMB_ALWAYS` (with `FPV_CHEATS_SUPPORTED`): while cheats are
  off, every quad carries the warhead. "Bomb installed" is locked on, and
  `fpv_kamikaze_is_installed()` reads 1. Use it in a game whose drones are
  all strike drones.
- `fpv_kamikaze_set_bomb_switch_setup(1)`: the bomb arm and explode switches
  (AUX7, AUX8) become part of the general radio setup, so the player can't
  forget them. The full setup in F8 > Radio asks for them after the flight
  switches. A radio whose flight switches are set but whose bomb switches
  aren't shows as needing setup: a prompt in F8 > Fly and a hint
  (`FPV_OVERLAY_NOTICE_BOMB_SWITCHES`). The player finishes either the
  bomb switch setup (F8 > Kamikaze) or the full one, which now includes
  them.

## Game controls

Most games give the pilot something to do besides flying: open a door, fire,
grab, change the camera. Put those on `fpv_controls_set` rather than reading
keys yourself. The pilot then gets them on the radio as well as on the
keyboard and gamepad, which is the point: a real FPV pilot keeps both hands
on the sticks.

```c
fpv_control_desc c[2] = {0};
c[0].struct_size = sizeof c[0];
c[0].id = 1;
c[0].name = "portal2.fire_blue";      /* stable and unique across games */
c[0].label = "Fire blue portal";
c[0].kind = FPV_CONTROL_INSTANT;      /* once per press (the default) */
c[0].key = 'Q';
c[0].gamepad_button = FPV_GAMEPAD_LEFT_TRIGGER;
c[1] = c[0];
c[1].id = 2;
c[1].name = "portal2.grab";
c[1].label = "Grab";
c[1].kind = FPV_CONTROL_SWITCH;       /* on or off; a key press flips it */
c[1].key = 'G';
c[1].gamepad_button = FPV_GAMEPAD_LEFT_SHOULDER;
fpv_controls_set(c, 2);               /* once, after fpv_global_init */

/* every frame */
uint32_t presses;
fpv_control_poll(1, &presses);
for (uint32_t i = 0; i < presses; i++) fire_blue();
bool grab = fpv_control_poll(2, NULL);
```

- **Act on presses, not on the state, for one-shot actions.** The state is
  read at the simulation's 1 kHz, so a tap shorter than a game frame still
  counts once in `presses`.
- The player binds them in F8 > Radio > "Set up game controls" (all of them,
  one after the other, each one optional) or one by one in F8 > Controls,
  where the keys can be changed too. The setup only offers switch positions
  and buttons that the flight modes and the other controls don't use. Several
  controls can share a 3-position switch, one per position, as the flight
  modes do.
- **Say what kind each action is.** `INSTANT` (the default) is an action
  that happens at the moment of the press, and holding does nothing more:
  fire, use, jump, take a photo. `HOLD` acts for as long as it is held: a
  winch, a boost, zoom. `SWITCH` is on or off: a light, a mode.
- The player picks a button or a switch for each in the setup ("It's a
  button" box). An `INSTANT` control on a radio push button does it on each
  press. On a 2- or 3-position switch it does it on each flip, to ON and
  back to OFF, so the pilot never flips a switch back for nothing:
  `presses` counts both flips. A `HOLD` control on a switch acts while it
  is ON.
- A `SWITCH` control on a radio switch follows the switch; on a key, a
  gamepad button or a radio push button, each press flips it. The first
  reading of a radio switch is where it is, not a press, so a switch left on
  doesn't fire anything when the game starts (for every kind).
- The bindings are saved in `radio_mappings.json` under each radio, by
  `name`. A new full radio setup keeps the ones that still fit. Every game's
  controls stay in the file, so pick names that can't clash
  (`"<game>.<action>"`) and never rename them.
- Keys only count while the overlay is closed. The keys of libfpv's own
  controls (`libfpv.*`: Save flight, the flight profiles) also count only
  while a drone is out and the view isn't `FPV_VIEW_PILOT`, so the player
  can give them letters the character walks with, and not while the
  keyboard flies when the key is one it flies with (W A S D...). Your
  controls' keys always count, as your game decides. Choose default keys that the
  keyboard fallback doesn't fly with (W A S D, the arrows, Enter, B, T) and
  that the standard libfpv keys don't use (F, Y, F7, F8), and gamepad buttons
  other than SOUTH, EAST and NORTH.
- They never reach Betaflight: they are not AUX channels, and the
  Configurator's Modes tab doesn't see them.

## Replays

libfpv records every flight on its own and saves it once the drone has
stayed disarmed for 15 s (armed again sooner, after a crash, it is the same
flight), from 2 s before it armed to 1.5 s after the disarm, into
`<data_dir>/recordings/<host_name>/`, the integration's
[short name](#the-about-tab-host_title-host_name-host_build-host_url). Listing or opening the flights
(`fpv_recording_count`, `fpv_recording_open(NULL)`, F8 > Replay) saves a
flight that is waiting at once, so the one just landed is always there. Past a size limit (200 MB by default)
the oldest flights go; the ones the player keeps are apart from it, never
deleted and not counted. A flight is saved whole however long it is (what
of it no longer fits in memory waits on disk until it ends). The player
plays them in F8 > Replay, as the goggles showed them (the DVR) or through a
**free camera** flown around the drone. libfpv adds a "Save flight" control to the game's controls
(`libfpv.save_flight`; names starting with `libfpv.` are libfpv's own, and
`fpv_controls_set` refuses them).

The player can keep several **flight profiles** (F8 > Fly): the drone, the
simulation options, the camera and the sound, switched together from the
overlay, a key or a radio switch (controls named `libfpv.flight_profile.*`,
there once the player has two profiles). A game needs nothing for them, but the
drone and these options can change between two ticks. What the game sets itself
(`fpv_drone_set_preset`, `fpv_sim_set_options`, `fpv_audio_set_volume`...)
changes the active profile only.

A replay plays through `fpv_drone_tick`: while one plays, the simulation is
paused and the frames come from the recording, with
`FPV_DRONE_REPLAY` set. The game keeps drawing what the frame says, as it
does live, and does five things.

**1. Treat replay frames as pictures, not as the flight.** The drone isn't
there. Don't run game logic on a replay frame: no damage to things it
passes, no pickups, no portal or cargo reactions (`portal_passes`,
`impacts` and the rest are the recorded ones). Impacts may still make their
sound and dust. Hold the game's own world still while a replay plays (its
AI, its traffic, its clock), as libfpv holds the drone's, so the flight
goes on from where it was when the replay stops:

```c
fpv_drone_tick(drone, dt, &frame);
if (frame.flags & FPV_DRONE_REPLAY) {
    /* draw the drone, the camera and the OSD from frame as usual;
       the world stays where it was (or as recorded: below) */
} else {
    game_world_step(dt);
    apply_impacts_to_game(&frame);
}
```

Pass replay frames through every check the game makes on live ones.
`frame.sim_time` in a replay is the recording's clock, which can be far
behind the live one: a flight recorded before the current launch has
older times than anything the live drone has given since. A filter such
as "skip frames until the sim clock is 50 ms past the launch" (the stale
first frames of [Spawning](#spawning-flights-and-the-world-around-the-drone))
then drops the whole replay, and the screen keeps the last live frame:
the parked drone's view, under the OSD. Apply such filters to live frames
only (GTA SA had this: replays worked until the next launch).

`FPV_DRONE_PAUSED` is set while the player pauses a replay;
`fpv_is_paused()` stays the game's own pause.

Show the drone's view when a replay starts. The player starts one from
F8 > Replay whatever the game shows, the pilot view (**F**) included, and
the game's own camera on a held world is a still picture they can't leave:
switch to the drone's view (the one the player had, FPV by default) as
soon as `FPV_DRONE_REPLAY` appears, and back to the pilot view when it ends
if that is where it started.

The game's views work as live. The pilot view (**F**, `FPV_VIEW_PILOT`)
shows the replayed drone from the game's camera on its character, and the
sound follows the view the game shows now, not the one recorded: onboard
in FPV and chase, from the pilot in LOS, from the game's listener (its
camera) in the pilot view. The character is wherever the player is now, not where they
stood in the flight (the LOS view uses the recorded spot). Don't do
**Y** (move the pilot to the drone) on a replay frame: the drone there is
a recording.

**2. Draw `frame.camera` as it is.** It is the goggles' camera, with its
lens in `distortion_k1/k2/zoom` (apply it as on the FPV view: [Lens
distortion](#lens-distortion)), the OSD and the video feed as they were
seen, or the free camera.

`frame.camera_kind` is `FPV_CAMERA_FREE` when the player flies a free
camera around the replay ("noclip"). The drone isn't where the camera is:
draw the drone, as on the chase view. Its picture is clean: the OSD is
blank, `FPV_DRONE_OSD_DISABLED` is set and `frame.video_feed.flags` is 0,
so draw no feed effects or lens over it. libfpv hears it from the free
camera, as from a pilot standing there (`FPV_DRONE_HEARD_FROM_PILOT` is
set): leave the listener alone. The free camera moves on the
player's sticks and on the keyboard and mouse: keys go through
`fpv_input_key` as always (W A S D, Space up, Ctrl down, Shift faster,
Alt slower),
and while the free camera is on screen and the overlay is closed, capture
the mouse (hidden, relative: `SDL_SetWindowRelativeMouseMode`, the Pointer
Lock API, the game's own mouse look) and send its motion to
`fpv_input_mouse_look(dx, dy)` in pixels:

```c
int look = (frame.camera_kind == FPV_CAMERA_FREE) && !fpv_overlay_wants_input();
set_mouse_captured(look);
/* on each mouse motion event: */
if (look) fpv_input_mouse_look(event.dx, event.dy);
else fpv_overlay_mouse_move(event.x, event.y);
```

**3. The game's state that moves.** A replay shows the drone as it flew,
but the lift it flew through, the train it chased or the time of day are
the game's. Hand libfpv what a replay needs to show them, every frame or
when it changes, before `fpv_drone_tick`, and read it back while a replay
plays:

```c
/* live */
struct lift_state ls = { lift_height, door_open };
fpv_record_host_data(TAG_LIFT, &ls, sizeof ls);   /* a tag of the game's */
fpv_drone_tick(drone, dt, &frame);

/* in a replay (frame.flags & FPV_DRONE_REPLAY) */
struct lift_state rs;
if (fpv_replay_host_data(NULL, 0, TAG_LIFT, &rs, sizeof rs) == sizeof rs)
    draw_lift(rs.height, rs.door_open);
```

The data is opaque to libfpv and up to 64 KiB per tag and frame. Keep it
small (a few numbers per moving thing near the drone) and version it
yourself: an old recording comes back with what the game sent then.
`fpv_record_set_level("Docks")` names where the flight is, for the list.

The game's own **sound effects** belong there too. A held world plays none
of them: the coin the drone flew through, the door it opened, the enemy it
hit are silent in the replay (the drone's own sound and the music still
play). Record the sounds the game started in that frame (which sound, and
what made it: an object to follow, or where it was) with the frame's data,
and start them again when the replay reaches a new recorded frame, from the
object drawn there. Not on a seek or while paused; in fast forward, play
those of the frames it went past, as far as they are still in the data.

**4. The ghost.** "Fly with it" (`fpv_replay_ghost`) plays a recording
*next to* the live drone instead: the simulation runs, the frames are live
ones (no `FPV_DRONE_REPLAY`), and `frame.ghost` holds the recorded drone
while `ghost.active` is set: its position, rotation, velocity, motor speeds
and prop damage. Draw a second drone there, see-through or tinted so it
doesn't pass for a real one, and with no collisions: it isn't in the
simulation. `fpv_drone_reset` (a respawn) starts it again from the
beginning, so the player races it from the start.

**5. The world under the live drone and the character.** An open world
that streams its collision around a focus (`SET_FOCUS_POS` in the RAGE
games, the streaming centre elsewhere) loads the world around the replayed
drone, which may be far from the live one. By the time the replay ends,
the ground under the live drone and under the pilot character may be gone,
and both fall through the map (rdr2-fpv: the drone and the character
fell through a street after a replay about 400 m away).

- **libfpv holds the live drone.** If a ray down found ground under the
  drone when the replay started, libfpv holds the drone where it was when
  the replay ends, still, with `FPV_DRONE_WAITING_FOR_GROUND` in
  `frame.flags`, until a ray down finds the ground again. There is no time
  limit: it waits as long as the game takes to load the area. The pilot
  arming lets it go, and so does `fpv_drone_reset` (a respawn). A drone in
  the air when the replay started isn't held. This is the same hold as after
  the overlay's [Respawn](#spawning-flights-and-the-world-around-the-drone)
  and needs the same handling: while the flag is on, load the area around
  `frame.position` (move the streaming focus there) and say why the drone
  waits.
- **Hold the character yourself.** libfpv doesn't know where the game's
  character stands. While a replay plays and while the flag is on after
  it, keep the pilot character (and a stand-in, if the game leaves one at
  home) where it is: freeze its position (`FREEZE_ENTITY_POSITION`, gravity
  off, or the engine's equivalent) so it can't fall while its ground
  isn't loaded, and let it go when the flag clears. If it is far from the
  drone, also load the area around it before you let go.

**The game's own replay UI.** A game with a replay editor of its own
(cuts, free cameras, slow motion through its own clock) reads recordings
without playing them: `fpv_recording_count`, `fpv_recording_path`,
`fpv_recording_open` (`NULL` = the last flight), `fpv_recording_get_info`
and `_get_marker` (arm, disarm, impacts, crashes, portals) for a timeline,
and `fpv_replay_sample(rec, t, &options, &frame)` for the frame at any
time, through the goggles or the free camera (`fpv_replay_options_defaults`
gives the player's). Nothing in libfpv changes while it samples. With
`FPV_CAMERA_FREE` a sampled frame's camera is the chase camera: the game's
editor has its own free camera. `fpv_replay_audio_read(rec, t, ...)` gives
the drone's sound from time `t` on, for an editor that plays or exports
it. `fpv_replay_play`, `_stop`, `_set_paused`, `_set_speed` and `_seek`
drive the replay `fpv_drone_tick` plays, as F8 > Replay does.

Notes:
- The recordings are independent of `fpv_frame`'s layout and of the game's
  build: a newer libfpv plays older files. libfpv 1.7.0 to 1.7.2 also had
  an action camera (`frame.action_camera`, `FPV_CAMERA_ACTION`,
  `docs/renderers/fpv_action_*.h`); it is gone, and a game built for those
  still runs (`frame.reserved` keeps `ghost` where it was, a camera of 1 in
  the options is the goggles'). Drop its action camera view when updating. A recording of a newer format is
  refused with a reason (`FPV_ERROR_PARSE`).
- Web builds keep the recordings in the browser's storage with the other
  settings; F8 > Replay has a "Download" button.
- `fpv_record_save` is the "Save flight" control's action, for a game's own
  button: it keeps the flight now (or the last one), apart from the size limit.
- `fpv_recording_rename(path, title, &new_path)` gives a flight the player's
  name (`fpv_recording_info.title`). A named flight is kept, so its file
  name changes: use the new path.
- Each flight has Betaflight's own **blackbox log** next to it when
  `FPV_RECORDING_BLACKBOX` is set in its info: the same path with `.bbl`,
  which Betaflight Blackbox Explorer opens (gyro, PIDs, setpoints, motors,
  eRPM). It is renamed, kept and deleted with the recording. Web builds
  have a "Blackbox" download button for it.

## Portals

For a game with portals or seamless teleporters (two openings that are one),
give libfpv the linked pairs. The simulation then takes the drone through at
its own rate, so a fast drone never stops on the surface around the opening
or shows the wall behind it for a frame.

```c
fpv_portal_link l;
l.a.position = ...;    /* centre of the opening, on the surface */
l.a.rotation = ...;    /* local forward out of the surface, local up = the opening's up */
l.a.half_width = 32;   /* host units */
l.a.half_height = 56;
l.b = ...;
fpv_portals_set(&l, 1);   /* whenever a portal opens, moves or closes; NULL, 0 = none */
```

- Pass only linked pairs. An opening without a partner is just a wall.
- The drone goes through when its centre crosses an opening from the front.
  Its attitude, velocity and spin turn with it, so a drone that dives into a
  floor portal comes out of a wall one flying horizontally, as anything does
  in a portal game. Betaflight gets the new attitude at once.
- The surface around an opening doesn't stop the drone inside it, but its
  frame still hits the rim: a quad wider than the opening can't get through.
- Rays of the raycast callback that hit inside an opening are cast on from
  the linked one, so the world beyond the opening is solid while the drone is
  half way through. The callback needs nothing special. It can (and should)
  keep reporting the wall around the opening as solid.
- `frame.camera` looks through an opening the lens has already passed: the
  lens sits a few centimetres ahead of the centre, so the camera can be on
  the far side before the drone is. Render from `frame.camera` as usual. The
  frame isn't interpolated across a pass.
- `frame.portal_passes` counts the passes of the current drone, and
  `frame.last_portal` says which (link × 2 + the side entered). Play the
  game's own sound or effect when the count changes.

## Pushes and cargo

- `fpv_drone_push(drone, velocity, replace)` changes the drone's velocity at
  once: a launch pad (replace it with the launch velocity), a bouncy
  surface, a gust the game simulates itself (add to it). Attitude and spin
  are kept, and Betaflight flies on from there.
- `fpv_drone_set_cargo(drone, &cargo)` picks something up. Two ways:
  - **On a line** (`line_length > 0`), for picking things up off the
    ground: the cargo hangs from under the frame on a winch line, a body of
    its own that falls, swings, rests and slides on the world (a sphere of
    `radius`). Pass where it is at the pickup as `offset` (drone-local): the
    line starts that long and the winch reels it to `line_length` at
    0.5 m/s, dragging or lifting the cargo to the quad. Only the line's pull
    reaches the quad, through its centre of mass, so the pilot feels the
    weight and the swing while the flight controller keeps its authority.
    Draw the object at `frame.cargo_position` (`frame.cargo_flags` has
    `FPV_CARGO_LINE_TAUT` while it is lifted or dragged), and give it back
    to the game with `frame.cargo_velocity` when it is dropped. Leave the
    game object out of your raycast callback's results: libfpv probes the
    world around the cargo as it does around the drone.
  - **Rigid** (`line_length` 0): strapped to the frame. Its mass and
    inertia add to the quad's, and its sphere at `offset` collides as part
    of the quad. Keep it small and close to the centre: a big sphere or a
    long offset adds enough inertia to make the quad unflyable, and a
    sphere that starts inside the ground pushes the quad the wrong way
    (libfpv doesn't move the drone). Portal 2 FPV first carried cubes this
    way and the quad went out of control at the pickup; the line fixed it.
  Its impacts come with `motor_index` `FPV_IMPACT_CARGO`. A new drone
  carries nothing. With 1 kg rigidly under a 5" freestyle quad, a
  full-throttle climb is about a third of the bare quad's.

## Gravity

libfpv's gravity is 9.81 m/s² along the coordinate system's down. A game
whose gravity points elsewhere, or is stronger or weaker, gives it with
`fpv_world_set_gravity(g)` (host units / s², NULL for the default):

- **A planet.** Gravity towards its centre at the drone, every frame before
  `fpv_drone_tick`: `g = normalize(centre - frame.position) * 9.81 m/s²` in
  host units. libfpv takes it as constant over a frame, fine as long as the
  planet is much bigger than a frame's flight.
- **The Moon, a low-gravity level.** Set it once.

The drone falls along it, its accelerometer feels it (angle and horizon mode
level to it, as a real quad's would), a cargo hangs and falls along it,
the ground is what faces against it (the keyboard's automatic hover, "on the
ground"), `frame.altitude` is measured along it, and the chase and
line-of-sight cameras keep their up against it.
GPS and the barometer still measure height along the coordinate system's up.
Spawn and `fpv_drone_reset` take the rotation you give: give a planet's
drone its local up, or it starts tilted.

The player can scale it for each drone (F8 > Drone > Gravity feel, 0.5x to
2x, saved in `settings.json`), for a quad that feels too floaty. Keep giving the game's
real gravity: libfpv applies the factor on top. With cheats off
([Cheats](#cheats)) the factor can only be 1x or above.

## The About tab: `host_title`, `host_name`, `host_build`, `host_url`

> **`host_url` stays empty until the user gives you the exact link.**
> Don't build it from the mod's name, the game's name, a GitHub user name
> or a guessed repository: the mod's repository may not exist yet, may be
> private, or may live somewhere else, and a wrong link in F8 > About sends
> players' bug reports to a 404. A guessed
> `https://github.com/<user>/<game>-fpv` was shipped this way in the MW2
> integration and returned 404. A URL you found yourself (a README, a mod
> page) is a suggestion to put to the user, not a value to fill in. Leave
> the field empty (`NULL` or `""`, which hides the line), note it as an
> open item in the mod's journal, carry on with everything else, and ask
> the user for the link in your final report. An unknown URL never blocks
> anything else. When the user gives one, check that it loads
> (`curl -sSL -o /dev/null -w '%{http_code}' <url>` gives 200) before
> using it, and tell them if it doesn't.

F8 > About shows libfpv's build (version, commit, dirty flag, dates,
platform and compiler, the Betaflight and SimITL commits) and the
integration's own, and a "Copy build info" button copies all of it for a
bug report. libfpv fills in its own part. The game's part comes from four
fields of `fpv_global_config`. **Fill in all four**: a report that names
libfpv's commit but not the mod's can't be reproduced.

```c
cfg.host_title = "libfpv for Grand Theft Auto IV";  /* the mod, as players know it */
cfg.host_name  = "gtaiv-fpv";                       /* short name: the recordings folder */
cfg.host_build = "build-42 (3f2a9c1e7b0d, dirty)";  /* CI build number + full or short commit */
cfg.host_url   = "https://libfpv.com/games/gtaiv";  /* ONLY the exact link the user gave; else leave empty */
```

- `host_title` is the mod's full title and follows "Label the mod
  `libfpv` inside the game" below: `libfpv for <the game's full name>`.
  The About tab shows it as the integration's name.
- `host_name` is the integration's **short name**, `<game>-fpv` in lower
  case, letters, digits and `-` only (`sm64ex-fpv`, `gtavc-fpv`,
  `gtasa-fpv`, `rdr2-fpv`), never the long title: libfpv saves the flights
  in `<data_dir>/recordings/<host_name>/` and stores it in each recording
  (`fpv_recording_info.host_name`), and a title there gives folders like
  `libfpv-for-Grand-Theft-Auto-Vice-City`. Keep it stable: changing it
  later leaves the player's earlier flights in the old folder. Builds of
  one integration whose flights play in each other (another platform or
  port of the same game: same map, units and host data) share the name,
  so their recordings are interchangeable; builds whose flights don't
  (another game version with another map, other host data) get different
  names.
- `host_url` is where players get the mod and report bugs: only the exact
  link the user gave, checked to load. See the rule at the top of this
  section; until then it is empty.
- `host_build` is free text, so put everything that tells your build
  apart: the CI build number (`build-<n>`, from the CI's run number; `dev`
  for a local build), the mod's commit (`git rev-parse HEAD` at build time,
  not at configure time, so a new commit shows without re-running the
  configure step), whether the tree was dirty and, if it matters, the game
  version it targets: `build-42 (3f2a9c1e7b0d) for BeamNG.drive 0.38`.
  Generate it in the mod's build. Don't type it in by hand: hand-typed
  versions go stale.
- **No semantic version for an integration.** Don't give a mod a
  `1.4.0`-style version: not in `host_build`, `VERSIONINFO`, the build
  scripts, tags, release names or file names. Only libfpv itself is
  versioned that way, because other code depends on its API and ABI.
  Nothing depends on a mod, so a version number there is only something
  to bump by hand on every release, and it is forgotten and goes stale.
  The commit says exactly what was built, and the CI build number orders
  the releases. Without CI, the commit alone is enough. If a mod already
  has one, remove it.
- The strings are UTF-8 and copied during `fpv_global_init`, so they can be
  temporaries. A NULL or empty field hides its line (without `host_title`
  the About tab names the mod by `host_name`), and with all four empty the
  section is hidden.
- Older hosts (a smaller `struct_size`) keep working and show no section.

## Version info in the binaries

On Windows, give every binary the mod builds (its DLL, ASI or EXE) a
`VERSIONINFO` resource. libfpv's own `libfpv.dll` and `libfpv-server.exe`
already have theirs (`src/shared/version.rc`). That's what the
Details tab of a file's Properties shows, and antivirus programs read it too.
An unsigned DLL that hooks a game, built with MinGW and carrying no version
info, looks a lot like malware to machine-learning scanners. rdr2-fpv's
release ZIP was flagged as `W32.Malware.<hex>` by one of VirusTotal's
engines while its binaries had none. Version info doesn't guarantee a
clean scan (code signing helps the most), but it costs one small file.

- Write one shared `.rc` file, plus a three-line `.rc` per binary that
  defines that binary's description and file name and then includes the
  shared one. rdr2-fpv's `src/common/version.rc` is a complete example:

  ```rc
  // src/core/core.rc
  #define MOD_FILE_DESCRIPTION "libfpv for Red Dead Redemption 2"
  #define MOD_FILE_NAME "libfpv_rdr2.dll"
  #include "version.rc"
  ```

  ```rc
  // src/common/version.rc
  #include <winver.h>
  #include "build_info.h"   /* MOD_BUILD, MOD_BUILD_NUMBER */

  VS_VERSION_INFO VERSIONINFO
  FILEVERSION     MOD_BUILD_NUMBER, 0, 0, 0
  PRODUCTVERSION  MOD_BUILD_NUMBER, 0, 0, 0
  FILEFLAGSMASK   VS_FFI_FILEFLAGSMASK
  FILEFLAGS       0
  FILEOS          VOS_NT_WINDOWS32
  FILETYPE        VFT_DLL           /* VFT_APP for an EXE */
  FILESUBTYPE     VFT2_UNKNOWN
  BEGIN
    BLOCK "StringFileInfo"
    BEGIN
      BLOCK "040904b0"
      BEGIN
        VALUE "CompanyName",      "libfpv"
        VALUE "FileDescription",  MOD_FILE_DESCRIPTION
        VALUE "FileVersion",      MOD_BUILD
        VALUE "InternalName",     MOD_FILE_NAME
        VALUE "OriginalFilename", MOD_FILE_NAME
        VALUE "ProductName",      "libfpv for Red Dead Redemption 2"
        VALUE "ProductVersion",   MOD_BUILD
        VALUE "LegalCopyright",   "Copyright (c) 2026 <the mod's authors>. MIT License."
        VALUE "Comments",         "<what the mod is>. <the mod's page>"
      END
    END
    BLOCK "VarFileInfo"
    BEGIN
      VALUE "Translation", 0x409, 1200
    END
  END
  ```

- Fill it from the same generated header as `cfg.host_build` ("The About
  tab" above). `FileVersion` and `ProductVersion` take that same string, so
  the Properties dialog and the About tab never disagree. `FILEVERSION` has
  to be four numbers, so generate a number too (the CI build number, 0 for
  a local build). That way no version is ever typed in by hand.
- `ProductName` is the name players read (`libfpv for <the game's full
  name>`, see "Label the mod `libfpv` inside the game" below).
  `OriginalFilename` is the file's real name, and `LegalCopyright` names
  the mod's own license holder. In `Comments`, put a URL only if the user gave
  it and it loads (the same rule as
  [`host_url`](#the-about-tab-host_title-host_name-host_build-host_url)); otherwise
  leave it out.
- CMake: add `RC` to `project(...)` and the `.rc` files to the targets'
  sources. The MinGW toolchain files find `windres`. Make each target depend
  on the step that writes the header, and add the header's folder to its
  include directories. CMake scans the `.rc` for includes, so a new commit
  rebuilds the resource. If you pass `-Wall` or other GCC-only options,
  wrap them in `$<$<COMPILE_LANGUAGE:C,CXX>:...>` so they don't reach
  `windres`.
- To check it, run `x86_64-w64-mingw32-objdump -p <file>`: the Resource
  Directory entry should be non-zero. On Windows, Properties > Details
  should show the fields.
- If the release is still flagged, report it to the engine that flags it
  (VirusTotal's "False Positive Contacts" page lists their addresses). Send
  the file's SHA-256, the VirusTotal link and the detection name. Each
  build has a new hash, so ask them to fix the detection itself, not just
  to whitelist one file.

## Label the mod `libfpv` inside the game

When the game or its mod system needs a name for your mod, use `libfpv`,
not your own name, handle or another personal prefix. Do this whatever the
game and however its mods are distributed (a mod folder or ZIP, Steam
Workshop, Nexus Mods, Thunderstore, mod.io, an ASI or plugin loader, a
script mod). It covers every identifier the game or the player sees:

- the mod's folder, package or archive name (`mods/libfpv.zip`,
  `mods/unpacked/libfpv/`), and the package or plugin ID;
- script namespaces, extension and module names, global tables
  (`libfpv_main`), and the console commands they make;
- named game objects: cameras, input actions and key-binding IDs
  (`libfpv_toggle`), post effects, materials, shaders and their paths
  (`shaders/libfpv/`);
- log tags and the folders the mod writes at runtime (`temp/libfpv/`).

Follow the game's own naming style (`libfpv_main`, `libfpvCam`,
`Libfpv_VideoFeedPFX`, `LIBFPV_`), but keep the word `libfpv`. The name
players read (`cfg.host_title`, the mod page's title) is `libfpv for` and
the game's full name ("libfpv for BeamNG.drive"), and your account,
publisher or team namespace, repository URLs and credits stay yours. libfpv's own files
(`libfpv.dll`, `libfpv-server.exe`, `libfpv-fonts/`, `libfpv-presets/`)
keep their names, so don't give the mod's own files the same names in
the same folder.

If an earlier version used another name, the deploy script and the
installer have to remove the old folder or package, so the game doesn't
load both. Also tell players that key bindings saved under the old action
IDs have to be set again.

## Split builds: the simulation in its own process

Built with `-DLIBFPV_SPLIT_PROCESS=ON`, libfpv runs the simulation
(Betaflight, SimITL's flight model, the real-time loop) in `libfpv-server`,
a program of its own that libfpv starts the first time the game uses it.
The library the game loads then holds no Betaflight or SimITL code, only
libfpv's own client side, which is under MIT as well as the GPL (see
[PUBLISHING.md](PUBLISHING.md#licensing) for what that means for a mod).
The API, the header and everything else in this document stay the same, so
the game's code doesn't change. Split builds are native only: CMake refuses
the option for the web.

Ship these together, in the folder of libfpv's library. The build puts them
there:

| File | What it is |
|---|---|
| `libfpv.dll` (`.so`, `.dylib`) | the library the game loads |
| `libfpv-server.exe` (`libfpv-server`) | the simulation (GPL-3.0) |
| `libfpv-fonts/` | Betaflight's OSD fonts, with their license (GPL-3.0) |
| `libfpv-presets/` | the drones and parts libfpv ships, with their license (GPL-3.0) |

If your layout needs them elsewhere, the environment variables
`LIBFPV_SERVER` (the program's path), `LIBFPV_FONT_DIR` and
`LIBFPV_SHIPPED_PRESET_DIR` point libfpv to them.

**On Windows and Linux, the server can come from the libfpv runtime instead.** Some
mod platforms refuse uploads that hold an `.exe` (CurseForge, and some
mod.io games). For those, ship only `libfpv.dll` and ask players to
install the libfpv runtime (`libfpv-runtime-<version>-setup.exe` on
libfpv's GitHub releases). It installs, for every version from 1.13.0 on,
`libfpv-server.exe`, `libfpv-fonts\` and `libfpv-presets\` under
`%LOCALAPPDATA%\Programs\libfpv\<version>\`, without administrator rights.
Native Linux games have `libfpv-runtime-<version>-linux-x86_64.tar.gz`, whose
`install.sh` puts the same into `~/.local/share/libfpv/<version>/` (or
`$XDG_DATA_HOME/libfpv`), for the versions released with one.
libfpv looks for each of the three in this order:

1. its environment variable, above;
2. next to the library;
3. the runtime's folder for the libfpv version the mod was built with.

So a mod that bundles the server behaves exactly as before, and the
runtime is only used when nothing is bundled. Its version must be the
mod's libfpv version exactly: the newest runtime installer holds all of
them. 32-bit Windows games use the same 64-bit server; on Linux both must be
x86_64. On macOS there is no runtime: ship the server next to the library.

**A mod that relies on the runtime is built from a libfpv release.** The
runtime only holds released versions, and libfpv looks only in the folder
for its own exact version. So build the shipped `libfpv.dll` (or take it
from the release) from the tag `vX.Y.Z` of a release that has the runtime
installer, never from `main` or another commit. Once `main` has moved on to
the next version, a mod built from it asks for a runtime nobody can install
yet. In practice:

- **CI builds the latest release's tag.** PUBLISHING.md, "The workflow",
  has the step.
- **The packaging refuses anything else.** Check that the libfpv checkout
  is at the tag `v` + `LIBFPV_VERSION_STRING`.
- **The install guide names that version:** "the libfpv runtime X.Y.Z or
  newer".
- **Delete what an earlier build bundled.** A mod that used to bundle the
  server and moves to the runtime must have players (and its own deploy
  script) delete the old `libfpv-server.exe`, `libfpv-fonts/` and
  `libfpv-presets/` from the library's folder. Next to the library wins,
  so stale copies from an older libfpv would be used instead of the
  runtime's.

rdr2-fpv moved to the runtime this way with libfpv 1.2.0, the first release
with one (its `.gitea/workflows/release.yml`, `tools/package.sh`,
`deploy.sh` and `docs/INSTALL.md`).

What changes for the game:

- **`fpv_global_init` can fail to start the simulation.** With
  `libfpv-server` missing, or from another libfpv build, it returns
  `FPV_ERROR_IO`, and `fpv_last_error()` says why. Show that to the player:
  it means a file is missing from the install. On Windows and Linux, when the server
  is neither bundled nor installed, the text is "this mod needs the libfpv
  runtime X.Y.Z: install it from https://github.com/hammerill/libfpv/releases
  (...)", meant for the player as it is. A missing `libfpv-fonts/`
  leaves the OSD blank, and a missing `libfpv-presets/` leaves only the
  built-in 5" quad. Both are logged as errors.
- **The player has to be told when the runtime is missing.** libfpv draws
  the dialog itself, but only if the game keeps drawing the overlay after
  the failure: [below](#tell-the-player-when-the-runtime-is-missing).
- **One more process.** `libfpv-server` runs as long as the game does, and
  keeps Betaflight booted across `fpv_global_terminate` and
  `fpv_global_init` as the in-process build does. It ends with the game,
  also when the game crashes, after saving Betaflight's settings. On
  Windows it starts without a console window.
- **It talks over loopback only** (127.0.0.1), on a port the system picks.
  The Betaflight Configurator's WebSocket is served by `libfpv-server`, at
  the same address as before.
- **Its log lines arrive through `cfg.log`**, like libfpv's own.
- **Each simulation step costs a round trip.** The simulation asks the
  game's process for each step's stick and switch positions, so radios,
  gamepads and the keyboard work exactly as in the in-process build. A
  round trip takes about 0.05 to 0.1 ms, well inside the 1 ms step of
  threaded timing. With `FPV_TIMING_MANUAL`, `fpv_step` gets slower by the
  same amount per step: the test suite, which steps a lot of simulated
  time, runs about four times slower.

### Tell the player when the runtime is missing

**Required in every split build, and in every mod that uses
[the bridge](#games-that-cant-load-native-code-the-bridge).** Players skip
install steps, and mod managers install the mod alone. When the drone can't
fly because of that, pressing F7 or F8 must open a dialog in the game that
says what is missing, how to install it, where to download it (a button
that opens https://github.com/hammerill/libfpv/releases/latest) and, for a
bridge mod, how to start the bridge. A log line, an error sound or a toast
that fades is not enough.

**A split build** gets the dialog from libfpv (rdr2-fpv is the reference:
`runtime_missing()` in `src/core/fpvapi.cpp` and its uses). When
`fpv_global_init` fails because there is no server for this version, neither
bundled nor in the runtime, `fpv_overlay_render` keeps working and draws it:
install the runtime, or update it when an older one is there, with the
download button. Nothing else of libfpv works then. The game has to:

1. **Not give up on libfpv when init fails.** Right after the failure,
   `fpv_overlay_wants_input()` is non-zero if the dialog is up: remember
   that as "runtime missing". For any other failure show
   `fpv_last_error()` to the player.
2. **Keep the overlay going while the runtime is missing**, as in normal
   play: upload `fpv_texture_get(FPV_TEXTURE_OVERLAY_FONT)`, draw
   `fpv_overlay_render` every frame, and pass keys and the mouse (and keep
   them from the game) while `fpv_overlay_wants_input()`. Code that draws or
   reads input only once libfpv is initialised hides the dialog.
3. **Open it again on F7 and F8** once the player closed it, with
   `fpv_overlay_preview_notice(FPV_OVERLAY_NOTICE_RUNTIME_MISSING)`.

That last call also shows the dialog without uninstalling anything (the
standalone example does it with `--notice-keys` and F7). Bundling the server
doesn't excuse a mod from this: an antivirus can remove it. The runtime is
for Windows and Linux only, so on macOS show `fpv_last_error()`.

**A bridge mod** draws the dialog itself, with the game's own UI, since
libfpv's overlay only comes through the bridge (beamng-fpv is the reference:
`showNotice` and `drawNotice` in its `main.lua`). While nothing listens on
the port, the mod can't tell a missing runtime from a bridge that isn't
started, so the dialog gives both steps:

1. once: download `libfpv-runtime-<version>-setup.exe` (the button) and run
   it;
2. before flying: start "libfpv bridge" from the Start menu and leave its
   window open. The game connects by itself.

In a native Linux game the file is
`libfpv-runtime-<version>-linux-x86_64.tar.gz` (extract it, run its
`install.sh`) and "libfpv bridge" is in the applications menu: name those
there. In a Windows game under Proton it is the Windows runtime, in the game's
prefix.

- When a bridge answers the hello with an error, show its `message`
  instead (an older runtime, for example), with the same button.
- **Click the button in game: a sandbox may refuse links.** BeamNG's
  `openWebBrowser` only opens BeamNG's own domains and returns false for
  the rest. Don't work around that: show the link as text and make the
  button copy it ("Copy the download link"), then say that it was copied.
- Close the dialog by itself once connected.
- **F7 and F8 must reach the mod without the bridge**, which normally reads
  them: bind them through the game. If the game uses these keys itself,
  open the dialog on the first press of a session and let later presses do
  the game's action, so an installed mod that can't fly doesn't take the
  player's keys. The mod's own bindable "launch the drone" action always
  opens it.

## Games that can't load native code: the bridge

Some games sandbox their mods: the scripts can't load a native library or
call C functions (LuaJIT with `ffi.load` disabled and function `ffi.cdef`s
refused, say), but they can open a TCP socket to `127.0.0.1`. For those,
libfpv runs in **`libfpv-bridge.exe`** (`libfpv-bridge` on Linux), a program
of the libfpv runtime, and the mod talks to it. The mod then ships no binaries at all, and the same mod serves both:
the player installs the runtime and starts "libfpv bridge" from the Start
menu before playing (the mod can't start it). beamng-fpv is built this way.

Everything is in [`include/libfpv_bridge.h`](../include/libfpv_bridge.h):
the messages, what each field means, and the order. In short, the mod:

1. **Connects to `127.0.0.1:47610`** without blocking the game (a refused
   connection on Windows can take a second), and keeps retrying every few
   seconds while it isn't there. F7 and F8 must then open a dialog that says
   how to install the runtime and start the bridge
   ([Tell the player when the runtime is missing](#tell-the-player-when-the-runtime-is-missing)).
2. **Says hello** (`fpv_bridge_hello`): the libfpv version its types are
   from and their sizes, then what a native integration would pass to
   libfpv itself: `coords`, the About tab's `host_*`, the `FPV_INIT_*`
   flags it uses, its materials, its game controls (`fpv_controls_set`),
   its overlay buttons (`fpv_overlay_set_action`), the standard keys it
   handles itself (F7, F...), and where to write the textures. The reply
   is an `fpv_bridge_status`:
   - `result` 0: go on.
   - `redirect_port` non-zero: this bridge is another libfpv version's.
     It started the one for yours; close the connection and say hello
     again on that port.
   - an error: `message` is meant for the player as it is ("this mod needs
     the libfpv runtime X.Y.Z or newer: install it from ...").
3. **Sends a tick every rendered frame** (`fpv_bridge_tick`): dt, the
   viewport, the view, the game's state (paused, wind, water, the pilot
   and listener), its raycast hits around the drone and its moving objects
   (boxes, or meshes sent once with `FPV_BRIDGE_MESH`). The reply
   (`fpv_bridge_frame`) has `fpv_frame` (the cameras, the drone's pose,
   everything a native integration reads), the presses of its keys,
   controls and buttons, and the draw lists for the OSD and the overlay.
   Draw them with the game's 2D renderer, with the PNGs the bridge writes
   into `texture_dir` as textures (`tex<id>_<revision>.png`, a new name
   for every revision).
4. **Creates and removes the drone** with `FPV_BRIDGE_START`,
   `FPV_BRIDGE_RESPAWN` and `FPV_BRIDGE_STOP`. **Before a START or a
   RESPAWN, send a tick with the ray hits around the new spot**, also while
   nothing flies yet
   ([The ground has to be there before the drone](#the-ground-has-to-be-there-before-the-drone)).

The rest of this document applies as it is: the bridge only moves the
calls into another process. What it does by itself:

- **Input.** It reads the keyboard and mouse while the game's window is in
  front (it finds the game's process from the connection), radios and
  gamepads always. Stop the game's own use of the keys while the overlay
  wants input (`FPV_BRIDGE_FRAME_OVERLAY_WANTS_INPUT`) and in flight.
  On Linux the game's window must be on X11 or XWayland for that: a native
  Wayland window's keys can't be read, and the bridge's log says so.
- **Sound.** The drone's sound plays from the bridge through the system's
  default output, not through the game's audio.
- **Collision.** libfpv's rays are answered from the hits the game sends
  with each tick, one frame late: cast a fan of rays around the drone (and
  along its velocity) every frame. **Send each ray's free path too**, up to
  its hit or its end (two entries with a zero normal, `fpv_bridge_ray_hit`),
  or the drone hits air in window openings: a hit stands for up to 1.5 m of
  wall around it, and only a path through the opening says there is none. A
  few rays around the velocity's, 0.3 m to its sides where the drone will be
  two frames later, tell whether it fits. beamng-fpv's `castFan` and
  `tests/test_bridge_gaps.cpp` cast them. The bridge's log has a line for
  every collision with the game's world, with the distance to the closest
  ray hit: far more than 0.5 m means libfpv guessed the surface.
- **Retiming.** It moves the pose from the wall time onto the game's own
  frame clock (the sum of the ticks' dt), so the picture doesn't judder
  when the game's frames are uneven.

**Types for a scripting language.** All structs are plain C without
pointers, laid out the same on Windows x64 and Linux x86_64. For LuaJIT,
`tools/bridge/gen_luajit_cdef.py` writes them as a module of `ffi.cdef`
types only, which a sandbox that refuses functions accepts. Generate it
from the headers of the libfpv release you build against, and fill
`hello.sizes` with `ffi.sizeof` of the same types. Take enum values from
the module's `const` table (`const.FPV_INIT_VIDEO_FEED`), not from
`tonumber(ffi.cast('enum ...', 'NAME'))`: stock LuaJIT converts the name,
BeamNG 0.41's gives nil.

**Build from a release.** As for [split builds that use the
runtime](#split-builds-the-simulation-in-its-own-process), the bridge of a
version exists only once that version's runtime is released. Develop with a
dev build (`-DLIBFPV_DEV_RUNTIME=ON`): it builds `libfpv-bridge.exe` too;
copy it with `libfpv.dll`, the server, fonts and presets into
`%LOCALAPPDATA%\Programs\libfpv-dev\` and start it from there. A dev bridge
serves only its own checkout's version and never redirects.

On Linux the same dev build (`-DLIBFPV_SPLIT_PROCESS=ON
-DLIBFPV_DEV_RUNTIME=ON`, no toolchain) gives `libfpv-bridge`; copy it with
`libfpv.so.0`, the server, fonts and presets into `~/.local/share/libfpv-dev/`.

**The Linux bridge has not been tested on real Linux hardware yet**, only by
the automated tests. Say so to your players until you have flown with it.

Send each message in one piece, or set `TCP_NODELAY`.

`tests/bridge_client.c` is a complete client in C (the `bridge_protocol`
test).

## Seeing the collision

F8 > Camera & sound > "Show collision" shows what libfpv collides the drone
with, instead of the game's picture or over it (x-ray). It shows the
triangles you loaded, your surface objects where libfpv thinks they are,
your raycast callback's planes, materials by colour (red =
`FPV_MATERIAL_KILLS_PROPS`), and the drone's own spheres, contacts and
impacts. Use it to check your export: in x-ray the outlines must sit on
the game's walls and move with its platforms.

- libfpv draws it through `fpv_overlay_render`, **also while the overlay
  is closed**. Call it and draw what it returns every frame, not only while
  `fpv_overlay_is_open()`. The one-time hints draw that way too: when the
  player is stuck for a while (the signal lost, a drone that won't arm,
  lies on its back, is crashed or has a flat battery), a box at the top of
  the screen tells them what to do. One more, from `fpv_set_view`: back in
  `FPV_VIEW_FPV` after going through the chase and LOS views, a player who
  never used `FPV_VIEW_PILOT` is told about it (F, as the PC integrations
  bind it, "or your platform's pilot view button"). It takes no input; the player
  acknowledges it in the overlay. `fpv_overlay_preview_notice` with an
  `FPV_OVERLAY_NOTICE_*` hint shows one.
- It uses the camera of the view set with `fpv_set_view`. In
  `FPV_VIEW_PILOT` that is the camera you pass to `fpv_audio_set_listener`
  (the pilot's head without one). If your camera uses an FOV of its own,
  x-ray won't line up exactly.
- `LIBFPV_COLLISION_VIEW=solid` (or `xray`) in the environment starts the
  game with it on.

## PS Vita homebrew games

A game whose source builds for the PS Vita with VitaSDK (a homebrew port,
usually SDL2 with vitaGL) can link libfpv and fly the drone on the
console. The calls are the desktop ones, in the same order; what changes
is the build, the console's limits and its input. [VITA.md](VITA.md)
explains what libfpv does differently there and why.

1. **Build libfpv for the console.** VitaSDK's toolchain file makes the
   static build: `cmake -S . -B build/vita
   -DCMAKE_TOOLCHAIN_FILE=$VITASDK/share/vita.toolchain.cmake`, then
   `cmake --build build/vita`. The result is `build/vita/libfpv.a`, one
   object with Betaflight inside and only libfpv's API global. The inner
   loop runs at 4 kHz there; leave `LIBFPV_SIM_LOOP_HZ` alone.
2. **Link it into the executable.** Put `libfpv.a` before the libraries it
   calls, link with the C++ driver, and add `-lSceCtrl_stub
   -lSceKernelThreadMgr_stub -lSceNet_stub -lSceNetCtl_stub
   -lSceSysmodule_stub` (CMake's `libfpv::fpv` adds them) and pthread as a
   whole archive, once
   (`-Wl,--whole-archive -lpthread -Wl,--no-whole-archive`). A plain
   `-lpthread` builds, then crashes on the simulation thread's first wait.
   `arm-vita-eabi-nm game.elf | grep " w "` must list only toolchain hooks
   ([VITA.md](VITA.md#building)). Compile the game's own libfpv code with
   the same `LIBFPV_*` defines as the library.
3. **Give the CPU to the drone.** Set the clocks to their highest at
   start (`scePowerSetArmClockFrequency(444)`, bus and GPU 222, GPU
   crossbar 166). libfpv's simulation thread pins itself to application
   core 1 at high priority, so keep the game's own heavy threads off that
   core. Run the game at 30 fps unless it has CPU to spare, mix audio at
   32 kHz or less (`fpv_audio_read` runs in the game's audio callback),
   and give the C heap room for libfpv (`_newlib_heap_size_user`;
   sm64ex-fpv uses 192 MB with a level's collision mesh).
4. **Init as on a desktop.** `cfg.data_dir = fpv_shared_data_dir()` gives
   `ux0:data/libfpv`, the threaded timing is the right one, and the
   video feed is off whatever the flags say. The Configurator's port is
   closed until the player opens it on the local network from the
   overlay's Configurator tab ([VITA.md](VITA.md#betaflight-configurator));
   `FPV_INIT_NO_CONFIGURATOR` takes the button away. A
   first-run Betaflight `diff all` can ship inside the VPK (`app0:`) and
   go through `fpv_import_betaflight_diff` as on a desktop.
5. **Collision.** Load the level's collision as a static mesh
   (`fpv_static_surfaces_load`) when you have it. It is the cheapest world
   for the console's core: a raycast callback calls into the game from
   the simulation thread. Check the cost by flying low, along walls and
   under things, not only in the open (step 9).
6. **Input.** The console's sticks and buttons are a gamepad named "PS
   Vita" in the overlay; the player sets up the sticks and switches there
   as for any gamepad, and the game keeps reading the controller too.
   There is no F8: give the overlay a gesture or a button
   (`fpv_overlay_set_open`; sm64ex-fpv uses a second finger on the front
   screen). Pass the front touch screen as the mouse: position first, then
   button 0 (`fpv_overlay_mouse_move`, `fpv_overlay_mouse_button`).
   libfpv handles touch scrolling and title-bar moves itself.
7. **Text.** While `fpv_overlay_wants_text()` is non-zero, a tap shows
   the system keyboard (SDL2's `SDL_StartTextInput` opens the IME). Pass
   what it returns with `fpv_overlay_text`, then `FPV_KEY_ENTER` for a CLI
   line. Don't reopen it for a moment after it closes: the field still
   has the focus.
8. **Rendering.** Render the scene into a framebuffer object and run the
   lens on its texture, not on a copy of the back buffer
   (`glCopyTexSubImage2D` is a read-back under vitaGL). Use only the lens
   in the shader: no video feed, so no noise. Leave `fpv_video_gl2.h` out
   of the build. Draw `fpv_osd_draw_data` and `fpv_overlay_render` as on
   a desktop. vitaGL compiles GLSL at run time with `libshacccg.suprx`,
   which the player extracts from the system once; check for it at start
   and say so if it is missing.
9. **Check real time on the console.** Log how far `fpv_frame.sim_time`
   advances per 10 s of wall time while flying. Under ~98 % the
   simulation does not fit its core, and the drone flies in slow motion
   (it feels like a headwind near the ground). Measure before you tune
   anything else.
10. **Settings to and from a desktop.** The pilot copies the libfpv
   folder between a desktop and `ux0:data/libfpv`, either way, and
   everything carries over. Betaflight EEPROMs can't be shared (the Vita's
   enums are one byte), so the Vita keeps its own (`<quad>.vita.eeprom`),
   and each side takes a quad's configuration from the
   `eeprom/<quad>.diff.txt` the other writes next to its EEPROMs
   ([VITA.md](VITA.md#moving-a-configuration-between-a-desktop-and-the-vita)).
11. **Link with headroom for `vita-elf-create`:**
   `-Wl,--defsym=__sce_headroom=0x4000`, or the game may stop packaging
   when its code grows ([VITA.md](VITA.md)).

## Tools & scripts

Every integration ends up with a few scripts next to its code: a deploy
script for the dev loop, a packaging script for releases, and small tools
that let an agent drive the running game. They decide whether "I built and
deployed it" means the game runs the new code. An rdr2-fpv session lost
time to this: its `deploy.sh` copied `libfpv.dll` from a libfpv build last
built four days and three versions earlier (1.9.2, the checkout was 1.12.1),
and on the next try the old DLL was still held by a game that hadn't quite
closed, so the script printed "libfpv.dll in use, kept the running one" and
finished as if it had worked. Both times the mod refused the DLL ("too
old"), so F7 and F8 did nothing and nothing on screen said why.

### Where the scripts go

Put the scripts the user runs all the time at the root of the game's
repository, so `./deploy.sh` is the first thing they see and type:

- `build.sh`: builds libfpv and the mod (when the deploy doesn't build by
  itself, or to check a build without deploying it);
- `deploy.sh`: [the deploy script](#the-deploy-script), with `--dev`;
- `package.sh`: the release ZIP, as CI makes it
  ([Other scripts worth having](#other-scripts-worth-having)).

Everything else (generators, game-version setters, agent tools, test-task
registrations) goes in `tools/`. Keep one name per job: the same three
names in every integration, so a user switching between games types the
same commands. Each takes `--dev` the same way (below) and says in its
header comment what it does, its options and its variables. beamng-fpv
does this; integrations with these scripts in `tools/` move them when
they're next changed, and fix the paths in CI and the README.

### The deploy script

A `deploy.sh` at the root of the game's repository ([Where the scripts
go](#where-the-scripts-go)), run from Linux or WSL. What it does, in order:

1. **Build what it deploys.** Run `cmake --build` on the libfpv build
   folder (`--target fpv` is enough) and on the mod's own build, then copy.
   An up-to-date build takes a second. Never deploy whatever an earlier
   build left behind: a build folder that nobody rebuilt is how a stale
   `libfpv.dll` gets in. When a build fails, show its errors and deploy
   nothing, so the previous binaries are never copied as if they were new.
2. **Pick libfpv's build.** `LIBFPV_DIR` (the
   checkout, default `~/Projects/libfpv`), `LIBFPV_BUILD` or `LIBFPV_DLL`
   (another build) and `GAME` (another install) override the defaults. Put
   the variables in the comment at the top of the script.
3. **Check the pair before copying anything.** Refuse, with the command
   that fixes it, when:
   - the DLL isn't the checkout's version, which the mod is compiled
     against: `strings -a libfpv.dll | grep -qx "$VERSION"`, with
     `$VERSION` read from `LIBFPV_VERSION_MAJOR/MINOR/PATCH` in
     `include/libfpv.h`;
   - the build is split when the mod ships a whole one, or the other way
     round (`LIBFPV_SPLIT_PROCESS` in the build's `CMakeCache.txt`);
   - for a split build that relies on the runtime: the runtime for that
     exact version isn't installed (`%LOCALAPPDATA%\Programs\libfpv\<version>\`
     with `libfpv-server.exe` and the
     fonts and presets folders). Name the installer to get.
4. **Replace files the running game holds.** A loaded DLL (the loader,
   `libfpv.dll`, any other library the mod loads once) can't be
   overwritten, but Windows lets it be renamed, also from WSL. So when the
   copy fails, move the old file into an `old/` folder (or rename it
   `*.old-<time>`) and copy the new one in its place. The game keeps the
   old one mapped until it exits, and the next start loads the new one.
   Delete what is in `old/` at the start of the next deploy: what is still
   loaded fails to delete and stays. Never print "in use, kept the running
   one" and carry on: that leaves the old file there for the next start
   too, and the message scrolls past. A game that is closing still holds
   its DLLs for a few seconds, so this happens even when the deploy is run
   "after closing the game". Use a name the game's loader doesn't pick up:
   an ASI loader loads every `*.asi`, not `libfpv.asi.old-1`.
5. **Copy `libfpv.dll` before the core.** A hot-reloaded core picks up its
   new copy within a second, and it must find the libfpv it was built for.
6. **Check the result.** After the copies, `cmp` each deployed file with
   the build. A deploy that ends without an error means the game folder
   holds exactly what was built.
7. **Remove what would win over the new files**: names from before the
   mod took libfpv's name (two loaders load two mods), and for a split
   build that moved to the runtime, `libfpv-server.exe`, `libfpv-fonts/`
   and `libfpv-presets/` left next to the library
   ([Split builds and the libfpv runtime](#split-builds-and-the-libfpv-runtime)).
   When one of these can't be deleted, fail.
8. **End with one line saying what is where**: the folder, libfpv's
   version, kind and build folder, the runtime's server. When the game is
   running (`tasklist.exe /FI "IMAGENAME eq <game>.exe"`), say which files
   it reloads by itself and which need a restart, in capitals if a restart
   is needed.

Settings for one machine (a flavour, another install) go in a file the
script sources and git ignores (portal-2-fpv's `tools/deploy.local.sh`),
not in the script.

#### `--dev`: changing libfpv and the mod together

A split build that relies on the runtime only runs once the runtime for its
exact version is installed, which means a released libfpv. While you change
libfpv and the mod at the same time, the checkout is still at the last
release's version (1.13.0 with a dirty tree, say), so the runtime for "its"
version is that release's. Copying your server over it would hand every
mod on the PC a server that isn't 1.13.0's.

A **dev build** of libfpv gets its own runtime folder instead. Configure a
second split build with `-DLIBFPV_DEV_RUNTIME=ON` (`build/win-split-dev`):

```sh
cmake -S ~/Projects/libfpv -B ~/Projects/libfpv/build/win-split-dev \
  -DCMAKE_TOOLCHAIN_FILE=$HOME/Projects/libfpv/cmake/toolchains/mingw-w64-x86_64.cmake \
  -DCMAKE_BUILD_TYPE=Release -DLIBFPV_SPLIT_PROCESS=ON -DLIBFPV_DEV_RUNTIME=ON \
  -DLIBFPV_BUILD_TESTS=OFF -DLIBFPV_BUILD_EXAMPLES=OFF
```

Its `libfpv.dll` keeps the checkout's version (so the mod and its version
checks see 1.13.0), but takes `libfpv-server.exe`, `libfpv-fonts\` and
`libfpv-presets\` from `%LOCALAPPDATA%\Programs\libfpv-dev\`, never from
`Programs\libfpv\<version>\`. It accepts only the server built in the same
build folder and configure: anything else, a release's server included,
fails at F7/F8 with "libfpv-server is from another build of libfpv". Never
ship a dev build.

`deploy.sh --dev` (rdr2-fpv's) is the deploy above with these changes:

- It takes libfpv's dev build (`build/win-split-dev` unless `LIBFPV_BUILD`
  says otherwise) and refuses one without `LIBFPV_DEV_RUNTIME=ON` in its
  `CMakeCache.txt`. A deploy without `--dev` refuses a dev build, and the
  packaging script refuses it too.
- It builds `libfpv-server` as well as `fpv`: the two must come from the
  same build.
- It doesn't check for an installed runtime. It copies the build's
  `libfpv-server.exe`, `libfpv-fonts/` and `libfpv-presets/` into
  `libfpv-dev\` (`DEV_RUNTIME` overrides the folder), with the same rename
  trick for a server that is running (into `libfpv-dev\old\`), and checks
  the copies.
- Everything else (the game folder, `libfpv-live/`, the core) is as in a
  normal deploy, and hot swapping works the same: a new live copy of the
  DLL also finds `libfpv-dev\`, and the next F7/F8 starts the new server.

Neither the version nor the installed runtimes change, so a dirty tree,
an unreleased version and the released mods on the same PC all work.
Go back to the release build with a plain deploy.

**Better still: swap libfpv in the running game.** portal-2-fpv's deploy
copies each new `libfpv.dll` into `libfpv-live/libfpv-<time>.dll` too,
and the core, on every load including a hot reload, loads the newest build
on disk. When that isn't the one running, it shuts the running one down
(its threads and Configurator server stop; it stays mapped, since
`fpv_global_init` pins it) and starts the new copy fresh
(`src/fpvapi.cpp`, "which libfpv"). vodka-fpv does the same from the
renamed files, and rdr2-fpv from `libfpv-live/` as Portal 2 does. Then a
libfpv change needs no restart either. It costs some code in the core:
the function table is loaded again, and all libfpv state (the drone,
Betaflight) starts over. Load and check the new build (its kind, every
function the mod needs) before terminating the running one, and keep the
running one when the check fails (rdr2-fpv's `src/core/fpvapi.cpp`): a
build that's too old then costs a log line, not the drone. The live copy
needs its own file name: `LoadLibrary` of the path a loaded module came
from returns that module, even after its file was renamed away and a new
one put in its place. Make the copy only when the game runs and libfpv
changed, and reload the core with it (copy the core again, so its time
changes).

### Driving the running game

For agents testing without a human
([Testing without a human](#testing-without-a-human)), one script that
talks to the running mod beats a set of one-off commands:

- **A bridge script** with subcommands: portal-2-fpv's `tools/p2.sh` runs
  console commands, prints the mod's status file and the last lines of
  its log and of the game's console, takes a screenshot of the next frame
  as the player sees it, dumps an entity class's fields and hands the mod a
  scripted flight. The mod polls a folder for request files (`cmd.txt`,
  `shot.txt`, `autotest.txt`) and answers with files.
- **Write request files atomically**: write `name.tmp`, then `mv` it to
  `name` (rdr2-fpv's `tools/at.sh`), so the mod never reads half a file.
- **Use the game's own tooling when it has some**: beamng-fpv's
  `tools/bng.py` calls BeamNG's built-in MCP server (Lua, screenshots).
- **Start programs in the desktop session from WSL.** A program WSL or an
  SSH shell starts can't open a window or read the keyboard. beamng-fpv's
  `tools/win_tasks.ps1` registers scheduled tasks that start the game and
  its host in the interactive session (`schtasks /Run /TN ...`), and starts
  the game's exe directly, past a launcher that may wait for a click.

### Other scripts worth having

- **Packaging** (`package.sh`, at the root): builds the release ZIP from a
  libfpv release's tag, as CI does ([PUBLISHING.md](PUBLISHING.md)), and
  refuses a dev build. Make it check what the ZIP's mod was built from, not
  only the checkout: beamng-fpv's `build.sh` records the kind (release or
  dev), the version and libfpv's commit next to the generated code, and
  `package.sh` refuses anything but the release kind of the pinned
  version, locally as well as in CI.
- **A libfpv check without the game**: reVC-mac-fpv's
  `tools/check_libfpv.cpp` loads a libfpv build the way the mod does and
  fails if a function the mod needs is missing or the ABI differs from the
  header it was built with. It catches a "too old" libfpv before release,
  or before a deploy, instead of in game.
- **The game's own dependencies**: rdr2-fpv's `tools/update-scripthook.sh`
  compares the installed ScriptHookRDR2 with the newest one, refuses while
  the game runs, and installs both of its files or neither. A game update
  breaks script hooks, and a stale one stops the mod before it logs
  anything.
- **The game version the mod is made for**: beamng-fpv's
  `tools/set_beamng_version.sh` changes it in one place (`BEAMNG_VERSION`),
  which the build line in the About tab then reads.
- **Generated bindings**: generate tables that follow a header or a
  database from it, never by hand: beamng-fpv's `build.sh` (the LuaJIT
  FFI declarations, with libfpv's `tools/bridge/gen_luajit_cdef.py`),
  rdr2-fpv's and vodka-fpv's `tools/gen_natives.py` (the game's natives).

### Who does it best

| Integration | Deploy | Other tools |
|---|---|---|
| portal-2-fpv | **The model.** Builds libfpv and the mod, deploys nothing on a failed build, checks the kind, renames held files, swaps libfpv in the running game, local settings file, removes the old layout. | `tools/p2.sh`, the most complete bridge |
| vodka-fpv | Renames held files and swaps libfpv in the running game, copies only what changed, libfpv before the core, checks split or whole and the kind, cleans up leftovers. Doesn't build. | `tools/gen_natives.py` |
| rdr2-fpv | Builds libfpv and the mod, checks the kind, the version and the runtime, renames held files, `cmp`s the result, swaps libfpv in the running game (the new build is checked before the running one is terminated; a failed check keeps the running one). | `tools/at.sh`, `tools/update-scripthook.sh`, `tools/package.sh` |
| reVC-mac-fpv | `deploy-win.sh` builds the mod and refuses a libfpv build that isn't the checkout's version. Keeps the old DLL when it's held. | `tools/check_libfpv.cpp`, the release check of every function the mod needs |
| beamng-fpv | `build.sh`, `deploy.sh` and `package.sh` at the root. The plain deploy makes the mod's Lua from the pinned release's tag (read with `git archive`, the checkout untouched) and refuses unless that runtime is installed; `--dev` builds libfpv's dev bridge (`-j4`), checks the DLL's version, renames held files. Both say which bridge to start or close. `package.sh` takes the release kind only. | `tools/bng.py`, `tools/win_tasks.ps1`, `tools/set_beamng_version.sh` |
| gtaiv-fpv, gtasa-fpv, codmw2-fpv | Build libfpv and the mod, check the kind and the version, rename held files, `cmp` the result. No live libfpv swap. gtaiv-fpv removes the names from before the libfpv label. | |

When you write or fix a deploy script, start from portal-2-fpv's.

## Lessons from real integrations

These notes come from integrating libfpv into GTA IV
([gtaiv-fpv](https://github.com/hammerill/gtaiv-fpv)) and GTA San Andreas
([gtasa-fpv](https://github.com/hammerill/gtasa-fpv)). Both are native ASI
mods on closed, 32-bit D3D9 engines with no source. The notes apply to most
game mods. Engine-specific details (addresses, natives) are in each
repository's `MODLOG.md`. The case studies at the end summarise them.

A game repository's `MODLOG.md` is a historical log: it records what was
tried and learned at the time, and it may be outdated. When it disagrees
with this document or `libfpv.h`, this document and the header win. Use
mod logs only as a reference for engine specifics (addresses, natives,
engine quirks), not for how to use libfpv.

Keep a `MODLOG.md` in a new integration too, as the universal-modder skills
recommend: the environment (game version, how to build, deploy and test it,
for example "test the Windows build on the GPU, not under WSLg"), decisions
agreed with the user, and each session's findings, gotchas and what was
verified. The next session, or the next agent, starts from it instead of
finding it all out again.

### Building and loading

- **Match the game's bitness.** A 32-bit game can only load a 32-bit DLL.
  Build with `cmake/toolchains/mingw-w64-i686.cmake`, which keeps
  `-msse2 -mfpmath=sse`: with x87 maths a fast drone tunnels through walls
  (DECISIONS D19b). Check the target exe with `file` before you start.
- **Loading at runtime is fine.** You can include `libfpv.h` with
  `LIBFPV_STATIC` defined (to get only the declarations), `LoadLibrary` the
  DLL from the game folder, and resolve the functions you use into a table
  (an X-macro list of names keeps this short). Then the mod builds without
  an import library, and libfpv loads only when the player first uses it.
- **`fpv_global_init` pins `libfpv.dll`.** It stays loaded and locked
  until the game exits. If your mod hot-reloads its own DLL, keep anything
  libfpv calls back into from its own threads (the log callback above all)
  in the module that is never unloaded. Otherwise libfpv calls into unmapped
  code after a reload. A libfpv build that adds exports needs a game
  restart.
- **Use the shared data folder by default.** Pass the folder from
  `fpv_shared_data_dir()` as `cfg.data_dir`, not a folder inside the game
  or the mod. Then the pilot's radio mappings, Betaflight tune and
  settings follow them from game to game, and reinstalling the game
  doesn't wipe them. Fall back to the mod's own folder only when the call
  fails (no home folder). If an earlier version of your mod used its own
  folder, copy it into the shared one the first time, but only while the
  shared folder doesn't exist yet: if it does, another game already set it
  up and the pilot's setup there wins. Keep the mod's own files (test
  triggers, screenshots) in the mod's folder. Ship the same libfpv version
  as the other games, because each one upgrades the shared EEPROM to its
  own Betaflight. reVC-mac-fpv's `src/fpvapi.cpp` shows the whole thing.
- **Don't write to stdout.** Pass `cfg.log` and send libfpv's log to the
  mod's log file. One log file with both the mod's and libfpv's lines
  is the easiest to debug.
- **Other mods have hooked the same places.** In a modded GTA SA, CLEO, a
  widescreen fix and a limit adjuster had already redirected calls the mod
  needed. When you redirect a call, send it on to whatever it calls now,
  not to the original function. Before you detour a function, check that
  its first bytes are the ones you expect. If they aren't, install nothing
  and log it, so a different exe or another mod's patch never leaves a
  hook half-installed.

### Coordinates and the camera

- **Tick where the game draws.** `fpv_drone_tick` interpolates the drone
  between simulation steps for the moment it is called, so call it once per
  displayed frame with that frame's `frame_dt`, and place the camera from
  that frame. A game whose logic runs slower than it draws (30 Hz logic,
  60 fps or more on screen) that ticks from its logic step shows the drone
  in 30 Hz steps however smooth the rest is.
- **Z-up worlds** describe themselves with `coords`: GTA IV is
  `{FPV_AXIS_POS_X, FPV_AXIS_POS_Z, FPV_AXIS_POS_Y, 1.0f}` (east, up,
  north, metres).
- **Script cameras usually take Euler angles. Measure the engine's order;
  don't guess it.** The vertical slice looked right in level flight with the
  wrong order, and the view mirrored only in flips. A quick way to measure:
  place the camera at known rotations, project points on the predicted
  forward/up/right axes to the screen with the engine's own
  world-to-screen function, and see which of the six orders keep them
  where they should be. GTA IV builds cameras as
  Rz(heading) · Ry(roll) · Rx(pitch). Use the camera's `forward`, `up` and
  `right` vectors rather than the quaternion. Decompose them for that
  order, and handle the knife-edge singularity (put everything in heading
  when roll is ±90°). Test inverted, knife-edge and past-vertical
  attitudes.
- **Better: set the camera inside the game's own camera update.** Code
  that runs after the 3D scene can't change the frame being drawn, and a
  camera the engine recomputes every frame drops what you wrote. An
  earlier GTA SA drone mod couldn't roll its camera for these reasons, so
  it put the player in an RC vehicle. gtasa-fpv steps libfpv from inside
  `CCamera::Process`, at its last call (`CDraw::SetFOV`). There it writes
  the camera matrix and the near plane, and the game then builds the
  frustum and copies it to the renderer itself. That gives full roll and
  no frame of lag. No Euler angles are needed: write the axes straight
  from `frame.camera`.
- **Check the matrix's axes as well.** The "right" row of SA's camera
  matrix is up × forward, which points to the screen's left. Writing
  screen right there mirrored the image.
- **The game's FOV may not be vertical.** SA turns its FOV into a view
  window whose vertical half-tangent is `scale · tan(fov/2)`. The scale
  depends on the aspect ratio and on widescreen fixes. Read the scale back
  from the render camera every frame, and convert libfpv's vertical FOV
  with it.
- **Sometimes the game skips its camera code.** During a replay, or with a
  photo mod that freezes the world, SA doesn't run its camera update, so a
  hook inside it never runs. If the hook didn't run this frame, apply the
  camera yourself after the game's update, with the same steps that update
  takes.
- **Choose the near plane per frame for the FPV view.** The lens sits a few
  centimetres above the ground. With a fixed near plane of 0.2 m, the road
  under the camera was clipped away and the screen showed whatever was left
  there from the previous frame. A very small fixed plane (0.05 m) caused
  z-fighting instead. Instead, cast rays through the frustum's centre, edge
  midpoints and corners (use the widest aspect you support), and set the
  near plane to 0.8 × the closest depth along the view axis. Clamp it to
  about 0.02–0.2 m. `frame.camera.near_plane` is only a default.
- **Recompute the lens FOV for the real aspect.** libfpv widens
  `fov_y_degrees` for the fisheye using `aspect_hint` (4:3 analog). For a
  16:9 back buffer, redo it from the same formula. Let
  `edge(a) = (1 + k1·r2 + k2·r2²) / zoom` with `r2 = 1 / (1 + a²)` (the
  squared radius of the top edge's centre). Then
  `fov = 2·atan(tan(fov_y/2) · edge(aspect_hint) / edge(real_aspect))`.
  Clamp it to an angle the engine accepts (170°). At 16:9 the default FPV
  camera comes out at about 119°. With the video feed's resolution effect on,
  `real_aspect` is the feed's `picture_aspect`, and a screen narrower than
  that needs a taller view: multiply the tangent by
  `picture_aspect / screen_aspect` too ([The video feed](#the-video-feed)).
- **If you don't draw the lens pass, pass `FPV_INIT_NO_LENS_DISTORTION`.**
  Otherwise the FOV is widened for a warp that never happens, and the view
  looks too wide. The lens and the OSD only belong to the FPV view, not to
  the chase or LOS cameras.
- **Keep the game's temporal anti-aliasing working while the drone moves.**
  TAA (and DLSS, FSR) builds each frame from the last ones, and engines
  reset that history when the camera seems to jump. If the way you move
  the camera looks like a jump, every frame in flight comes out raw:
  jagged edges, thin lines (rigging, wires, power lines) broken into dots,
  dithered foliage and hair. The picture is smooth again only while the
  drone hangs dead still. Players report it as "pixelation", and it is
  easy to blame on the video feed's noise or resolution. Turn the feed
  effects off and compare a still hover with slow flight first.
  - In RDR2 (RAGE), the script camera natives flag the frame as a cut.
    `SET_CAM_COORD` and `SET_CAM_ROT` set two bits in the camera's frame
    flags (0x40 position set, 0x80 orientation set), and the renderer
    then draws the frame without reprojecting the TAA history and without
    motion blur. A still camera, or a steady motion, hides it, because
    the history lines up by chance. A drone's steps are never even, so
    every move and every turn came out raw, even at 10°/s. Attaching the
    camera to an entity, or pointing it at one, avoids the flag, but an
    attached camera doesn't turn with the entity and a pointed one can't
    roll. rdr2-fpv clears the two bits after its natives each frame,
    except on the camera's first frames and on jumps (real cuts), and
    the camera still takes the pose. It finds the code by a byte pattern
    of `SET_CAM_COORD`'s handler, which gives both the handle-to-camera
    lookup and the flags offset, and turns the fix off when the pattern
    doesn't match. GTA V's script cameras come from the same engine, so
    check for the same flags there first (not measured).
  - Find out which of your camera writes the engine treats as a cut
    before you build on one. Put a test camera, with no libfpv, in front of
    thin detail, and move it in controlled ways: still, steady slide,
    steady turn, the same slide or turn moved only on every other frame.
    Compare nearest-neighbour crops of screenshots of the same spot. A
    steady motion is not enough: test uneven steps. When the API marks
    every write as a cut, find the flag (scan memory for an unusual
    position set by the native, then a hardware data breakpoint on it
    shows the native's handler and the camera update that copies the
    frame on) or set the camera inside the game's own camera update
    ("Better: set the camera inside the game's own camera update",
    above).
  - Motion blur comes back with the history. A script camera may start
    without any: RDR2's has none until `SET_CAM_MOTION_BLUR_STRENGTH`
    sets it (rdr2-fpv sets 0.25; 0.5 smears slow turns). Blur alone
    doesn't hide the aliasing while the frames are cuts.
  - Rule libfpv out too: log the step of `frame.camera.position` and
    the angle between successive `forward` vectors for each displayed
    frame. Ticked once per drawn frame with that frame's time, the steps
    are even, with no repeated poses.

### Handing the frame to another thread

Where the drone ticks on one thread and the camera is set or the drone
drawn on another (a script thread and the render thread, a mod's own
thread and the game's), a stutter or a one-frame flash of a wrong camera
usually comes from the hand-over, not from libfpv:

- **Hand over whole frames.** The reader must never see half of one frame
  and half of the next: the camera's position from one, its rotation from
  the other. Copy the complete `fpv_frame` (or the few fields you use, all
  together) under a mutex, or into a double buffer that the writer fills
  and then publishes with one atomic index or a sequence counter (a
  seqlock: the reader retries when the counter changed while it read). Never
  read the fields straight from the struct the tick writes into.
- **Keep the last good frame.** When a tick fails or a hand-over is missed
  (the writer was late, a lock timed out, a respawn, a loading screen),
  draw the last complete frame again instead of a zeroed or default one. A
  camera at the origin for one frame is the flash players report.
- **Pace with deadlines, not with sleeps after the work.** A thread that
  does its work and then sleeps a fixed time drifts by the work's length
  every frame and beats against the display. Keep the next deadline, add
  one period to it each frame, sleep until it, and start afresh when more
  than a period behind.
- **When the two run at different rates, interpolate by time.** Publish
  each frame with its `sim_time` (or your clock), keep the last two, and
  have the faster side blend between them for its own moment (lerp the
  position, slerp the rotation), one frame behind, the way libfpv's own
  tick does between simulation steps. Better still, tick from the thread
  that draws (see [Coordinates and the camera](#coordinates-and-the-camera)).

`examples/standalone` keeps the last good frame and paces its scripted
runs by deadline. (Suggested by a Reddit commenter on the standalone
update, 2026-11-14.)

### World collision through `fpv_world_set_raycast_callback`

When the world can't be exported as triangles (streamed, closed engine),
answer libfpv's rays with the engine's own line test.
Use `fpv_world_set_raycast_callback_ex` if those rays can hit things that
move (see "Moving surfaces").

- **Find the engine's general line probe.** A ground-height function
  answers only downward rays, so the drone flies through walls. In GTA IV,
  disassembling the handler of a ground-height native led to the general
  probe it calls. A native's handler address is easy to get at runtime
  from the script hook. On a closed engine, signature-check the call sites
  you rely on, and fall back to ground-only if they don't match.
- **Exclude the player's own body, all of it.** The pilot character is
  near the spawn point, and a ray from the drone hits it. Passing the
  character's main physics instance as "exclude" was not enough, because a
  ped has several instances (for example its ragdoll). When a ray hits the
  ignored entity, restart it 25 cm past the hit, up to 8 times.
- **Turn hits into `object_id`s** that tell you what was hit, for example
  `kind << 28 | handle` (ped, vehicle, object, building). libfpv returns
  the id in `frame.impacts`, so the game can react to the right entity.
- **Getting a handle can cost the game something: check what it costs
  before you take one per ray.** The raycast runs about 1500 times a
  second, so anything a hit does gets done a million times in a ten-minute
  flight. In RDR2, `GET_SHAPE_TEST_RESULT` turns whatever the ray hit
  into a script handle, map buildings and street pieces included. Each
  handle is a slot in the game's script GUID pool: 1450 slots, shared with
  every game script, about 990 already in use in a town. A slot lives as
  long as its entity, and buildings stay loaded, so five minutes over
  Saint Denis used up the pool. The next game script that needed a handle
  ended the game with "Unknown error FFFFFFFF". Nothing on the crashing
  stack was ours: the dialog came from a vanilla script.
  - Ask for a handle only for what the game can react to (peds, vehicles,
    props). Give hits on the map `object_id` 0, "static world". rdr2-fpv
    reads the shape test's result as the native does (the hit physics
    instance, then the entity it belongs to, then that entity's type)
    and makes a handle only for kinds that leave the pool when they
    despawn. Check such a replacement against the native on the same
    probes: hit, end point, normal, kind and handle should all match.
  - The same goes for other per-hit work that allocates, registers or
    logs: entity lookups, "get or create" ids, `GetEntity`-style wrappers
    that add the entity to a script's list. Find out whether it is freed,
    and when.
  - Leaks like this only show over long flights in dense places, so
    short tests won't catch them. Log the pool's fill (or the game's
    nearest equivalent) next to `rays/2s`, so it can be watched.
  - Replays don't run the simulation, so playing one casts no rays. To
    test the raycast over a real flight, cast rays yourself from each
    replay frame's position at the live rate (rdr2-fpv's autotest
    `raysweep`), with the old and the new path (A/B).
- **A flight that crashed the game can still be replayed.** Its saved
  chunks are in `flight-in-progress.fpvspill` in the recordings folder,
  and only the last minutes held in memory are lost. Put a `.fpvrec`
  header in front of them (`LIBFPVR\0`, format version, header JSON taken
  from another recording of the same game, `start`/`end` set to the
  spill's first and last chunk times), and the result plays in F8 >
  Replay.
- The callback runs on the host thread inside `fpv_drone_tick`, so engine
  calls that must be made on the game thread are safe there. It also runs
  inside `fpv_drone_create`, `fpv_drone_reset` and
  `fpv_world_set_raycast_callback` (or `_ex`, once a drone exists), so the
  drone has ground under it before its first tick. Call these where your
  engine's line test already works: with the world loaded, not from another
  thread or mid-physics-step.
- The player can tick F8 > Fly > "Disable collisions" (off at every start,
  locked while cheats are off). libfpv then ignores all collision data and
  doesn't call your raycast callback until it is unticked, so don't take a
  silent callback for an error. Keep loading and moving your surfaces as
  usual: they count again as soon as it is unticked.
- The same raycast is useful outside libfpv: for the near plane, for
  placing the character at "move here", and for logging a probe sweep
  around the spawn to check it works.
- Seen in GTA IV, not yet explained: `frame.altitude` is often -1 once the
  drone is more than a few metres up. Don't build gameplay on it yet.
- A game's line test may see characters only roughly. SA's line test hits
  only a ped's torso and head, and a drone 0.45 m up flew between a ped's
  legs. That's acceptable for flying, but don't expect hits on arms or
  legs.
- **Give each surface its friction.** `fpv_material.friction` is 0.55 by
  default: a quad's frame on concrete or asphalt. Where the game knows its
  surfaces, map them onto materials with these values (a plastic or
  carbon frame, dry; about a third less when wet):

  | Surface | Friction |
  |---|---|
  | Ice | 0.05 |
  | Snow | 0.15 |
  | Glass, polished stone, glossy tiles | 0.25 |
  | Indoor floors: laminate, varnished wood, vinyl | 0.3 |
  | Metal, plastic | 0.35 |
  | Grass | 0.45 |
  | Rough wood, car paint | 0.5 |
  | Concrete, asphalt, pavement (the default) | 0.55 |
  | Carpet, dirt, sand, gravel | 0.6 |
  | Rubber, rough stone, rock | 0.7 |

### Moving surfaces: cars, lifts, platforms

A quad can sit on a surface object while it moves (a car roof, a lift, a
ship's deck) and ride along, as on the real thing.

- **Move it every frame, before the tick.** Call
  `fpv_surface_object_move` with the pose the game draws this frame, then
  `fpv_drone_tick` (or `fpv_step` with manual timing). libfpv times the
  move by the frame's `frame_dt` (or the step's length), not by when the
  call came, so frame-time jitter doesn't shake the surface. Moving after
  the tick works too: libfpv notices the order, but the surface is a frame
  late.
- **Keep moving it while it moves.** Without new moves an object goes on
  at its last velocity for a few frames, then stops. A jump of more than
  about 1 m (or 30°) off its path is a teleport: the object is put there
  with no velocity, and nothing riding on it is thrown.
- **Give vehicles their friction.** A car's paint under a quad's frame is
  about 0.5. On a smooth one (0.3 or less) a quad slides about on a car
  that only speeds up a little.
- **Game platforms carry: say so with `FPV_MATERIAL_CARRIES`.** Platforms
  that carry the game's characters whatever their speed or turn (a rotating
  ring, a spinning disc, a fast lift in a platformer) would throw a quad off
  by plain friction: Super Mario 64's ring round the volcano in Lethal Lava
  Land turns its rim at 7 to 13 m/s, 5.5 to 9.7 m/s² towards the centre,
  more than any frame's grip holds. Give such objects a material with
  `FPV_MATERIAL_CARRIES`: a drone set down on one stays where it was put,
  as the game's character would. sm64ex-fpv gives it to every object
  platform. Leave it off real things (cars, boats, trains), where a quad
  sliding or blowing off is right.
- **Expect the airspeed to win.** The quad feels the air it moves through:
  a 5" stays on a roof at 50 km/h and blows off at 130, a 30 g whoop goes
  at 40 km/h.
- **Raycast worlds: say where the hit thing is.** If your cars are only
  reachable through your line test, set the callback with
  `fpv_world_set_raycast_callback_ex` and, for every hit on something
  that can move (vehicles, peds, physics objects), set
  `FPV_RAYCAST_HIT_POSE` with its position and rotation as drawn this
  frame. Parked ones too: a car settling on its springs moves. Give it a
  stable non-zero `object_id`, the same for every ray that hits it in the
  tick. Without the pose a quad on a car is left behind as soon as the car
  moves. Check `hit->struct_size` before writing the pose fields.

### Impacts and game effects

`frame.impacts` holds the speed, impulse, position and `object_id` of each
hit. What worked in GTA IV:

- Ped hit at 4 m/s or more: ragdoll, damage of about 2 × speed, and a
  push. Vehicle hit at 5 m/s or more: health loss of about 3 × speed, and a
  push. Prop: push only.
- Use a per-entity cooldown (0.5 s), and start it only when an effect was
  applied. If it starts on every contact, a 2 m/s graze just before the
  real hit uses up the cooldown, and the real hit does nothing.
- Never apply effects to the player character.
- **Hurt peds through the game's own damage event, not by writing their
  health.** Name the player as the attacker and use a weapon type that
  fits (GTA SA: `CWeapon::GenerateDamageEvent` with "rammed by car"). The
  game's own reactions then follow: the victim flinches, peds run away or
  fight back, and the wanted level rises.

### Drawing the OSD and the overlay (D3D9 and other hooked renderers)

- **Disturb the game's frame as little as possible.** In GTA IV, capturing
  a full state block (`D3DSBT_ALL`) and swapping the render target and depth
  surface each frame made the next frame show stale regions and jumps in
  exposure. This happened even when nothing was drawn, and it looked like
  texture flicker. Draw on the back buffer that is already bound, and save
  and restore only the states you change.
- Fixed-function D3D9 is enough: `D3DFVF_XYZRHW | DIFFUSE | TEX1`,
  `DrawIndexedPrimitiveUP` with 32-bit indices, and managed `A8R8G8B8`
  textures. libfpv's textures are RGBA, so swap them to BGRA when you
  upload. Upload again when the texture's revision changes.
- The fisheye works without shaders: `StretchRect` the back buffer into a
  `D3DPOOL_DEFAULT` render-target texture, then draw it back through a
  64×36 grid ([Lens distortion](#lens-distortion)). Release that texture
  when the device is lost.
- The game's present hook runs on the render thread, and the drone ticks on
  the script thread. Copy the frame under a mutex and draw from the copy.
  See [Handing the frame to another thread](#handing-the-frame-to-another-thread).
- If the overlay lives inside a panel of your own (ReShade's add-on
  settings, for example), call `fpv_overlay_set_embedded(1)` and pass the
  panel's size to `fpv_overlay_set_display`. The overlay then fills the
  panel with no title bar, border or close button. Your panel opens and
  closes it.
- Hooks provided by a script hook can disappear: GTA IV's ScriptHook
  restarts every script thread when a save is loaded, and the D3D hook went
  with it (no OSD after "Load Game"). Detect the restart, and register the
  draw hook again if no frame arrives soon after.
- Hide all of the game's own UI while flying in FPV (every frame, if that
  is how the engine does it; [No game UI in FPV](#no-game-ui-in-fpv)). An
  element the maintainer asked to keep goes into the video signal after
  the lens (noise, no fisheye), under the OSD, and goes with the OSD
  disable switch ([OSD disable switch](#osd-disable-switch)).
- **Draw the drone with the game's own renderer when you can**
  ([The drone model](#the-drone-model)). Otherwise, **draw the drone model
  with the game's own transforms.** In the chase,
  LOS and pilot views the drone is an object in the world. gtasa-fpv draws
  it with fixed-function triangles right after the 3D scene. It uses the
  view and projection transforms the game left on the device, so the model
  sits in the world and is hidden behind walls by the depth buffer. It
  writes RGB only: also writing alpha made the model glow through SA's
  post-processing. And it tints the model with the frame's ambient and
  directional light, so it doesn't stay bright at night.
- **The pilot's radio needs no asset.** No model in GTA SA is an RC
  transmitter. A procedural low-poly one (body, grips, gimbals, sticks,
  switches, antenna, about 17 × 11 × 5 cm), drawn the same way between the
  character's hand bones and facing its head, looks like a radio at any
  distance. Nothing extra has to ship.

### The drone model

- **Prefer a model the game itself renders.** When the engine can load a
  model from a mod, ship one and let the game draw it as one of its own
  objects (an entity or a prop placed every frame at `frame.position` and
  `frame.rotation`). It then gets everything the game's own objects get:
  its shadow on the ground (the best height cue in the chase and LOS views),
  the scene's light at any hour, fog, reflections and the game's own depth
  and culling. Portal 2 does this: a 5" quad is generated as SMD, compiled
  with studiomdl, shipped in the mod's folder, and carried by a prop entity.
  **Start from libfpv's own models** in [docs/models/](models/): a 5"
  quad (Portal 2's, in metres) as glTF and OBJ, with each prop split into
  "still" and "spinning" parts by libfpv's motor index, and a JSON file
  giving the axes, the motors and the camera. `make_models.py` generates
  them, and new models go there too, so every game converts the same
  source. Its README covers converting for Blender, Source, RAGE and
  hand-drawn renderers.
- **No model can be loaded? Build the quad from the game's own props.**
  Where a mod can't add a model but can create the game's objects, put the
  quad together from small objects the game already has, each posed every
  frame as one part: a box for the body, sticks for the arms, short
  cylinders for the motors, thin sticks for the props. They are still the
  game's objects, so they keep the shadow, the light and the reflections.
  Choose each part by the size the game reports for the object (its
  bounding box), scaled to the flown quad (the motors' distance from the
  centre), and turn it so its own axes match the part's. Keep the parts
  without collision and out of the drone's own rays. RDR2 under
  ScriptHookRDR2 can't stream a new model, so rdr2-fpv builds its quad from
  a tin, cigars, coin stacks and pencils this way, and keeps a marker for a
  part no object fits. The idea, and the details of posing the game's
  objects every frame, come from Printathan's LarpFPV for GTA VI
  ([PR #38](https://github.com/Printathan/LarpFPV/pull/38)), which flies
  the game's own drone prop.
  Hand-drawn triangles (GTA SA) or debug markers are the last resort for
  engines that can't do either. They cast no shadow.
- **Get the model's axes right, and check them in game.** libfpv's frame is
  X right, Y forward, Z up. Model formats and compilers have their own
  conventions, and a source file's axes don't predict the compiled model's.
  Portal 2's model was written with X forward, but in game its nose was
  along +Y, so the entity has to be yawed 90° right. Map the frame's axes
  (`rotate(frame.rotation, {1,0,0})`, `{0,1,0}`, `{0,0,1}`) onto the model's
  own axes, not the frame's quaternion straight onto the entity. Then check
  in the chase view: the nose points where the drone flies, a roll to the
  right lowers the right-hand props, and each prop sits at
  `frame.motors[i].position` (a mirrored model swaps them). A model a
  quarter turn off looks fine while it hovers and wrong as soon as it
  flies.
- **The props must not block the FPV view.** The model stays drawn while
  flying in FPV (its shadow still helps), and the FPV camera sits on its
  nose. Check at the widest lens and the steepest camera tilt that no part
  of the model shows in the FPV picture, the front props especially: place
  the camera at the lens, keep the near plane beyond the model's parts, or
  hide those parts from the FPV camera only, if the engine allows that.
  Hide the whole model in FPV only if its shadow survives that. A model
  the engine can't hide from one camera only can be moved back along the
  lens, just behind it, for the FPV view: the shadow moves a few
  centimetres, and reflections and shadows keep the drone (LarpFPV's
  "setback"; rdr2-fpv does it too).
- Show the props' state: spinning (a blur disc above about 1500 rpm), still
  (blades), or gone (`frame.motors[i].prop_damage >= 1`), through the
  model's body groups or submodels.
- **Show the drone wherever the game shows the world from somewhere else.
  Do this by default, in every integration.** Hiding the model from the
  FPV camera hides it from that camera's direct view only. Every other
  picture of the world the game draws must still have the drone in it,
  in every view, FPV included: mirrors (seeing your own quad in a mirror
  while flying FPV is one of the best moments a mod can give), water and
  glass reflections, screen-space and cube-map reflections, shadows,
  security cameras, TV screens, portals, and the game's own photo or replay
  cameras. A game-rendered model ([above](#the-drone-model)) usually gets
  them for free; for hand-drawn or culled models, find each such pass and
  draw the drone there too. Where the engine makes a mirror by copying a
  character's node (Super Mario 64's castle mirror copies Mario's,
  reflected across the mirror's plane), add the drone the same way.
  - **A reflection's matrix has a negative determinant** and turns the
    model inside out (its triangles culled from the wrong side). A quad is
    symmetric left to right, so reflect it across its own left-right plane
    as well (negate the body's right axis): the same picture, a proper
    rotation, nothing culled. sm64ex-fpv does this in the castle mirror.

### Input

#### The overlay owns all input while it is open

**This is the first thing an integration needs, before the drone flies.**
F8 is where the player sets everything up, so it is the first thing anyone
uses, and input leaking through it makes the mod look broken at once: the
view spins while the player drags a slider, a click on a button fires the
weapon or throws a grenade, the wheel switches weapons, Esc opens the
pause menu. It leaked in more than one integration, each time through a
channel nobody had checked (MW2: keys and the cursor were handled, mouse
look and clicks still reached the game). Treat it as a checklist of its
own:

- **While `fpv_overlay_wants_input()` is non-zero, the game gets nothing
  from the keyboard or the mouse,** also on foot and in its menus. Give the
  overlay the keys (Esc, Tab, Backspace, Space, arrows, text), the cursor
  position relative to the game window, the buttons and the wheel
  (`fpv_overlay_mouse_move`, `fpv_overlay_mouse_button`,
  `fpv_overlay_mouse_wheel`). The overlay draws its own cursor.
- **Find every way the game reads input, and block each one.** A game
  usually has several: window messages (`WM_KEY*`, `WM_CHAR`,
  `WM_*BUTTON*`, `WM_MOUSEWHEEL`), polling (`GetAsyncKeyState`,
  `GetKeyState`), the cursor (`GetCursorPos` against the point it
  re-centres to), raw input (`WM_INPUT`, `GetRawInputData`), DirectInput
  or XInput devices, an engine's own input layer (SDL events). List the
  imports and the window procedure before deciding which to hook.
  Blocking keys alone leaves mouse look and firing.
- **Mouse look: the game must see no movement, and must not move the
  cursor.** Games with a hidden cursor turn by its distance from the
  window centre and put it back there every frame (`SetCursorPos`).
  Skip that re-centring while the overlay is open (SA's cursor snapped
  back to the centre otherwise), **and** report the cursor to the game as
  still at the last point it knew, read or set (MW2 hooks `GetCursorPos`),
  or the view turns as the player moves the overlay's cursor. Read the
  game's mouse code first: MW2 measures from the position it last read
  and re-centres only after it saw movement, so a fix that froze the
  cursor only while the game was "recently re-centring" let the real
  position through every quarter second. When the overlay closes, put the
  cursor back at that point before the game reads it, or the view jumps
  by the distance the cursor travelled.
- **Mouse buttons and the wheel too, not only the keys,** and **a dropped
  press takes its release with it.** Menus act on the release: MW2 kept
  clicking its menu under the overlay with every press dropped and the
  releases let through. Drop the release (and `WM_CHAR`) of every press
  the game didn't see, even when it comes after the overlay closed. Let
  through only the release of a press the game did see (held as the
  overlay opened), so nothing stays down in it; a key's auto-repeat
  (`WM_KEYDOWN` with bit 30 of lParam set) is not a new press.
- **Button state rides on every mouse message, not only the button
  ones.** Quake-derived window procedures (MW2's) read the buttons from
  the `MK_*` flags in `wParam` of any mouse message, `WM_MOUSEMOVE`
  included: with presses and releases dropped, dragging the overlay's
  window still clicked the game on the first move. Clear the flags of the
  buttons the game didn't see in every mouse message you pass on.
- **The Esc that closes the overlay must not reach the game.** The overlay
  closes on Esc by itself. SA opened its pause menu on that same press.
  Clear the game's Esc state while the overlay is open and until Esc is
  released.
- **Verify it in game, channel by channel,** with the overlay open: move
  the mouse in circles (the view stays still), click and hold every button
  (no shot, no aim, no melee), scroll (no weapon switch), press the game's
  keys (nothing happens), press Esc (the overlay closes, no pause menu),
  and close the overlay (no view jump). In a level and in the game's menus.

#### Keys

- Forward keys to `fpv_input_key` on edges, and only while the game window
  has focus. **Take the first reading of each key as the baseline, not as a
  press.** On the developer's PC, F8 read as held down system-wide, and the
  overlay opened by itself at startup.
- Forward letters and digits by physical position (scancodes), not by the
  label the layout puts on them: `'W'` is the key right of Tab. Keycodes
  (`SDLK_*`, Windows `VK_*`/`GetAsyncKeyState('W')`) follow the layout, so
  on AZERTY throttle up and yaw left moved to the keys labelled W and A,
  away from S and D. On Windows, poll
  `MapVirtualKeyW(0x11 /* W scan code */, MAPVK_VSC_TO_VK)` (or read the
  scan code from `WM_KEYDOWN`) instead of the letter's VK.
- Games often have no text output you can use from a mod. A help text
  drawn through the game was also pushed off screen by the fisheye. Put
  game-specific commands in the overlay with
  `fpv_overlay_set_action(id, label)` and `fpv_overlay_poll_action()`
  (GTA IV adds "Move Niko here (Y)" in F8 > Fly).
- If the game can end a flight with the player moved to the drone (GTA IV:
  Move Niko here; Super Mario 64: Mario under the recalled drone), put it
  on **Y**, so the same key does it in every libfpv game. Like the game's
  other own keys, it can follow the label (the key marked Y on any layout).
  Where there is no character to move (a replay, a frozen world), Y moves
  the simulated pilot instead ([Flights in a replay or a frozen
  world](#spawning-flights-and-the-world-around-the-drone)).
- Back to the pilot with the drone left in the world is **F**, and F7 goes
  back to that drone ([The F key](#the-f-key-back-to-the-pilot-the-drone-left-flying)).
- **Return control only after the key is released.** F is also SA's "get
  in a vehicle" key. When the mod gave CJ his controls back in the same
  frame, the game saw F go down and he climbed into a nearby car. Hold the
  character's controls until the key is up. By then the game's previous
  and current key states agree, so it sees no press. Do this for any
  libfpv key the game also uses.
- **Use your own bit to lock the player's controls.** SA's
  `CPad::DisablePlayerControls` is a bit field: scripts and cutscenes set
  their own bits. Set and clear only yours, so you never undo a script's
  lock. Watch for side effects, too. SA's replay stops on any frame in
  which player controls are disabled, so leave them alone during a
  replay.
- **Keep the radio out of the game's own joystick input.** libfpv reads
  the radio itself, but a radio in USB joystick mode is also a joystick to
  the OS, and to whatever input layer the game uses. Check each one the
  game has, not only SDL or XInput. Look closely at less common frameworks
  (SFML, GLFW, Allegro, raw DirectInput or evdev), which often merge every
  joystick into one state and have no "is this a gamepad" query. In Marble
  Marcher (SFML) the radio's sticks moved the marble and the camera, even
  with no drone out, and its switches hit the game's restart and pause
  buttons. Drop every event from a radio by device id. Tell radios from
  gamepads the way libfpv does (`nameLooksLikeRadio`, and 4 or more sticks
  on a device that isn't a gamepad; with no gamepad query, "no D-pad hat"
  stands in). Also match the name in `fpv_input_get_status().device_name`
  while its `source` is the radio. Check it again on every event, because
  the player may map the radio after the device was first seen.
- The radio mapping (`radio_mappings.json`) is per data folder. A player
  who already set up the radio for another libfpv game can copy that file
  into the new game's data folder.

### Spawning, flights and the world around the drone

- **Ignore the first frames after `fpv_drone_create`.** They can still
  show the origin or the previous drone, because the simulation clock is
  global and not reset for each drone. The GTA IV mod skips frames until
  `frame.sim_time` is 50 ms past its first reading. Before that, moving
  the camera or anything else to the frame's position teleports it to
  (0, 0, 0) for a moment. This should be fixed in libfpv.
- **Have the ground at the new spot ready before you place the drone**:
  [below](#the-ground-has-to-be-there-before-the-drone).
- **Spawn on the ground in front of the character**, facing the
  character's heading (the frame's bottom rests at `position`). Then
  freeze the character and switch to the script camera. gtasa-fpv,
  reVC-mac-fpv and rdr2-fpv do it right, and sm64ex-fpv now does it the
  same way:
  - **2 m ahead** along the heading on foot, 3.5 to 4 m from a vehicle or
    a mount (from its own position and heading).
  - **One ray straight down from about 2 m above the feet, reaching 4 m
    below them.** In the GTAs and RDR2 that is 1 m above the ped's root,
    which sits about 1 m above its feet. Leave the character itself out of
    the hits. Put `position` at the hit point.
  - **Take whatever the ray hits, at any height in that range.** Don't
    reject ground because it is far from the character's height, and don't
    ask the game for a "floor" that leaves out steep surfaces. On a slope,
    a step or a hillside the ground 2 m ahead can be a metre or two above or
    below the feet. sm64ex-fpv used to accept only ground within 0.6 m of
    Mario's height, 0.7 m ahead, and anywhere else dropped the drone from
    over his head, which went wrong on steep ground.
  - **Upright, yaw only**, even on a slope: `rotation` from the heading
    alone. libfpv lifts the frame until no part of it is inside the ground
    (a slope's uphill side, a step, a valley's sides, bumps), then lets it
    tip onto the ground and rest or slide as friction allows. None of the
    integrations tilts it to the slope's normal. (Older libfpv versions
    started the frame partly buried there: wedged in a step, or sunk under a
    steep slope.)
  - **A miss starts it at the feet's height** in front (a drop, the void):
    it falls from there.
  - Use **the same function for the launch and every respawn** that puts
    the drone in front of the character (R after the pilot view), so they
    agree.
  - Where the game's ray can start inside or under something, cap it.
    sm64ex-fpv also shortens the 2 m when a wall is in the way (so the
    drone never starts behind it, out of sight), and starts the ray down
    just under any ceiling above the spot (so it never lands on a bridge
    or platform the character stands under). Worth copying wherever the
    character can stand close to a wall or under something low.
- **Spawning in water is allowed.** A drone flies under water (slowly, see
  [Water and other liquids](#damage)) and survives it when the player has
  turned damage off, so don't refuse a launch because the character swims.
  Put the drone on the bottom under the spot in front (however deep; where
  the character is if there is no bottom), and leave the character to the
  game's own swimming: no piloting pose, and if it floats, sinks or
  drowns, that is the game's. End the flight when drowning hurts it badly or
  kills it, as for any other harm. The stand-in works from the water as
  well. Only the moments the character is in no state to set a drone down
  still refuse the launch (in the air, hanging, climbing, riding).
- **Streaming follows the player, not the camera.** In an open world the
  terrain, buildings, LODs, peds and cars around a drone far from the
  character stop loading. GTA IV has no single function to redirect
  streaming. So the mod uses the character as an anchor: once the drone is
  80 m from home, the character is made invisible, frozen, without
  collision, invincible and ignored by everyone, and moved to the drone
  every 10 m. It is taken out of its car if needed. Within 40 m of home, or
  at the end of the flight, put the character back (and back into its
  car). Load the area first.
- **The pilot stays visible at the piloting spot.** This is a requirement
  for integrations. When the game moves the character (or another world
  anchor) along with the drone for streaming or AI, as above, it must
  leave a stand-in of the pilot where the flight started, ideally in an
  FPV piloting pose (standing, holding a radio transmitter), so that
  turning the drone back home shows the pilot there, as in real FPV.
  Super Mario 64 does this (Mario stays visible where he stands) and so
  does GTA San Andreas; GTA IV does not yet (the hidden character leaves
  nobody at home). The player can turn the stand-in and the pose off and
  change the distances, so read them from `fpv_pilot_get_config`
  ([The player's choices](#the-players-choices-fpv_pilot_set_support)).
  [Standing in for the drone](#standing-in-for-the-drone) shows how GTA San
  Andreas does it.
- "Return the character to where the drone is" (move here): ray down from
  the drone, load the area, put the character 1 m above the ground facing
  the drone's heading, and put the game camera behind it.
- **The pilot position is the feet.** A character's position is often its
  pelvis (about 1 m up in the GTAs). Pass the feet to
  `fpv_drone_set_pilot_position`, or the LOS camera and the ear end up at
  2.6 m instead of 1.6 m.
- **The overlay's Respawn waits for the ground.** It puts the drone back at
  the point it was created at. If the game's collision there is gone (an
  open world streamed it out during a far flight), libfpv holds the drone
  there until a ray down finds the ground again, up to 10 s, with
  `FPV_DRONE_WAITING_FOR_GROUND` in `frame.flags`. While the flag is on,
  load the area around `frame.position` (move the streaming focus there, or
  back to the character if it is close) and show the player a short "waiting
  for the ground" line if the game can. Your own respawn key does its own
  ground ray, like the launch, so it needs nothing of this. (juricabi found
  the problem in LarpFPV, where the drone fell through the map after Respawn
  far from home, and fixed it there first:
  [LarpFPV PR #35](https://github.com/Printathan/LarpFPV/pull/35).) The
  live drone is held the same way, with the same flag, when a replay ends
  ([Replays](#replays), point 5).
- **Respawn where the pilot can see it.** By default, R and a respawn put
  the drone back at the launch point. After the player has used the pilot
  view (F), the character may have walked or driven away. gtasa-fpv then
  respawns the drone in front of where the character is now.
- **Flights in a replay or a frozen world.** A drone launched while a
  replay plays or a photo mod freezes the world only watches: it starts
  under the game's camera, leaves the character alone, and the flight ends
  when that scene does. Check the game's own state (its time scale, its
  user pause), not a particular mod. The game's clock stops or jumps
  there, so time anything during such a flight with real time.
  The pilot of such a flight is simulated only: put its position on the
  ground under the game's camera at launch (the game draws nobody there).
  It still matters, because the video link, the radio link, the LOS view,
  the ear and the home point all start from it. So **Y still works**:
  with no character to move, it moves that simulated pilot to the ground
  under the drone (`fpv_drone_set_pilot_position`, and the home point if
  you set it to the pilot), and respawns the drone there at the pilot's
  feet, facing the drone's heading (`fpv_drone_reset`). The flight goes
  on, and later respawns (R) use that new spot.
- Auto-pause (default 0.5 s) covers pause menus and loading screens. Loading
  a save while flying is not handled yet.

### The ground has to be there before the drone

The simulation runs in real time from the moment `fpv_drone_create` or
`fpv_drone_reset` places the drone. It doesn't wait for the game's next
frame. In a 120 ms frame the drone falls about 7 cm, which is enough to go
through the ground. It then comes to rest inside it, or falls out of the
world.

libfpv guards against this: both calls cast rays around the new spot before
the drone's first step. That only works if your raycast callback can answer
for that spot **at that moment**:

- **A callback that runs the engine's own line test**, or a world loaded as
  triangles, needs nothing more, as long as the game has the collision there
  loaded.
- **A callback that answers from stored hits** (asynchronous or batched
  raycasts, results of the last frame, the bridge) has none for a place the
  drone hasn't been to. Cast the rays around the new spot first, make their
  hits available to the callback, and only then place the drone. This goes
  for launches, respawns and every other move of the drone.
- **With [the bridge](#games-that-cant-load-native-code-the-bridge)**, the
  stored hits are those of the last `FPV_BRIDGE_TICK`. So hold the START or
  RESPAWN back by one frame, add the hits around the new spot to that
  frame's tick, and send it right after the tick's reply. After a respawn,
  cast the next tick's rays from the new spot too, not from the last frame's
  position. Bridges newer than libfpv 1.14.3 also hold a placed drone still
  until a tick brings ground under it, for 3 ticks at most. That is a safety
  net: do the above anyway, since a mod gets the bridge of the libfpv version
  it was built with.

beamng-fpv sent no hits before the drone flew, and launched it 2.8 cm under
the ground. It looked random, and like a first-launch problem, because it
only happened when the frame after the launch was slow: the game in the
background at 8 fps, or a stall. `placing` and `castAround` in its
`main.lua` are the fix.

**Test it with slow frames**, since at 60 fps the fall is about a millimetre
and nothing shows. Hold each of the first frames after the launch to 120 ms,
launch and respawn several times, and compare `frame.position` with the
game's own ray to the ground: the drone must never be below it.

### Standing in for the drone

**Implement the stand-in in every game with a character, on by default,
whether or not it was asked for.** It is what turns a drone flying through
a game into playing the game as the drone. For the game, the main
character *is* the drone while it stands in:

- **Enemies react to the drone.** Never make the character ignored by the
  AI (no notarget, no "invisible to enemies" flag): they spot, chase, aim
  at and shoot the drone, and the pilot dodges with standard moves.
- **Everything aims at the drone's exact position, in all three axes**:
  height too, not just the ground under it. Find the point the game aims
  at (an eye, a bone, a body target) and put it on the drone's centre.
- **Damage to the character is damage to the drone.** Turn what the game
  takes from the character into broken props (`fpv_drone_damage_props`),
  and keep the character from dying of it.
- **The world is the drone's**: streaming, LODs, culling, visibility and
  areas, triggers (doors that open for the player, pickups, checkpoints).
  Not the ones that start missions
  ([below](#the-drone-must-not-start-missions)).
  If the engine decides what to load or send from the player's eye, the
  eye goes on the drone.
- **The character itself stays out of the way**: invisible, without
  collision with the drone or the world, without its own physics, so only
  its game-facing role moves with the drone.
- The player can turn it off in F8 > Fly > Pilot
  (`fpv_pilot_get_config`); then the character stays home as itself.

The rest of this section is how real integrations did it.

GTA IV moves an invisible character along with the drone so the world
streams in around it. gtasa-fpv goes further: the world treats the drone
as the player. Peds turn to look at it, police chase and shoot at it,
pickups on its path are collected, and the map loads around it, while the
pilot still stands at home. This was the mod's most reworked part. Here is
what it needed (the distances and the on/off switch come from
`fpv_pilot_get_config`):

- **If the engine asks one function where the player is, hook it.** SA's
  streaming, population and much of its AI go through `FindPlayerCoors`
  and `FindPlayerCentreOfWorld*`, which are real functions there (inlined
  in GTA IV). Detoured to return the drone, they move the streaming and
  the population with nothing else changed. This is the light stand-in.
- **Some code reads the character itself.** Pickups test the player ped's
  own position, peds' look-at IK aims at its head bone, and gunfire aims
  at its spine. For those, the character goes to the drone:
  - Make it invisible and collision-less. The game shows the player again
    by itself, so clear those bits every frame.
  - Skip its own control and physics update (no gravity, no tasks).
  - Ignore all damage to it (SA: detour the ped damage response).
- **Put the point the AI aims at on the drone, not the root.** With the
  head on the drone, police bullets went half a metre below it. With the
  spine (SA's aim bone) on the drone, they go at the drone and miss only by
  the shooter's own aim. Measure the bone's offset from the root every
  time. Until the bones are in place (the offset is over 1.5 m), use the
  root.
- **Move it without the engine's teleport.** SA's `CPed::Teleport` clears
  the ped's tasks, which knocked it out of its pose on every call. Set the
  matrix position instead, and take it out of the world's sectors and put
  it back in only every 2 m.
- **Load the collision, not just the scene.** SA's `CStreaming::LoadScene`
  loads models but not collision, and collision streams around the
  player's position, which is now the drone. When the character comes
  home, load the collision there (`CColStore::EnsureCollisionIsInMemory`)
  before putting it down. Otherwise it falls through the ground.
- **Draw the pilot at home while the character is at the drone.** For the
  frame's render passes, move the character home and make it visible, then
  move it back to the drone for the world's update. (Super Mario 64 does
  the same for Mario's own update and camera.) SA swaps it home before the
  render list is built and back after the effects pass. It stays filed in
  the drone's world sector, which is always scanned for drawing. Watch out
  for what runs between those two points:
  - Bone matrices are in world space and are rebuilt only when the
    character is drawn. Rebuild them after each swap. Otherwise AI code
    reads the home bones, and the character flickered at a distance on
    frames where its animations were skipped.
  - The renderer decides visibility at home. If it judged the character
    off screen, SA updated only the root of the skeleton. Force full
    animation updates.
  - SA's peds aim and fire between the render passes
    (`ProcessPedsAfterPreRender`). Every cop faced the drone but fired at
    the pilot's home spot. Move the character back to the drone around
    that call.
- **The pose has to work with the engine's animations.** A borrowed
  animation that doesn't move every bone leaves the others at identity:
  CJ's jaw twisted. Keep those bones as the idle animation left them.
  Hold your own reference on a streamed animation block. Otherwise the
  streaming frees it after a death or a long trip, and the next launch
  reads freed memory. To end the pose, blend back to the character's
  idle animation. SA has no animation of anyone holding an RC transmitter,
  but a punter reading a betting slip (`otb.ifp`, `betslp_loop`: head
  down, both hands at the waist) looks like a pilot.
- **Flying from a car: get out, stand in on foot, draw the character
  seated.** With only the "where is the player" functions moved, a
  driver didn't pick up pickups, and peds didn't look at the drone. So the
  driver gets out at once, as the game's warp-out-of-car script command
  does, and stands in as if on foot. At the end, it is warped back behind
  the wheel, and also before "move here", so the car comes along. At home
  it is drawn in its seat: its matrix relative to the car and the
  animation it sat with were saved when it got out. Use only the light
  stand-in when the character is on a mission (scripts check that the
  player stays in the car) or a passenger (there is no seat to warp it
  back into). The car needs care:
  - Keep the car radio playing. SA turns it off in the frame the player
    stops driving.
  - Keep the car from being deleted. The population removes cars far from
    the player, even the one it was driving. Mark the car as a mission
    car until the stand-in ends, then restore its old status.
  - Hold the car in place once the drone is far away (100 m), because the
    collision under it streams out and it would sink. Closer than that,
    leave it free, so a truck can still push it.
  - Set the car down after a hold. An empty car isn't simulated: it hangs
    in place with its wheels marked off the ground. When the hold ended,
    its first physics step threw it off a roof, onto its side or onto its
    roof. Placing it on its wheels (`PlaceOnRoadProperly`), then pinning
    it there with zero speed for 500 ms of game time while the wheels find
    the ground, fixed it every time.
  - Right after the warp back in, the ped's position catches up with the
    car only on the next frame. Measure anything from the car instead (a
    respawn in front of the pilot, for example).
  - Put the character in its seat yourself on the frame the stand-in
    ends. SA ends it from the drone's step, after the world's update, so
    nothing moves the ped until the next frame. It was drawn, visible
    again, where it stood in: right at the drone's camera, with its legs
    across the picture for one frame. That looked like a flicker every
    time the drone came back near the car. Set its matrix from the saved
    seat, then rebuild its frame and bone matrices at once. Do the same
    when it goes home on foot.
- **The price:** with the stand-in on, the population follows the drone,
  so the pilot's surroundings empty out ([Audio](#audio)). Players who
  want a living world around the pilot turn the stand-in off.
- **The pilot must not drop out of the pose when the stand-in starts or
  ends.** From home, the hand-over must be invisible: the pilot keeps the
  pose without a jump, a blend or a stumble. Both integrations that got
  this wrong broke the pose at every crossing of the stand-in distance:
  - GTA SA moved CJ home with `CPed::Teleport`, which cleared his tasks and
    restarted the pose from its first frame. The fix was to move him without
    the engine's teleport (set the matrix, re-file him in the world).
  - RDR2 swaps two peds: a clone stays home, Arthur goes to the drone. The
    clone used to start in the default idle and blend into the pose, while
    Arthur's pose was stopped with a slow blend-out. Arthur also came back
    with the fall he had picked up while frozen in the air at the drone, and
    the radio prop was deleted and created again. Now, in the same frame,
    the pose goes over with no blend at the same point of the clip
    (`_GET/_SET_ENTITY_ANIM_CURRENT_TIME`), the animation is updated at once
    (`FORCE_PED_AI_AND_ANIMATION_UPDATE`), the same radio is attached to
    the new hands, and Arthur's tasks are cleared before he is put back.
  - **Don't let a respawn start the stand-in again.** After
    `fpv_drone_reset` the next frames can still show the drone where it
    was. RDR2 ended the stand-in for the respawn, started it again from
    those stale frames and ended it again a frame later, which broke the
    pose twice for each R. Don't evaluate the stand-in distances until the
    frame shows the drone at its new spot (or for a few frames at most).
  - Check it from the chase or LOS view at the stand-in distance: fly back
    and forth across it and press R while standing in.
- **Hand the pilot over invisibly in every situation the character can
  pilot from: on foot, in a car (driver or passenger), on a horse or
  another mount, on a bike, in a boat, sitting, swimming.** A fix for one
  of them doesn't carry over to the others. Each puts the character in a
  different animation, and the hand-over must keep that one. The RDR2 fix
  above made the pose seamless on foot, and on a horse the animation still
  started over at every crossing of the stand-in distance. Check every
  situation the game has, from the chase and LOS views. For each one, find
  out whether the game lets a script carry the animation over (the clip and
  its time, as for the pose on foot). Where it doesn't, the swap must happen
  only while nobody can see the character:
  - RDR2 on a horse: the riding animation belongs to the mount task, and no
    native reads or sets its clip or time. The copy put in the saddle
    starts it over, and so did Arthur put back in it. So on a horse the
    stand-in starts as soon as the flight starts (the view has just cut to
    the drone) and ignores the distances. It ends only on the next cut: the
    pilot view (F), the end of the flight, or "move here". A respawn (R)
    keeps it, and the drone respawns in front of the copy's horse. Near
    home nothing about it shows: the character is invisible and the drone
    is close to the copy anyway.
  - In a car, GTA SA saves the seat matrix and the animation the driver sat
    with when it gets out, and draws it in its seat
    ([above](#standing-in-for-the-drone)). RDR2 uses only the light
    stand-in in a wagon, so nobody is swapped there.
- **Flying from a horse (or any mount) works like flying from a car.**
  Wherever a vehicle needs care, a mount needs the same, and players expect
  it to just work. RDR2 has these rules:
  - Spawn in front of the mount, from its heading and its position (the
    plain heading native), and hold it while the drone is flown, so a horse
    still trotting at launch doesn't walk into or past the drone.
  - Arthur leaves the saddle at once (no dismount to watch), the copy at
    home sits in it, and the horse is held there while the stand-in lasts.
    This swap happens only on a cut (see above).
  - Keep a borrowed horse from the population's clean-up while the
    character is away (a mission entity until the flight ends, then given
    back), but leave the player's own horse to the game.
  - At the end, the copy leaves the saddle at once, then the character gets
    back in. "Move here" brings the horse along: put it at the drone, as
    high above the ground as it stood, and the character back in the
    saddle. The first version left it 120 m behind, and to the player the
    horse had simply vanished.
  - Log when the horse is kept, held, freed, and whether it still exists
    after each step.
- **Log every change of state.** Log when the stand-in starts and ends,
  and why (on a mission, a passenger, didn't get out); when the car is
  held, released and set down (with its up vector); and the first hits on
  the stand-in that were ignored. Most of the bugs above showed up in
  those lines first.

### The drone must not start missions

**A drone near a mission marker must not start the mission.** With the
character standing in, the game finds the player inside the marker, and
flying past one cuts to a cutscene and ends the flight. Make everything
that starts a mission, a race or a side job unreachable for the drone:
markers, mission givers, ringing phones. The character still starts them
on foot, and "Move here" onto a marker may start one, since the player
asked for it.

- **Block the start, not the position.** Look for the one question the
  game asks before any mission starts and answer no while the character
  stands in. Moving the character away from markers also takes it off the
  drone for the AI, and a list of marker positions misses some.
- **Leave a running mission alone.** Its checkpoints and "go there"
  objectives still count for the drone, so block only while no mission is
  running, and put back what you changed when the stand-in ends.
- **Check what else asks the same question**, such as doors, shops and
  saves, and decide on each.
- Test it: hover inside a marker with the stand-in on, then end the flight
  and walk into the same marker. The first must do nothing, the second must
  start the mission.

In Vice City, scripts test the player's position for markers and for the
doors of interiors alike, but only the mission starts then ask
`CAN_PLAYER_START_MISSION`, which is `CPed::IsPedInControl()`. revc-fpv
sets `bIsInTheAir` on the character while it stands in and
`CTheScripts::IsPlayerOnAMission()` is false: no marker reacts, and doors
still open.

### The game's weapons against the drone

- **The drone isn't in the game's collision, so bullets fly through it.**
  Hook the game's per-bullet function and test each shot's path against
  the drone. In SA, `CWeapon::DoBulletImpact` receives every instant-hit
  bullet and shotgun pellet, from the muzzle to where it stopped, even
  when it hits nothing. A shot through a body sphere of about 6 cm breaks
  all four props. A shot through a prop's
  disc breaks that prop. A shot stops at whatever it hit, so a bullet into
  a wall never reaches a drone behind it.
- **Turn shots aimed at the stand-in onto the drone.** The AI aims at the
  stand-in's bone, which is near the drone but not on it. Rotate any
  non-player shot that passed within 1.5 m of that bone about its muzzle
  onto the drone, so it misses the drone by as much as it missed the
  bone. SA gives a helicopter gunner's shots the helicopter as their
  owner.
- What else damages the props in SA: water above a prop (the water level
  at its position), fires from the game's fire manager (on the ground, or
  following a burning car), a new explosion within its radius, and a
  turning helicopter rotor's disc.
- To debug the AI's aim, log each shot that passes within 2 m of the drone
  and where it passed relative to the drone. A bias (all shots below it,
  say) means the aim point is wrong.

### Audio

A `waveOut` thread (44.1 kHz, stereo, 16-bit, 4 × 512-frame buffers) that
pulls `fpv_audio_read` is enough, and the sound plays through the game's
output device. Stop and join it before deleting the drone.

- The sound is stereo: configure it with `fpv_audio_configure(rate, 2)` and
  `fpv_audio_read` writes interleaved left/right floats. Heard from the
  pilot, the drone is panned to its side, the far ear hears it a little
  later and duller, and behind the ear it is a little quieter and duller.
  With 1 channel you get a mono mix (no sides); with more than 2, channels
  3 and up are silent.
- **The ear, by view.** Pass it every frame with
  `fpv_audio_set_listener(position, rotation)`; what you pass depends on
  the view:
  - **The pilot view (F):** the game camera, the one the game hears its
    own sounds from. The drone is heard like every other sound of the
    game, panned where it is on the screen.
  - **The LOS view:** nothing needed. libfpv hears from its LOS camera,
    the pilot's own eyes (`frame.los_camera`, 1.6 m above
    `pilot_position`, turned to the drone): the drone ahead and in the
    middle as on the screen. Your listener is ignored there.
  - **The FPV and chase views** (heard from the pilot only when the player
    chose "the pilot"): the pilot character, never a camera away from
    them, so a drone on their left is in the left ear. See below.

  In the FPV and chase views the listener is:
  - **A first-person game** (the camera is the character's eyes): where
    its camera is when it shows the character's view.
  - **A game played in the third person** (the camera follows the
    character from behind, orbits them or is placed in the scene): the
    character's head (their eyes' height above their feet) and the way
    their body faces, level against gravity. Not the game camera: it can be
    metres away and turned another way, and the drone would be heard from
    there.
  - **While an animation turns the character** to watch the drone (a pose
    holding the radio, the head or body following it), keep the facing
    they had before it took over, the one the player gave them. The
    animation doesn't turn the ear: a real pilot's ears hear the drone
    move round them as they turn their eyes after it, and a facing that
    follows the drone keeps it centred whatever it does.

  With no listener set (a pilot with no character, as in the standalone
  example) the pilot faces north (the host's forward axis, see [Which way
  is north](#which-way-is-north)) and keeps facing it: a drone to the west
  is heard on the left, to the east on the right, to the south behind.
- Call `fpv_set_view` whenever the view changes. The player chooses where
  the drone is heard from (F8 > Camera & sound): Auto (the default) hears it
  onboard in the FPV and chase views and from the pilot in the LOS and pilot
  views, where it is quieter far away and behind walls (through the same
  collision as the drone: static surfaces, objects and the raycast
  callback), with Doppler, the ground's reflection and echoes. Without the
  call every view sounds onboard.
- **The game's own sounds from the pilot too.** While the drone is heard
  from the pilot, `frame.flags` has `FPV_DRONE_HEARD_FROM_PILOT`. Move the
  game's own listener to the pilot then, so every sound (traffic, peds,
  gunfire, explosions near the drone) is heard from where the pilot stands,
  as for a real pilot flying something far away. In the FPV and chase
  views put it at the same ear you pass to `fpv_audio_set_listener`
  there: the character's head, facing the way their body faces, so the
  game's sounds and the drone are on the same sides. In the LOS and pilot
  views the game's camera is already there. Back to the
  game's camera as soon as the flag goes. Most engines position sounds
  relative to one listener or camera; redirect that, not the render camera.
  - **If the engine has no single listener, redirect its camera reads.**
    SA positions every sound relative to `TheCamera`, and its vehicle, ped
    and weather sounds are updated from many places, so there is no single
    call to wrap. gtasa-fpv points every operand in the audio code that
    reads the camera's position or matrix (85 of them, found by
    disassembling that code) at a fake camera placed at that ear.
    (It used `frame.los_camera`, the head turned to the drone; move it to
    the character's facing.) Check every site's bytes first and patch all of
    them or none. Undo the patches when the flag goes off and when the mod
    unloads.
  - With a stand-in ([Standing in](#standing-in-for-the-drone)),
    the world's population and streaming follow the drone, so once it is far
    the pilot's surroundings empty out and get quiet (the drone and the
    world around it are heard far off, correctly). That is the price of the
    stand-in, not a reason to drop this: players who want a living world
    around the pilot turn the stand-in off (F8 > Fly > Pilot).
- There are three volumes: the motors (`fpv_audio_set_volume`, with the
  beeper switch's beeps, which come from the motors on a real quad),
  Betaflight's other beeps (`fpv_audio_set_beep_volume`) and the wind
  noise (`fpv_audio_set_wind_noise_volume`: the air over the onboard
  camera's microphone, heard onboard only). Players set them in the
  overlay; a game only calls them to follow its own volume sliders.
- The wind noise follows the drone's airspeed through the wind libfpv
  simulates, so a game that passes its weather to `fpv_wind_set` (and its
  helicopters to `fpv_wind_set_sources`) gets it right for free: a drone
  hovering in a storm or under a helicopter hears the air, one flying with
  the wind hears less. Nothing else to call.

### Sound effects for the game's reactions

Short sounds as reactions to the drone are a nice touch, and worth adding:
a click when the drone launches or a move-here works, a back sound on
recall, a buzz when an action is refused, a tick on a camera switch, and a
bump on an impact (a minimum speed, e.g. 3 m/s, and a short cooldown, so
scrapes don't play a sound on every contact frame).

- **Wire up the impact bump and listen for it in game.** rdr2-fpv shipped with
  an empty `on_frame` for it, behind a comment that described a bump, and a
  player found it by hearing nothing when the drone hit things. Log the first
  few bumps (speed, what was played) so the log shows whether it fires.
- **Make the bump sound like a whoop.** A whoop weighs 25 g: touching grass
  is a soft brush, hitting a fence a light tick. A canned "impact" is made
  for something heavy and sounds wrong on every hit. rdr2-fpv first played
  the smallest impact it found in RDR2's mission sound sets
  (`boat_impact_small`), and the player heard a barrel dropped on wet ground
  each time the drone touched grass. Listen to the sound on soft and hard
  surfaces before shipping it.
- **When scripts can't reach the game's collision sounds, let the physics
  play them.** RDR2 has no script call for its collision sounds. rdr2-fpv
  drops a small, light prop (a cigar box), invisible and with collision, a
  few centimetres off the surface at `impact.position`, moving into it along
  `-impact.normal` at the impact speed (clamped to 1 to 6 m/s). The game
  picks the sound from the surface it lands on, places it there and makes
  it as loud as the hit. Keep one prop and move it for each bump, delete it
  half a second after the last one, and leave it out of the drone's own
  rays, or the drone bumps into it.
- **Use the sounds the game already has, and libfpv's knock where it has
  none.** For the menu-like reactions (launch, recall, refused, camera
  switch) use the game's own sounds, or skip the reaction. For the impact
  bump, the game's own collision sound at the impact point is best (it picks
  the surface, places it in the world, follows the game's volume). Where the
  game has none that fits a 25 to 600 g quad, or scripts can't reach it, turn
  on libfpv's own with `fpv_audio_set_impact_sound(1)`: a short knock of the
  frame, synthesized (no sample is shipped), from about 1 m/s, with its own
  cooldown: a dull thump of the quad's mass, the clatter of its frame and
  parts (more of it the harder the hit) and, for a prop strike, the blades
  chopping the surface while the motor stalls. It is pitched by the quad's
  size (a whoop's is about twice as high as a 5"'s). It is heard where the drone is, through the same
  onboard and from-the-pilot hearing as the motors and at their volume, and
  in replays. Don't turn it on and play a game sound too: one per hit.
- Play them through the game's sound system, so they follow its volume and
  positioning: the menu sounds for actions, and the game's collision sound
  at the impact point (with the surface that was hit, if the engine picks the
  sound by surface).
- Super Mario 64 uses `SOUND_MENU_CLICK_FILE_SELECT`, `SOUND_MENU_CAMERA_BUZZ`,
  `SOUND_MENU_CHANGE_SELECT` and `SOUND_ACTION_BONK`. GTA San Andreas uses the
  frontend events 1 to 4 (select, back, highlight, error) and
  `CAudioEngine::ReportCollision` with the drone as plastic. rdr2-fpv and
  beamng-fpv use libfpv's knock (`fpv_audio_set_impact_sound`).

### Testing without a human

- `FPV_INPUT_SOURCE_HOST` / `fpv_input_set_channels` let the mod fly
  scripted test flights. The GTA IV mod's autotest arms, holds altitude,
  pitches forward into a car or ped, and logs everything. For the default
  Freestyler 5" in ANGLE mode, hover is about -0.56 throttle (−1..1).
- Log the drone state every couple of seconds (position, flags, altitude,
  throttle, `arming_disable_text`, FOV, near plane). Most bugs showed up
  there before they showed up on screen.
- Flicker is hard to see in screenshots. Count A-B-A pixel toggles across
  consecutive frames of a recording, and compare the count with and without
  the change.
- A file the test harness creates to start the autotest must be deleted
  afterwards, so a normal game start doesn't run it. A hot reload of the
  mod's core can run it again too.
- **Clean up after every scripted test, with a timeout, not just a last
  line.** A test that ends with a drone still out leaves the game stuck
  in its FPV view: the soldier's controls are held, the level's script
  waits, and the person at the PC sees a frozen game (an MW2 test left a
  disarmed drone on the ground for half an hour, and it cost a lot: the
  human waited, then had to ask). The mod must put away what its test
  launched on its own: when the script runs out, its injected channels go
  (`fpv_input_clear_channels`), and a drone it launched is stopped after a
  short idle time (codmw2-fpv: 20 s) unless the player has taken over (a
  key such as F7, C, R or F). Agents running tests also end each script
  with an explicit stop and check the log that it ran.
- Many games pause while their window doesn't have focus (GTA SA does).
  Bring the window to the front before a test, or the test only starts
  when someone clicks the game.
- Make test targets stay put. Traffic that follows the road network moves
  itself back onto the road, so the autotest marks its target car as
  abandoned. When the test needs a car that isn't there, it spawns one.
- **Replay the player's flights for anything that needs real motion.** A
  saved flight replays the same way every run, which a scripted flight
  can't match for acro moves or a crash into a particular spot. Let the
  autotest list them (`fpv_recording_count`, `fpv_recording_path`, newest
  first), play one (`fpv_replay_play`), and seek, pause and stop it
  (`fpv_replay_seek`, `fpv_replay_set_paused`, `fpv_replay_stop`).
  rdr2-fpv has `recordings`, `replay <index> [seek]`, `rseek`, `rpause`
  and `rstop`. For an A/B test, give the autotest a switch for the change
  (rdr2-fpv's `cutfix 0|1`), then run the same replay and seek point
  with the switch off and on, taking screenshots at the same moments. Ask
  the player which flights suit the test (flight mode, place, what
  happens), or check the mode and place from a screenshot of the OSD.
  Pausing a replay holds the camera still, which is a "still camera"
  case to compare against.
- Keep the scene the same between A/B shots. Set the time of day and the
  weather from the autotest (RDR2: `SET_CLOCK_TIME`, `SET_WEATHER_TYPE`).
  Fog, dusk or the sun in the lens can hide the difference, or look like
  one.

### Case study: GTA IV (1.2.0.59)

| Hook | How gtaiv-fpv does it |
|---|---|
| Loader | FusionFix's ASI loader. A small `.asi` owns the script thread, the log and the D3D hook, and hot-reloads the core DLL. |
| Script access | Aru's C++ ScriptHook, called from MinGW through mangled-name `GetProcAddress` and a hand-built `ScriptThread` vtable. Natives are called by joaat hash. |
| Coordinates | X east, Y north, Z up, metres. |
| Camera | A scripted camera. Euler order Rz(heading) Ry(roll) Rx(pitch). Per-frame near clip from frustum probes. |
| Collision | The engine's physics line probe (found by disassembly), mapped to peds, vehicles and objects through the entity pools. |
| Effects | Natives: ragdoll, damage, health, apply force. |
| Drawing | ScriptHook's D3D9 device hook. Fixed-function triangles, and the fisheye through a 64×36 grid. |
| Audio | `waveOut`. |
| Streaming | The player character used as an invisible anchor. |

### Case study: Portal 2

- Chell is the stand-in beyond 2 m (chambers are small; doors open a few
  metres before she reaches them). She is moved with the drone every
  server tick (VScript `SetOrigin`), noclip (`m_MoveType`), not drawn
  (`DisableDraw`), feet 12 units above the drone so a landed drone doesn't
  press floor buttons.
- Her eye is the drone's centre: her view offset points down from her feet
  to it. Writing `m_vecViewOffset` alone didn't last (the player's movement
  resets it every tick from the game's view vectors), so the view vectors'
  eye height is patched while she stands in. Check that what you write
  survives a frame before trusting it. Source aims at a player between 70 % and 100 % of the way from
  the feet to the eye (`CBasePlayer::BodyTarget`), so turrets shoot within
  4 units of the drone in X, Y and Z, and the server's PVS (what it sends
  the client) is the drone's. With the eye 76 units above the drone it sat
  inside ceilings, and objects near the drone flickered out.
- Her health is held at 100000 while she stands in; what she loses each
  tick breaks the drone's props, and is topped up again.
- An early version made her notarget and immune: turrets ignored the drone,
  which took the game out of it. Don't.
- Going home lands a tick later: until her position catches up, she counts
  as home, or the stand-in restarts at once with the drone as her spot.
  On a moving floor (the arrival elevator), keep the spot relative to it.

### Case study: GTA San Andreas (1.0 US)

| Hook | How gtasa-fpv does it |
|---|---|
| Loader | Modloader loads a small `.asi` from `modloader/FPV Drone/`. It owns the log and hot-reloads the core DLL. The game loop is entered by redirecting `Idle`'s call to `CGame::Process`, chained after CLEO. |
| Script access | None: calls into the exe at fixed addresses, checked against the community `gta_sa.pdb`. Every detour checks the prologue bytes first. |
| Coordinates | X east, Y north, Z up, metres (as GTA IV). |
| Camera | Written inside `CCamera::Process` at its `SetFOV` call: the camera matrix (its "right" is screen left), the near plane from frustum probes, and an FOV converted through the view window's scale. Replays and frozen worlds apply it after `CGame::Process`. |
| Collision | `CWorld::ProcessLineOfSight` with every entity type in one call, ignoring the player ped. |
| Effects | `CWeapon::GenerateDamageEvent` for peds, damage and a push for vehicles. Bullets through the drone come from a `DoBulletImpact` detour. Sounds are frontend events and `ReportCollision` (the drone as plastic). |
| Drawing | The D3D9 device from RenderWare. The OSD, overlay and fisheye go as in GTA IV. The drone model and the pilot's radio are fixed-function triangles with the game's transforms and light. |
| Audio | `waveOut`. The game's own sounds move to the pilot when the drone is heard from there, by re-pointing the audio code's camera operands. |
| Wind | The weather's wind and direction, helicopter rotors and explosions ([Wind](#case-study-gta-san-andreas)). |
| Streaming | `FindPlayerCoors` and `FindPlayerCentreOfWorld*` detoured to the drone, and CJ himself at the drone (out of his car if he was driving), drawn at home ([Standing in](#standing-in-for-the-drone)). |

### Case study: Red Dead Redemption 2 (1.0.1491.50)

| Hook | How rdr2-fpv does it |
|---|---|
| Loader | ScriptHookRDR2's ASI loader. A small `.asi` owns the log, the script fiber and the DX12/Vulkan present hooks, and hot-reloads the core DLL. |
| Script access | ScriptHookRDR2's natives, resolved by mangled name with `GetProcAddress`. Wrappers are generated from alloc8or's rdr3-nativedb-data. |
| Coordinates | X east, Y north, Z up, metres. Heading 0 = north, counter-clockwise. |
| Camera | A scripted camera. `SET_CAM_ROT(pitch, roll, yaw, order 2)` = Rz(yaw) Rx(pitch) Ry(roll), vertical FOV. After `SET_CAM_COORD` and `SET_CAM_ROT` it clears the frame's cut flags, found by a byte pattern, so TAA and motion blur work in flight; if the pattern isn't found it falls back to an invisible carrier prop for the position. `SET_CAM_MOTION_BLUR_STRENGTH` 0.25 ([Coordinates and the camera](#coordinates-and-the-camera)). |
| Collision | `START_EXPENSIVE_SYNCHRONOUS_SHAPE_TEST_LOS_PROBE` (map, vehicles, peds, objects; not river water or foliage). |
| Water | Several queries in turn ([Damage](#damage)). |
| Effects | Ragdoll and `APPLY_DAMAGE_TO_PED` with Arthur as the attacker; forces on wagons and props. The bump is an invisible light prop dropped onto the surface at the impact point, so the game's physics plays that surface's collision sound. |
| Drawing | D3D11On12 on the game's DX12 queue, or a D3D11 device sharing textures and a fence with Vulkan. The drone is built from the game's own small props, posed every frame (no model streaming); markers for a part no prop fits. |
| Streaming | Arthur himself at the drone (invisible, frozen, without collision), a clone at home in the pose or in the saddle. On a mission only the focus moves (`SET_FOCUS_POS_AND_VEL`). |

### Case study: Super Mario 64 on the PS Vita (sm64ex-fpv)

| Hook | How sm64ex-fpv's `vita` build does it |
|---|---|
| Build | The game's Makefile (`TARGET_VITA=1 FPV_DRONE=1`) links `libfpv.a` from `build/vita` with whole-archive pthread, and packs a VPK with the first-run Betaflight diff as `app0:bf_config.txt`. |
| CPU | Clocks at 444/222/222/166 MHz, the game at 30 fps (its interpolation off), audio at 32 kHz, a 192 MB C heap. The simulation thread has core 1. |
| Collision | The level's collision triangles as one static mesh, reloaded on each area change. Flying low cost 2 ms per simulated ms until libfpv gathered triangles once per step (D44); the game's 30 fps never dropped, the simulation did. |
| Input | The console's controls as libfpv's "PS Vita" gamepad. The game's own controls stay on SDL's gamepad. Two fingers open the overlay; one finger is its mouse. The IME opens on a tap in a text field. |
| Drawing | vitaGL. The scene goes to a framebuffer object, the lens reads its texture, and the OSD and overlay draw over it. The first version copied the back buffer and stuttered in the FPV view only. |
