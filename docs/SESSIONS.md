# Real flight sessions: syncing blackbox, DVR and audio

How to turn a session of real flights (Betaflight blackbox, goggles DVR, the
pilot's audio) into data synced on one timeline, with marked stretches worth
fitting libfpv's physics against. It's written from the first two sessions
(2026-12-26 and 2026-12-27, a BETAFPV Air65 on Betaflight 2026.6.0-alpha).

The physics training on these two sessions is at the end ("Physics
training", and `docs/DECISIONS.md` D63). Add what a new session teaches
there, and its own results.

## The data

Sessions go in `data/sessions/<YYYYMMDD>-<n>/` (`data/` is gitignored, so none
of this is ever committed):

| File | What |
|---|---|
| `btfl_<session>.bbl` | A dump of the flight controller's whole 16 MB flash. It holds **every** log since the flash was last erased, one log per arm. |
| `<session> VID000NN.mov` | Goggles DVR, 720x480, nominal 60 fps, H.264. **One file per FC power-up** (a battery). The audio track is silent. The file dates are wrong (the DVR's clock isn't set). |
| `<session>.m4a` (optional) | The pilot's phone recording (Voice Memos): their voice, the motors and a lot of wind. On day 27 the phone lay on the car's roof, over the driver. |

## Tools

The tools are in `tools/sessions/`:

| File | What |
|---|---|
| `setup.sh` | Builds `blackbox_decode` (betaflight/blackbox-tools) and a Python venv in the work folder. Safe to re-run. |
| `run.sh SESSION...` | The whole pipeline (`sync.py` → `markers.py` → `render.py`), each step under a memory cap. `--step NAME` runs one step. |
| `sheets.sh SESSION [EVERY]` | Contact sheets of the DVR files, for watching them. |
| `sync.py` | Decodes the dumps, finds the boots and flights, matches the DVR and audio, writes `sync.json`. |
| `flow_worker.py` | Camera motion of one video (one process per video, called by `sync.py`). |
| `markers.py` | The markers, plus the DVR notes from `notes.json`, written to `markers.json`. |
| `render.py` | `SYNC.md`, with `sync.json` and `markers.json` copied next to the session's data. |
| `common.py` | Shared paths and loaders. |

```sh
tools/sessions/setup.sh
tools/sessions/sheets.sh data/sessions/<session>       # watch these, write notes.json
tools/sessions/run.sh data/sessions/<session>
```

- **Work folder:** `data/sessions/_work/` (gitignored); set
  `LIBFPV_SESSIONS_WORK` to use another one. It holds the decoder, the venv
  and a cache per session (`<session>/bbl`, `flow`, `sheets`, the JSON). Delete
  a cached file to recompute it. Keep it out of `/tmp`: `wsl --shutdown`
  clears `/tmp`, and a session's work was lost that way.
- **Inputs:** any number of `.bbl`/`.bfl` dumps, `.mov`/`.mp4`/`.avi`/`.mkv`
  videos and `.m4a`/`.wav`/`.mp3`/... recordings in the session folder. The
  motor pole count and the accelerometer's 1 g scale come from each log's
  header, the frame rate from the video, and the cell count from the resting
  voltage.
- **Logs without some fields** (no bidirectional DShot, so no eRPM; no RSSI
  channel; no current sensor) still work: they skip the audio match and the
  markers that need the missing field.
- **`<session>/notes.json`:** what a person adds by hand. `render.py` places
  each note on every clock:

  ```json
  {
   "dvr": [{"video": "<file name>", "start": "1:08", "end": "1:32",
            "kind": "high", "note": "what the DVR shows"}],
   "caveats": ["- markdown lines for SYNC.md's Caveats"]
  }
  ```

  The kinds used so far are `high`, `range`, `car`, `cms` and `unlogged`.
  Times can be seconds or `m:ss`. `render.py` adds the caveats it can work
  out itself: a full flash, logs that were cut, boots with no DVR or audio,
  the firmware, and the raw mode flags.

**Memory.** WSL puts every process in systemd's `init.scope`. Before
`DefaultOOMPolicy=continue` was set in `/etc/systemd/system.conf.d/oom.conf`,
one OOM kill stopped the whole scope: the terminal and Claude died, and
anything restarted died again 90 s later. Even with the fix, run each heavy
step on its own under a cap:
`systemd-run --user --scope -q -p MemoryMax=6000M -p MemorySwapMax=0 ...` (`run.sh`
does this; set `MEMORY_MAX` to change the cap).
Whisper `medium` and a whole-file 5 ms spectrogram of 16 minutes of audio,
run at the same time, were the OOM. Compute spectrograms in slices.

## Procedure

### 1. Decode the blackbox (`sync.py`)

`blackbox_decode --unit-frame-time s log.bbl` writes `log.NN.csv` and
`log.NN.event` for every log in the dump. Each log is compressed to an
`.npz` (time, gyro, rc, setpoint, motor, eRPM, acc, vbat, current, rssi, mAh).

- **Boots:** `time (s)` counts from FC power-up, so a log that starts earlier
  than the previous one ended starts a new boot, which means a new battery.
  All times are "fc time within a boot".
- **Flights:** logs that last more than 2 s and raise the throttle above
  1050. The rest are arm/disarm blips on the ground.
- **Flash full:** check
  `len(open(bbl,'rb').read().rstrip(b'\xff'))` against the file size. When
  it's 100 %, the last log has no "Log clean end" event and the rest of
  that flight is only on the DVR. A missing clean end with more logs after
  it is a brownout instead.

### 2. Blackbox → DVR (`sync.py`)

1. **Camera motion per frame.** Decode the video as 360x240 gray, track
   `goodFeaturesToTrack` → `calcOpticalFlowPyrLK` inside a central mask (to
   stay off the OSD), and fit `estimateAffinePartial2D` (RANSAC). This gives
   the image shift x and y and the rotation. Frames with an inlier ratio under
   0.4 are masked out. The DVR's static noise between boots falls out this
   way.
2. **Coarse.** Resample the gyro at 60 Hz, then compute a masked normalized
   cross-correlation of rotation↔roll, x↔yaw and y↔pitch against every
   video, summing the |r|. The peak gives the video file and the offset.
   Vote per boot (all flights of a boot share one map).
   Good matches had r 0.7–0.8; the weakest real one was 0.46 (day 26's
   first battery, at dusk).
3. **Fine.** In 10 s windows, search ±0.4 s around the coarse offset at
   1/240 s steps and keep windows with mean |r| > 0.5. Then fit
   `video_t = slope × fc_t + intercept` per boot, weighted by r.
   Residuals were 3–6 ms (14 ms for the dusk battery).

### 3. Blackbox → audio (`sync.py`)

The motors are audible even through the wind. Mechanical rpm =
eRPM field × 100 / pole pairs (12 poles → 6), so the tone is rpm/60 Hz,
with harmonics.

1. **Whitened spectrogram**, 150–5000 Hz: log power, minus a median across
   9–15 neighbouring frequency bins (removes the broadband wind), minus each
   bin's median over time (removes steady tones), clipped to [-3, 6].
2. **Template:** for each motor, harmonics 1–6 of its tone along the log.
3. **Coarse** (20 ms hop, in 60 s chunks): correlate the template with the
   spectrogram per frequency bin. Sum the score over all flights of the boot
   (one shared offset) and take the peak, reporting its z-score. Real matches
   were z 5.5–9.4.
4. **Fine** (5 ms hop, sliced spectrograms): use 8 s windows, ±0.4 s, and
   keep windows with z > 3. Fit the line, dropping outliers over 30 ms.
   Residuals were 2–5 ms.
5. **Boots the audio can't place** (short hops, faint tone): search only
   where the order of batteries allows, which is after the previous boot's
   last flight and before the next boot's power-up. Place the most
   confident first and mark the result `audio_estimate`, low confidence.

A cross-check that the maps are right: across boots, each clock's slope
comes out nearly the same. On day 27 the DVR was 0.99867–0.99874 against the
FC (one 0.99794 on a 6-window fit) and the phone 0.99965–0.99969 (one 0.99953).

### 4. Markers (`markers.py`)

The log is resampled at 100 Hz, and attitude comes from gyro integration
with a weak accelerometer pull (Mahony, kp 0.02).

| Kind | Rule |
|---|---|
| `hover` | throttle > 1150, gyro norm < 60°/s, sticks within ±120, throttle std < 50, for ≥ 1.5 s. Battery: `charged` ≥ 3.70 V loaded, `low` < 3.45 V. |
| `punch` | throttle ≥ 1900 for ≥ 0.3 s, with peak rpm, current and voltage sag |
| `push` | ≥ 30° nose-down (≤ 80° tilt, gyro < 250°/s) for ≥ 1.5 s, throttle > 1450 |
| `flip` / `impact` | gyro ≥ 700°/s / \|acc\| ≥ 5 g |
| `low_link` | the session's lowest 3 % of the log's rssi channel, ≥ 1 s |

Every marker carries its time on each clock and the DVR's image motion.

**Watch the DVR too.** Height, range, what the pilot was doing and unlogged
flights only show there. Contact sheets every 4 s are enough
(`tools/sessions/sheets.sh`, 36 frames per image, so about 2.5 minutes each).
Write what they show into `notes.json`:
- high climbs (looking down on the ground)
- range pushes (the VTX power raised on the OSD, the picture breaking up)
- LOW BATTERY / LAND NOW warnings
- the post-flight stats screen (min RSSI dBm, used mAh, BLACKBOX %)
- CMS menus, such as an erase of the flash

### 5. Output (`render.py`)

Each session folder gets `SYNC.md` (to read), plus `sync.json` (the clock map
per boot, flights on every clock) and `markers.json` (the markers and DVR
notes). Spot-check one sharp event: for example, a flip's mapped video time
should show the frame spinning there.

## What we learned (Air65, Betaflight 2026.6.0-alpha)

- **The decoder mislabels the mode flags.** blackbox-tools calls bit 0
  "ANGLE_MODE", but on this firmware it's the arm box. The pilot flies
  ACRO, with AIR toggled on a switch. Bit 24 is air mode: it follows the OSD's
  AIR/ACRO. Bit 18 is unknown. Read raw flags from the `.event` files.
- **The logged quaternion (`imuQuaternion[0..2]`)** couldn't be decoded to
  match the accelerometer at rest. No scale (1e4, 2^14, 2^15), axis order or
  sign worked. Integrate the gyro instead.
- **The accelerometer has a 9–12° body-fixed offset.** It shows at rest, and
  in steady hovers it points the same way in the body whatever the heading,
  so it's calibration or mounting, not wind. Tilt-based wind estimates from
  it are wrong.
- **In steady hovers |acc| reads ~0.66 g** (0.99 g at rest). It hasn't been
  explained (vibration rectification?). Don't fit thrust to it before
  checking.
- **Hover:** ~26.5k rpm throughout. The throttle rises from ~1345 at 3.8 V
  loaded to ~1420 at 3.3 V.
- **Punches** reach 53–56k rpm and 11–13 A, with the pack sagging to
  2.9–3.4 V.
- **No baro, GPS or magnetometer.** Height, distance and wind come only from
  the DVR. Headings are gyro-integrated and relative.
- **Clock drift.** The DVR is ~0.13 % slower than the FC (frames at ~59.94 Hz,
  labelled 60) and the phone ~0.03 %. Fit a slope per boot; a constant
  offset drifts by ~0.1 s over a flight.
- **Logging fills the flash.** At 3.2 kHz, 16 MB lasted ~2.4 min of flight;
  at ~812 Hz, ~8 min. Both sessions ran out. Ask the pilot to erase it
  before a session (in the CMS: Features > Blackbox > Erase flash).
- **The DVR can miss a battery.** Day 27 had six boots but four DVR files:
  the two short hops on a dying pack have none.
- **Speech recognition is useless on this audio.** Whisper (with or without
  VAD, medium model) heard only wind and hallucinated ("thanks for
  watching"). Ask the pilot for notes in writing, or to speak with the phone
  close and sheltered.

## Checklist for a new session

1. Check the OOM fix is still in place (`systemctl show init.scope -p
   OOMPolicy` should say `continue`), then run `tools/sessions/setup.sh`.
2. Look at what's there (`ffprobe` the media).
3. `tools/sessions/run.sh --step sync <session>`. Check every boot got a
   video and audio map with small residuals and similar slopes. Investigate
   any boot that didn't.
4. `tools/sessions/sheets.sh <session>` and watch every sheet. Write the
   session's `notes.json` (DVR notes, caveats).
5. `tools/sessions/run.sh --step "markers render" <session>`. Spot-check one
   sharp event (a flip) in the DVR at its mapped time.
6. Report to the user: what's synced, what isn't (unlogged flights, a full
   flash, missing DVR), and the markers they asked for. If they asked for a
   kind of marker the data can't show (wind, for one), say why.

- **One pack of day 27 is defective** (boots 2 and 3, the pilot's account):
  it browned out in flight, the quad fell and lost the link, rebooted by
  itself and was flown back to the car on it (2.2-2.7 V under load).
  Mark such packs in `notes.json` (`"packs": {"defective": [boot, ...]}`):
  the battery fit leaves them out.
- **The satellite imagery is older than the field.** The take-off spot is a
  grass field in Esri's imagery, but a parking lot now (the pilot's word,
  and the DVR). Take the layout from the DVR.

## Physics training

Done for the Air65 II on 2026-12-26 and 2026-12-27; what changed and why
is `docs/DECISIONS.md` D63. The tools are in `tools/sessions/training/`
(work files in `<work>/training/`):

| File | What |
|---|---|
| `data.py` | Every log as SI arrays: motor command 0..1 as SimITL reads it, rpm from eRPM, volts, amps, gyro, acc in g, sticks. |
| `fit_motor.py` | SimITL's motor, ESC and static prop-torque equations (numba), driven by the logged command and the **measured** pack voltage, fitted to every motor's rpm and the pack current of every sample. Once with each motor free (how unequal this quad's are), once with the preset's spread. |
| `fit_battery.py` | The pack's open-circuit curve (knots in share used) and resistance, fitted to the voltage of each battery's whole discharge, the current integrated across its logs and the gaps between them; each pack's starting charge is fitted too. |
| `fit_inertia.py` | Angular acceleration against the rotors' torque from rpm. Too noisy outdoors to use (r 0.2-0.4); kept as a check. |
| `replay.cpp`, `build.sh` | The harness: a headless Linux libfpv (`build/train`) flying a log's sticks through the public API, sampling the frame at 1 kHz. Holds the quad where the real one rests, aligns its attitude to the real one when asked, optional wind, optional free air (no ground). Cycles the arm switch when Betaflight latches it (a quick arm after a disarm). |
| `replay.py` | Builds the harness input per battery (all its logs in order, the gaps flown disarmed), runs it, puts both sides on one timeline (`replay/<tag>/*.npz`) and scores them (rpm, command, volts, amps, gyro, throttle and rate bands, height at each landing). |
| `attitude.py` | The real attitude: the gyro integrated from each rest (level or upside down; the accelerometer's tilt isn't trusted on this quad). |
| `presets.py` | Trial presets in the harness's data folder: the built-in Air65 II with fitted keys swapped in, one per battery so each starts as charged as the real one was. |
| `train.py` | The loop: fitted motor and pack in, prop thrust from the hops' height error, then an inertia scan scored by rate tracking. |
| `audio_track.py` | Distance and radial speed from the pilot's audio (below). |
| `replay_path.py` | The replay on a path known from the car, reset every second: drift (`score`), Lava's bins (`bins`), drag and wind fitted on one log and tested on another (`fit`). Use this instead of `fit_drag.py` where there is such a path. |
| `fit_drag.py` | Frame and rotor drag and a wind per session, from the trusted stretches of the paths found in the DVR (`car_pose.py path`, or `locate.py`): the replay is put where the real quad was every 2 s (`--window`; it prints each battery's best, and they must agree before a preset changes) (position, velocity, attitude) and scored by where it gets to (see "Scene reconstruction"). |

Order: `build.sh`, `fit_motor.py`, `fit_battery.py`, `train.py`,
`audio_track.py`; `replay.py --free --tag X` for any preset. Each takes
seconds to a couple of minutes; run them under the memory cap anyway.

**Method ([Lava FPV](https://github.com/Lavagnou)'s, adapted).** Lava's `ucr-replay` flies the recorded
sticks and resets position, speed and rotation every second (3 s in
rotations), then compares binned metrics. Here there is no position: the
quad has no GPS or baro. So the replay is put down where the real quad
rests, its attitude is set to the real one once a second in calm flight
(gyro under 150 deg/s), and it keeps its own position and velocity. In free
air (no ground at all), its height where the real quad lands is the whole
hop's error in vertical force: `2 h / T²` over every hop, weighted by
length, is the thrust excess. Without the alignment that height is mostly
attitude drift (a hop of 100 s came down 118 m off; aligned, 8 m).

**Audio as a distance sensor.** The log gives each motor's rpm, so the tone
is known; the pilot hears it late by distance / 343 m/s and Doppler-shifted
by the radial speed. `audio_track.py` scores every 0.25 s frame against
every delay (0-1.2 s) and shift, and a Viterbi pass keeps the delay track
whose changes agree with its Doppler (they're the same radial speed). Where
the sound is clear the two agree within 0.4 m/s (median). Day 27's range
push goes out to about 120 m and back. The audio map's intercept was fitted
on close flying, so distances are relative to the take-off spot beside the
pilot. **Don't use it for close flying:** around the car it says 8-25 m where
the DVR's path puts the quad 1-5 m away. Its far distances haven't been checked against
a path.

**Results.** See D63. In short: the battery model was most of the error
(the old preset read 0.12-0.39 V high, so the motors spun 12-22 % fast and
the replays climbed 60-250 m); now rpm is within 1-3.5 %, volts within
0.03 V, amps within 0.2 A, and landings within 7-22 m.

**What these sessions can't train.** Frame drag and wind: the replay's
heading drifts from the real one and only the distance from the pilot is
known, so a fitted wind made the distance match worse. Inertia: the scan
moves rate tracking by under 1 deg/s. For those, a session needs a
position reference: GPS on the quad, or DVR frames matched to the mapped
field (scene reconstruction).

**Scene.** The field is rebuilt in `data/scenes/<field>/`; see
"Scene reconstruction" below.

### To do (not yet)

- **Motor sound.** Done (2026-12-29): see "Motor sound" below and
  `docs/DECISIONS.md` D66.
- **OSD with analog effects.** Done (2026-12-30): see "Analog video and OSD"
  below and `docs/DECISIONS.md` D70.
- **Attitude from vision.** The gyro's integrated attitude is off by up
  to 120 degrees after a flip sequence (see "Scene reconstruction"); a
  horizon or ground-plane fit on every DVR frame could re-level it, and
  then the low flying (most of these sessions) could be found too.
- **The other batteries' paths** (VID00034-36, then the 26th, which needs its
  car placed): only the points to read are new. Then fit drag on all of them
  and test it on one left out.
- **The VID00034 dive with the right lens.** Its path and the car's place in
  the scene still come from the wrong one.
- **A better car tracker**, as soon as a CUDA-enabled GPU is available
  (the RTX 5060 Ti or a rented one: this PC's RX 580 and WSL have no
  CUDA). This follows the plan "Drone pose tracker: todo"
  (https://claude.ai/artifact/RSwcopf85DpRnL7qUdcmUP). It replaces
  `car_pose.py track`'s outline matching with neural matching between
  the DVR and renders of the 1:1 Clio model, then smooths the whole
  flight at once. It is video-only and treats the Air65 II's gyro as too
  imprecise to rely on. (Written about `car_pose.py track`. The `car_*.py`
  tools now do tasks 1, 2, 6 and 7 without CUDA; what's left to gain is
  fewer points to read by hand and the gaps without the car.)
  - **What it fixes.** In the current output the local fit works:
    115.2-116.7 s follows the car well. Finding the pose, checking it and
    bridging gaps do not:
    - wrong poses pass the check (113.7 s: an outline over half the
      image accepted at 0.52);
    - the score doesn't separate good from bad (0.67 is a good fit at
      116.2 s, 0.72 is offset at 108.0 s);
    - the front and rear flip;
    - "coast" drifts off the car within 0.5 s (114.2-114.7 s).

    A white car under a grey sky, with a second white car near, is hard
    for outline or colour matching.
  - **Measure and prepare first.** Without a reference error, no method
    can be compared with another.
    1. *Reference set:* on about 20 frames, click wheel centres, light
       corners and badge points, and solve each pose from them, with its
       reprojection error in pixels. Include close-ups, cut-off views and
       the failures at 108.0, 113.7 and 114.2 s. These frames are never
       used for tracking.
    2. *Score the current tracker* against it: the median and worst
       error in cm and degrees, the flips and the false accepts.
    3. *Clean the video:* split interlaced frames into fields with their
       own timestamps, drop glitched fields, mask the OSD, and undistort
       with the C03 lens profile, until straight edges stay straight.
  - **Find the pose in each frame.**
    4. *Metric6D* (https://github.com/gaoxiang12/Metric6D), its video
       tracking command with the Clio mesh and the real intrinsics
       (undistorted images only). It is scored on the reference set. If
       close-ups fail, go to 5, else feed its poses to 7.
       - Limits: released December 2026, no paper, tested mostly on
         small objects.
       - Licence: MIT, but its nvdiffrast renderer is non-commercial.
    5. *Render and match:* render the Clio from candidate poses, match
       each render to the frame with RoMa v2
       (https://github.com/Parskatt/romav2: MIT except its DINOv3 part),
       lift the matches to 3D with the render's depth, and solve with
       PoseLib (BSD-3, takes OpenCV fisheye). Done when it beats the
       current median error. GoTrack (facebookresearch, non-commercial,
       no frame-to-frame tracking in its public code) is an alternative.
    6. *Acceptance:* on the count of consistent matches, their spread
       over the car and the reprojection error, not outline overlap;
       always try a candidate turned 180 degrees. Done when the reference
       set has no false accept and no flip.
  - **Join the frames.**
    7. *Whole-flight smoothing in GTSAM* (BSD): the accepted poses,
       frame-to-frame motion from the video and a smooth-motion prior,
       outliers down-weighted. It fills gaps from both sides, with an
       uncertainty per frame (no more "coast"). ADR-FGO
       (arxiv 2603.02742) got about 6 cm on racing drones, but with an
       IMU: expect worse from analog video alone.
    8. *Front or rear over time:* keep several candidate orientations per
       frame and pick the sequence the video's motion agrees with (as
       HAT does, arxiv 2609.21597). It can't recover an orientation
       missing from the candidates.
    9. *The surroundings:* the tree line and ground (the LiDAR scene)
       hold the orientation where the car leaves the image.
  - **Optional.**
    10. *The gyro's error, once:* gyro rotation against video rotation
        over 0.1-0.5 s in well-tracked stretches, after fitting the time
        offset, the clock rate (the Cobra X V4 runs 0.353 % off, about
        0.35 s per 100 s, which would make a good gyro look wrong), a
        constant bias and the camera tilt. Keep the gyro out unless it
        beats task 7's video-only motion.
        - Note: the current tracker does lean on the gyro's
          frame-to-frame rotation, which held well over 1/30 s.
  - GeoTracker for Blender (KeenTools, commercial, about $20 a month)
    is a semi-manual fallback for one clip.

## Analog video and OSD

`tools/sessions/video/` compares the analog feed with the DVR, field by field.
The simulated side is the real renderer (`fpv_video_gl3.h`) and the real link
model, run offscreen over the clip's own picture with its OSD painted out and
the same text drawn again.

| File | What |
|---|---|
| `video_ab.py build` | Compiles `feed_render.cpp` into `_work/video/`. |
| `video_ab.py ab CASE` | Side-by-sides and figures for a stretch of a clip (`sky`: VID00033 at 40 s, which the renderer was fitted to; `menu`: VID00031 at 60 s, which it was not). `rssi=-95 k=3` and the like go to the link. |
| `video_ab.py grain VIDEO START X Y W H` | The DVR's grain over a flat area. |
| `fit_osd.py` | The luma filter and the colour model, fitted from known glyphs. |

Run them in the sessions' venv, under a memory cap. What we learned:

- **The DVR writes one field a frame**, at 59.94 frames/s, so every frame is a
  field and what alternates between frames alternates between fields.
- **The OSD doesn't move between fields, the picture does**, by about 1.1 of
  the 480 rows.
- **The OSD's column wanders** by up to a sample, even within a clip (0, 0.25,
  0.5, 0.75 and 1 all occur). Allow for it before reading a glyph error: half a
  sample alone gives some 25 levels rms.
- **The dBm on the OSD is the radio's link**, not the video's: don't fit the
  grain to it.
- **Mask the OSD out by cropping, not by painting over it**, before measuring
  edges: the painted areas make edges of their own.
- **A menu page flashes by**: check that the text holds through the whole
  stretch before using it.
- **Compare grain as a picture, at each signal strength**, not only its
  correlations: put contrast-stretched flat patches side by side, and look at
  the kurtosis and at how the strength varies over a patch. Take the difference
  of fields two apart so the scene drops out, and leave out moving scenery:
  grass passes for noise.
- **Never measure noise over a whole frame**: the OSD and the scene's edges
  count as noise, and clean frames came out as the noisiest. Take the median
  over many small boxes of sky, and look at the frames it picks. Good weak
  references: VID00036 at 82 s, VID00035 at 46 s, VID00031 at 346 s.
- **The grain's floor is part codec**: on clean signal its correlation from
  field to field changes from clip to clip (0.02 to 0.5).

## Motor sound

The synth's whoop sound was measured in day 27's recording (`docs/DECISIONS.md`
D66). It needs a path in the car's frame (`car_smooth.py`'s
`flight_<video>_l<log>.npz`) and the phone's place. In
`tools/sessions/training/`:

| File | What |
|---|---|
| `roof_view.py SESSION --scene DIR --out DIR [--each]` | The car's roof from straight above, out of every DVR frame that sees it: shows where the phone lay. Its place goes into `notes.json` as `"phone": {"pos": [nose, left, up]}` (metres, the car's frame). |
| `sound_data.py` | The recording cut into 43 ms frames, each with the motors' rpm and rotor phases, the distance and both directions. |
| `sound_measure.py clock SESSION` | The audio map's leftover offset per log, from the blades' tones. |
| `sound_measure.py frames SESSION` | Every frame's shaft orders and noise bands. Four orders where no tone can be are measured too: they must come out as nothing. |
| `sound_fit.py SESSION` | The noise against rpm, current, distance, direction and the roof's shadow. Its line fit is only a first look: use `sound_compare.py`'s levels. |
| `sound_compare.py SESSION [--generic]` | The real synth code playing the logged flights, measured the same way as the recording: the differences in dB. This is what the preset was tuned on (logs 5, 6, 8, 9) and checked on (15, 17, 20, 22). |
| `sound_listen.py SESSION OUT name:log:from:to...` | WAVs to judge by ear: the recording, the generic sound, the measured one. |

What it taught:

- **The phone lay at (0.08, 0.44, 1.44)**, face up, about 10 cm behind the
  windscreen, in the same place for all four batteries. `check_track.py` and
  `locate.py` call it "in the car", which is close enough for them.
- **Travel time is a good check of everything at once.** With the path, the
  phone's place and the clocks right, every log's tones line up best at the
  same offset (-8 to -12 ms: the travel time that the audio map's intercept
  had swallowed).
- **The phone didn't compress the sound:** the highs fall as distance^-0.97.
  Against audio_track.py's wrong distances it looked as if it did.
- **The roof casts a shadow:** a quad under the phone's horizon loses up to
  20 dB of its highs. Levels come from frames above it only.
  `sound_listen.py` puts a rough shadow back on, and makes the synth too
  quiet (often by 10 dB) while the quad is just under the phone's horizon.
- **Average with medians over half-second blocks.** Gusts and voices are loud
  enough to own a mean.
- **Don't trust the phone's top octave.** Its noise rises above 10 kHz (the
  microphone) and stops at 16 kHz (AAC). Fitted as it was, it sounded like a
  "shh": the synth stays under the recording there.
- **For next time:** a minute of hover at 1-2 m with the phone sheltered from
  the wind would give the noise under 2 kHz, which this recording can't.

## Scene reconstruction

The flying field is rebuilt once and reused by every session flown there (its
place is only in the gitignored `data/`: never write it here):
`data/scenes/<field>/` (gitignored, like all of `data/`). The tools are
in `tools/sessions/scene/`:

| File | What |
|---|---|
| `scene.py fetch DIR` | IGN's orthophoto (WMTS, z19, 0.21 m/px) and LiDAR HD terrain and surface (WMS, 0.5 m) around the origin, into `DIR/cache/`. |
| `scene.py add-image DIR IMG` | Registers a newer picture (a map app's screenshot) onto the built texture: SIFT, then a similarity (scale, rotation, shift: never stretched). `--valid` rows and `--mask` boxes leave out the app's buttons and labels. |
| `scene.py build DIR` | From `DIR/scene.json`: the texture (orthophoto, with the registered images feathered over it), the ground (LiDAR terrain; trees and buildings over 1.2 m kept from the surface model; "cleared" areas reset to bare ground; berms raised), the gate, the cars. Writes `scene.glb` and `collision.bin`, and `scene_<session>.glb` / `collision_<session>.bin` for a session with its own parked cars, plus `ground.npz`, `texture.jpg`, `preview.jpg`. |
| `fpv_view.py` | Renders the scene as the goggles saw it: a cube map, then the lens's fisheye (`theta = r (1 + k1 r^2)`) into the DVR's 720x480 storage of a 4:3 picture. GPU through Mesa's d3d12 driver on WSL (5 ms a frame; llvmpipe 130 ms; `LIBFPV_SCENE_GL=llvmpipe` forces it). |
| `locate.py calibrate DIR SESSION...` | The camera (focal, fisheye k1, uptilt, centre) from clicked points (`DIR/calib_points.json`: the berm's corners in a few DVR frames). Writes `DIR/camera.json`: **don't run it again for the Air65 II**, whose file now holds the much better lens from the car (below). |
| `locate.py track DIR SESSION... [--only S_bN]` | Finds the quad in every DVR frame (5 Hz) and smooths it into a path per log: `<work>/<session>/track_b<boot>.npz`. |
| `check_track.py DIR SESSION...` | Checks the paths without the video: against the pilot's audio (distance from the car), still at the rests, and against audio the smoother didn't see. |
| `car_pose.py heading DIR SESSION` | The pilot's car's place and heading from trusted high frames that see it; overlays to check (`--write` puts them in `scene.json`). |
| `car_pose.py track DIR SESSION [--boot N]` | The camera's pose from the pilot's car wherever it is in view (below): `<work>/scene/car_track/`. |
| `car_pose.py path DIR SESSION` | One path per log from the car's fits and the trusted berm matches: `<work>/<session>/path_b<boot>.npz`. |
| `car_points.py`, `car_solve.py`, `car_track.py`, `car_fill.py`, `car_smooth.py`, `car_check.py` | A whole battery's path from the pilot's car, with its uncertainty: use these, not `car_pose.py track` and `path` (see "Points on the car"). `car_view.py` draws the car through the lens and matches its edges. |
| `replay_video.py SESSION VIDEO --scene DIR --log N... --out FILE.mp4` | The DVR and the simulated flight side by side, whole and at full rate (see "The replay on a known path"). |
| `side_by_side.py DIR SESSION` | The DVR beside the scene rendered from the found pose and from the simulated quad's (`fit_drag.py`'s replay). |

`../training/fit_drag.py` then fits drag and wind on the paths (below).
The standalone example flies a scene: `fpv_standalone --scene
data/scenes/<field>/scene_<session>.glb` (the glb is drawn and its
triangles collide).

**`scene.json`.** All the hand-made knowledge, in east/north metres from
the origin (`"en"`) or in a registered image's pixels (`"px"` +
`"image"`): `origin`, `half_size_m` (200), `grid_m`, `texture_m_per_px`,
`object_min_height_m`, `mesh_faces`; `images` (registered pictures, valid
rows and masks); `berms` (the corners, `height_m`, `top_m`, `base_m`,
`corner_names`); `cleared` (polygons the LiDAR predates); `gates`
(posts, `clearance_m`, `span_m`); `cars` (each with `session` and either
`model` (a glb, such as the pilot's Clio) or `box` + `rgba`), and notes.
Frame: z = 0 is the ground at the origin (3.43 m above sea); the glb is
Y-up (x east, y up, z south), `collision.bin` Z-up (x east, y north),
which is also the replay harness's world.

**This field.** IGN's photo and LiDAR are older than the car park: they
show a grass field. A map app's screenshot (2532x1170, 0.103 m/px,
rotated 2.6 degrees) gives the car park's shape: a zig-zag earth berm
(about 0.8 m high: a guess; corners W1-W4, N1, E1-E5) around gravel, with
a 2.2 m height gate at the road entrance (wooden posts and sign, behind a
red and white barrier; VID00035 around 1:04). The cars parked that day
were placed by unprojecting high DVR frames onto the ground; the Clio's
heading is fitted (below). The camera: f 0.657 x width per radian, k1 0.211,
uptilt 8.2 degrees, centre (0.542, 0.402); 4.6 px RMS on 11 clicked
points.

**Finding the quad (`locate.py`).** Each DVR frame is compared with
renders by the zero-mean correlation of band-passed grey (differences of
Gaussians at 2/6 and 4/12 px; the OSD masked). On a known pose this score
peaked at the truth in 17 of 18 perturbations; plain gradients had false
peaks. Per log:

1. Anchors. **Clicked ones** first: every frame in `calib_points.json`
   gets its pose solved from its clicked berm corners with the camera
   fixed (`clicked_poses`), whatever the gyro says. A frame marked
   `"anchor_only": true` is an anchor but stays out of the camera fit.
   Without one, an automatic anchor is searched for: a calm frame that
   looks down soon after a rest, laid on the ground plane at heights
   18-135 m and every 10 degrees of heading and template-matched against
   the texture. This was wrong as often as right, so nothing found from an
   automatic anchor is trusted.
2. Tracking both ways from the anchors: a constant-velocity prediction
   refined by pattern search (position and a small correction to the
   gyro's attitude), a wider random search after 1 s lost.
3. Smoothing: positions plus an accelerometer bias by sparse least
   squares; matches weighted by likeness and height, the accelerometer
   tying every three keyframes, the rests held still, the clicked anchors
   held to 0.3 m. `locate.py smooth` redoes this from the saved matches.
4. Trust (`locate.trusted`): a position counts only with a likeness of 0.3
   or more, 10 m or more above the terrain, in an unbroken run of matches
   (gaps under 1 s) that holds a clicked anchor. The drag fit and the
   report use only those.

**`locate.py ortho`** lays the calibration frames onto the ground
(`src/dvr_ortho.png`, an RGBA image in `scene.json`'s images, colours
matched to the photo's). The aerial photos are of another season and an
older field; the DVR's own picture of it is what the renders are compared
with. Rebuild the scene after it.

**Reusing the scene for a new session here.**
1. `scene.py add-image` for any newer map picture; edit `scene.json`
   (new cars under the session's name, a moved gate...); `scene.py build`.
2. Sync the session (`run.sh`), run the training's `data.py` steps.
3. In one or two high frames per battery that see the berm, click 5 or
   more corners into `calib_points.json` (720x480 storage pixels, names
   W1-W4, N1, E1-E5; check the corner names on `preview.jpg`), with
   `"anchor_only": true` unless the camera is new.
4. A new camera or craft: click two frames 1-3 s apart in one log, then
   `locate.py calibrate` and `locate.py ortho`, and rebuild.
5. `locate.py track`, `side_by_side.py` to look, then
   `../training/fit_drag.py`.

**What was learned.**
- The gyro never saturates (about 3000 deg/s here; flips reach 2955) and
  the log has no gaps, but its integrated attitude can't be carried
  through freestyle: 42-47 degrees of tilt off at VID00034 86-88 s against
  the clicked poses, and a 1 % change of the gyro's scale moves that by 30
  degrees. Over 2 s it agrees with vision within 6 degrees.
- At rest on grass the quad sits 8-11 degrees tilted, a different way
  each time: the accelerometer is right, the "level at rest" assumption
  is not.
- The horizon can't level the frames that matter: high frames look
  almost straight down. SIFT between the DVR and the orthophoto found
  only 23-28 matches (season, analog noise). The ground-plane template
  search failed even with the true tilt (score 0.17-0.27 at the truth).
- Low down (around the car, grass, sky) a wrong pose renders as alike as
  the right one: frames showing the Clio from 2 m matched poses 10-15 m
  up over the berm with likeness up to 0.39.
- The pilot's audio distance disagreed with vision: 60 m heard where the
  clicked pose is 98 m from the car, and 15 m or more with the quad
  beside it (the pilot visible in the frame). It's no longer used to find
  the path; `check_track.py` still compares it.
- Coverage of these sessions: the only logged frames that see the berm
  from above are battery 1's climb (2026-12-27, VID00034 1:08-1:32;
  VID00036's high climb isn't in the blackbox). With three clicked frames
  there, VID00034 84.6-92.2 s is tracked and trusted: a dive from 101 m to
  11 m, every frame matching its render (`side_by_side.py`). Everything
  else (low flying round the car and the gate) is not found reliably.
- The pilot's car: the Clio is the white car inside the field, not the
  one by the berm's edge (the pilot's correction). Its heading on
  2026-12-27 is 264.5° (nose west, toward the berm's west edge), from
  `car_pose.py heading` on the 18 trusted frames of VID00034 88.8-92.2 s
  where it is 16-53 px long. Only the car's patch slid over the frame
  (`score(..., slide=True)`) works there: the trusted poses' metre of error
  moves the car several pixels. The fit turned round scores only a little
  lower (0.38 against 0.44), so the pilot confirmed the nose. Each session
  parks anew: fit and confirm it again.

### Low flying from the car (`car_pose.py track`; replaced)

> **Rejected (2026-12-28).** The pilot checked ten of its frames: none of
> the outlines really fits, and the wheels are clearly off. Its positions,
> the 28.7 s of 2026-12-27 and the drag fitted on them included, are not
> to be used for training. The main cause was the lens: see "Points on
> the car" below.

Low down, the field alone matches any pose: grass and sky look alike
from anywhere. But the pilot's car is in most low frames, and its model
(`docs/models/clio3`) is true to size, so it fixes the camera's pose. The
horizon is in most low frames too, and it fixes the roll and pitch.

**For a new session flown round the car:**

1. Put the car in `scene.json` (`cars`, with `session`, `en` and
   `heading_deg`) and rebuild (`scene.py build`). Each session parks
   anew.
2. Check its heading. With trusted high frames, run `car_pose.py heading`
   (its overlays: green the fit, orange turned round), then confirm the
   nose with the pilot. A wrong heading turns every path and the fitted
   wind with it.
3. `car_pose.py track DIR SESSION [--boot N] --jobs 4`: about 11 min for a
   battery of 2 min. The logs are cut in windows of 10 s, tracked side by
   side (about 1 GB each, so 4 at once under a 6 GB cap) and joined. With
   `--from`/`--to` it tracks one window only, in its own files: the way to
   try a change. The other pale cars belong in `scene.json` too: their
   paint touches the pilot's car in the picture, and is masked out.
4. Look at `<work>/scene/car_track/<session>_b<boot>.jpg`: the model's
   outline on the DVR every 0.5 s (green seen, yellow seed, orange
   coasting, red where two tracks disagree). With `--jobs` there is one
   sheet per window. "Seen" is what the tracker goes on, not what to
   believe: see "What to trust" below.
5. `car_pose.py path DIR SESSION`: the fits, plus the berm matches
   `locate.py` trusts, joined by the accelerometer through gaps up to
   1 s, into `<session work>/path_b<boot>.npz`. `locate.load_path()`
   reads it, and so does `fit_drag.py`.

**How it works.**

- **Seeds.** Every second not yet covered, the tracker tries to find the
  pose from nothing. The horizon levels the gyro's attitude (share 0.7 or
  more). For each range and bearing round the car, the yaw and the height
  follow from the white blob's pixel. The six best are refined. A seed
  needs a fit of 0.85, and a margin of 0.15 over the best fit over 2 m
  away. Partial views (only an edge of the roof in the frame) are often
  ambiguous. When the margin is small, both poses are followed for 10
  frames each way, and the one that keeps fitting wins (by 0.1).
- **Tracks.** Each seed is followed forward and back at 30 Hz:
  - The gyro carries the attitude, through a world-frame correction set
    by the last fit.
  - The accelerometer and the velocity carry the place. The velocity is
    a regression over the last 0.4 s of fits, not a filter's
    correction: with that, one fit's error fed the next prediction and
    the track climbed away.
  - The horizon then levels the tilt, within 4° (or 25° when the horizon
    is clear, share 0.75 or more). It holds the fit's roll and pitch to
    1.5°.
  - Without that, the car fits let the tilt drift by 50°, and the
    silhouette then matched the sky.
  - The fit is a batched pattern search over position and attitude, at
    half size first, with a weak prior toward the prediction.
  - A frame counts as seen at a fit of 0.45 with 80 car pixels or more.
    After 0.5 s unseen, a re-lock needs 0.7 and 250 pixels. Coasting, the
    tracker searches round the prediction every 5 frames (the seed search
    within a few metres). It gives up after 2 s.
- **The score** of a rendered view against the frame:
  - The IoU of the white paint against the DVR's whole white blobs that
    the render touches. Clipped to the render's surroundings, a small
    render inside a big blob scored well.
  - Plus the grey pattern inside the car, counted only as far as the
    paint overlaps: alone, a white roof matches a bright sky.
  - Plus its red tail lights. These tell the front from the back, which
    the outline can't.
  - The paint threshold is set per frame by Otsu over the unsaturated
    land, because the exposure follows the sky.
  - White higher than any part of the car can be from the predicted pose
    (plus 6°) is never paint.
- **The horizon** (`locate.Horizon`):
  - Without an attitude, the sky is grown from the frame's top edge
    through smooth, unsaturated pixels. Each column's lowest sky pixel is
    a horizon point.
  - With a predicted attitude, the sky is grown from what lies over 4°
    above the horizon, and every edge of the sky against the land is a
    point. Upside down in a flip, the sky is at the frame's bottom.
  - Points with white paint on their land side are the car's roof, and
    are dropped.
  - The line is found by RANSAC on pairs of points: a grid of directions
    is coarser than the 1.5° tolerance. No point may lie below it, and
    the sky is on its up side.
  - A morphological close over the OSD once let the sky leak into the
    white car: the OSD's masked pixels join the sky instead.
- **What to trust.** The fit alone can't tell a right pose from a wrong
  one: in the first full run of battery 0 of 2026-12-27, half the frames
  "seen" had the car on the sky or beside itself, at fits up to 1.0.
  What does tell, in order of use:
  - No sky under the car: 3 % of the outline at most. Right poses had
    2 % or less, wrong ones usually 10-70 %.
  - The horizon within 4° of the fit's attitude (share 0.35 or more),
    within 0.3 s, and a fit of 0.7. A track whose attitude the horizon
    doesn't confirm for 0.5 s stops counting as seen. Of 48 random
    frames that passed all this, 11 were still wrong or clearly offset.
  - The accelerometer, in `path`. Its error is taken as 2 m/s^2, and a
    fit over 2.5 of its own sigmas off the path loses its weight and its
    trust. This refused a third of the fits left.
  - A stretch must move 2 m and keep 10 fits: a wrong pose held still
    beside the car agrees with the accelerometer perfectly.
  - No path through the car's body.
  - The front told from the back. One stretch had the car back to front
    with its outline in place, and passed by eye too. So every seed now
    competes with its twin half a turn round the car, and a stretch must
    fit better than its twin by 0.3 on average. That bar was set on these
    same stretches: -0.28 for the flipped one, 0.17 and 0.23 for two that
    saw the wrong side, 0.38 and up for the right ones.
  - To judge by eye, put the rendered car beside the DVR
    (`report_scene.py --low`), never the outline alone.
  - Tried and not kept: whether the outline follows edges in the picture
    (it told right from wrong no better than the fit itself).
- **Result (2026-12-27).** 28.7 s of low flying in 19 stretches of
  0.6-3.5 s, over the four batteries (11.5, 9.8, 5.7 and 1.7 s), none
  before. The tracker's own trusted fits came to 59 s: the path drops
  half. Accuracy, from car points read by hand in 7 random frames
  (each good to 0.2-0.5 m, not yet checked by the pilot): 0.1-0.5 m
  in four, 0.5 and 0.9 m in two, one frame too loose to tell.
  The dive at 84-92 s can't check it: the car is too tiny there for
  the tracker. 2026-12-26 waits for its own Clio pose in `scene.json`.
- **Drag from it: inconclusive.** 23 windows of 1 s: the batteries
  prefer different drags (0.6-1.2, rotor 0-2), with 0.9 m of median error
  left, about the error of the positions. The 2 s windows (5) give
  another drag and another wind. No preset was changed. Drag needs
  faster flying, or positions good to about 0.1 m.
- **Speed.** A render costs about 6 ms, mostly its round trip through
  WSL's D3D12 driver, whatever the model's size. So views are rendered in
  tiles of one framebuffer and read back together, at 0.5 ms each
  (`Renderer.render_batch`). Decimating the model (`add_model(keep=)`)
  and drawing only the cube faces it falls in barely helped. Make one
  framebuffer per tile shape and keep it: making one per call leaked GPU
  memory until the driver dropped the device after half an hour.
- Two `Renderer`s in one process break each other: each makes its own
  GL context current. Render everything through one.

### Points on the car: a whole battery's path (`car_*.py`)

This is the way that worked (VID00033, 27 December, checked by the pilot).
Order, for a session with a car whose 3D model we have:

1. `car_points.py sheets SESSION VIDEO T... --out DIR`: frames enlarged
   with a pixel grid. Read named points (hubs, handles, lamp and window
   corners, trim ends, badge, plate: `clio3_points.json`) by eye into
   `<session>/car_points.json`; leave unclear ones out. Named points can't
   swap the front for the back. About 6-10 varied frames per video are
   enough once the lens is known, 25 to measure a lens.
2. `car_solve.py SESSION --scene DIR --out keys.npz` (`--fix-lens` for the
   same quad and camera): the points first, then the car's drawn edges
   matched to the picture. The second step is needed: from points alone the
   outlines were "nearly" right and sat too far forward in some frames.
3. `car_track.py track SESSION VIDEO --scene DIR --keys keys.npz`: follows
   the car both ways from each solved frame (gyro, optical flow of corners
   with a known place on the car, edges). The directions met 4 mm apart.
4. `car_fill.py`: fills the gaps (it searches for the car from the gyro's
   attitude) and calls `car_smooth.py`, one solve per log over pictures, gyro
   and accelerometer, with an uncertainty for every moment. Writes
   `<work>/<session>/flight_<video>_l<log>.npz`.
5. `car_check.py hide` (hides half-second blocks and scores the guess) and
   `car_check.py points` (frames read into `car_checks.json`, which the tracker
   never gets: `car_solve.py --points car_checks.json`) and
   `car_check.py video` (outlines over the whole DVR, the uncertain moments
   in red). **Show the pilot the outlines before using the path.**
6. `car_outline.py check SESSION VIDEO --scene DIR --log N`: the same look at the
   outline, done by the computer (below). `car_outline.py review` makes one
   page of the least certain frames, large, with the outline on and off, for
   the pilot to judge: a video plays too fast for that. `replay_path.py`
   then leaves the "off" moments out by itself.
7. `training/replay_path.py score|bins|fit`, `joint_fit.py` (several
   batteries, each left out in turn), `joint_report.py` and `replay_video.py`:
   below.

**The outline check.** From the path, the virtual scene says what every pixel
should be: sky, ground, the other car, or this one's paint, glass, tyres and
grey wheel disks. The colours of each are learnt from the frame itself, and
along every border the expected row is slid to where it fits best. How good
it is (`car_outline.py test`, poses moved on purpose): of the single frames it
can judge, it calls off about 6 in 10 moved by 10 cm and 8-10 in 10 moved by
25 cm. Left alone it calls off 4-34 %, though in 38 frames solved by hand (35
given to the tracker, 3 not)
the path was within 10 cm in all of them. So an "off" is a reason to look,
not proof; losing those moments costs little. The pilot judged 24 flagged
frames: 12 fit, 10 slightly off (mostly the glass and wheel disks), 2 wrong;
and 8 "unsure" ones: 1, 6 and 1. The wrong ones last under half a second
(VID00033 85.9 s, VID00035 146.3-146.8, VID00036 49.6), close to the car.
`outline_review.json` keeps such answers, and `replay_path.py` obeys them. It can't judge white paint
against white sky, nor black sills against shadow ("unsure"), and skips the
mirrors and front door windows, which the 3D model draws wrong. That is also
what seemed to slip in VID00034 at 114-115 s: the body's edge was within 2 px.

What it gave, and what to watch:

- **Lens.** Eleven berm corners had given f 0.657, k1 0.211 and an uptilt of
  8 degrees: badly wrong, and everything found with it is suspect, the
  VID00034 dive included (not redone yet). 416 points and 9400 edges in 27
  frames give f 0.408, k1 -0.176, k2 0.050, centre (0.526, 0.485), picture
  1.40:1, uptilt 28.5 degrees, row scan about 5 ms: 119 x 90 degrees, 148
  corner to corner. Edges miss by 0.65 px (median); two halves of the frames
  agree within 1-2 degrees. It is `camera.json`; the C03 preset's `lens` is
  a smoother one, `tan(0.623 a) / 0.623` for an angle `a`, f 0.411, which fits
  the same frames nearly as well (0.81 px against 0.68; D64).
  Past 90 % of the radius it is nearly a guess: 27 of 13,000 edges. The
  preset's uptilt is still 20 degrees: the pilot's choice.
- **Coverage.** 101 s of about 125 s good to 0.15 m and 0.3 m/s (86 % of
  the 100 s log, 61 % of the 32 s one).
- **Accuracy.** Solved from every other picture and from the rest: 6 mm
  apart (median). Hidden half-seconds: 0.06 m median, 0.28 at the 90th
  percentile on the long log, with an honest uncertainty; 0.43 m on the short
  one, whose uncertainty is 2.6 times too small in the gaps. There, only use
  moments with the car in view.
- **Ground.** The field leans about 1 degree under the car (lidar). Take it
  from the lidar: the accelerometer alone said 3 degrees, the skyline didn't.
- Decode the DVR straight through. Seeking gives the wrong frame.
- The second white car stands at 8.4 E, 6.9 S, nose about 280 degrees: its
  wheels, from two frames far apart in time, land within 0.15 m (rear) and
  0.9 m (front) of each other.

### The replay on a known path (`training/replay_path.py`, `replay_video.py`)

Lava's method as it was meant: the real sticks, with place, speed and
attitude put back on the real quad's every second. `replay_video.py` draws the
simulated camera's view beside the DVR. VID00033 gives 98 such seconds.

- **As trained (D63), no wind:** 0.96 m of drift after 1 s. **With one wind
  for the battery (0.9 m/s, from the west):** 0.56 m, over 3.4 m flown. The
  wind is fitted on the long log; the short one, left out, agrees (0.8-1.0 m/s
  fitted alone) and also ends 0.56 m off. Fit the wind first, always.
- **Bins (Lava's 10 %):** 26 of 33 within. Out: current at idle throttle (1.4 A
  against 0.6) and at 45-60 % (-10.2 %), roll at 100-200 deg/s (-11 %),
  sideways acceleration at 5-15 (+19 %), 25-35 (-10.2 %) and 35-60 degrees of
  tilt (-11 %), thrust near idle. The top throttle band is 6 % high in rpm and
  9 % in thrust, inside the target.
- **Drag looks too high.** The fit gives frame drag 0.75 (+-0.06; preset 1.2)
  and rotor drag 0.64 (+-0.06; preset 1.0). The accelerometer, which doesn't
  know the path, agrees on the direction on both logs: -0.62 m/s2 per m/s
  sideways, the preset -1.2 to -1.3, the fitted values -0.9 to -1.0.
  Held-out quarters of the long log improve (0.56 to 0.46 m), but the unseen
  short log doesn't (0.60 both ways, the worst tenth 1.24 to 1.54 m). So
  no preset was changed on this battery alone. VID00034-36 settled it, below.
- `data/sessions/_work/training/path_fit.json` and `path_bins.json` hold
  the numbers.

**Four batteries together (2026-12-28, `joint_fit.py`, `joint_report.py`).**
VID00033-36. Each battery is scored with physics fitted on the other three, and
one wind of its own (each half in the other half's wind, for the shipped
physics too). Moments the outline check calls off are left out, with
the pilot's word on 37 frames over it (`<session>/outline_review.json`):

| Left out | Seconds | Drift after 1 s, before to fitted | Worst tenth |
|---|---|---|---|
| VID00033 | 83 | 0.55 to 0.51 m | 1.14 to 1.02 m |
| VID00034 | 45 | 0.49 to 0.38 m | 1.42 to 1.02 m |
| VID00035 | 18 | 0.75 to 0.49 m | 1.25 to 0.83 m |
| VID00036 | 34 | 1.02 to 0.51 m | 1.85 to 0.87 m |

- **Now in the presets (D63):** frame drag 0.67 (was 1.2), rotor drag 0.62
  (1.0), thrust 0.167 (0.1506), prop torque 0.00507 (0.00493), fitted before
  the pilot's review. Refitted after it: 0.63, 0.66, 0.165, 0.00506; also
  without the "unsure" moments: 0.64, 0.63, 0.165, 0.00507; with no outline
  check at all: 0.65, 0.64, 0.1655, 0.00505. All within the spread between
  batteries, so the preset stayed.
- Bins on left-out batteries: 28 of 32 both ways. Tilt 35-60 degrees
  (-14 to -4 %) and current at 45-60 % (-12 to -9 %) now pass; tilt 15-25
  (+3 to +15 %, 0.3 m/s2) and 5-15 degrees (+5 to +27 %, 0.1 m/s2) now fail.
  Idle current and idle thrust fail either way.
- The accelerometer (not in the fit): -0.62 to -0.64 m/s2 per m/s sideways;
  -1.33 before, -0.93 fitted. The right way, and still too much.
- Whole flights (`replay.py --free`), which the fit never saw: the hops still
  balance (+0.015 m/s2, was +0.004) and rpm is within 2.5 % on every healthy
  pack (was 3.5). Landings 0-39 m off, were 7-22 m.
- `ctest` run from WSL on the Windows build: set
  `WSLENV=$WSLENV:LIBFPV_TEST_KAMIKAZE`, or the kamikaze suite runs without
  its flag and, in parallel, shares the plain suite's data folder.
- Roll (-7 % at 100-200 deg/s) is not this quad's uneven motors: replayed with
  its own four (`motorVariance`), it doesn't move.
- Left out for too few good seconds: logs 15 (4 s) and 17 (5.5 s). Log 10 is flown inside the car.
- Tracking: closer than about 0.7 m to the car the tracker can slide along it
  (19 cm in VID00034, 134.5-139.5 s). Read a check frame where the two
  directions meet, and cut the wrong one.
- **One data folder per simulated run.** Runs side by side sharing one lost
  their motors now and then (rpm 0 for a whole run). And libfpv has to boot on
  the trial quad: if the last quad flown had a bigger pack, Betaflight leaves the
  Air65's 1S PID profile for the default one and stays there (a libfpv bug,
  fixed since: D65). `replay_path.py` handles both and stops if either happens.

**Braking current is not the idle miss (2026-12-28).** The real pack current
falls when the motors brake, and SimITL counts braking current as drawn
(`std::abs`), so signing it looked promising. It isn't worth a patch: the
modelled braking current averages 0.02 A, and with a battery left out the
signed form predicts current no better (weights fitted on the others came out
anywhere from -0.3 to 0.5). A no-load current growing with rpm, as iron losses
do, cuts the left-out error only from 0.43 to 0.41 A and still leaves 0.3 A too
much below 15000 rpm. `fit_motor.py` keeps it as an optional `x[11]`, off.

**Tests against these flights.** The D63 presets give just under 20 km/h
0.25 s into a punch and 96 s of hard flying, where `flight_realism` and
`battery_endurance` wanted 20 km/h and 110 s. The real packs reach 3.5 V at
hover after 90-131 mAh (the trained pack: 143 in that test), and the real
quad's top throttle band is weaker than the simulated one, so the logs side
with the presets. But a cold December pack sags more, so the maintainer had
the tests accept both: from 18 km/h, and 90-165 s.
