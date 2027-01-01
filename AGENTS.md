> **Edit AGENTS.md itself.** `CLAUDE.md` (and any other agent-instruction
> file) is a symlink to it. Writing through a symlink can replace it with a
> regular file, so never edit the symlinks.

# Rules for agents working on libfpv

> [!CAUTION]
> **⚠️ NEVER NAME ANYTHING `near`, `far` OR `small`. ⚠️**
>
> Not a variable, a parameter, a member, a lambda capture or a loop
> counter, not in `src/`, `examples/` or `tests/`, not even "just in a
> test". `<windows.h>` turns these words into macros, so the Windows
> builds stop compiling while Linux builds fine. It has broken the Windows
> build again and again, the last time in a test written right after
> reading this file. Use `nearZ`, `away`, `little`... See
> ["Windows macros"](#windows-macros), and build `build/win`
> before calling any change done.
>
> Follow this silently: don't mention the rule, the check or its result in
> your replies unless the user brings it up, or a hit needs their decision.

## Git

- Never commit or push unless explicitly told to. Leave changes in the
  working tree and say what changed.

## Docs

- `docs/INTEGRATION.md` is for libfpv's consumers, the game integrations:
  only what a game has to know or do. Don't fill it with libfpv internals,
  preset authoring or other things a game never touches; those go in
  `docs/DECISIONS.md` (or code comments).

### Wording: "a radio", never "your own radio"

Never write "your own radio" (or "your own transmitter") anywhere a user
reads: docs, the overlay, the website, integrations, mod pages, release
notes. Write "a radio": "fly it with a radio, gamepad or keyboard".
Stressing that the player owns a radio is odd and reads as AI slop.

This is only about the radio. "Your own X" is fine where the ownership is
the point ("replays of your own driving"), and so is a plain "your radio"
in instructions ("move a stick on your radio").

### Wording: never "Your X, your Y."

Never write the "Your X, your Y." pattern ("Your quad, your rules.", "Your
game, your sky.") or its variations ("Your X. Your Y.", "Your X, your way"),
in the same places as above and above all in taglines, headings and
descriptions. It says nothing and reads as AI slop. Say what the thing does
instead: "A realistic FPV drone simulator inside the game".

This is about the slogan. A plain list in a sentence is fine ("your rates and
your OSD layout are saved per quad").

## Releasing

When the user asks to release libfpv, write the release notes and run the
Runtime workflow (`.github/workflows/runtime.yml`) with them. Only on that
request, and it doesn't cover committing, pushing or bumping the version: if
one of those is missing, stop and say so.

1. **Check that it can be released**, after `git fetch --tags`. The version
   is the one `origin/main` has in `include/libfpv.h`. Its tag `vX.Y.Z` must
   exist (Web makes it after the push), and its GitHub release must be
   missing or a pre-release: otherwise the workflow succeeds without
   publishing anything. Tell the user about local commits or changes that
   won't be in it.
2. **Find the range**: from the last full release
   (`gh api repos/hammerill/libfpv/releases/latest --jq .tag_name`) to
   `vX.Y.Z`. Not from the last tag: the versions in between were only
   pre-releases, and their changes belong in these notes. Commits after
   `vX.Y.Z` aren't in the build, so leave them out.
3. **Read the changes**: every commit in the range with its diff, not only
   the titles.
4. **Write the notes** in a file outside the repository:
   - what players and mod authors notice, under `### New`, `### Changed`,
     `### Fixed` and `### For mod authors` (API and integration changes,
     linking to `docs/INTEGRATION.md` at the tag). Leave out empty groups,
     internal work, and fixes to things no full release had;
   - one short line per change, saying what it does for them;
   - no title, file list or install link: the workflow adds those;
   - the wording rules above hold, and so does the kamikaze rule: never
     mention that feature.
5. **Show the full draft and wait for the user's OK.** Publish exactly the
   text they approved.
6. **Run it**:
   `gh workflow run runtime.yml --ref main -f publish=true -f notes="$(cat <file>)"`
7. **Watch it** in the background (`gh run watch <id> --exit-status`; a full
   run takes about half an hour). Then check that the release is the latest
   one, has its files and shows the notes, and give its link. If it fails,
   report the job and its error, and don't run it again without asking.

To correct the notes of a published release, take its current body
(`gh release view vX.Y.Z --json body --jq .body`), change only the notes and
put it back with `gh release edit vX.Y.Z --notes-file <file>`, also after the
user's OK.

## Updating integrations

When the user, in an integration's repository (`*-fpv` or any other game
that uses libfpv), asks to "support libfpv X.Y.Z", "update to the new
libfpv" or the like, bring the integration up to everything
`docs/INTEGRATION.md` asks of it since its last release. Without a version,
the target is libfpv's latest release.

1. **Find the base**: the libfpv version the integration last followed.
   - Its journal (`MODLOG.md` or the like) or a commit may name it: "synced
     with libfpv A.B.C", "Support libfpv A.B.C". Use the newest such
     version. One named for a single feature ("Add support for libfpv
     1.10.0 HD OSD font") doesn't count: the rest of that version's guide
     may not be done.
   - Otherwise take the commit of the integration's latest release, or its
     latest commit if it has no releases. The base is libfpv's last commit
     before that commit's date:
     `git log -1 --format=%H --before=<date> main`.
   - The libfpv a release was built with proves nothing: CI takes the
     newest one, even when nobody did what its guide newly asks for.
   - In doubt, take the older base.
2. **Find the target**: the tag `vX.Y.Z`, or the `libfpv X.Y.Z: ...` commit
   when there is no tag. Uncommitted changes in the libfpv checkout aren't
   part of it: leave them out, and tell the user if they touch the guide.
3. **Read the whole diff**, in the libfpv checkout:
   `git diff <base> <target> -- docs/INTEGRATION.md include/ docs/renderers/ examples/standalone/main.cpp`.
   It can be thousands of lines: save it to a file and read all of it in
   parts, never only its start or its headings.
   The guide says what to do; the rest shows the exact API. Read the full
   section around each change (`git show <target>:docs/INTEGRATION.md`), and
   the diff of `docs/WEB.md`, `docs/VITA.md` or `docs/PUBLISHING.md` when
   the integration follows them.
4. **List every point** the diff asks of a game: new, changed and removed
   ones, from the whole guide ("Lessons" included), not only its checklist.
   Mark each one: to do, already done (checked in the integration's code),
   or not applicable, with the reason.
5. **Do all the points that apply**, without asking about each. Ask only
   when one needs the user's decision.
6. **Update the integration's records**: its copy of the checklist,
   "synced with libfpv X.Y.Z on <date>" in its journal, and its libfpv
   version pin if it has one (beamng-fpv's `LIBFPV_VERSION`).
7. **Build, test and deploy locally** against X.Y.Z, with the integration's
   own scripts. In the checklist "done" still means verified in game: what
   wasn't stays "to do", with what to check.
8. **Report every point** with its state. Don't commit, push or release
   unless told to.

If the guide is wrong or unclear, say so and propose the fix to libfpv's
docs; don't work around it silently.

## Real flight sessions

- When the user provides session data (blackbox `.bbl`, goggles DVR,
  pilot audio, usually in `data/sessions/`), follow `docs/SESSIONS.md`: it
  holds the procedure to sync them, the markers to find and what earlier
  sessions taught. Update it with anything new you learn, and with the
  physics training once that's done.

## New platforms

- Before adding a platform (a console, an OS, a 32-bit or another CPU
  build), follow `docs/DECISIONS.md` "Adding a platform: the player's data
  folder": players copy their libfpv folder between machines, and a
  platform whose Betaflight EEPROM layout differs needs its own EEPROM
  names, or quads load with scrambled modes.

## Tests

A test only demands what every build that runs it can do. `fpv_tests`
runs in the browser (Emscripten, under node, `web.yml`) and on Windows
x64 and x86 (`runtime.yml`), not only on this machine.

- Before writing a test, find every `#if` (`__EMSCRIPTEN__`, `__vita__`,
  `_WIN32`, `LIBFPV_SPLIT_PROCESS`...) and every
  per-platform constant (such as `kExportDiffs`) that turns the
  feature off or changes it. Where the feature is off, skip that part of
  the test under the same condition, with a comment saying why, the way
  `testPinned` and `testDiffTransfer` do. Where it works another way,
  check that way instead.
- Never make a test pass by loosening a check that should hold. Skip it
  only where the build can't do it.
- A test that passes here but can't pass on another build CI runs is a
  broken test. Look for that before calling a test done.

### Build directories and running the tests

Handle all of this silently: pick, configure and rebuild whatever the task
needs without asking, and don't narrate it unless a real failure or a
decision comes out of it.

| Directory | What | Tests |
|---|---|---|
| `build/test-native` | Linux | **on: run the Linux tests here** |
| `build/linux` | Linux, library and examples | off |
| `build/win`, `build/win32` | Windows 64-bit, 32-bit | on |
| `build/win-split`, `build/win-split-dev` | Windows split builds | off |
| `build/win32-split` | Windows 32-bit split build | on |
| `build/train` | physics training | off |

`build/` is gitignored, so another machine may have none of these or other
settings: configure the missing one.

- **Before running tests**, check the directory builds them:
  `grep LIBFPV_BUILD_TESTS build/<dir>/CMakeCache.txt`. With `OFF`, `ctest`
  still lists and runs old binaries left there, and both their passes and
  their failures mean nothing.
- **Build the same directory first, then test**, and never build it while its
  tests run. On Windows builds, copy `libfpv.dll` into `tests/` after the
  build (see "Windows builds"); split builds also need the server, fonts and
  presets beside the test, as `runtime.yml` does.
- **A failure of `fpv_version_string()`**, or of every test at once, is a
  stale binary: compare the dates of `fpv_tests` and the library before
  looking at the code.
- **`fpv_tests` takes 3 to 4 minutes** in one go. Run it in parts instead: it
  takes test names as its argument (`fpv_tests hover,turtle`), and each
  process has its own data folder, so about 5 can run at once. The names are
  in the `tests` list in `tests/test_main.cpp`. Keep each part's output in a
  file: a second `ctest` in the same directory overwrites `LastTest.log`.
- **While working**, run only the tests the change touches; run all of them,
  on `build/test-native` and `build/win`, before calling it done.
- Compile with `-j4` at most.

### Write code the tests accept

The tests are rules the code must follow, not only checks on features.
Write new code (and code generated by `tools/` scripts) so that every
test still passes; never change a test, its checker or its list of
exceptions to let new code through.

- `license_boundary` (`tools/check-boundary.cmake`): every `.h`, `.hpp`,
  `.c` and `.cpp` under `src/client` and `src/shared` carries
  `// SPDX-License-Identifier: GPL-3.0-or-later OR MIT` near its top
  (generated headers too: the script that writes them writes the line),
  and never includes Betaflight, SimITL or the server's headers
  (`sim/`, `fc/`, `core/`...), not even through `third_party/`. Client
  code reaches the simulation only through the `Server` interface
  (`docs/DECISIONS.md`, D37).
- The `overlay_layout` exploration (see "Overlay layout") and every
  other test in `tests/CMakeLists.txt` hold the same way.
- After a change, run the tests (see above) and fix the code until
  all of it passes. For a new file in `src/client` or `src/shared`, at
  least run `cmake -DSRC=. -P tools/check-boundary.cmake`.

## Windows macros

`<windows.h>` (pulled in by SDL, Direct3D and libfpv's own Windows code)
defines lowercase macros that break ordinary identifiers in code that
builds fine on Linux: `near`, `far`, `min`, `max`, `small`, `interface`,
`ERROR`, `IN`, `OUT`... This has broken the Windows build more than once.

> [!CAUTION]
> **⚠️ Never name a variable, parameter or member `near`, `far` or
> `small`** (use `nearZ`, `away`, `little`...), in `src/`, `examples/`
> and `tests/` alike. Before calling a change done, search what you added:
> `git diff -U0 | grep -nE '^\+.*\b(near|far|small)\b'`. Every hit
> outside a comment or string is a broken Windows build. Fix any hit
> yourself; a clean check isn't worth a line in your reply.

- Nothing defines `NOMINMAX`. If `std::min`/`std::max` fail to compile
  in a file that includes a Windows header, write `(std::min)(a, b)`.
- After touching code the Windows builds compile, build the 64-bit
  MinGW one too (`build/win`, see "Windows builds") before
  calling it done.

## Split builds: structs sent to the server

The split builds (`LIBFPV_SPLIT_PROCESS`, e.g. `build/win-split-dev`) send
presets, settings and state between `libfpv.dll` and `libfpv-server.exe`
through `src/shared/simapi/wire.{h,cpp}`. A struct that is trivially
copyable goes over as raw bytes; one holding a `std::string`,
`std::vector` or other non-trivial member needs its own `put`/`get`
there, field by field. The in-process build never runs that code, so it
builds fine while the split builds stop compiling.

- Adding a string or vector member to a struct that crosses the wire
  (`PhysicsParams`, `DronePreset`, `CameraSettings`, `ServerConfig`...)
  makes it non-trivial: give it a `put`/`get` in `wire.cpp` if it has
  none.
- Adding any field to a struct that already has a `put`/`get`: add it
  there too, or the server silently keeps the default value.
- After changing one of these structs, build a split build too
  (`build/win-split-dev`).

## Windows builds

- Build 64-bit by default: the `cmake/toolchains/mingw-w64-x86_64.cmake`
  toolchain. Build 32-bit (`mingw-w64-i686.cmake`) only when asked.
- Build directories: `build/win` (64-bit) and `build/win32` (32-bit x86, the
  one older 32-bit games load; never put a 64-bit build there). Check with `file` on the `.exe`:
  `PE32+ ... x86-64` is 64-bit, `PE32 ... Intel 80386` is 32-bit.
- `fpv_tests.exe` needs `libfpv.dll` beside it. The build leaves the DLL
  in the build's top directory, not in `tests/`, so copy it there
  (`cp libfpv.dll tests/`) before running `ctest` or the tests, every
  time you rebuild. Otherwise Windows stops the run with a "libfpv.dll
  was not found" dialog.

## Overlay layout

Everything in the F8 overlay must fit its window, at any width: no text or
widget may run past the window's edge or off the screen.

- Every window wraps its text at its edge: right after `ImGui::Begin`,
  `BeginChild` or `BeginPopup*`, call `beginWrap()` (and
  `ImGui::PopTextWrapPos()` before its End). `Text`, `TextDisabled`,
  `TextColored` and `TextUnformatted` then wrap by themselves.
- Bullets go through `bulletText()`: `ImGui::BulletText` never wraps.
- Widget labels stay short (a word or a few): an explanation goes in a
  `TextDisabled` line under the widget, not in its label.
- Widgets go through `ui::` (`src/client/overlay/widgets.h`), never
  ImGui's own: `ui::checkbox`, `ui::combo`, `ui::beginCombo` (with
  `ui::comboPick` before it), `ui::radioButton`, `ui::selectable`,
  `ui::collapsingHeader`, `ui::sliderFloat`, `ui::sliderInt`. They narrow
  a widget so its label fits, and the layout exploration drives them
  through every state. Another labelled widget calls `ui::fitLabel` first.
- Nothing has a fixed width that ignores the window: size it from
  `GetContentRegionAvail()`, or lay it out another way when it is narrow
  (the OSD tab's preview goes under its list).
- The `overlay_layout` test opens every tab in every state of those widgets
  (`LIBFPV_OVERLAY_EXPLORE`), in a window and embedded, at 1280x720,
  1280x720 at scale 1.5, 1920x1080 at scale 1.5 and 800x600, with and
  without a drone, and fails on any "overlay layout:" warning, which names
  the widget. Run it after changing the overlay.

## No game names in compiled code

Never name a specific game, its publisher or developer, its engine
internals (class or function names), places, characters, or a game
integration (the `*-fpv` projects) anywhere that gets compiled or built:
`src/`, `include/`, `examples/`, `tests/`, `patches/`, `cmake/`,
`CMakeLists.txt`, `tools/`, `docs/renderers/` and `assets/` (embedded into
the binaries). That covers comments, strings, identifiers, test names and
example values. Describe the behaviour generically instead ("a host game
whose world is its own line test", "an open-world map", "seen in an
integration on 1.1.5").

Docs (`README.md`, `docs/*.md`) and commit messages may name games.

## The kamikaze feature: never on by default, never advertised

Every libfpv binary contains the kamikaze feature (the warhead, the bomb
arm and explode switches, the Kamikaze overlay tab, `fpv_kamikaze_*`,
`--kamikaze-demo`), hidden and off until a game passes `FPV_INIT_KAMIKAZE`
(`docs/DECISIONS.md`, D61). There is no kamikaze build: the CMake option
`LIBFPV_KAMIKAZE` only prints a warning.

- Without the flag nothing of it may show or run: no tab, hint, label or
  wizard step, no bomb, no reaction to its switches or keys. New kamikaze
  code checks `lib().kamikaze` (client) or `ServerConfig::kamikaze`
  (server), and the `no_kamikaze` test covers it.
- It may be documented only deep in the docs (`docs/INTEGRATION.md`
  "Kamikaze", `docs/DECISIONS.md`) and in code comments. Never mention it
  in the README, install or build guides, docs/WEB.md, docs/PUBLISHING.md,
  release notes or anything else a user reads first.
- Never pass the flag by default: not in the examples (the standalone one
  has `--kamikaze`), nor in the web build.
- Game integrations must not turn it on by default or mention it in their
  READMEs or mod pages either.

Hammerill's own commentary on this:

> libfpv indeed supports turning the quad into a warhead.
> Yet, I don't want my agents putting this in headlines of everything
> that presents the library or mods based on it, since civil FPV pilots
> might believe this is the main library's goal while it's not,
> the actual library's goal is to just create a realistic FPV simulator
> embeddable in different video games.

**Places that are exempt from this rule**:

- Specific libfpv integrations that decide to keep the kamikaze on by default;
- The libfpv website.

### Kamikaze dev machines (`LIBFPV_KAMIKAZE_DEV`)

If the environment variable `LIBFPV_KAMIKAZE_DEV` is set to `1` or `true`
(check with `echo $LIBFPV_KAMIKAZE_DEV`), this machine is a kamikaze dev
machine: every local build and deploy of the game integrations that use
libfpv (the `*-fpv` projects' local deploy scripts, local CMake/Make builds)
turns the feature on in the game (its own option, which makes it pass
`FPV_INIT_KAMIKAZE`), unless the user says otherwise for that build.
libfpv itself is built the same way everywhere.

This covers local builds only. It never changes anything public: CI/CD,
release, web or other pipelines, presets, defaults, READMEs and the rules
above all stay as they are. If the variable is unset or anything else,
build the games without it as usual.

### `FPV_INIT_KAMIKAZE_PROMOTE`

The promote flag (the Kamikaze tab pointing to the Kamikaze version on
Patreon, without the feature) has its own rule:

- It stays off by default, in libfpv's examples and in every game
  integration.
- Never turn it on in CI/CD, release or web pipelines yourself: no
  workflow, preset, script or default may set it. Turning it on in a
  pipeline is a manual action for the maintainer to take.
