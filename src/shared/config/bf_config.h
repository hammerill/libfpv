// libfpv - Betaflight configuration through Betaflight's own CLI: libfpv's
// base defaults, filtering of host/player commands and `diff all` import.
// Pure text processing; the runner executes the resulting scripts on the
// simulation thread.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <string>
#include <vector>

namespace fpv {

// Settings libfpv needs regardless of the tune: DShot600 with bidirectional
// DShot (the rpm for dynamic idle and the RPM filter), ARM on AUX1, no
// power-on grace, MSP receiver, OSD.
std::string betaflightBaseDefaults();
// The OSD a quad's video shows, which sets Betaflight's video system and
// which of libfpv's default OSD layouts it gets.
struct OsdTarget {
    bool ntsc = false;           // an analog NTSC camera: 13 rows (else PAL's 16)
    bool wide = false;           // an analog picture shown at 3:2, as a tiny whoop's DVR shows it
    int hdCols = 0, hdRows = 0;  // an HD system's canvas (the VTX preset's), 0 = analog
    bool bomb = false;           // with the warhead state element (FPV_INIT_KAMIKAZE)
    bool hd() const { return hdCols > 0; }
};
// Every target libfpv has a default OSD layout for (4:3 and 3:2 on PAL and
// NTSC, and HD's 53 x 20).
std::vector<OsdTarget> osdDefaultTargets();

// The out-of-the-box tune for a fresh EEPROM: base defaults + modes on
// AUX2-6 + Betaflight's video system and a readable OSD layout for `t`.
std::string betaflightFirstRunScript(const OsdTarget &t = {});
// Betaflight's video system for `t` as a `set` line: PAL, NTSC or HD (the
// HD canvas's size is no CLI setting: SimServer sets it, as an HD VTX does).
std::string betaflightVideoSystem(const OsdTarget &t);
// libfpv's default OSD layout as `set` lines, for `t`: NTSC's 13 rows or
// PAL's 16, made for a 4:3 picture or a 3:2 one, or the HD canvas. Every
// variant sets the same elements.
std::string betaflightOsdLayout(const OsdTarget &t);
// Where the warhead state goes: Betaflight's custom message 1 element, at
// the bottom left on 4:3 and HD, centred on row 3 on 3:2 (a `set` line).
// Hidden without FPV_INIT_KAMIKAZE, and empty without a bomb (Flight::step).
std::string betaflightBombOsdLine(const OsdTarget &t = {});

// A mode switch libfpv sets up: Betaflight box id (permanent id, as the
// `aux` command takes it) on the high position of an aux channel (0 = AUX1).
struct ModeSwitch {
    int boxId, channel;
};
constexpr ModeSwitch kTurtleSwitch{35, 3};   // FLIP OVER AFTER CRASH on AUX4
constexpr ModeSwitch kAirModeSwitch{28, 4};  // AIR MODE on AUX5
constexpr ModeSwitch kOsdSwitch{19, 5};      // OSD DISABLE on AUX6

// For EEPROMs made before a switch existed: given the CLI's `aux` output,
// the `aux` lines that add `modes` in free slots. A mode is left out when it
// is configured already or its channel is used by another mode.
std::string betaflightSwitchMigration(const std::string &auxDump, const std::vector<ModeSwitch> &modes);

// For EEPROMs that libfpv up to 1.14.1 moved off the quad's own PID profile
// (Betaflight picked it by the previous quad's cell count, D65): given the
// quad's tune and the CLI's `diff all`, the line that selects the profile the
// tune made for `cells`, or nothing. Only from a profile nobody touched (all
// defaults), so a profile the player set up and chose stays.
std::string pidProfileRepair(const std::string &tune, const std::string &diffAll, int cells);

struct CliFilterResult {
    std::string script;                 // what to run
    std::vector<std::string> refused;   // "<line>: <reason>"
    bool needsBaseDefaults = false;     // a "defaults" was rewritten
};

// Rewrites save/defaults/exit to their no-reboot forms and refuses
// commands that make no sense in a simulator (bootloader, passthrough...).
// t: the quad's video, for what a `defaults` turns into (libfpv's first-run
// configuration keeps Betaflight's video system and OSD layout with it).
CliFilterResult filterCliCommands(const std::string &commands, const OsdTarget &t = {});

struct DiffImport {
    std::string script;                // full script to execute
    std::vector<std::string> applied;  // informational
    std::vector<std::string> skipped;  // "<line>  -> <reason>"
    std::vector<std::string> remapped; // e.g. "ANGLE: AUX3 -> AUX2"
    std::string boardName, firmware;   // from the diff header, if present
};

// Builds the import script for a real quad's `diff all` / `dump`.
// t: the quad's video: the import resets to defaults, then keeps
// Betaflight's video system with it.
DiffImport buildDiffImport(const std::string &diffText, const OsdTarget &t = {});
std::string formatImportReport(const DiffImport &imp, const std::string &cliOutput);

// A quad's configuration as text, for a build whose EEPROMs it cannot read
// (the Vita's lay the parameter groups out differently, docs/VITA.md): a
// `diff all` with a first line naming the EEPROM layout of the build that
// wrote it, "desktop" or "vita".
std::string libfpvDiffHeader(const char *layout);
// The layout named by such a header, or "" for any other text (a real
// quad's `diff all`).
std::string libfpvDiffLayout(const std::string &text);
// The script that gives the active EEPROM the configuration of a diff
// libfpv wrote: Betaflight's defaults, then every line as it is (none is
// hardware: it is the same simulated board), unlike buildDiffImport. Ends
// without a save.
std::string buildLibfpvDiffRestore(const std::string &text);

// Names of Betaflight modes by box id (as used by the `aux` command).
const char *betaflightModeName(int boxId);

}  // namespace fpv
