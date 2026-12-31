// libfpv - the simulation server: Betaflight's configuration per quad, the
// drone and the real-time loop (docs/DECISIONS.md, D37).
// SPDX-License-Identifier: GPL-3.0-or-later
#include "sim/sim_server.h"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iterator>
#include <map>
#include <sstream>

#include "config/bf_config.h"
#include "core/bf_bridge.h"
#include "sim/sim.h"
#include "util/fs.h"
#include "util/log.h"

namespace fs = std::filesystem;

namespace fpv {

namespace {

// One-time upgrades of EEPROMs made by older libfpv versions, in order. The
// last one applied is recorded in a file next to the EEPROM, so a player's
// later edits are never undone.
const char *const kEepromUpgrades[] = {"turtle-2", "air-osd-3",
                                       "bomb-osd-4",  // now ensureBombOsd, with its own marker
                                       "crashflip-tune-5", "dshot-bidir-6", "pid-profile-7"};
// Index of the upgrade called `name`.
size_t upgradeIndex(const char *name) {
    for (size_t i = 0; i < std::size(kEepromUpgrades); i++)
        if (std::strcmp(kEepromUpgrades[i], name) == 0) return i;
    return std::size(kEepromUpgrades);
}
const char *const kEepromUpgrade = kEepromUpgrades[std::size(kEepromUpgrades) - 1];
fs::path upgradeMarker(const std::string &eeprom) { return pathFromUtf8(eeprom + ".upgrade"); }
// The EEPROM got the warhead state's OSD element once (ensureBombOsd).
fs::path bombOsdMarker(const std::string &eeprom) { return pathFromUtf8(eeprom + ".bomb-osd"); }

// The EEPROM layout of this build, named in the diffs it writes: the Vita's
// compiler makes enums one byte, a desktop's four (docs/VITA.md).
#if defined(__vita__)
const char kEepromLayout[] = "vita";
#else
const char kEepromLayout[] = "desktop";
#endif
// Builds that keep each quad's configuration as text too, for a build with
// another layout or a data folder without the EEPROMs: not a browser (its
// storage is never copied anywhere).
#if defined(__EMSCRIPTEN__)
constexpr bool kExportDiffs = false;
#else
constexpr bool kExportDiffs = true;
#endif

bool endsWith(const std::string &s, const char *suffix) {
    size_t n = std::strlen(suffix);
    return s.size() >= n && s.compare(s.size() - n, n, suffix) == 0;
}
// An EEPROM of this build's layout, by its file name.
bool ownEepromName(const std::string &name) {
#if defined(__vita__)
    return endsWith(name, ".vita.eeprom");
#else
    return endsWith(name, ".eeprom") && !endsWith(name, ".vita.eeprom");
#endif
}
// <quad>.eeprom or <quad>.vita.eeprom: <quad>.diff.txt next to it
fs::path diffPathFor(const std::string &eeprom) {
    fs::path p = pathFromUtf8(eeprom);
    std::string name = pathToUtf8(p.filename());
    for (const char *ext : {".vita.eeprom", ".eeprom"}) {
        if (endsWith(name, ext)) {
            name.resize(name.size() - std::strlen(ext));
            break;
        }
    }
    return p.parent_path() / pathFromUtf8(name + ".diff.txt");
}
// The last import into an EEPROM: the hash of the text, then the hash of
// the EEPROM's bytes once it settled.
fs::path sourceMarker(const std::string &eeprom) { return pathFromUtf8(eeprom + ".source"); }
std::string textHash(const std::string &text) {
    uint64_t h = 14695981039346656037ull;  // FNV-1a
    for (unsigned char c : text) h = (h ^ c) * 1099511628211ull;
    char hex[17];
    std::snprintf(hex, sizeof(hex), "%016llx", (unsigned long long)h);
    return hex;
}

// Features (the simulated GPS of D22, air mode in a preset tune) and filters
// only take effect at boot.
void rebootIfNeeded(bool always) {
    if (always || !bfb_gps_running() || bfb_features_pending()) bfb_reboot();
}

}  // namespace

SimServer::SimServer(ChannelSource &input, CollisionWorld *sharedWorld)
    : m_input(input),
      m_ownWorld(sharedWorld ? nullptr : std::make_unique<CollisionWorld>()),
      m_world(sharedWorld ? sharedWorld : m_ownWorld.get()),
      m_worldShared(sharedWorld != nullptr) {
    m_flight.setWorld(m_world);
}

SimServer::~SimServer() { m_runner.stop(); }

std::string SimServer::eepromPathFor(const DronePreset &p) const {
#if defined(__vita__)
    // Betaflight's EEPROM is its parameter groups as they lie in memory: the
    // Vita's compiler makes enums one byte (a desktop's are four), so a
    // desktop EEPROM would be misread here (the modes, ARM on AUX1 among
    // them, silently scrambled). Its own name keeps one copied from a PC from
    // ever loading; configurations travel as `diff all` text (docs/VITA.md).
    return pathToUtf8(pathFromUtf8(m_cfg.eepromDir) / (p.fileName + ".vita.eeprom"));
#else
    return pathToUtf8(pathFromUtf8(m_cfg.eepromDir) / (p.fileName + ".eeprom"));
#endif
}

OsdTarget SimServer::osdTarget(const DronePreset &p) const {
    OsdTarget t = presetOsdTarget(p);
    t.bomb = m_cfg.kamikaze;
    return t;
}

// The configuration was put back to defaults without the warhead state's
// element: the next game with FPV_INIT_KAMIKAZE shows it again.
void SimServer::forgetBombOsd(const std::string &script) {
    if (m_cfg.kamikaze || script.find("defaults nosave") == std::string::npos) return;
    std::error_code ec;
    fs::remove(bombOsdMarker(m_activeEeprom), ec);
}

// Shows the warhead state's element once per EEPROM, the first time a game
// with FPV_INIT_KAMIKAZE flies it: another game sharing the data folder may
// have made it. Kept where the player put it if it is shown already, and
// hidden if they hide it later.
void SimServer::ensureBombOsd(const DronePreset &p) {
    std::error_code ec;
    if (!m_cfg.kamikaze || fs::exists(bombOsdMarker(m_activeEeprom), ec)) return;
    std::string out = cliRun("get osd_custom_msg0_pos");
    size_t pos = out.find("osd_custom_msg0_pos = ");
    if (pos == std::string::npos || !(std::atoi(out.c_str() + pos + 22) & 0x800))
        cliRun(betaflightBombOsdLine(osdTarget(p)) + "save noreboot");
    writeFileAtomic(bombOsdMarker(m_activeEeprom), "1");
}

std::string SimServer::cliRun(const std::string &script) {
    char *o = nullptr;
    bfb_cli_run(script.c_str(), &o);
    std::string out = o ? o : "";
    bfb_free(o);
    return out;
}

// libfpv's first-run configuration plus the preset's own tune and the
// game's default diff, applied to the active EEPROM.
void SimServer::applyFirstRunConfig(const DronePreset &p) {
    const OsdTarget osd = osdTarget(p);
    std::string script = betaflightFirstRunScript(osd);
    if (!p.betaflightDiff.empty()) {
        DiffImport imp = buildDiffImport(p.betaflightDiff, osd);
        // the preset tune replaces Betaflight defaults; keep libfpv's OSD/modes
        script = imp.script + betaflightFirstRunScript(osd);
    }
    if (!m_cfg.defaultDiff.empty()) {
        // the game's setup goes on top: without the import's own reset to
        // defaults, which would drop the preset tune
        std::string game = buildDiffImport(m_cfg.defaultDiff, osd).script;
        const std::string reset = "defaults nosave\n";
        if (game.rfind(reset, 0) == 0) game.erase(0, reset.size());
        script += game;
    }
    script += "save noreboot\n";
    cliRun(script);
    writeFileAtomic(upgradeMarker(eepromPathFor(p)), kEepromUpgrade);
    FPV_LOGI("created Betaflight configuration for \"%s\" (%s)", p.name.c_str(), eepromPathFor(p).c_str());
}

// A configuration brought as text (docs/VITA.md): the diff another build
// wrote next to its EEPROM, copied here with the data folder, or a real
// quad's `diff all` put there by the player. Imported again only when it
// changed, so the player's later edits stay.
bool SimServer::importDiffIfChanged(const DronePreset &p, bool fresh) {
    std::string eeprom = eepromPathFor(p);
    fs::path diffFile = diffPathFor(eeprom);
    std::string text;
    if (!readTextFile(diffFile, text) || text.empty()) return false;
    std::string layout = libfpvDiffLayout(text);
    std::string hash = textHash(text), done;
    if (layout == kEepromLayout) {
        // this build's own copy of the EEPROM: taken only by an EEPROM just
        // made, in a data folder copied without them (from another build)
        if (!fresh) return false;
    } else {
        readTextFile(sourceMarker(eeprom), done);
        if (done.substr(0, done.find(' ')) == hash) return false;
    }
    std::string script;
    if (!layout.empty()) {
        // libfpv's own configuration from a build with another layout: as it is
        script = buildLibfpvDiffRestore(text);
        FPV_LOGI("importing %s (written by a %s build)", pathToUtf8(diffFile).c_str(), layout.c_str());
    } else {
        // a real quad's: as the CLI tab does
        DiffImport imp = buildDiffImport(text, osdTarget(p));
        if (!imp.applied.empty()) script = imp.script;
        FPV_LOGI("importing %s: %lu lines applied, %lu skipped", pathToUtf8(diffFile).c_str(),
                 (unsigned long)imp.applied.size(), (unsigned long)imp.skipped.size());
    }
    if (!script.empty()) {
        cliRun(script + "save noreboot\n");
        forgetBombOsd(script);
        writeFileAtomic(upgradeMarker(eeprom), kEepromUpgrade);
    }
    m_importedHash = hash;  // recorded once the EEPROM settled (recordImport)
    return !script.empty();
}

// After an import and the reboot that follows it: the EEPROM's bytes now,
// so its text is rewritten only once the quad really changed.
void SimServer::recordImport() {
    if (m_importedHash.empty()) return;
    if (bfb_config_dirty()) bfb_write_eeprom();
    std::string bytes;
    readTextFile(pathFromUtf8(m_activeEeprom), bytes);
    writeFileAtomic(sourceMarker(m_activeEeprom), m_importedHash + " " + textHash(bytes));
    m_importedHash.clear();
}

namespace {

// The EEPROM's text is older than it, or missing. A text from elsewhere is
// replaced only once it was imported and the EEPROM's bytes changed since
// (Betaflight also saves unchanged settings): until then it is the EEPROM's
// configuration already, and rewriting it would only make the other build
// import it again.
bool diffStale(const std::string &eeprom) {
    std::error_code ec;
    fs::file_time_type eepromTime = fs::last_write_time(pathFromUtf8(eeprom), ec);
    if (ec) return false;
    fs::path diffFile = diffPathFor(eeprom);
    std::string text;
    if (!readTextFile(diffFile, text)) return true;
    if (libfpvDiffLayout(text) != kEepromLayout) {
        std::string done, bytes;
        readTextFile(sourceMarker(eeprom), done);
        size_t space = done.find(' ');
        if (done.substr(0, space) != textHash(text)) return false;
        readTextFile(pathFromUtf8(eeprom), bytes);
        return space == std::string::npos || done.substr(space + 1) != textHash(bytes);
    }
    fs::file_time_type diffTime = fs::last_write_time(diffFile, ec);
    return ec || diffTime <= eepromTime;
}

// Writes the active EEPROM's `diff all` next to `eeprom`, its file.
void writeActiveDiff(const std::string &eeprom) {
    char *o = nullptr;
    int rc = bfb_cli_run("diff all", &o);
    std::string out = o ? o : "";
    bfb_free(o);
    if (rc != BFB_CLI_OK || out.empty()) return;  // the Configurator has the CLI: next time
    fs::path diffFile = diffPathFor(eeprom);
    if (writeFileAtomic(diffFile, libfpvDiffHeader(kEepromLayout) + out))
        FPV_LOGD("wrote %s", pathToUtf8(diffFile).c_str());
}

}  // namespace

void SimServer::exportDiffIfStale() {
    if (!kExportDiffs || m_activeEeprom.empty()) return;
    if (bfb_config_dirty()) bfb_write_eeprom();
    if (diffStale(m_activeEeprom)) writeActiveDiff(m_activeEeprom);
}

// Every quad's EEPROM gets its text, also those made before libfpv wrote it
// and not flown since: each is read in turn, then the active one again.
bool SimServer::exportStaleDiffs() {
    if (!kExportDiffs || m_activeEeprom.empty()) return false;
    exportDiffIfStale();
    fs::path active = pathFromUtf8(m_activeEeprom);
    std::vector<std::string> stale;
    std::error_code ec;
    for (auto &e : fs::directory_iterator(pathFromUtf8(m_cfg.eepromDir), ec)) {
        std::string name = pathToUtf8(e.path().filename());
        if (!ownEepromName(name)) continue;
        if (e.path().filename() == active.filename()) continue;
        std::string path = pathToUtf8(e.path());
        if (diffStale(path)) stale.push_back(path);
    }
    if (stale.empty()) return false;
    for (const std::string &path : stale)
        if (bfb_switch_eeprom(path.c_str()) == 1) writeActiveDiff(path);
    bfb_switch_eeprom(m_activeEeprom.c_str());
    FPV_LOGI("wrote the configuration of %lu quads as text", (unsigned long)stale.size());
    return true;
}

// `set` lines' values by setting name ("osd_vbat_pos" -> "2103"), from a
// script or the CLI's `get` output.
static std::map<std::string, std::string> settingValues(const std::string &text) {
    std::map<std::string, std::string> v;
    std::istringstream in(text);
    for (std::string line; std::getline(in, line);) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.rfind("set ", 0) == 0) line.erase(0, 4);
        size_t eq = line.find(" = ");
        if (eq == std::string::npos || line.find(' ') < eq) continue;
        v[line.substr(0, eq)] = line.substr(eq + 3, line.find_first_of(" \t", eq + 3) - (eq + 3));
    }
    return v;
}

// Betaflight's video system follows the quad's camera and VTX, as on a real
// flight controller set up for them: NTSC shows 13 OSD rows (SimITL patch
// 0019), an HD system its canvas (0033), and Betaflight moves elements
// beyond the last row or column in to it at boot. libfpv's own default
// layout follows too, and the aspect the camera is shown at (4:3 or 3:2): a
// layout still exactly one of libfpv's defaults is swapped for the quad's.
// True when anything changed: Betaflight must reboot.
bool SimServer::syncVideoSystem(const DronePreset &p) {
    const OsdTarget target = osdTarget(p);
    std::string script;
    const std::string system = betaflightVideoSystem(target);
    std::string systemGets;
    for (const auto &kv : settingValues(system)) systemGets += "get " + kv.first + "\n";
    {
        std::map<std::string, std::string> now = settingValues(cliRun(systemGets));
        for (const auto &kv : settingValues(system)) {
            auto it = now.find(kv.first);
            if (it == now.end() || it->second != kv.second) {
                script = system;
                break;
            }
        }
    }

    // every default layout sets the same elements: one `get` reads them all
    const std::string layout = betaflightOsdLayout(target);
    std::string gets;
    for (const auto &kv : settingValues(layout)) gets += "get " + kv.first + "\n";
    if (target.bomb) gets += "get osd_custom_msg0_pos\n";
    std::map<std::string, std::string> current = settingValues(cliRun(gets));
    auto isCurrent = [&](const std::string &lines) {
        for (const auto &kv : settingValues(lines)) {
            auto it = current.find(kv.first);
            if (it == current.end() || it->second != kv.second) return false;
        }
        return true;
    };
    // a default made for another camera or video system: swapped (or, for
    // the warhead's element, moved); the player's own layout is left alone
    auto otherDefault = [&](std::string (*made)(const OsdTarget &)) {
        const std::string mine = made(target);
        for (const OsdTarget &o : osdDefaultTargets()) {
            const std::string theirs = made(o);
            if (theirs != mine && isCurrent(theirs)) return true;
        }
        return false;
    };
    bool moved = !isCurrent(layout) && otherDefault([](const OsdTarget &o) { return betaflightOsdLayout(o); });
    if (moved) script += layout;
    const std::string bomb = betaflightBombOsdLine(target);
    if (target.bomb && !isCurrent(bomb) && otherDefault([](const OsdTarget &o) { return betaflightBombOsdLine(o); })) script += bomb;
    // an HD canvas's size, as the VTX tells Betaflight (no CLI setting)
    bool canvas = false;
    if (target.hd()) {
        int cols = 0, rows = 0;
        bfb_osd_canvas_config(&cols, &rows);
        if (cols != target.hdCols || rows != target.hdRows) {
            bfb_osd_set_canvas_config(target.hdCols, target.hdRows);
            canvas = true;
        }
    }
    if (script.empty()) {
        if (canvas) cliRun("save noreboot");
        return canvas;
    }
    FPV_LOGI("Betaflight video system: %s, %s OSD (%s)",
             target.hd() ? "HD" : target.ntsc ? "NTSC" : "PAL",
             target.hd() ? (std::to_string(target.hdCols) + "x" + std::to_string(target.hdRows)).c_str()
                         : target.wide ? "3:2" : "4:3",
             moved ? "default OSD layout moved" : "OSD layout kept");
    cliRun(script + "save noreboot");
    return true;
}

// Makes sure libfpv's essentials survived edits made in the Configurator
// (a motor protocol the simulator does not drive would leave the motors
// stopped), then reboots Betaflight if it has to, or always with `reboot` (a
// quad's EEPROM was just switched to or created).
void SimServer::ensureEssentials(const DronePreset &p, bool reboot) {
    ensureBombOsd(p);
    reboot |= syncVideoSystem(p);
    // the simulated ESCs take DShot and PWM (D48)
    std::string protocol = cliRun("get motor_pwm_protocol");
    bool pwm = protocol.find("= PWM") != std::string::npos;
    if (!pwm && protocol.find("= DSHOT") == std::string::npos) {
        FPV_LOGW("motor protocol is not DShot or PWM; restoring DSHOT600");
        cliRun("set motor_pwm_protocol = DSHOT600\nsave noreboot");
    }
    // Synced PWM makes Betaflight raise pid_process_denom to run the PID loop
    // no faster than the ESCs' 480 Hz, and it keeps that denominator: put
    // both back (an EEPROM made while synced PWM was the default, or a
    // Configurator edit). Takes effect after the reboot below. DShot is
    // always synced and not limited that way.
    if (pwm && cliRun("get use_unsynced_pwm").find("= ON") == std::string::npos) {
        FPV_LOGW("unsynced PWM was off; turning it back on");
        std::string denom = cliRun("get pid_process_denom");
        size_t def = denom.find("Default value: ");
        std::string fix = "set use_unsynced_pwm = ON\n";
        if (def != std::string::npos) fix += "set pid_process_denom = " + std::to_string(std::atoi(denom.c_str() + def + 15)) + "\n";
        cliRun(fix + "save noreboot");
        reboot = true;
    }

    // the simulated GPS (D22). Features only take effect at boot.
    if (!bfb_gps_configured()) {
        FPV_LOGI("enabling Betaflight's GPS feature");
        cliRun("feature GPS\nsave noreboot");
    }

    std::string done;
    readTextFile(upgradeMarker(m_activeEeprom), done);
    size_t next = 0;  // first upgrade not applied yet
    for (size_t i = 0; i < std::size(kEepromUpgrades); i++)
        if (done == kEepromUpgrades[i]) next = i + 1;
    if (next == std::size(kEepromUpgrades)) {
        rebootIfNeeded(reboot);
        return;
    }
    std::string aux = cliRun("aux");
    std::string script;
    if (next == 0) {
        // turtle mode (D21): the AUX4 switch and the crash flip cut-off
        script += betaflightSwitchMigration(aux, {kTurtleSwitch});
        std::string out = cliRun("get crashflip_rate");
        size_t rate = out.find("crashflip_rate = ");
        if (rate != std::string::npos && std::atoi(out.c_str() + rate + 17) == 0) script += "set crashflip_rate = 30\n";
    }
    if (next <= 1) {
        // the air mode (AUX5) and OSD disable (AUX6) switches (D23); after
        // the turtle line, so they never take the slot it was given
        aux += script;
        script += betaflightSwitchMigration(aux, {kAirModeSwitch, kOsdSwitch});
    }
    if (next <= upgradeIndex("crashflip-tune-5")) {
        // a quad whose own tune sets crashflip_rate (the Air65 II: 0, its
        // real firmware's full turtle power, D21) gets it on an EEPROM made
        // before the tune had it
        std::istringstream tune(p.betaflightDiff);
        for (std::string line; std::getline(tune, line);)
            if (line.rfind("set crashflip_rate", 0) == 0) script += line + "\n";
    }
    if (next <= upgradeIndex("dshot-bidir-6")) {
        // older libfpv forced PWM: DShot600 with bidirectional DShot now
        // gives dynamic idle and the RPM filter their rpm (D48). The motor
        // driver starts at boot (bfb_features_pending).
        if (cliRun("get motor_pwm_protocol").find("= PWM") != std::string::npos)
            script += "set motor_pwm_protocol = DSHOT600\nset dshot_bidir = ON\n";
    }
    // moved to a default PID profile by the previous quad's battery (D65)
    script += pidProfileRepair(p.betaflightDiff, cliRun("diff all"), p.physics.quadBatCellCount);
    if (!script.empty()) {
        FPV_LOGI("upgrading Betaflight configuration for new switches and OSD elements");
        cliRun(script + "save noreboot");
    }
    writeFileAtomic(upgradeMarker(m_activeEeprom), kEepromUpgrade);
    rebootIfNeeded(reboot);
}

// Activates the preset's EEPROM (one virtual flight controller per quad).
void SimServer::activateEepromFor(const DronePreset &p) {
    std::string path = eepromPathFor(p);
    if (path == m_activeEeprom) return;
    exportDiffIfStale();  // the quad left behind
    m_activeEeprom = path;
    int existed = bfb_switch_eeprom(path.c_str());
    if (existed == 0) applyFirstRunConfig(p);
    importDiffIfChanged(p, existed == 0);
    // reading an EEPROM only reloads the PID and rate profiles: gyro filters,
    // the mixer and features are set up at boot and would stay the previous
    // quad's
    ensureEssentials(p, true);
    recordImport();
    // the new quad's battery before Betaflight runs: it counts the cells once,
    // and picks the PID profile made for them (auto_profile_cell_count, D65)
    m_flight.applyPreset(p);
    warmUpBetaflight();  // reading an EEPROM suspends RX briefly
}

// Steps the parked simulation until Betaflight's boot-time sensor
// calibration is done (a few simulated seconds, ~50 ms of wall time), so a
// freshly spawned drone arms immediately. A drone that is out (switched or
// imported to in flight) is held where it is meanwhile: it would fall those
// seconds at once, past ground the host casts no rays for until its next frame.
void SimServer::warmUpBetaflight() {
    const float dt = 1.0f / std::max(200.0f, m_cfg.simRateHz);
    float idle[kChannelCount];
    setIdleChannels(idle);
    double t0 = wallSeconds();
    int steps = 0;
    m_flight.setHeld(true);
    // the flag only appears once the scheduler ran, so always run 0.5 s first
    while ((steps * dt < 0.5f || bfb_settling()) && steps * dt < 10.0f) {
        m_flight.step(dt, idle, false);
        steps++;
    }
    m_flight.setHeld(false);
    // these steps were not the runner's: its snapshot still has the drone
    // before, and one deleted (or switched) while armed would make the new,
    // disarmed one refuse an import
    m_runner.setSnapshotArmed(m_flight.snapshot().armed);
    FPV_LOGD("Betaflight warm-up: %.2f s simulated in %.0f ms", steps * dt, (wallSeconds() - t0) * 1000.0);
    // the warm-up used up the boot logo's seconds: show it again
    if (m_bootLogoOnSpawn) bfb_osd_restart();
}

// --- lifecycle ---------------------------------------------------------------------

bool SimServer::start(const ServerConfig &cfg, std::string &error) {
    (void)error;
    m_cfg = cfg;
    const DronePreset &preset = m_cfg.preset;
    // Betaflight is initialised once per process and survives stop().
    if (!m_flight.betaflightReady()) {
        bfb_ws_set_base_port(cfg.configuratorPort - 1);
        bfb_ws_set_enabled(cfg.configurator);
        std::string eeprom = eepromPathFor(preset);
        std::error_code ec;
        bool fresh = !fs::exists(pathFromUtf8(eeprom), ec);
        // Betaflight's init creates a missing EEPROM with its own defaults,
        // so freshness is decided before.
        m_flight.initBetaflight(eeprom, preset);
        m_activeEeprom = eeprom;
        if (fresh) applyFirstRunConfig(preset);
        bool imported = importDiffIfChanged(preset, fresh);
        bool switched = exportStaleDiffs();
        // the first-run tune and an import are saved without a reboot
        ensureEssentials(preset, fresh || imported || switched);
        recordImport();
        m_flight.applyPreset(preset);
        warmUpBetaflight();
    } else {
        bfb_ws_set_enabled(cfg.configurator);
        if (cfg.configurator) {
            if (bfb_ws_base_port() != cfg.configuratorPort - 1) {
                FPV_LOGW("configurator port cannot change after the first init in a process; keeping %d",
                         bfb_ws_base_port() + 1);
            }
            SimITL::Sim::getInstance().startServices();
        }
        activateEepromFor(preset);
        ensureBombOsd(preset);  // the same EEPROM, now with FPV_INIT_KAMIKAZE
        m_flight.applyPreset(preset);
    }

    RunnerConfig rc;
    rc.threaded = cfg.threaded;
    rc.simRateHz = cfg.simRateHz;
    rc.autoPauseSeconds = cfg.autoPauseSeconds;
    m_runner.configure(rc);
    m_runner.start();
    return true;
}

bool SimServer::startInput(std::string &error) {
    // SDL is initialised and polled on the simulation thread.
    return m_runner.call([&] { return m_input.startDevices(error); });
}

void SimServer::stop() {
    m_runner.call([&] {
        if (m_flight.active()) m_flight.despawn();
        if (bfb_config_dirty()) bfb_write_eeprom();
        exportDiffIfStale();
        m_input.stopDevices();
    });
    m_runner.stop();
    SimITL::Sim::getInstance().stop();
}

void SimServer::stopForExit() {
    // stop our threads before static destructors run, persist settings,
    // never block for long
    m_runner.callWithTimeout([&] {
        if (bfb_config_dirty()) bfb_write_eeprom();
        exportDiffIfStale();
        m_input.stopDevices();
    }, 1.0);
    m_runner.stop();
    SimITL::Sim::getInstance().stop();
}

// --- Betaflight configuration ------------------------------------------------------

CliResult SimServer::cli(const std::string &script, std::string &output) {
    int rc = BFB_CLI_ERROR;
    m_runner.call([&] {
        char *out = nullptr;
        rc = bfb_cli_run(script.c_str(), &out);
        output = out ? out : "";
        bfb_free(out);
        forgetBombOsd(script);
    });
    return rc == BFB_CLI_OK ? CliResult::Ok : rc == BFB_CLI_BUSY ? CliResult::Busy : CliResult::Error;
}

void SimServer::setDefaultDiff(const std::string &diff) {
    m_runner.call([&] { m_cfg.defaultDiff = diff; });
}

void SimServer::selectPreset(const DronePreset &p) {
    m_runner.call([&] {
        const bool dead = !m_flight.powered();
        activateEepromFor(p);
        // the same quad with another camera
        if (syncVideoSystem(p)) {
            bfb_reboot();
            warmUpBetaflight();
        }
        m_flight.applyPreset(p);
        if (dead) warmUpBetaflight();  // it booted on the fresh pack
    });
}

void SimServer::resetEeproms(bool all, const DronePreset &p) {
    m_runner.call([&] {
        // keep nothing pending that would be written back to the old file
        if (bfb_config_dirty()) bfb_write_eeprom();
        std::error_code ec;
        if (all) {
            std::vector<fs::path> files;
            for (auto &e : fs::directory_iterator(pathFromUtf8(m_cfg.eepromDir), ec)) files.push_back(e.path());
            for (auto &f : files) fs::remove(f, ec);
        } else {
            std::string path = eepromPathFor(p);
            fs::remove(pathFromUtf8(path), ec);
            fs::remove(upgradeMarker(path), ec);
            fs::remove(bombOsdMarker(path), ec);
            // its text too, or the new EEPROM would import it back
            fs::remove(sourceMarker(path), ec);
            fs::remove(diffPathFor(path), ec);
        }
        m_activeEeprom.clear();
        activateEepromFor(p);
        m_flight.applyPreset(p);
    });
}

void SimServer::finishImport(const DronePreset &p) {
    m_runner.call([&] {
        // features (air mode) only take effect at boot, and Betaflight does
        // not flag them as needing one; an import's `defaults` resets the
        // video system: it follows the camera again
        bool synced = syncVideoSystem(p);
        if (synced || bfb_reboot_required() != 0 || bfb_features_pending() != 0) {
            bfb_reboot();
            if (m_flight.powered()) warmUpBetaflight();  // else it boots with the power
        }
    });
}

void SimServer::reboot() {
    m_runner.call([] { bfb_reboot(); });
}

std::vector<std::string> SimServer::armingDisableFlagNames() {
    std::vector<std::string> names;
    for (int i = 0; i < 32; i++) names.push_back(bfb_arming_disable_flag_name(i));
    return names;
}

std::vector<int16_t> SimServer::debugValues() {
    std::vector<int16_t> values(BFB_DEBUG_VALUE_COUNT);
    m_runner.call([&] { bfb_debug_values(values.data()); });
    return values;
}

ConfiguratorStatus SimServer::configurator() {
    ConfiguratorStatus s;
    s.port = bfb_ws_base_port() + 1;
    s.clientCount = bfb_ws_client_count();
    return s;
}

ConfiguratorLan SimServer::configuratorLan() {
    ConfiguratorLan l;
    l.available = bfb_ws_lan_available() != 0;
    if (!l.available) return l;
    l.open = bfb_ws_lan_is_open() != 0;
    if (l.open) {  // (asked of the system: not every frame while closed)
        char host[64];
        bfb_ws_lan_host(host, sizeof host);
        l.host = host;
    }
    l.error = m_lanError;
    return l;
}

bool SimServer::setConfiguratorLan(bool open) {
    if (!bfb_ws_lan_available()) {
        m_lanError = "This build cannot open the Configurator's port.";
        return false;
    }
    if (!open) {
        bfb_ws_lan_close();
        m_lanError.clear();
        FPV_LOGI("configurator: closed the port on the local network");
        return true;
    }
    if (!m_cfg.configurator) {
        m_lanError = "The game turned the Configurator connection off.";
        return false;
    }
    char error[160] = "";
    if (bfb_ws_lan_open(error, sizeof error) != 0) {
        m_lanError = error;
        FPV_LOGW("configurator: could not open the port on the local network: %s", error);
        return false;
    }
    m_lanError.clear();
    char host[64];
    bfb_ws_lan_host(host, sizeof host);
    FPV_LOGI("configurator: listening on the local network at ws://%s:%d", host, bfb_ws_base_port() + 1);
    return true;
}

// --- the drone --------------------------------------------------------------------------

void SimServer::spawn(const DronePreset &preset, Vec3 pos, Quat rot, Vec3 pilot) {
    m_runner.call([&] {
        const bool dead = !m_flight.powered();
        activateEepromFor(preset);
        m_flight.setCargo({});  // a new drone carries nothing
        m_flight.spawn(preset, {0, 0, 0}, rot, pilot);
        m_flight.teleport(m_flight.clearOfGround(pos + rotate(rot, Vec3{0, m_flight.restHeight() + kSpawnClearance, 0}), rot), rot);
        if (dead) warmUpBetaflight();  // it booted on the fresh pack
        if (m_bootLogoOnSpawn) bfb_osd_restart();  // a new drone powers up: the boot logo
    });
}

void SimServer::despawn() {
    m_runner.call([&] {
        const bool dead = !m_flight.powered();
        m_flight.despawn();
        if (dead) warmUpBetaflight();  // parked it always runs: ready for the next drone
    });
}

void SimServer::reset(Vec3 pos, Quat rot) {
    m_runner.call([&] {
        m_flight.teleport(m_flight.clearOfGround(pos + rotate(rot, Vec3{0, m_flight.restHeight() + kSpawnClearance, 0}), rot), rot);
        m_flight.resetFlightTime();  // a reset starts a new flight
    });
}

void SimServer::repair() {
    m_runner.call([&] {
        const bool dead = !m_flight.powered();
        m_flight.repair();
        if (dead) warmUpBetaflight();  // it booted on the fresh pack
    });
}

void SimServer::replaceProps() {
    m_runner.call([&] { m_flight.replaceProps(); });
}

void SimServer::damageProps(int motor, float amount) {
    m_runner.post([this, motor, amount] { m_flight.damageProps(motor, amount); });
}

void SimServer::setPilotPosition(Vec3 pos) {
    m_runner.post([this, pos] { m_flight.setPilotPosition(pos); });
}

void SimServer::recoverRcLink() {
    m_runner.post([this] { m_flight.rcRespawnGrace(); });
}

void SimServer::push(Vec3 velocity, bool replace) {
    m_runner.post([this, velocity, replace] { m_flight.push(velocity, replace); });
}

void SimServer::setGravity(Vec3 gravity) {
    m_runner.post([this, gravity] { m_flight.setGravity(gravity); });
}

void SimServer::setCargo(const Cargo &cargo) {
    m_runner.call([&] { m_flight.setCargo(cargo); });
}

void SimServer::setPortals(const std::vector<PortalLink> &links) { m_flight.setPortals(links); }

void SimServer::setHome(bool set, Vec3 home) { m_flight.setHome(set ? &home : nullptr); }

void SimServer::setWind(const WindState &state) { m_flight.setWind(state); }

void SimServer::addBlast(Vec3 pos, float radius) { m_flight.addBlast(pos, radius); }

void SimServer::setSimOptions(bool batteryDrain, bool damage, const RcLinkConfig &rcLink) {
    m_flight.setBatteryDrain(batteryDrain);
    m_flight.setDamage(damage);
    m_flight.setRcLinkConfig(rcLink);
}

void SimServer::setBootLogoOnSpawn(bool on) {
    m_runner.call([&] { m_bootLogoOnSpawn = on; });
}

void SimServer::setHostObstruction(const HostObstruction &o) {
    m_flight.setHostVideoObstruction(o.videoLossDb, o.videoK);
    m_flight.setHostRcObstruction(o.rcLossDb);
}

// --- the collision world --------------------------------------------------------------------

void SimServer::worldSetMaterial(uint8_t id, const Material &m) {
    if (!m_worldShared) m_world->setMaterial(id, m);
}

void SimServer::worldLoadStatic(const std::vector<Triangle> &tris) {
    if (!m_worldShared) m_world->loadStatic(tris);
}

void SimServer::worldCreateObject(uint32_t id, const std::vector<Triangle> &localTris, const RigidTransform &t,
                                  double simTime) {
    if (!m_worldShared) m_world->createObject(localTris, t, simTime, id);
}

void SimServer::worldMoveObject(uint32_t id, const RigidTransform &t, double simTime, double lead,
                                double leadAlt) {
    if (!m_worldShared) m_world->moveObject(id, t, simTime, lead, leadAlt);
}

void SimServer::worldDeleteObject(uint32_t id) {
    if (!m_worldShared) m_world->deleteObject(id);
}

void SimServer::worldSetProxyPlanes(const std::vector<Contact> &planes, const std::vector<ProxyMove> &moves) {
    if (!m_worldShared) m_world->setProxyPlanes(planes, moves);
}

void SimServer::worldSetEnabled(bool on) {
    if (!m_worldShared) m_world->setEnabled(on);
}

// --- the warhead ----------------------------------------------------------------------------

void SimServer::setWarhead(const WarheadConfig &config, bool installed, float payloadKg, float payloadDrop) {
    m_flight.warhead().setConfig(config);
    m_runner.call([&] {
        m_flight.setBombInstalled(installed);
        m_flight.setPayload(payloadKg, payloadDrop);
    });
}

bool SimServer::pollDetonation(DetonationEvent &out) { return m_flight.warhead().pollDetonation(out); }

bool SimServer::detonate(bool evenIfSafe) {
    return m_runner.call([&] { return m_flight.detonate(evenIfSafe); });
}

std::unique_ptr<Server> createLocalServer(ChannelSource &input, CollisionWorld *world) {
    return std::make_unique<SimServer>(input, world);
}

}  // namespace fpv
