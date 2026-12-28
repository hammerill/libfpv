// libfpv - Betaflight configuration scripts.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "config/bf_config.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <iterator>
#include <map>
#include <sstream>

namespace fpv {

namespace {

std::string trim(const std::string &s) {
    size_t b = 0, e = s.size();
    while (b < e && std::isspace((unsigned char)s[b])) b++;
    while (e > b && std::isspace((unsigned char)s[e - 1])) e--;
    return s.substr(b, e - b);
}

std::string lower(std::string s) {
    for (char &c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

std::vector<std::string> splitWords(const std::string &s) {
    std::vector<std::string> out;
    std::istringstream in(s);
    std::string w;
    while (in >> w) out.push_back(w);
    return out;
}

std::vector<std::string> splitLines(const std::string &text) {
    std::vector<std::string> out;
    std::string line;
    for (char c : text) {
        if (c == '\n' || c == '\r') {
            out.push_back(line);
            line.clear();
        } else {
            line += c;
        }
    }
    if (!line.empty()) out.push_back(line);
    return out;
}

bool startsWith(const std::string &s, const char *p) { return s.rfind(p, 0) == 0; }

// Profile counts of the embedded Betaflight (PID_PROFILE_COUNT,
// CONTROL_RATE_PROFILE_COUNT).
constexpr int kPidProfileCount = 4;
constexpr int kRateProfileCount = 4;

// OSD position: x | y << 5, x's sixth bit (HD canvases' columns 32 and up)
// in bit 10, Betaflight's OSD_POSITION_BIT_XHD; hidden: in no OSD profile.
int osdHidden(int x, int y) { return (x & 31) | ((x & 32) << 5) | ((y & 31) << 5); }
// The same, visible in OSD profile 1.
int osdPos(int x, int y) { return osdHidden(x, y) | (1 << 11); }

}  // namespace

namespace {
// Mode `boxId` on the high position of aux channel `channel` (0 = AUX1), in
// mode slot `slot`.
std::string modeLine(int slot, ModeSwitch m) {
    return "aux " + std::to_string(slot) + " " + std::to_string(m.boxId) + " " + std::to_string(m.channel) +
           " 1700 2100 0 0";
}
}  // namespace

namespace {
// DShot600 with bidirectional DShot, as on a typical real quad: the
// simulated ESCs then report their rpm, for dynamic idle and the RPM filter
// (D38, D48). Right after any `defaults`: a `profile` line sets the mixer's
// output range for the protocol of that moment.
const char *const kMotorDefaults =
    "set motor_pwm_protocol = DSHOT600\n"
    "set dshot_bidir = ON\n";
}  // namespace

std::string betaflightBaseDefaults() {
    return std::string(kMotorDefaults) +
           "set pwr_on_arm_grace = 0\n"
           "feature OSD\n"
           "feature GPS\n"
           "aux 0 0 0 1700 2100 0 0\n";
}

namespace {
// A PAL row (0..15) on NTSC's 13 rows (0..12): the top rows stay, the
// middle ones go 1 up and the bottom ones 3, so the layout keeps its shape.
int osdRow(int y, bool ntsc) {
    if (!ntsc) return y;
    return y >= 12 ? y - 3 : y >= 5 ? y - 1 : y;
}
}  // namespace

std::vector<OsdTarget> osdDefaultTargets() {
    std::vector<OsdTarget> v;
    for (bool ntsc : {false, true})
        for (bool wide : {false, true}) v.push_back({ntsc, wide, 0, 0, false});
    v.push_back({false, false, 53, 20, false});
    return v;
}

std::string betaflightVideoSystem(const OsdTarget &t) {
    return std::string("set vcd_video_system = ") + (t.hd() ? "HD" : t.ntsc ? "NTSC" : "PAL") + "\n";
}

std::string betaflightBombOsdLine(const OsdTarget &t) {
    // 4:3: the bottom left corner; 3:2: centred on row 3, which the wide
    // layout leaves free; HD: the bottom left corner, a column in
    int x = t.hd() ? 2 : t.wide ? 10 : 0, y = t.hd() ? 19 : t.wide ? 3 : 15;
    return "set osd_custom_msg0_pos = " + std::to_string(osdPos(x, t.hd() ? y : osdRow(y, t.ntsc))) + "\n";
}

std::string betaflightOsdLayout(const OsdTarget &t) {
    // The maintainer's own layouts (PAL rows; osdRow moves them for NTSC):
    // their 5" freestyler's for 4:3, their Air65 II's for 3:2 (a 4:3 NTSC
    // camera on a 720 x 480 DVR), and the 4:3 one spread over HD's 53 x 20
    // canvas: the same corners and centre, the warnings two rows under the
    // crosshairs, a column or two in from the edges. All set the same
    // elements, so any one replaces another completely.
    struct El {
        const char *name;
        int x, y;
    };
    static const El shown43[] = {
        {"rssi_dbm", 1, 1},      {"link_quality", 1, 2},  {"link_tx_power", 1, 3},  {"avg_cell_voltage", 23, 1},
        {"vbat", 23, 2},         {"current", 22, 3},      {"mah_drawn", 24, 4},     {"craft_name", 0, 0},
        {"compass_bar", 10, 0},  {"crosshairs", 13, 7},   {"flip_arrow", 14, 7},    {"warnings", 9, 9},
        {"throttle", 24, 12},    {"gps_speed", 12, 12},   {"flymode", 24, 13},      {"home_dir", 14, 13},
        {"home_dist", 12, 14},   {"flight_dist", 24, 14}, {"tim_2", 24, 15},        {"pilot_name", 10, 15},
    };
    static const El hidden43[] = {{"g_force", 0, 12}, {"altitude", 0, 12}, {"disarmed", 10, 4}};
    static const El shown32[] = {
        {"rssi_dbm", 1, 1},   {"link_quality", 1, 2}, {"link_tx_power", 1, 3}, {"vbat", 23, 1},
        {"current", 22, 2},   {"mah_drawn", 24, 3},   {"craft_name", 0, 0},    {"flip_arrow", 14, 7},
        {"warnings", 9, 9},   {"throttle", 23, 13},   {"flymode", 23, 14},     {"tim_2", 23, 15},
        {"pilot_name", 10, 15},
    };
    static const El hidden32[] = {
        {"avg_cell_voltage", 23, 1}, {"crosshairs", 13, 8}, {"gps_speed", 12, 15}, {"home_dir", 14, 15},
        {"home_dist", 12, 15},       {"flight_dist", 24, 15}, {"compass_bar", 10, 0}, {"g_force", 0, 12},
        {"altitude", 0, 12},         {"disarmed", 10, 4},
    };
    // HD: the crosshairs' centre on column 26, the canvas's middle, row 9
    static const El shownHd[] = {
        {"rssi_dbm", 1, 1},      {"link_quality", 1, 2},  {"link_tx_power", 1, 3},  {"avg_cell_voltage", 46, 1},
        {"vbat", 46, 2},         {"current", 45, 3},      {"mah_drawn", 47, 4},     {"craft_name", 0, 0},
        {"compass_bar", 22, 0},  {"crosshairs", 25, 9},   {"flip_arrow", 26, 9},    {"warnings", 21, 11},
        {"throttle", 46, 16},    {"gps_speed", 24, 16},   {"flymode", 46, 17},      {"home_dir", 26, 17},
        {"home_dist", 24, 18},   {"flight_dist", 46, 18}, {"tim_2", 46, 19},        {"pilot_name", 22, 19},
    };
    static const El hiddenHd[] = {{"g_force", 2, 16}, {"altitude", 2, 16}, {"disarmed", 22, 5}};
    std::ostringstream s;
    auto put = [&](const El *b, const El *e, bool shown) {
        for (; b != e; ++b) {
            int y = t.hd() ? b->y : osdRow(b->y, t.ntsc);
            s << "set osd_" << b->name << "_pos = " << (shown ? osdPos(b->x, y) : osdHidden(b->x, y)) << "\n";
        }
    };
    if (t.hd()) {
        put(std::begin(shownHd), std::end(shownHd), true);
        put(std::begin(hiddenHd), std::end(hiddenHd), false);
    } else if (t.wide) {
        put(std::begin(shown32), std::end(shown32), true);
        put(std::begin(hidden32), std::end(hidden32), false);
    } else {
        put(std::begin(shown43), std::end(shown43), true);
        put(std::begin(hidden43), std::end(hidden43), false);
    }
    return s.str();
}

std::string betaflightFirstRunScript(const OsdTarget &t) {
    std::ostringstream s;
    s << betaflightBaseDefaults();
    s << "aux 1 1 1 1700 2100 0 0\n";   // ANGLE on AUX2 high
    s << "aux 2 13 2 1700 2100 0 0\n";  // BEEPER on AUX3 high
    s << modeLine(3, kTurtleSwitch) << "\n";   // FLIP OVER AFTER CRASH on AUX4 high
    s << modeLine(4, kAirModeSwitch) << "\n";  // AIR MODE on AUX5 high
    s << modeLine(5, kOsdSwitch) << "\n";      // OSD DISABLE on AUX6 high
    s << "set crashflip_rate = 30\n";   // turtle cuts power past ~90 deg and fast spins
    s << "set small_angle = 180\n";     // arms at any attitude, upside down too
    s << betaflightVideoSystem(t);
    s << betaflightOsdLayout(t);
    s << "set osd_tim2 = 1\n";                // timer 2: total arming time
    s << "set osd_rssi_dbm_alarm = -90\n";
    s << "set craft_name = LIBFPV\n";
    s << "set pilot_name = pilot_name\n";  // a placeholder the player replaces
    if (t.bomb) s << betaflightBombOsdLine(t);
    return s.str();
}

std::string pidProfileRepair(const std::string &tune, const std::string &diffAll, int cells) {
    // each PID profile's `set` lines, and the profile selected last
    struct Profiles {
        std::map<int, std::vector<std::string>> sets;
        int last = 0;
    };
    auto read = [](const std::string &text) {
        Profiles out;
        bool inProfile = false;
        for (const std::string &raw : splitLines(text)) {
            std::vector<std::string> w = splitWords(trim(raw));
            if (w.empty()) continue;
            if (w[0] == "profile" && w.size() > 1) {
                out.last = std::atoi(w[1].c_str());
                inProfile = true;
            } else if (w[0] == "rateprofile") {
                inProfile = false;
            } else if (inProfile && w[0] == "set") {
                out.sets[out.last].push_back(trim(raw));
            }
        }
        return out;
    };
    const std::string own = "set auto_profile_cell_count = " + std::to_string(cells);
    auto has = [&own](const std::vector<std::string> &lines) {
        return std::find(lines.begin(), lines.end(), own) != lines.end();
    };
    const Profiles wanted = read(tune);
    Profiles now = read(diffAll);
    if (!now.sets[now.last].empty()) return "";
    for (const auto &[profile, lines] : wanted.sets)
        if (profile != now.last && has(lines) && has(now.sets[profile])) return "profile " + std::to_string(profile) + "\n";
    return "";
}

std::string betaflightSwitchMigration(const std::string &auxDump, const std::vector<ModeSwitch> &modes) {
    struct Slot {
        int slot, mode, channel;
        bool used;
    };
    std::vector<Slot> slots;
    for (const std::string &raw : splitLines(auxDump)) {
        std::vector<std::string> w = splitWords(trim(raw));
        if (w.size() < 6 || w[0] != "aux") continue;
        int start = std::atoi(w[4].c_str()), end = std::atoi(w[5].c_str());
        Slot s{std::atoi(w[1].c_str()), std::atoi(w[2].c_str()), std::atoi(w[3].c_str()), start < end};
        // a later line for the same slot (a script run after the dump) wins
        auto it = std::find_if(slots.begin(), slots.end(), [&](const Slot &o) { return o.slot == s.slot; });
        if (it != slots.end()) *it = s;
        else slots.push_back(s);
    }
    std::string out;
    for (const ModeSwitch &m : modes) {
        bool taken = false;  // the mode is set up already, or its channel is used
        for (const Slot &s : slots) taken |= s.used && (s.mode == m.boxId || s.channel == m.channel);
        if (taken) continue;
        for (Slot &s : slots) {
            if (s.used) continue;
            s = {s.slot, m.boxId, m.channel, true};
            out += modeLine(s.slot, m) + "\n";
            break;
        }
    }
    return out;
}

CliFilterResult filterCliCommands(const std::string &commands, const OsdTarget &t) {
    CliFilterResult r;
    static const char *kRefused[] = {"bl",       "dfu",        "msc",       "escprog", "serialpassthrough",
                                     "gpspassthrough", "flash_erase", "flash_write", "flash_read", "flash_scan",
                                     "bind_rx",  "dshotprog",  "reboot"};
    std::ostringstream out;
    for (const std::string &raw : splitLines(commands)) {
        std::string line = trim(raw);
        if (line.empty() || line[0] == '#') continue;
        std::vector<std::string> w = splitWords(line);
        std::string cmd = lower(w[0]);
        bool refused = false;
        for (const char *k : kRefused) {
            if (cmd == k) {
                r.refused.push_back(line + ": not available in the simulator");
                refused = true;
            }
        }
        if (refused) continue;
        if (cmd == "save") {
            out << "save noreboot\n";
        } else if (cmd == "exit") {
            // the CLI session ends by itself; never reboot from here
        } else if (cmd == "defaults") {
            // libfpv's own defaults (modes, OSD), never a non-arming config
            out << "defaults nosave\n" << betaflightFirstRunScript(t);
            r.needsBaseDefaults = true;
        } else {
            out << line << "\n";
        }
    }
    r.script = out.str();
    return r;
}

namespace {
const char kLibfpvDiffPrefix[] = "# libfpv quad configuration, EEPROM layout: ";
}  // namespace

std::string libfpvDiffHeader(const char *layout) { return std::string(kLibfpvDiffPrefix) + layout + "\n"; }

std::string libfpvDiffLayout(const std::string &text) {
    if (!startsWith(text, kLibfpvDiffPrefix)) return "";
    size_t end = text.find_first_of("\r\n");
    return trim(text.substr(sizeof(kLibfpvDiffPrefix) - 1, end == std::string::npos ? end : end - (sizeof(kLibfpvDiffPrefix) - 1)));
}

std::string buildLibfpvDiffRestore(const std::string &text) {
    std::ostringstream out;
    out << "defaults nosave\n";
    for (const std::string &raw : splitLines(text)) {
        std::string line = trim(raw);
        if (line.empty() || line[0] == '#') continue;
        std::string cmd = lower(splitWords(line)[0]);
        // the CLI session's own commands; the caller saves
        if (cmd == "batch" || cmd == "save" || cmd == "exit" || cmd == "defaults" || cmd == "diff" ||
            cmd == "dump")
            continue;
        out << line << "\n";
    }
    return out.str();
}

const char *betaflightModeName(int boxId) {
    static const std::map<int, const char *> names = {
        {0, "ARM"},          {1, "ANGLE"},       {2, "HORIZON"},     {3, "ALTHOLD"},     {4, "ANTI GRAVITY"},
        {5, "MAG"},          {6, "HEADFREE"},    {7, "HEADADJ"},     {8, "CAMSTAB"},     {11, "POS HOLD"},
        {12, "PASSTHRU"},    {13, "BEEPER"},     {15, "LEDLOW"},     {17, "CALIB"},      {19, "OSD DISABLE"},
        {20, "TELEMETRY"},   {26, "BLACKBOX"},   {27, "FAILSAFE"},   {28, "AIR MODE"},   {29, "3D DISABLE"},
        {30, "FPV ANGLE MIX"}, {35, "FLIP OVER AFTER CRASH"}, {36, "PREARM"}, {39, "VTX PIT MODE"},
        {44, "PID AUDIO"},   {45, "PARALYZE"},   {46, "GPS RESCUE"}, {47, "ACRO TRAINER"}, {49, "LAUNCH CONTROL"},
        {51, "STICK COMMANDS DISABLE"}, {52, "BEEPER MUTE"}, {53, "READY"}};
    auto it = names.find(boxId);
    return it == names.end() ? "MODE" : it->second;
}

DiffImport buildDiffImport(const std::string &diffText, const OsdTarget &t) {
    DiffImport imp;

    // Hardware-specific commands: they describe the real flight controller,
    // not the flying behaviour.
    static const std::map<std::string, const char *> kSkipCommands = {
        {"resource", "hardware pin assignment"},
        {"timer", "hardware timer assignment"},
        {"dma", "hardware DMA assignment"},
        {"serial", "serial ports: the simulator receives RC over MSP"},
        {"vtxtable", "VTX frequency table: no video transmitter hardware"},
        {"vtx", "VTX channel switching: no video transmitter hardware"},
        {"led", "LED strip"},
        {"color", "LED strip colours"},
        {"mode_color", "LED strip colours"},
        {"board_name", "board identity"},
        {"manufacturer_id", "board identity"},
        {"mcu_id", "board identity"},
        {"signature", "board identity"},
        {"map", "channel order: libfpv's radio setup maps sticks to AETR"},
        {"mixer", "only Quad X is simulated"},
        {"mmix", "only Quad X is simulated"},
        {"smix", "servos are not simulated"},
        {"servo", "servos are not simulated"},
        {"rxrange", "receiver endpoints: calibrated by libfpv's radio setup"},
        {"batch", ""},
        {"save", ""},
        {"exit", ""},
        {"defaults", ""},
        {"dshotprog", "ESC programming"},
        {"version", ""},
    };
    // `set` variables that are hardware specific (prefix match).
    static const std::vector<std::pair<std::string, const char *>> kSkipVars = {
        {"motor_pwm_protocol", "set by libfpv: DShot600"},
        {"motor_pwm_rate", "ESC hardware"},
        {"dshot_bidir", "set by libfpv: bidirectional DShot on"},
        {"dshot_", "DShot ESC hardware"},
        {"motor_poles", "ESC telemetry hardware"},
        {"use_unsynced_pwm", "ESC hardware"},
        {"serialrx_", "receiver hardware: RC arrives over MSP"},
        {"rx_spi_", "receiver hardware"},
        {"spektrum_", "receiver hardware"},
        {"srxl2_", "receiver hardware"},
        {"crsf_", "receiver hardware"},
        {"sbus_", "receiver hardware"},
        {"rssi_", "receiver hardware"},
        {"elrs_", "receiver hardware"},
        {"gyro_to_use", "sensor hardware"},
        {"gyro_1_", "sensor hardware"},
        {"gyro_2_", "sensor hardware"},
        {"gyro_hardware", "sensor hardware"},
        {"acc_hardware", "sensor hardware"},
        {"acc_calibration", "calibration of the real accelerometer (the simulated one is perfect)"},
        {"acc_zero", "calibration of the real accelerometer (the simulated one is perfect)"},
        {"gyro_offset", "calibration of the real gyro"},
        {"baro_", "sensor hardware"},
        {"mag_", "sensor hardware"},
        {"max7456_", "OSD chip hardware"},
        {"osd_displayport_device", "the simulator renders the OSD itself"},
        {"vcd_", "camera hardware"},
        {"osd_canvas_", "set by libfpv: the VTX preset's OSD canvas"},
        {"vbat_scale", "battery sensor calibration"},
        {"vbat_divider", "battery sensor calibration"},
        {"vbat_multiplier", "battery sensor calibration"},
        {"ibata_", "current sensor calibration"},
        {"current_meter", "the simulator provides current"},
        {"battery_meter", "the simulator provides voltage"},
        {"adc_", "hardware ADC"},
        {"sdcard_", "SD card hardware"},
        {"flash_", "flash chip hardware"},
        {"blackbox_device", "no blackbox storage"},
        {"pinio_", "hardware pins"},
        {"beeper_inversion", "beeper hardware"},
        {"beeper_od", "beeper hardware"},
        {"beeper_frequency", "beeper hardware"},
        {"vtx_", "video transmitter hardware"},
        {"frsky_", "telemetry hardware"},
        {"tlm_", "telemetry hardware"},
        {"ledstrip_", "LED strip"},
        {"camera_control_", "camera hardware"},
        {"system_hse_mhz", "MCU clock"},
        {"cpu_overclock", "MCU clock"},
        {"task_statistics", "MCU"},
        {"debug_mode", "debug output"},
        {"pwr_on_arm_grace", "set to 0 by libfpv"},
        {"gps_provider", "the simulator provides GPS"},
        {"gps_ublox_", "GPS hardware"},
        {"gps_sbas_", "GPS hardware"},
        {"gps_auto_", "GPS hardware"},
        {"gps_baud", "GPS hardware"},
    };
    // Features the simulator can honour.
    static const std::vector<std::string> kAllowedFeatures = {"AIRMODE", "ANTI_GRAVITY", "DYNAMIC_FILTER", "OSD",
                                                              "INFLIGHT_ACC_CAL", "GPS"};

    struct AuxLine {
        std::string original;
        int index, mode, channel, start, end, logic, linked;
    };
    std::vector<AuxLine> auxLines;
    std::vector<std::string> body;
    // Lines after a profile this Betaflight does not have would land in the
    // wrong profile: skip until the next profile selection.
    const char *skippingProfile = nullptr;

    for (const std::string &raw : splitLines(diffText)) {
        std::string line = trim(raw);
        if (line.empty()) continue;
        if (line[0] == '#') {
            // "# Betaflight / STM32F405 (S405) 4.5.1 Nov  1 2024 / 12:00:00 ..."
            if (line.find("Betaflight /") != std::string::npos && imp.firmware.empty()) imp.firmware = trim(line.substr(1));
            continue;
        }
        if (startsWith(line, "Entering CLI Mode") || startsWith(line, "###")) continue;
        std::vector<std::string> w = splitWords(line);
        std::string cmd = lower(w[0]);

        if (cmd == "profile" || cmd == "rateprofile") {
            int n = w.size() > 1 ? std::atoi(w[1].c_str()) : 0;
            int max = cmd == "profile" ? kPidProfileCount : kRateProfileCount;
            if (n >= max) {
                skippingProfile = cmd == "profile" ? "PID profile" : "rate profile";
                imp.skipped.push_back(line + "  -> this Betaflight has " + std::to_string(max) + " " +
                                      skippingProfile + "s");
                continue;
            }
            skippingProfile = nullptr;
            body.push_back(line);
            continue;
        }
        if (skippingProfile && cmd == "set") {
            imp.skipped.push_back(line + "  -> belongs to a skipped " + skippingProfile);
            continue;
        }

        auto skipCmd = kSkipCommands.find(cmd);
        if (skipCmd != kSkipCommands.end()) {
            if (cmd == "board_name" && w.size() > 1) imp.boardName = w[1];
            if (skipCmd->second[0]) imp.skipped.push_back(line + "  -> " + skipCmd->second);
            continue;
        }
        if (cmd == "feature") {
            if (w.size() < 2) continue;
            std::string f = w[1];
            bool negate = !f.empty() && f[0] == '-';
            std::string name = negate ? f.substr(1) : f;
            if (std::find(kAllowedFeatures.begin(), kAllowedFeatures.end(), name) == kAllowedFeatures.end()) {
                imp.skipped.push_back(line + "  -> hardware feature, not simulated");
                continue;
            }
            body.push_back(line);
            continue;
        }
        if (cmd == "set") {
            // "set name = value"
            std::string rest = trim(line.substr(3));
            std::string name = lower(trim(rest.substr(0, rest.find('='))));
            const char *reason = nullptr;
            for (auto &kv : kSkipVars) {
                if (startsWith(name, kv.first.c_str())) {
                    reason = kv.second;
                    break;
                }
            }
            if (reason) {
                imp.skipped.push_back(line + "  -> " + reason);
                continue;
            }
            body.push_back(line);
            continue;
        }
        if (cmd == "aux" && w.size() >= 6) {
            AuxLine a;
            a.original = line;
            a.index = std::atoi(w[1].c_str());
            a.mode = std::atoi(w[2].c_str());
            a.channel = std::atoi(w[3].c_str());
            a.start = std::atoi(w[4].c_str());
            a.end = std::atoi(w[5].c_str());
            a.logic = w.size() > 6 ? std::atoi(w[6].c_str()) : 0;
            a.linked = w.size() > 7 ? std::atoi(w[7].c_str()) : 0;
            auxLines.push_back(a);
            continue;
        }
        if (cmd == "adjrange") {
            imp.skipped.push_back(line + "  -> in-flight adjustments are not mapped to the simulator's switches");
            continue;
        }
        body.push_back(line);
    }

    // --- modes: ARM -> AUX1, other used channels -> AUX2..AUX6 ---------------
    int armChannel = -1;
    for (auto &a : auxLines) {
        if (a.mode == 0 && a.start < a.end && !(a.start == 900 && a.end == 900)) {
            armChannel = a.channel;
            break;
        }
    }
    std::map<int, int> channelMap;  // original aux channel -> new aux channel
    if (armChannel >= 0) channelMap[armChannel] = 0;
    int nextAux = 1;
    std::vector<std::string> auxOut;
    int outIndex = 1;
    for (auto &a : auxLines) {
        if (a.mode == 0) continue;
        if (a.start >= a.end || (a.start == 900 && a.end == 900)) continue;  // unused slot
        if (channelMap.find(a.channel) == channelMap.end()) {
            if (nextAux > 5) {
                imp.skipped.push_back(a.original + "  -> " + betaflightModeName(a.mode) +
                                      ": more switches than AUX2-AUX6 available");
                continue;
            }
            channelMap[a.channel] = nextAux++;
        }
        int ch = channelMap[a.channel];
        if (ch != a.channel) {
            imp.remapped.push_back(std::string(betaflightModeName(a.mode)) + ": AUX" + std::to_string(a.channel + 1) +
                                   " -> AUX" + std::to_string(ch + 1));
        }
        if (outIndex >= 20) break;
        std::ostringstream l;
        l << "aux " << outIndex++ << " " << a.mode << " " << ch << " " << a.start << " " << a.end << " " << a.logic
          << " " << a.linked;
        auxOut.push_back(l.str());
    }
    if (armChannel > 0) imp.remapped.push_back("ARM: AUX" + std::to_string(armChannel + 1) + " -> AUX1");

    // --- assemble ------------------------------------------------------------
    std::ostringstream s;
    s << "defaults nosave\n" << kMotorDefaults;
    for (auto &l : body) {
        s << l << "\n";
        imp.applied.push_back(l);
    }
    // clear all mode slots, then libfpv's base and the remapped modes
    for (int i = 0; i < 20; i++) s << "aux " << i << " 0 0 900 900 0 0\n";
    s << betaflightBaseDefaults();
    s << betaflightVideoSystem(t);
    for (auto &l : auxOut) {
        s << l << "\n";
        imp.applied.push_back(l);
    }
    s << "save noreboot\n";
    imp.script = s.str();
    return imp;
}

std::string formatImportReport(const DiffImport &imp, const std::string &cliOutput) {
    std::ostringstream r;
    if (!imp.firmware.empty()) r << "Source: " << imp.firmware << "\n";
    if (!imp.boardName.empty()) r << "Board: " << imp.boardName << "\n";
    r << "Applied " << imp.applied.size() << " settings.\n";
    if (!imp.remapped.empty()) {
        r << "\nSwitches moved (flip these on your radio):\n";
        for (auto &m : imp.remapped) r << "  " << m << "\n";
    }
    r << "\nAlways set by libfpv: motor protocol DShot600 with bidirectional DShot, ARM on AUX1, no power-on arming "
         "delay, MSP receiver.\n";
    if (!imp.skipped.empty()) {
        r << "\nSkipped " << imp.skipped.size() << " lines:\n";
        for (auto &l : imp.skipped) r << "  " << l << "\n";
    }
    // Lines Betaflight itself rejected. The non-interactive CLI does not
    // always separate responses with newlines, so extract the markers.
    std::vector<std::string> errors;
    size_t pos = 0;
    while ((pos = cliOutput.find("###ERROR", pos)) != std::string::npos) {
        size_t end = cliOutput.find("###", pos + 8);
        if (end == std::string::npos) end = cliOutput.size();
        errors.push_back(trim(cliOutput.substr(pos + 3, end - pos - 3)));
        pos = end + 3;
    }
    pos = 0;
    while ((pos = cliOutput.find("ERR_CMD_NA: ", pos)) != std::string::npos) {
        size_t end = cliOutput.find_first_of("\r\n", pos);
        if (end == std::string::npos) end = cliOutput.size();
        errors.push_back("unknown command: " + trim(cliOutput.substr(pos + 12, end - pos - 12)));
        pos = end;
    }
    if (!errors.empty()) {
        r << "\nRejected by Betaflight " << "(" << errors.size() << "):\n";
        for (auto &e : errors) r << "  " << e << "\n";
    }
    return r.str();
}

}  // namespace fpv
