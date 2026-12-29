// libfpv-bridge - runs libfpv for a game that can't load native code.
//
// Some games sandbox their mods' scripts: no native libraries, no FFI
// function calls, but TCP sockets to 127.0.0.1. This program owns libfpv
// instead and serves the game over 127.0.0.1:FPV_BRIDGE_PORT
// (include/libfpv_bridge.h, docs/INTEGRATION.md "Games that can't load
// native code: the bridge"). It ships in the libfpv runtime, one per libfpv
// version, and the player starts it from the Start menu. The game says
// hello with everything libfpv needs to know about it (its coordinates, its
// About tab, its controls...), then sends one tick per rendered frame and
// gets the drone's frame and the OSD and overlay draw data back.
//
// libfpv hooks (docs/INTEGRATION.md) and where they happen here:
//   fpv_global_init / _terminate        hello / disconnect (session_start, session_end)
//   fpv_world_set_raycast_callback      raycast(): answered from the surfaces the
//                                       game found around the drone this tick
//   fpv_surface_object_*                sync_boxes(): the game's moving objects
//   fpv_drone_create / _delete          FPV_BRIDGE_START / _STOP / disconnect
//   fpv_drone_tick                      every FPV_BRIDGE_TICK
//   fpv_osd_draw_data, overlay          sent to the game as draw lists
//   fpv_input_key, overlay mouse        polled here, only while the game's window
//                                       (the process at the other end of the
//                                       connection) has the focus
//   fpv_controls_set, overlay actions   the game's, from the hello; presses sent back
//   fpv_set_view, fpv_wind_set,         every tick, from the game's state
//     fpv_drone_damage_props, fpv_drone_push (water),
//     fpv_drone_set_pilot_position,
//     fpv_audio_set_listener
//   fpv_audio_read                      waveOut thread
//
// Versions: a hello naming another libfpv version starts that version's
// bridge from the runtime on a port of its own (--port N --once) and
// redirects the game there (fpv_bridge_status.redirect_port).
//
// Files, in libfpv's shared data folder (fpv_shared_data_dir, %APPDATA%\libfpv):
//   libfpv-bridge-<version>.log            the log (also on the console)
//   libfpv-bridge-profile.on               while it exists, every flying tick goes to
//                                          libfpv-bridge-profile.csv (also --profile or
//                                          LIBFPV_BRIDGE_PROFILE=1); there at start, it also
//                                          sets LIBFPV_PROFILE=1 for libfpv-server ("sim
//                                          timing:" every 5 s in the log)
//   libfpv-bridge-retime.off               turns the retiming off (see "retime")
//
// Usage: libfpv-bridge [--port N] [--data-dir PATH] [--profile] [--once]
//
// No game is named here (AGENTS.md): everything about the game comes from it.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <iphlpapi.h>
#include <mmsystem.h>
#include <initguid.h>
#include <knownfolders.h>
#include <shlobj.h>

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "libfpv_bridge.h"
#include "png_write.h"

// --- log -----------------------------------------------------------------------------

static CRITICAL_SECTION g_log_lock;
static FILE *g_log_file;

// Lines are queued and written by their own thread: printing to the console
// and flushing the file takes milliseconds, and libfpv's log callback runs on
// the thread that answers libfpv-server's radio reads, once per 1 ms
// simulation step. A log line written there in place stalls the simulation.
#define LOG_QUEUE 256
static char g_log_queue[LOG_QUEUE][1024];
static unsigned g_log_head, g_log_tail, g_log_dropped;
static HANDLE g_log_event;

static DWORD WINAPI log_thread(LPVOID unused) {
    (void)unused;
    static char line[1024];
    for (;;) {
        WaitForSingleObject(g_log_event, 500);
        for (;;) {
            unsigned dropped = 0;
            EnterCriticalSection(&g_log_lock);
            int have = g_log_tail != g_log_head;
            if (have) {
                memcpy(line, g_log_queue[g_log_tail % LOG_QUEUE], sizeof line);
                g_log_tail++;
            }
            dropped = g_log_dropped;
            g_log_dropped = 0;
            LeaveCriticalSection(&g_log_lock);
            if (dropped) {
                printf("(%u log lines dropped)\n", dropped);
                if (g_log_file) fprintf(g_log_file, "(%u log lines dropped)\n", dropped);
            }
            if (!have) break;
            printf("%s\n", line);
            if (g_log_file) fprintf(g_log_file, "%s\n", line);
        }
        fflush(stdout);
        if (g_log_file) fflush(g_log_file);
    }
    return 0;
}

// At exit: what the thread hasn't written yet.
static void log_drain(void) {
    EnterCriticalSection(&g_log_lock);
    while (g_log_tail != g_log_head) {
        printf("%s\n", g_log_queue[g_log_tail % LOG_QUEUE]);
        if (g_log_file) fprintf(g_log_file, "%s\n", g_log_queue[g_log_tail % LOG_QUEUE]);
        g_log_tail++;
    }
    fflush(stdout);
    if (g_log_file) fflush(g_log_file);
    LeaveCriticalSection(&g_log_lock);
}

static void log_start(void) {
    atexit(log_drain);
    g_log_event = CreateEventW(NULL, FALSE, FALSE, NULL);
    HANDLE t = CreateThread(NULL, 0, log_thread, NULL, 0, NULL);
    if (t) CloseHandle(t);
}

static void logf_(const char *level, const char *fmt, ...) {
    SYSTEMTIME t;
    GetLocalTime(&t);
    char line[1024];
    int n = snprintf(line, sizeof line, "%02d:%02d:%02d.%03d %s ", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds, level);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line + n, sizeof line - (size_t)n, fmt, ap);
    va_end(ap);
    EnterCriticalSection(&g_log_lock);
    if (!g_log_event) {  // before log_start: in place
        printf("%s\n", line);
        fflush(stdout);
        if (g_log_file) {
            fprintf(g_log_file, "%s\n", line);
            fflush(g_log_file);
        }
    } else if (g_log_head - g_log_tail < LOG_QUEUE) {
        memcpy(g_log_queue[g_log_head % LOG_QUEUE], line, sizeof line);
        g_log_head++;
    } else {
        g_log_dropped++;
    }
    LeaveCriticalSection(&g_log_lock);
    if (g_log_event) SetEvent(g_log_event);
}
#define LOGI(...) logf_("I", __VA_ARGS__)
#define LOGW(...) logf_("W", __VA_ARGS__)
#define LOGE(...) logf_("E", __VA_ARGS__)

// Called from libfpv's threads too.
static void fpv_log_cb(void *user, fpv_log_level level, const char *message) {
    (void)user;
    static const char *names[] = {"D", "I", "W", "E"};
    logf_(names[level & 3], "libfpv: %s", message);
}

static void log_fpv_error(const char *what, fpv_result r) {
    LOGE("%s: %s (%s)", what, fpv_result_string(r), fpv_last_error());
}

// --- paths ---------------------------------------------------------------------------

static wchar_t g_data_dir_w[MAX_PATH];  // libfpv's data folder, with a trailing separator

static int utf8_to_wide(const char *s, wchar_t *out, int cap) {
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s, -1, out, cap);
    if (n <= 0) out[0] = 0;
    return n > 0;
}

// <data folder>\name
static void data_path(const wchar_t *name, wchar_t *out, size_t cap) {
    _snwprintf(out, cap, L"%ls%ls", g_data_dir_w, name);
    out[cap - 1] = 0;
}

// --- the session: what the game said in its hello -------------------------------------

static fpv_bridge_hello g_hello;
static int g_session;       // fpv_global_init succeeded for this connection
static int g_kamikaze;      // the game passed FPV_INIT_KAMIKAZE
static DWORD g_game_pid;    // the process at the other end of the connection (0: unknown)
static int g_once;          // --once: started by another bridge for one game

// --- the game window -------------------------------------------------------------------

// The foreground window if it belongs to the game, else NULL.
static HWND game_window(void) {
    HWND fg = GetForegroundWindow();
    if (!fg) return NULL;
    DWORD pid = 0;
    GetWindowThreadProcessId(fg, &pid);
    if (g_game_pid) return pid == g_game_pid ? fg : NULL;
    // The game's process unknown: anything but this program's own console.
    return pid == GetCurrentProcessId() ? NULL : fg;
}

// The process that owns the game's end of the connection: its local port is
// our peer's port, on loopback.
static DWORD peer_pid(SOCKET s) {
    struct sockaddr_in peer;
    int len = sizeof peer;
    if (getpeername(s, (struct sockaddr *)&peer, &len) != 0 || peer.sin_family != AF_INET) return 0;
    DWORD size = 0;
    if (GetExtendedTcpTable(NULL, &size, FALSE, AF_INET, TCP_TABLE_OWNER_PID_CONNECTIONS, 0) != ERROR_INSUFFICIENT_BUFFER)
        return 0;
    MIB_TCPTABLE_OWNER_PID *table = (MIB_TCPTABLE_OWNER_PID *)malloc(size + 1024);
    DWORD pid = 0;
    size += 1024;
    if (table && GetExtendedTcpTable(table, &size, FALSE, AF_INET, TCP_TABLE_OWNER_PID_CONNECTIONS, 0) == NO_ERROR) {
        for (DWORD i = 0; i < table->dwNumEntries; i++) {
            const MIB_TCPROW_OWNER_PID *r = &table->table[i];
            if ((u_short)r->dwLocalPort == peer.sin_port && r->dwLocalAddr == peer.sin_addr.s_addr &&
                r->dwOwningPid != GetCurrentProcessId()) {
                pid = r->dwOwningPid;
                break;
            }
        }
    }
    free(table);
    return pid;
}

// --- keyboard and mouse -------------------------------------------------------------

typedef struct key_map {
    int fpv_key;
    int scan;  // US QWERTY scan code, for letters and digits (0 = use vk)
    int vk;
} key_map;

static const key_map g_keys[] = {
    {'Q', 0x10, 0}, {'W', 0x11, 0}, {'E', 0x12, 0}, {'R', 0x13, 0}, {'T', 0x14, 0},
    {'Y', 0x15, 0}, {'U', 0x16, 0}, {'I', 0x17, 0}, {'O', 0x18, 0}, {'P', 0x19, 0},
    {'A', 0x1E, 0}, {'S', 0x1F, 0}, {'D', 0x20, 0}, {'F', 0x21, 0}, {'G', 0x22, 0},
    {'H', 0x23, 0}, {'J', 0x24, 0}, {'K', 0x25, 0}, {'L', 0x26, 0},
    {'Z', 0x2C, 0}, {'X', 0x2D, 0}, {'C', 0x2E, 0}, {'V', 0x2F, 0}, {'B', 0x30, 0},
    {'N', 0x31, 0}, {'M', 0x32, 0},
    {'1', 0x02, 0}, {'2', 0x03, 0}, {'3', 0x04, 0}, {'4', 0x05, 0}, {'5', 0x06, 0},
    {'6', 0x07, 0}, {'7', 0x08, 0}, {'8', 0x09, 0}, {'9', 0x0A, 0}, {'0', 0x0B, 0},
    {FPV_KEY_TAB, 0, VK_TAB}, {FPV_KEY_ENTER, 0, VK_RETURN}, {FPV_KEY_ESCAPE, 0, VK_ESCAPE},
    {FPV_KEY_SPACE, 0, VK_SPACE}, {FPV_KEY_LEFT, 0, VK_LEFT}, {FPV_KEY_RIGHT, 0, VK_RIGHT},
    {FPV_KEY_UP, 0, VK_UP}, {FPV_KEY_DOWN, 0, VK_DOWN}, {FPV_KEY_PAGE_UP, 0, VK_PRIOR},
    {FPV_KEY_PAGE_DOWN, 0, VK_NEXT}, {FPV_KEY_HOME, 0, VK_HOME}, {FPV_KEY_END, 0, VK_END},
    {FPV_KEY_INSERT, 0, VK_INSERT}, {FPV_KEY_DELETE, 0, VK_DELETE},
    {FPV_KEY_BACKSPACE, 0, VK_BACK}, {FPV_KEY_LSHIFT, 0, VK_LSHIFT},
    {FPV_KEY_RSHIFT, 0, VK_RSHIFT}, {FPV_KEY_LCTRL, 0, VK_LCONTROL},
    {FPV_KEY_RCTRL, 0, VK_RCONTROL}, {FPV_KEY_LALT, 0, VK_LMENU}, {FPV_KEY_RALT, 0, VK_RMENU},
    {FPV_KEY_F1, 0, VK_F1}, {FPV_KEY_F2, 0, VK_F2}, {FPV_KEY_F3, 0, VK_F3},
    {FPV_KEY_F4, 0, VK_F4}, {FPV_KEY_F5, 0, VK_F5}, {FPV_KEY_F6, 0, VK_F6},
    {FPV_KEY_F7, 0, VK_F7}, {FPV_KEY_F8, 0, VK_F8}, {FPV_KEY_F9, 0, VK_F9},
    {FPV_KEY_F10, 0, VK_F10}, {FPV_KEY_F11, 0, VK_F11}, {FPV_KEY_F12, 0, VK_F12},
};
#define KEY_COUNT (sizeof g_keys / sizeof g_keys[0])

static signed char g_key_state[KEY_COUNT]; // -1 = no baseline yet, 0 up, 1 down
static int g_mouse_buttons;
static uint32_t g_keys_pressed, g_controls_pressed, g_actions_pressed, g_events;  // since the last frame
static ULONGLONG g_overlay_open_ms;  // last time the overlay was seen open
static int g_escape_down;

// The bit of one of the keys the game handles itself (hello.keys), or 0.
static uint32_t game_key_bit(int fpv_key) {
    for (uint32_t i = 0; i < g_hello.key_count; i++)
        if (g_hello.keys[i] == fpv_key) return 1u << i;
    return 0;
}

static void typing_reset(void);  // typing, below

static void input_release_all(void) {
    for (unsigned i = 0; i < KEY_COUNT; i++) {
        if (g_key_state[i] == 1 && g_session) fpv_input_key(g_keys[i].fpv_key, 0);
        g_key_state[i] = -1;  // a new baseline when the game has focus again
    }
    for (int b = 0; b < 3; b++)
        if ((g_mouse_buttons & (1 << b)) && g_session) fpv_overlay_mouse_button(b, 0);
    g_mouse_buttons = 0;
    g_escape_down = 0;
    typing_reset();
}

// --- typing ---------------------------------------------------------------------------
// The bridge reads keys as up and down, not the characters the game's window
// gets, so while a text field of the overlay is active it makes them itself:
// each key that goes down (and its auto-repeat, at the player's Windows
// keyboard delay and rate) through ToUnicodeEx with the game window's keyboard
// layout, Shift, AltGr and Caps Lock. Dead keys and IMEs don't compose here.

static struct {
    unsigned char down[256];  // last reading, by virtual key
    int repeat_vk;            // the key auto-repeating, or 0
    ULONGLONG next_ms;        // when it repeats next
} g_typing;

static void typing_reset(void) {
    memset(&g_typing, 0, sizeof g_typing);
}

static void type_key(int vk, HKL layout, const BYTE *state) {
    WCHAR wbuf[8];
    UINT scan = MapVirtualKeyExW((UINT)vk, MAPVK_VK_TO_VSC, layout);
    // flag 4: leave the keyboard's dead-key state alone (Windows 10 1607+)
    int n = ToUnicodeEx((UINT)vk, scan, state, wbuf, 8, 4, layout);
    if (n <= 0) return;
    char utf8[32];
    int m = WideCharToMultiByte(CP_UTF8, 0, wbuf, n, utf8, (int)sizeof utf8 - 1, NULL, NULL);
    if (m <= 0) return;
    utf8[m] = 0;
    // control characters (Enter, Tab, Backspace, Esc) go as keys
    if ((unsigned char)utf8[0] < 0x20 || utf8[0] == 0x7F) return;
    fpv_overlay_text(utf8);
}

static void typing_poll(HWND w) {
    if (!fpv_overlay_wants_text()) {
        typing_reset();
        return;
    }
    HKL layout = GetKeyboardLayout(GetWindowThreadProcessId(w, NULL));
    BYTE state[256];
    memset(state, 0, sizeof state);
    static const int mods[] = {VK_SHIFT, VK_LSHIFT, VK_RSHIFT, VK_CONTROL, VK_LCONTROL, VK_RCONTROL,
                               VK_MENU, VK_LMENU, VK_RMENU};
    for (unsigned i = 0; i < sizeof mods / sizeof mods[0]; i++)
        if (GetAsyncKeyState(mods[i]) & 0x8000) state[mods[i]] = 0x80;
    if (GetKeyState(VK_CAPITAL) & 1) state[VK_CAPITAL] = 0x01;
    // Ctrl without Alt is a shortcut (Ctrl+A, C, V go as keys), not text;
    // Ctrl with Alt is AltGr
    int shortcut = state[VK_CONTROL] && !state[VK_MENU];
    int delay_steps = 1;
    DWORD speed = 31;
    SystemParametersInfoW(SPI_GETKEYBOARDDELAY, 0, &delay_steps, 0);
    SystemParametersInfoW(SPI_GETKEYBOARDSPEED, 0, &speed, 0);
    ULONGLONG now = GetTickCount64();
    ULONGLONG delay_ms = 250u * (ULONGLONG)(delay_steps + 1);       // 0..3: 250..1000 ms
    ULONGLONG period_ms = 1000u * 10u / (25u + 9u * (ULONGLONG)speed);  // 0..31: ~2.5..30 a second
    for (int vk = 0x20; vk <= 0xFE; vk++) {
        if (vk == VK_SHIFT || vk == VK_CONTROL || vk == VK_MENU || (vk >= VK_LSHIFT && vk <= VK_RMENU) ||
            vk == VK_CAPITAL || (vk >= VK_PRIOR && vk <= VK_HELP) || (vk >= VK_LWIN && vk <= VK_SLEEP) ||
            (vk >= VK_F1 && vk <= VK_F24) || vk == VK_NUMLOCK || vk == VK_SCROLL)
            continue;
        int down = (GetAsyncKeyState(vk) & 0x8000) ? 1 : 0;
        if (down && !g_typing.down[vk]) {
            if (!shortcut) type_key(vk, layout, state);
            g_typing.repeat_vk = vk;
            g_typing.next_ms = now + delay_ms;
        } else if (!down && g_typing.repeat_vk == vk) {
            g_typing.repeat_vk = 0;
        }
        g_typing.down[vk] = (unsigned char)down;
    }
    if (g_typing.repeat_vk && now >= g_typing.next_ms) {
        if (!shortcut) type_key(g_typing.repeat_vk, layout, state);
        g_typing.next_ms = now + period_ms;
    }
}

// Forwards key edges and the overlay mouse while the game has the focus. The
// first reading of a key is its baseline, not a press (INTEGRATION.md, Input).
static void input_poll(void) {
    HWND w = game_window();
    if (!w) {
        input_release_all();
        return;
    }
    for (unsigned i = 0; i < KEY_COUNT; i++) {
        int vk = g_keys[i].scan ? (int)MapVirtualKeyW(g_keys[i].scan, MAPVK_VSC_TO_VK) : g_keys[i].vk;
        int down = vk && (GetAsyncKeyState(vk) & 0x8000) ? 1 : 0;
        if (g_key_state[i] < 0) {
            g_key_state[i] = (signed char)down;
        } else if (down != g_key_state[i]) {
            g_key_state[i] = (signed char)down;
            // Read before forwarding: the press that closes the overlay is not the game's.
            if (down && !fpv_overlay_wants_input()) g_keys_pressed |= game_key_bit(g_keys[i].fpv_key);
            fpv_input_key(g_keys[i].fpv_key, down);
        }
        if (g_keys[i].fpv_key == FPV_KEY_ESCAPE) g_escape_down = g_key_state[i] == 1;
    }
    POINT p;
    GetCursorPos(&p);
    ScreenToClient(w, &p);
    fpv_overlay_mouse_move((float)p.x, (float)p.y);
    int swap = GetSystemMetrics(SM_SWAPBUTTON);
    int b = 0;
    if (GetAsyncKeyState(swap ? VK_RBUTTON : VK_LBUTTON) & 0x8000) b |= 1;
    if (GetAsyncKeyState(swap ? VK_LBUTTON : VK_RBUTTON) & 0x8000) b |= 2;
    if (GetAsyncKeyState(VK_MBUTTON) & 0x8000) b |= 4;
    for (int i = 0; i < 3; i++)
        if ((b ^ g_mouse_buttons) & (1 << i)) fpv_overlay_mouse_button(i, (b >> i) & 1);
    g_mouse_buttons = b;
    typing_poll(w);
}

// --- the game's controls and overlay buttons ---------------------------------------
// Control i of the hello is libfpv's control id i + 1, action i is action i + 1.

static void controls_init(void) {
    fpv_control_desc c[FPV_BRIDGE_MAX_CONTROLS];
    memset(c, 0, sizeof c);
    uint32_t n = g_hello.control_count;
    for (uint32_t i = 0; i < n; i++) {
        const fpv_bridge_control *g = &g_hello.controls[i];
        c[i].struct_size = sizeof c[i];
        c[i].id = i + 1;
        c[i].name = g->name;
        c[i].label = g->label;
        c[i].kind = g->kind;
        c[i].key = g->key;
        c[i].gamepad_button = g->gamepad_button;
    }
    fpv_result r = fpv_controls_set(c, n);
    if (r != FPV_OK) LOGW("fpv_controls_set: %s", fpv_result_string(r));
    for (uint32_t i = 0; i < g_hello.action_count; i++) fpv_overlay_set_action(i + 1, g_hello.actions[i]);
}

static void controls_poll(void) {
    for (uint32_t i = 0; i < g_hello.control_count; i++) {
        uint32_t presses = 0;
        fpv_control_poll(i + 1, &presses);
        if (presses) g_controls_pressed |= 1u << i;
    }
    for (uint32_t a; (a = fpv_overlay_poll_action()) != 0;)
        if (a >= 1 && a <= g_hello.action_count) g_actions_pressed |= 1u << (a - 1);
}

// --- audio -------------------------------------------------------------------------

#define AUDIO_RATE 44100
#define AUDIO_FRAMES 512
#define AUDIO_BUFFERS 4

static HANDLE g_audio_thread;
static volatile LONG g_audio_run;

static DWORD WINAPI audio_main(LPVOID arg) {
    (void)arg;
    HANDLE ev = CreateEventW(NULL, FALSE, FALSE, NULL);
    WAVEFORMATEX fmt = {0};
    fmt.wFormatTag = WAVE_FORMAT_PCM;
    fmt.nChannels = 2;
    fmt.nSamplesPerSec = AUDIO_RATE;
    fmt.wBitsPerSample = 16;
    fmt.nBlockAlign = 4;
    fmt.nAvgBytesPerSec = AUDIO_RATE * 4;
    HWAVEOUT out;
    if (waveOutOpen(&out, WAVE_MAPPER, &fmt, (DWORD_PTR)ev, 0, CALLBACK_EVENT) != MMSYSERR_NOERROR) {
        LOGE("waveOutOpen failed, no motor sound");
        CloseHandle(ev);
        return 1;
    }
    fpv_audio_configure(AUDIO_RATE, 2);
    static short pcm[AUDIO_BUFFERS][AUDIO_FRAMES * 2];
    static float mix[AUDIO_FRAMES * 2];
    WAVEHDR hdr[AUDIO_BUFFERS];
    memset(hdr, 0, sizeof hdr);
    for (int i = 0; i < AUDIO_BUFFERS; i++) {
        memset(pcm[i], 0, sizeof pcm[i]);
        hdr[i].lpData = (LPSTR)pcm[i];
        hdr[i].dwBufferLength = sizeof pcm[i];
        waveOutPrepareHeader(out, &hdr[i], sizeof hdr[i]);
        waveOutWrite(out, &hdr[i], sizeof hdr[i]);
    }
    while (g_audio_run) {
        WaitForSingleObject(ev, 50);
        for (int i = 0; i < AUDIO_BUFFERS && g_audio_run; i++) {
            if (!(hdr[i].dwFlags & WHDR_DONE)) continue;
            fpv_audio_read(mix, AUDIO_FRAMES);
            for (int s = 0; s < AUDIO_FRAMES * 2; s++) {
                float v = mix[s] > 1.0f ? 1.0f : mix[s] < -1.0f ? -1.0f : mix[s];
                pcm[i][s] = (short)(v * 32767.0f);
            }
            waveOutWrite(out, &hdr[i], sizeof hdr[i]);
        }
    }
    waveOutReset(out);
    for (int i = 0; i < AUDIO_BUFFERS; i++) waveOutUnprepareHeader(out, &hdr[i], sizeof hdr[i]);
    waveOutClose(out);
    CloseHandle(ev);
    return 0;
}

static void audio_start(void) {
    if (g_audio_thread) return;
    g_audio_run = 1;
    g_audio_thread = CreateThread(NULL, 0, audio_main, NULL, 0, NULL);
}

static void audio_stop(void) {
    if (!g_audio_thread) return;
    g_audio_run = 0;
    WaitForSingleObject(g_audio_thread, INFINITE);
    CloseHandle(g_audio_thread);
    g_audio_thread = NULL;
}

// --- world: ray hits from the game --------------------------------------------------

// A surface patch counts for a ray only within this distance of the point the
// game hit, so a hit on a wall does not become an endless plane.
#define HIT_RADIUS 1.5f
#define MAX_HITS 256

static fpv_bridge_ray_hit g_hits[MAX_HITS];
static uint32_t g_hit_count;

static float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

// libfpv's rays, answered from the patches the game sent with this tick (the
// game's raycasts can only run in the game). Runs inside fpv_drone_tick.
static int raycast(void *user, const float origin[3], const float direction[3], float max_distance,
                   fpv_raycast_hit *out_hit) {
    (void)user;
    float best = max_distance;
    int found = 0;
    for (uint32_t i = 0; i < g_hit_count; i++) {
        const fpv_bridge_ray_hit *h = &g_hits[i];
        float denom = dot3(direction, h->normal);
        if (denom >= -1e-4f) continue;  // parallel or from behind
        float rel[3] = {h->point[0] - origin[0], h->point[1] - origin[1], h->point[2] - origin[2]};
        float t = dot3(rel, h->normal) / denom;
        if (t < 0 || t > best) continue;
        float d[3] = {origin[0] + direction[0] * t - h->point[0], origin[1] + direction[1] * t - h->point[1],
                      origin[2] + direction[2] * t - h->point[2]};
        if (dot3(d, d) > HIT_RADIUS * HIT_RADIUS) continue;
        best = t;
        found = 1;
        out_hit->distance = t;
        memcpy(out_hit->normal, h->normal, sizeof h->normal);
        out_hit->material = 0;
        out_hit->object_id = 0;
    }
    return found;
}

// --- world: the game's moving objects ----------------------------------------------

// Objects are their own collision triangles (FPV_BRIDGE_MESH) once the game
// has sent them, oriented boxes until then. Both use hello.object_material.
#define MAX_BOXES 128

typedef struct box_object {
    uint32_t game_id;
    uint32_t fpv_id;
    uint32_t mesh;  // fpv_bridge_box.mesh it was made from
    int seen;
} box_object;

typedef struct object_mesh {
    uint32_t id, revision;
    uint32_t vertex_count, triangle_count;
    float *positions;
    uint32_t *indices;
} object_mesh;

static object_mesh g_meshes[MAX_BOXES];
static int g_mesh_count;

static void clear_meshes(void) {
    for (int i = 0; i < g_mesh_count; i++) {
        free(g_meshes[i].positions);
        free(g_meshes[i].indices);
    }
    g_mesh_count = 0;
}

static const object_mesh *find_mesh(uint32_t id, uint32_t revision) {
    for (int i = 0; i < g_mesh_count; i++)
        if (g_meshes[i].id == id && g_meshes[i].revision == revision) return &g_meshes[i];
    return NULL;
}

// FPV_BRIDGE_MESH: stores (or replaces) an object's triangles. The surface
// object is made from them at the next tick that names this revision.
static fpv_result add_mesh(const char *body, uint32_t size) {
    fpv_bridge_mesh m;
    if (size < sizeof m) return FPV_ERROR_INVALID_ARGUMENT;
    memcpy(&m, body, sizeof m);
    if (!m.revision || !m.vertex_count || !m.triangle_count || m.vertex_count > 1000000 || m.triangle_count > 1000000)
        return FPV_ERROR_INVALID_ARGUMENT;
    size_t pos_bytes = (size_t)m.vertex_count * 3 * sizeof(float);
    size_t idx_bytes = (size_t)m.triangle_count * 3 * sizeof(uint32_t);
    if (size < sizeof m + pos_bytes + idx_bytes) return FPV_ERROR_INVALID_ARGUMENT;
    uint32_t *idx = (uint32_t *)malloc(idx_bytes);
    float *pos = (float *)malloc(pos_bytes);
    if (!idx || !pos) {
        free(idx);
        free(pos);
        return FPV_ERROR_INVALID_ARGUMENT;
    }
    memcpy(pos, body + sizeof m, pos_bytes);
    memcpy(idx, body + sizeof m + pos_bytes, idx_bytes);
    for (size_t i = 0; i < (size_t)m.triangle_count * 3; i++) {
        if (idx[i] >= m.vertex_count) {
            free(idx);
            free(pos);
            return FPV_ERROR_INVALID_ARGUMENT;
        }
    }
    int slot;
    for (slot = 0; slot < g_mesh_count; slot++)
        if (g_meshes[slot].id == m.id) break;
    if (slot == g_mesh_count) {
        if (g_mesh_count == MAX_BOXES) {
            free(idx);
            free(pos);
            return FPV_ERROR_INVALID_ARGUMENT;
        }
        g_mesh_count++;
    } else {
        free(g_meshes[slot].positions);
        free(g_meshes[slot].indices);
    }
    object_mesh *v = &g_meshes[slot];
    v->id = m.id;
    v->revision = m.revision;
    v->vertex_count = m.vertex_count;
    v->triangle_count = m.triangle_count;
    v->positions = pos;
    v->indices = idx;
    LOGI("object %u: %u collision triangles (revision %u)", m.id, m.triangle_count, m.revision);
    return FPV_OK;
}

static box_object g_boxes[MAX_BOXES];
static int g_box_count;

// Unit cube (-1..1); the transform's scale makes it the object's half extents.
static const float g_cube_pos[8 * 3] = {
    -1, -1, -1, 1, -1, -1, 1, 1, -1, -1, 1, -1, -1, -1, 1, 1, -1, 1, 1, 1, 1, -1, 1, 1,
};
static const uint32_t g_cube_idx[12 * 3] = {
    0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 2, 3, 7, 2, 7, 6, 1, 2, 6, 1, 6, 5, 3, 0, 4, 3, 4, 7,
};

static void box_transform(const fpv_bridge_box *b, fpv_transform *t) {
    memcpy(t->position, b->center, sizeof t->position);
    memcpy(t->rotation, b->rotation, sizeof t->rotation);
    if (b->mesh)
        t->scale[0] = t->scale[1] = t->scale[2] = 1;
    else
        memcpy(t->scale, b->half_extents, sizeof t->scale);
}

static void clear_boxes(void) {
    for (int i = 0; i < g_box_count; i++) fpv_surface_object_delete(g_boxes[i].fpv_id);
    g_box_count = 0;
}

// Creates, moves and deletes surface objects so they match this tick's
// objects. One whose shape changed (box to mesh, or a new mesh) gets a new one.
static void sync_boxes(const fpv_bridge_box *boxes, uint32_t count) {
    for (int i = 0; i < g_box_count; i++) g_boxes[i].seen = 0;
    for (uint32_t n = 0; n < count; n++) {
        fpv_bridge_box b;
        memcpy(&b, &boxes[n], sizeof b);  // the tick's body may be unaligned
        fpv_transform t;
        box_transform(&b, &t);
        int i;
        for (i = 0; i < g_box_count; i++)
            if (g_boxes[i].game_id == b.id) break;
        if (i < g_box_count && g_boxes[i].mesh != b.mesh) {
            fpv_surface_object_delete(g_boxes[i].fpv_id);
            g_boxes[i] = g_boxes[--g_box_count];
            i = g_box_count;
        }
        if (i < g_box_count) {
            fpv_surface_object_move(g_boxes[i].fpv_id, &t);
            g_boxes[i].seen = 1;
        } else if (g_box_count < MAX_BOXES) {
            fpv_mesh mesh = {0};
            mesh.material = (uint8_t)g_hello.object_material;
            if (b.mesh) {
                const object_mesh *v = find_mesh(b.id, b.mesh);
                if (!v) continue;  // not sent (the game sends it before naming it)
                mesh.positions = v->positions;
                mesh.vertex_count = v->vertex_count;
                mesh.indices = v->indices;
                mesh.triangle_count = v->triangle_count;
            } else {
                mesh.positions = g_cube_pos;
                mesh.vertex_count = 8;
                mesh.indices = g_cube_idx;
                mesh.triangle_count = 12;
            }
            uint32_t id;
            if (fpv_surface_object_create(&mesh, &t, &id) == FPV_OK) {
                g_boxes[g_box_count].game_id = b.id;
                g_boxes[g_box_count].fpv_id = id;
                g_boxes[g_box_count].mesh = b.mesh;
                g_boxes[g_box_count].seen = 1;
                g_box_count++;
            }
        }
    }
    for (int i = 0; i < g_box_count;) {
        if (g_boxes[i].seen) {
            i++;
            continue;
        }
        fpv_surface_object_delete(g_boxes[i].fpv_id);
        g_boxes[i] = g_boxes[--g_box_count];
    }
}

// --- textures -----------------------------------------------------------------------

#define TEX_COUNT FPV_BRIDGE_TEXTURE_COUNT
static wchar_t g_tex_dir[MAX_PATH];        // hello.texture_dir, with a trailing separator; empty: none
static uint32_t g_tex_written[TEX_COUNT];  // revision on disk + 1 (0 = none)
static float g_tex_u_scale[TEX_COUNT] = {1, 1, 1, 1, 1};

// FPV_BRIDGE_PAD_POW2: a power-of-two width is written one column wider, and
// every u that samples it is scaled by tex_u_scale().
static int is_pow2(uint32_t v) { return v && !(v & (v - 1)); }
static uint32_t padded_width(uint32_t w) {
    return (g_hello.options & FPV_BRIDGE_PAD_POW2) && is_pow2(w) ? w + 1 : w;
}

// hello.texture_dir, checked: absolute, its last folder named "libfpv". Its
// parent and itself are created if missing (not further up: the game's own
// folder must exist). Writes the result, with a trailing separator, into
// g_tex_dir; on refusal leaves it empty and says why.
static int texture_dir_set(const char *utf8, char *why, size_t why_size) {
    g_tex_dir[0] = 0;
    if (!utf8[0]) return 1;
    wchar_t dir[MAX_PATH];
    if (!utf8_to_wide(utf8, dir, MAX_PATH)) {
        snprintf(why, why_size, "the mod's texture folder isn't valid UTF-8");
        return 0;
    }
    for (wchar_t *c = dir; *c; c++)
        if (*c == L'/') *c = L'\\';
    size_t n = wcslen(dir);
    while (n && dir[n - 1] == L'\\') dir[--n] = 0;
    int absolute = (n >= 3 && dir[1] == L':' && dir[2] == L'\\') || (n >= 2 && dir[0] == L'\\' && dir[1] == L'\\');
    wchar_t *last = wcsrchr(dir, L'\\');
    if (!absolute || !last || _wcsicmp(last + 1, L"libfpv") != 0 || wcsstr(dir, L"\\..\\") || n + 2 >= MAX_PATH) {
        snprintf(why, why_size, "the bridge refused the mod's texture folder (an absolute path whose last folder is named libfpv)");
        LOGE("%s: %s", why, utf8);
        return 0;
    }
    *last = 0;
    CreateDirectoryW(dir, NULL);  // the parent (a game's temp folder, say)
    *last = L'\\';
    CreateDirectoryW(dir, NULL);
    DWORD attr = GetFileAttributesW(dir);
    if (attr == INVALID_FILE_ATTRIBUTES || !(attr & FILE_ATTRIBUTE_DIRECTORY) || (attr & FILE_ATTRIBUTE_REPARSE_POINT)) {
        snprintf(why, why_size, "the bridge can't create the mod's texture folder");
        LOGE("%s: %s", why, utf8);
        return 0;
    }
    _snwprintf(g_tex_dir, MAX_PATH, L"%ls\\", dir);
    g_tex_dir[MAX_PATH - 1] = 0;
    return 1;
}

static int write_texture(uint32_t id, uint32_t revision, const uint8_t *rgba, uint32_t w, uint32_t h) {
    wchar_t path[MAX_PATH + 32];
    _snwprintf(path, sizeof path / sizeof path[0], L"%lstex%u_%u.png", g_tex_dir, (unsigned)id, (unsigned)revision);
    path[sizeof path / sizeof path[0] - 1] = 0;
    uint32_t pw = padded_width(w);
    uint8_t *padded = NULL;
    if (pw != w) {
        padded = (uint8_t *)calloc((size_t)pw * h, 4);
        if (!padded) return 0;
        for (uint32_t y = 0; y < h; y++) memcpy(padded + (size_t)y * pw * 4, rgba + (size_t)y * w * 4, (size_t)w * 4);
    }
    int ok = png_write_rgba(path, padded ? padded : rgba, pw, h);
    free(padded);
    if (!ok) {
        LOGE("cannot write tex%u_%u.png into the game's texture folder", (unsigned)id, (unsigned)revision);
        return 0;
    }
    g_tex_written[id] = revision + 1;
    return 1;
}

// The u scale for texture `id` as written (1 when it was not padded).
static float tex_u_scale(uint32_t id) {
    if (id >= 1 && id <= 3) {
        fpv_texture t;
        if (fpv_texture_get(id, &t) == FPV_OK && t.width) g_tex_u_scale[id] = (float)t.width / (float)padded_width(t.width);
    }
    return id < TEX_COUNT ? g_tex_u_scale[id] : 1.0f;
}

// Texture file names never repeat, also across bridge restarts: a game may
// cache textures by file name for as long as it runs. Revisions sent to the
// game are this session's base plus libfpv's own.
static uint32_t g_tex_session;

// Deletes the tex*.png a previous run left (files the game still holds stay).
static void textures_clean(void) {
    if (!g_tex_dir[0]) return;
    wchar_t pattern[MAX_PATH + 16], path[MAX_PATH + 300];
    _snwprintf(pattern, sizeof pattern / sizeof pattern[0], L"%lstex*.png", g_tex_dir);
    pattern[sizeof pattern / sizeof pattern[0] - 1] = 0;
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        _snwprintf(path, sizeof path / sizeof path[0], L"%ls%ls", g_tex_dir, fd.cFileName);
        path[sizeof path / sizeof path[0] - 1] = 0;
        DeleteFileW(path);
    } while (FindNextFileW(h, &fd));
    FindClose(h);
}

// Writes libfpv's texture `id` (1..3) as tex<id>_<revision>.png if that
// revision is not on disk yet, and returns the revision the game uses.
static uint32_t texture_sync(uint32_t id) {
    fpv_texture t;
    if (id < 1 || id > 3 || !g_tex_dir[0] || fpv_texture_get(id, &t) != FPV_OK || !t.rgba) return 0;
    uint32_t revision = g_tex_session + t.revision;
    if (g_tex_written[id] != revision + 1) write_texture(id, revision, t.rgba, t.width, t.height);
    return revision;
}

// --- the OSD, a rect per character ---------------------------------------------------

#define GLYPH_W 12  // libfpv's OSD font: 12 x 18 glyphs, 16 to a row
#define GLYPH_H 18

typedef struct osd_layout {
    float vx, vy, vw, vh;  // the picture: 4:3 analog (or the feed's display aspect), centred
    float ox, oy, cw, ch;  // cell (0, 0) and the cell size
    int rows;
} osd_layout;

// libfpv's OsdRenderer::drawData layout for the analog grid
// (src/client/osd/osd.cpp); keep in step.
static void osd_layout_get(const fpv_frame *f, float width, float height, osd_layout *L) {
    const fpv_video_feed *vf = &f->video_feed;
    int rows = vf->osd_rows ? (int)vf->osd_rows : vf->system == FPV_VIDEO_NTSC ? 13 : FPV_OSD_ROWS;
    if (rows < 1) rows = 1;
    if (rows > FPV_OSD_ROWS) rows = FPV_OSD_ROWS;
    float aspect = vf->display_aspect > 0.5f ? vf->display_aspect : 4.0f / 3.0f;
    L->vw = width;
    L->vh = width / aspect;
    if (L->vh > height) {
        L->vh = height;
        L->vw = height * aspect;
    }
    L->vx = (width - L->vw) * 0.5f;
    L->vy = (height - L->vh) * 0.5f;
    int ntsc = rows < FPV_OSD_ROWS;
    int fitted = !ntsc && vf->system == FPV_VIDEO_NTSC;  // osdNtscLines(): analog NTSC camera
    float mx = fitted ? L->vw * 0.025f : L->vw * (9.0f / 720.0f);
    float my = fitted ? L->vh * 0.025f : ntsc ? L->vh * (-2.0f / 240.0f) : 0.0f;
    L->cw = fitted ? (L->vw - 2 * mx) / FPV_OSD_COLS : L->vw * (24.0f / 720.0f);
    L->ch = fitted ? (L->vh - 2 * my) / rows : ntsc ? L->vh * (18.0f / 240.0f) : L->vh / FPV_OSD_ROWS;
    L->ox = L->vx + mx;
    L->oy = L->vy + my;
    L->rows = rows;
}

static struct {
    int gw, gh;
    uint32_t source_revision, revision;
    int valid;
} g_glyphs;

// Rebuilds FPV_BRIDGE_TEXTURE_OSD_GLYPHS when the cell size or libfpv's font
// texture changed: each glyph nearest-scaled to gw x gh pixels.
static int glyphs_sync(int gw, int gh) {
    fpv_texture t;
    if (!g_tex_dir[0] || fpv_texture_get(FPV_TEXTURE_OSD_FONT, &t) != FPV_OK || !t.rgba) return 0;
    if (g_glyphs.valid && g_glyphs.gw == gw && g_glyphs.gh == gh && g_glyphs.source_revision == t.revision &&
        g_tex_written[FPV_BRIDGE_TEXTURE_OSD_GLYPHS])
        return 1;
    uint32_t aw = (uint32_t)gw * 16, ah = (uint32_t)gh * 16;
    uint8_t *rgba = (uint8_t *)calloc((size_t)aw * ah, 4);
    if (!rgba) return 0;
    for (uint32_t y = 0; y < ah; y++) {
        uint32_t g_row = y / (uint32_t)gh, sy = g_row * GLYPH_H + ((y % gh) * 2 + 1) * GLYPH_H / (2 * gh);
        for (uint32_t x = 0; x < aw; x++) {
            uint32_t g_col = x / (uint32_t)gw;
            uint32_t sx = g_col * GLYPH_W + ((x % gw) * 2 + 1) * GLYPH_W / (2 * gw);
            if (sx < t.width && sy < t.height) memcpy(rgba + ((size_t)y * aw + x) * 4, t.rgba + ((size_t)sy * t.width + sx) * 4, 4);
        }
    }
    static uint32_t next_revision;  // see g_tex_session
    if (next_revision < g_tex_session + 500) next_revision = g_tex_session + 500;
    uint32_t revision = next_revision++;
    int ok = write_texture(FPV_BRIDGE_TEXTURE_OSD_GLYPHS, revision, rgba, aw, ah);
    free(rgba);
    if (!ok) return 0;
    g_tex_u_scale[FPV_BRIDGE_TEXTURE_OSD_GLYPHS] = (float)aw / (float)padded_width(aw);
    g_glyphs.gw = gw;
    g_glyphs.gh = gh;
    g_glyphs.source_revision = t.revision;
    g_glyphs.revision = revision;
    g_glyphs.valid = 1;
    LOGI("OSD glyphs %dx%d, revision %u", gw, gh, revision);
    return 1;
}

// --- network ------------------------------------------------------------------------

typedef struct buffer {
    char *data;
    size_t size, cap;
} buffer;

static void buf_put(buffer *b, const void *p, size_t n) {
    if (b->size + n > b->cap) {
        size_t cap = (b->size + n) * 2;
        char *d = (char *)realloc(b->data, cap);
        if (!d) abort();
        b->data = d;
        b->cap = cap;
    }
    memcpy(b->data + b->size, p, n);
    b->size += n;
}

static int recv_all(SOCKET s, void *p, size_t n) {
    char *c = (char *)p;
    while (n) {
        int r = recv(s, c, (int)(n > 1 << 30 ? 1 << 30 : n), 0);
        if (r <= 0) return 0;
        c += r;
        n -= (size_t)r;
    }
    return 1;
}

static int send_all(SOCKET s, const void *p, size_t n) {
    const char *c = (const char *)p;
    while (n) {
        int r = send(s, c, (int)n, 0);
        if (r <= 0) return 0;
        c += r;
        n -= (size_t)r;
    }
    return 1;
}

static int send_msg(SOCKET s, uint16_t type, uint32_t seq, const void *body, size_t size) {
    fpv_bridge_header h = {FPV_BRIDGE_MAGIC, (uint32_t)size, type, 0, seq};
    return send_all(s, &h, sizeof h) && (!size || send_all(s, body, size));
}

static int send_status(SOCKET s, uint32_t seq, fpv_result r, uint32_t redirect_port, const char *message) {
    fpv_bridge_status st;
    memset(&st, 0, sizeof st);
    st.result = r;
    st.redirect_port = redirect_port;
    snprintf(st.message, sizeof st.message, "%s", message ? message : "");
    return send_msg(s, FPV_BRIDGE_STATUS, seq, &st, sizeof st);
}

static buffer g_rects, g_verts, g_cmds;  // one list being converted

static void put_list(buffer *b, uint32_t *list_count) {
    fpv_bridge_draw_list h = {(uint32_t)(g_rects.size / sizeof(fpv_bridge_rect)),
                              (uint32_t)(g_verts.size / sizeof(fpv_draw_vertex)),
                              (uint32_t)(g_cmds.size / sizeof(fpv_bridge_draw_cmd))};
    if (!h.command_count) return;
    buf_put(b, &h, sizeof h);
    if (g_rects.size) buf_put(b, g_rects.data, g_rects.size);
    if (g_verts.size) buf_put(b, g_verts.data, g_verts.size);
    buf_put(b, g_cmds.data, g_cmds.size);
    (*list_count)++;
}

static int same2(const float *a, float x, float y) { return a[0] == x && a[1] == y; }

// An ImGui PrimRect/PrimRectUV quad at indices i[0..5]: TL, TR, BR / TL, BR,
// BL, one colour. Fills `r` if so.
static int as_rect(const fpv_draw_vertex *v, const uint32_t *i, fpv_bridge_rect *r) {
    if (i[3] != i[0] || i[4] != i[2]) return 0;
    const fpv_draw_vertex *tl = &v[i[0]], *tr = &v[i[1]], *br = &v[i[2]], *bl = &v[i[5]];
    if (tl->color != tr->color || tl->color != br->color || tl->color != bl->color) return 0;
    if (!same2(tr->pos, br->pos[0], tl->pos[1]) || !same2(bl->pos, tl->pos[0], br->pos[1])) return 0;
    if (!same2(tr->uv, br->uv[0], tl->uv[1]) || !same2(bl->uv, tl->uv[0], br->uv[1])) return 0;
    memcpy(r->a, tl->pos, sizeof r->a);
    memcpy(r->b, br->pos, sizeof r->b);
    memcpy(r->uv_a, tl->uv, sizeof r->uv_a);
    memcpy(r->uv_b, br->uv, sizeof r->uv_b);
    r->color = tl->color;
    return 1;
}

// libfpv's draw lists as rects (FPV_BRIDGE_RECTS) and triangles, in libfpv's
// order: a run of rects or of triangles is one fpv_bridge_draw_cmd.
static void put_draw_data(buffer *b, const fpv_draw_data *dd, uint32_t *list_count) {
    if (!dd) return;
    int rects = (g_hello.options & FPV_BRIDGE_RECTS) != 0;
    for (uint32_t l = 0; l < dd->list_count; l++) {
        const fpv_draw_list *list = &dd->lists[l];
        g_rects.size = g_verts.size = g_cmds.size = 0;
        for (uint32_t c = 0; c < list->command_count; c++) {
            const fpv_draw_cmd *cmd = &list->commands[c];
            fpv_bridge_draw_cmd out;
            memset(&out, 0, sizeof out);
            memcpy(out.clip_rect, cmd->clip_rect, sizeof out.clip_rect);
            out.texture_id = (uint32_t)cmd->texture_id;
            const fpv_draw_vertex *v = list->vertices + cmd->vertex_offset;
            const uint32_t *idx = list->indices + cmd->index_offset;
            float us = tex_u_scale(out.texture_id);
            int run = -1;  // 0 rects, 1 triangles
            for (uint32_t i = 0; i + 3 <= cmd->index_count;) {
                fpv_bridge_rect r;
                int is_rect = rects && i + 6 <= cmd->index_count && as_rect(v, idx + i, &r);
                if (is_rect != (run == 0)) {
                    if (out.rect_count || out.vertex_count) buf_put(&g_cmds, &out, sizeof out);
                    out.rect_offset = (uint32_t)(g_rects.size / sizeof(fpv_bridge_rect));
                    out.vertex_offset = (uint32_t)(g_verts.size / sizeof(fpv_draw_vertex));
                    out.rect_count = out.vertex_count = 0;
                    run = is_rect ? 0 : 1;
                }
                if (is_rect) {
                    r.uv_a[0] *= us;
                    r.uv_b[0] *= us;
                    buf_put(&g_rects, &r, sizeof r);
                    out.rect_count++;
                    i += 6;
                } else {
                    for (int k = 0; k < 3; k++) {
                        fpv_draw_vertex t = v[idx[i + k]];
                        t.uv[0] *= us;
                        buf_put(&g_verts, &t, sizeof t);
                    }
                    out.vertex_count += 3;
                    i += 3;
                }
            }
            if (out.rect_count || out.vertex_count) buf_put(&g_cmds, &out, sizeof out);
        }
        put_list(b, list_count);
    }
}

// The OSD: with FPV_BRIDGE_OSD_GLYPHS, the analog grid as one rect per
// character on FPV_BRIDGE_TEXTURE_OSD_GLYPHS at whole pixels; otherwise (and
// for an HD canvas) libfpv's own OSD draw data.
static void put_osd(buffer *b, const fpv_frame *f, float width, float height, uint32_t *list_count) {
    int glyphs = (g_hello.options & (FPV_BRIDGE_OSD_GLYPHS | FPV_BRIDGE_RECTS)) == (FPV_BRIDGE_OSD_GLYPHS | FPV_BRIDGE_RECTS);
    if (!glyphs || f->osd_canvas_cols > FPV_OSD_COLS) {
        put_draw_data(b, fpv_osd_draw_data(f, width, height, FPV_OSD_STYLE_ANALOG), list_count);
        return;
    }
    osd_layout L;
    osd_layout_get(f, width, height, &L);
    int gw = (int)lroundf(L.cw), gh = (int)lroundf(L.ch);
    if (gw < 1 || gh < 1 || !glyphs_sync(gw, gh)) return;
    g_rects.size = g_verts.size = g_cmds.size = 0;
    fpv_bridge_draw_cmd cmd;
    memset(&cmd, 0, sizeof cmd);
    cmd.clip_rect[0] = L.vx;
    cmd.clip_rect[1] = L.vy;
    cmd.clip_rect[2] = L.vx + L.vw;
    cmd.clip_rect[3] = L.vy + L.vh;
    cmd.texture_id = FPV_BRIDGE_TEXTURE_OSD_GLYPHS;
    float us = g_tex_u_scale[FPV_BRIDGE_TEXTURE_OSD_GLYPHS];
    for (int r = 0; r < L.rows; r++) {
        for (int c = 0; c < FPV_OSD_COLS; c++) {
            uint8_t g = f->osd[r * FPV_OSD_COLS + c];
            if (g == 0 || g == ' ') continue;
            fpv_bridge_rect q;
            q.a[0] = roundf(L.ox + c * L.cw);
            q.a[1] = roundf(L.oy + r * L.ch);
            q.b[0] = q.a[0] + (float)gw;
            q.b[1] = q.a[1] + (float)gh;
            q.uv_a[0] = (float)(g % 16) / 16.0f * us;
            q.uv_a[1] = (float)(g / 16) / 16.0f;
            q.uv_b[0] = q.uv_a[0] + us / 16.0f;
            q.uv_b[1] = q.uv_a[1] + 1.0f / 16.0f;
            q.color = 0xFFFFFFFFu;
            buf_put(&g_rects, &q, sizeof q);
            cmd.rect_count++;
        }
    }
    if (cmd.rect_count) buf_put(&g_cmds, &cmd, sizeof cmd);
    put_list(b, list_count);
}

// --- the drone ------------------------------------------------------------------------

static fpv_drone *g_drone;
static void profile_break(void);  // the profile's pose continuity starts afresh
static void retime_reset(void);   // the game clock starts afresh
static double g_retime_shift;     // s: this frame's move onto the game's clock (retime_frame)
static fpv_frame g_last_frame;    // the previous tick's, for water()
static int g_have_last_frame;
static double g_first_sim_time = -1;
static int g_hold;  // ticks a placed drone still waits for its ground (hold_begin); 0: not held

// The ending after a detonation (INTEGRATION.md, Kamikaze): the player's
// choice, read at the blast, timed here with the game's frames (it stops
// while the game's menu is open). The player's own respawn or put away
// cancels it.
static struct { int active; float remaining; uint32_t then; } g_ending;

static void drone_delete(void) {
    g_ending.active = 0;
    if (!g_drone) return;
    audio_stop();
    fpv_drone_delete(g_drone);
    g_drone = NULL;
    g_hold = 0;
    g_have_last_frame = 0;
    clear_boxes();
    LOGI("drone removed");
    profile_break();
}

// --- a placed drone waits for its ground -------------------------------------------------
// libfpv casts rays around the spot as it places the drone, but raycast()
// only has the last tick's hits, and the game may send those of the new spot
// after START or RESPAWN. The simulation runs in real time meanwhile: in a
// slow frame the drone fell through the ground. So without ground under the
// spot the simulation is held until a tick brings it, or for HOLD_TICKS ticks
// (a drone placed in mid-air).
#define HOLD_TICKS 3
static float g_hold_spot[3];

static float up_of(const float v[3]);

// Whether the last hits have ground from 0.5 m above the spot to 2 m below it.
static int ground_under(const float spot[3]) {
    float units = g_hello.coords.units_per_meter > 0 ? g_hello.coords.units_per_meter : 1.0f;
    float origin[3], down[3];
    for (int i = 0; i < 3; i++) {
        float axis[3] = {0, 0, 0};
        axis[i] = 1;
        down[i] = -up_of(axis);
        origin[i] = spot[i] - down[i] * 0.5f * units;
    }
    fpv_raycast_hit hit;
    return raycast(NULL, origin, down, 2.5f * units, &hit);
}

// Before the drone is placed, so it never steps without the ground.
static void hold_begin(const float spot[3]) {
    g_hold = 0;
    if (ground_under(spot)) return;
    g_hold = HOLD_TICKS;
    memcpy(g_hold_spot, spot, sizeof g_hold_spot);
    fpv_set_paused(1);
}

// With this tick's hits in place, before the simulation goes on. `paused`:
// the game's own pause, which doesn't use up the hold.
static void hold_update(int paused) {
    if (!g_hold) return;
    int ground = ground_under(g_hold_spot);
    if (!ground && (paused || --g_hold > 0)) return;
    g_hold = 0;
    // Set again, the callback is asked for the surfaces around the drone now:
    // fpv_drone_tick doesn't ask before the drone has moved.
    fpv_world_set_raycast_callback(raycast, NULL);
    if (!ground) LOGI("no ground under the drone's spot in %d ticks: let go", HOLD_TICKS);
}

static fpv_result drone_start(const fpv_bridge_start *s) {
    drone_delete();
    hold_begin(s->position);
    fpv_drone_desc desc;
    fpv_drone_desc_defaults(&desc);
    memcpy(desc.position, s->position, sizeof desc.position);
    memcpy(desc.rotation, s->rotation, sizeof desc.rotation);
    memcpy(desc.pilot_position, s->pilot_position, sizeof desc.pilot_position);
    fpv_result r = fpv_drone_create(&desc, &g_drone);
    if (r != FPV_OK) {
        log_fpv_error("fpv_drone_create", r);
        g_drone = NULL;
        g_hold = 0;
        g_have_last_frame = 0;
        return r;
    }
    // Home is where the pilot stands.
    fpv_gps_set_home(s->pilot_position);
    g_first_sim_time = -1;
    audio_start();
    profile_break();
    LOGI("drone created at %.2f %.2f %.2f", s->position[0], s->position[1], s->position[2]);
    return FPV_OK;
}

static fpv_result drone_respawn(const fpv_bridge_start *s) {
    if (!g_drone) return FPV_ERROR_INVALID_ARGUMENT;
    g_ending.active = 0;
    fpv_drone_repair(g_drone);
    // The pilot may have moved with it: home follows the pilot.
    const float *p = s->pilot_position;
    if (p[0] != 0.0f || p[1] != 0.0f || p[2] != 0.0f) {
        fpv_drone_set_pilot_position(g_drone, p);
        fpv_gps_set_home(p);
    }
    hold_begin(s->position);
    fpv_result r = fpv_drone_reset(g_drone, s->position, s->rotation);
    if (r != FPV_OK) {
        g_hold = 0;
        log_fpv_error("fpv_drone_reset", r);
    } else {
        profile_break();
        LOGI("drone respawned at %.2f %.2f %.2f", s->position[0], s->position[1], s->position[2]);
    }
    return r;
}

// The weather's wind, never quite still with hello.wind_floor (INTEGRATION.md,
// Case study: GTA San Andreas). The horizontal axes are libfpv's world axes
// other than up.
static void apply_wind(const float wind[3]) {
    fpv_wind w;
    fpv_wind_defaults(&w);
    memcpy(w.velocity, wind, sizeof w.velocity);
    float floor_mps = g_hello.wind_floor;
    if (floor_mps > 0) {
        int up = (int)g_hello.coords.up / 2;  // fpv_axis: 0/1 X, 2/3 Y, 4/5 Z
        int a = up == 0 ? 1 : 0, c = up == 2 ? 1 : 2;
        float h = sqrtf(wind[a] * wind[a] + wind[c] * wind[c]);
        float scale = g_hello.coords.units_per_meter > 0 ? g_hello.coords.units_per_meter : 1.0f;
        float fl = floor_mps * scale;
        if (h < fl) {
            if (h > 1e-3f * scale) {
                w.velocity[a] = wind[a] / h * fl;
                w.velocity[c] = wind[c] / h * fl;
            } else {
                w.velocity[a] = fl * 0.8f;  // a light breeze
                w.velocity[c] = fl * 0.6f;
            }
        }
    }
    fpv_wind_set(&w);
}

// The bridge's own share of a frame, logged every 5 s while a drone flies.
static struct { double sum_us, max_us, drone_us; uint32_t n; ULONGLONG since; } g_tick_time;

static double now_us(void) {
    static LARGE_INTEGER f;
    LARGE_INTEGER c;
    if (!f.QuadPart) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart * 1e6 / (double)f.QuadPart;
}

// --- water ----------------------------------------------------------------------------------
// Water is no obstacle (INTEGRATION.md, Damage: water and other liquids): a
// game's raycasts often don't hit it, so the drone goes in. Under the surface
// the water holds it back (it sinks slowly, and full throttle still gets it
// out), and each prop under the surface wears away, a whole prop in about a
// second. From the previous frame's pose, before this tick's simulation.
#define WATER_DAMAGE_PER_S 1.0f  // on each prop under the surface
#define WATER_DRAG 6.0f          // 1/s

static void quat_rotate(const float q[4], const float v[3], float out[3]) {
    // v + 2w (u x v) + 2 u x (u x v), q = {x, y, z, w}
    float t[3] = {2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0])};
    out[0] = v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1];
    out[1] = v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2];
    out[2] = v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0];
}

// Height along the game's up axis (hello.coords.up), signed.
static float up_of(const float v[3]) {
    int a = (int)g_hello.coords.up;
    float x = v[a / 2];
    return a % 2 ? -x : x;
}

static void water(float level, float dt) {
    const fpv_frame *f = &g_last_frame;
    if (!g_have_last_frame || dt <= 0) return;
    float height = up_of(f->position);
    if (height < level) {
        float k = -(1.0f - expf(-WATER_DRAG * dt));
        float dv[3] = {f->velocity[0] * k, f->velocity[1] * k, f->velocity[2] * k};
        fpv_drone_push(g_drone, dv, 0);
    }
    for (int i = 0; i < 4; i++) {
        float w[3];
        quat_rotate(f->rotation, f->motors[i].position, w);
        if (height + up_of(w) < level) fpv_drone_damage_props(g_drone, i, WATER_DAMAGE_PER_S * dt);
    }
}

// --- profile --------------------------------------------------------------------------------
// One CSV row per tick while a drone flies (see the top of this file). The
// columns, in the order of the header:
//   t_ms      bridge clock (QPC) since the profile started, at the tick's arrival
//   arr_ms    since the previous tick's arrival: the game's frame interval as seen here
//   game_ms   fpv_bridge_tick.dt, the game's own frame time
//   host_us   the bridge's whole handling of the tick; drone_us: fpv_drone_tick alone
//   sim_t     fpv_frame.sim_time (the newest simulation step); sim_ms: its advance since the last tick
//   lag_ms    how stale that newest step is, against the freshest it was in the last 2 s
//   step_m    how far the drawn pose moved since the last tick; exp_m: the speed times arr_ms
//   judder    step_m / exp_m (1 = smooth; 0 = a held pose; 2 = a jump), empty when slow
//   speed     m/s; view: fpv_view; flags: 1 paused, 2 overlay open, 4 armed
//   thr, roll the radio's throttle and roll as Betaflight sees them (-1..1)
//   retime_ms how far the pose was moved in time onto the game's clock (see "retime")
//   jud_g     step_m against the speed times game_ms: smoothness on the game's own clock
//   rot_jud   the drawn rotation's turn against the angular velocity times game_ms
#define PROFILE_FILE L"libfpv-bridge-profile.csv"
#define PROFILE_FLAG L"libfpv-bridge-profile.on"
#define PROFILE_WINDOW 512  // ticks of wall - sim_time kept for lag_ms

static struct {
    int forced;          // --profile or LIBFPV_BRIDGE_PROFILE
    FILE *f;
    ULONGLONG checked_ms, flushed_ms;
    double t0_us, last_us;
    int have_last;
    float last_pos[3];
    float last_vel[3];
    float last_rot[4];
    float last_angvel[3];
    double last_sim;
    double off_t[PROFILE_WINDOW], off_v[PROFILE_WINDOW];
    unsigned off_n, off_i;
} g_prof;

static int data_file_present(const wchar_t *name) {
    wchar_t path[MAX_PATH];
    data_path(name, path, MAX_PATH);
    return GetFileAttributesW(path) != INVALID_FILE_ATTRIBUTES;
}

// Opens or closes the CSV as asked (the flag file is looked for every second).
static void profile_update(double now_us_) {
    ULONGLONG now = GetTickCount64();
    if (now - g_prof.checked_ms >= 1000) {
        g_prof.checked_ms = now;
        int want = g_prof.forced || data_file_present(PROFILE_FLAG);
        if (want && !g_prof.f) {
            wchar_t path[MAX_PATH];
            data_path(PROFILE_FILE, path, MAX_PATH);
            g_prof.f = _wfopen(path, L"w");
            if (g_prof.f) {
                setvbuf(g_prof.f, NULL, _IOFBF, 1 << 16);
                fprintf(g_prof.f, "t_ms,arr_ms,game_ms,host_us,drone_us,sim_t,sim_ms,lag_ms,step_m,exp_m,judder,speed,view,flags,thr,roll,"
                               "retime_ms,jud_g,rot_jud\n");
                fflush(g_prof.f);
                g_prof.t0_us = now_us_;
                g_prof.have_last = 0;
                g_prof.off_n = g_prof.off_i = 0;
                LOGI("profile: writing libfpv-bridge-profile.csv");
            } else {
                LOGW("profile: can't write libfpv-bridge-profile.csv");
                g_prof.forced = 0;
            }
        } else if (!want && g_prof.f) {
            fclose(g_prof.f);
            g_prof.f = NULL;
            LOGI("profile: stopped");
        }
    }
    if (g_prof.f && now - g_prof.flushed_ms >= 250) {
        g_prof.flushed_ms = now;
        fflush(g_prof.f);
    }
}

// The pose's continuity starts afresh (a new drone, a respawn, a pause).
static void profile_break(void) {
    retime_reset();
    g_prof.have_last = 0;
    g_prof.off_n = g_prof.off_i = 0;
}

static void profile_tick(double arrive_us, const fpv_bridge_tick *tick, const fpv_bridge_frame *reply, double host_us,
                         double drone_us) {
    if (!g_prof.f) return;
    const fpv_frame *f = &reply->frame;
    int flying = (reply->flags & FPV_BRIDGE_FRAME_FLYING) != 0;
    if (!flying) {
        profile_break();
        return;
    }
    int paused = (tick->flags & FPV_BRIDGE_TICK_PAUSED) || (f->flags & FPV_DRONE_PAUSED);
    double t_ms = (arrive_us - g_prof.t0_us) / 1000.0;
    double arr_ms = g_prof.have_last ? (arrive_us - g_prof.last_us) / 1000.0 : 0;
    double wall_s = arrive_us / 1e6;
    // wall - sim_time over the last 2 s: its minimum is the freshest the snapshot was
    double off = wall_s - f->sim_time;
    if (paused) profile_break();
    g_prof.off_t[g_prof.off_i] = wall_s;
    g_prof.off_v[g_prof.off_i] = off;
    g_prof.off_i = (g_prof.off_i + 1) % PROFILE_WINDOW;
    if (g_prof.off_n < PROFILE_WINDOW) g_prof.off_n++;
    double mn = off;
    for (unsigned i = 0; i < g_prof.off_n; i++)
        if (wall_s - g_prof.off_t[i] <= 2.0 && g_prof.off_v[i] < mn) mn = g_prof.off_v[i];
    double lag_ms = (off - mn) * 1000.0;
    double speed = sqrt(dot3(f->velocity, f->velocity));
    char jud[32] = "", step[32] = "", exp_[32] = "", sim_ms[32] = "", jud_g[32] = "", rot_jud[32] = "";
    if (g_prof.have_last && !paused) {
        float d[3] = {f->position[0] - g_prof.last_pos[0], f->position[1] - g_prof.last_pos[1],
                      f->position[2] - g_prof.last_pos[2]};
        float v[3] = {(f->velocity[0] + g_prof.last_vel[0]) * 0.5f, (f->velocity[1] + g_prof.last_vel[1]) * 0.5f,
                      (f->velocity[2] + g_prof.last_vel[2]) * 0.5f};
        double s = sqrt(dot3(d, d));
        double e = sqrt(dot3(v, v)) * arr_ms / 1000.0;
        snprintf(step, sizeof step, "%.4f", s);
        snprintf(exp_, sizeof exp_, "%.4f", e);
        if (speed > 2.0 && e > 1e-4) snprintf(jud, sizeof jud, "%.3f", s / e);
        snprintf(sim_ms, sizeof sim_ms, "%.2f", (f->sim_time - g_prof.last_sim) * 1000.0);
        double eg = sqrt(dot3(v, v)) * tick->dt;
        if (speed > 2.0 && eg > 1e-4) snprintf(jud_g, sizeof jud_g, "%.3f", s / eg);
        float w[3] = {(f->angular_velocity[0] + g_prof.last_angvel[0]) * 0.5f,
                      (f->angular_velocity[1] + g_prof.last_angvel[1]) * 0.5f,
                      (f->angular_velocity[2] + g_prof.last_angvel[2]) * 0.5f};
        double wr = sqrt(dot3(w, w));
        double c = fabs((double)f->rotation[0] * g_prof.last_rot[0] + (double)f->rotation[1] * g_prof.last_rot[1] +
                        (double)f->rotation[2] * g_prof.last_rot[2] + (double)f->rotation[3] * g_prof.last_rot[3]);
        double ang = 2.0 * acos(c > 1.0 ? 1.0 : c);
        if (wr > 1.0 && tick->dt > 0) snprintf(rot_jud, sizeof rot_jud, "%.3f", ang / (wr * tick->dt));
    }
    unsigned flags = (paused ? 1u : 0u) | ((reply->flags & FPV_BRIDGE_FRAME_OVERLAY_OPEN) ? 2u : 0u) |
                     ((f->flags & FPV_DRONE_ARMED) ? 4u : 0u);
    fprintf(g_prof.f, "%.3f,%.3f,%.3f,%.0f,%.0f,%.4f,%s,%.3f,%s,%s,%s,%.2f,%u,%u,%.3f,%.3f,%.3f,%s,%s\n", t_ms, arr_ms,
            tick->dt * 1000.0, host_us, drone_us, f->sim_time, sim_ms, lag_ms, step, exp_, jud, speed, tick->view, flags,
            f->channels[2], f->channels[0], g_retime_shift * 1000.0, jud_g, rot_jud);
    memcpy(g_prof.last_rot, f->rotation, sizeof g_prof.last_rot);
    memcpy(g_prof.last_angvel, f->angular_velocity, sizeof g_prof.last_angvel);
    memcpy(g_prof.last_pos, f->position, sizeof g_prof.last_pos);
    memcpy(g_prof.last_vel, f->velocity, sizeof g_prof.last_vel);
    g_prof.last_sim = f->sim_time;
    g_prof.last_us = arrive_us;
    g_prof.have_last = 1;
}

// --- retime: the pose on the game's clock -------------------------------------------------
// libfpv picks the pose for the wall time of fpv_drone_tick, but the game
// shows it on its own frame clock (fpv_bridge_tick.dt). When the tick comes
// after more or less of the game's frame work, the two disagree by a few ms
// each frame: measured in one game, against its dt the pose moved 0.8x one
// frame and 1.2x the next (17 % of frames off by >15 %), a micro-stutter of
// the whole picture. So the bridge keeps a game clock (the sum of dt), locked
// slowly to wall time, and moves the frame from the wall time to that clock
// with its own velocity and angular velocity (a few ms, at most RETIME_MAX).
// libfpv-bridge-retime.off in the data folder turns it off, to compare.
#define RETIME_MAX 0.008  // s: the most the pose is moved in time
#define RETIME_LOCK 0.02  // per frame: how fast the game clock follows wall time

static struct {
    int off;
    ULONGLONG checked_ms;
    int valid;
    double game;    // the game's clock, s
    double offset;  // wall - game, smoothed
} g_retime;

static void retime_reset(void) {
    g_retime.valid = 0;
    g_retime_shift = 0;
}

static void quat_mul(const float a[4], const float b[4], float out[4]) {
    float r[4] = {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
                  a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                  a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
                  a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
    memcpy(out, r, sizeof r);
}

// The world turn by angular velocity w (rad/s, world axes) over t seconds.
static void quat_from_angvel(const float w[3], double t, float q[4]) {
    double a = sqrt((double)dot3(w, w));
    double h = a * t * 0.5;
    double s = a > 1e-9 ? sin(h) / a : t * 0.5;
    q[0] = (float)(w[0] * s);
    q[1] = (float)(w[1] * s);
    q[2] = (float)(w[2] * s);
    q[3] = (float)cos(h);
}

static void retime_camera(fpv_camera *c, const float pivot[3], const float dp[3], const float dq[4], int turn) {
    if (turn) {
        float r[3] = {c->position[0] - pivot[0], c->position[1] - pivot[1], c->position[2] - pivot[2]}, rr[3];
        quat_rotate(dq, r, rr);
        for (int i = 0; i < 3; i++) c->position[i] = pivot[i] + rr[i] + dp[i];
        float v[3];
        quat_rotate(dq, c->forward, v);
        memcpy(c->forward, v, sizeof v);
        quat_rotate(dq, c->up, v);
        memcpy(c->up, v, sizeof v);
        quat_rotate(dq, c->right, v);
        memcpy(c->right, v, sizeof v);
        quat_mul(dq, c->rotation, c->rotation);
    } else {
        for (int i = 0; i < 3; i++) c->position[i] += dp[i];
    }
}

// wall: the wall time fpv_drone_tick ran at (s). Moves `f` to the game's clock.
static void retime_frame(fpv_frame *f, double wall, float game_dt, int paused) {
    ULONGLONG now = GetTickCount64();
    if (now - g_retime.checked_ms >= 1000) {
        g_retime.checked_ms = now;
        int off = data_file_present(L"libfpv-bridge-retime.off");
        if (off != g_retime.off) LOGI("retime: %s", off ? "off (libfpv-bridge-retime.off)" : "on");
        g_retime.off = off;
    }
    g_retime_shift = 0;
    if (g_retime.off || paused || game_dt <= 0) {
        retime_reset();
        return;
    }
    if (!g_retime.valid) {
        g_retime.valid = 1;
        g_retime.game = wall;
        g_retime.offset = 0;
        return;
    }
    g_retime.game += game_dt;
    double e = wall - g_retime.game;
    if (fabs(e - g_retime.offset) > 0.05) {  // a hitch or a clamped dt: start the clock again here
        g_retime.game = wall - g_retime.offset;
        return;
    }
    g_retime.offset += (e - g_retime.offset) * RETIME_LOCK;
    double t = g_retime.game + g_retime.offset - wall;
    if (t > RETIME_MAX) t = RETIME_MAX;
    if (t < -RETIME_MAX) t = -RETIME_MAX;
    g_retime_shift = t;
    float dp[3] = {(float)(f->velocity[0] * t), (float)(f->velocity[1] * t), (float)(f->velocity[2] * t)};
    float dq[4];
    quat_from_angvel(f->angular_velocity, t, dq);
    float pivot[3];
    memcpy(pivot, f->position, sizeof pivot);
    for (int i = 0; i < 3; i++) f->position[i] += dp[i];
    quat_mul(dq, f->rotation, f->rotation);
    retime_camera(&f->camera, pivot, dp, dq, 1);
    retime_camera(&f->chase_camera, pivot, dp, dq, 0);
    if (f->cargo_flags)
        for (int i = 0; i < 3; i++) f->cargo_position[i] += (float)(f->cargo_velocity[i] * t);
}

// --- a tick ---------------------------------------------------------------------------------

static int handle_tick(SOCKET s, uint32_t seq, const char *body, uint32_t size, buffer *out) {
    if (size < sizeof(fpv_bridge_tick)) return 0;
    double t0 = now_us();
    profile_update(t0);
    fpv_bridge_tick tick;
    memcpy(&tick, body, sizeof tick);
    size_t need = sizeof tick + (size_t)tick.hit_count * sizeof(fpv_bridge_ray_hit) + (size_t)tick.box_count * sizeof(fpv_bridge_box);
    if (tick.hit_count > 1000000 || tick.box_count > 1000000 || size < need) return 0;
    g_hit_count = tick.hit_count < MAX_HITS ? tick.hit_count : MAX_HITS;
    memcpy(g_hits, body + sizeof tick, g_hit_count * sizeof(fpv_bridge_ray_hit));
    const fpv_bridge_box *boxes = (const fpv_bridge_box *)(body + sizeof tick + (size_t)tick.hit_count * sizeof(fpv_bridge_ray_hit));

    int paused = (tick.flags & FPV_BRIDGE_TICK_PAUSED) != 0;
    hold_update(paused);
    fpv_set_paused(paused || g_hold);
    input_poll();
    controls_poll();
    fpv_overlay_set_display(tick.display_width, tick.display_height, 1.0f);
    if (tick.mouse_wheel[0] != 0.0f || tick.mouse_wheel[1] != 0.0f) fpv_overlay_mouse_wheel(tick.mouse_wheel[0], tick.mouse_wheel[1]);
    fpv_set_view((fpv_view)tick.view);
    if (tick.flags & FPV_BRIDGE_TICK_OPEN_OVERLAY) fpv_overlay_set_open(1);
    apply_wind(tick.wind);
    if (tick.flags & FPV_BRIDGE_TICK_LISTENER)
        fpv_audio_set_listener(tick.listener_position, tick.listener_rotation);
    else
        fpv_audio_set_listener(NULL, NULL);

    fpv_bridge_frame reply;
    memset(&reply, 0, sizeof reply);
    reply.frame.struct_size = sizeof reply.frame;
    out->size = 0;
    buf_put(out, &reply, sizeof reply);  // filled in at the end
    uint32_t lists = 0;
    double drone_us = 0;
    if (g_drone) {
        if (g_box_count || tick.box_count) sync_boxes(boxes, tick.box_count);
        // It waits for the simulation thread (~0.6 ms measured): only on a move.
        static float last_pilot[3] = {1e30f, 0, 0};
        if (tick.flags & FPV_BRIDGE_TICK_PILOT) {
            float d[3] = {tick.pilot_position[0] - last_pilot[0], tick.pilot_position[1] - last_pilot[1],
                          tick.pilot_position[2] - last_pilot[2]};
            float units = g_hello.coords.units_per_meter > 0 ? g_hello.coords.units_per_meter : 1.0f;
            if (dot3(d, d) > 0.01f * units * units) {
                fpv_drone_set_pilot_position(g_drone, tick.pilot_position);
                memcpy(last_pilot, tick.pilot_position, sizeof last_pilot);
            }
        }
        if (tick.flags & FPV_BRIDGE_TICK_WATER) water(tick.water_level, tick.dt);
        if (tick.flags & FPV_BRIDGE_TICK_TEST_CHANNELS) fpv_input_set_channels(tick.test_channels, 10);
        if ((tick.flags & FPV_BRIDGE_TICK_TEST_DETONATE) && g_kamikaze) {
            int installed = fpv_kamikaze_is_installed();
            if (!installed) fpv_kamikaze_set_installed(1);
            fpv_result r = fpv_kamikaze_detonate(g_drone, 1);
            if (!installed) fpv_kamikaze_set_installed(0);
            LOGI("test detonation: %s", fpv_result_string(r));
        }
        double td = now_us();
        reply.result = fpv_drone_tick(g_drone, tick.dt, &reply.frame);
        if (reply.result == FPV_OK)
            retime_frame(&reply.frame, td / 1e6, tick.dt,
                         (tick.flags & FPV_BRIDGE_TICK_PAUSED) || (reply.frame.flags & FPV_DRONE_PAUSED));
        g_last_frame = reply.frame;
        g_have_last_frame = reply.result == FPV_OK;
        drone_us = now_us() - td;
        g_tick_time.drone_us += drone_us;
        if (g_kamikaze) {
            fpv_detonation d;
            memset(&d, 0, sizeof d);
            d.struct_size = sizeof d;
            while (fpv_kamikaze_next_detonation(&d)) {
                g_events |= FPV_BRIDGE_EVENT_DETONATION;
                memcpy(reply.detonation, d.position, sizeof reply.detonation);
                fpv_wind_add_blast(d.position, 4.0f);
                fpv_kamikaze_config c;
                fpv_kamikaze_config_defaults(&c);
                fpv_kamikaze_get_config(&c);
                g_ending.active = 1;
                g_ending.remaining = c.ending_duration;
                g_ending.then = c.ending_then;
                LOGI("detonation (cause %d) at %.1f %.1f %.1f, object %u; ending: %.1f s, then %u", (int)d.cause,
                     d.position[0], d.position[1], d.position[2], d.object_id, c.ending_duration, c.ending_then);
            }
            if (g_ending.active && !(tick.flags & FPV_BRIDGE_TICK_PAUSED)) {
                g_ending.remaining -= tick.dt;
                if (g_ending.remaining <= 0 && g_ending.then != FPV_KAMIKAZE_THEN_NOTHING) {
                    g_events |= g_ending.then == FPV_KAMIKAZE_THEN_RECALL ? FPV_BRIDGE_EVENT_ENDING_RECALL
                                                                          : FPV_BRIDGE_EVENT_ENDING_RESPAWN;
                    g_ending.active = 0;
                }
            }
        }
        // The first frames after fpv_drone_create can still show the origin.
        if (reply.result == FPV_OK) {
            if (g_first_sim_time < 0) g_first_sim_time = reply.frame.sim_time;
            if (reply.frame.sim_time - g_first_sim_time >= 0.05) reply.flags |= FPV_BRIDGE_FRAME_FLYING;
        }
        // The OSD belongs to the goggles only, not to the other views.
        if ((reply.flags & FPV_BRIDGE_FRAME_FLYING) && tick.view == FPV_VIEW_FPV && !(tick.flags & FPV_BRIDGE_TICK_OSD_IN_FEED))
            put_osd(out, &reply.frame, tick.display_width, tick.display_height, &lists);
    }
    if (tick.flags & FPV_BRIDGE_TICK_DRAW_OVERLAY) {
        const fpv_draw_data *dd = fpv_overlay_render(tick.dt);
        put_draw_data(out, dd, &lists);
    }
    ULONGLONG now = GetTickCount64();
    if (fpv_overlay_is_open()) {
        reply.flags |= FPV_BRIDGE_FRAME_OVERLAY_OPEN;
        g_overlay_open_ms = now;
    }
    if (fpv_overlay_wants_input()) reply.flags |= FPV_BRIDGE_FRAME_OVERLAY_WANTS_INPUT;
    if (g_escape_down && now - g_overlay_open_ms < 300) {
        reply.flags |= FPV_BRIDGE_FRAME_ESCAPE_HELD;
        g_overlay_open_ms = now;  // until it is released
    }
    reply.events = g_events;
    reply.keys_pressed = g_keys_pressed;
    reply.controls_pressed = g_controls_pressed;
    reply.actions_pressed = g_actions_pressed;
    g_events = g_keys_pressed = g_controls_pressed = g_actions_pressed = 0;
    // The OSD font always: a game's video feed may draw the OSD with it too.
    reply.texture_revision[FPV_TEXTURE_OSD_FONT] = texture_sync(FPV_TEXTURE_OSD_FONT);
    if (lists) {
        reply.texture_revision[FPV_TEXTURE_OVERLAY_FONT] = texture_sync(FPV_TEXTURE_OVERLAY_FONT);
        reply.texture_revision[FPV_TEXTURE_OSD_FONT_HD] = texture_sync(FPV_TEXTURE_OSD_FONT_HD);
        reply.texture_revision[FPV_BRIDGE_TEXTURE_OSD_GLYPHS] = g_glyphs.valid ? g_glyphs.revision : 0;
    }
    reply.draw_list_count = lists;
    memcpy(out->data, &reply, sizeof reply);
    if (g_drone) {
        double us = now_us() - t0;
        profile_tick(t0, &tick, &reply, us, drone_us);
        g_tick_time.sum_us += us;
        if (us > g_tick_time.max_us) g_tick_time.max_us = us;
        if (++g_tick_time.n >= 2 && now - g_tick_time.since > 5000) {
            if (g_tick_time.since)
                LOGI("bridge tick %.0f us average (fpv_drone_tick %.0f), %.0f us max over %u frames, %u bytes",
                     g_tick_time.sum_us / g_tick_time.n, g_tick_time.drone_us / g_tick_time.n, g_tick_time.max_us,
                     g_tick_time.n, (unsigned)out->size);
            memset(&g_tick_time, 0, sizeof g_tick_time);
            g_tick_time.since = now;
        }
    }
    return send_msg(s, FPV_BRIDGE_FRAME, seq, out->data, out->size);
}

// --- other versions: the runtime's bridges --------------------------------------------------

#define RELEASES_URL "https://github.com/hammerill/libfpv/releases"

static int valid_version(const char *v) {
    int dots = 0, digits = 0;
    for (const char *c = v; *c; c++) {
        if (*c >= '0' && *c <= '9') {
            if (++digits > 4) return 0;
        } else if (*c == '.' && digits) {
            dots++;
            digits = 0;
        } else {
            return 0;
        }
    }
    return dots == 2 && digits;
}

// The libfpv runtime's folder for `version` (a checked X.Y.Z):
// %LOCALAPPDATA%\Programs\libfpv\<version>\ (docs/DECISIONS.md, D42).
static int runtime_version_dir(const char *version, wchar_t *out, size_t cap) {
    PWSTR base = NULL;
    wchar_t root[MAX_PATH] = L"";
    if (SUCCEEDED(SHGetKnownFolderPath(&FOLDERID_UserProgramFiles, 0, NULL, &base)) && base) {
        _snwprintf(root, MAX_PATH, L"%ls", base);
        root[MAX_PATH - 1] = 0;
    }
    CoTaskMemFree(base);
    if (!root[0]) {
        const wchar_t *local = _wgetenv(L"LOCALAPPDATA");
        if (!local) return 0;
        _snwprintf(root, MAX_PATH, L"%ls\\Programs", local);
        root[MAX_PATH - 1] = 0;
    }
    wchar_t v[32];
    if (!utf8_to_wide(version, v, 32)) return 0;
    _snwprintf(out, cap, L"%ls\\libfpv\\%ls\\", root, v);
    out[cap - 1] = 0;
    return 1;
}

// Starts `exe` on a free loopback port and waits until it listens. Returns
// the port, or 0 with `why`.
static uint32_t start_bridge(const wchar_t *exe, const wchar_t *dir, char *why, size_t why_size) {
    SOCKET probe = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    int len = sizeof a;
    if (probe == INVALID_SOCKET || bind(probe, (struct sockaddr *)&a, sizeof a) != 0 ||
        getsockname(probe, (struct sockaddr *)&a, &len) != 0) {
        if (probe != INVALID_SOCKET) closesocket(probe);
        snprintf(why, why_size, "no free port for the bridge");
        return 0;
    }
    uint32_t port = ntohs(a.sin_port);
    closesocket(probe);

    // The child gets only this event: it sets it once it listens.
    SECURITY_ATTRIBUTES sa = {sizeof sa, NULL, TRUE};
    HANDLE ready = CreateEventW(&sa, TRUE, FALSE, NULL);
    SIZE_T attr_size = 0;
    InitializeProcThreadAttributeList(NULL, 1, 0, &attr_size);
    LPPROC_THREAD_ATTRIBUTE_LIST attrs = (LPPROC_THREAD_ATTRIBUTE_LIST)malloc(attr_size);
    if (!ready || !attrs || !InitializeProcThreadAttributeList(attrs, 1, 0, &attr_size) ||
        !UpdateProcThreadAttribute(attrs, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, &ready, sizeof ready, NULL, NULL)) {
        if (ready) CloseHandle(ready);
        free(attrs);
        snprintf(why, why_size, "can't start the bridge (error %lu)", GetLastError());
        return 0;
    }
    wchar_t cmd[MAX_PATH + 128];
    _snwprintf(cmd, sizeof cmd / sizeof cmd[0], L"\"%ls\" --port %u --once --ready-event %llu", exe, port,
               (unsigned long long)(uintptr_t)ready);
    cmd[sizeof cmd / sizeof cmd[0] - 1] = 0;
    STARTUPINFOEXW si;
    memset(&si, 0, sizeof si);
    si.StartupInfo.cb = sizeof si;
    si.lpAttributeList = attrs;
    PROCESS_INFORMATION pi;
    BOOL ok = CreateProcessW(exe, cmd, NULL, NULL, TRUE, CREATE_NO_WINDOW | EXTENDED_STARTUPINFO_PRESENT, NULL, dir,
                             &si.StartupInfo, &pi);
    DWORD err = GetLastError();
    DeleteProcThreadAttributeList(attrs);
    free(attrs);
    if (!ok) {
        CloseHandle(ready);
        snprintf(why, why_size, "can't start the bridge (error %lu)", err);
        return 0;
    }
    HANDLE wait[2] = {ready, pi.hProcess};
    DWORD w = WaitForMultipleObjects(2, wait, FALSE, 20000);
    CloseHandle(ready);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    if (w == WAIT_OBJECT_0) return port;
    snprintf(why, why_size, w == WAIT_OBJECT_0 + 1 ? "the bridge exited at start (its log is in libfpv's data folder)"
                                                   : "the bridge didn't start in time");
    return 0;
}

// A hello for another libfpv version: start that version's bridge and send
// the game there, or tell the player what to install.
static int redirect(SOCKET s, uint32_t seq, const char *version) {
    char why[256];
    if (!valid_version(version)) return send_status(s, seq, FPV_ERROR_INVALID_ARGUMENT, 0, "not a libfpv version");
    if (g_once) {
        // started for a game of our own version: never pass a game on twice
        snprintf(why, sizeof why, "the runtime's bridge for libfpv %s is libfpv %s's: reinstall the libfpv runtime",
                 version, LIBFPV_VERSION_STRING);
        LOGE("%s", why);
        return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, why);
    }
#if defined(LIBFPV_DEV_RUNTIME)
    snprintf(why, sizeof why, "this is a development bridge of libfpv %s; the mod is built for %s",
             LIBFPV_VERSION_STRING, version);
    LOGE("%s", why);
    return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, why);
#else
    wchar_t dir[MAX_PATH], exe[MAX_PATH + 32];
    if (!runtime_version_dir(version, dir, MAX_PATH)) return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, "no runtime folder");
    _snwprintf(exe, sizeof exe / sizeof exe[0], L"%lslibfpv-bridge.exe", dir);
    exe[sizeof exe / sizeof exe[0] - 1] = 0;
    if (GetFileAttributesW(exe) == INVALID_FILE_ATTRIBUTES) {
        snprintf(why, sizeof why, "this mod needs the libfpv runtime %s or newer: install it from %s", version, RELEASES_URL);
        LOGW("a game asked for libfpv %s, which isn't installed with a bridge", version);
        return send_status(s, seq, FPV_ERROR_NOT_FOUND, 0, why);
    }
    uint32_t port = start_bridge(exe, dir, why, sizeof why);
    if (!port) {
        LOGE("libfpv %s: %s", version, why);
        return send_status(s, seq, FPV_ERROR_IO, 0, why);
    }
    LOGI("a game for libfpv %s: its bridge listens on 127.0.0.1:%u", version, port);
    snprintf(why, sizeof why, "libfpv %s's bridge", version);
    return send_status(s, seq, FPV_OK, port, why);
#endif
}

// --- the session ----------------------------------------------------------------------------

static void cstr(char *s, size_t n) { s[n - 1] = 0; }

static int g_profile_at_start;  // asked for before the first session: the server logs its timing

// Checks the game's hello and starts libfpv for it. On failure, `why` is for the player.
static fpv_result session_start(const char *body, uint32_t size, char *why, size_t why_size) {
    const fpv_bridge_hello *h = (const fpv_bridge_hello *)body;
    const uint32_t mine[FPV_BRIDGE_SIZE_COUNT] = {
        sizeof(fpv_bridge_hello), sizeof(fpv_bridge_tick), sizeof(fpv_bridge_frame), sizeof(fpv_frame),
        sizeof(fpv_bridge_box), sizeof(fpv_bridge_ray_hit), sizeof(fpv_bridge_rect), sizeof(fpv_bridge_draw_cmd)};
    uint32_t theirs[FPV_BRIDGE_SIZE_COUNT];
    memcpy(theirs, h->sizes, sizeof theirs);
    if (size != sizeof(fpv_bridge_hello) || memcmp(theirs, mine, sizeof mine) != 0) {
        snprintf(why, why_size, "the mod's libfpv %s types don't match this bridge's (another build of libfpv?)",
                 LIBFPV_VERSION_STRING);
        LOGE("%s: sizes %u/%u %u/%u %u/%u %u/%u (theirs/mine...)", why, theirs[0], mine[0], theirs[1], mine[1],
             theirs[2], mine[2], theirs[3], mine[3]);
        return FPV_ERROR_INVALID_ARGUMENT;
    }
    memcpy(&g_hello, body, sizeof g_hello);
    fpv_bridge_hello *g = &g_hello;
    cstr(g->host_title, sizeof g->host_title);
    cstr(g->host_name, sizeof g->host_name);
    cstr(g->host_build, sizeof g->host_build);
    cstr(g->host_url, sizeof g->host_url);
    cstr(g->texture_dir, sizeof g->texture_dir);
    if (g->material_count > FPV_BRIDGE_MAX_MATERIALS) g->material_count = FPV_BRIDGE_MAX_MATERIALS;
    if (g->control_count > FPV_BRIDGE_MAX_CONTROLS) g->control_count = FPV_BRIDGE_MAX_CONTROLS;
    if (g->action_count > FPV_BRIDGE_MAX_ACTIONS) g->action_count = FPV_BRIDGE_MAX_ACTIONS;
    if (g->key_count > FPV_BRIDGE_MAX_KEYS) g->key_count = FPV_BRIDGE_MAX_KEYS;
    for (uint32_t i = 0; i < FPV_BRIDGE_MAX_CONTROLS; i++) {
        cstr(g->controls[i].name, sizeof g->controls[i].name);
        cstr(g->controls[i].label, sizeof g->controls[i].label);
    }
    for (uint32_t i = 0; i < FPV_BRIDGE_MAX_ACTIONS; i++) cstr(g->actions[i], sizeof g->actions[i]);
    if (g->object_material > 255) g->object_material = 0;
    if (g->coords.up > FPV_AXIS_NEG_Z) g->coords.up = FPV_AXIS_POS_Y;

    if (!texture_dir_set(g->texture_dir, why, why_size)) return FPV_ERROR_INVALID_ARGUMENT;

    const uint32_t passed = FPV_INIT_NO_LENS_DISTORTION | FPV_INIT_VIDEO_FEED | FPV_INIT_KAMIKAZE | FPV_INIT_KAMIKAZE_PROMOTE;
    char data_dir[MAX_PATH * 3];
    if (!WideCharToMultiByte(CP_UTF8, 0, g_data_dir_w, -1, data_dir, sizeof data_dir, NULL, NULL)) data_dir[0] = 0;
    fpv_global_config cfg;
    fpv_global_config_defaults(&cfg);
    cfg.data_dir = data_dir;
    cfg.coords = g->coords;
    cfg.log = fpv_log_cb;
    cfg.log_level = FPV_LOG_INFO;
    cfg.flags = g->init_flags & passed;
    cfg.host_title = g->host_title;
    cfg.host_name = g->host_name;
    cfg.host_build = g->host_build;
    cfg.host_url = g->host_url;
    if (g_profile_at_start) SetEnvironmentVariableW(L"LIBFPV_PROFILE", L"1");
    fpv_result r = fpv_global_init(&cfg);
    if (r != FPV_OK) {
        log_fpv_error("fpv_global_init", r);
        snprintf(why, why_size, "%s", fpv_last_error());
        return r;
    }
    g_session = 1;
    g_kamikaze = (cfg.flags & FPV_INIT_KAMIKAZE) != 0;
    fpv_world_set_raycast_callback(raycast, NULL);
    fpv_audio_set_impact_sound((g->options & FPV_BRIDGE_IMPACT_SOUND) ? 1 : 0);
    for (uint32_t i = 0; i < g->material_count; i++)
        if (g->materials[i].id <= 255) fpv_material_set((uint8_t)g->materials[i].id, &g->materials[i].material);
    controls_init();
    if (g_kamikaze && g->kamikaze_view_mask && g->kamikaze_then_mask)
        fpv_kamikaze_set_ending_support(g->kamikaze_view_mask, g->kamikaze_then_mask, g->kamikaze_default_view,
                                        g->kamikaze_default_then);
    g_tex_session = (uint32_t)(time(NULL) % 1000000) * 1000 + 1;
    textures_clean();
    memset(g_tex_written, 0, sizeof g_tex_written);
    g_glyphs.valid = 0;
    memset(g_key_state, -1, sizeof g_key_state);
    g_keys_pressed = g_controls_pressed = g_actions_pressed = g_events = 0;
    LOGI("game: %s (%s, %s), pid %lu%s, textures %s", g->host_title[0] ? g->host_title : g->host_name, g->host_build,
         g->host_url, (unsigned long)g_game_pid, g_kamikaze ? ", kamikaze" : "", g->texture_dir[0] ? g->texture_dir : "none");
    return FPV_OK;
}

static void session_end(void) {
    if (!g_session) return;
    drone_delete();
    clear_meshes();
    input_release_all();
    fpv_overlay_set_open(0);
    fpv_global_terminate();
    g_session = 0;
    g_kamikaze = 0;
    memset(&g_hello, 0, sizeof g_hello);
}

// One game's connection, until it closes. Returns 1 if a session ran.
static int serve(SOCKET s) {
    buffer body = {0}, out = {0};
    fpv_bridge_header h;
    int served = 0;
    g_game_pid = peer_pid(s);
    while (recv_all(s, &h, sizeof h)) {
        if (h.magic != FPV_BRIDGE_MAGIC || h.size > (256u << 20)) {
            LOGE("not a libfpv bridge message (magic %08x): closing", h.magic);
            break;
        }
        if (h.size > body.cap) {
            char *d = (char *)realloc(body.data, h.size);
            if (!d) break;
            body.data = d;
            body.cap = h.size;
        }
        if (h.size && !recv_all(s, body.data, h.size)) break;
        int ok = 1;
        if (h.type == FPV_BRIDGE_HELLO) {
            if (g_session || h.size < 16 + 4 * FPV_BRIDGE_SIZE_COUNT) {
                send_status(s, h.seq, FPV_ERROR_INVALID_ARGUMENT, 0, "bad hello");
                break;
            }
            char version[16];
            memcpy(version, body.data, sizeof version);
            version[sizeof version - 1] = 0;
            if (strcmp(version, LIBFPV_VERSION_STRING) != 0) {
                redirect(s, h.seq, version);
                break;  // the game says hello again where it was sent
            }
            char why[256] = "";
            fpv_result r = session_start(body.data, h.size, why, sizeof why);
            ok = send_status(s, h.seq, r, 0, r == FPV_OK ? LIBFPV_VERSION_STRING : why);
            if (r != FPV_OK) break;
            served = 1;
        } else if (!g_session) {
            LOGE("message %u before the hello: closing", h.type);
            break;
        } else {
            switch (h.type) {
            case FPV_BRIDGE_START: {
                fpv_bridge_start st;
                fpv_result r = FPV_ERROR_INVALID_ARGUMENT;
                if (h.size >= sizeof st) {
                    memcpy(&st, body.data, sizeof st);
                    r = drone_start(&st);
                }
                ok = send_status(s, h.seq, r, 0, r == FPV_OK ? "" : fpv_last_error());
                break;
            }
            case FPV_BRIDGE_RESPAWN: {
                fpv_bridge_start st;
                fpv_result r = FPV_ERROR_INVALID_ARGUMENT;
                if (h.size >= sizeof st) {
                    memcpy(&st, body.data, sizeof st);
                    r = drone_respawn(&st);
                }
                ok = send_status(s, h.seq, r, 0, r == FPV_OK ? "" : fpv_last_error());
                break;
            }
            case FPV_BRIDGE_STOP:
                drone_delete();
                ok = send_status(s, h.seq, FPV_OK, 0, "");
                break;
            case FPV_BRIDGE_TICK:
                ok = handle_tick(s, h.seq, body.data, h.size, &out);
                break;
            case FPV_BRIDGE_MESH: {
                fpv_result r = add_mesh(body.data, h.size);
                ok = send_status(s, h.seq, r, 0, r == FPV_OK ? "" : "bad mesh");
                break;
            }
            default:
                LOGW("unknown message type %u", h.type);
                ok = send_status(s, h.seq, FPV_ERROR_INVALID_ARGUMENT, 0, "unknown message");
            }
        }
        if (!ok) break;
    }
    free(body.data);
    free(out.data);
    session_end();
    return served;
}

// --- main ---------------------------------------------------------------------------

static void fatal_box(int quiet, const char *fmt, ...) {
    char text[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    LOGE("%s", text);
    if (!quiet) MessageBoxA(NULL, text, "libfpv bridge", MB_OK | MB_ICONERROR);
}

// The game draws the overlay in its window's real pixels. A program Windows
// thinks is DPI-unaware gets the cursor scaled down by the display scaling
// (2/3 at 150%), so the bridge says it is per-monitor aware (Windows 10
// 1703+; Vista's system-wide awareness before that).
static void dpi_aware(void) {
    typedef BOOL(WINAPI * set_context_fn)(HANDLE);
    HMODULE user32 = GetModuleHandleW(L"user32.dll");
    set_context_fn set_context = user32 ? (set_context_fn)(void (*)(void))GetProcAddress(user32, "SetProcessDpiAwarenessContext") : NULL;
    // DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2
    if (set_context && set_context((HANDLE)(intptr_t)-4)) return;
    SetProcessDPIAware();
}

int main(int argc, char **argv) {
    InitializeCriticalSection(&g_log_lock);
    dpi_aware();
    int port = FPV_BRIDGE_PORT, once = 0;
    const char *data_dir = NULL;
    unsigned long long ready_event = 0;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--port") && i + 1 < argc)
            port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--data-dir") && i + 1 < argc)
            data_dir = argv[++i];
        else if (!strcmp(argv[i], "--profile"))
            g_prof.forced = 1;
        else if (!strcmp(argv[i], "--once"))
            once = g_once = 1;
        else if (!strcmp(argv[i], "--ready-event") && i + 1 < argc)
            ready_event = strtoull(argv[++i], NULL, 10);
        else {
            printf("usage: libfpv-bridge [--port N] [--data-dir PATH] [--profile] [--once]\n");
            return 2;
        }
    }

    char shared[1024];
    if (!data_dir) {
        if (fpv_shared_data_dir(shared, sizeof shared) != FPV_OK) {
            fatal_box(once, "No data folder for libfpv: pass --data-dir.");
            return 1;
        }
        data_dir = shared;
    }
    if (!utf8_to_wide(data_dir, g_data_dir_w, MAX_PATH - 64)) {
        fatal_box(once, "Bad data folder: %s", data_dir);
        return 1;
    }
    size_t dn = wcslen(g_data_dir_w);
    if (dn && g_data_dir_w[dn - 1] != L'\\' && g_data_dir_w[dn - 1] != L'/') wcscat(g_data_dir_w, L"\\");
    CreateDirectoryW(g_data_dir_w, NULL);
    log_start();
    {
        const char *e = getenv("LIBFPV_BRIDGE_PROFILE");
        if (e && (*e == '1' || *e == 't')) g_prof.forced = 1;
    }
    g_profile_at_start = g_prof.forced || data_file_present(PROFILE_FLAG);
    if (g_profile_at_start) LOGI("profile: on (libfpv-server logs \"sim timing\" every 5 s)");
    memset(g_key_state, -1, sizeof g_key_state);

    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
    SOCKET ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    SetHandleInformation((HANDLE)ls, HANDLE_FLAG_INHERIT, 0);
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons((u_short)port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    BOOL exclusive = TRUE;
    setsockopt(ls, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&exclusive, sizeof exclusive);
    if (bind(ls, (struct sockaddr *)&addr, sizeof addr) != 0 || listen(ls, 4) != 0) {
        if (port == FPV_BRIDGE_PORT)
            fatal_box(once, "The libfpv bridge is already running (127.0.0.1:%d is taken).", port);
        else
            fatal_box(once, "Can't listen on 127.0.0.1:%d.", port);
        return 1;
    }
    {
        // Only once the port is ours: a second copy started by mistake
        // must not empty the running one's log.
        wchar_t name[64], path[MAX_PATH];
        _snwprintf(name, 64, L"libfpv-bridge-%hs.log", LIBFPV_VERSION_STRING);
        name[63] = 0;
        data_path(name, path, MAX_PATH);
        EnterCriticalSection(&g_log_lock);
        g_log_file = _wfopen(path, L"w");
        LeaveCriticalSection(&g_log_lock);
    }
    if (ready_event) {
        SetEvent((HANDLE)(uintptr_t)ready_event);
        CloseHandle((HANDLE)(uintptr_t)ready_event);
    }
    if (!once) {
        wchar_t title[64];
        _snwprintf(title, 64, L"libfpv bridge %hs", LIBFPV_VERSION_STRING);
        title[63] = 0;
        SetConsoleTitleW(title);
    }
    LOGI("libfpv bridge %s (libfpv.dll %s), data in %s", LIBFPV_VERSION_STRING, fpv_version_string(), data_dir);
    LOGI("waiting for a game on 127.0.0.1:%d%s", port,
         once ? " (once)" : ". Leave this window open while you play; close it to stop the bridge.");
    for (;;) {
        if (once) {
            // A bridge started for one game: gone if that game never comes.
            fd_set rd;
            FD_ZERO(&rd);
            FD_SET(ls, &rd);
            struct timeval tv = {30, 0};
            if (select(0, &rd, NULL, NULL, &tv) <= 0) {
                LOGW("no game connected within 30 s: exiting");
                return 0;
            }
        }
        SOCKET s = accept(ls, NULL, NULL);
        if (s == INVALID_SOCKET) continue;
        SetHandleInformation((HANDLE)s, HANDLE_FLAG_INHERIT, 0);
        BOOL nodelay = TRUE;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&nodelay, sizeof nodelay);
        int served = serve(s);
        closesocket(s);
        if (served) LOGI("game disconnected%s", once ? ": exiting" : ", waiting again");
        if (once && served) return 0;
    }
}
