// libfpv bridge - Windows (platform.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "platform.h"

#include <windows.h>
#include <iphlpapi.h>
#include <mmsystem.h>
#include <initguid.h>
#include <knownfolders.h>
#include <shlobj.h>

#include <stdlib.h>
#include <string.h>

#include "libfpv.h"

static CRITICAL_SECTION g_log_lock;
static HANDLE g_log_event;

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

void plat_init(void) {
    InitializeCriticalSection(&g_log_lock);
    dpi_aware();
    WSADATA wsa;
    WSAStartup(MAKEWORD(2, 2), &wsa);
}

// --- time ----------------------------------------------------------------------------

uint64_t plat_ms(void) { return GetTickCount64(); }

double plat_us(void) {
    static LARGE_INTEGER f;
    LARGE_INTEGER c;
    if (!f.QuadPart) QueryPerformanceFrequency(&f);
    QueryPerformanceCounter(&c);
    return (double)c.QuadPart * 1e6 / (double)f.QuadPart;
}

void plat_clock_text(char *out, size_t cap) {
    SYSTEMTIME t;
    GetLocalTime(&t);
    snprintf(out, cap, "%02d:%02d:%02d.%03d", t.wHour, t.wMinute, t.wSecond, t.wMilliseconds);
}

// --- the log's lock and thread ---------------------------------------------------------

void plat_log_lock(void) { EnterCriticalSection(&g_log_lock); }
void plat_log_unlock(void) { LeaveCriticalSection(&g_log_lock); }

static void (*g_log_run)(void);
static DWORD WINAPI log_main(LPVOID unused) {
    (void)unused;
    g_log_run();
    return 0;
}

void plat_log_thread_start(void (*run)(void)) {
    g_log_run = run;
    g_log_event = CreateEventW(NULL, FALSE, FALSE, NULL);
    HANDLE t = CreateThread(NULL, 0, log_main, NULL, 0, NULL);
    if (t) CloseHandle(t);
}

void plat_log_wait(void) { WaitForSingleObject(g_log_event, 500); }
void plat_log_wake(void) {
    if (g_log_event) SetEvent(g_log_event);
}

// --- files -----------------------------------------------------------------------------

static int utf8_to_wide(const char *s, wchar_t *out, int cap) {
    int n = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s, -1, out, cap);
    if (n <= 0) out[0] = 0;
    return n > 0;
}

static int wide_to_utf8(const wchar_t *s, char *out, size_t cap) {
    int n = WideCharToMultiByte(CP_UTF8, 0, s, -1, out, (int)cap, NULL, NULL);
    if (n <= 0) out[0] = 0;
    return n > 0;
}

int plat_path_ok(const char *path) {
    wchar_t w[MAX_PATH];
    return utf8_to_wide(path, w, MAX_PATH - 64);
}

int plat_file_exists(const char *path) {
    wchar_t w[MAX_PATH + 32];
    return utf8_to_wide(path, w, MAX_PATH + 32) && GetFileAttributesW(w) != INVALID_FILE_ATTRIBUTES;
}

void plat_mkdir(const char *path) {
    wchar_t w[MAX_PATH];
    if (utf8_to_wide(path, w, MAX_PATH)) CreateDirectoryW(w, NULL);
}

FILE *plat_create(const char *path, int binary) {
    wchar_t w[MAX_PATH + 32];
    return utf8_to_wide(path, w, MAX_PATH + 32) ? _wfopen(w, binary ? L"wb" : L"w") : NULL;
}

int plat_texture_dir(const char *path, char *out, size_t cap, char *why, size_t why_size) {
    wchar_t dir[MAX_PATH];
    if (!utf8_to_wide(path, dir, MAX_PATH)) {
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
        LOGE("%s: %s", why, path);
        return 0;
    }
    *last = 0;
    CreateDirectoryW(dir, NULL);  // the parent (a game's temp folder, say)
    *last = L'\\';
    CreateDirectoryW(dir, NULL);
    DWORD attr = GetFileAttributesW(dir);
    if (attr == INVALID_FILE_ATTRIBUTES || !(attr & FILE_ATTRIBUTE_DIRECTORY) || (attr & FILE_ATTRIBUTE_REPARSE_POINT)) {
        snprintf(why, why_size, "the bridge can't create the mod's texture folder");
        LOGE("%s: %s", why, path);
        return 0;
    }
    dir[n] = L'\\';  // (n + 2 < MAX_PATH, above)
    dir[n + 1] = 0;
    if (wide_to_utf8(dir, out, cap)) return 1;
    snprintf(why, why_size, "the mod's texture folder's path is too long");
    return 0;
}

void plat_delete_textures(const char *dir) {
    wchar_t wdir[MAX_PATH], pattern[MAX_PATH + 16], path[MAX_PATH + 300];
    if (!utf8_to_wide(dir, wdir, MAX_PATH)) return;
    _snwprintf(pattern, sizeof pattern / sizeof pattern[0], L"%lstex*.png", wdir);
    pattern[sizeof pattern / sizeof pattern[0] - 1] = 0;
    WIN32_FIND_DATAW fd;
    HANDLE h = FindFirstFileW(pattern, &fd);
    if (h == INVALID_HANDLE_VALUE) return;
    do {
        if (fd.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) continue;
        _snwprintf(path, sizeof path / sizeof path[0], L"%ls%ls", wdir, fd.cFileName);
        path[sizeof path / sizeof path[0] - 1] = 0;
        DeleteFileW(path);
    } while (FindNextFileW(h, &fd));
    FindClose(h);
}

// %LOCALAPPDATA%\Programs\libfpv\<version>\, where the runtime's installer puts it.
int plat_runtime_dir(const char *version, char *out, size_t cap) {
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
    wchar_t dir[MAX_PATH];
    _snwprintf(dir, MAX_PATH, L"%ls\\libfpv\\%ls\\", root, v);
    dir[MAX_PATH - 1] = 0;
    return wide_to_utf8(dir, out, cap);
}

// --- processes ---------------------------------------------------------------------------

void plat_setenv(const char *name, const char *value) { SetEnvironmentVariableA(name, value); }

void plat_not_inherited(SOCKET s) { SetHandleInformation((HANDLE)s, HANDLE_FLAG_INHERIT, 0); }

void plat_listen_options(SOCKET s) {
    BOOL exclusive = TRUE;
    setsockopt(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&exclusive, sizeof exclusive);
}

void plat_ack_now(SOCKET s) { (void)s; }  // (Windows' loopback doesn't hold it back)

// The process that owns the game's end of the connection: its local port is
// our peer's port, on loopback.
unsigned long plat_peer_pid(SOCKET s) {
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

int plat_start_bridge(const char *exe, const char *dir, uint32_t port, char *why, size_t why_size) {
    wchar_t wexe[MAX_PATH + 32], wdir[MAX_PATH];
    if (!utf8_to_wide(exe, wexe, MAX_PATH + 32) || !utf8_to_wide(dir, wdir, MAX_PATH)) {
        snprintf(why, why_size, "can't start the bridge (its path is too long)");
        return 0;
    }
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
    _snwprintf(cmd, sizeof cmd / sizeof cmd[0], L"\"%ls\" --port %u --once --ready-event %llu", wexe, port,
               (unsigned long long)(uintptr_t)ready);
    cmd[sizeof cmd / sizeof cmd[0] - 1] = 0;
    STARTUPINFOEXW si;
    memset(&si, 0, sizeof si);
    si.StartupInfo.cb = sizeof si;
    si.lpAttributeList = attrs;
    PROCESS_INFORMATION pi;
    BOOL ok = CreateProcessW(wexe, cmd, NULL, NULL, TRUE, CREATE_NO_WINDOW | EXTENDED_STARTUPINFO_PRESENT, NULL, wdir,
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
    if (w == WAIT_OBJECT_0) return 1;
    snprintf(why, why_size, w == WAIT_OBJECT_0 + 1 ? "the bridge exited at start (its log is in libfpv's data folder)"
                                                   : "the bridge didn't start in time");
    return 0;
}

void plat_signal_ready(unsigned long long ready) {
    SetEvent((HANDLE)(uintptr_t)ready);
    CloseHandle((HANDLE)(uintptr_t)ready);
}

void plat_title(const char *title) { SetConsoleTitleA(title); }
void plat_error_box(const char *message) { MessageBoxA(NULL, message, "libfpv bridge", MB_OK | MB_ICONERROR); }

// --- keyboard and mouse ------------------------------------------------------------------

static HWND g_front;  // the game's window, in front at the last plat_input_begin

// The foreground window if it belongs to the game, else NULL.
static HWND game_window(DWORD game_pid) {
    HWND fg = GetForegroundWindow();
    if (!fg) return NULL;
    DWORD pid = 0;
    GetWindowThreadProcessId(fg, &pid);
    if (game_pid) return pid == game_pid ? fg : NULL;
    // The game's process unknown: anything but this program's own console.
    return pid == GetCurrentProcessId() ? NULL : fg;
}

void plat_input_open(void) {}

int plat_input_begin(unsigned long game_pid) {
    g_front = game_window(game_pid);
    return g_front != NULL;
}

typedef struct key_map {
    int fpv_key;
    int scan;  // US QWERTY scan code, for letters and digits (0 = use vk)
    int vk;
} key_map;

static const key_map g_key_map[] = {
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
#define KEY_MAP_COUNT (sizeof g_key_map / sizeof g_key_map[0])

int plat_key_down(int fpv_key) {
    for (unsigned i = 0; i < KEY_MAP_COUNT; i++) {
        const key_map *k = &g_key_map[i];
        if (k->fpv_key != fpv_key) continue;
        int vk = k->scan ? (int)MapVirtualKeyW(k->scan, MAPVK_VSC_TO_VK) : k->vk;
        return vk && (GetAsyncKeyState(vk) & 0x8000) ? 1 : 0;
    }
    return 0;
}

void plat_mouse(float *x, float *y, int *buttons) {
    POINT p;
    GetCursorPos(&p);
    ScreenToClient(g_front, &p);
    *x = (float)p.x;
    *y = (float)p.y;
    int swap = GetSystemMetrics(SM_SWAPBUTTON);
    int b = 0;
    if (GetAsyncKeyState(swap ? VK_RBUTTON : VK_LBUTTON) & 0x8000) b |= 1;
    if (GetAsyncKeyState(swap ? VK_LBUTTON : VK_RBUTTON) & 0x8000) b |= 2;
    if (GetAsyncKeyState(VK_MBUTTON) & 0x8000) b |= 4;
    *buttons = b;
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

void plat_typing_reset(void) {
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

void plat_typing_poll(void) {
    HWND w = g_front;
    if (!w) return;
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

void plat_audio_start(void) {
    if (g_audio_thread) return;
    g_audio_run = 1;
    g_audio_thread = CreateThread(NULL, 0, audio_main, NULL, 0, NULL);
}

void plat_audio_stop(void) {
    if (!g_audio_thread) return;
    g_audio_run = 0;
    WaitForSingleObject(g_audio_thread, INFINITE);
    CloseHandle(g_audio_thread);
    g_audio_thread = NULL;
}
