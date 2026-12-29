// libfpv bridge - Linux (platform.h).
//
// Keys, the mouse and the window in front come from the X server the game's
// window is on (XWayland on a Wayland desktop), which tells any of its
// clients. A window that is a Wayland client itself is out of reach: Wayland
// shows a program only its own input. Radios and gamepads (SDL, in libfpv)
// work with either.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#ifndef _GNU_SOURCE
#  define _GNU_SOURCE
#endif
#include "platform.h"

#include <X11/XKBlib.h>
#include <X11/Xatom.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <spawn.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>

#include <SDL3/SDL.h>

#include "libfpv.h"

extern char **environ;

static pthread_mutex_t g_log_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_wake_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_wake = PTHREAD_COND_INITIALIZER;
static int g_woken;

void plat_init(void) {
    signal(SIGPIPE, SIG_IGN);  // a game that went away is a failed send
}

// --- time ----------------------------------------------------------------------------

double plat_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec * 1e6 + (double)t.tv_nsec / 1e3;
}

uint64_t plat_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + (uint64_t)t.tv_nsec / 1000000u;
}

void plat_clock_text(char *out, size_t cap) {
    struct timespec t;
    struct tm local;
    clock_gettime(CLOCK_REALTIME, &t);
    localtime_r(&t.tv_sec, &local);
    snprintf(out, cap, "%02d:%02d:%02d.%03d", local.tm_hour, local.tm_min, local.tm_sec, (int)(t.tv_nsec / 1000000));
}

// --- the log's lock and thread ---------------------------------------------------------

void plat_log_lock(void) { pthread_mutex_lock(&g_log_lock); }
void plat_log_unlock(void) { pthread_mutex_unlock(&g_log_lock); }

static void (*g_log_run)(void);
static void *log_main(void *unused) {
    (void)unused;
    g_log_run();
    return NULL;
}

void plat_log_thread_start(void (*run)(void)) {
    pthread_t t;
    g_log_run = run;
    if (pthread_create(&t, NULL, log_main, NULL) == 0) pthread_detach(t);
}

void plat_log_wait(void) {
    struct timespec until;
    clock_gettime(CLOCK_REALTIME, &until);
    until.tv_nsec += 500000000;
    if (until.tv_nsec >= 1000000000) {
        until.tv_nsec -= 1000000000;
        until.tv_sec++;
    }
    pthread_mutex_lock(&g_wake_lock);
    while (!g_woken && pthread_cond_timedwait(&g_wake, &g_wake_lock, &until) == 0) {
    }
    g_woken = 0;
    pthread_mutex_unlock(&g_wake_lock);
}

void plat_log_wake(void) {
    pthread_mutex_lock(&g_wake_lock);
    g_woken = 1;
    pthread_cond_signal(&g_wake);
    pthread_mutex_unlock(&g_wake_lock);
}

// --- files -----------------------------------------------------------------------------

int plat_path_ok(const char *path) { return path[0] && strlen(path) + 64 < PLAT_PATH; }

int plat_file_exists(const char *path) { return access(path, F_OK) == 0; }

void plat_mkdir(const char *path) { mkdir(path, 0755); }

FILE *plat_create(const char *path, int binary) {
    (void)binary;
    // never through a link somebody left under that name
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_NOFOLLOW | O_CLOEXEC, 0644);
    if (fd < 0) return NULL;
    FILE *f = fdopen(fd, "w");
    if (!f) close(fd);
    return f;
}

int plat_texture_dir(const char *path, char *out, size_t cap, char *why, size_t why_size) {
    char dir[PLAT_PATH];
    if (((path[0] | 0x20) >= 'a' && (path[0] | 0x20) <= 'z') && path[1] == ':') {
        // a Windows path: the game runs in Wine, where this program can't
        // see its window either
        snprintf(why, why_size, "this is the Linux libfpv bridge and the game runs through Proton or Wine: "
                                "use the Windows libfpv runtime's, installed in the game's prefix");
        LOGE("%s: %s", why, path);
        return 0;
    }
    size_t n = strlen(path);
    while (n > 1 && path[n - 1] == '/') n--;
    if (n + 2 >= sizeof dir || n + 2 > cap) {
        snprintf(why, why_size, "the mod's texture folder's path is too long");
        return 0;
    }
    memcpy(dir, path, n);
    dir[n] = 0;
    char *last = strrchr(dir, '/');
    if (dir[0] != '/' || !last || last == dir || strcmp(last + 1, "libfpv") != 0 || strstr(dir, "/../")) {
        snprintf(why, why_size, "the bridge refused the mod's texture folder (an absolute path whose last folder is named libfpv)");
        LOGE("%s: %s", why, path);
        return 0;
    }
    *last = 0;
    mkdir(dir, 0755);  // the parent (a game's temp folder, say)
    *last = '/';
    mkdir(dir, 0755);
    struct stat st;
    if (lstat(dir, &st) != 0 || !S_ISDIR(st.st_mode)) {  // (a link is no folder here)
        snprintf(why, why_size, "the bridge can't create the mod's texture folder");
        LOGE("%s: %s", why, path);
        return 0;
    }
    snprintf(out, cap, "%s/", dir);
    return 1;
}

void plat_delete_textures(const char *dir) {
    DIR *d = opendir(dir);
    if (!d) return;
    for (struct dirent *e; (e = readdir(d)) != NULL;) {
        size_t n = strlen(e->d_name);
        if (n < 7 || strncmp(e->d_name, "tex", 3) != 0 || strcmp(e->d_name + n - 4, ".png") != 0) continue;
        unlinkat(dirfd(d), e->d_name, 0);  // (never a folder)
    }
    closedir(d);
}

// As runtimeDirectory() in src/client/util/platform.cpp: keep in step.
int plat_runtime_dir(const char *version, char *out, size_t cap) {
    const char *data = getenv("XDG_DATA_HOME"), *home = getenv("HOME");
    int n;
    if (data && data[0] == '/')  // a relative one is invalid (XDG base directories)
        n = snprintf(out, cap, "%s/libfpv/%s/", data, version);
    else if (home && home[0])
        n = snprintf(out, cap, "%s/.local/share/libfpv/%s/", home, version);
    else
        return 0;
    return n > 0 && (size_t)n < cap;
}

// --- processes ---------------------------------------------------------------------------

void plat_setenv(const char *name, const char *value) { setenv(name, value, 1); }

void plat_not_inherited(SOCKET s) { fcntl(s, F_SETFD, FD_CLOEXEC); }

void plat_listen_options(SOCKET s) {
    // restarted right after a game's connection closed; two listeners still
    // can't share the port
    int on = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
}

void plat_ack_now(SOCKET s) {
    // Linux delays it up to 40 ms, and the client's Nagle holds the body until
    // it comes: every tick would take that long. (The kernel resets the
    // option by itself, so it is set for every message.)
    int on = 1;
    setsockopt(s, IPPROTO_TCP, TCP_QUICKACK, &on, sizeof on);
}

// The inode of the game's end of the connection, from the kernel's table:
// its local address is our peer's, its remote one ours.
static unsigned long peer_inode(SOCKET s) {
    struct sockaddr_in peer, own;
    socklen_t len = sizeof peer;
    if (getpeername(s, (struct sockaddr *)&peer, &len) != 0 || peer.sin_family != AF_INET) return 0;
    len = sizeof own;
    if (getsockname(s, (struct sockaddr *)&own, &len) != 0) return 0;
    // a program with IPv6 sockets connects to 127.0.0.1 as ::ffff:127.0.0.1
    static const char *const tables[] = {"/proc/net/tcp", "/proc/net/tcp6"};
    for (int t = 0; t < 2; t++) {
        FILE *f = fopen(tables[t], "re");
        if (!f) continue;
        char line[512];
        while (fgets(line, sizeof line, f)) {
            char local[40], remote[40];
            unsigned local_port, remote_port;
            unsigned long inode;
            if (sscanf(line, " %*d: %39[0-9A-Fa-f]:%x %39[0-9A-Fa-f]:%x %*x %*x:%*x %*x:%*x %*x %*u %*d %lu", local,
                       &local_port, remote, &remote_port, &inode) != 5)
                continue;
            if (local_port != ntohs(peer.sin_port) || remote_port != ntohs(own.sin_port)) continue;
            size_t n = strlen(local);
            if (n < 8 || strtoul(local + n - 8, NULL, 16) != peer.sin_addr.s_addr) continue;
            fclose(f);
            return inode;
        }
        fclose(f);
    }
    return 0;
}

unsigned long plat_peer_pid(SOCKET s) {
    unsigned long inode = peer_inode(s), pid = 0;
    if (!inode) return 0;
    char want[64];
    snprintf(want, sizeof want, "socket:[%lu]", inode);
    DIR *proc = opendir("/proc");
    if (!proc) return 0;
    for (struct dirent *p; !pid && (p = readdir(proc)) != NULL;) {
        if (p->d_name[0] < '0' || p->d_name[0] > '9') continue;
        char path[300];
        snprintf(path, sizeof path, "/proc/%s/fd", p->d_name);
        DIR *fds = opendir(path);
        if (!fds) continue;  // another user's
        for (struct dirent *e; (e = readdir(fds)) != NULL;) {
            char link[64];
            ssize_t n = readlinkat(dirfd(fds), e->d_name, link, sizeof link - 1);
            if (n <= 0) continue;
            link[n] = 0;
            if (strcmp(link, want) == 0) {
                pid = strtoul(p->d_name, NULL, 10);
                break;
            }
        }
        closedir(fds);
    }
    closedir(proc);
    return pid == (unsigned long)getpid() ? 0 : pid;
}

static void *reap_main(void *pid) {
    waitpid((pid_t)(intptr_t)pid, NULL, 0);
    return NULL;
}

int plat_start_bridge(const char *exe, const char *dir, uint32_t port, char *why, size_t why_size) {
    (void)dir;  // it finds its files by its own path
    // The child gets only this pipe: it writes a byte once it listens.
    int ready[2];
    if (pipe2(ready, O_CLOEXEC) != 0) {
        snprintf(why, why_size, "can't start the bridge (%s)", strerror(errno));
        return 0;
    }
    char port_text[16];
    snprintf(port_text, sizeof port_text, "%u", port);
    char *const argv[] = {(char *)exe, "--port", port_text, "--once", "--ready-event", "3", NULL};
    posix_spawn_file_actions_t files;
    posix_spawnattr_t attr;
    posix_spawn_file_actions_init(&files);
    posix_spawnattr_init(&attr);
    posix_spawn_file_actions_adddup2(&files, ready[1], 3);
    for (int fd = 0; fd < 3; fd++) posix_spawn_file_actions_addopen(&files, fd, "/dev/null", O_RDWR, 0);
    // away from this terminal: closing it, or Ctrl+C, leaves the other game flying
    posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSID);
    pid_t pid = 0;
    int err = posix_spawn(&pid, exe, &files, &attr, argv, environ);
    posix_spawn_file_actions_destroy(&files);
    posix_spawnattr_destroy(&attr);
    close(ready[1]);
    if (err != 0) {
        close(ready[0]);
        snprintf(why, why_size, "can't start the bridge (%s)", strerror(err));
        return 0;
    }
    pthread_t reaper;
    if (pthread_create(&reaper, NULL, reap_main, (void *)(intptr_t)pid) == 0) pthread_detach(reaper);
    struct pollfd p = {ready[0], POLLIN, 0};
    char byte = 0;
    int polled = poll(&p, 1, 20000);
    int ok = polled > 0 && read(ready[0], &byte, 1) == 1;
    close(ready[0]);
    if (!ok)
        snprintf(why, why_size, polled > 0 ? "the bridge exited at start (its log is in libfpv's data folder)"
                                           : "the bridge didn't start in time");
    return ok;
}

void plat_signal_ready(unsigned long long ready) {
    if (ready > 1024) return;
    char byte = 1;
    if (write((int)ready, &byte, 1) != 1) LOGW("nobody waits for this bridge");
    close((int)ready);
}

void plat_title(const char *title) {
    if (isatty(STDOUT_FILENO)) {
        printf("\033]0;%s\007", title);
        fflush(stdout);
    }
}

void plat_error_box(const char *message) {
    // in a terminal the player just read it; started another way, no one did
    if (isatty(STDOUT_FILENO) || !(getenv("DISPLAY") || getenv("WAYLAND_DISPLAY"))) return;
    SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_ERROR, "libfpv bridge", message, NULL);
}

// --- keyboard and mouse ------------------------------------------------------------------

static Display *g_x;
static Atom g_active_window, g_wm_pid;
static Window g_front;  // the game's window, in front at the last plat_input_begin
static char g_keymap[32];  // XQueryKeymap's, at the last plat_input_begin
static uint64_t g_unseen_since;
static int g_unseen_told;

// A window can close between two requests; Xlib's own handler would exit.
static int x_error(Display *d, XErrorEvent *e) {
    (void)d;
    (void)e;
    return 0;
}

void plat_input_open(void) {
    g_unseen_since = 0;
    g_unseen_told = 0;
    if (g_x) return;
    g_x = XOpenDisplay(NULL);
    if (!g_x) {
        LOGW("no X server to read the keyboard and mouse from (DISPLAY is \"%s\"): only radios and gamepads work",
             getenv("DISPLAY") ? getenv("DISPLAY") : "");
        return;
    }
    XSetErrorHandler(x_error);
    fcntl(ConnectionNumber(g_x), F_SETFD, FD_CLOEXEC);
    g_active_window = XInternAtom(g_x, "_NET_ACTIVE_WINDOW", False);
    g_wm_pid = XInternAtom(g_x, "_NET_WM_PID", False);
}

// A window's 32-bit property. Returns 1 if it is there.
static int window_value(Window w, Atom name, Atom type, unsigned long *value) {
    Atom actual = None;
    int format = 0;
    unsigned long count = 0, after = 0;
    unsigned char *data = NULL;
    int have = XGetWindowProperty(g_x, w, name, 0, 1, False, type, &actual, &format, &count, &after, &data) == Success &&
               actual == type && format == 32 && count == 1 && data;
    if (have) *value = *(unsigned long *)(void *)data;  // (format 32 comes as longs)
    if (data) XFree(data);
    return have;
}

// The window in front that belongs to a process (its pid in *pid), or None.
static Window front_window(unsigned long *pid) {
    unsigned long active = 0;
    Window w;
    if (window_value(DefaultRootWindow(g_x), g_active_window, XA_WINDOW, &active)) {
        w = (Window)active;  // None while a Wayland window is in front
    } else {
        // no such window manager: whoever has the keyboard
        int revert;
        XGetInputFocus(g_x, &w, &revert);
        if (w == PointerRoot) return None;
    }
    // the focus may be on a child of the window that says whose it is
    for (int depth = 0; w != None && depth < 8; depth++) {
        if (window_value(w, g_wm_pid, XA_CARDINAL, pid)) return w;
        Window root = None, parent = None, *children = NULL;
        unsigned count = 0;
        if (!XQueryTree(g_x, w, &root, &parent, &children, &count)) return None;
        if (children) XFree(children);
        if (parent == root) return None;
        w = parent;
    }
    return None;
}

// Whether `pid` is this process or one it was started from (its terminal).
static int own_ancestor(unsigned long pid) {
    unsigned long p = (unsigned long)getpid();
    for (int depth = 0; p > 1 && depth < 32; depth++) {
        if (p == pid) return 1;
        char path[64], line[512];
        snprintf(path, sizeof path, "/proc/%lu/stat", p);
        FILE *f = fopen(path, "re");
        if (!f) return 0;
        char *got = fgets(line, sizeof line, f);
        fclose(f);
        char *end = got ? strrchr(line, ')') : NULL;  // the name may hold anything
        if (!end || sscanf(end + 1, " %*c %lu", &p) != 1) return 0;
    }
    return 0;
}

int plat_input_begin(unsigned long game_pid) {
    g_front = None;
    if (!g_x) return 0;
    unsigned long pid = 0;
    Window w = front_window(&pid);
    if (w != None && (game_pid ? pid == game_pid : !own_ancestor(pid))) {
        g_front = w;
        g_unseen_told = 1;  // it can be seen
        XQueryKeymap(g_x, g_keymap);
        return 1;
    }
    if (!g_unseen_told) {
        uint64_t now = plat_ms();
        if (!g_unseen_since) g_unseen_since = now;
        if (now - g_unseen_since > 30000) {
            g_unseen_told = 1;
            LOGW("the game's window hasn't been in front on the X server since it connected. If you are playing, it is "
                 "probably a Wayland window, whose keys and mouse the bridge can't read: run the game on X11 (XWayland)");
        }
    }
    return 0;
}

// Keys by their place, as Linux's input codes. X servers number them 8
// higher (the evdev keycodes, XWayland's too).
typedef struct key_map {
    int fpv_key;
    int code;
} key_map;

static const key_map g_key_map[] = {
    {'Q', 16}, {'W', 17}, {'E', 18}, {'R', 19}, {'T', 20}, {'Y', 21}, {'U', 22}, {'I', 23}, {'O', 24}, {'P', 25},
    {'A', 30}, {'S', 31}, {'D', 32}, {'F', 33}, {'G', 34}, {'H', 35}, {'J', 36}, {'K', 37}, {'L', 38},
    {'Z', 44}, {'X', 45}, {'C', 46}, {'V', 47}, {'B', 48}, {'N', 49}, {'M', 50},
    {'1', 2}, {'2', 3}, {'3', 4}, {'4', 5}, {'5', 6}, {'6', 7}, {'7', 8}, {'8', 9}, {'9', 10}, {'0', 11},
    {FPV_KEY_TAB, 15}, {FPV_KEY_ENTER, 28}, {FPV_KEY_ESCAPE, 1}, {FPV_KEY_SPACE, 57},
    {FPV_KEY_LEFT, 105}, {FPV_KEY_RIGHT, 106}, {FPV_KEY_UP, 103}, {FPV_KEY_DOWN, 108},
    {FPV_KEY_PAGE_UP, 104}, {FPV_KEY_PAGE_DOWN, 109}, {FPV_KEY_HOME, 102}, {FPV_KEY_END, 107},
    {FPV_KEY_INSERT, 110}, {FPV_KEY_DELETE, 111}, {FPV_KEY_BACKSPACE, 14},
    {FPV_KEY_LSHIFT, 42}, {FPV_KEY_RSHIFT, 54}, {FPV_KEY_LCTRL, 29}, {FPV_KEY_RCTRL, 97},
    {FPV_KEY_LALT, 56}, {FPV_KEY_RALT, 100},
    {FPV_KEY_F1, 59}, {FPV_KEY_F2, 60}, {FPV_KEY_F3, 61}, {FPV_KEY_F4, 62}, {FPV_KEY_F5, 63}, {FPV_KEY_F6, 64},
    {FPV_KEY_F7, 65}, {FPV_KEY_F8, 66}, {FPV_KEY_F9, 67}, {FPV_KEY_F10, 68}, {FPV_KEY_F11, 87}, {FPV_KEY_F12, 88},
};

static int keycode_down(int keycode) { return (g_keymap[keycode / 8] >> (keycode % 8)) & 1; }

int plat_key_down(int fpv_key) {
    for (unsigned i = 0; i < sizeof g_key_map / sizeof g_key_map[0]; i++)
        if (g_key_map[i].fpv_key == fpv_key) return keycode_down(g_key_map[i].code + 8);
    return 0;
}

static unsigned pointer_state(int *x, int *y) {
    Window root, child;
    int root_x, root_y;
    unsigned state = 0;
    *x = *y = 0;
    XQueryPointer(g_x, g_front, &root, &child, &root_x, &root_y, x, y, &state);
    return state;
}

void plat_mouse(float *x, float *y, int *buttons) {
    int px, py;
    unsigned state = pointer_state(&px, &py);
    *x = (float)px;
    *y = (float)py;
    *buttons = ((state & Button1Mask) ? 1 : 0) | ((state & Button3Mask) ? 2 : 0) | ((state & Button2Mask) ? 4 : 0);
}

// --- typing ---------------------------------------------------------------------------
// Each key that goes down, and its auto-repeat at the X server's rate, through
// the layout, Shift, AltGr and Caps Lock the server has. Dead keys and input
// methods don't compose here.

static struct {
    char down[32];      // last reading
    int repeat_code;    // the key auto-repeating, or 0
    uint64_t next_ms;   // when it repeats next
} g_typing;

void plat_typing_reset(void) { memset(&g_typing, 0, sizeof g_typing); }

static int keysym_utf8(KeySym sym, char out[16]) {
    typedef int (*to_utf8_fn)(uint32_t, char *, size_t);
    static to_utf8_fn to_utf8;
    static int looked;
    if (!looked) {
        looked = 1;
        // every desktop has it, and it knows the keysyms from before Unicode
        void *lib = dlopen("libxkbcommon.so.0", RTLD_NOW | RTLD_LOCAL);
        if (lib) *(void **)&to_utf8 = dlsym(lib, "xkb_keysym_to_utf8");
    }
    out[0] = 0;
    if (to_utf8) return to_utf8((uint32_t)sym, out, 16) > 1;
    if (sym >= 0x20 && sym < 0x7F) {
        out[0] = (char)sym;
        out[1] = 0;
        return 1;
    }
    return 0;
}

static void type_key(int code, unsigned state) {
    KeySym sym = NoSymbol;
    unsigned used = 0;
    if (!XkbLookupKeySym(g_x, (KeyCode)code, state, &used, &sym) || sym == NoSymbol) return;
    char utf8[16];
    if (!keysym_utf8(sym, utf8)) return;
    // control characters (Enter, Tab, Backspace, Esc) go as keys
    if ((unsigned char)utf8[0] < 0x20 || utf8[0] == 0x7F) return;
    fpv_overlay_text(utf8);
}

void plat_typing_poll(void) {
    if (g_front == None) return;
    // a layout changed since the last call: Xlib reads it anew on these events
    while (XPending(g_x)) {
        XEvent e;
        XNextEvent(g_x, &e);
        if (e.type == MappingNotify) XRefreshKeyboardMapping(&e.xmapping);
    }
    int px, py;
    unsigned state = pointer_state(&px, &py);  // the modifiers and the layout's group too
    int shortcut = (state & ControlMask) != 0;  // Ctrl+A, C, V go as keys, not text
    unsigned delay_ms = 400, period_ms = 40;
    XkbGetAutoRepeatRate(g_x, XkbUseCoreKbd, &delay_ms, &period_ms);
    uint64_t now = plat_ms();
    for (int code = 8; code < 256; code++) {
        int down = keycode_down(code), was = (g_typing.down[code / 8] >> (code % 8)) & 1;
        if (down && !was) {
            if (!shortcut) type_key(code, state);
            g_typing.repeat_code = code;
            g_typing.next_ms = now + delay_ms;
        } else if (!down && g_typing.repeat_code == code) {
            g_typing.repeat_code = 0;
        }
    }
    memcpy(g_typing.down, g_keymap, sizeof g_typing.down);
    if (g_typing.repeat_code && now >= g_typing.next_ms) {
        if (!shortcut) type_key(g_typing.repeat_code, state);
        g_typing.next_ms = now + (period_ms ? period_ms : 40);
    }
}

// --- sound -------------------------------------------------------------------------------

#define AUDIO_RATE 44100

static SDL_AudioStream *g_audio;

static void SDLCALL audio_more(void *user, SDL_AudioStream *stream, int more, int total) {
    (void)user;
    (void)total;
    float mix[512 * 2];
    for (int frames = (more + 7) / 8; frames > 0;) {
        int n = frames < 512 ? frames : 512;
        fpv_audio_read(mix, (uint32_t)n);
        for (int i = 0; i < n * 2; i++) mix[i] = mix[i] > 1.0f ? 1.0f : mix[i] < -1.0f ? -1.0f : mix[i];
        SDL_PutAudioStreamData(stream, mix, n * 8);
        frames -= n;
    }
}

void plat_audio_start(void) {
    if (g_audio) return;
    SDL_SetHint(SDL_HINT_AUDIO_DEVICE_SAMPLE_FRAMES, "512");
    SDL_SetHint(SDL_HINT_AUDIO_DEVICE_STREAM_NAME, "libfpv");
    SDL_SetHint(SDL_HINT_APP_NAME, "libfpv bridge");
    const SDL_AudioSpec spec = {SDL_AUDIO_F32, 2, AUDIO_RATE};
    if (SDL_InitSubSystem(SDL_INIT_AUDIO)) {
        fpv_audio_configure(AUDIO_RATE, 2);
        g_audio = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, audio_more, NULL);
        if (g_audio && SDL_ResumeAudioStreamDevice(g_audio)) return;
        LOGE("no motor sound: %s", SDL_GetError());
        if (g_audio) SDL_DestroyAudioStream(g_audio);
        g_audio = NULL;
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
        return;
    }
    LOGE("no motor sound: %s", SDL_GetError());
}

void plat_audio_stop(void) {
    if (!g_audio) return;
    SDL_DestroyAudioStream(g_audio);  // waits for audio_more
    g_audio = NULL;
    SDL_QuitSubSystem(SDL_INIT_AUDIO);
}
