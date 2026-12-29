// libfpv bridge - what the bridge needs from the operating system: the log's
// thread, paths and files, the game's process and window, the keyboard and
// mouse, sound, and starting another version's bridge. platform_win32.c and
// platform_linux.c implement it; main.c is the same everywhere.
//
// Every path is UTF-8.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#ifndef LIBFPV_BRIDGE_PLATFORM_H
#define LIBFPV_BRIDGE_PLATFORM_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

// --- sockets: Winsock's names, on both ---
#if defined(_WIN32)
#  define WIN32_LEAN_AND_MEAN
#  include <winsock2.h>
#  include <ws2tcpip.h>
#else
#  include <arpa/inet.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <sys/select.h>
#  include <sys/socket.h>
#  include <unistd.h>
typedef int SOCKET;
#  define INVALID_SOCKET (-1)
#  define closesocket close
#endif

#if defined(_WIN32)
#  define PLAT_SEP "\\"
#  define PLAT_BRIDGE_EXE "libfpv-bridge.exe"
#  define PLAT_LIBRARY "libfpv.dll"
#else
#  define PLAT_SEP "/"
#  define PLAT_BRIDGE_EXE "libfpv-bridge"
#  define PLAT_LIBRARY "libfpv.so"
#endif
#define PLAT_PATH 1100  // bytes of the longest path, with its 0

// The bridge's log (main.c), for the platform files too.
void bridge_log(const char *level, const char *fmt, ...)
#if defined(__GNUC__) && !defined(_WIN32)
    __attribute__((format(printf, 2, 3)))
#endif
    ;
#define LOGI(...) bridge_log("I", __VA_ARGS__)
#define LOGW(...) bridge_log("W", __VA_ARGS__)
#define LOGE(...) bridge_log("E", __VA_ARGS__)

// First thing in main, before the log.
void plat_init(void);

// --- time ---
uint64_t plat_ms(void);                       // monotonic
double plat_us(void);                         // monotonic, fine
void plat_clock_text(char *out, size_t cap);  // the local time, HH:MM:SS.mmm

// --- the log's lock and thread ---
void plat_log_lock(void);
void plat_log_unlock(void);
void plat_log_thread_start(void (*run)(void));
void plat_log_wait(void);  // until plat_log_wake, 0.5 s at most
void plat_log_wake(void);  // safe before the thread started

// --- files ---
int plat_path_ok(const char *path);  // valid, and short enough to add a file name to
int plat_file_exists(const char *path);
void plat_mkdir(const char *path);  // that folder only, not its parents
FILE *plat_create(const char *path, int binary);  // for writing, emptied
// A game's texture folder (hello.texture_dir): absolute, its last folder
// named "libfpv", created with its parent if missing, never a link. Writes it
// with a trailing separator, or returns 0 and says why.
int plat_texture_dir(const char *path, char *out, size_t cap, char *why, size_t why_size);
void plat_delete_textures(const char *dir);  // tex*.png in it
// The libfpv runtime's folder for `version` (a checked X.Y.Z), with a
// trailing separator (docs/DECISIONS.md, D42). 0 if there can't be one.
int plat_runtime_dir(const char *version, char *out, size_t cap);

// --- processes ---
void plat_setenv(const char *name, const char *value);
void plat_not_inherited(SOCKET s);  // not passed to child processes
void plat_listen_options(SOCKET s);  // before bind: never share the port with another bridge
// Before waiting for the rest of a message: a client that sends its header and
// body apart isn't kept waiting for the header's acknowledgement.
void plat_ack_now(SOCKET s);
// The process at the other end of a loopback connection, 0 if unknown.
unsigned long plat_peer_pid(SOCKET s);
// Starts `exe` (in `dir`) as --port N --once, and waits until it listens.
int plat_start_bridge(const char *exe, const char *dir, uint32_t port, char *why, size_t why_size);
// --ready-event's value: tells the bridge that started this one that it listens.
void plat_signal_ready(unsigned long long ready);
void plat_title(const char *title);        // the console window's
void plat_error_box(const char *message);  // for the player

// --- keyboard and mouse ---
void plat_input_open(void);  // a game connected
// Whether the window in front is the game's (`game_pid`, 0: any window but
// this program's own). Reads the keyboard and mouse for the calls below.
int plat_input_begin(unsigned long game_pid);
int plat_key_down(int fpv_key);  // letters and digits by their place on a US keyboard
void plat_mouse(float *x, float *y, int *buttons);  // in the window's pixels; 1 left, 2 right, 4 middle
// Text typed since the last call, to fpv_overlay_text, while a text field of
// the overlay wants it. The bridge sees keys go up and down, not the
// characters the game's window gets, so it makes them itself, with the
// player's layout and auto-repeat.
void plat_typing_poll(void);
void plat_typing_reset(void);

// --- sound: fpv_audio_read, to the default output ---
void plat_audio_start(void);
void plat_audio_stop(void);

#endif
