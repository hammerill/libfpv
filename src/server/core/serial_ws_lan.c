// libfpv - Betaflight's UARTs as WebSocket servers on plain BSD sockets,
// opened on demand on the local network. Replaces SimITL's serial_ws.c
// (libwebsockets, loopback only, always on) in builds without
// libwebsockets that can accept connections, such as the PS Vita: the
// player opens the port from the overlay and connects Betaflight
// Configurator from a computer on the same network.
//
// One thread serves every port: it accepts, does the WebSocket handshake,
// unpacks the Configurator's frames into the UART's receive ring and sends
// what Betaflight wrote as binary frames. Betaflight runs on the simulation
// thread and touches only its own ends of the rings (one producer, one
// consumer each), so no lock is shared with the simulation.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <errno.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/time.h>

#if defined(__vita__)
#include <psp2/kernel/cpu.h>
#include <psp2/kernel/threadmgr.h>
#include <psp2/net/netctl.h>
#else
#include <ifaddrs.h>
#include <net/if.h>
#endif

#include "platform.h"

#include "common/utils.h"
#include "io/serial.h"
#include "drivers/serial_ws.h"

#include "serial_ws_lan.h"

#if defined(MSG_NOSIGNAL)
#define LAN_SEND_FLAGS MSG_NOSIGNAL
#else
#define LAN_SEND_FLAGS 0
#endif

static int wsBasePort = 5760;
static bool wsAllowed = true;  // false: the game turned the Configurator off
static const struct serialPortVTable wsVTable;
static wsPort_t wsSerialPorts[SERIAL_PORT_COUNT];
static bool wsPortOpened[SERIAL_PORT_COUNT];

// --- one connection per port ------------------------------------------------------

typedef struct {
    int listenFd;  // -1: not listening
    int fd;        // the Configurator, -1: none
    bool upgraded; // the handshake is done: WebSocket frames follow
    // the HTTP upgrade request, until its blank line
    char request[2048];
    size_t requestLen;
    // what recv() gave and is not processed yet (the receive ring was full)
    uint8_t in[1024];
    int inPos, inLen;
    // the frame being read
    uint8_t header[14];
    int headerLen, headerNeed;
    uint64_t remaining;
    uint8_t mask[4];
    uint32_t maskPos;
    int opcode;
    uint8_t control[125];
    int controlLen;
} lanConn_t;

static lanConn_t lanConns[SERIAL_PORT_COUNT];
static pthread_mutex_t lanLock = PTHREAD_MUTEX_INITIALIZER;  // open and close
static pthread_t lanThread;
static bool lanThreadStarted;
static volatile int lanRunning;
static int lanClients;  // atomic: connected Configurators

static uint32_t ringNext(uint32_t i, uint32_t size) { return i + 1 >= size ? 0 : i + 1; }

// --- SHA-1 and base64, for Sec-WebSocket-Accept ----------------------------------

static uint32_t rol(uint32_t v, int n) { return (v << n) | (v >> (32 - n)); }

static void sha1(const uint8_t *data, size_t len, uint8_t out[20])
{
    uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
    uint8_t block[64];
    uint64_t bits = (uint64_t)len * 8;
    size_t total = ((len + 8) / 64 + 1) * 64;
    for (size_t off = 0; off < total; off += 64) {
        for (int i = 0; i < 64; i++) {
            size_t p = off + i;
            uint8_t b;
            if (p < len) b = data[p];
            else if (p == len) b = 0x80;
            else if (p >= total - 8) b = (uint8_t)(bits >> (8 * (total - 1 - p)));
            else b = 0;
            block[i] = b;
        }
        uint32_t w[80];
        for (int i = 0; i < 16; i++)
            w[i] = (uint32_t)block[4 * i] << 24 | (uint32_t)block[4 * i + 1] << 16 |
                   (uint32_t)block[4 * i + 2] << 8 | block[4 * i + 3];
        for (int i = 16; i < 80; i++) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
        for (int i = 0; i < 80; i++) {
            uint32_t f, k;
            if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999; }
            else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
            else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
            else { f = b ^ c ^ d; k = 0xCA62C1D6; }
            uint32_t t = rol(a, 5) + f + e + k + w[i];
            e = d; d = c; c = rol(b, 30); b = a; a = t;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
    }
    for (int i = 0; i < 20; i++) out[i] = (uint8_t)(h[i / 4] >> (24 - 8 * (i % 4)));
}

static void base64(const uint8_t *in, size_t len, char *out)
{
    static const char tbl[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < len; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16;
        if (i + 1 < len) v |= (uint32_t)in[i + 1] << 8;
        if (i + 2 < len) v |= in[i + 2];
        out[o++] = tbl[(v >> 18) & 63];
        out[o++] = tbl[(v >> 12) & 63];
        out[o++] = i + 1 < len ? tbl[(v >> 6) & 63] : '=';
        out[o++] = i + 2 < len ? tbl[v & 63] : '=';
    }
    out[o] = '\0';
}

// --- sending ------------------------------------------------------------------------

static bool sendAll(int fd, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    while (len > 0) {
        int n = (int)send(fd, p, len, LAN_SEND_FLAGS);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) return false;
        p += n;
        len -= (size_t)n;
    }
    return true;
}

static bool sendFrame(int fd, int opcode, const uint8_t *data, size_t len)
{
    uint8_t h[4];
    size_t hl = 2;
    h[0] = (uint8_t)(0x80 | opcode);  // a whole message in one frame
    if (len < 126) {
        h[1] = (uint8_t)len;
    } else {  // the rings are far smaller than 64 KB
        h[1] = 126;
        h[2] = (uint8_t)(len >> 8);
        h[3] = (uint8_t)len;
        hl = 4;
    }
    return sendAll(fd, h, hl) && (len == 0 || sendAll(fd, data, len));
}

// --- connections --------------------------------------------------------------------

static void resetFrame(lanConn_t *c)
{
    c->headerLen = 0;
    c->headerNeed = 2;
    c->remaining = 0;
    c->maskPos = 0;
    c->controlLen = 0;
}

static void dropClient(int id)
{
    lanConn_t *c = &lanConns[id];
    wsPort_t *s = &wsSerialPorts[id];
    if (c->fd < 0) return;
    close(c->fd);
    c->fd = -1;
    if (c->upgraded) {
        c->upgraded = false;
        __atomic_store_n(&s->connected, false, __ATOMIC_RELEASE);
        __atomic_sub_fetch(&lanClients, 1, __ATOMIC_RELAXED);
        // nobody will read what is still queued
        __atomic_store_n(&s->port.txBufferTail, __atomic_load_n(&s->port.txBufferHead, __ATOMIC_ACQUIRE),
                         __ATOMIC_RELEASE);
    }
}

static void acceptClient(int id)
{
    lanConn_t *c = &lanConns[id];
    int fd = accept(c->listenFd, NULL, NULL);
    if (fd < 0) return;
    // the newest client gets the port: the Configurator often reconnects
    // before the old socket times out
    dropClient(id);
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);  // MSP replies are small and awaited
    c->fd = fd;
    c->upgraded = false;
    c->requestLen = 0;
    c->inPos = c->inLen = 0;
    resetFrame(c);
}

// The value of an HTTP header, case ignored, copied into out.
static bool headerValue(const char *req, const char *name, char *out, size_t size)
{
    size_t nl = strlen(name);
    for (const char *line = req; line && *line; line = strstr(line, "\r\n") ? strstr(line, "\r\n") + 2 : NULL) {
        if (strncasecmp(line, name, nl) != 0 || line[nl] != ':') continue;
        const char *v = line + nl + 1;
        while (*v == ' ' || *v == '\t') v++;
        size_t n = 0;
        while (v[n] && v[n] != '\r' && v[n] != '\n') n++;
        while (n > 0 && (v[n - 1] == ' ' || v[n - 1] == '\t')) n--;
        if (n >= size) return false;
        memcpy(out, v, n);
        out[n] = '\0';
        return true;
    }
    return false;
}

// Reads the upgrade request from the staged bytes and answers it. False
// drops the client.
static bool handshake(int id)
{
    lanConn_t *c = &lanConns[id];
    wsPort_t *s = &wsSerialPorts[id];
    while (c->inPos < c->inLen) {
        if (c->requestLen + 1 >= sizeof c->request) return false;  // not a WebSocket client
        c->request[c->requestLen++] = (char)c->in[c->inPos++];
        c->request[c->requestLen] = '\0';
        if (c->requestLen >= 4 && memcmp(c->request + c->requestLen - 4, "\r\n\r\n", 4) == 0) break;
    }
    if (c->requestLen < 4 || memcmp(c->request + c->requestLen - 4, "\r\n\r\n", 4) != 0) return true;  // more to come

    char key[64], protocol[64], accept[32];
    if (!headerValue(c->request, "Sec-WebSocket-Key", key, sizeof key)) {
        static const char reply[] =
            "HTTP/1.1 426 Upgrade Required\r\nUpgrade: websocket\r\nConnection: close\r\nContent-Length: 0\r\n\r\n";
        sendAll(c->fd, reply, sizeof reply - 1);
        return false;
    }
    // the Configurator may ask for a subprotocol; one is echoed or the
    // browser refuses the connection
    bool hasProtocol = headerValue(c->request, "Sec-WebSocket-Protocol", protocol, sizeof protocol);
    if (hasProtocol) protocol[strcspn(protocol, ", ")] = '\0';

    char joined[128];
    snprintf(joined, sizeof joined, "%s258EAFA5-E914-47DA-95CA-C5AB0DC85B11", key);
    uint8_t digest[20];
    sha1((const uint8_t *)joined, strlen(joined), digest);
    base64(digest, sizeof digest, accept);

    char reply[320];
    int n = snprintf(reply, sizeof reply,
                     "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                     "Sec-WebSocket-Accept: %s\r\n%s%s%s\r\n",
                     accept, hasProtocol && protocol[0] ? "Sec-WebSocket-Protocol: " : "",
                     hasProtocol && protocol[0] ? protocol : "", hasProtocol && protocol[0] ? "\r\n" : "");
    if (n <= 0 || n >= (int)sizeof reply || !sendAll(c->fd, reply, (size_t)n)) return false;

    c->upgraded = true;
    // drop what was left over for an earlier client so this one does not
    // start on a half reply
    __atomic_store_n(&s->port.txBufferTail, __atomic_load_n(&s->port.txBufferHead, __ATOMIC_ACQUIRE),
                     __ATOMIC_RELEASE);
    __atomic_store_n(&s->connected, true, __ATOMIC_RELEASE);
    __atomic_add_fetch(&lanClients, 1, __ATOMIC_RELAXED);
    return true;
}

static bool rxPush(wsPort_t *s, uint8_t b)
{
    uint32_t head = s->port.rxBufferHead;  // only this thread writes it
    uint32_t next = ringNext(head, s->port.rxBufferSize);
    if (next == __atomic_load_n(&s->port.rxBufferTail, __ATOMIC_ACQUIRE)) return false;  // full
    s->port.rxBuffer[head] = b;
    __atomic_store_n(&s->port.rxBufferHead, next, __ATOMIC_RELEASE);
    return true;
}

// A whole frame was read. False drops the client.
static bool finishFrame(int id)
{
    lanConn_t *c = &lanConns[id];
    bool ok = true;
    if (c->opcode == 0x8) {  // close: answer it and hang up
        sendFrame(c->fd, 0x8, c->control, c->controlLen >= 2 ? 2 : 0);
        ok = false;
    } else if (c->opcode == 0x9) {  // ping
        ok = sendFrame(c->fd, 0xA, c->control, (size_t)c->controlLen);
    }
    resetFrame(c);
    return ok;
}

// The frame header is complete: its length, mask and opcode. False drops
// the client.
static bool parseHeader(int id)
{
    lanConn_t *c = &lanConns[id];
    const uint8_t *h = c->header;
    c->opcode = h[0] & 0x0F;
    uint64_t len = h[1] & 0x7F;
    int p = 2;
    if (len == 126) {
        len = (uint64_t)h[2] << 8 | h[3];
        p = 4;
    } else if (len == 127) {
        len = 0;
        for (int i = 0; i < 8; i++) len = len << 8 | h[2 + i];
        p = 10;
    }
    if (h[1] & 0x80) memcpy(c->mask, h + p, 4);
    else memset(c->mask, 0, 4);
    c->remaining = len;
    c->maskPos = 0;
    c->controlLen = 0;
    if (c->opcode >= 0x8 && len > sizeof c->control) return false;  // control frames are short
    if (c->opcode != 0x0 && c->opcode != 0x1 && c->opcode != 0x2 && c->opcode != 0x8 && c->opcode != 0x9 &&
        c->opcode != 0xA)
        return false;
    return len > 0 || finishFrame(id);
}

// Unpacks the staged bytes into the receive ring, as far as it has room.
// False drops the client.
static bool processFrames(int id)
{
    lanConn_t *c = &lanConns[id];
    wsPort_t *s = &wsSerialPorts[id];
    while (c->inPos < c->inLen) {
        if (c->headerLen < c->headerNeed) {
            c->header[c->headerLen++] = c->in[c->inPos++];
            if (c->headerLen == 2) {
                uint8_t l = c->header[1] & 0x7F;
                c->headerNeed = 2 + (l == 126 ? 2 : l == 127 ? 8 : 0) + ((c->header[1] & 0x80) ? 4 : 0);
            }
            if (c->headerLen == c->headerNeed && !parseHeader(id)) return false;
            continue;
        }
        uint8_t b = c->in[c->inPos] ^ c->mask[c->maskPos & 3];
        if (c->opcode >= 0x8) {
            c->control[c->controlLen++] = b;
        } else if (!rxPush(s, b)) {
            break;  // Betaflight has not read enough yet: keep the rest staged
        }
        c->inPos++;
        c->maskPos++;
        if (--c->remaining == 0 && !finishFrame(id)) return false;
    }
    if (c->inPos >= c->inLen) c->inPos = c->inLen = 0;
    return true;
}

// Sends what Betaflight wrote since the last call, as one binary frame.
static bool drainTx(int id)
{
    wsPort_t *s = &wsSerialPorts[id];
    uint32_t head = __atomic_load_n(&s->port.txBufferHead, __ATOMIC_ACQUIRE);
    uint32_t tail = s->port.txBufferTail;  // only this thread advances it while connected
    if (head == tail) return true;
    uint8_t out[TX_BUFFER_SIZE];
    size_t n = 0;
    while (tail != head && n < sizeof out) {
        out[n++] = s->port.txBuffer[tail];
        tail = ringNext(tail, s->port.txBufferSize);
    }
    __atomic_store_n(&s->port.txBufferTail, tail, __ATOMIC_RELEASE);
    return sendFrame(lanConns[id].fd, 0x2, out, n);
}

static void *serverThread(void *arg)
{
    UNUSED(arg);
#if defined(__vita__)
    // off the simulation's core (application core 1)
    sceKernelChangeThreadCpuAffinityMask(sceKernelGetThreadId(), SCE_KERNEL_CPU_MASK_USER_0 | SCE_KERNEL_CPU_MASK_USER_2);
#endif
    while (lanRunning) {
        fd_set rd;
        FD_ZERO(&rd);
        int maxFd = -1;
        bool client = false, staged = false;
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            lanConn_t *c = &lanConns[i];
            if (c->listenFd >= 0) {
                FD_SET(c->listenFd, &rd);
                if (c->listenFd > maxFd) maxFd = c->listenFd;
            }
            if (c->fd >= 0) {
                client = true;
                if (c->inLen == 0) {
                    FD_SET(c->fd, &rd);
                    if (c->fd > maxFd) maxFd = c->fd;
                } else {
                    staged = true;
                }
            }
        }
        // Betaflight's replies are polled: 2 ms with a Configurator
        // connected, which it waits for between requests anyway
        struct timeval tv = {0, staged ? 1000 : client ? 2000 : 50000};
        int n = select(maxFd + 1, &rd, NULL, NULL, &tv);
        if (!lanRunning) break;
        if (n < 0) {
            if (errno != EINTR) usleep(10000);
            continue;
        }
        for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
            lanConn_t *c = &lanConns[i];
            if (c->listenFd >= 0 && n > 0 && FD_ISSET(c->listenFd, &rd)) acceptClient(i);
            if (c->fd >= 0 && c->inLen == 0 && n > 0 && FD_ISSET(c->fd, &rd)) {
                int r = (int)recv(c->fd, c->in, sizeof c->in, 0);
                if (r <= 0) {
                    dropClient(i);
                    continue;
                }
                c->inPos = 0;
                c->inLen = r;
            }
            if (c->fd < 0) continue;
            bool ok = c->upgraded ? processFrames(i) : handshake(i);
            if (ok && c->upgraded && c->inPos < c->inLen) ok = processFrames(i);  // frames right after the request
            if (ok && c->upgraded) ok = drainTx(i);
            if (!ok) dropClient(i);
        }
    }
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) dropClient(i);
    return NULL;
}

// --- opening and closing ------------------------------------------------------------

static void closeListeners(void)
{
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        if (lanConns[i].listenFd >= 0) close(lanConns[i].listenFd);
        lanConns[i].listenFd = -1;
    }
}

void wsLanHostAddress(char *out, size_t size)
{
    if (!out || size == 0) return;
    out[0] = '\0';
#if defined(__vita__)
    SceNetCtlInfo info;
    memset(&info, 0, sizeof info);
    if (sceNetCtlInetGetInfo(SCE_NETCTL_INFO_GET_IP_ADDRESS, &info) >= 0 && info.ip_address[0] &&
        strcmp(info.ip_address, "0.0.0.0") != 0) {
        snprintf(out, size, "%s", info.ip_address);
    }
#else
    struct ifaddrs *list = NULL;
    if (getifaddrs(&list) != 0) return;
    for (struct ifaddrs *a = list; a; a = a->ifa_next) {
        if (!a->ifa_addr || a->ifa_addr->sa_family != AF_INET) continue;
        if (!(a->ifa_flags & IFF_UP) || (a->ifa_flags & IFF_LOOPBACK)) continue;
        inet_ntop(AF_INET, &((struct sockaddr_in *)a->ifa_addr)->sin_addr, out, (socklen_t)size);
        break;
    }
    freeifaddrs(list);
#endif
}

int wsLanOpen(char *error, size_t errorSize)
{
    pthread_mutex_lock(&lanLock);
    if (lanThreadStarted) {
        pthread_mutex_unlock(&lanLock);
        return 0;
    }
#define LAN_FAIL(...)                                          \
    do {                                                       \
        if (error && errorSize) snprintf(error, errorSize, __VA_ARGS__); \
        closeListeners();                                      \
        pthread_mutex_unlock(&lanLock);                        \
        return -1;                                             \
    } while (0)
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) lanConns[i].fd = lanConns[i].listenFd = -1;
    if (!wsAllowed) LAN_FAIL("The game turned the Configurator connection off.");
    int listening = 0;
    for (int i = 0; i < SERIAL_PORT_COUNT; i++) {
        lanConn_t *c = &lanConns[i];
        if (!wsPortOpened[i]) continue;
        int port = wsBasePort + i + 1;
        // (on the PS Vita the first socket also starts the console's
        // network stack)
        int fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) LAN_FAIL("Could not create a network socket (%s).", strerror(errno));
        c->listenFd = fd;
        int one = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof addr);
        addr.sin_family = AF_INET;
        addr.sin_port = htons((uint16_t)port);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(fd, (struct sockaddr *)&addr, sizeof addr) != 0)
            LAN_FAIL("Port %d is already in use (%s).", port, strerror(errno));
        if (listen(fd, 2) != 0) LAN_FAIL("Could not listen on port %d (%s).", port, strerror(errno));
        listening++;
    }
    if (listening == 0) LAN_FAIL("Betaflight has no serial port for the Configurator.");
    char host[64];
    wsLanHostAddress(host, sizeof host);
    if (!host[0]) LAN_FAIL("Not connected to a network: turn on Wi-Fi and try again.");

    lanRunning = 1;
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 64 * 1024);  // (the Vita's default is 32 KB)
    int r = pthread_create(&lanThread, &attr, serverThread, NULL);
    pthread_attr_destroy(&attr);
    if (r != 0) {
        lanRunning = 0;
        LAN_FAIL("Could not start the Configurator's thread.");
    }
#undef LAN_FAIL
    lanThreadStarted = true;
    pthread_mutex_unlock(&lanLock);
    return 0;
}

void wsLanClose(void)
{
    pthread_mutex_lock(&lanLock);
    if (lanThreadStarted) {
        lanRunning = 0;
        pthread_join(lanThread, NULL);  // wakes within one select() timeout
        lanThreadStarted = false;
        closeListeners();
    }
    pthread_mutex_unlock(&lanLock);
}

int wsLanIsOpen(void)
{
    return lanThreadStarted ? 1 : 0;
}

// --- Betaflight's side: the UART ------------------------------------------------------

serialPort_t *serialWsOpen(serialPortIdentifier_e identifier, serialReceiveCallbackPtr rxCallback,
                           void *rxCallbackData, uint32_t baudRate, portMode_e mode, portOptions_e options)
{
    int id = findSerialPortIndexByIdentifier(identifier);
    if (id < 0 || id >= (int)ARRAYLEN(wsSerialPorts)) {
        return NULL;
    }
    wsPort_t *s = &wsSerialPorts[id];
    if (!wsPortOpened[id]) {
        // the rings are set up once: Betaflight reopens its ports when it
        // reboots, maybe while the server thread is using them
        s->id = (uint8_t)id;
        s->port.rxBufferHead = s->port.rxBufferTail = 0;
        s->port.txBufferHead = s->port.txBufferTail = 0;
        s->port.rxBufferSize = RX_BUFFER_SIZE;
        s->port.txBufferSize = TX_BUFFER_SIZE;
        s->port.rxBuffer = s->rxBuffer;
        s->port.txBuffer = s->txBuffer;
        lanConns[id].fd = lanConns[id].listenFd = -1;
        wsPortOpened[id] = true;
    }
    s->port.vTable = &wsVTable;
    s->port.rxCallback = rxCallback;
    s->port.rxCallbackData = rxCallbackData;
    s->port.mode = mode;
    s->port.baudRate = baudRate;
    s->port.options = options;
    return (serialPort_t *)s;
}

static uint32_t wsTotalRxBytesWaiting(const serialPort_t *instance)
{
    uint32_t head = __atomic_load_n(&instance->rxBufferHead, __ATOMIC_ACQUIRE);
    uint32_t tail = instance->rxBufferTail;
    return head >= tail ? head - tail : instance->rxBufferSize + head - tail;
}

static uint32_t wsTotalTxBytesFree(const serialPort_t *instance)
{
    const wsPort_t *s = (const wsPort_t *)instance;
    // Without a client nothing drains the buffer, and Betaflight's blocking
    // writes (the CLI) would spin forever. Report it empty: wsWrite() drops
    // the bytes, like a USB VCP with no host.
    if (!__atomic_load_n(&s->connected, __ATOMIC_ACQUIRE)) {
        return instance->txBufferSize - 1;
    }
    uint32_t head = instance->txBufferHead;
    uint32_t tail = __atomic_load_n(&instance->txBufferTail, __ATOMIC_ACQUIRE);
    uint32_t used = head >= tail ? head - tail : instance->txBufferSize + head - tail;
    return (instance->txBufferSize - 1) - used;
}

static bool isWsTransmitBufferEmpty(const serialPort_t *instance)
{
    return __atomic_load_n(&instance->txBufferTail, __ATOMIC_ACQUIRE) == instance->txBufferHead;
}

static uint8_t wsRead(serialPort_t *instance)
{
    uint32_t tail = instance->rxBufferTail;
    uint8_t ch = instance->rxBuffer[tail];
    __atomic_store_n(&instance->rxBufferTail, ringNext(tail, instance->rxBufferSize), __ATOMIC_RELEASE);
    return ch;
}

static void wsWrite(serialPort_t *instance, uint8_t ch)
{
    wsPort_t *s = (wsPort_t *)instance;
    // no client: drop the byte (see wsTotalTxBytesFree)
    if (!__atomic_load_n(&s->connected, __ATOMIC_ACQUIRE)) {
        return;
    }
    uint32_t head = instance->txBufferHead;
    instance->txBuffer[head] = ch;
    __atomic_store_n(&instance->txBufferHead, ringNext(head, instance->txBufferSize), __ATOMIC_RELEASE);
}

// --- SimITL's serial API ------------------------------------------------------------
// The server runs on its own thread and only while the player has opened it,
// so SimITL's websocket thread (not started on the PS Vita) has nothing to do.

void wsDataIn(wsPort_t *instance, uint8_t *ch, int size)
{
    UNUSED(instance);
    UNUSED(ch);
    UNUSED(size);
}

void wsDataOut(wsPort_t *instance) { UNUSED(instance); }
void wsUpdate(void) {}
void wsCancel(void) {}
void wsRestart(void) {}
// fpv_global_terminate: the player opens the port again after the next init
void wsStop(void) { wsLanClose(); }
void wsSetEnabled(int enabled)
{
    wsAllowed = enabled != 0;
    if (!wsAllowed) wsLanClose();
}
void wsSetBasePort(int basePort) { wsBasePort = basePort; }
int wsGetBasePort(void) { return wsBasePort; }
int wsGetClientCount(void) { return __atomic_load_n(&lanClients, __ATOMIC_RELAXED); }
int wsActivePortCount(void) { return 0; }

static const struct serialPortVTable wsVTable = {
    .serialWrite = wsWrite,
    .serialTotalRxWaiting = wsTotalRxBytesWaiting,
    .serialTotalTxFree = wsTotalTxBytesFree,
    .serialRead = wsRead,
    .serialSetBaudRate = NULL,
    .isSerialTransmitBufferEmpty = isWsTransmitBufferEmpty,
    .setMode = NULL,
    .setCtrlLineStateCb = NULL,
    .setBaudRateCb = NULL,
    .writeBuf = NULL,
    .beginWrite = NULL,
    .endWrite = NULL,
};
