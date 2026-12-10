/*
 * libfpv - Betaflight's blackbox device: its log goes into memory, which
 * libfpv's flight recorder takes (bfb_blackbox_take) and saves as a .bbl
 * next to each recorded flight. In place of SimITL's blackbox_io_fake.c,
 * which writes one blackbox.bbl in the working folder. The device is
 * "serial" to Betaflight (the simplest it knows: no flash, no SD card).
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "platform.h"

#ifdef USE_BLACKBOX

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_io.h"
#include "common/maths.h"

#include "bf_bridge.h"

int32_t blackboxHeaderBudget;

/* What Betaflight wrote since the recorder last took it. If nobody takes
 * it (no recorder), it stops growing at the cap: the bytes past it are lost,
 * the log cut, never a crash. */
#define LIBFPV_BB_CAP (8u << 20)
static uint8_t *bbBuf;
static size_t bbLen, bbSize;
static bool bbOpen;

static void bbPut(const uint8_t *p, size_t n) {
    if (!bbOpen || n == 0) return;
    if (bbLen + n > bbSize) {
        size_t want = bbSize ? bbSize : 4096;
        while (want < bbLen + n) want *= 2;
        if (want > LIBFPV_BB_CAP) want = LIBFPV_BB_CAP;
        if (want < bbLen + n) return;
        uint8_t *b = (uint8_t *)realloc(bbBuf, want);
        if (!b) return;
        bbBuf = b;
        bbSize = want;
    }
    memcpy(bbBuf + bbLen, p, n);
    bbLen += n;
}

size_t bfb_blackbox_take(uint8_t *out, size_t cap) {
    size_t n = bbLen < cap ? bbLen : cap;
    if (n == 0) return 0;
    memcpy(out, bbBuf, n);
    memmove(bbBuf, bbBuf + n, bbLen - n);
    bbLen -= n;
    return n;
}

size_t bfb_blackbox_pending(void) { return bbLen; }

void bfb_blackbox_enable(bool on) {
    uint8_t want = on ? BLACKBOX_DEVICE_SERIAL : BLACKBOX_DEVICE_NONE;
    if (blackboxConfig()->device == want || bfb_is_armed()) return;
    blackboxConfigMutable()->device = want;
    blackboxInit();
}

void blackboxOpen(void) {}

void blackboxWrite(uint8_t value) { bbPut(&value, 1); }

int blackboxWriteString(const char *s) {
    size_t n = strlen(s);
    bbPut((const uint8_t *)s, n);
    return (int)n;
}

void blackboxDeviceFlush(void) {}
bool blackboxDeviceFlushForce(void) { return true; }
bool blackboxDeviceFlushForceComplete(void) { return true; }

bool blackboxDeviceOpen(void) {
    if (blackboxConfig()->device != BLACKBOX_DEVICE_SERIAL) return false;
    bbOpen = true;
    return true;
}

void blackboxDeviceClose(void) { bbOpen = false; }

bool blackboxDeviceBeginLog(void) { return true; }
bool blackboxDeviceEndLog(bool retainLog) {
    UNUSED(retainLog);
    return true;
}

bool isBlackboxDeviceFull(void) { return false; }
bool isBlackboxDeviceWorking(void) { return blackboxConfig()->device == BLACKBOX_DEVICE_SERIAL; }
int32_t blackboxGetLogNumber(void) { return 0; }
int8_t blackboxGetLogFileNo(void) { return 0; }

void blackboxReplenishHeaderBudget(void) { blackboxHeaderBudget = BLACKBOX_MAX_ACCUMULATED_HEADER_BUDGET; }

blackboxBufferReserveStatus_e blackboxDeviceReserveBufferSpace(int32_t bytes) {
    UNUSED(bytes);
    return BLACKBOX_RESERVE_SUCCESS;
}

#ifdef USE_FLASHFS
void blackboxEraseAll(void) {}
bool isBlackboxErased(void) { return true; }
#endif

#endif /* USE_BLACKBOX */
