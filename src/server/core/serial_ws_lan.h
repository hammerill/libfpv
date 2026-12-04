// libfpv - the Configurator's port opened on demand on the local network
// (serial_ws_lan.c): builds without libwebsockets that can still accept
// connections, such as the PS Vita.
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// Starts listening on every network interface, one port per UART Betaflight
// opened (UART1 on the base port + 1). 0 on success (or already open), -1
// with the reason in `error`.
int wsLanOpen(char *error, size_t errorSize);
// Closes the port and drops the connected Configurator. Waits for the
// server's thread.
void wsLanClose(void);
int wsLanIsOpen(void);
// This device's address on the local network ("192.168.1.20"), or "" when
// it has none.
void wsLanHostAddress(char *out, size_t size);

#ifdef __cplusplus
}
#endif
