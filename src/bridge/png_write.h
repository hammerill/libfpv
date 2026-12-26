// libfpv bridge - a minimal PNG writer (stored, uncompressed): libfpv's
// textures are small and written rarely, and a game that can only load
// textures from files reads them (include/libfpv_bridge.h, texture_dir).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#ifndef LIBFPV_BRIDGE_PNG_WRITE_H
#define LIBFPV_BRIDGE_PNG_WRITE_H

#include <wchar.h>

// RGBA8, straight alpha, rows top to bottom. Returns 1 on success.
int png_write_rgba(const wchar_t *path, const unsigned char *rgba, unsigned width, unsigned height);

#endif
