// libfpv bridge - the PNG writer (png_write.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "png_write.h"

#include "platform.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned long g_crc_table[256];

static unsigned long crc32_update(unsigned long crc, const unsigned char *p, size_t n) {
    if (!g_crc_table[1]) {
        for (unsigned long i = 0; i < 256; i++) {
            unsigned long c = i;
            for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320UL ^ (c >> 1) : c >> 1;
            g_crc_table[i] = c;
        }
    }
    crc ^= 0xFFFFFFFFUL;
    while (n--) crc = g_crc_table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
    return crc ^ 0xFFFFFFFFUL;
}

static void put_be32(unsigned char *p, unsigned long v) {
    p[0] = (unsigned char)(v >> 24);
    p[1] = (unsigned char)(v >> 16);
    p[2] = (unsigned char)(v >> 8);
    p[3] = (unsigned char)v;
}

static void png_chunk(FILE *f, const char *type, const unsigned char *data, unsigned long len) {
    unsigned char hdr[8];
    put_be32(hdr, len);
    memcpy(hdr + 4, type, 4);
    fwrite(hdr, 1, 8, f);
    if (len) fwrite(data, 1, len, f);
    unsigned long crc = crc32_update(0, (const unsigned char *)type, 4);
    crc = crc32_update(crc, data, len);
    unsigned char c[4];
    put_be32(c, crc);
    fwrite(c, 1, 4, f);
}

int png_write_rgba(const char *path, const unsigned char *rgba, unsigned w, unsigned h) {
    size_t row = (size_t)w * 4 + 1;
    size_t raw_len = row * h;
    size_t blocks = (raw_len + 65534) / 65535;
    size_t z_len = 2 + raw_len + blocks * 5 + 4;
    unsigned char *raw = (unsigned char *)malloc(raw_len);
    unsigned char *z = (unsigned char *)malloc(z_len);
    if (!raw || !z) {
        free(raw);
        free(z);
        return 0;
    }
    for (unsigned y = 0; y < h; y++) {
        raw[y * row] = 0;  // filter: none
        memcpy(raw + y * row + 1, rgba + (size_t)y * w * 4, (size_t)w * 4);
    }
    size_t o = 0;
    z[o++] = 0x78;
    z[o++] = 0x01;
    unsigned long a = 1, b = 0;
    for (size_t i = 0; i < raw_len; i++) {
        a = (a + raw[i]) % 65521;
        b = (b + a) % 65521;
    }
    for (size_t pos = 0; pos < raw_len;) {
        size_t n = raw_len - pos > 65535 ? 65535 : raw_len - pos;
        z[o++] = pos + n == raw_len ? 1 : 0;
        z[o++] = (unsigned char)n;
        z[o++] = (unsigned char)(n >> 8);
        z[o++] = (unsigned char)~n;
        z[o++] = (unsigned char)(~n >> 8);
        memcpy(z + o, raw + pos, n);
        o += n;
        pos += n;
    }
    put_be32(z + o, (b << 16) | a);
    o += 4;

    FILE *f = plat_create(path, 1);
    int ok = 0;
    if (f) {
        static const unsigned char sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
        unsigned char ihdr[13];
        put_be32(ihdr, w);
        put_be32(ihdr + 4, h);
        ihdr[8] = 8;   // bit depth
        ihdr[9] = 6;   // RGBA
        ihdr[10] = 0;  // deflate
        ihdr[11] = 0;
        ihdr[12] = 0;
        fwrite(sig, 1, 8, f);
        png_chunk(f, "IHDR", ihdr, 13);
        png_chunk(f, "IDAT", z, (unsigned long)o);
        png_chunk(f, "IEND", NULL, 0);
        ok = fclose(f) == 0;
    }
    free(raw);
    free(z);
    return ok;
}
