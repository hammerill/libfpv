/*
 * fpv_video_osd.h - the analog OSD as the goggles show it, for the
 * fpv_video_*.h renderers next to it, which include it by themselves (keep
 * the files together). Plain C, no graphics API.
 *
 * The flight controller's OSD chip writes black and white pixels into the
 * video before the transmitter. What reaches the screen is those pixels
 * after the goggles' decoder, measured on a DVR of a pilot's goggles
 * (docs/DECISIONS.md D70, tools/sessions/video):
 *
 *  - the luma through a short filter along the line, with a faint ringing
 *    after each edge;
 *  - false colour (cross-colour). The decoder tells colour from luma with a
 *    comb: the subcarrier turns half a cycle from a line to the next, so it
 *    takes the difference between neighbouring lines for colour. What is the
 *    same on both lines (an upright stroke) stays white; what changes (a
 *    diagonal, a serif, a stroke's end) comes out coloured, in a hue set by
 *    where it falls on the subcarrier.
 *
 * Both depend only on the glyphs, so they are worked out here once each time
 * the OSD changes, and the shader looks the result up.
 *
 * The picture (RGBA8, FPV_VIDEO_OSD_W wide, linear filtering, rows from the
 * top): two blocks of `lines` + 2 rows, a row a glyph line, with an empty row
 * above and below. x is the signal's 720 samples.
 *   first block:  R = white, G = cover: luma = luma * (1 - cover) + white,
 *                 each (byte - 64) / 128
 *   second block: RG = colour (I, Q), BA = the colour per unit of the luma
 *                 behind, to subtract: (RG - luma * BA), each (byte - 128) / 256,
 *                 turned by fpv_video_osd_phase()
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_VIDEO_OSD_H
#define FPV_VIDEO_OSD_H

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#include "libfpv.h"

#define FPV_VIDEO_OSD_W 720
#define FPV_VIDEO_OSD_MAX_H (2 * (FPV_OSD_ROWS * 18 + 2))

typedef struct fpv_video_osd {
    unsigned char *pixels;     /* FPV_VIDEO_OSD_W x height, NULL until the first update */
    int lines, height;         /* glyph lines (18 a row); rows of `pixels` */
    int pal, fitted;
    unsigned char grid[FPV_OSD_ROWS * FPV_OSD_COLS];
} fpv_video_osd;

/* The OSD rows the picture shows: 13 on NTSC when Betaflight's video system
 * is NTSC (234 lines of 240), else all 16. */
static int fpv_video_osd_rows(const fpv_frame *f) {
    /* a libfpv older than osd_rows: 13 on NTSC */
    if (f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, osd_rows) + sizeof(uint32_t) &&
        f->video_feed.osd_rows)
        return f->video_feed.osd_rows < FPV_OSD_ROWS ? 13 : FPV_OSD_ROWS;
    return f->video_feed.system == FPV_VIDEO_PAL ? FPV_OSD_ROWS : 13;
}

/* The glyph line under a frame row (0 at the picture's top edge, 2 a field
 * line, both fields alike: the chip writes the same lines in both, so the
 * OSD holds still while the camera's picture alternates): row * map[0] +
 * map[1], in glyph lines from the grid's top edge. NTSC's 13 rows start a
 * little above the picture, PAL's 16 fill its 288 lines. All 16 on NTSC's
 * 240 can't be real: they are drawn over the frame's 480 rows, squeezed
 * into 0.95 of the picture, so that every glyph line shows in every field. */
static void fpv_video_osd_map(const fpv_frame *f, float map[2]) {
    int lines = fpv_video_osd_rows(f) * 18, active = f->video_feed.system == FPV_VIDEO_PAL ? 288 : 240;
    float s = 0.5f, top = active < 288 ? -4.25f : 0.0f;
    if (lines > active) {
        s = (float)lines / (0.95f * 2.0f * (float)active);
        top = 0.025f * 2.0f * (float)active;
    }
    map[0] = s;
    map[1] = -top * s;
}

/* The subcarrier's phase against the glyphs in this field, in turns. NTSC:
 * 227.5 cycles a line and 262 or 263 lines a field, so + - - +; PAL 283.75
 * and 312 or 313, eight fields. The camera's crystal isn't locked to its
 * lines, so the hue also turns slowly (0.009 of a turn a field on the DVR). */
static float fpv_video_osd_phase(const fpv_video_feed *vf) {
    static const float pal[8] = {0.0f, 0.5f, 0.75f, 0.25f, 0.5f, 0.0f, 0.25f, 0.75f};
    uint32_t n = vf->field % 8000u; /* a whole number of both cycles and of the slow turn's */
    float p = vf->system == FPV_VIDEO_PAL ? pal[n % 8u] : (((n + 1u) / 2u) % 2u) * 0.5f;
    p -= 0.009f * (float)n;
    return p - (float)floor(p);
}

static unsigned char fpv_video_osd__byte(float v, float scale, float zero) {
    v = v * scale + zero + 0.5f;
    return (unsigned char)(v < 0.0f ? 0.0f : v > 255.0f ? 255.0f : v);
}

/* A glyph line of the grid as the chip writes it, at the signal's samples:
 * white and cover, 0..1. A font pixel is two samples wide and column 0
 * starts 8 samples into the line (column 29 is cut at its end); `fitted`
 * squeezes the grid to 0.95 of the line. */
static void fpv_video_osd__line(const unsigned char *grid, const fpv_texture *font, int lines, int ln, int fitted,
                                float *white, float *cover) {
    memset(white, 0, FPV_VIDEO_OSD_W * sizeof(float));
    memset(cover, 0, FPV_VIDEO_OSD_W * sizeof(float));
    if (ln < 0 || ln >= lines) return;
    const float width = fitted ? 1.9f : 2.0f, left = fitted ? 18.0f : 8.0f;
    const unsigned char *row = grid + (ln / 18) * FPV_OSD_COLS;
    for (int c = 0; c < FPV_OSD_COLS; c++) {
        unsigned g = row[c];
        if (g == 0 || g == ' ') continue;
        const unsigned char *src = font->rgba + (((size_t)(g / 16) * 18 + ln % 18) * font->width + (g % 16) * 12) * 4;
        for (int x = 0; x < 12; x++, src += 4) {
            float x0 = left + (float)(c * 12 + x) * width, x1 = x0 + width;
            if (!src[3]) continue;
            for (int i = (int)x0; i < FPV_VIDEO_OSD_W && (float)i < x1; i++) {
                float a = x0 > (float)i ? x0 : (float)i, b = x1 < (float)i + 1.0f ? x1 : (float)i + 1.0f;
                if (b <= a) continue;
                cover[i] += b - a;
                if (src[0] > 127) white[i] += b - a;
            }
        }
    }
}

/* Works the OSD of `f` out again when its grid changed. Returns 1 when
 * `pixels` changed (upload it), 0 when it did not, -1 without a font. Only
 * the rows that changed are worked out again, a fraction of a millisecond. */
static int fpv_video_osd_update(fpv_video_osd *o, const fpv_frame *f, const fpv_texture *font) {
    /* the luma's filter along the line, from 2 samples before to 6 after; the
       chip's white over the picture's peak (it clips), its black a bit above 0 */
    static const float tap[9] = {-0.040f, 0.111f, 0.685f, 0.238f, -0.128f, 0.089f, 0.048f, -0.045f, 0.042f};
    const float whiteLevel = 1.15f, blackLevel = 0.03f, gain = 0.55f;
    enum { W = FPV_VIDEO_OSD_W, R = 8 };
    const int rows = fpv_video_osd_rows(f), lines = rows * 18, pal = f->video_feed.system == FPV_VIDEO_PAL;
    const int fitted = lines > (pal ? 288 : 240), comb = pal ? 2 : 1;
    const int all = !o->pixels || o->lines != lines || o->pal != pal || o->fitted != fitted;
    if (!all && !memcmp(o->grid, f->osd, sizeof o->grid)) return 0;
    if (!font->rgba) return -1;
    if (!o->pixels) o->pixels = (unsigned char *)malloc((size_t)W * FPV_VIDEO_OSD_MAX_H * 4);
    if (!o->pixels) return -1;
    if (all) {
        o->lines = lines, o->pal = pal, o->fitted = fitted, o->height = 2 * (lines + 2);
        memset(o->pixels, 64, (size_t)W * (lines + 2) * 4);
        memset(o->pixels + (size_t)W * (lines + 2) * 4, 128, (size_t)W * (lines + 2) * 4);
    }
    /* the subcarrier along the line, and the decoder's low-pass (sigma 3 samples) */
    float cs[W], sn[W], lp[2 * R + 1], sum = 0;
    const double cycles = (pal ? 4433618.75 : 3579545.0) / 13.5e6, turn = 6.283185307179586;
    for (int i = 0; i < W; i++) cs[i] = (float)cos(turn * cycles * i), sn[i] = (float)sin(turn * cycles * i);
    for (int i = -R; i <= R; i++) sum += lp[i + R] = (float)exp(-0.5 * i * i / 9.0);
    for (int i = 0; i <= 2 * R; i++) lp[i] *= gain / sum;

    float w[3][W], a[3][W], dw[W], da[W];
    for (int ln = 0; ln < lines; ln++) {
        /* a line shows its own glyphs and, in colour, its neighbours' */
        int changed = all;
        for (int k = -comb; k <= comb && !changed; k += comb) {
            int r = (ln + k) / 18;
            if (ln + k >= 0 && ln + k < lines)
                changed = memcmp(o->grid + r * FPV_OSD_COLS, f->osd + r * FPV_OSD_COLS, FPV_OSD_COLS) != 0;
        }
        if (!changed) continue;
        for (int k = 0; k < 3; k++) fpv_video_osd__line(f->osd, font, lines, ln + (k - 1) * comb, fitted, w[k], a[k]);
        unsigned char reach[W + 1]; /* samples within the filters' reach of a glyph */
        memset(reach, 0, sizeof reach);
        for (int i = 0; i < W; i++) {
            for (int k = 0; k < 3; k++) w[k][i] = w[k][i] * whiteLevel + (a[k][i] - w[k][i]) * blackLevel;
            dw[i] = w[1][i] - 0.5f * (w[0][i] + w[2][i]);
            da[i] = a[1][i] - 0.5f * (a[0][i] + a[2][i]);
            if (a[0][i] + a[1][i] + a[2][i] > 0.0f)
                for (int j = i < R ? 0 : i - R; j <= i + R && j < W; j++) reach[j] = 1;
        }
        /* the phase the subcarrier has gained on this line */
        const double lt = pal ? 0.7516 * ln : 0.5 * ln;
        const float lc = (float)cos(turn * lt), ls = (float)sin(turn * lt);
        const float vs = pal && (ln & 1) ? -1.0f : 1.0f; /* PAL turns V over every other line */
        unsigned char *p = o->pixels + (size_t)(ln + 1) * W * 4, *q = p + (size_t)(lines + 2) * W * 4;
        for (int i = 0; i < W; i++, p += 4, q += 4) {
            if (!reach[i]) {
                p[0] = p[1] = 64;
                q[0] = q[1] = q[2] = q[3] = 128;
                continue;
            }
            float sw = 0, sa = 0, wc = 0, wq = 0, ac = 0, aq = 0;
            for (int k = 0; k < 9; k++) {
                int j = i - (k - 2);
                if (j >= 0 && j < W) sw += tap[k] * w[1][j], sa += tap[k] * a[1][j];
            }
            for (int k = -R; k <= R; k++) {
                int j = i + k;
                if (j < 0 || j >= W) continue;
                float g = lp[k + R];
                wc += g * dw[j] * cs[j], wq += g * dw[j] * sn[j];
                ac += g * da[j] * cs[j], aq += g * da[j] * sn[j];
            }
            p[0] = fpv_video_osd__byte(sw, 128.0f, 64.0f);
            p[1] = fpv_video_osd__byte(sa, 128.0f, 64.0f);
            q[0] = fpv_video_osd__byte(wc * lc - wq * ls, 256.0f, 128.0f);
            q[1] = fpv_video_osd__byte((wc * ls + wq * lc) * vs, 256.0f, 128.0f);
            q[2] = fpv_video_osd__byte(ac * lc - aq * ls, 256.0f, 128.0f);
            q[3] = fpv_video_osd__byte((ac * ls + aq * lc) * vs, 256.0f, 128.0f);
        }
    }
    memcpy(o->grid, f->osd, sizeof o->grid);
    return 1;
}

static void fpv_video_osd_free(fpv_video_osd *o) {
    free(o->pixels);
    memset(o, 0, sizeof *o);
}

#endif
