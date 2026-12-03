// libfpv - Betaflight OSD rendering.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "osd/osd.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

#include "util/log.h"
#if defined(LIBFPV_FONTS_EXTERNAL)
#include "util/fs.h"
#include "util/platform.h"
#else
#include "util/embedded.h"
#endif

namespace fpv {

bool parseMcmFont(const char *text, size_t size, std::vector<uint8_t> &rgba, int atlasW, int xOffset) {
    std::vector<uint8_t> bytes;
    bytes.reserve(256 * 64);
    size_t i = 0;
    // skip header line
    while (i < size && text[i] != '\n') i++;
    while (i < size && bytes.size() < 256 * 64) {
        while (i < size && (text[i] == '\n' || text[i] == '\r' || text[i] == ' ')) i++;
        if (i + 8 > size) break;
        uint8_t b = 0;
        for (int k = 0; k < 8; k++) {
            char c = text[i + k];
            if (c != '0' && c != '1') return false;
            b = (uint8_t)((b << 1) | (c == '1'));
        }
        bytes.push_back(b);
        i += 8;
    }
    if (bytes.size() < 256 * 64) return false;
    for (int g = 0; g < 256; g++) {
        int gx = (g % 16) * OsdRenderer::kGlyphW + xOffset, gy = (g / 16) * OsdRenderer::kGlyphH;
        for (int p = 0; p < OsdRenderer::kGlyphW * OsdRenderer::kGlyphH; p++) {
            uint8_t byte = bytes[g * 64 + p / 4];
            int v = (byte >> (6 - 2 * (p % 4))) & 3;
            int px = gx + p % OsdRenderer::kGlyphW, py = gy + p / OsdRenderer::kGlyphW;
            uint8_t *o = &rgba[((size_t)py * atlasW + px) * 4];
            if (v == 0) {  // black (outline)
                o[0] = o[1] = o[2] = 0;
                o[3] = 255;
            } else if (v == 2) {  // white
                o[0] = o[1] = o[2] = 255;
                o[3] = 255;
            } else {  // transparent
                o[0] = o[1] = o[2] = o[3] = 0;
            }
        }
    }
    return true;
}

#if defined(LIBFPV_FONTS_EXTERNAL)
// Split builds ship Betaflight's fonts (GPL-3.0) as files, not inside the
// library (docs/DECISIONS.md, D37): LIBFPV_FONT_DIR, else the libfpv-fonts
// folder next to the library, else the libfpv runtime's (D42).
static std::string fontDirectory() {
    std::string dir = envUtf8("LIBFPV_FONT_DIR");
    if (!dir.empty()) return dir;
    return splitBuildPath("libfpv-fonts");
}
#endif

OsdRenderer::OsdRenderer() {
    m_atlas.assign((size_t)kAtlasW * kAtlasH * 4, 0);
    const char *names[kFonts] = {"betaflight-default.mcm", "betaflight-bold.mcm"};
    int loaded = 0;
#if defined(LIBFPV_FONTS_EXTERNAL)
    std::string dir = fontDirectory();
    for (int f = 0; f < kFonts; f++) {
        std::string text;
        if (readTextFile(pathFromUtf8(dir) / names[f], text) &&
            parseMcmFont(text.data(), text.size(), m_atlas, kAtlasW, f * kGlyphW * 16))
            loaded++;
    }
    m_ok = loaded == kFonts;
    if (!m_ok) FPV_LOGE("OSD fonts missing or corrupt in %s (ship the libfpv-fonts folder next to libfpv, or install the libfpv runtime)", dir.c_str());
#else
    for (int f = 0; f < kFonts; f++) {
        for (size_t i = 0; i < kEmbeddedFontsCount; i++) {
            if (std::string(kEmbeddedFonts[i].path) == names[f] &&
                parseMcmFont((const char *)kEmbeddedFonts[i].data, kEmbeddedFonts[i].size, m_atlas, kAtlasW,
                             f * kGlyphW * 16))
                loaded++;
        }
    }
    m_ok = loaded == kFonts;
    if (!m_ok) FPV_LOGE("OSD font missing or corrupt");
#endif
}

void OsdRenderer::viewport(float width, float height, int style, float aspect, float &x, float &y, float &w,
                           float &h) {
    if (style == FPV_OSD_STYLE_HD) aspect = 16.0f / 9.0f;
    else if (!(aspect > 0.5f && aspect < 4.0f)) aspect = kAnalogAspect;
    w = width;
    h = width / aspect;
    if (h > height) {
        h = height;
        w = height * aspect;
    }
    x = (width - w) * 0.5f;
    y = (height - h) * 0.5f;
}

static bool blank(uint8_t c) { return c == 0 || c == ' '; }

const fpv_draw_data *OsdRenderer::drawData(const uint8_t *osd, float width, float height, int style, int rows,
                                           bool ntscLines, float aspect, bool runs) {
    rows = std::clamp(rows, 1, FPV_OSD_ROWS);
#if defined(__vita__)
    const bool glyphs = !runs;
    if (glyphs && m_glyphData && m_glyphKey.width == width && m_glyphKey.height == height &&
        m_glyphKey.aspect == aspect && m_glyphKey.style == style && m_glyphKey.rows == rows && m_glyphKey.ntscLines == ntscLines &&
        std::memcmp(m_glyphKey.osd, osd, sizeof(m_glyphKey.osd)) == 0)
        return m_glyphData;
    m_glyphData = nullptr;
#else
    const bool glyphs = false;
    (void)runs;
#endif
    m_buffer.clear();
    float vx, vy, vw, vh;
    viewport(width, height, style, aspect, vx, vy, vw, vh);
    // Analog: the OSD chip's own grid as the analog renderers draw it, cells
    // of 24 of the line's 720 samples by 18 field lines, column 0 nine
    // samples in (column 29 is cut at the right edge); NTSC's 13 rows start
    // two of its 240 lines above the picture, PAL's 16 fill its 288; all 16
    // rows on NTSC's 240 lines fit 0.95 of the picture around its centre. HD
    // uses a margin and bigger cells the way HD goggles render the same 30x16
    // Betaflight canvas.
    const bool hd = style == FPV_OSD_STYLE_HD, ntsc = rows < FPV_OSD_ROWS;
    const bool fitted = !hd && !ntsc && ntscLines;
    float marginX = hd ? vw * 0.06f : fitted ? vw * 0.025f : vw * (9.0f / 720.0f);
    float marginY = hd ? vh * 0.04f : fitted ? vh * 0.025f : ntsc ? vh * (-2.0f / 240.0f) : 0.0f;
    float cw = hd || fitted ? (vw - 2 * marginX) / FPV_OSD_COLS : vw * (24.0f / 720.0f);
    float ch = hd || fitted ? (vh - 2 * marginY) / rows : ntsc ? vh * (18.0f / 240.0f) : vh / FPV_OSD_ROWS;
    DrawListStorage &l = m_buffer.newList();
    int font = style == FPV_OSD_STYLE_HD ? 1 : 0;
    // Each glyph goes in font pixel by font pixel, as the analog video
    // renderers' OSD chip picture does: a quad per run of same-coloured font
    // pixels in a glyph row, every vertex of it on the centre of one atlas
    // texel, so any filtering (games sample the atlas bilinear) gives that
    // texel's exact colour and never reaches into the neighbouring glyphs.
    const float fw = cw / kGlyphW, fh = ch / kGlyphH;
    const uint32_t white = 0xFFFFFFFFu;
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < FPV_OSD_COLS; c++) {
            uint8_t g = osd[r * FPV_OSD_COLS + c];
            if (blank(g)) continue;
            float x0 = vx + marginX + c * cw, y0 = vy + marginY + r * ch;
            float x1 = vx + marginX + (c + 1) * cw, y1 = vy + marginY + (r + 1) * ch;
            int ax0 = (g % 16) * kGlyphW + font * kGlyphW * 16, ay0 = (g / 16) * kGlyphH;
            if (glyphs) {
                // the glyph's cell, half a texel in so bilinear filtering
                // never reaches the neighbouring glyphs
                float u0 = (ax0 + 0.5f) / kAtlasW, u1 = (ax0 + kGlyphW - 0.5f) / kAtlasW;
                float v0 = (ay0 + 0.5f) / kAtlasH, v1 = (ay0 + kGlyphH - 0.5f) / kAtlasH;
                float hx = 0.5f * fw, hy = 0.5f * fh;  // the outer half texels, cut off
                uint32_t base = (uint32_t)l.vertices.size();
                l.vertices.push_back({{x0 + hx, y0 + hy}, {u0, v0}, white});
                l.vertices.push_back({{x1 - hx, y0 + hy}, {u1, v0}, white});
                l.vertices.push_back({{x1 - hx, y1 - hy}, {u1, v1}, white});
                l.vertices.push_back({{x0 + hx, y1 - hy}, {u0, v1}, white});
                uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
                l.indices.insert(l.indices.end(), q, q + 6);
                continue;
            }
            for (int py = 0; py < kGlyphH; py++) {
                const uint8_t *row = &m_atlas[((size_t)(ay0 + py) * kAtlasW + ax0) * 4];
                float top = y0 + py * fh, bottom = py + 1 == kGlyphH ? y1 : y0 + (py + 1) * fh;
                for (int px = 0; px < kGlyphW;) {
                    const uint8_t *s = row + px * 4;
                    if (!s[3]) {
                        px++;
                        continue;
                    }
                    int end = px + 1;
                    while (end < kGlyphW && std::memcmp(row + end * 4, s, 4) == 0) end++;
                    float left = x0 + px * fw, right = end == kGlyphW ? x1 : x0 + end * fw;
                    float u = (ax0 + px + 0.5f) / kAtlasW, v = (ay0 + py + 0.5f) / kAtlasH;
                    uint32_t base = (uint32_t)l.vertices.size();
                    l.vertices.push_back({{left, top}, {u, v}, white});
                    l.vertices.push_back({{right, top}, {u, v}, white});
                    l.vertices.push_back({{right, bottom}, {u, v}, white});
                    l.vertices.push_back({{left, bottom}, {u, v}, white});
                    uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
                    l.indices.insert(l.indices.end(), q, q + 6);
                    px = end;
                }
            }
        }
    }
    if (!l.indices.empty()) {
        fpv_draw_cmd cmd{};
        cmd.clip_rect[0] = vx;
        cmd.clip_rect[1] = vy;
        cmd.clip_rect[2] = vx + vw;
        cmd.clip_rect[3] = vy + vh;
        cmd.texture_id = FPV_TEXTURE_OSD_FONT;
        cmd.index_count = (uint32_t)l.indices.size();
        l.commands.push_back(cmd);
    }
    const fpv_draw_data *dd = m_buffer.finish(width, height);
#if defined(__vita__)
    if (glyphs) {
        std::memcpy(m_glyphKey.osd, osd, sizeof(m_glyphKey.osd));
        m_glyphKey.width = width;
        m_glyphKey.height = height;
        m_glyphKey.aspect = aspect;
        m_glyphKey.style = style;
        m_glyphKey.rows = rows;
        m_glyphKey.ntscLines = ntscLines;
        m_glyphData = dd;
    }
#endif
    return dd;
}

void OsdRenderer::rasterize(const uint8_t *osd, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride,
                            int style, int rows, bool ntscLines, float aspect) {
    for (uint32_t y = 0; y < height; y++) std::memset(rgba + (size_t)y * stride, 0, (size_t)width * 4);
    const fpv_draw_data *dd = drawData(osd, (float)width, (float)height, style, rows, ntscLines, aspect, true);
    if (!dd->list_count) return;
    const fpv_draw_list &l = dd->lists[0];
    // every run of font pixels is an axis-aligned quad (4 vertices) of one
    // texel's colour; it covers the pixels whose centres lie inside it, so
    // neighbouring quads never overlap or leave gaps
    for (uint32_t q = 0; q + 3 < l.vertex_count; q += 4) {
        const fpv_draw_vertex &a = l.vertices[q], &c = l.vertices[q + 2];
        int x0 = (int)std::ceil(a.pos[0] - 0.5f), y0 = (int)std::ceil(a.pos[1] - 0.5f);
        int x1 = (int)std::ceil(c.pos[0] - 0.5f), y1 = (int)std::ceil(c.pos[1] - 0.5f);
        int ax = std::clamp((int)(a.uv[0] * kAtlasW), 0, kAtlasW - 1);
        int ay = std::clamp((int)(a.uv[1] * kAtlasH), 0, kAtlasH - 1);
        const uint8_t *s = &m_atlas[((size_t)ay * kAtlasW + ax) * 4];
        for (int y = std::max(0, y0); y < std::min((int)height, y1); y++)
            for (int x = std::max(0, x0); x < std::min((int)width, x1); x++)
                std::memcpy(rgba + (size_t)y * stride + (size_t)x * 4, s, 4);
    }
}

}  // namespace fpv
