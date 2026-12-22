// libfpv - Betaflight OSD rendering.
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "osd/osd.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

#include "util/embedded.h"
#include "util/log.h"
#include "zstd.h"
#if defined(LIBFPV_FONTS_EXTERNAL)
#include "util/fs.h"
#include "util/platform.h"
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

bool parseOsdFont(const unsigned char *data, size_t size, std::vector<uint8_t> &rgba, int &width, int &height,
                  std::vector<OsdRenderer::HdSize> &sizes) {
    // "LFPVOSD1", u32 size count, per size u32 glyph width and height, then
    // one zstd frame: per size its 16 x 16 glyph grid, two bytes a pixel
    // (luma, straight alpha)
    auto u32 = [&](size_t at) {
        uint32_t v;
        std::memcpy(&v, data + at, 4);
        return v;
    };
    if (size < 12 || std::memcmp(data, "LFPVOSD1", 8) != 0) return false;
    uint32_t count = u32(8);
    if (count == 0 || count > 8 || size < 12 + count * 8) return false;
    sizes.clear();
    size_t raw = 0;
    std::vector<bool> keep;
    for (uint32_t i = 0; i < count; i++) {
        int gw = (int)u32(12 + i * 8), gh = (int)u32(16 + i * 8);
        if (gw < 4 || gw > 128 || gh < 4 || gh > 192) return false;
#if defined(__vita__)
        // the 544-line screen never needs more than the 54-pixel size: the
        // 4K one would only take memory
        keep.push_back(gh <= 54 || i == 0);
#else
        keep.push_back(true);
#endif
        if (keep.back()) sizes.push_back({gw, gh, 0, 0});
        raw += (size_t)gw * gh * 256 * 2;
    }
    // the biggest size's grid on the left, the others stacked in columns
    // beside it as far down as it reaches
    {
        int big = 0;
        for (size_t i = 1; i < sizes.size(); i++)
            if (sizes[i].slotH() > sizes[big].slotH()) big = (int)i;
        width = sizes[big].slotW() * 16;
        height = sizes[big].slotH() * 16;
        int colX = width, colY = 0, colW = 0;
        for (size_t i = 0; i < sizes.size(); i++) {
            if ((int)i == big) continue;
            OsdRenderer::HdSize &z = sizes[i];
            if (colY > 0 && colY + z.slotH() * 16 > height) colX += colW, colY = 0, colW = 0;
            z.x = colX, z.y = colY;
            colY += z.slotH() * 16;
            colW = std::max(colW, z.slotW() * 16);
            width = std::max(width, colX + colW);
            height = std::max(height, colY);
        }
    }
    const size_t packed = 12 + count * 8;
    std::vector<uint8_t> la(raw);
    size_t n = ZSTD_decompress(la.data(), la.size(), data + packed, size - packed);
    if (ZSTD_isError(n) || n != raw) return false;
    rgba.assign((size_t)width * height * 4, 0);
    const uint8_t *src = la.data();
    size_t kept = 0;
    for (uint32_t i = 0; i < count; i++) {
        const int fw = (int)u32(12 + i * 8), fh = (int)u32(16 + i * 8);
        if (!keep[i]) {
            src += (size_t)fw * fh * 256 * 2;
            continue;
        }
        const OsdRenderer::HdSize &z = sizes[kept++];
        // each glyph into its slot, its edge texels copied out into the border
        const int gridW = z.glyphW * 16;
        for (int g = 0; g < 256; g++) {
            const int gx = (g % 16) * z.glyphW, gy = (g / 16) * z.glyphH;
            for (int y = -1; y <= z.glyphH; y++) {
                const int sy = gy + std::clamp(y, 0, z.glyphH - 1);
                uint8_t *dst = &rgba[((size_t)(z.glyphY((uint8_t)g) + y) * width + z.glyphX((uint8_t)g) - 1) * 4];
                for (int x = -1; x <= z.glyphW; x++, dst += 4) {
                    const uint8_t *t = src + ((size_t)sy * gridW + gx + std::clamp(x, 0, z.glyphW - 1)) * 2;
                    dst[0] = dst[1] = dst[2] = t[0];
                    dst[3] = t[1];
                }
            }
        }
        src += (size_t)gridW * z.glyphH * 16 * 2;
    }
    return true;
}

OsdRenderer::OsdRenderer() {
    m_atlas.assign((size_t)kAtlasW * kAtlasH * 4, 0);
    const char *name = "betaflight-default.mcm";
#if defined(LIBFPV_FONTS_EXTERNAL)
    std::string dir = fontDirectory(), text;
    m_ok = readTextFile(pathFromUtf8(dir) / name, text) && parseMcmFont(text.data(), text.size(), m_atlas, kAtlasW, 0);
    if (!m_ok) FPV_LOGE("OSD font missing or corrupt in %s (ship the libfpv-fonts folder next to libfpv, or install the libfpv runtime)", dir.c_str());
#else
    for (size_t i = 0; i < kEmbeddedFontsCount && !m_ok; i++)
        if (std::string(kEmbeddedFonts[i].path) == name)
            m_ok = parseMcmFont((const char *)kEmbeddedFonts[i].data, kEmbeddedFonts[i].size, m_atlas, kAtlasW, 0);
    if (!m_ok) FPV_LOGE("OSD font missing or corrupt");
#endif
    for (int i = 0; m_ok && i < kAtlasW * kAtlasH && !m_solid; i++) {
        const uint8_t *t = &m_atlas[(size_t)i * 4];
        if (t[0] == 255 && t[1] == 255 && t[2] == 255 && t[3] == 255) {
            m_solid = true;
            m_solidU = (i % kAtlasW + 0.5f) / kAtlasW;
            m_solidV = (i / kAtlasW + 0.5f) / kAtlasH;
        }
    }
    loadHdFont();
}

void OsdRenderer::loadHdFont() {
    for (size_t i = 0; i < kEmbeddedHdFontCount; i++) {
        if (parseOsdFont(kEmbeddedHdFont[i].data, kEmbeddedHdFont[i].size, m_hdAtlas, m_hdW, m_hdH, m_hdSizes)) return;
    }
    m_hdSizes.clear();
    m_hdAtlas.clear();
    FPV_LOGE("HD OSD font missing or corrupt: HD canvases use the analog font");
}

// How far down an HD canvas's glyph is drawn, in cells. HD goggles draw the
// crosshairs (Betaflight's 0x72 to 0x74, used for nothing else) on the line
// under their row, so on a canvas with an even row count the default row
// (rows / 2 - 1) puts them at the picture's very centre, not half a row
// above it. Columns need nothing: the default column centres them on an odd
// count (26 of 53).
static float hdGlyphDrop(uint8_t g, int row, int col, int rows, int cols) {
    if (rows % 2 != 0) return 0.0f;
    if (g >= 0x72 && g <= 0x74) return 0.5f;
#if defined(LIBFPV_KAMIKAZE)
    // the warhead's aiming dot (frame.cpp), in the crosshairs' centre cell:
    // with them, so both dots are the same point
    if (g == 0x09 && row == (rows - 1) / 2 && col == (cols - 1) / 2) return 0.5f;
#else
    (void)row, (void)col, (void)cols;
#endif
    return 0.0f;
}

const OsdRenderer::HdSize &OsdRenderer::hdSizeFor(float cellH) const {
    // the smallest size at least 0.9 of the cell (scaled down a little, it
    // stays sharp), else the biggest
    for (const HdSize &z : m_hdSizes)
        if (z.glyphH >= cellH * 0.9f) return z;
    return m_hdSizes.back();
}

void OsdRenderer::viewport(float width, float height, bool hd, float aspect, float &x, float &y, float &w, float &h) {
    if (hd) aspect = 16.0f / 9.0f;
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

void OsdRenderer::hdGrid(float vx, float vy, float vw, float vh, int cols, int rows, float &x0, float &y0, float &cw,
                         float &ch) {
    // HD goggles draw the canvas over nearly their whole screen, a small
    // margin all round; on 53 x 20 its cells come out 2:3, the font's
    const float marginX = vw * 0.03f, marginY = vh * 0.035f;
    cw = (vw - 2 * marginX) / cols;
    ch = (vh - 2 * marginY) / rows;
    x0 = vx + marginX;
    y0 = vy + marginY;
}

void OsdRenderer::linkBar(float vx, float vy, float vw, float vh, float &x0, float &y0, float &x1, float &y1) {
    // a thin line right along the bottom edge of the goggles' screen, at
    // least two pixels, whole pixels so it stays crisp
    float t = std::max(2.0f, std::round(vh * 0.008f));
    x0 = std::round(vx);
    x1 = std::round(vx + vw);
    y1 = std::round(vy + vh);
    y0 = y1 - t;
}

uint32_t OsdRenderer::linkBarColor(uint32_t warning) {
    if (warning == FPV_VIDEO_LINK_WEAK) return 0xEB00CCFFu;  // yellow
    if (warning == FPV_VIDEO_LINK_LOST) return 0xEB2828EBu;  // red
    return 0;
}

static bool blank(uint8_t c) { return c == 0 || c == ' '; }

static void pushQuad(DrawListStorage &l, float x0, float y0, float x1, float y1, float u0, float v0, float u1,
                     float v1, uint32_t white = 0xFFFFFFFFu) {
    uint32_t base = (uint32_t)l.vertices.size();
    l.vertices.push_back({{x0, y0}, {u0, v0}, white});
    l.vertices.push_back({{x1, y0}, {u1, v0}, white});
    l.vertices.push_back({{x1, y1}, {u1, v1}, white});
    l.vertices.push_back({{x0, y1}, {u0, v1}, white});
    uint32_t q[6] = {base, base + 1, base + 2, base, base + 2, base + 3};
    l.indices.insert(l.indices.end(), q, q + 6);
}

const fpv_draw_data *OsdRenderer::drawData(const OsdCanvas &c, float width, float height, bool runs) {
    const int cols = std::clamp(c.cols, 1, FPV_OSD_MAX_COLS), rows = std::clamp(c.rows, 1, FPV_OSD_MAX_ROWS);
    const bool hd = cols > FPV_OSD_COLS;
    const int visible = hd ? rows : std::clamp(c.visibleRows, 1, std::min(rows, (int)FPV_OSD_ROWS));
    // the HD font once the host has its texture (never for the CPU raster's runs)
    const bool hdTexture = hd && m_hdTexture && hdOk() && !runs;
#if defined(__vita__)
    const bool glyphs = !runs;
#else
    const bool glyphs = hdTexture;
#endif
    // the cells, packed in rows of FPV_OSD_MAX_COLS for the key
    uint8_t cells[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS] = {};
    for (int r = 0; r < visible; r++) std::memcpy(cells + r * FPV_OSD_MAX_COLS, c.cells + r * c.stride, cols);
    if (m_data && m_key.width == width && m_key.height == height && m_key.aspect == c.aspect && m_key.cols == cols &&
        m_key.rows == rows && m_key.visibleRows == visible && m_key.ntscLines == c.ntscLines &&
        m_key.linkWarning == c.linkWarning &&
        m_key.glyphs == glyphs && m_key.hdTexture == hdTexture && std::memcmp(m_key.cells, cells, sizeof(cells)) == 0)
        return m_data;
    m_data = nullptr;
    m_buffer.clear();
    float vx, vy, vw, vh;
    viewport(width, height, hd, c.aspect, vx, vy, vw, vh);
    DrawListStorage &l = m_buffer.newList();
    float gx, gy, cw, ch;
    if (hd) {
        hdGrid(vx, vy, vw, vh, cols, rows, gx, gy, cw, ch);
    } else {
        // Analog: the OSD chip's own grid as the analog renderers draw it,
        // cells of 24 of the line's 720 samples by 18 field lines, column 0
        // nine samples in (column 29 is cut at the right edge); NTSC's 13
        // rows start two of its 240 lines above the picture, PAL's 16 fill
        // its 288; all 16 rows on NTSC's 240 lines fit 0.95 of the picture
        // around its centre.
        const bool ntsc = visible < FPV_OSD_ROWS, fitted = !ntsc && c.ntscLines;
        float marginX = fitted ? vw * 0.025f : vw * (9.0f / 720.0f);
        float marginY = fitted ? vh * 0.025f : ntsc ? vh * (-2.0f / 240.0f) : 0.0f;
        cw = fitted ? (vw - 2 * marginX) / FPV_OSD_COLS : vw * (24.0f / 720.0f);
        ch = fitted ? (vh - 2 * marginY) / visible : ntsc ? vh * (18.0f / 240.0f) : vh / FPV_OSD_ROWS;
        gx = vx + marginX;
        gy = vy + marginY;
    }
    const HdSize *size = hdTexture ? &hdSizeFor(ch) : nullptr;
    const float aw = size ? (float)m_hdW : (float)kAtlasW, ah = size ? (float)m_hdH : (float)kAtlasH;
    const int glyphW = size ? size->glyphW : kGlyphW, glyphH = size ? size->glyphH : kGlyphH;
    // Each analog glyph goes in font pixel by font pixel, as the analog
    // video renderers' OSD chip picture does: a quad per run of
    // same-coloured font pixels in a glyph row, every vertex of it on the
    // centre of one atlas texel, so any filtering (games sample the atlas
    // bilinear) gives that texel's exact colour and never reaches into the
    // neighbouring glyphs. HD glyphs are smooth: a quad per glyph.
    const float fw = cw / kGlyphW, fh = ch / kGlyphH;
    for (int r = 0; r < visible; r++) {
        for (int col = 0; col < cols; col++) {
            uint8_t g = cells[r * FPV_OSD_MAX_COLS + col];
            if (blank(g)) continue;
            const float drop = hd ? hdGlyphDrop(g, r, col, rows, cols) * ch : 0.0f;
            float x0 = gx + col * cw, y0 = gy + r * ch + drop;
            float x1 = gx + (col + 1) * cw, y1 = gy + (r + 1) * ch + drop;
            int ax0 = size ? size->glyphX(g) : (g % 16) * glyphW, ay0 = size ? size->glyphY(g) : (g / 16) * glyphH;
            if (glyphs) {
                // the whole cell, the glyph's whole texels: bilinear
                // filtering at its edge reaches only the slot's border,
                // the same texels again, never a neighbouring glyph
                pushQuad(l, x0, y0, x1, y1, ax0 / aw, ay0 / ah, (ax0 + glyphW) / aw, (ay0 + glyphH) / ah);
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
                    pushQuad(l, left, top, right, bottom, u, v, u, v);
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
        cmd.texture_id = size ? FPV_TEXTURE_OSD_FONT_HD : FPV_TEXTURE_OSD_FONT;
        cmd.index_count = (uint32_t)l.indices.size();
        l.commands.push_back(cmd);
    }
    // the goggles' link warning, in a list of its own (the CPU raster reads
    // only the glyphs' list), one solid quad of the analog atlas's white
    uint32_t barColor = linkBarColor(c.linkWarning);
    if (barColor && m_solid) {
        DrawListStorage &b = m_buffer.newList();
        float x0, y0, x1, y1;
        linkBar(vx, vy, vw, vh, x0, y0, x1, y1);
        pushQuad(b, x0, y0, x1, y1, m_solidU, m_solidV, m_solidU, m_solidV, barColor);
        fpv_draw_cmd cmd{};
        cmd.clip_rect[0] = vx;
        cmd.clip_rect[1] = vy;
        cmd.clip_rect[2] = vx + vw;
        cmd.clip_rect[3] = vy + vh;
        cmd.texture_id = FPV_TEXTURE_OSD_FONT;
        cmd.index_count = (uint32_t)b.indices.size();
        b.commands.push_back(cmd);
    }
    const fpv_draw_data *dd = m_buffer.finish(width, height);
    std::memcpy(m_key.cells, cells, sizeof(cells));
    m_key.width = width;
    m_key.height = height;
    m_key.aspect = c.aspect;
    m_key.cols = cols;
    m_key.rows = rows;
    m_key.visibleRows = visible;
    m_key.linkWarning = c.linkWarning;
    m_key.ntscLines = c.ntscLines;
    m_key.glyphs = glyphs;
    m_key.hdTexture = hdTexture;
    m_data = dd;
    return dd;
}

void OsdRenderer::rasterize(const OsdCanvas &c, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride) {
    for (uint32_t y = 0; y < height; y++) std::memset(rgba + (size_t)y * stride, 0, (size_t)width * 4);
    if (c.hd() && hdOk()) {
        // HD: each glyph's cell sampled bilinear from the HD font, the size
        // closest to the cell (no host texture involved)
        const int cols = std::min(c.cols, (int)FPV_OSD_MAX_COLS), rows = std::min(c.rows, (int)FPV_OSD_MAX_ROWS);
        float vx, vy, vw, vh, gx, gy, cw, ch;
        viewport((float)width, (float)height, true, c.aspect, vx, vy, vw, vh);
        hdGrid(vx, vy, vw, vh, cols, rows, gx, gy, cw, ch);
        const HdSize &z = hdSizeFor(ch);
        for (int r = 0; r < rows; r++) {
            for (int col = 0; col < cols; col++) {
                uint8_t g = c.cells[r * c.stride + col];
                if (blank(g)) continue;
                const float ax0 = (float)z.glyphX(g), ay0 = (float)z.glyphY(g);
                const float x0 = gx + col * cw, y0 = gy + (r + hdGlyphDrop(g, r, col, rows, cols)) * ch;
                int px0 = std::max(0, (int)std::ceil(x0 - 0.5f)), px1 = std::min((int)width, (int)std::ceil(x0 + cw - 0.5f));
                int py0 = std::max(0, (int)std::ceil(y0 - 0.5f)), py1 = std::min((int)height, (int)std::ceil(y0 + ch - 0.5f));
                for (int py = py0; py < py1; py++) {
                    // the pixel's centre in the glyph's texels, kept inside its cell
                    float ty = std::clamp((py + 0.5f - y0) / ch * z.glyphH - 0.5f, 0.0f, z.glyphH - 1.0f);
                    int iy = std::min((int)ty, z.glyphH - 2);
                    float fy = ty - iy;
                    for (int px = px0; px < px1; px++) {
                        float tx = std::clamp((px + 0.5f - x0) / cw * z.glyphW - 0.5f, 0.0f, z.glyphW - 1.0f);
                        int ix = std::min((int)tx, z.glyphW - 2);
                        float fx = tx - ix;
                        float acc[4] = {0, 0, 0, 0};  // premultiplied
                        for (int k = 0; k < 4; k++) {
                            int sx = (int)ax0 + ix + (k & 1), sy = (int)ay0 + iy + (k >> 1);
                            float w = ((k & 1) ? fx : 1 - fx) * ((k >> 1) ? fy : 1 - fy);
                            const uint8_t *t = &m_hdAtlas[((size_t)sy * m_hdW + sx) * 4];
                            float a = t[3] * w;
                            acc[0] += t[0] * a, acc[1] += t[1] * a, acc[2] += t[2] * a, acc[3] += a;
                        }
                        uint8_t *o = rgba + (size_t)py * stride + (size_t)px * 4;
                        if (acc[3] < 0.5f) continue;
                        o[0] = (uint8_t)std::lround(acc[0] / acc[3]);
                        o[1] = (uint8_t)std::lround(acc[1] / acc[3]);
                        o[2] = (uint8_t)std::lround(acc[2] / acc[3]);
                        o[3] = (uint8_t)std::lround(std::min(acc[3], 255.0f));
                    }
                }
            }
        }
        rasterizeLinkBar(c, rgba, width, height, stride);
        return;
    }
    const fpv_draw_data *dd = drawData(c, (float)width, (float)height, true);
    rasterizeLinkBar(c, rgba, width, height, stride);
    if (!dd->list_count) return;
    const fpv_draw_list &l = dd->lists[0];
    // every run of font pixels (and, on an HD canvas without the HD font,
    // every glyph's font pixel) is an axis-aligned quad of one texel's
    // colour; it covers the pixels whose centres lie inside it, so
    // neighbouring quads never overlap or leave gaps
    for (uint32_t q = 0; q + 3 < l.vertex_count; q += 4) {
        const fpv_draw_vertex &a = l.vertices[q], &cc = l.vertices[q + 2];
        int x0 = (int)std::ceil(a.pos[0] - 0.5f), y0 = (int)std::ceil(a.pos[1] - 0.5f);
        int x1 = (int)std::ceil(cc.pos[0] - 0.5f), y1 = (int)std::ceil(cc.pos[1] - 0.5f);
        int ax = std::clamp((int)(a.uv[0] * kAtlasW), 0, kAtlasW - 1);
        int ay = std::clamp((int)(a.uv[1] * kAtlasH), 0, kAtlasH - 1);
        const uint8_t *s = &m_atlas[((size_t)ay * kAtlasW + ax) * 4];
        for (int y = std::max(0, y0); y < std::min((int)height, y1); y++)
            for (int x = std::max(0, x0); x < std::min((int)width, x1); x++)
                std::memcpy(rgba + (size_t)y * stride + (size_t)x * 4, s, 4);
    }
}

void OsdRenderer::rasterizeLinkBar(const OsdCanvas &c, uint8_t *rgba, uint32_t width, uint32_t height,
                                   uint32_t stride) {
    uint32_t color = linkBarColor(c.linkWarning);
    if (!color) return;
    float vx, vy, vw, vh, x0, y0, x1, y1;
    viewport((float)width, (float)height, c.hd(), c.aspect, vx, vy, vw, vh);
    linkBar(vx, vy, vw, vh, x0, y0, x1, y1);
    const uint8_t px[4] = {(uint8_t)(color & 255), (uint8_t)(color >> 8 & 255), (uint8_t)(color >> 16 & 255),
                           (uint8_t)(color >> 24)};
    for (int y = std::max(0, (int)y0); y < std::min((int)height, (int)y1); y++)
        for (int x = std::max(0, (int)x0); x < std::min((int)width, (int)x1); x++)
            std::memcpy(rgba + (size_t)y * stride + (size_t)x * 4, px, 4);
}

}  // namespace fpv
