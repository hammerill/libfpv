// libfpv - Betaflight OSD rendering (font atlases, quads, CPU raster).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <vector>

#include "osd/draw_buffer.h"

namespace fpv {

// What to draw: Betaflight's canvas and how the goggles show it.
struct OsdCanvas {
    const uint8_t *cells = nullptr;  // cols x rows, rows of `stride` cells
    int cols = FPV_OSD_COLS, rows = FPV_OSD_ROWS, stride = FPV_OSD_COLS;
    // Analog (cols == 30): the rows the video shows (13 when Betaflight's
    // video system is NTSC, else FPV_OSD_ROWS); ntscLines: an analog NTSC
    // camera, whose 240 lines take all 16 rows scaled to fit; aspect: the
    // grid's box, width / height, the aspect the goggles show the camera's
    // signal at (4:3, or 3:2 for a 4:3 camera on a 720 x 480 DVR), so the
    // OSD keeps the proportions it has drawn into the signal.
    int visibleRows = FPV_OSD_ROWS;
    bool ntscLines = false;
    float aspect = 4.0f / 3.0f;
    // The goggles' warning for a weak digital link (fpv_video_link_warning):
    // a yellow or red line along the bottom of their screen, 0 = none.
    uint32_t linkWarning = 0;
    bool hd() const { return cols > FPV_OSD_COLS; }
};

class OsdRenderer {
public:
    // Betaflight's analog font (MAX7456 .mcm): FPV_TEXTURE_OSD_FONT
    static constexpr int kGlyphW = 12, kGlyphH = 18;
    static constexpr int kAtlasW = kGlyphW * 16, kAtlasH = kGlyphH * 16;
    // libfpv's HD font (assets/fonts/libfpv-hd.osdfont): FPV_TEXTURE_OSD_FONT_HD,
    // its sizes side by side, each a 16 x 16 grid of slots. A slot is its
    // glyph with a one-texel border copying the glyph's edge texels, so a
    // quad can cover its whole cell, filtered bilinear: a shape that runs
    // on into the next cell (the crosshair's arms) meets it without a seam.
    struct HdSize {
        int glyphW, glyphH, x, y;  // x, y: where its grid starts in the atlas
        int slotW() const { return glyphW + 2; }
        int slotH() const { return glyphH + 2; }
        // glyph g's top-left texel in the atlas
        int glyphX(uint8_t g) const { return x + (g % 16) * slotW() + 1; }
        int glyphY(uint8_t g) const { return y + (g / 16) * slotH() + 1; }
    };

    OsdRenderer();
    bool ok() const { return m_ok; }
    const std::vector<uint8_t> &atlas() const { return m_atlas; }
    bool hdOk() const { return !m_hdSizes.empty(); }
    const std::vector<uint8_t> &hdAtlas() const { return m_hdAtlas; }
    int hdAtlasW() const { return m_hdW; }
    int hdAtlasH() const { return m_hdH; }
    const std::vector<HdSize> &hdSizes() const { return m_hdSizes; }
    // The host asked for FPV_TEXTURE_OSD_FONT_HD: draw HD canvases with it
    // (until then with the analog font, which every renderer has).
    void setHdTextureUsed() { m_hdTexture = true; }
    bool hdTextureUsed() const { return m_hdTexture; }
    // The canvas may hold the warhead's aiming dot (FPV_INIT_KAMIKAZE).
    void setAimDot(bool on) { m_aimDot = on; }
    // The HD size whose glyphs come closest to `cellH` pixels, without
    // being much smaller.
    const HdSize &hdSizeFor(float cellH) const;

    // Quads for the canvas in a width x height target. The result is kept
    // while the canvas, size and font stay the same: Betaflight redraws its
    // OSD 12 times a second (osd_framerate_hz, as on the DVRs of real
    // quads, D15), so a frame at the host's rate mostly gets the same
    // thousands of quads back. (On the PS Vita, and always on an HD canvas,
    // one quad per glyph, sampling its whole cell of the atlas: the font
    // pixel runs are more than the console has to draw.)
    const fpv_draw_data *drawData(const OsdCanvas &c, float width, float height) {
        return drawData(c, width, height, false);
    }
    void rasterize(const OsdCanvas &c, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride);

    // The canvas's box inside a width x height target: 16:9 for an HD
    // canvas (the goggles' screen), else the analog `aspect`.
    static void viewport(float width, float height, bool hd, float aspect, float &x, float &y, float &w, float &h);
    // An HD canvas's cells in that box: the grid's top left and cell size.
    static void hdGrid(float vx, float vy, float vw, float vh, int cols, int rows, float &x0, float &y0, float &cw,
                       float &ch);
    static constexpr float kAnalogAspect = 4.0f / 3.0f;
    // The link warning's line in that box, and its colour (RGBA8, R in the
    // lowest byte), 0 for no warning.
    static void linkBar(float vx, float vy, float vw, float vh, float &x0, float &y0, float &x1, float &y1);
    static uint32_t linkBarColor(uint32_t warning);

private:
    // runs: the font pixel runs whatever the platform (rasterize reads them)
    const fpv_draw_data *drawData(const OsdCanvas &c, float width, float height, bool runs);
    void loadHdFont();
    void rasterizeLinkBar(const OsdCanvas &c, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride);

    bool m_ok = false;
    std::vector<uint8_t> m_atlas;  // RGBA
    std::vector<uint8_t> m_hdAtlas;  // RGBA, straight alpha
    int m_hdW = 0, m_hdH = 0;
    std::vector<HdSize> m_hdSizes;
    bool m_hdTexture = false;
    bool m_aimDot = false;
    // a fully opaque white texel of the analog atlas: solid quads in any
    // colour (the link warning's line), sampled at its centre
    bool m_solid = false;
    float m_solidU = 0, m_solidV = 0;
    DrawBuffer m_buffer;
    struct Key {
        uint8_t cells[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS];
        float width, height, aspect;
        int cols, rows, visibleRows;
        uint32_t linkWarning;
        bool ntscLines, glyphs, hdTexture;
    } m_key{};
    const fpv_draw_data *m_data = nullptr;  // m_buffer holds it, built for m_key, while non-null
};

// Parses a MAX7456 .mcm font into 256 glyphs of 12x18 2-bit pixels written
// into an RGBA atlas region (16 x 16 glyphs) at column offset xOffset.
bool parseMcmFont(const char *text, size_t size, std::vector<uint8_t> &rgba, int atlasW, int xOffset);

// Parses libfpv's .osdfont (tools/osdfont-hd/build.py): its sizes, each a
// 16 x 16 glyph grid, side by side into one RGBA atlas.
bool parseOsdFont(const unsigned char *data, size_t size, std::vector<uint8_t> &rgba, int &width, int &height,
                  std::vector<OsdRenderer::HdSize> &sizes);

}  // namespace fpv
