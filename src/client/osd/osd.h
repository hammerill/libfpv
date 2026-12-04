// libfpv - Betaflight OSD rendering (font atlas, quads, CPU raster).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <cstdint>
#include <vector>

#include "osd/draw_buffer.h"

namespace fpv {

class OsdRenderer {
public:
    static constexpr int kGlyphW = 12, kGlyphH = 18;
    static constexpr int kFonts = 2;  // 0 analog (default), 1 HD (bold)
    static constexpr int kAtlasW = kGlyphW * 16 * kFonts, kAtlasH = kGlyphH * 16;

    OsdRenderer();
    bool ok() const { return m_ok; }
    const std::vector<uint8_t> &atlas() const { return m_atlas; }

    // rows: the grid rows the video shows (13 when Betaflight's video system
    // is NTSC, else FPV_OSD_ROWS); ntscLines: an analog NTSC camera, whose 240
    // lines take all 16 rows scaled to fit; aspect: the analog grid's box,
    // width / height, the aspect the goggles show the camera's signal at
    // (4:3, or 3:2 for a 4:3 camera on a 720 x 480 DVR), so the OSD keeps the
    // proportions it has drawn into the signal
    // The result is kept while the grid, size and style stay the same:
    // Betaflight redraws its OSD 12 times a second (osd_framerate_hz, as on
    // the DVRs of real quads, D15), so a frame at the host's rate mostly
    // gets the same thousands of quads back. (On the PS Vita one quad per
    // glyph, sampling its whole cell of the atlas: the font pixel runs are
    // more than the console has to draw.)
    const fpv_draw_data *drawData(const uint8_t *osd, float width, float height, int style, int rows = FPV_OSD_ROWS,
                                  bool ntscLines = false, float aspect = kAnalogAspect) {
        return drawData(osd, width, height, style, rows, ntscLines, aspect, false);
    }
    void rasterize(const uint8_t *osd, uint8_t *rgba, uint32_t width, uint32_t height, uint32_t stride, int style,
                   int rows = FPV_OSD_ROWS, bool ntscLines = false, float aspect = kAnalogAspect);

    // Viewport of the OSD grid inside a width x height target: 16:9 for HD,
    // else `aspect`.
    static void viewport(float width, float height, int style, float aspect, float &x, float &y, float &w, float &h);
    static constexpr float kAnalogAspect = 4.0f / 3.0f;

private:
    // runs: the font pixel runs whatever the platform (rasterize reads them)
    const fpv_draw_data *drawData(const uint8_t *osd, float width, float height, int style, int rows, bool ntscLines,
                                  float aspect, bool runs);

    bool m_ok = false;
    std::vector<uint8_t> m_atlas;  // RGBA
    DrawBuffer m_buffer;
    struct Key {
        uint8_t osd[FPV_OSD_ROWS * FPV_OSD_COLS];
        float width, height, aspect;
        int style, rows;
        bool ntscLines, glyphs;
    } m_key{};
    const fpv_draw_data *m_data = nullptr;  // m_buffer holds it, built for m_key, while non-null
};

// Parses a MAX7456 .mcm font into 256 glyphs of 12x18 2-bit pixels written
// into an RGBA atlas region (16 x 16 glyphs) at column offset xOffset.
bool parseMcmFont(const char *text, size_t size, std::vector<uint8_t> &rgba, int atlasW, int xOffset);

}  // namespace fpv
