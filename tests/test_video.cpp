// libfpv - the video link (D34) without the library: the link budget's
// pieces, the fading's statistics, the per-line table the shader reads and
// the field clock.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <cstdio>
#include <cstring>

#include "config/preset.h"
#include "video/video_link.h"

using namespace fpv;

static int g_failures = 0;
#define CHECK(cond, ...)                                       \
    do {                                                       \
        if (!(cond)) {                                         \
            std::printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                          \
            std::printf("\n");                                 \
            g_failures++;                                      \
        }                                                      \
    } while (0)

static fpv_video_feed g_feed;  // big: keep it off the stack

// decoders of the table, as in docs/INTEGRATION.md#the-video-feed
static float grainOf(const fpv_video_feed &f, int l) { return f.lines[l * 8 + 0] / 255.0f * 0.5f; }
static float densityOf(const fpv_video_feed &f, int l) { float v = f.lines[l * 8 + 1] / 255.0f; return v * v * v; }
static float chromaOf(const fpv_video_feed &f, int l) { return f.lines[l * 8 + 2] / 255.0f; }
static float pictureOf(const fpv_video_feed &f, int l) { return f.lines[l * 8 + 3] / 255.0f; }
static float shiftOf(const fpv_video_feed &f, int l) {
    return (f.lines[l * 8 + 4] * 256 + f.lines[l * 8 + 5]) / 65535.0f * 0.5f - 0.25f;
}

static VideoSpec analogSpec(int system = FPV_VIDEO_NTSC) {
    DronePreset p;
    p.vtx.digital = false;
    p.vtx.powerMw = 25;
    p.camera.tvl = 1200;
    p.camera.system = system;
    p.camera.aspect = 4.0f / 3.0f;
    return videoSpec(p);
}

static VideoInputs link(float rxDbm, float k = 10, float doppler = 100) {
    VideoInputs in;
    in.link.rxDbm = rxDbm;
    in.link.kFactor = k;
    in.link.dopplerHz = doppler;
    in.noise = in.resolution = true;
    return in;
}

static void testBudget() {
    std::printf("link budget\n");
    float fspl = freeSpaceLossDb(1000);
    CHECK(std::fabs(fspl - 107.7f) < 0.2f, "free space at 1 km, 5.8 GHz: %.1f dB, expected 107.7", fspl);
    CHECK(std::fabs(freeSpaceLossDb(2000) - fspl - 6.02f) < 0.05f, "free space must grow 6 dB per doubling");
    CHECK(groundLossDb(100, 20, 1.7f) == 0, "high and close: no ground loss");
    float low = groundLossDb(1000, 1, 1.7f);
    CHECK(low > 5 && low < 25, "1 m over the ground at 1 km: %.1f dB, expected a few dB to 20", low);
    float side = txAntennaGainDb({0, 0, -1}), along = txAntennaGainDb({0, 0.866f, -0.5f});
    CHECK(side > 0 && along < -10, "VTX dipole: %.1f dBi broadside, %.1f dBi along its axis", side, along);
    // the antenna at the back: the pilot behind (flying out) is in clear view,
    // ahead (flying back) the frame and battery are in the way, high up clears them
    float behind = txAntennaGainDb({0, -0.2f, -1}, 8), ahead = txAntennaGainDb({0, -0.2f, 1}, 8);
    float aheadOpen = txAntennaGainDb({0, -0.2f, 1}, 0), aheadHigh = txAntennaGainDb({0, 0.7f, 0.7f}, 8);
    CHECK(behind > ahead + 6, "frame shadow: %.1f dBi behind, %.1f dBi ahead", behind, ahead);
    CHECK(std::fabs(aheadOpen - ahead - 8) < 0.5f, "the whole shadow straight ahead: %.1f dB", aheadOpen - ahead);
    CHECK(aheadHigh > txAntennaGainDb({0, 0.7f, 0.7f}, 0) - 0.5f, "high above the frame: no shadow");
    CHECK(std::fabs(txAntennaGainDb({0, -0.2f, -1}, 8) - txAntennaGainDb({0, -0.2f, -1}, 0)) < 0.1f, "behind: no shadow");
    CHECK(defaultVtxShadowDb(0.04f) < defaultVtxShadowDb(0.11f) && defaultVtxShadowDb(0.16f) <= 10,
          "a bigger frame shades more (%.1f / %.1f / %.1f dB)", defaultVtxShadowDb(0.04f), defaultVtxShadowDb(0.11f),
          defaultVtxShadowDb(0.16f));
    CHECK(rxAntennaGainDb(0) > 7 && rxAntennaGainDb(1.5f) < 0, "goggles: the patch at the horizon, weak overhead");
    // Rice's clicks: none above ~13 dB, the first ones at ~10 dB, snow at 0
    float c15 = fmClicksPerLine(15), c10 = fmClicksPerLine(10), c0 = fmClicksPerLine(0);
    CHECK(c15 * 480 < 0.05f, "15 dB CNR must be clean: %.4f clicks per frame", c15 * 480);
    CHECK(c10 * 480 > 0.2f && c10 * 480 < 20, "10 dB CNR: first sparkles, %.2f per frame", c10 * 480);
    CHECK(c0 > 10, "0 dB CNR: %.1f clicks per line, expected a line full of them", c0);
    // a 25 mW VTX at 300 m in the open stays above the threshold; at 3 km it is gone
    float rx300 = 14 + kVideoTxGainDbi + kVideoRxPatchDbi - kVideoSystemLossDb - freeSpaceLossDb(300);
    float rx3k = 14 + kVideoTxGainDbi + kVideoRxPatchDbi - kVideoSystemLossDb - freeSpaceLossDb(3000);
    CHECK(rx300 - kVideoNoiseFloorDbm > 15, "25 mW at 300 m: %.1f dB CNR", rx300 - kVideoNoiseFloorDbm);
    CHECK(rx3k - kVideoNoiseFloorDbm < 8, "25 mW at 3 km: %.1f dB CNR", rx3k - kVideoNoiseFloorDbm);
}

static void testSpec() {
    std::printf("camera and feed spec\n");
    VideoSpec ntsc = analogSpec(), pal = analogSpec(FPV_VIDEO_PAL);
    CHECK(ntsc.rasterW == 720 && ntsc.rasterH == 480 && pal.rasterH == 576, "analog rasters 720x480 / 720x576");
    CHECK(ntsc.lumaCycles > 200 && ntsc.lumaCycles < 300,
          "1200TVL through a 5 MHz link: %.0f cycles across, expected 200-300 (~400 TVL)", ntsc.lumaCycles);
    DronePreset cheap;
    cheap.camera.tvl = 600;
    CHECK(videoSpec(cheap).lumaCycles < ntsc.lumaCycles, "a 600TVL camera must be softer");
    CHECK(std::fabs(ntsc.subcarrierCycles - 188.5f) < 1, "NTSC subcarrier: %.1f cycles per line", ntsc.subcarrierCycles);
    DronePreset hd;
    hd.vtx.digital = true;
    hd.vtx.height = 540;
    hd.camera.aspect = 4.0f / 3.0f;
    VideoSpec d = videoSpec(hd);
    CHECK(d.rasterW == 720 && d.rasterH == 540, "digital 540p in 4:3: %dx%d", d.rasterW, d.rasterH);
}

static void testFieldClock() {
    std::printf("field clock\n");
    VideoFeed feed;
    VideoSpec s = analogSpec();
    VideoInputs in = link(-80);
    uint32_t first = 0;
    for (int i = 0; i < 144; i++) {  // a 144 Hz game for one second
        feed.update(1.0f / 144, s, in, g_feed);
        if (i == 0) first = g_feed.field;
    }
    uint32_t fields = g_feed.field - first;
    CHECK(fields >= 58 && fields <= 61, "NTSC: %u fields in a second, expected 59-60", fields);
    // within a field the feed repeats itself
    uint8_t before[FPV_VIDEO_MAX_LINES * 8];
    std::memcpy(before, g_feed.lines, sizeof before);
    uint32_t field = g_feed.field;
    feed.update(0.0001f, s, in, g_feed);
    CHECK(g_feed.field == field && std::memcmp(before, g_feed.lines, sizeof before) == 0, "same field, same lines");
    CHECK(g_feed.line_count == 263, "NTSC field: %u lines with the blanking", g_feed.line_count);
}

static void testStrongAndWeak() {
    std::printf("strong and weak links\n");
    VideoSpec s = analogSpec();
    {
        // a clear line of sight (K = 10): clean but for the camera's grain,
        // and a rare multipath hit at most
        VideoFeed feed;
        VideoInputs in = link(-60);  // 44 dB CNR
        int damaged = 0;
        float grain = 0;
        for (int i = 0; i < 120; i++) {
            feed.update(1.0f / 60, s, in, g_feed);
            float sparkles = 0, worstShift = 0;
            for (int l = 0; l < 240; l++) {
                grain += grainOf(g_feed, l) / (240 * 120);
                worstShift = std::fmax(worstShift, std::fabs(shiftOf(g_feed, l)));
                sparkles += densityOf(g_feed, l) * 360;
                CHECK(pictureOf(g_feed, l) > 0.99f && chromaOf(g_feed, l) > 0.99f, "strong: full picture and colour");
            }
            damaged += sparkles > 1 || worstShift > 0.003f;
            CHECK(g_feed.roll == 0, "strong: no roll");
        }
        CHECK(grain < 0.02f, "strong: grain %.3f", grain);
        CHECK(damaged <= 3, "strong: %d of 120 fields with sparkles or torn lines", damaged);
    }
    {
        VideoFeed feed;
        VideoInputs in = link(-112, 0.3f);  // -8 dB CNR, behind a building
        bool rolled = false;
        float picture = 0, chroma = 0, shift = 0;
        int n = 0;
        for (int i = 0; i < 180; i++) {
            feed.update(1.0f / 60, s, in, g_feed);
            rolled |= g_feed.roll != 0;
            for (int l = 0; l < 240; l++, n++) {
                picture += pictureOf(g_feed, l);
                chroma += chromaOf(g_feed, l);
                shift += std::fabs(shiftOf(g_feed, l));
            }
        }
        CHECK(picture / n < 0.35f, "weak: picture %.2f, expected mostly snow", picture / n);
        CHECK(chroma / n < 0.05f, "weak: colour %.2f, expected the colour killer", chroma / n);
        CHECK(shift / n > 0.004f, "weak: lines torn by %.4f on average", shift / n);
        CHECK(rolled, "weak: vertical sync never lost in three seconds");
    }
    {
        VideoFeed feed;
        VideoInputs in = link(-60);
        in.noise = false;
        feed.update(0.02f, s, in, g_feed);
        CHECK(grainOf(g_feed, 10) == 0 && pictureOf(g_feed, 10) == 1 && std::fabs(shiftOf(g_feed, 10)) < 1e-4f,
              "noise off: neutral lines");
        CHECK((g_feed.flags & FPV_VIDEO_FEED_NOISE) == 0 && (g_feed.flags & FPV_VIDEO_FEED_RESOLUTION),
              "flags follow the player's settings");
        CHECK(g_feed.flags & FPV_VIDEO_FEED_OSD_IN_SIGNAL, "analog: the OSD is in the signal");
    }
}

// Close in, among reflections (low over the ground, near a car: K ~ 1):
// a strong signal still glitches now and then (multipath distortion), the
// colour decoder gets thrown off, but the picture never rolls nor goes grey.
// A clear line of sight at the same power hardly ever does.
static void testMultipath() {
    std::printf("multipath close in\n");
    VideoSpec s = analogSpec();
    auto run = [&](float k, int &damaged, int &upsets, bool &rolled, float &grey) {
        VideoFeed feed;
        VideoInputs in = link(-45, k, 60);  // 59 dB CNR: a few metres away
        damaged = upsets = 0;
        rolled = false;
        grey = 0;
        float boost = 0;
        for (int i = 0; i < 1200; i++) {  // twenty seconds
            feed.update(1.0f / 60, s, in, g_feed);
            float sparkles = 0;
            for (int l = 0; l < 240; l++) {
                sparkles += densityOf(g_feed, l) * 360;
                grey += (chromaOf(g_feed, l) < 0.5f) / (240.0f * 1200);
            }
            damaged += sparkles > 3;
            rolled |= g_feed.roll != 0;
            upsets += g_feed.chroma_boost > boost + 0.1f;
            boost = g_feed.chroma_boost;
        }
    };
    int dLow, uLow, dClear, uClear;
    bool rLow, rClear;
    float gLow, gClear;
    run(1.2f, dLow, uLow, rLow, gLow);
    run(10.0f, dClear, uClear, rClear, gClear);
    CHECK(dLow > 12 && dLow < 240, "K = 1.2 at -45 dBm: %d of 1200 fields with sparkles, expected some", dLow);
    CHECK(uLow >= 2, "K = 1.2: the colour decoder thrown off %d times in 20 s", uLow);
    CHECK(!rLow && gLow < 0.005f, "close in: no roll (%d), %.4f of the lines without colour", rLow, gLow);
    CHECK(dClear <= dLow / 8, "clear line of sight: %d damaged fields, among reflections %d", dClear, dLow);

    // a punch on a whoop's dirty supply, or a hit: a band of lines torn for a field
    VideoFeed feed;
    VideoInputs in = link(-45, 10, 60);
    in.impact = 1;
    int torn = 0;
    for (int i = 0; i < 3; i++) {
        feed.update(1.0f / 60, s, in, g_feed);
        in.impact = 0;
        for (int l = 0; l < 240; l++) torn += std::fabs(shiftOf(g_feed, l)) > 0.015f;
    }
    CHECK(torn >= 6, "a hard hit: %d lines torn in the next fields", torn);
}

// Rayleigh (K = 0) fades deep and often, a strong direct path (K = 10)
// hardly; faster flight brings them by faster.
static void testFading() {
    std::printf("fading\n");
    VideoSpec s = analogSpec();
    auto stats = [&](float k, float doppler, float &below10, float &meanLin, int &crossings) {
        VideoFeed feed;
        VideoInputs in = link(-60, k, doppler);
        int n = 0, under = 0;
        double sum = 0;
        bool wasUnder = false;
        crossings = 0;
        for (int i = 0; i < 600; i++) {  // ten seconds
            feed.update(1.0f / 60, s, in, g_feed);
            for (int j = 0; j < 8; j++, n++) {
                float db = feed.branchFadeDb(0, j * 0.002, k);
                sum += std::pow(10.0, db / 10.0);
                bool u = db < -10;
                under += u;
                if (u && !wasUnder) crossings++;
                wasUnder = u;
            }
        }
        below10 = (float)under / n;
        meanLin = (float)(sum / n);
    };
    float r10, rMean, l10, lMean;
    int rCross, lCross, slowCross;
    stats(0, 200, r10, rMean, rCross);
    stats(10, 200, l10, lMean, lCross);
    float s10, sMean;
    stats(0, 20, s10, sMean, slowCross);
    CHECK(rMean > 0.7f && rMean < 1.3f, "mean fade power %.2f, expected 1", rMean);
    CHECK(r10 > 0.04f && r10 < 0.18f, "Rayleigh: %.3f of the time 10 dB down, expected ~0.095", r10);
    CHECK(l10 < r10 * 0.25f, "K = 10: %.3f of the time 10 dB down, expected far less than Rayleigh's %.3f", l10, r10);
    CHECK(rCross > slowCross * 2, "fades at 200 Hz Doppler (%d) must come faster than at 20 Hz (%d)", rCross, slowCross);
}

static void testDigital() {
    std::printf("digital\n");
    DronePreset p;
    p.vtx.digital = true;
    p.vtx.freezes = true;
    p.vtx.sensitivityDbm = -95;
    VideoSpec s = videoSpec(p);
    VideoFeed good, bad;
    float goodErr = 0, badErr = 0, badSoft = 0;
    int frozen = 0;
    for (int i = 0; i < 120; i++) {
        good.update(1.0f / 60, s, link(-70), g_feed);
        goodErr = std::fmax(goodErr, g_feed.block_errors);
        bad.update(1.0f / 60, s, link(-103), g_feed);
        frozen += g_feed.frozen != 0;
        badErr = std::fmax(badErr, g_feed.block_errors);
        badSoft = std::fmax(badSoft, g_feed.softness);
    }
    CHECK(goodErr < 0.01f, "25 dB margin: %.3f of the blocks lost", goodErr);
    CHECK(frozen > 30, "8 dB under: frozen %d of 120 frames", frozen);
    // a system that holds the frame drops bitrate and frames, never shows lost blocks
    CHECK(badErr == 0, "freezing link: no lost blocks (%.3f)", badErr);
    CHECK(badSoft > 0.9f, "8 dB under: bitrate down, picture soft (%.2f)", badSoft);
    // one that breaks up (HDZero-like) shows them
    p.vtx.freezes = false;
    VideoSpec z = videoSpec(p);
    VideoFeed hz;
    float zErr = 0;
    for (int i = 0; i < 120; i++) {
        hz.update(1.0f / 60, z, link(-96), g_feed);
        zErr = std::fmax(zErr, g_feed.block_errors);
    }
    CHECK(zErr > 0.1f, "breaking-up link near sensitivity: lost blocks (%.3f)", zErr);
}

static bool blankCanvas(const uint8_t *c, int cols, int rows) {
    for (int r = 0; r < rows; r++)
        for (int x = 0; x < cols; x++)
            if (c[r * FPV_OSD_MAX_COLS + x] != ' ' && c[r * FPV_OSD_MAX_COLS + x] != 0) return false;
    return true;
}

// A canvas full of text: row r holds "0123456789..." shifted by `phase`.
static void fillCanvas(uint8_t *c, int cols, int rows, int phase) {
    std::memset(c, ' ', (size_t)FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS);
    for (int r = 0; r < rows; r++)
        for (int x = 0; x < cols; x++) c[r * FPV_OSD_MAX_COLS + x] = (uint8_t)('0' + (x + r + phase) % 10);
}

static void testDigitalLinkLoss() {
    std::printf("digital link loss\n");
    DronePreset p;
    p.vtx.digital = true;
    p.vtx.freezes = true;
    p.vtx.sensitivityDbm = -95;
    VideoSpec s = videoSpec(p);
    VideoFeed feed;
    GoggleOsd osd;
    const int cols = 53, rows = 20;
    static uint8_t canvas[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS], held[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS];
    int frame = 0;
    auto step = [&](float rx, int phase) {
        feed.update(1.0f / 60, s, link(rx), g_feed);
        fillCanvas(canvas, cols, rows, phase);
        osd.apply(s, g_feed, feed.linkWarning(), 1.0f / 60, canvas, cols, rows);
        frame++;
    };
    // a good link: the picture runs, the OSD is Betaflight's, no warning
    int frozen = 0;
    for (int i = 0; i < 60; i++) {
        step(-70, i);
        frozen += g_feed.frozen != 0;
    }
    uint8_t expect[FPV_OSD_MAX_ROWS * FPV_OSD_MAX_COLS];
    fillCanvas(expect, cols, rows, 59);
    CHECK(frozen == 0, "good link: %d frozen frames", frozen);
    CHECK(feed.linkWarning() == FPV_VIDEO_LINK_OK, "good link: no warning (%u)", feed.linkWarning());
    CHECK(std::memcmp(canvas, expect, sizeof canvas) == 0, "good link: the OSD as Betaflight draws it");
    // 8 dB under: once lost the picture holds on every frame, no frame
    // trickles through, the warning goes red; the OSD holds with it, then goes
    int through = 0, red = 0, osdChanged = 0;
    bool hiddenLate = true, heldEarly = true;
    for (int i = 0; i < 180; i++) {
        step(-103, 1000 + i);
        if (i >= 30) {
            through += g_feed.frozen == 0;
            red += feed.linkWarning() == FPV_VIDEO_LINK_LOST;
        }
        if (i == 30) std::memcpy(held, canvas, sizeof held);  // lost by now (the warning red)
        if (i >= 30 && i < 60) heldEarly = heldEarly && std::memcmp(canvas, held, sizeof canvas) == 0;
        if (i >= 30 && i < 60) osdChanged += std::memcmp(canvas, held, sizeof canvas) != 0;
        if (i >= 150) hiddenLate = hiddenLate && blankCanvas(canvas, cols, rows);
    }
    CHECK(through == 0, "lost link: %d of 150 frames got through", through);
    CHECK(red == 150, "lost link: the warning red on %d of 150 frames", red);
    CHECK(heldEarly, "lost link: the OSD held with the picture (%d frames changed)", osdChanged);
    CHECK(hiddenLate, "lost link for over %.1f s: the OSD cleared", GoggleOsd::kHideAfterS);
    // back in range: it syncs again after a moment, and the OSD comes back
    int recovered = -1;
    for (int i = 0; i < 120; i++) {
        step(-70, 2000 + i);
        if (recovered < 0 && !g_feed.frozen) recovered = i;
    }
    CHECK(recovered >= 20 && recovered < 90, "back in range: the picture runs again after %d frames", recovered);
    fillCanvas(expect, cols, rows, 2119);
    CHECK(feed.linkWarning() == FPV_VIDEO_LINK_OK, "back in range: no warning (%u)", feed.linkWarning());
    CHECK(std::memcmp(canvas, expect, sizeof canvas) == 0, "back in range: the OSD as Betaflight draws it");
    // near the edge, 3 dB over: the bitrate down, the warning yellow, pieces
    // of the OSD late but never garbage
    int yellow = 0, stale = 0, garbage = 0;
    for (int i = 0; i < 240; i++) {
        step(-92, 3000 + i);
        if (i < 60) continue;
        yellow += feed.linkWarning() == FPV_VIDEO_LINK_WEAK;
        fillCanvas(expect, cols, rows, 3000 + i);
        for (int r = 0; r < rows; r++)
            for (int x = 0; x < cols; x++) {
                uint8_t g = canvas[r * FPV_OSD_MAX_COLS + x];
                stale += g != expect[r * FPV_OSD_MAX_COLS + x];
                garbage += g != ' ' && (g < '0' || g > '9');
            }
    }
    CHECK(yellow > 120, "3 dB over: the warning yellow on %d of 180 frames", yellow);
    CHECK(stale > 0, "3 dB over: some of the OSD late");
    CHECK(garbage == 0, "3 dB over: no garbage in the OSD (%d cells)", garbage);
    // the noise effect off: no warning, the OSD untouched
    VideoInputs clean = link(-103);
    clean.noise = clean.resolution = false;
    feed.update(1.0f / 60, s, clean, g_feed);
    fillCanvas(canvas, cols, rows, 7);
    std::memcpy(expect, canvas, sizeof canvas);
    bool applied = osd.apply(s, g_feed, feed.linkWarning(), 1.0f / 60, canvas, cols, rows);
    CHECK(!applied && feed.linkWarning() == FPV_VIDEO_LINK_OK && std::memcmp(canvas, expect, sizeof canvas) == 0,
          "noise effect off: no warning, the OSD as it is");

    // a link that breaks up (HDZero-like): no warning, a mangled OSD near
    // its sensitivity
    p.vtx.freezes = false;
    VideoSpec z = videoSpec(p);
    VideoFeed hz;
    GoggleOsd zosd;
    int wrong = 0;
    uint32_t warned = 0;
    for (int i = 0; i < 120; i++) {
        hz.update(1.0f / 60, z, link(-96), g_feed);
        fillCanvas(canvas, cols, rows, 5);
        zosd.apply(z, g_feed, hz.linkWarning(), 1.0f / 60, canvas, cols, rows);
        warned |= hz.linkWarning();
        for (int r = 0; r < rows; r++)
            for (int x = 0; x < cols; x++) {
                uint8_t g = canvas[r * FPV_OSD_MAX_COLS + x];
                wrong += g != ' ' && (g < '0' || g > '9');
            }
    }
    CHECK(warned == 0, "breaking-up link: its goggles show no warning");
    CHECK(wrong > 50, "breaking-up link near sensitivity: mangled OSD glyphs (%d)", wrong);
    (void)frame;
}

int main() {
    testBudget();
    testSpec();
    testFieldClock();
    testStrongAndWeak();
    testMultipath();
    testFading();
    testDigital();
    testDigitalLinkLoss();
    if (g_failures) {
        std::printf("%d FAILED\n", g_failures);
        return 1;
    }
    std::printf("all passed\n");
    return 0;
}
