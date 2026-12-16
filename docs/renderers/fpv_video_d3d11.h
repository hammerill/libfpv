/*
 * fpv_video_d3d11.h - fpv_video_d3d9.h for Direct3D 11 games (and Direct3D
 * 12 ones through D3D11On12): the same goggles (the fisheye lens, and when
 * the player turns them on in F8 > Camera the video feed's analog noise,
 * digital breakup and the camera's resolution and aspect from
 * frame.video_feed) with shader model 5 shaders. The HLSL is
 * fpv_video_d3d9.h's (itself fpv_video_gl3.h's GLSL), translated to SM5
 * (Texture2D + SamplerState, SV_Position, one constant buffer): keep the
 * four headers in step. C++ (Direct3D 11's interfaces). Single header:
 *
 *   #include <d3d11.h>
 *   #define FPV_VIDEO_D3D11_IMPLEMENTATION
 *   #include "fpv_video_d3d11.h"
 *
 *   fpv_video_d3d11 v = {};
 *   fpv_video_d3d11_compile(&v);   // once, on any thread: loads
 *                                  // d3dcompiler_47.dll; 0 = no video feed
 *   every frame, the scene rendered from frame.camera (vertical FOV
 *   frame.camera.fov_y_degrees) in a shader resource:
 *   fpv_video_d3d11_draw(&v, dev, ctx, &frame, scene_srv, scene_w, scene_h,
 *                        target_rtv, fb_w, fb_h, &hdr, osd_allowed, no_signal);
 *   then the OSD (fpv_osd_draw_data, in frame.video_feed.osd_style when the
 *   feed's flags are on) unless it went into the signal
 *   (fpv_video_d3d11_osd_in_signal), and the overlay.
 *   on device loss: fpv_video_d3d11_release(&v); at the end: fpv_video_d3d11_shutdown(&v);
 *
 * Draw only after compile returned 1 (from another thread: once it has
 * returned). It draws over all of target (fb_w x fb_h) and returns 0 when it
 * can't (a resource failed): then draw the view without it. scene and target
 * must not be views of the same texture: copy the back buffer first.
 *
 * The pass leaves the context's state changed (shaders, input layout,
 * targets, viewport, samplers, constant buffer, blend, raster, depth): a
 * hooked renderer that draws after the game's frame, at Present, can ignore
 * that; others save and restore it.
 *
 * The OSD: an analog OSD that goes into the signal
 * (FPV_VIDEO_FEED_OSD_IN_SIGNAL, and osd_allowed) is built here from
 * frame.osd and libfpv's font, pixel for pixel like the OSD chip.
 *
 * no_signal: the receiver's snow alone (a lost transmitter, the noise effect
 * off: libfpv's own noise draws the loss when it is on).
 *
 * HDR back buffers: a game presenting in HDR10 (PQ, BT.2020) or scRGB
 * (linear FP16) gets its scene decoded to an SDR picture before the camera
 * and the link work on it (analog goggles are SDR anyway; highlights above
 * paper white clip, as they would on a real camera), and the result encoded
 * back for the back buffer. fpv_video_d3d11_encode_hlsl is the same encoder
 * for the host's own OSD / overlay shaders. NULL hdr: SDR.
 *
 * A game that loads libfpv at runtime defines, before the implementation,
 * FPV_VIDEO_D3D11_TEXTURE_GET to its pointer to fpv_texture_get, and
 * FPV_VIDEO_D3D11_LOG (printf-like) to its log.
 * How it works: docs/INTEGRATION.md#the-video-feed.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_VIDEO_D3D11_H
#define FPV_VIDEO_D3D11_H

#include <d3d11.h>
#include <stdint.h>

#include "libfpv.h"

typedef struct fpv_video_d3d11_hdr {
    int mode;           /* 0 SDR (sRGB), 1 HDR10 (PQ, BT.2020), 2 scRGB (linear BT.709, 1.0 = 80 nits) */
    float paper_white;  /* nits of the SDR picture's white in HDR, e.g. 200 */
} fpv_video_d3d11_hdr;

typedef struct fpv_video_d3d11 {
    /* compiled shaders: signal for modes 0 (lens only), 1 (analog), 2 (digital), present, the
       triangle's vs, the camera's sensor (signal MODE 3) and the link's noise (signal MODE 4) */
    void *code[7];
    unsigned int code_size[7];
    int compiled; /* 1 ok, -1 failed, 0 not yet */
    /* device resources */
    int tried, ok;
    ID3D11PixelShader *ps[6]; /* the signal's modes 0 to 2, present, the sensor, the noise */
    ID3D11VertexShader *vs;
    ID3D11Buffer *cb;
    ID3D11SamplerState *linear, *point;
    ID3D11RasterizerState *raster;
    ID3D11BlendState *opaque;
    ID3D11DepthStencilState *nodepth;
    ID3D11Texture2D *tex[2]; /* the signal, ping-pong: [cur] is the latest */
    ID3D11ShaderResourceView *srv[2];
    ID3D11RenderTargetView *rtv[2];
    int cur, raster_w, raster_h;
    ID3D11Texture2D *sensor; /* the camera's sensor, analog with the resolution effect */
    ID3D11ShaderResourceView *sensor_srv;
    ID3D11RenderTargetView *sensor_rtv;
    int sensor_w, sensor_h;
    ID3D11Texture2D *noise; /* the link's noise at the signal's samples, analog with noise */
    ID3D11ShaderResourceView *noise_srv;
    ID3D11RenderTargetView *noise_rtv;
    int noise_w, noise_h;
    ID3D11Texture2D *osd; /* the OSD chip's picture, analog */
    ID3D11ShaderResourceView *osd_srv;
    int osd_lines;
    unsigned char osd_grid[FPV_OSD_ROWS * FPV_OSD_COLS];
    ID3D11Texture2D *lines;
    ID3D11ShaderResourceView *lines_srv;
    uint32_t field, flags;
    int have;   /* a signal was drawn */
    int osd_in; /* the last draw put the OSD into the signal */
} fpv_video_d3d11;

/* Compiles the shaders (any thread, once). 1 when they are ready. */
int fpv_video_d3d11_compile(fpv_video_d3d11 *v);
/* 1 when it drew. */
int fpv_video_d3d11_draw(fpv_video_d3d11 *v, ID3D11Device *dev, ID3D11DeviceContext *ctx, const fpv_frame *frame,
                         ID3D11ShaderResourceView *scene, unsigned int scene_w, unsigned int scene_h,
                         ID3D11RenderTargetView *target, unsigned int fb_w, unsigned int fb_h,
                         const fpv_video_d3d11_hdr *hdr, int osd_allowed, int no_signal);
/* Whether the last draw put the OSD into the signal: then draw no OSD over it. */
int fpv_video_d3d11_osd_in_signal(const fpv_video_d3d11 *v);
/* The feed's flags in a frame (0 for an older libfpv that fills none). */
uint32_t fpv_video_d3d11_flags(const fpv_frame *frame);
/* Releases the device's resources (device lost); the next draw makes them again. */
void fpv_video_d3d11_release(fpv_video_d3d11 *v);
/* Releases everything, the compiled shaders too. */
void fpv_video_d3d11_shutdown(fpv_video_d3d11 *v);

/* HLSL: float3 fpv_encode(float3 srgb) for the host's own shaders, with
 * `float4 hdr` (mode, paper white) in scope. */
extern const char *fpv_video_d3d11_encode_hlsl;

#endif

#ifdef FPV_VIDEO_D3D11_IMPLEMENTATION
/* Analog with the resolution effect: the signal is drawn at this many pixels a sample
   and a field line each way (1440 x 480 for NTSC's 720 x 240 field), and the camera's
   sensor at as many times its pixels, so the picture isn't blocky. The OSD chip and the
   noise stay at the signal's own samples and lines, each a block of that many pixels
   each way: the signal's own pixels, scaled up. */
#ifndef FPV_VIDEO_D3D11_UP
#define FPV_VIDEO_D3D11_UP 2
#endif
#include <windows.h>

#include <d3dcompiler.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#ifndef FPV_VIDEO_D3D11_LOG
#include <stdio.h>
#define FPV_VIDEO_D3D11_LOG(...) (fprintf(stderr, __VA_ARGS__), fputc('\n', stderr))
#endif
#ifndef FPV_VIDEO_D3D11_TEXTURE_GET
#define FPV_VIDEO_D3D11_TEXTURE_GET fpv_texture_get
#endif

#define FPV_VIDEO_D3D11_CONSTANTS 30

#define FPV_VIDEO_D3D11_HDR_HLSL                                                                             \
    "float3 fpv_pq_eotf(float3 e) { float m1 = 0.1593017578125, m2 = 78.84375, c1 = 0.8359375, c2 = "         \
    "18.8515625, c3 = 18.6875;\n"                                                                             \
    "  float3 p = pow(saturate(e), 1.0 / m2); return 10000.0 * pow(max(p - c1, 0.0) / (c2 - c3 * p), 1.0 / m1); }\n" \
    "float3 fpv_pq_oetf(float3 nits) { float m1 = 0.1593017578125, m2 = 78.84375, c1 = 0.8359375, c2 = "      \
    "18.8515625, c3 = 18.6875;\n"                                                                             \
    "  float3 y = pow(saturate(nits / 10000.0), m1); return pow((c1 + c2 * y) / (1.0 + c3 * y), m2); }\n"     \
    "float3 fpv_srgb_to_linear(float3 v) { v = saturate(v); return v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4); }\n" \
    "float3 fpv_linear_to_srgb(float3 v) { v = saturate(v); return v <= 0.0031308 ? v * 12.92 : 1.055 * pow(v, 1.0 / 2.4) - 0.055; }\n" \
    "static const float3x3 fpv_709_to_2020 = {0.6274, 0.3293, 0.0433, 0.0691, 0.9195, 0.0114, 0.0164, 0.0880, 0.8956};\n" \
    "static const float3x3 fpv_2020_to_709 = {1.6605, -0.5876, -0.0728, -0.1246, 1.1329, -0.0083, -0.0182, -0.1006, 1.1187};\n" \
    "float3 fpv_encode(float3 v) {\n"                                                                         \
    "  if (hdr.x < 0.5) return v;\n"                                                                          \
    "  float3 lin = fpv_srgb_to_linear(v) * hdr.y;\n"                                                         \
    "  if (hdr.x < 1.5) return fpv_pq_oetf(mul(fpv_709_to_2020, lin));\n"                                     \
    "  return lin / 80.0; }\n"                                                                                \
    "float3 fpv_decode(float3 v) {\n"                                                                         \
    "  if (hdr.x < 0.5) return v;\n"                                                                          \
    "  float3 lin = hdr.x < 1.5 ? mul(fpv_2020_to_709, fpv_pq_eotf(v)) : v * 80.0;\n"                         \
    "  return fpv_linear_to_srgb(lin / hdr.y); }\n"

const char *fpv_video_d3d11_encode_hlsl = FPV_VIDEO_D3D11_HDR_HLSL;

/* The signal's constants, named as fpv_video_d3d9.h's registers (c22, its kept game UI, is
   unused here); hdr and snowOnly are this header's own. */
static const char *fpv_video_d3d11__signal_cb = R"hlsl(
cbuffer C : register(b0) {
  float2 raster : packoffset(c0);       // pixels of this target
  float noise : packoffset(c1);
  float res : packoffset(c2);
  float osdIn : packoffset(c3);
  float picAspect : packoffset(c4);
  float sceneAspect : packoffset(c5);
  float2 k : packoffset(c6);
  float zoom : packoffset(c7);
  float lumaCycles : packoffset(c8);
  float chromaCycles : packoffset(c9);
  float subcarrier : packoffset(c10);
  float sharpen : packoffset(c11);
  float parity : packoffset(c12);
  float roll : packoffset(c13);
  float seed : packoffset(c14);
  float activeLines : packoffset(c15);
  float totalLines : packoffset(c16);
  float4 interf : packoffset(c17);
  float2 digital : packoffset(c18);
  float blocks : packoffset(c19);
  float softness : packoffset(c20);
  float lineRows : packoffset(c21);     // rows of the lines texture
  float osdLines : packoffset(c23);     // rows of the OSD chip's picture
  float4 upset : packoffset(c24);       // chroma boost, tint I, Q, hue sweep (turns)
  float direct : packoffset(c25);       // scene is the camera sensor's picture: no lens, edges clamped
  float osdAspect : packoffset(c26);    // the aspect the signal (and the OSD in it) is shown at
  float samples : packoffset(c27);      // the signal's samples a line (the link's noise is drawn at them)
  float4 hdr : packoffset(c28);         // mode, paper white
  float snowOnly : packoffset(c29);     // the receiver's snow alone
};
)hlsl";

/* The signal: one pixel of the feed's raster per fragment. Compiled once per
 * mode (MODE 0 lens only, 1 analog, 2 digital; 3 is the camera's sensor,
 * drawn before an analog field with the resolution effect; 4 the link's noise, drawn
 * before an analog field with the noise, at the signal's own samples).
 * The GLSL's conventions are kept (picture coordinates 0..1 with y up); y is
 * flipped only where a texture is read at picture coordinates (SL()). */
static const char *fpv_video_d3d11__signal_ps = R"hlsl(
Texture2D sceneT : register(t0);
Texture2D osdT : register(t1);
Texture2D linesT : register(t2);
Texture2D historyT : register(t3);
Texture2D noiseT : register(t4);  // the link's noise (MODE 4)
SamplerState linearS : register(s0);
SamplerState pointS : register(s1);

static const float PI = 3.14159265;
// Dave Hoskins' hash without sine: the same on every GPU
float h13(float3 p) { p = frac(p * 0.1031); p += dot(p, p.zyx + 31.32); return frac((p.x + p.y) * p.z); }
float gn(float3 p) { return (h13(p) + h13(p + float3(17.1, 3.7, 9.3)) - 1.0) * 2.45; }
float glmod(float x, float y) { return x - y * floor(x / y); }
// a texture at picture coordinates (y up), as GL's texture()
float4 SL(Texture2D t, float2 p) { return t.SampleLevel(linearS, float2(p.x, 1.0 - p.y), 0.0); }
float4 PT(Texture2D t, float2 uv) { return t.SampleLevel(pointS, uv, 0.0); }
// picture (0..1, y up) to the scene texture through the lens
float2 sceneUv(float2 p) {
  float2 scale = float2(picAspect, 1.0) / (0.5 * sqrt(picAspect * picAspect + 1.0));
  float2 cc = (p - 0.5) * scale; float r2 = dot(cc, cc);
  float2 d = cc * (1.0 + k.x * r2 + k.y * r2 * r2) / zoom / scale;
  float s = picAspect / sceneAspect;
  if (s <= 1.0) d.x *= s; else d.y /= s;
  return d + 0.5;
}
float3 lensTap(float2 p) {
  float3 col;
  [branch] if (direct > 0.5) {
    col = SL(sceneT, p).rgb;
  } else {
    float2 s = sceneUv(p);
    col = fpv_decode(SL(sceneT, s).rgb);
    if (s.x < 0.0 || s.x > 1.0 || s.y < 0.0 || s.y > 1.0) col = float3(0.0, 0.0, 0.0);
  }
  return col;
}
// the camera's picture
float3 tap(float2 p) { return lensTap(p); }
// The OSD chip's picture (360 font pixels by osdLines, premultiplied, point sampled): the
// chip's own grid, a font pixel two samples wide and one field line tall, column 0 nine
// samples into the line and NTSC's 13 rows starting two field lines above the picture;
// PAL's 16 rows fill its 288 lines. NTSC with all 16 rows is scaled to fit 0.95 of the
// picture around its centre. Looked up at the field's own frame line between the four
// nearest font pixels, each step kept to about a sample or a line. x 0..1 across the line,
// line from the top. Over a picture of another aspect (resolution off) the grid keeps
// the aspect the goggles show the signal at (osdAspect). fpv_video_d3d9.h has the whole story.
float4 osdTexel(float i, float ln) {
  return (i < 0.0 || i >= 360.0 || ln < 0.0 || ln >= osdLines) ? float4(0.0, 0.0, 0.0, 0.0)
                                 : PT(osdT, float2((i + 0.5) / 360.0, (ln + 0.5) / osdLines));
}
float4 osdChip(float x, float fieldLine) {
  if (res < 0.5) x = (x - 0.5) * picAspect / osdAspect + 0.5;
  if (osdIn < 0.5) return float4(0.0, 0.0, 0.0, 0.0);
  // the grid's scale across and down, column 0 (samples) and row 0 (frame lines)
  float2 G = float2(1.0, 1.0); float left = 9.0, top = activeLines < 288.0 ? -4.0 : activeLines - osdLines;
  if (osdLines > activeLines) {
    G = float2(0.95, 0.95 * activeLines / osdLines); left = 360.0 * (1.0 - G.x); top = activeLines - osdLines * G.y;
  }
  float gx = (x * 720.0 - left) / (2.0 * G.x) - 0.5;
  float gy = (2.0 * fieldLine + parity + 0.5 - top) / (2.0 * G.y) - 0.5;
  float ix = floor(gx), iy = floor(gy);
  float2 f = saturate((float2(gx - ix, gy - iy) - 0.5) * (2.0 * G) + 0.5);
  return lerp(lerp(osdTexel(ix, iy), osdTexel(ix + 1.0, iy), f.x),
              lerp(osdTexel(ix, iy + 1.0), osdTexel(ix + 1.0, iy + 1.0), f.x), f.y);
}
float4 osdTap(float2 p) { return osdChip(p.x, floor((1.0 - p.y) * activeLines)); }
float luma(float3 col) { return dot(col, float3(0.299, 0.587, 0.114)); }
float3 toYiq(float3 col) {
  return float3(luma(col), dot(col, float3(0.596, -0.274, -0.322)), dot(col, float3(0.211, -0.523, 0.312)));
}
float3 toRgb(float3 y) {
  return float3(dot(y, float3(1.0, 0.956, 0.621)), dot(y, float3(1.0, -0.272, -0.647)), dot(y, float3(1.0, -1.106, 1.703)));
}

#if MODE == 1
float3 analog(float2 uv) {
  float2 px = floor(uv * raster);
  // With the resolution effect the raster has up x up pixels a signal sample and field
  // line: the camera's picture is drawn at its pixels, the signal's own parts (the OSD
  // chip, the noise, the tears) at the signal's samples and lines, a block of pixels each.
  float up = res > 0.5 ? floor(raster.y / activeLines + 0.5) : 1.0;
  float fromTop = raster.y - 1.0 - px.y;
  // the field line this pixel shows (from the top), its row in that line, and, when the
  // picture rolls, the transmitted line it carries
  float lineF = res > 0.5 ? floor(fromTop / up) : (1.0 - uv.y) * activeLines;
  float sub = res > 0.5 ? fromTop - lineF * up : 0.0;
  float rolled = glmod(lineF + roll * totalLines, totalLines);
  float ln = floor(rolled);
  float4 t0 = float4(0.0, 0.0, 1.0, 1.0), t1 = float4(0.5, 0.5, 0.5, 0.5);
  if (noise > 0.5) {
    float v = (ln + 0.5) / lineRows;
    t0 = PT(linesT, float2(0.25, v));
    t1 = PT(linesT, float2(0.75, v));
  }
  float shift = noise > 0.5 ? (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25 : 0.0;
  bool blank = rolled >= activeLines;  // the vertical blanking: a black bar
  // where the line sits in the camera's picture: interlaced, a field carries every other line
  // (with the resolution effect, the camera's field integration: a field line is the sum of
  // two of the sensor's frame lines, 2 line + parity and the next; the line's rows read
  // across them, so the picture keeps the frame's detail and the field's timing)
  float yTop = res > 0.5 ? (2.0 * ln + parity + 2.0 * (sub + 0.5) / up) / (2.0 * activeLines) : rolled / activeLines;
  // x: the picture's own pixel; xn: the signal's sample, for the OSD chip and the noise
  float x = (res > 0.5 ? (px.x + 0.5) / raster.x : uv.x) + shift;
  float xn = (res > 0.5 ? (floor(px.x / up) + 0.5) * up / raster.x : uv.x) + shift;
  // a line torn past its end shows the black porch, then the next line's start
  float wrap = xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);
  x += wrap; xn += wrap;
  bool porch = wrap != 0.0 && (xn < 0.0 || xn > 1.0);
  float2 p = float2(x, 1.0 - yTop);
  float3 yiq;
  float ph = 2.0 * PI * (x * subcarrier + 0.5 * ln + 0.5 * parity);
  float2 carrier = float2(cos(ph), sin(ph));
  [branch] if (res > 0.5) {
    // the camera and the link: luma limited to lumaCycles (about -6 dB there), colour
    // to chromaCycles, colour a little late
    float sl = 0.25 / lumaCycles, sc = 0.35 / chromaCycles;
    float Y = 0.0, Yring = 0.0, wsum = 0.0; float3 wide = float3(0.0, 0.0, 0.0); float wcs = 0.0;
    [loop] for (int i = -3; i <= 3; i++) {
      float fi = float(i); float w = exp(-0.5 * (fi * 0.75) * (fi * 0.75));
      float2 q = p + float2(fi * 0.75 * sl, 0.0);
      float y = luma(tap(q));
      Y += w * y; wsum += w; if (abs(fi) >= 2.0) Yring += y * 0.25;
      wide += w * tap(p + float2(fi * 0.75 * sc + 0.3 * sc, 0.0)); wcs += w;
    }
    Y /= wsum; wide /= wcs;
    // the camera's edge enhancement, mild (faint halos), and the lens's and sensor's
    // soft bleed a few samples wide around bright edges
    Y += 0.6 * sharpen * (Y - Yring);
    Y = lerp(Y, dot(wide, float3(0.299, 0.587, 0.114)), 0.2);
    yiq = float3(Y, toYiq(wide).yz);
    // composite: fine detail near the subcarrier decodes as colour (rainbows)
    float hp = 0.5 / subcarrier;
    float yc = luma(tap(p));
    float yhf = yc - 0.5 * (luma(tap(p + float2(hp, 0.0))) + luma(tap(p - float2(hp, 0.0))));
    yiq.yz += 0.45 * yhf * carrier;
  } else {
    yiq = toYiq(tap(p));
  }
  // The OSD chip switches the video to its black or white level after the camera: sharp
  // pixels, a little softened by the link, its colour gone, and faint colour dots where
  // its steps ring in the decoder's colour filter.
  float osdA = 0.0;
  [branch] if (osdIn > 0.5 && !blank) {
    float s1 = 1.0 / 720.0;
    float4 oc = osdChip(xn, ln), ol = osdChip(xn - s1, ln), orr = osdChip(xn + s1, ln);
    float4 ol2 = osdChip(xn - 2.0 * s1, ln), or2 = osdChip(xn + 2.0 * s1, ln);
    float a = 0.7 * oc.a + 0.15 * (ol.a + orr.a);
    float oy = 1.1 * (0.7 * oc.r + 0.15 * (ol.r + orr.r));  // the chip's white sits over the picture's peak
    float y0 = yiq.x;
    yiq.x = yiq.x * (1.0 - a) + oy;
    yiq.yz *= 1.0 - a;
    osdA = a;
    // NTSC cross-colour: the decoder's notch can't tell the OSD's one-pixel strokes from
    // colour, and demodulates them into a solid hue over a glyph that flips every field.
    // Wide strokes stay white.
    float2 cx = float2(0.0, 0.0); float cw = 1.0;
    [branch] if (oc.a + ol.a + orr.a + ol2.a + or2.a > 0.0) { cw = 0.0; [loop] for (int j = -4; j <= 4; j++) {
      float fk = float(j), xs = xn + fk * s1;
      float4 o = osdChip(xs, ln);
      float w = exp(-0.08 * fk * fk), phk = 2.0 * PI * (xs * subcarrier + 0.5 * parity);
      cx += w * (o.r + (1.0 - o.a) * y0) * float2(cos(phk), sin(phk)); cw += w;
    } }
    yiq.yz += 0.35 * cx / cw;
  }
  // the black porch where a torn line starts, the blanking bar of a rolling picture:
  // black while there is a signal, the receiver's snow when there is none
  if (porch) yiq = float3(0.0, 0.0, 0.0);
  [branch] if (noise > 0.5) {
    float grain = t0.r * 0.5, density = t0.g * t0.g * t0.g, chroma = t0.b, pic = t0.a;
    float hue = (t1.a - 0.5) * 2.0 * PI + 2.0 * PI * upset.w * xn;
    // the link's noise at this sample of the line, drawn at the signal's own resolution
    // before the field (MODE 4): grain, colour speckle, snow, and the FM click
    // over the sample. The picture may have more pixels; the noise stays at the samples.
    float si = res > 0.5 ? floor(px.x / up) : min(floor(uv.x * samples), samples - 1.0);
    float4 nA = PT(noiseT, float2((si + 0.5) / (2.0 * samples), (ln + 0.5) / totalLines));
    float4 nB = PT(noiseT, float2((si + samples + 0.5) / (2.0 * samples), (ln + 0.5) / totalLines));
    float g = (nA.r - 0.5) * 4.9, snow = nA.a * 3.0 - 1.0;
    float2 gcol = (nA.gb - 0.5) * 4.9;
    if (blank) { yiq = float3(0.01, 0.0, 0.0); chroma = 0.0; }
    yiq.x = lerp(snow, yiq.x, pic);
    yiq.yz *= pic;
    // colour: the burst's phase (hue), the colour killer, and the decoder thrown off
    // by a hit (oversaturated, the hue sweeping across, the highlights tinted)
    float cs = cos(hue), sn = sin(hue);
    yiq.yz = float2(cs * yiq.y - sn * yiq.z, sn * yiq.y + cs * yiq.z) * chroma * (1.0 + upset.x);
    yiq.yz += upset.yz * saturate(yiq.x) * chroma;
    yiq.x += grain * g;
    // FM noise is strongest high up the spectrum, where the colour lives: saturated
    // colour speckle while the burst holds; the colour killer leaves grey snow
    yiq.yz += grain * 1.0 * gcol * chroma;
    // over the OSD's white strokes the noise turns the colour much harder: glyphs come
    // out tinted in patches
    [branch] if (osdA > 0.0) {
      float wc = xn * 90.0; float wi = floor(wc), wf = wc - wi; float3 wd = float3(0.0, floor(ln * 0.25), seed);
      float2 wash = lerp(float2(gn(wd + float3(wi, 23.0, 0.0)), gn(wd + float3(wi, 41.0, 0.0))),
                         float2(gn(wd + float3(wi + 1.0, 23.0, 0.0)), gn(wd + float3(wi + 1.0, 41.0, 0.0))), wf);
      yiq.yz += osdA * saturate(yiq.x) * (grain * 3.0 * wash + grain * 2.0 * gcol) * chroma;
    }
    // FM clicks: specks a sample or two long, black or a colour on bright, white on dark;
    // the whites click first. A sparse line keeps few of them.
    [branch] if (density > 0.0 && nB.r < 0.999) {
      float lum = saturate(yiq.x);
      float dens = density * (0.15 + 1.7 * lum * lum) * smoothstep(0.004, 0.04, density);
      if (nB.r < dens) {
        float pol = nB.a < 0.25 ? (lum < 0.4 ? 1.0 : -1.0) : (nB.a > 0.75 ? 1.0 : -1.0);
        float hueK = 2.0 * PI * nB.g, sat = nB.b;
        yiq.x += pol * (1.0 - 0.6 * sat) * 0.9;
        yiq.yz += float2(cos(hueK), sin(hueK)) * sat * 0.6 * max(chroma, 0.2);
      }
    }
    // motor and ESC noise on the power wiring, and the line's own offset
    yiq.x += interf.x * sin(2.0 * PI * (xn * interf.y + ln * interf.z + interf.w));
    yiq.x += t1.b - 0.5;
  }
  return saturate(toRgb(yiq));
}
#endif

#if MODE == 2
float3 boxTap(float2 p, float2 size) {
  float2 o = 0.25 * size;
  return 0.25 * (lensTap(p + float2(-o.x, -o.y)) + lensTap(p + float2(o.x, -o.y)) +
                 lensTap(p + float2(-o.x, o.y)) + lensTap(p + float2(o.x, o.y)));
}
float3 digitalPix(float2 uv) {
  float2 p = uv;
  float3 col = res > 0.5 ? boxTap(p, 1.0 / raster) : tap(p);
  float2 bsize = 16.0 / digital;
  float2 b = floor(p / bsize);
  [branch] if (softness > 0.0) {  // the bitrate drops: detail goes first, in blocks
    float2 bc = (b + 0.5) * bsize;
    float3 dc = boxTap(bc, bsize);
    float3 mid = boxTap(p, bsize * 0.5);
    col = lerp(col, lerp(mid, dc, 0.35 * softness), softness);
  }
  [branch] if (noise > 0.5 && blocks > 0.0) {
    float3 q = float3(b, seed);
    // a lost packet takes a run of blocks along the row, then the decoder resyncs
    float runStart = floor(b.x / 6.0);
    float run = h13(float3(runStart, b.y, seed + 3.1));
    float runLen = 1.0 + floor(h13(float3(runStart, b.y, seed + 9.7)) * 6.0);
    bool inRun = run < blocks * 0.7 && b.x - runStart * 6.0 < runLen;
    [branch] if (inRun || h13(q) < blocks * 0.3) {
      float kind = h13(q + 5.5);
      [branch] if (kind < 0.6) {  // stale: last frame's block, moved by a broken motion vector
        float2 mv = (float2(h13(q + 1.1), h13(q + 2.2)) - 0.5) * bsize * 3.0;
        col = SL(historyT, p + mv).rgb;
      } else if (kind < 0.9) {  // only the DC: a flat block, colour off
        float3 dc = boxTap((b + 0.5) * bsize, bsize);
        float3 y = toYiq(dc);
        y.yz += (float2(h13(float3(runStart, b.y, seed + 3.3)), h13(float3(runStart, b.y, seed + 4.4))) - 0.5) * 0.18;
        float2 f = frac(p / bsize) * 2.0 - 1.0;
        y.x += 0.08 * (h13(q + 6.6) - 0.5) * (f.x + f.y);
        col = toRgb(y);
      } else {  // garbage coefficients: stripes
        float2 f = frac(p / bsize);
        float s = cos(PI * floor(h13(q + 7.7) * 8.0) * f.x) * cos(PI * floor(h13(q + 8.8) * 8.0) * f.y);
        col = saturate(boxTap((b + 0.5) * bsize, bsize) + 0.25 * s * float3(0.8, 1.0, 0.7));
      }
    }
  }
  return saturate(col);
}
#endif

#if MODE == 3
// The camera's sensor, at its own pixels (raster): each pixel gathers the light over its
// whole area, so an edge that crosses it gives a value between its sides.
float3 sensor(float2 uv) {
  float3 col = float3(0.0, 0.0, 0.0);
  [unroll] for (int j = 0; j < 4; j++)
    [unroll] for (int i = 0; i < 4; i++) col += tap(saturate(uv + (float2(i, j) - 1.5) * 0.25 / raster));
  return col / 16.0;
}
#endif

#if MODE == 4
// The link's noise at the signal's own resolution, drawn before an analog field with the
// noise on. raster: two samples' worth of texels across by the field's total lines (a row
// a transmitted line, from the top). Left half: grain, colour speckle (x / 4.9 + 0.5) and
// snow ((s + 1) / 3); right half: the FM click over the sample: its draw (1: none), hue,
// saturation and polarity (0 by brightness, 0.5 dark, 1 bright).
float4 noisePix(float2 uv) {
  float2 px = floor(uv * raster);
  float i = px.x < samples ? px.x : px.x - samples, ln = raster.y - 1.0 - px.y;
  float4 t1 = PT(linesT, float2(0.75, (ln + 0.5) / lineRows));
  float shift = (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25;
  float xn = (i + 0.5) / samples + shift;
  xn += xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);
  float3 sd = float3(0.0, ln, seed);
  float4 c = float4(1.0, 0.0, 0.0, 0.0);
  [branch] if (px.x < samples) {
    // grain: the link's bandwidth stretches it along the line
    float gc = xn * lumaCycles * 2.0; float gi = floor(gc), gf = gc - gi;
    float g = lerp(gn(sd + float3(gi, 0.0, 0.0)), gn(sd + float3(gi + 1.0, 0.0, 0.0)), gf);
    float cc = xn * 360.0; float ci = floor(cc), cf = cc - ci;
    float2 gcol = lerp(float2(gn(sd + float3(ci, 51.0, 0.0)), gn(sd + float3(ci, 77.0, 0.0))),
                       float2(gn(sd + float3(ci + 1.0, 51.0, 0.0)), gn(sd + float3(ci + 1.0, 77.0, 0.0))), cf);
    // no picture: the receiver shows its own noise, coarse grey streaks
    float sc2 = xn * 260.0; float si = floor(sc2), sf = sc2 - si;
    float snow = 0.42 + 0.30 * lerp(gn(sd + float3(si, 9.0, 1.0)), gn(sd + float3(si + 1.0, 9.0, 1.0)), sf) + 0.12 * g;
    c = float4(g / 4.9 + 0.5, gcol / 4.9 + 0.5, (snow + 1.0) / 3.0);
  } else {
    float kc = xn * 360.0, k0 = floor(kc);
    [unroll] for (int j = 0; j < 2; j++) {
      float cell = k0 - float(j);
      float3 cq = sd + float3(cell, 0.0, 33.0);
      float dist = kc - cell - h13(cq + 1.3) * 0.5, len = 0.35 + 0.6 * h13(cq + 2.9), r = h13(cq);
      if (dist >= 0.0 && dist <= len && r < c.r)
        c = float4(r, h13(cq + 7.7), h13(cq + 8.3), h13(cq + 4.7) < 0.85 ? 0.0 : (h13(cq + 6.1) < 0.5 ? 1.0 : 0.5));
    }
  }
  return c;
}
#endif

float4 main(float4 pos : SV_Position) : SV_Target {
  // GL's uv: pixel centres, y up
  float2 uv = float2(pos.x / raster.x, 1.0 - pos.y / raster.y);
#if MODE == 4
  return noisePix(uv);
#else
#if MODE != 3
  [branch] if (snowOnly > 0.5) {
    // the receiver alone: grey streaks along the lines, no sync
    float2 px = floor(uv * raster);
    float3 sd = float3(0.0, px.y, seed);
    float sc2 = uv.x * 260.0; float si = floor(sc2), sf = sc2 - si;
    float v = 0.42 + 0.30 * lerp(gn(sd + float3(si, 9.0, 1.0)), gn(sd + float3(si + 1.0, 9.0, 1.0)), sf)
                   + 0.12 * gn(sd + float3(floor(uv.x * 500.0), 0.0, 0.0));
    return float4(saturate(v).xxx, 1.0);
  }
#endif
#if MODE == 1
  float3 col = analog(uv);
#elif MODE == 2
  float3 col = digitalPix(uv);
#elif MODE == 3
  float3 col = sensor(uv);
#else
  float3 col = tap(uv);
  if (osdIn > 0.5) { float4 od = osdTap(uv); col = col * (1.0 - od.a) + od.rgb; }
#endif
  return float4(col, 1.0);
#endif
}
)hlsl";

/* The goggles: the signal scaled into the picture, black around it. */
static const char *fpv_video_d3d11__present_ps = R"hlsl(
cbuffer C : register(b0) { float4 c[30]; };
#define hdr c[28]
Texture2D signalT : register(t0);
SamplerState linearS : register(s0);
)hlsl" FPV_VIDEO_D3D11_HDR_HLSL R"hlsl(
float4 main(float4 pos : SV_Position) : SV_Target {
  // c[0] the picture (x, y from the bottom, w, h); c[1] field lines, parity (0 lines =
  // progressive), framebuffer height; c[2] the signal's size
  float2 fc = float2(pos.x, c[1].z - pos.y);  // gl_FragCoord
  float2 p = (fc - c[0].xy) / c[0].zw;
  if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) return float4(fpv_encode(float3(0.0, 0.0, 0.0)), 1.0);
  if (c[1].x > 0.0) {
    // bob: a field's lines sit half a line lower when it carries the odd lines
    float fromTop = (1.0 - p.y) * c[1].x - 0.5 * c[1].y;
    p.y = 1.0 - fromTop / c[1].x;
  }
  // the goggles' scaler: bilinear, but each step between two samples kept to about a
  // screen pixel, so the OSD's pixels stay crisp; the camera's picture is soft already
  float2 texSize = c[2].xy;
  float2 t = p * texSize - 0.5; float2 i = floor(t);
  float2 f = saturate((t - i - 0.5) * max(c[0].zw / texSize, float2(1.0, 1.0)) + 0.5);
  float2 q = (i + f + 0.5) / texSize;
  return float4(fpv_encode(signalT.SampleLevel(linearS, float2(q.x, 1.0 - q.y), 0.0).rgb), 1.0);
}
)hlsl";

/* A triangle over the whole target, from SV_VertexID: no vertex buffer. */
static const char *fpv_video_d3d11__vs = R"hlsl(
float4 main(uint id : SV_VertexID) : SV_Position {
  float2 p = float2((id << 1) & 2, id & 2);
  return float4(p * float2(2.0, -2.0) + float2(-1.0, 1.0), 0.0, 1.0);
}
)hlsl";

typedef HRESULT(WINAPI *fpv_video_d3d11__compile_fn)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO *, ID3DInclude *,
                                                    LPCSTR, LPCSTR, UINT, UINT, ID3DBlob **, ID3DBlob **);

static int fpv_video_d3d11__compile1(fpv_video_d3d11__compile_fn fn, const char *prefix, const char *body,
                                     const char *mode, const char *target, void **code, unsigned int *size) {
    size_t n = strlen(prefix) + strlen(body) + 1;
    char *src = (char *)malloc(n);
    if (!src) return 0;
    strcpy(src, prefix);
    strcat(src, body);
    D3D_SHADER_MACRO macros[] = {{"MODE", mode}, {NULL, NULL}};
    ID3DBlob *blob = NULL, *errors = NULL;
    HRESULT hr = fn(src, strlen(src), "fpv_video_d3d11", macros, NULL, "main", target,
                    D3DCOMPILE_OPTIMIZATION_LEVEL3, 0, &blob, &errors);
    free(src);
    if (errors) {
        FPV_VIDEO_D3D11_LOG("fpv_video_d3d11: shader %s MODE=%s: %s", target, mode,
                            (const char *)errors->GetBufferPointer());
        errors->Release();
    }
    if (FAILED(hr) || !blob) return 0;
    *size = (unsigned int)blob->GetBufferSize();
    *code = malloc(*size);
    if (*code) memcpy(*code, blob->GetBufferPointer(), *size);
    blob->Release();
    return *code != NULL;
}

int fpv_video_d3d11_compile(fpv_video_d3d11 *v) {
    if (v->compiled) return v->compiled > 0;
    /* the compiler stays loaded until the process ends */
    HMODULE dll = LoadLibraryA("d3dcompiler_47.dll");
    fpv_video_d3d11__compile_fn fn =
        dll ? (fpv_video_d3d11__compile_fn)(void *)GetProcAddress(dll, "D3DCompile") : NULL;
    if (!fn) {
        FPV_VIDEO_D3D11_LOG("fpv_video_d3d11: no d3dcompiler_47.dll: no video feed");
        v->compiled = -1;
        return 0;
    }
    size_t n = strlen(fpv_video_d3d11__signal_cb) + strlen(FPV_VIDEO_D3D11_HDR_HLSL) + 1;
    char *sig = (char *)malloc(n);
    if (!sig) {
        v->compiled = -1;
        return 0;
    }
    strcpy(sig, fpv_video_d3d11__signal_cb);
    strcat(sig, FPV_VIDEO_D3D11_HDR_HLSL);
    const char *s = fpv_video_d3d11__signal_ps;
    int ok = fpv_video_d3d11__compile1(fn, sig, s, "0", "ps_5_0", &v->code[0], &v->code_size[0]) &&
             fpv_video_d3d11__compile1(fn, sig, s, "1", "ps_5_0", &v->code[1], &v->code_size[1]) &&
             fpv_video_d3d11__compile1(fn, sig, s, "2", "ps_5_0", &v->code[2], &v->code_size[2]) &&
             fpv_video_d3d11__compile1(fn, "", fpv_video_d3d11__present_ps, "0", "ps_5_0", &v->code[3], &v->code_size[3]) &&
             fpv_video_d3d11__compile1(fn, "", fpv_video_d3d11__vs, "0", "vs_5_0", &v->code[4], &v->code_size[4]) &&
             fpv_video_d3d11__compile1(fn, sig, s, "3", "ps_5_0", &v->code[5], &v->code_size[5]) &&
             fpv_video_d3d11__compile1(fn, sig, s, "4", "ps_5_0", &v->code[6], &v->code_size[6]);
    free(sig);
    v->compiled = ok ? 1 : -1;
    return ok;
}

#define FPV_VIDEO_D3D11_LINE_ROWS 512 /* >= FPV_VIDEO_MAX_LINES */

template <class T> static void fpv_video_d3d11__drop(T *&p) {
    if (p) p->Release();
    p = NULL;
}

static int fpv_video_d3d11__create(fpv_video_d3d11 *v, ID3D11Device *dev) {
    for (int i = 0; i < 6; i++) /* code[4] is the vertex shader */
        if (FAILED(dev->CreatePixelShader(v->code[i < 4 ? i : i + 1], v->code_size[i < 4 ? i : i + 1], NULL, &v->ps[i]))) {
            FPV_VIDEO_D3D11_LOG("fpv_video_d3d11: pixel shader %d failed", i);
            return 0;
        }
    if (FAILED(dev->CreateVertexShader(v->code[4], v->code_size[4], NULL, &v->vs))) return 0;
    D3D11_BUFFER_DESC bd = {};
    bd.ByteWidth = FPV_VIDEO_D3D11_CONSTANTS * 16;
    bd.Usage = D3D11_USAGE_DYNAMIC;
    bd.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
    bd.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
    if (FAILED(dev->CreateBuffer(&bd, NULL, &v->cb))) return 0;
    D3D11_SAMPLER_DESC sd = {};
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
    sd.AddressU = sd.AddressV = sd.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
    sd.MaxLOD = D3D11_FLOAT32_MAX;
    if (FAILED(dev->CreateSamplerState(&sd, &v->linear))) return 0;
    sd.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
    if (FAILED(dev->CreateSamplerState(&sd, &v->point))) return 0;
    D3D11_RASTERIZER_DESC rd = {};
    rd.FillMode = D3D11_FILL_SOLID;
    rd.CullMode = D3D11_CULL_NONE;
    rd.DepthClipEnable = TRUE;
    if (FAILED(dev->CreateRasterizerState(&rd, &v->raster))) return 0;
    D3D11_BLEND_DESC bl = {};
    bl.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
    if (FAILED(dev->CreateBlendState(&bl, &v->opaque))) return 0;
    D3D11_DEPTH_STENCIL_DESC dd = {};
    dd.DepthFunc = D3D11_COMPARISON_ALWAYS;
    if (FAILED(dev->CreateDepthStencilState(&dd, &v->nodepth))) return 0;
    D3D11_TEXTURE2D_DESC td = {};
    td.Width = 2, td.Height = FPV_VIDEO_D3D11_LINE_ROWS, td.MipLevels = 1, td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(dev->CreateTexture2D(&td, NULL, &v->lines))) return 0;
    if (FAILED(dev->CreateShaderResourceView(v->lines, NULL, &v->lines_srv))) return 0;
    return 1;
}

/* a w x h RGBA8 texture to draw into and read from */
static int fpv_video_d3d11__target(ID3D11Device *dev, ID3D11Texture2D *&tex, ID3D11ShaderResourceView *&srv,
                                   ID3D11RenderTargetView *&rtv, int w, int h) {
    fpv_video_d3d11__drop(rtv);
    fpv_video_d3d11__drop(srv);
    fpv_video_d3d11__drop(tex);
    D3D11_TEXTURE2D_DESC td = {};
    td.Width = (UINT)w, td.Height = (UINT)h, td.MipLevels = 1, td.ArraySize = 1;
    td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;
    if (FAILED(dev->CreateTexture2D(&td, NULL, &tex)) || FAILED(dev->CreateShaderResourceView(tex, NULL, &srv)) ||
        FAILED(dev->CreateRenderTargetView(tex, NULL, &rtv))) {
        fpv_video_d3d11__drop(rtv);
        fpv_video_d3d11__drop(srv);
        fpv_video_d3d11__drop(tex);
        return 0;
    }
    return 1;
}

/* NTSC's 240 field lines show 13 OSD rows when Betaflight's video system is NTSC, else
   all 16 (scaled to fit); PAL's 288 all 16 (fpv_video_d3d9.h) */
static int fpv_video_d3d11__osd_rows(const fpv_frame *f, int active_lines) {
    if (f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, osd_rows) + sizeof(uint32_t) &&
        f->video_feed.osd_rows)
        return f->video_feed.osd_rows < FPV_OSD_ROWS ? 13 : FPV_OSD_ROWS;
    return active_lines >= 288 ? FPV_OSD_ROWS : 13;
}

/* The OSD chip's picture (MAX7456 / AT7456E): Betaflight's grid of 12 x 18 font pixels,
   360 x (rows x 18) here (black, white or clear). */
static int fpv_video_d3d11__osd_chip(fpv_video_d3d11 *v, ID3D11Device *dev, ID3D11DeviceContext *ctx,
                                     const fpv_frame *f, int rows) {
    const int per = 18, lines = rows * per;
    if (v->osd && v->osd_lines == lines && !memcmp(v->osd_grid, f->osd, sizeof v->osd_grid)) return 1;
    fpv_texture font;
    if (FPV_VIDEO_D3D11_TEXTURE_GET(FPV_TEXTURE_OSD_FONT, &font) != FPV_OK || !font.rgba) return 0;
    if (!v->osd || v->osd_lines != lines) {
        fpv_video_d3d11__drop(v->osd_srv);
        fpv_video_d3d11__drop(v->osd);
        D3D11_TEXTURE2D_DESC td = {};
        td.Width = 360, td.Height = (UINT)lines, td.MipLevels = 1, td.ArraySize = 1;
        td.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        td.SampleDesc.Count = 1;
        td.Usage = D3D11_USAGE_DEFAULT;
        td.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        if (FAILED(dev->CreateTexture2D(&td, NULL, &v->osd))) return 0;
        if (FAILED(dev->CreateShaderResourceView(v->osd, NULL, &v->osd_srv))) {
            fpv_video_d3d11__drop(v->osd);
            return 0;
        }
    }
    uint8_t *pix = (uint8_t *)calloc((size_t)360 * lines, 4);
    if (!pix) return 0;
    for (int r = 0; r < rows; r++)
        for (int col = 0; col < FPV_OSD_COLS; col++) {
            unsigned g = f->osd[r * FPV_OSD_COLS + col];
            if (g == 0 || g == ' ') continue;
            for (int y = 0; y < per; y++) {
                const uint8_t *src = font.rgba + (((size_t)(g / 16) * 18 + y) * font.width + (g % 16) * 12) * 4;
                uint8_t *dst = pix + ((size_t)(r * per + y) * 360 + (size_t)col * 12) * 4;
                memcpy(dst, src, 12 * 4);
            }
        }
    ctx->UpdateSubresource(v->osd, 0, NULL, pix, 360 * 4, 0);
    free(pix);
    memcpy(v->osd_grid, f->osd, sizeof v->osd_grid);
    v->osd_lines = lines;
    return 1;
}

uint32_t fpv_video_d3d11_flags(const fpv_frame *f) {
    /* an older libfpv fills no video_feed: struct_size tells */
    if (f->struct_size < offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, chroma_boost)) return 0;
    return f->video_feed.flags;
}

int fpv_video_d3d11_osd_in_signal(const fpv_video_d3d11 *v) { return v->osd_in; }

static void fpv_video_d3d11__constants(ID3D11DeviceContext *ctx, ID3D11Buffer *cb, const float (*c)[4]) {
    D3D11_MAPPED_SUBRESOURCE m;
    if (SUCCEEDED(ctx->Map(cb, 0, D3D11_MAP_WRITE_DISCARD, 0, &m))) {
        memcpy(m.pData, c, FPV_VIDEO_D3D11_CONSTANTS * 16);
        ctx->Unmap(cb, 0);
    }
}

/* one pass: ps over all of rtv (w x h) reading srvs t0..t4 */
static void fpv_video_d3d11__pass(ID3D11DeviceContext *ctx, ID3D11PixelShader *ps, ID3D11RenderTargetView *rtv,
                                  int w, int h, ID3D11ShaderResourceView *const *srvs) {
    ID3D11ShaderResourceView *none[5] = {NULL, NULL, NULL, NULL, NULL};
    ctx->PSSetShaderResources(0, 5, none);
    ctx->OMSetRenderTargets(1, &rtv, NULL);
    D3D11_VIEWPORT vp = {0, 0, (float)w, (float)h, 0, 1};
    ctx->RSSetViewports(1, &vp);
    ctx->PSSetShaderResources(0, 5, srvs);
    ctx->PSSetShader(ps, NULL, 0);
    ctx->Draw(3, 0);
    ctx->PSSetShaderResources(0, 5, none);
}

int fpv_video_d3d11_draw(fpv_video_d3d11 *v, ID3D11Device *dev, ID3D11DeviceContext *ctx, const fpv_frame *f,
                         ID3D11ShaderResourceView *scene, unsigned int scene_w, unsigned int scene_h,
                         ID3D11RenderTargetView *target, unsigned int fb_w, unsigned int fb_h,
                         const fpv_video_d3d11_hdr *hdr, int osd_allowed, int no_signal) {
    v->osd_in = 0;
    if (v->compiled <= 0 || !scene || !target || !fb_w || !fb_h || !scene_w || !scene_h) return 0;
    if (!v->tried) {
        v->tried = 1;
        v->ok = fpv_video_d3d11__create(v, dev);
        if (!v->ok) FPV_VIDEO_D3D11_LOG("fpv_video_d3d11: device resources failed");
    }
    if (!v->ok) return 0;
    const fpv_video_feed *vf = &f->video_feed;
    uint32_t fl = fpv_video_d3d11_flags(f);
    int has_upset = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, hue_sweep) + sizeof(float);
    int has_shown = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, display_aspect) + sizeof(float);
    int noise = (fl & FPV_VIDEO_FEED_NOISE) != 0, res = (fl & FPV_VIDEO_FEED_RESOLUTION) != 0;
    int mode = !fl ? 0 : vf->system != FPV_VIDEO_DIGITAL ? 1 : 2;
    int osd_in = osd_allowed && mode == 1 && (fl & FPV_VIDEO_FEED_OSD_IN_SIGNAL);
    float active = vf->system == FPV_VIDEO_PAL ? 288.0f : 240.0f;
    float total = vf->system == FPV_VIDEO_PAL ? 313.0f : 263.0f;
    int samples = vf->raster_width >= 1 && vf->raster_width <= 2048 ? (int)vf->raster_width : 720;

    /* the picture on the screen: the camera's aspect with black bars, or all of it */
    float rx = 0, ry = 0, rw = (float)fb_w, rh = (float)fb_h;
    float pic_aspect = rw / rh;
    /* the aspect the goggles (or a DVR) show the signal at, and the OSD chip's grid in it */
    float shown = has_shown && vf->display_aspect > 0.1f ? vf->display_aspect
                  : vf->picture_aspect > 0.1f ? vf->picture_aspect : 4.0f / 3.0f;
    if (res && vf->picture_aspect > 0.1f) {
        /* shown at the goggles' (or DVR's) aspect: the camera's picture stretched, not cropped */
        pic_aspect = vf->picture_aspect;
        if (rw / rh > shown) rw = rh * shown, rx = ((float)fb_w - rw) * 0.5f;
        else rh = rw / shown, ry = ((float)fb_h - rh) * 0.5f;
    }
    /* the signal's raster: an analog field (doubled), a digital frame, or the screen's pixels */
    int w = (int)rw, h = (int)rh;
    if (res && mode == 1) w = (int)vf->raster_width * FPV_VIDEO_D3D11_UP, h = (int)active * FPV_VIDEO_D3D11_UP;
    else if (res && mode == 2) w = (int)vf->raster_width, h = (int)vf->raster_height;
    if (w < 1) w = 1;
    if (h < 1) h = 1;
    if (w > 4096) w = 4096;
    if (h > 4096) h = 4096;
    if (w != v->raster_w || h != v->raster_h || !v->tex[0] || !v->tex[1]) {
        if (!fpv_video_d3d11__target(dev, v->tex[0], v->srv[0], v->rtv[0], w, h) ||
            !fpv_video_d3d11__target(dev, v->tex[1], v->srv[1], v->rtv[1], w, h)) {
            v->raster_w = v->raster_h = 0;
            return 0;
        }
        v->raster_w = w, v->raster_h = h;
        v->have = 0;
    }
    /* the camera's sensor: its frame lines (480 or 576) a third wider than the field, times UP */
    int sensor = res && mode == 1 && !no_signal, sw = w * 4 / 3, sh = 2 * (int)active * FPV_VIDEO_D3D11_UP;
    if (sensor && (sw != v->sensor_w || sh != v->sensor_h || !v->sensor)) {
        if (!fpv_video_d3d11__target(dev, v->sensor, v->sensor_srv, v->sensor_rtv, sw, sh)) {
            v->sensor_w = v->sensor_h = 0;
            return 0;
        }
        v->sensor_w = sw, v->sensor_h = sh;
    }
    /* the link's noise at the signal's own samples (two texels each) and lines */
    int noisy = noise && mode == 1 && !no_signal, nw = 2 * samples, nh = (int)total;
    if (noisy && (nw != v->noise_w || nh != v->noise_h || !v->noise)) {
        if (!fpv_video_d3d11__target(dev, v->noise, v->noise_srv, v->noise_rtv, nw, nh)) {
            v->noise_w = v->noise_h = 0;
            return 0;
        }
        v->noise_w = nw, v->noise_h = nh;
    }
    if (osd_in && !fpv_video_d3d11__osd_chip(v, dev, ctx, f, fpv_video_d3d11__osd_rows(f, (int)active))) osd_in = 0;

    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->IASetInputLayout(NULL);
    ctx->VSSetShader(v->vs, NULL, 0);
    ctx->GSSetShader(NULL, NULL, 0);
    ctx->HSSetShader(NULL, NULL, 0);
    ctx->DSSetShader(NULL, NULL, 0);
    ctx->RSSetState(v->raster);
    ctx->OMSetBlendState(v->opaque, NULL, 0xffffffff);
    ctx->OMSetDepthStencilState(v->nodepth, 0);
    ID3D11SamplerState *samplers[2] = {v->linear, v->point};
    ctx->PSSetSamplers(0, 2, samplers);
    ctx->PSSetConstantBuffers(0, 1, &v->cb);

    float c[FPV_VIDEO_D3D11_CONSTANTS][4];
    memset(c, 0, sizeof c);
    c[28][0] = hdr ? (float)hdr->mode : 0.0f;
    c[28][1] = hdr && hdr->paper_white > 1 ? hdr->paper_white : 200.0f;

    /* a new field (frame), a change of settings, or no effects at all: draw the signal */
    int fresh = !v->have || !fl || vf->field != v->field || fl != v->flags || no_signal;
    int hold = mode == 2 && noise && vf->frozen && v->have && !no_signal; /* the goggles hold the last frame */
    if (fresh && !hold) {
        if (noise && mode == 1) {
            uint8_t rows[FPV_VIDEO_D3D11_LINE_ROWS * 8];
            memset(rows, 0, sizeof rows);
            UINT n = vf->line_count < FPV_VIDEO_MAX_LINES ? vf->line_count : FPV_VIDEO_MAX_LINES;
            memcpy(rows, vf->lines, n * 8);
            ctx->UpdateSubresource(v->lines, 0, NULL, rows, 8, 0);
        }
        c[4][0] = pic_aspect;
        c[26][0] = shown;
        c[5][0] = (float)scene_w / (float)scene_h;
        c[27][0] = (float)samples;
        c[6][0] = f->camera.distortion_k1, c[6][1] = f->camera.distortion_k2;
        c[7][0] = f->camera.distortion_zoom > 0 ? f->camera.distortion_zoom : 1.0f;
        c[8][0] = vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f;
        c[14][0] = no_signal ? (float)(GetTickCount() % 997) : vf->seed;
        c[21][0] = (float)FPV_VIDEO_D3D11_LINE_ROWS;
        /* the link's noise, once a field: the field reads it a sample at a time, however many
           pixels its picture has */
        if (noisy) {
            c[0][0] = (float)nw, c[0][1] = (float)nh;
            fpv_video_d3d11__constants(ctx, v->cb, c);
            ID3D11ShaderResourceView *srvs[5] = {NULL, NULL, v->lines_srv, NULL, NULL};
            fpv_video_d3d11__pass(ctx, v->ps[5], v->noise_rtv, nw, nh, srvs);
        }
        /* the camera's sensor: the scene through the lens into the camera's own pixels, each
           the light over its area; the field is then read from it with the lens already in */
        if (sensor) {
            c[0][0] = (float)sw, c[0][1] = (float)sh;
            fpv_video_d3d11__constants(ctx, v->cb, c);
            ID3D11ShaderResourceView *srvs[5] = {scene, NULL, NULL, NULL, NULL};
            fpv_video_d3d11__pass(ctx, v->ps[4], v->sensor_rtv, sw, sh, srvs);
            c[25][0] = 1.0f; /* reading it: the lens is done (and its HDR decoded) */
        }
        int next = v->have ? 1 - v->cur : v->cur;
        c[0][0] = (float)w, c[0][1] = (float)h;
        c[1][0] = (float)noise;
        c[2][0] = (float)res;
        c[3][0] = (float)osd_in;
        c[9][0] = vf->chroma_cycles > 1 ? vf->chroma_cycles : 53.0f;
        c[10][0] = vf->subcarrier_cycles > 1 ? vf->subcarrier_cycles : 188.5f;
        c[11][0] = vf->sharpening;
        c[12][0] = (float)(vf->field_parity & 1);
        c[13][0] = vf->roll;
        c[15][0] = active;
        c[16][0] = total;
        for (int i = 0; i < 4; i++) c[17][i] = vf->interference[i];
        c[18][0] = vf->raster_width ? (float)vf->raster_width : (float)w;
        c[18][1] = vf->raster_height ? (float)vf->raster_height : (float)h;
        c[19][0] = vf->block_errors;
        c[20][0] = noise ? vf->softness : 0.0f;
        c[23][0] = (float)(18 * fpv_video_d3d11__osd_rows(f, (int)active));
        if (has_upset && noise)
            c[24][0] = vf->chroma_boost, c[24][1] = vf->chroma_tint[0], c[24][2] = vf->chroma_tint[1],
            c[24][3] = vf->hue_sweep;
        c[29][0] = no_signal ? 1.0f : 0.0f;
        fpv_video_d3d11__constants(ctx, v->cb, c);
        ID3D11ShaderResourceView *srvs[5] = {sensor ? v->sensor_srv : scene, osd_in ? v->osd_srv : NULL, v->lines_srv,
                                             v->srv[1 - next] /* the last frame (never the target itself) */,
                                             noisy ? v->noise_srv : NULL};
        fpv_video_d3d11__pass(ctx, v->ps[mode], v->rtv[next], w, h, srvs);
        v->cur = next;
        v->have = 1;
        v->field = vf->field;
        v->flags = fl;
    }

    /* the goggles */
    memset(c, 0, 3 * sizeof c[0]);
    c[0][0] = rx, c[0][1] = ry, c[0][2] = rw, c[0][3] = rh;
    c[1][0] = res && mode == 1 ? active : 0.0f, c[1][1] = (float)(vf->field_parity & 1), c[1][2] = (float)fb_h;
    c[2][0] = (float)w, c[2][1] = (float)h;
    fpv_video_d3d11__constants(ctx, v->cb, c);
    ID3D11ShaderResourceView *srvs[5] = {v->srv[v->cur], NULL, NULL, NULL, NULL};
    fpv_video_d3d11__pass(ctx, v->ps[3], target, (int)fb_w, (int)fb_h, srvs);
    v->osd_in = osd_in;
    return 1;
}

void fpv_video_d3d11_release(fpv_video_d3d11 *v) {
    for (int i = 0; i < 6; i++) fpv_video_d3d11__drop(v->ps[i]);
    fpv_video_d3d11__drop(v->vs);
    fpv_video_d3d11__drop(v->cb);
    fpv_video_d3d11__drop(v->linear);
    fpv_video_d3d11__drop(v->point);
    fpv_video_d3d11__drop(v->raster);
    fpv_video_d3d11__drop(v->opaque);
    fpv_video_d3d11__drop(v->nodepth);
    for (int i = 0; i < 2; i++) {
        fpv_video_d3d11__drop(v->rtv[i]);
        fpv_video_d3d11__drop(v->srv[i]);
        fpv_video_d3d11__drop(v->tex[i]);
    }
    fpv_video_d3d11__drop(v->sensor_rtv);
    fpv_video_d3d11__drop(v->sensor_srv);
    fpv_video_d3d11__drop(v->sensor);
    fpv_video_d3d11__drop(v->noise_rtv);
    fpv_video_d3d11__drop(v->noise_srv);
    fpv_video_d3d11__drop(v->noise);
    fpv_video_d3d11__drop(v->osd_srv);
    fpv_video_d3d11__drop(v->osd);
    fpv_video_d3d11__drop(v->lines_srv);
    fpv_video_d3d11__drop(v->lines);
    v->tried = v->ok = 0;
    v->cur = v->raster_w = v->raster_h = v->osd_lines = 0;
    v->sensor_w = v->sensor_h = 0;
    v->noise_w = v->noise_h = 0;
    v->field = v->flags = 0;
    v->have = 0;
}

void fpv_video_d3d11_shutdown(fpv_video_d3d11 *v) {
    fpv_video_d3d11_release(v);
    for (int i = 0; i < 7; i++) {
        free(v->code[i]);
        v->code[i] = NULL;
        v->code_size[i] = 0;
    }
    v->compiled = 0;
}
#endif
