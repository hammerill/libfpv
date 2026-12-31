/*
 * fpv_video_d3d9.h - fpv_video_gl3.h for Direct3D 9 games: the same goggles
 * (the fisheye lens, and when the player turns them on in F8 > Camera the
 * video feed's analog noise, digital breakup and the camera's resolution and
 * aspect from frame.video_feed) with ps_3_0 / vs_3_0 shaders. The HLSL is
 * fpv_video_gl3.h's GLSL, only translated: keep the four headers in step
 * (fpv_video_d3d11.h has the same HLSL for shader model 5).
 * C++ (Direct3D 9's interfaces). Single header:
 *
 *   #include <d3d9.h>
 *   #define FPV_VIDEO_D3D9_IMPLEMENTATION
 *   #include "fpv_video_d3d9.h"
 *
 *   fpv_video_d3d9 v = {};
 *   fpv_video_d3d9_compile(&v);   // once, on any thread (~0.7 s): loads
 *                                 // d3dcompiler_47.dll; 0 = no video feed
 *   every frame, the scene rendered from frame.camera (vertical FOV
 *   frame.camera.fov_y_degrees) into a texture:
 *   fpv_video_d3d9_draw(&v, dev, &frame, scene_tex, scene_w, scene_h, ui_tex, fb_w, fb_h, draw_osd, user);
 *   on a device reset: fpv_video_d3d9_release(&v); at the end: fpv_video_d3d9_shutdown(&v);
 *
 * Draw only after compile returned 1 (from another thread: once it has
 * returned). It draws into the render target bound when called, over all of
 * it, and restores the device's state (a state block, the render target and
 * the depth surface). It returns 0 when it can't draw (no ps_3_0 with 1024
 * slots, a texture failed): then draw the view without it.
 *
 * `ui_tex` (or NULL) is the game's own UI to keep in the picture, the size of
 * the render target, premultiplied alpha: it goes into the camera's picture
 * after the lens (not bent by it) and under the OSD, so the feed's noise
 * covers it.
 *
 * The OSD: an analog OSD that goes into the signal
 * (FPV_VIDEO_FEED_OSD_IN_SIGNAL) is built here from frame.osd and libfpv's
 * font, as the goggles' decoder shows it (fpv_video_osd.h). draw_osd(user, data, w, h) draws
 * libfpv draw data (fpv_osd_draw_data) over the picture (digital, or the
 * effects off), alpha-blended over the bound w x h target; NULL draws no OSD.
 *
 * A game that loads libfpv at runtime defines, before the implementation,
 * FPV_VIDEO_D3D9_TEXTURE_GET and FPV_VIDEO_D3D9_OSD_DRAW_DATA to its
 * pointers to fpv_texture_get and fpv_osd_draw_data, and FPV_VIDEO_D3D9_LOG
 * (printf-like) to its log.
 * How it works: docs/INTEGRATION.md#the-video-feed.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_VIDEO_D3D9_H
#define FPV_VIDEO_D3D9_H

#include <d3d9.h>
#include <stdint.h>

#include "fpv_video_osd.h"
#include "libfpv.h"

typedef void (*fpv_video_d3d9_osd_fn)(void *user, IDirect3DDevice9 *dev, const fpv_draw_data *data, float width,
                                      float height);

typedef struct fpv_video_d3d9 {
    /* compiled shaders: signal for modes 0 (lens only), 1 (analog), 2 (digital), present, the quad's
       vs, the camera's sensor (signal MODE 3) and the link's noise (signal MODE 4) */
    void *code[7];
    unsigned int code_size[7];
    int compiled;                     /* 1 ok, -1 failed, 0 not yet */
    /* device resources */
    int tried, ok;
    IDirect3DPixelShader9 *ps[6];     /* the signal's modes 0 to 2, present, the sensor, the noise */
    IDirect3DVertexShader9 *vs;
    IDirect3DVertexDeclaration9 *decl;
    IDirect3DStateBlock9 *state;
    IDirect3DTexture9 *tex[2];        /* the signal, ping-pong: [cur] is the latest */
    int cur, raster_w, raster_h;
    IDirect3DTexture9 *sensor;        /* the camera's sensor, analog with the resolution effect */
    int sensor_w, sensor_h;
    IDirect3DTexture9 *noise;         /* the link's noise at the signal's samples, analog with noise */
    int noise_w, noise_h;
    IDirect3DTexture9 *osd;           /* the OSD as the goggles decode it, analog */
    int osd_height;
    fpv_video_osd osd_picture; /* what `osd` holds */
    IDirect3DTexture9 *lines;
    uint32_t field, flags;
    int have;                         /* a signal was drawn */
} fpv_video_d3d9;

/* Compiles the shaders (any thread, once). 1 when they are ready. */
int fpv_video_d3d9_compile(fpv_video_d3d9 *v);
/* 1 when it drew. */
int fpv_video_d3d9_draw(fpv_video_d3d9 *v, IDirect3DDevice9 *dev, const fpv_frame *frame, IDirect3DTexture9 *scene,
                        unsigned int scene_w, unsigned int scene_h, IDirect3DTexture9 *ui, unsigned int fb_w,
                        unsigned int fb_h, fpv_video_d3d9_osd_fn draw_osd, void *user);
/* Whether draw can work: compiled, and the device has what it needs (as far as known yet). */
int fpv_video_d3d9_usable(const fpv_video_d3d9 *v);
/* The feed's flags in a frame (0 for an older libfpv that fills none). */
uint32_t fpv_video_d3d9_flags(const fpv_frame *frame);
/* Releases the device's resources (device lost or reset); the next draw makes them again. */
void fpv_video_d3d9_release(fpv_video_d3d9 *v);
/* Releases everything, the compiled shaders too. */
void fpv_video_d3d9_shutdown(fpv_video_d3d9 *v);

#endif

#ifdef FPV_VIDEO_D3D9_IMPLEMENTATION
/* Analog with the resolution effect: the signal is drawn at this many pixels a sample
   and a field line each way (1440 x 480 for NTSC's 720 x 240 field), and the camera's
   sensor at as many times its pixels, so the picture isn't blocky. The OSD and the
   noise have the signal's own samples and lines, interpolated between them as the
   goggles do. */
#ifndef FPV_VIDEO_D3D9_UP
#define FPV_VIDEO_D3D9_UP 2
#endif
#include <windows.h>

#include <d3dcompiler.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#ifndef FPV_VIDEO_D3D9_LOG
#include <stdio.h>
#define FPV_VIDEO_D3D9_LOG(...) (fprintf(stderr, __VA_ARGS__), fputc('\n', stderr))
#endif
#ifndef FPV_VIDEO_D3D9_TEXTURE_GET
#define FPV_VIDEO_D3D9_TEXTURE_GET fpv_texture_get
#endif
#ifndef FPV_VIDEO_D3D9_OSD_DRAW_DATA
#define FPV_VIDEO_D3D9_OSD_DRAW_DATA fpv_osd_draw_data
#endif

/* The signal: one pixel of the feed's raster per fragment. Compiled once per
 * mode (MODE 0 lens only, 1 analog, 2 digital; 3 is the camera's sensor,
 * drawn before an analog field with the resolution effect; 4 the link's noise, drawn
 * before an analog field with the noise, at the signal's own samples), so each fits
 * ps_3_0's slots.
 * The GLSL's conventions are kept (picture coordinates 0..1 with y up); y is
 * flipped only where a texture is read at picture coordinates (S()). */
static const char *fpv_video_d3d9__signal_ps = R"hlsl(
sampler2D scene : register(s0);
sampler2D osd : register(s1);
sampler2D lines : register(s2);
sampler2D history : register(s3);
sampler2D ui : register(s4);        // the game UI kept in the picture, premultiplied
float2 raster : register(c0);       // pixels of this target
float noise : register(c1);
float res : register(c2);
float osdIn : register(c3);
float picAspect : register(c4);
float sceneAspect : register(c5);
float2 k : register(c6);
float zoom : register(c7);
float lumaCycles : register(c8);
float chromaCycles : register(c9);
float subcarrier : register(c10);
float sharpen : register(c11);
float parity : register(c12);
float roll : register(c13);
float seed : register(c14);
float activeLines : register(c15);
float totalLines : register(c16);
float4 interf : register(c17);
float2 digital : register(c18);
float blocks : register(c19);
float softness : register(c20);
float lineRows : register(c21);     // rows of the lines texture
float4 uiRect : register(c22);      // the picture in the UI's screen: x, y, width, height (0: no UI)
float3 osdMap : register(c23);      // frame row to glyph line (scale, offset), glyph lines
float2 osdPhase : register(c28);    // the subcarrier in this field: cos, sin
float4 upset : register(c24);       // chroma boost, tint I, Q, hue sweep (turns)
float direct : register(c25);       // scene is the camera sensor's picture: no lens, edges clamped
float osdAspect : register(c26);    // the aspect the signal (and the OSD in it) is shown at
float samples : register(c27);      // the signal's samples a line (the link's noise is drawn at them)
sampler2D noiseTex : register(s5);  // the link's noise (MODE 4)

static const float PI = 3.14159265;
// Dave Hoskins' hash without sine: the same on every GPU
float h13(float3 p) { p = frac(p * 0.1031); p += dot(p, p.zyx + 31.32); return frac((p.x + p.y) * p.z); }
float gn(float3 p) { return (h13(p) + h13(p + float3(17.1, 3.7, 9.3)) - 1.0) * 2.45; }
float glmod(float x, float y) { return x - y * floor(x / y); }
// a texture at picture coordinates (y up), as GL's texture()
float4 S(sampler2D s, float2 p) { return tex2Dlod(s, float4(p.x, 1.0 - p.y, 0.0, 0.0)); }
// a texture with rows from the top
float4 LT(sampler2D s, float2 uv) { return tex2Dlod(s, float4(uv, 0.0, 0.0)); }
// picture (0..1, y up) to the scene texture through the lens
float2 sceneUv(float2 p) {
  float2 scale = float2(picAspect, 1.0) / (0.5 * sqrt(picAspect * picAspect + 1.0));
  float2 c = (p - 0.5) * scale; float r2 = dot(c, c);
  float2 d = c * (1.0 + k.x * r2 + k.y * r2 * r2) / zoom / scale;
  float s = picAspect / sceneAspect;
  if (s <= 1.0) d.x *= s; else d.y /= s;
  return d + 0.5;
}
float3 lensTap(float2 p) {
  [branch] if (direct > 0.5) return S(scene, p).rgb;
  float2 s = sceneUv(p);
  float3 c = S(scene, s).rgb;
  return (s.x < 0.0 || s.x > 1.0 || s.y < 0.0 || s.y > 1.0) ? float3(0.0, 0.0, 0.0) : c;
}
// the kept game UI over the lens's picture, not through the lens
float3 withUi(float3 c, float2 p) {
  [branch] if (uiRect.z > 0.0) {
    float4 u = S(ui, uiRect.xy + p * uiRect.zw);
    c = c * (1.0 - u.a) + u.rgb;
  }
  return c;
}
// the camera's picture
float3 tap(float2 p) { return withUi(lensTap(p), p); }
// The OSD as the goggles decode it (fpv_video_osd.h): block 0 its white and cover, block 1
// its false colour. x 0..1 across the line, row the frame's rows (2 a field line) from the
// top, the same in both fields: the OSD holds still. Over a picture of another aspect
// (resolution off) the grid keeps the aspect the goggles show the signal at (osdAspect:
// 4:3, or 3:2 for a 4:3 camera on a 720 x 480 DVR), as with it on.
float4 osdAt(float x, float row, float block) {
  if (res < 0.5) x = (x - 0.5) * picAspect / osdAspect + 0.5;
  // the decoder's samples, a little steeper than linear: the goggles' scaler interpolates again
  if (res > 0.5) { float t = x * 720.0, i = floor(t) + 0.5; x = (i + 0.5 * (t - i)) / 720.0; }
  float ln = clamp(row * osdMap.x + osdMap.y + 1.0, 0.5, osdMap.z + 1.5) + block * (osdMap.z + 2.0);
  return LT(osd, float2(x, ln / (2.0 * osdMap.z + 4.0)));
}
float luma(float3 c) { return dot(c, float3(0.299, 0.587, 0.114)); }
float3 toYiq(float3 c) {
  return float3(luma(c), dot(c, float3(0.596, -0.274, -0.322)), dot(c, float3(0.211, -0.523, 0.312)));
}
float3 toRgb(float3 y) {
  return float3(dot(y, float3(1.0, 0.956, 0.621)), dot(y, float3(1.0, -0.272, -0.647)), dot(y, float3(1.0, -1.106, 1.703)));
}

#if MODE == 1
float3 analog(float2 uv) {
  float2 px = floor(uv * raster);
  // With the resolution effect the raster has up x up pixels a signal sample and field
  // line: the camera's picture is drawn at its pixels, what the signal carries (the OSD,
  // the noise) is interpolated between the signal's samples and lines.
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
    t0 = tex2Dlod(lines, float4(0.25, v, 0.0, 0.0));
    t1 = tex2Dlod(lines, float4(0.75, v, 0.0, 0.0));
  }
  float shift = noise > 0.5 ? (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25 : 0.0;
  bool blank = rolled >= activeLines;  // the vertical blanking: a black bar
  // where the line sits in the camera's picture: interlaced, a field carries every other line
  // (with the resolution effect, the camera's field integration: a field line is the sum of
  // two of the sensor's frame lines, 2 line + parity and the next; the line's rows read
  // across them, so the picture keeps the frame's detail and the field's timing)
  float yTop = res > 0.5 ? (2.0 * ln + parity + 2.0 * (sub + 0.5) / up) / (2.0 * activeLines) : rolled / activeLines;
  // the frame's row (2 a field line) in the transmitted picture, for the OSD
  float row = res > 0.5 ? 2.0 * ln + 2.0 * (sub + 0.5) / up : 2.0 * rolled;
  // x: the picture's own pixel; xn: the signal's sample, for the noise
  float x = (res > 0.5 ? (px.x + 0.5) / raster.x : uv.x) + shift;
  float xn = (res > 0.5 ? (floor(px.x / up) + 0.5) * up / raster.x : uv.x) + shift;
  // a line torn past its end shows the black porch, then the next line's start
  float wrap = xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);
  x += wrap; xn += wrap;
  bool porch = wrap != 0.0 && (xn < 0.0 || xn > 1.0);
  float2 p = float2(x, 1.0 - yTop);
  float3 yiq;
  float ph = 2.0 * PI * (x * subcarrier + 0.5 * ln);
  float2 carrier = float2(cos(ph) * osdPhase.x - sin(ph) * osdPhase.y, sin(ph) * osdPhase.x + cos(ph) * osdPhase.y);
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
    // soft bleed a few samples wide around bright edges (measured on a Cobra X DVR)
    Y += 0.6 * sharpen * (Y - Yring);
    Y = lerp(Y, dot(wide, float3(0.299, 0.587, 0.114)), 0.2);
    yiq = float3(Y, toYiq(wide).yz);
    // composite: the decoder's comb takes what differs between neighbouring lines for
    // colour, so fine detail near the subcarrier gets rainbows, but not on upright edges
    float hp = 0.5 / subcarrier, yhf = 0.0;
    [unroll] for (int j = -1; j <= 1; j++) {
      float2 q = p + float2(0.0, float(j) / activeLines);
      float3 d = tap(q) - 0.5 * (tap(q + float2(hp, 0.0)) + tap(q - float2(hp, 0.0)));
      yhf += (j == 0 ? 1.0 : -0.5) * luma(d);
    }
    yiq.yz += 0.45 * yhf * carrier;
  } else {
    yiq = toYiq(tap(p));
  }
  // The OSD chip switches the video to its black or white level after the camera; the
  // decoder rings a little after its edges and takes what changes from line to line for
  // colour (fpv_video_osd.h).
  float osdA = 0.0;
  [branch] if (osdIn > 0.5 && !blank) {
    float2 wc = (osdAt(x, row, 0.0).rg * 255.0 - 64.0) / 128.0;
    float4 cc = (osdAt(x, row, 1.0) * 255.0 - 128.0) / 256.0;
    float y0 = yiq.x;
    osdA = saturate(wc.y);
    yiq.x = y0 * (1.0 - wc.y) + wc.x;
    float2 c = cc.rg - y0 * cc.ba;
    yiq.yz = yiq.yz * (1.0 - osdA) + float2(c.x * osdPhase.x - c.y * osdPhase.y, c.x * osdPhase.y + c.y * osdPhase.x);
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
    // The goggles' comb averages neighbouring lines' fine detail and the frame's rows are
    // interpolated between them: the grain smears down a few rows, less on a good signal.
    float2 nt = float2(clamp(res > 0.5 ? (px.x + 0.5) / up : uv.x * samples, 0.5, samples - 0.5), row * 0.5);
    float2 nd = 1.0 / float2(2.0 * samples, totalLines);
    float weak = smoothstep(0.012, 0.05, grain), side = lerp(0.1, 0.2, weak);
    float4 nA = (1.0 - 2.0 * side) * LT(noiseTex, nt * nd) + side * (LT(noiseTex, (nt - float2(0.0, 1.0)) * nd) +
                                                                        LT(noiseTex, (nt + float2(0.0, 1.0)) * nd));
    float4 nB = tex2Dlod(noiseTex, float4((si + samples + 0.5) / (2.0 * samples), (ln + 0.5) / totalLines, 0.0, 0.0));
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
    // The grain isn't even: it comes in patches of a dozen samples by a few lines (the noise
    // texture's colour, stretched), and the DVR drops what is too faint, so it breaks into
    // short dashes with calm between them; near the signal's loss it is everywhere.
    float patchy = (LT(noiseTex, float2(0.35 * nt.x + 9.0, 0.23 * nt.y + 5.0) * nd).b - 0.5) * 4.9;
    float dense = smoothstep(0.05, 0.12, grain), cut = lerp(0.2, 0.7, weak) * (1.0 - dense);
    float ga = g / sqrt((1.0 - 2.0 * side) * (1.0 - 2.0 * side) + 2.0 * side * side);
    ga *= ga * ga / (ga * ga + cut * cut) * (1.0 + 0.55 * cut) * exp(lerp(0.65, 0.25, dense) * patchy - lerp(0.2, 0.04, dense));
    yiq.x += lerp(0.65, 1.0, smoothstep(0.02, 0.1, grain)) * grain * ga;
    // the comb leaves little of the grain in the colour, about twice as much on a weak
    // signal (the colour killer leaves grey snow)
    float speckle = 0.11 + 0.07 * smoothstep(0.02, 0.12, grain);
    // in soft blotches a dozen samples by a few lines
    float2 blot = (LT(noiseTex, float2(0.5 * nt.x + 3.0, 0.42 * nt.y + 11.0) * nd).gb - 0.5) * 4.9;
    yiq.yz += grain * speckle * blot * chroma;
    // over the OSD's strokes the noise turns the colour harder: tinted in patches
    yiq.yz += osdA * saturate(yiq.x) * min(grain, 0.02) * 2.0 * gcol * chroma;
    // FM clicks: specks a sample or two long, as often coloured as dark: black or a
    // colour on bright, white on dark. The whites click first (the carrier swings
    // furthest there), the darks hardly. Goggles show them in dense bands; the odd
    // lone click of a fair line doesn't show, so a sparse line keeps few of them.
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
  // the UI once, at the middle: its four taps would overflow ps_3_0's 1024 slots
  return withUi(0.25 * (lensTap(p + float2(-o.x, -o.y)) + lensTap(p + float2(o.x, -o.y)) +
                        lensTap(p + float2(-o.x, o.y)) + lensTap(p + float2(o.x, o.y))), p);
}
float3 digitalPix(float2 uv) {
  float2 p = uv;
  float3 c = res > 0.5 ? boxTap(p, 1.0 / raster) : tap(p);
  float2 bsize = 16.0 / digital;
  float2 b = floor(p / bsize);
  [branch] if (softness > 0.0) {  // the bitrate drops: detail goes first, in blocks
    float2 bc = (b + 0.5) * bsize;
    float3 dc = boxTap(bc, bsize);
    float3 mid = boxTap(p, bsize * 0.5);
    c = lerp(c, lerp(mid, dc, 0.35 * softness), softness);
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
        c = S(history, p + mv).rgb;
      } else if (kind < 0.9) {  // only the DC: a flat block, colour off
        float3 dc = boxTap((b + 0.5) * bsize, bsize);
        float3 y = toYiq(dc);
        y.yz += (float2(h13(float3(runStart, b.y, seed + 3.3)), h13(float3(runStart, b.y, seed + 4.4))) - 0.5) * 0.18;
        float2 f = frac(p / bsize) * 2.0 - 1.0;
        y.x += 0.08 * (h13(q + 6.6) - 0.5) * (f.x + f.y);
        c = toRgb(y);
      } else {  // garbage coefficients: stripes
        float2 f = frac(p / bsize);
        float s = cos(PI * floor(h13(q + 7.7) * 8.0) * f.x) * cos(PI * floor(h13(q + 8.8) * 8.0) * f.y);
        c = saturate(boxTap((b + 0.5) * bsize, bsize) + 0.25 * s * float3(0.8, 1.0, 0.7));
      }
    }
  }
  return saturate(c);
}
#endif

#if MODE == 3
// The camera's sensor, at its own pixels (raster): each pixel gathers the light over its
// whole area, so an edge that crosses it gives a value between its sides. The scene is
// at the screen's resolution, several of its pixels to one of the sensor's; sampled at
// one point a pixel, edges would snap to whole lines (hard stair steps, crawling). Down,
// over the two frame lines that a line of an interlaced camera's field sums.
float3 sensor(float2 uv) {
  float3 c = float3(0.0, 0.0, 0.0);
  for (int j = 0; j < 4; j++)
    for (int i = 0; i < 4; i++) c += tap(saturate(uv + (float2(i, j) - 1.5) * float2(0.25, 1.0) / raster));
  return c / 16.0;
}
#endif

#if MODE == 4
// The link's noise at the signal's own resolution, drawn before an analog field with the
// noise on, so its hashes run once a sample rather than once a pixel of the larger picture.
// raster: two samples' worth of texels across by the field's total lines (a row a
// transmitted line, from the top). Left half: grain, colour speckle (x / 4.9 + 0.5) and snow
// ((s + 1) / 3); right half: the FM click over the sample: its draw (1: none), hue,
// saturation and polarity (0 by brightness, 0.5 dark, 1 bright). The field decides a click
// from its draw and the picture's brightness there.
float4 noisePix(float2 uv) {
  float2 px = floor(uv * raster);
  // ln: the row from the top (vpos.y), as the field reads it (and the lines texture is laid out)
  float i = px.x < samples ? px.x : px.x - samples, ln = raster.y - 1.0 - px.y;
  float4 t1 = tex2Dlod(lines, float4(0.75, (ln + 0.5) / lineRows, 0.0, 0.0));
  float shift = (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25;
  float xn = (i + 0.5) / samples + shift;
  xn += xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);
  float3 sd = float3(0.0, ln, seed);
  if (px.x < samples) {
    // grain: FM noise grows with frequency up to the link's bandwidth, so near the
    // signal's loss it is a texture about three samples to the period; a good signal's
    // grain is broader and has no such period (measured on a DVR)
    float weak = smoothstep(0.012, 0.05, tex2Dlod(lines, float4(0.25, (ln + 0.5) / lineRows, 0.0, 0.0)).r * 0.5);
    float xs = xn * samples, x0 = floor(xs);
    float g = 0.0, gw = 0.0;
    [unroll] for (int j = -3; j <= 3; j++) {
      float d = float(j);
      float kj = exp(-d * d / 6.5) * cos(2.0 * PI * 0.35 * d) + lerp(0.8, 0.12, weak) * exp(-d * d / 3.0);
      g += kj * gn(sd + float3(x0 + d, 0.0, 0.0)); gw += kj * kj;
    }
    g /= sqrt(gw);
    float cc = xn * 150.0; float ci = floor(cc), cf = cc - ci;
    float2 gcol = lerp(float2(gn(sd + float3(ci, 51.0, 0.0)), gn(sd + float3(ci, 77.0, 0.0))),
                    float2(gn(sd + float3(ci + 1.0, 51.0, 0.0)), gn(sd + float3(ci + 1.0, 77.0, 0.0))), cf);
    // no picture: the receiver shows its own noise, coarse grey streaks
    float sc2 = xn * 260.0; float si = floor(sc2), sf = sc2 - si;
    float snow = 0.42 + 0.30 * lerp(gn(sd + float3(si, 9.0, 1.0)), gn(sd + float3(si + 1.0, 9.0, 1.0)), sf) + 0.12 * g;
    return float4(g / 4.9 + 0.5, gcol / 4.9 + 0.5, (snow + 1.0) / 3.0);
  }
  float kc = xn * 360.0, k0 = floor(kc); float4 c = float4(1.0, 0.0, 0.0, 0.0);
  [unroll] for (int j = 0; j < 2; j++) {
    float cell = k0 - float(j);
    float3 cq = sd + float3(cell, 0.0, 33.0);
    float dist = kc - cell - h13(cq + 1.3) * 0.5, len = 0.35 + 0.6 * h13(cq + 2.9), r = h13(cq);
    if (dist >= 0.0 && dist <= len && r < c.r)
      c = float4(r, h13(cq + 7.7), h13(cq + 8.3), h13(cq + 4.7) < 0.85 ? 0.0 : (h13(cq + 6.1) < 0.5 ? 1.0 : 0.5));
  }
  return c;
}
#endif

float4 main(float2 vpos : VPOS) : COLOR {
  // GL's uv: pixel centres, y up
  float2 uv = float2((vpos.x + 0.5) / raster.x, 1.0 - (vpos.y + 0.5) / raster.y);
#if MODE == 4
  return noisePix(uv);
#else
#if MODE == 1
  float3 c = analog(uv);
#elif MODE == 2
  float3 c = digitalPix(uv);
#elif MODE == 3
  float3 c = sensor(uv);
#else
  float3 c = tap(uv);
#endif
  return float4(c, 1.0);
#endif
}
)hlsl";

/* The goggles: the signal scaled into the picture, black around it. */
static const char *fpv_video_d3d9__present_ps = R"hlsl(
sampler2D signal : register(s0);
float4 rect : register(c0);   // the picture: x, y (from the bottom), width, height
float4 rows : register(c1);   // x: 1 for an analog signal at its own resolution; z: framebuffer height
float2 texSize : register(c2);
float4 main(float2 vpos : VPOS) : COLOR {
  float2 fc = float2(vpos.x + 0.5, rows.z - (vpos.y + 0.5));  // gl_FragCoord
  float2 p = (fc - rect.xy) / rect.zw;
  if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) return float4(0.0, 0.0, 0.0, 1.0);
  // the goggles' scaler. An analog field: smooth, both fields drawn over the same rows (no
  // bob: a DVR's OSD holds still; only the camera's picture alternates, by the frame line
  // between its two fields)
  if (rows.x > 0.0) return float4(tex2Dlod(signal, float4(p.x, 1.0 - p.y, 0.0, 0.0)).rgb, 1.0);
  // digital: bilinear, but each step between two pixels kept to about a screen pixel
  float2 t = p * texSize - 0.5; float2 i = floor(t);
  float2 f = saturate((t - i - 0.5) * max(rect.zw / texSize, float2(1.0, 1.0)) + 0.5);
  float2 q = (i + f + 0.5) / texSize;
  return float4(tex2Dlod(signal, float4(q.x, 1.0 - q.y, 0.0, 0.0)).rgb, 1.0);
}
)hlsl";

/* A full-screen quad given in clip space: ps_3_0 needs a vs_3_0. */
static const char *fpv_video_d3d9__vs = R"hlsl(
float4 main(float4 p : POSITION) : POSITION { return p; }
)hlsl";

typedef HRESULT(WINAPI *fpv_video_d3d9__compile_fn)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO *, ID3DInclude *,
                                                   LPCSTR, LPCSTR, UINT, UINT, ID3DBlob **, ID3DBlob **);

static int fpv_video_d3d9__compile1(fpv_video_d3d9__compile_fn fn, const char *src, const char *mode,
                                    const char *target, void **code, unsigned int *size) {
    D3D_SHADER_MACRO macros[] = {{"MODE", mode}, {NULL, NULL}};
    ID3DBlob *blob = NULL, *errors = NULL;
    HRESULT hr = fn(src, strlen(src), "fpv_video", macros, NULL, "main", target, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                    &blob, &errors);
    if (errors) {
        FPV_VIDEO_D3D9_LOG("fpv_video_d3d9: shader %s MODE=%s: %s", target, mode,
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

int fpv_video_d3d9_compile(fpv_video_d3d9 *v) {
    if (v->compiled) return v->compiled > 0;
    /* the compiler stays loaded until the process ends: unloading it from
       another thread than the one that loaded it is not worth the trouble */
    HMODULE dll = LoadLibraryA("d3dcompiler_47.dll");
    fpv_video_d3d9__compile_fn fn =
        dll ? (fpv_video_d3d9__compile_fn)(void *)GetProcAddress(dll, "D3DCompile") : NULL;
    if (!fn) {
        FPV_VIDEO_D3D9_LOG("fpv_video_d3d9: no d3dcompiler_47.dll: no video feed");
        v->compiled = -1;
        return 0;
    }
    int ok = fpv_video_d3d9__compile1(fn, fpv_video_d3d9__signal_ps, "0", "ps_3_0", &v->code[0], &v->code_size[0]) &&
             fpv_video_d3d9__compile1(fn, fpv_video_d3d9__signal_ps, "1", "ps_3_0", &v->code[1], &v->code_size[1]) &&
             fpv_video_d3d9__compile1(fn, fpv_video_d3d9__signal_ps, "2", "ps_3_0", &v->code[2], &v->code_size[2]) &&
             fpv_video_d3d9__compile1(fn, fpv_video_d3d9__present_ps, "0", "ps_3_0", &v->code[3], &v->code_size[3]) &&
             fpv_video_d3d9__compile1(fn, fpv_video_d3d9__vs, "0", "vs_3_0", &v->code[4], &v->code_size[4]) &&
             fpv_video_d3d9__compile1(fn, fpv_video_d3d9__signal_ps, "3", "ps_3_0", &v->code[5], &v->code_size[5]) &&
             fpv_video_d3d9__compile1(fn, fpv_video_d3d9__signal_ps, "4", "ps_3_0", &v->code[6], &v->code_size[6]);
    v->compiled = ok ? 1 : -1;
    return ok;
}

#define FPV_VIDEO_D3D9_LINE_ROWS 512 /* >= FPV_VIDEO_MAX_LINES */

template <class T> static void fpv_video_d3d9__drop(T *&p) {
    if (p) p->Release();
    p = NULL;
}

static int fpv_video_d3d9__create(fpv_video_d3d9 *v, IDirect3DDevice9 *dev) {
    D3DCAPS9 caps;
    memset(&caps, 0, sizeof caps);
    dev->GetDeviceCaps(&caps);
    if (caps.PixelShaderVersion < D3DPS_VERSION(3, 0) || caps.MaxPixelShader30InstructionSlots < 1024) {
        FPV_VIDEO_D3D9_LOG("fpv_video_d3d9: no ps_3_0 with 1024 slots (version %08lx, %lu slots): no video feed",
                           (unsigned long)caps.PixelShaderVersion, (unsigned long)caps.MaxPixelShader30InstructionSlots);
        return 0;
    }
    for (int i = 0; i < 6; i++)  /* code[4] is the vertex shader */
        if (FAILED(dev->CreatePixelShader((const DWORD *)v->code[i < 4 ? i : i + 1], &v->ps[i]))) {
            FPV_VIDEO_D3D9_LOG("fpv_video_d3d9: pixel shader %d failed", i);
            return 0;
        }
    if (FAILED(dev->CreateVertexShader((const DWORD *)v->code[4], &v->vs))) return 0;
    const D3DVERTEXELEMENT9 elements[] = {{0, 0, D3DDECLTYPE_FLOAT4, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_POSITION, 0},
                                          D3DDECL_END()};
    if (FAILED(dev->CreateVertexDeclaration(elements, &v->decl))) return 0;
    if (FAILED(dev->CreateTexture(2, FPV_VIDEO_D3D9_LINE_ROWS, 1, 0, D3DFMT_A8R8G8B8, D3DPOOL_MANAGED, &v->lines, NULL)))
        return 0;
    if (FAILED(dev->CreateStateBlock(D3DSBT_ALL, &v->state))) return 0;
    return 1;
}

static int fpv_video_d3d9__target(IDirect3DDevice9 *dev, IDirect3DTexture9 *&tex, int w, int h) {
    fpv_video_d3d9__drop(tex);
    return SUCCEEDED(dev->CreateTexture((UINT)w, (UINT)h, 1, D3DUSAGE_RENDERTARGET, D3DFMT_A8R8G8B8, D3DPOOL_DEFAULT,
                                        &tex, NULL));
}

static int fpv_video_d3d9__set_target(IDirect3DDevice9 *dev, IDirect3DTexture9 *tex) {
    IDirect3DSurface9 *s = NULL;
    if (FAILED(tex->GetSurfaceLevel(0, &s))) return 0;
    HRESULT hr = dev->SetRenderTarget(0, s); /* the viewport becomes all of it */
    s->Release();
    return SUCCEEDED(hr);
}

static void fpv_video_d3d9__sampler(IDirect3DDevice9 *dev, DWORD stage, IDirect3DBaseTexture9 *tex, int linear) {
    dev->SetTexture(stage, tex);
    DWORD f = linear ? D3DTEXF_LINEAR : D3DTEXF_POINT;
    dev->SetSamplerState(stage, D3DSAMP_MINFILTER, f);
    dev->SetSamplerState(stage, D3DSAMP_MAGFILTER, f);
    dev->SetSamplerState(stage, D3DSAMP_MIPFILTER, D3DTEXF_NONE);
    dev->SetSamplerState(stage, D3DSAMP_ADDRESSU, D3DTADDRESS_CLAMP);
    dev->SetSamplerState(stage, D3DSAMP_ADDRESSV, D3DTADDRESS_CLAMP);
    dev->SetSamplerState(stage, D3DSAMP_SRGBTEXTURE, FALSE);
}

/* Over the whole bound target of w x h. Direct3D 9 puts pixel centres on whole screen
   coordinates, so a quad from -1 to 1 has its edges on the first row's and column's
   centres, and they go undrawn (the game's frame shows through a line at the top and at
   the left): the quad is moved half a pixel up and left, its edges between pixels. */
static void fpv_video_d3d9__quad(fpv_video_d3d9 *v, IDirect3DDevice9 *dev, IDirect3DPixelShader9 *ps, int w, int h) {
    float dx = 1.0f / (float)w, dy = 1.0f / (float)h;
    const float q[4][4] = {{-1 - dx, 1 + dy, 0, 1}, {1 - dx, 1 + dy, 0, 1}, {-1 - dx, -1 + dy, 0, 1}, {1 - dx, -1 + dy, 0, 1}};
    dev->SetVertexDeclaration(v->decl);
    dev->SetVertexShader(v->vs);
    dev->SetPixelShader(ps);
    dev->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, q, sizeof q[0]);
}

static void fpv_video_d3d9__upload_lines(fpv_video_d3d9 *v, const fpv_video_feed *vf) {
    D3DLOCKED_RECT lr;
    if (FAILED(v->lines->LockRect(0, &lr, NULL, 0))) return;
    UINT rows = vf->line_count < FPV_VIDEO_MAX_LINES ? vf->line_count : FPV_VIDEO_MAX_LINES;
    for (UINT y = 0; y < rows; y++) {
        const uint8_t *src = vf->lines + y * 8;
        uint8_t *dst = (uint8_t *)lr.pBits + (size_t)y * lr.Pitch;
        for (int t = 0; t < 2; t++, src += 4, dst += 4) dst[0] = src[2], dst[1] = src[1], dst[2] = src[0], dst[3] = src[3];
    }
    v->lines->UnlockRect(0);
}

/* The OSD as the goggles decode it (fpv_video_osd.h), uploaded when its grid changes. */
static int fpv_video_d3d9__osd(fpv_video_d3d9 *v, IDirect3DDevice9 *dev, const fpv_frame *f) {
    fpv_texture font;
    if (FPV_VIDEO_D3D9_TEXTURE_GET(FPV_TEXTURE_OSD_FONT, &font) != FPV_OK) return 0;
    int changed = fpv_video_osd_update(&v->osd_picture, f, &font);
    if (changed < 0) return 0;
    if (!v->osd || v->osd_height != v->osd_picture.height) {
        fpv_video_d3d9__drop(v->osd);
        if (FAILED(dev->CreateTexture(FPV_VIDEO_OSD_W, (UINT)v->osd_picture.height, 1, 0, D3DFMT_A8R8G8B8,
                                      D3DPOOL_MANAGED, &v->osd, NULL)))
            return 0;
        v->osd_height = v->osd_picture.height;
        changed = 1;
    }
    if (!changed) return 1;
    D3DLOCKED_RECT lr;
    if (FAILED(v->osd->LockRect(0, &lr, NULL, 0))) {
        v->osd_height = 0; /* all of it again next time */
        return 0;
    }
    const unsigned char *src = v->osd_picture.pixels;
    for (int y = 0; y < v->osd_height; y++) {
        unsigned char *dst = (unsigned char *)lr.pBits + (size_t)y * lr.Pitch;
        for (int x = 0; x < FPV_VIDEO_OSD_W; x++, src += 4, dst += 4)
            dst[0] = src[2], dst[1] = src[1], dst[2] = src[0], dst[3] = src[3];
    }
    v->osd->UnlockRect(0);
    return 1;
}

uint32_t fpv_video_d3d9_flags(const fpv_frame *f) {
    /* an older libfpv fills no video_feed: struct_size tells */
    if (f->struct_size < offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, chroma_boost)) return 0;
    return f->video_feed.flags;
}

int fpv_video_d3d9_usable(const fpv_video_d3d9 *v) { return v->compiled > 0 && (!v->tried || v->ok); }

int fpv_video_d3d9_draw(fpv_video_d3d9 *v, IDirect3DDevice9 *dev, const fpv_frame *f, IDirect3DTexture9 *scene,
                        unsigned int scene_w, unsigned int scene_h, IDirect3DTexture9 *ui, unsigned int fb_w,
                        unsigned int fb_h, fpv_video_d3d9_osd_fn draw_osd, void *user) {
    if (v->compiled <= 0 || !scene || !fb_w || !fb_h || !scene_w || !scene_h) return 0;
    if (!v->tried) {
        v->tried = 1;
        v->ok = fpv_video_d3d9__create(v, dev);
    }
    if (!v->ok) return 0;
    const fpv_video_feed *vf = &f->video_feed;
    uint32_t fl = fpv_video_d3d9_flags(f);
    int has_upset = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, hue_sweep) + sizeof(float);
    int has_shown = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, display_aspect) + sizeof(float);
    int noise = (fl & FPV_VIDEO_FEED_NOISE) != 0, res = (fl & FPV_VIDEO_FEED_RESOLUTION) != 0;
    int mode = !fl ? 0 : vf->system != FPV_VIDEO_DIGITAL ? 1 : 2;
    int osd_in = draw_osd && mode == 1 && (fl & FPV_VIDEO_FEED_OSD_IN_SIGNAL);
    float active = vf->system == FPV_VIDEO_PAL ? 288.0f : 240.0f;
    float total = vf->system == FPV_VIDEO_PAL ? 313.0f : 263.0f;
    int samples = vf->raster_width >= 1 && vf->raster_width <= 2048 ? (int)vf->raster_width : 720;

    /* the picture on the screen: the camera's aspect with black bars, or all of it */
    float rx = 0, ry = 0, rw = (float)fb_w, rh = (float)fb_h;
    float pic_aspect = rw / rh;
    /* the aspect the goggles (or a DVR) show the signal at, and the OSD chip's grid in it
       at the same proportions whether the picture is or not (resolution off: the screen's) */
    float shown = has_shown && vf->display_aspect > 0.1f ? vf->display_aspect
                  : vf->picture_aspect > 0.1f ? vf->picture_aspect : 4.0f / 3.0f;
    if (res && vf->picture_aspect > 0.1f) {
        /* shown at the goggles' (or DVR's) aspect: the camera's picture stretched, not cropped */
        pic_aspect = vf->picture_aspect;
        if (rw / rh > shown) rw = rh * shown, rx = ((float)fb_w - rw) * 0.5f;
        else rh = rw / shown, ry = ((float)fb_h - rh) * 0.5f;
    }
    /* the signal's raster: an analog field, a digital frame, or the screen's pixels */
    int w = (int)rw, h = (int)rh;
    if (res && mode == 1) w = (int)vf->raster_width * FPV_VIDEO_D3D9_UP, h = (int)active * FPV_VIDEO_D3D9_UP;
    else if (res && mode == 2) w = (int)vf->raster_width, h = (int)vf->raster_height;
    if (w < 1) w = 1;
    if (h < 1) h = 1;
    if (w > 4096) w = 4096;
    if (h > 4096) h = 4096;
    if (w != v->raster_w || h != v->raster_h || !v->tex[0] || !v->tex[1]) {
        if (!fpv_video_d3d9__target(dev, v->tex[0], w, h) || !fpv_video_d3d9__target(dev, v->tex[1], w, h)) {
            fpv_video_d3d9__drop(v->tex[0]), fpv_video_d3d9__drop(v->tex[1]);
            v->raster_w = v->raster_h = 0;
            return 0;
        }
        v->raster_w = w, v->raster_h = h;
        v->have = 0;
    }
    /* the camera's sensor: its frame lines (480 or 576) a third wider than the field, times FPV_VIDEO_D3D9_UP */
    int sensor = res && mode == 1, sw = w * 4 / 3, sh = 2 * (int)active * FPV_VIDEO_D3D9_UP;
    if (sensor && (sw != v->sensor_w || sh != v->sensor_h || !v->sensor)) {
        if (!fpv_video_d3d9__target(dev, v->sensor, sw, sh)) {
            v->sensor_w = v->sensor_h = 0;
            return 0;
        }
        v->sensor_w = sw, v->sensor_h = sh;
    }
    /* the link's noise at the signal's own samples (two texels each) and lines */
    int noisy = noise && mode == 1, nw = 2 * samples, nh = (int)total;
    if (noisy && (nw != v->noise_w || nh != v->noise_h || !v->noise)) {
        if (!fpv_video_d3d9__target(dev, v->noise, nw, nh)) {
            v->noise_w = v->noise_h = 0;
            return 0;
        }
        v->noise_w = nw, v->noise_h = nh;
    }
    if (osd_in && !fpv_video_d3d9__osd(v, dev, f)) osd_in = 0;

    /* save state: the state block, the render target and the depth surface */
    IDirect3DSurface9 *rt = NULL, *depth = NULL;
    dev->GetRenderTarget(0, &rt);
    dev->GetDepthStencilSurface(&depth);
    v->state->Capture();
    dev->SetDepthStencilSurface(NULL); /* the targets may be larger than the game's depth */
    dev->SetRenderState(D3DRS_ZENABLE, FALSE);
    dev->SetRenderState(D3DRS_ZWRITEENABLE, FALSE);
    dev->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    dev->SetRenderState(D3DRS_ALPHATESTENABLE, FALSE);
    dev->SetRenderState(D3DRS_SCISSORTESTENABLE, FALSE);
    dev->SetRenderState(D3DRS_CULLMODE, D3DCULL_NONE);
    dev->SetRenderState(D3DRS_STENCILENABLE, FALSE);
    dev->SetRenderState(D3DRS_FOGENABLE, FALSE);
    dev->SetRenderState(D3DRS_SRGBWRITEENABLE, FALSE);
    dev->SetRenderState(D3DRS_COLORWRITEENABLE, 0xf);

    /* a new field (frame), a change of settings, or no effects at all: draw the signal */
    int fresh = !v->have || !fl || vf->field != v->field || fl != v->flags;
    int hold = mode == 2 && noise && vf->frozen && v->have; /* the goggles hold the last frame */
    int ok = 1;
    if (fresh && !hold) {
        if (noise && mode == 1) fpv_video_d3d9__upload_lines(v, vf);
        float c[29][4];
        memset(c, 0, sizeof c);
        c[4][0] = pic_aspect;
        c[26][0] = shown;
        c[5][0] = (float)scene_w / (float)scene_h;
        c[27][0] = (float)samples;
        c[6][0] = f->camera.distortion_k1, c[6][1] = f->camera.distortion_k2;
        c[7][0] = f->camera.distortion_zoom > 0 ? f->camera.distortion_zoom : 1.0f;
        if (ui) { /* the picture's place on the screen, where the game drew its UI */
            c[22][0] = rx / (float)fb_w, c[22][1] = ry / (float)fb_h;
            c[22][2] = rw / (float)fb_w, c[22][3] = rh / (float)fb_h;
        }
        /* the camera's sensor: the scene through the lens (and the kept UI) into the camera's
           own pixels, each the light over its area, as a camera downscales its sensor; the
           field is then read from it with the lens and the UI already in */
        /* the link's noise, once a field: the field reads it a sample at a time, however many
           pixels its picture has */
        if (noisy) {
            ok = fpv_video_d3d9__set_target(dev, v->noise);
            if (ok) {
                fpv_video_d3d9__sampler(dev, 2, v->lines, 0);
                c[0][0] = (float)nw, c[0][1] = (float)nh;
                c[8][0] = vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f;
                c[14][0] = vf->seed;
                c[21][0] = (float)FPV_VIDEO_D3D9_LINE_ROWS;
                dev->SetPixelShaderConstantF(0, &c[0][0], 29);
                fpv_video_d3d9__quad(v, dev, v->ps[5], nw, nh);
            }
        }
        if (sensor && ok) {
            ok = fpv_video_d3d9__set_target(dev, v->sensor);
            if (ok) {
                fpv_video_d3d9__sampler(dev, 0, scene, 1);
                fpv_video_d3d9__sampler(dev, 4, ui, 1);
                c[0][0] = (float)sw, c[0][1] = (float)sh;
                dev->SetPixelShaderConstantF(0, &c[0][0], 29);
                fpv_video_d3d9__quad(v, dev, v->ps[4], sw, sh);
                /* reading it: the lens and the UI are done */
                c[25][0] = 1.0f;
                memset(c[22], 0, sizeof c[22]);
            }
        }
        int next = v->have ? 1 - v->cur : v->cur;
        if (ok) ok = fpv_video_d3d9__set_target(dev, v->tex[next]);
        if (ok) {
            fpv_video_d3d9__sampler(dev, 0, sensor ? v->sensor : scene, 1);
            fpv_video_d3d9__sampler(dev, 1, osd_in ? v->osd : NULL, 1);
            fpv_video_d3d9__sampler(dev, 2, v->lines, 0);
            fpv_video_d3d9__sampler(dev, 3, v->tex[1 - next], 1); /* the last frame (never the target itself) */
            fpv_video_d3d9__sampler(dev, 4, ui, 1);
            fpv_video_d3d9__sampler(dev, 5, noisy ? v->noise : NULL, 1);
            c[0][0] = (float)w, c[0][1] = (float)h;
            c[1][0] = (float)noise;
            c[2][0] = (float)res;
            c[3][0] = (float)osd_in;
            c[8][0] = vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f;
            c[9][0] = vf->chroma_cycles > 1 ? vf->chroma_cycles : 53.0f;
            c[10][0] = vf->subcarrier_cycles > 1 ? vf->subcarrier_cycles : 188.5f;
            c[11][0] = vf->sharpening;
            c[12][0] = (float)(vf->field_parity & 1);
            c[13][0] = vf->roll;
            c[14][0] = vf->seed;
            c[15][0] = active;
            c[16][0] = total;
            for (int i = 0; i < 4; i++) c[17][i] = vf->interference[i];
            c[18][0] = vf->raster_width ? (float)vf->raster_width : (float)w;
            c[18][1] = vf->raster_height ? (float)vf->raster_height : (float)h;
            c[19][0] = vf->block_errors;
            c[20][0] = noise ? vf->softness : 0.0f;
            c[21][0] = (float)FPV_VIDEO_D3D9_LINE_ROWS;
            float phase = 6.2831853f * fpv_video_osd_phase(vf);
            fpv_video_osd_map(f, c[23]);
            c[23][2] = (float)(18 * fpv_video_osd_rows(f));
            c[28][0] = (float)cos(phase), c[28][1] = (float)sin(phase);
            if (has_upset && noise)
                c[24][0] = vf->chroma_boost, c[24][1] = vf->chroma_tint[0], c[24][2] = vf->chroma_tint[1],
                c[24][3] = vf->hue_sweep;
            dev->SetPixelShaderConstantF(0, &c[0][0], 29);
            fpv_video_d3d9__quad(v, dev, v->ps[mode], w, h);
            v->cur = next;
            v->have = 1;
            v->field = vf->field;
            v->flags = fl;
        }
    }

    /* the goggles */
    if (ok) {
        dev->SetRenderTarget(0, rt);
        fpv_video_d3d9__sampler(dev, 0, v->tex[v->cur], 1);
        for (DWORD s = 1; s < 6; s++) dev->SetTexture(s, NULL);
        float c[3][4] = {{rx, ry, rw, rh},
                         {res && mode == 1 ? 1.0f : 0.0f, 0.0f, (float)fb_h, 0},
                         {(float)w, (float)h, 0, 0}};
        dev->SetPixelShaderConstantF(0, &c[0][0], 3);
        fpv_video_d3d9__quad(v, dev, v->ps[3], (int)fb_w, (int)fb_h);
    }

    /* restore state (the render target first: setting it resets the viewport) */
    dev->SetRenderTarget(0, rt);
    dev->SetDepthStencilSurface(depth);
    v->state->Apply();
    if (rt) rt->Release();
    if (depth) depth->Release();
    if (!ok) return 0;

    /* the OSD over the picture (digital: the goggles draw it; or effects off) */
    if (draw_osd && !osd_in) {
        const fpv_draw_data *dd = FPV_VIDEO_D3D9_OSD_DRAW_DATA(f, (float)fb_w, (float)fb_h, FPV_OSD_STYLE_ANALOG);
        if (dd) draw_osd(user, dev, dd, (float)fb_w, (float)fb_h);
    }
    return 1;
}

void fpv_video_d3d9_release(fpv_video_d3d9 *v) {
    for (int i = 0; i < 6; i++) fpv_video_d3d9__drop(v->ps[i]);
    fpv_video_d3d9__drop(v->vs);
    fpv_video_d3d9__drop(v->decl);
    fpv_video_d3d9__drop(v->state);
    fpv_video_d3d9__drop(v->tex[0]);
    fpv_video_d3d9__drop(v->tex[1]);
    fpv_video_d3d9__drop(v->sensor);
    fpv_video_d3d9__drop(v->noise);
    fpv_video_d3d9__drop(v->osd);
    fpv_video_d3d9__drop(v->lines);
    v->tried = v->ok = 0;
    v->cur = v->raster_w = v->raster_h = v->osd_height = 0;
    v->sensor_w = v->sensor_h = 0;
    v->noise_w = v->noise_h = 0;
    v->field = v->flags = 0;
    v->have = 0;
}

void fpv_video_d3d9_shutdown(fpv_video_d3d9 *v) {
    fpv_video_d3d9_release(v);
    fpv_video_osd_free(&v->osd_picture);
    for (int i = 0; i < 7; i++) {
        free(v->code[i]);
        v->code[i] = NULL;
        v->code_size[i] = 0;
    }
    v->compiled = 0;
}
#endif
