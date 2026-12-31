/*
 * fpv_video_gl3.h - draws the FPV view the way goggles show it, with OpenGL
 * 3.3 core (or OpenGL ES 3.0 and WebGL 2 with FPV_GL3_GLES): the fisheye
 * lens, and when the player turns them on (F8 > Camera) the video feed's
 * effects from frame.video_feed: the analog link's noise (snow, sparkles,
 * torn and rolling lines, colour loss, motor noise), digital breakup, and
 * the camera's resolution and aspect with black bars. Single header, next
 * to fpv_render_gl3.h (which it uses for the OSD):
 *
 *   #include <your GL loader>
 *   #define FPV_RENDER_GL3_IMPLEMENTATION     // once, if not done elsewhere
 *   #include "fpv_render_gl3.h"
 *   #define FPV_VIDEO_GL3_IMPLEMENTATION
 *   #include "fpv_video_gl3.h"
 *
 *   fpv_video_gl3 v; fpv_video_gl3_init(&v);           // once, GL context current
 *   every frame: render the scene from frame.camera (vertical FOV
 *   frame.camera.fov_y_degrees, any aspect at least as wide as the camera's)
 *   into a texture, then
 *   fpv_video_gl3_draw(&v, &ui, &frame, scene_tex, scene_w, scene_h, fb_w, fb_h, 1);
 *   fpv_gl3_render(&ui, fpv_overlay_render(dt), fb_w, fb_h);  // overlay on top
 *   fpv_video_gl3_shutdown(&v);
 *
 * It draws into the framebuffer bound when called, over all of it, and the
 * OSD too (draw_osd = 0 skips it): an analog OSD goes into the signal, as
 * the flight controller's OSD chip does, and shows what the goggles' decoder
 * makes of the chip's pixels (fpv_video_osd.h, next to this file, which is
 * included from here), so it gets the noise, tears and rolls with the picture.
 * The signal is only redrawn when a new field (analog, 59.94 or 50 a
 * second) or frame (digital) arrives, so the feed runs at the link's rate
 * whatever the game's. Saves and restores the GL state it changes.
 * How it works, to port it: docs/INTEGRATION.md#the-video-feed.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_VIDEO_GL3_H
#define FPV_VIDEO_GL3_H

#include "fpv_render_gl3.h"
#include "fpv_video_osd.h"
#include "libfpv.h"

typedef struct fpv_video_gl3 {
    unsigned int signal_prog[5];  /* per mode: lens only, analog, digital; the camera's sensor, the link's noise */
    unsigned int present_prog, vao;
    unsigned int fbo[2], tex[2];  /* the signal, ping-pong: [cur] is the latest */
    int cur, raster_w, raster_h;
    unsigned int sensor_fbo, sensor_tex;  /* the camera's sensor, analog with the resolution effect */
    int sensor_w, sensor_h;
    unsigned int noise_fbo, noise_tex;  /* the link's noise at the signal's samples, analog with noise */
    int noise_w, noise_h;
    unsigned int osd_tex;         /* the OSD as the goggles decode it, analog */
    fpv_video_osd osd;
    unsigned int lines_tex;
    uint32_t field, flags;
    int have;                     /* a signal was drawn */
    int sl[5][40], pl[8];         /* uniform locations */
} fpv_video_gl3;

int fpv_video_gl3_init(fpv_video_gl3 *v);
void fpv_video_gl3_draw(fpv_video_gl3 *v, fpv_gl3 *ui, const fpv_frame *frame, unsigned int scene_tex, int scene_w,
                        int scene_h, int fb_w, int fb_h, int draw_osd);
void fpv_video_gl3_shutdown(fpv_video_gl3 *v);

#endif

#ifdef FPV_VIDEO_GL3_IMPLEMENTATION
/* Analog with the resolution effect: the signal is drawn at this many pixels a sample
   and a field line each way (1440 x 480 for NTSC's 720 x 240 field), and the camera's
   sensor at as many times its pixels, so the picture isn't blocky. The OSD and the
   noise have the signal's own samples and lines, interpolated between them as the
   goggles do. */
#ifndef FPV_VIDEO_GL3_UP
#define FPV_VIDEO_GL3_UP 2
#endif
#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#ifndef GL_FRAMEBUFFER_BINDING
#define GL_FRAMEBUFFER_BINDING 0x8CA6
#endif

#ifdef FPV_GL3_GLES
#define FPV_VIDEO_GL3_VERSION "#version 300 es\nprecision highp float;\nprecision highp int;\nprecision highp sampler2D;\n"
#else
#define FPV_VIDEO_GL3_VERSION "#version 330 core\n"
#endif

static const char *fpv_video_gl3__vs =
    "out vec2 uv;\n"
    "void main() { vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));\n"
    "  uv = p; gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0); }\n";

/* The signal: one pixel of the feed's raster per fragment. Built once per
 * mode (FPV_VIDEO_MODE 0 lens only, 1 analog, 2 digital; 3 is the camera's
 * sensor, drawn before an analog field with the resolution effect; 4 the link's noise,
 * drawn before an analog field with the noise, at the signal's own samples) rather than as one
 * program that branches on it: as one, it is too big for Direct3D's shader
 * compiler, which ANGLE (Chrome and Edge on Windows) runs it through, and
 * the browser's GPU process dies of a stack overflow compiling it. */
static const char *fpv_video_gl3__signal_fs =
    "in vec2 uv; out vec4 o;\n"
    "uniform sampler2D scene, osd, lines, history;\n"
    "uniform vec2 raster;        // pixels of this target\n"
    "uniform float noise, res, osdIn;\n"
    "uniform float picAspect, sceneAspect;\n"
    "uniform vec2 k; uniform float zoom; uniform vec2 sceneTexel;\n"
    "uniform float direct;       // scene is the camera sensor's picture: no lens, edges clamped\n"
    "uniform float lumaCycles, chromaCycles, subcarrier, sharpen;\n"
    "uniform float parity, roll, seed, activeLines, totalLines, ntsc;\n"
    "uniform vec4 interf;\n"
    "uniform vec2 digital; uniform float blocks, softness;\n"
    "uniform vec3 osdMap; uniform float osdAspect;  // frame row to glyph line (scale, offset), glyph lines\n"
    "uniform vec2 osdPhase;       // the subcarrier in this field: cos, sin\n"
    "uniform vec4 upset;  // upset: chroma boost, tint I, Q, hue sweep (turns)\n"
    "uniform sampler2D noiseTex; uniform float samples;  // the link's noise (FPV_VIDEO_MODE 4); the signal's samples\n"
    "const float PI = 3.14159265;\n"
    /* Dave Hoskins' hash without sine: the same on every GPU */
    "float h13(vec3 p) { p = fract(p * 0.1031); p += dot(p, p.zyx + 31.32); return fract((p.x + p.y) * p.z); }\n"
    "float gn(vec3 p) { return (h13(p) + h13(p + vec3(17.1, 3.7, 9.3)) - 1.0) * 2.45; }\n"
    /* picture (0..1, y up) to the scene texture through the lens */
    "vec2 sceneUv(vec2 p) {\n"
    "  vec2 scale = vec2(picAspect, 1.0) / (0.5 * sqrt(picAspect * picAspect + 1.0));\n"
    "  vec2 c = (p - 0.5) * scale; float r2 = dot(c, c);\n"
    "  vec2 d = c * (1.0 + k.x * r2 + k.y * r2 * r2) / zoom / scale;\n"
    "  float s = picAspect / sceneAspect;\n"
    "  if (s <= 1.0) d.x *= s; else d.y /= s;\n"
    "  return d + 0.5;\n"
    "}\n"
    "vec3 tap(vec2 p) { if (direct > 0.5) return texture(scene, p).rgb;\n"
    "  vec2 s = sceneUv(p);\n"
    "  return (s.x < 0.0 || s.x > 1.0 || s.y < 0.0 || s.y > 1.0) ? vec3(0.0) : texture(scene, s).rgb; }\n"
    "// The OSD as the goggles decode it (fpv_video_osd.h): block 0 its white and cover, block 1\n"
    "// its false colour. x 0..1 across the line, row the frame's rows (2 a field line) from the\n"
    "// top, the same in both fields: the OSD holds still. Over a picture of another aspect\n"
    "// (resolution off) the grid keeps the aspect the goggles show the signal at (osdAspect:\n"
    "// 4:3, or 3:2 for a 4:3 camera on a 720 x 480 DVR), as with it on.\n"
    "vec4 osdAt(float x, float row, float block) {\n"
    "  if (res < 0.5) x = (x - 0.5) * picAspect / osdAspect + 0.5;\n"
    "  // the decoder's samples, a little steeper than linear: the goggles' scaler interpolates again\n"
    "  if (res > 0.5) { float t = x * 720.0, i = floor(t) + 0.5; x = (i + 0.5 * (t - i)) / 720.0; }\n"
    "  float ln = clamp(row * osdMap.x + osdMap.y + 1.0, 0.5, osdMap.z + 1.5) + block * (osdMap.z + 2.0);\n"
    "  return texture(osd, vec2(x, ln / (2.0 * osdMap.z + 4.0)));\n"
    "}\n"
    "const mat3 toYiq = mat3(0.299, 0.596, 0.211, 0.587, -0.274, -0.523, 0.114, -0.322, 0.312);\n"
    "const mat3 toRgb = mat3(1.0, 1.0, 1.0, 0.956, -0.272, -1.106, 0.621, -0.647, 1.703);\n"
    "#if FPV_VIDEO_MODE == 1\n"
    "vec3 analog() {\n"
    "  vec2 px = floor(uv * raster);\n"
    "  // With the resolution effect the raster has up x up pixels a signal sample and field\n"
    "  // line: the camera's picture is drawn at its pixels, what the signal carries (the OSD,\n"
    "  // the noise) is interpolated between the signal's samples and lines.\n"
    "  float up = res > 0.5 ? floor(raster.y / activeLines + 0.5) : 1.0;\n"
    "  float fromTop = raster.y - 1.0 - px.y;\n"
    "  // the field line this pixel shows (from the top), its row in that line, and, when the\n"
    "  // picture rolls, the transmitted line it carries\n"
    "  float lineF = res > 0.5 ? floor(fromTop / up) : (1.0 - uv.y) * activeLines;\n"
    "  float sub = res > 0.5 ? fromTop - lineF * up : 0.0;\n"
    "  float rolled = mod(lineF + roll * totalLines, totalLines);\n"
    "  float line = floor(rolled);\n"
    "  vec4 t0 = vec4(0.0, 0.0, 1.0, 1.0), t1 = vec4(0.5, 0.5, 0.5, 0.5);\n"
    "  if (noise > 0.5) { t0 = texelFetch(lines, ivec2(0, int(line)), 0); t1 = texelFetch(lines, ivec2(1, int(line)), 0); }\n"
    "  float shift = noise > 0.5 ? (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25 : 0.0;\n"
    "  bool blank = rolled >= activeLines;  // the vertical blanking: a black bar\n"
    "  // where the line sits in the camera's picture: interlaced, a field carries every other line\n"
    "  // (with the resolution effect, the camera's field integration: a field line is the sum of\n"
    "  // two of the sensor's frame lines, 2 line + parity and the next; the line's rows read\n"
    "  // across them, so the picture keeps the frame's detail and the field's timing)\n"
    "  float yTop = res > 0.5 ? (2.0 * line + parity + 2.0 * (sub + 0.5) / up) / (2.0 * activeLines) : rolled / activeLines;\n"
    "  // the frame's row (2 a field line) in the transmitted picture, for the OSD\n"
    "  float row = res > 0.5 ? 2.0 * line + 2.0 * (sub + 0.5) / up : 2.0 * rolled;\n"
    "  // x: the picture's own pixel; xn: the signal's sample, for the noise\n"
    "  float x = (res > 0.5 ? (px.x + 0.5) / raster.x : uv.x) + shift;\n"
    "  float xn = (res > 0.5 ? (floor(px.x / up) + 0.5) * up / raster.x : uv.x) + shift;\n"
    "  // a line torn past its end shows the black porch, then the next line's start\n"
    "  float wrap = xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);\n"
    "  x += wrap; xn += wrap;\n"
    "  bool porch = wrap != 0.0 && (xn < 0.0 || xn > 1.0);\n"
    "  vec2 p = vec2(x, 1.0 - yTop);\n"
    "  vec3 yiq;\n"
    "  float ph = 2.0 * PI * (x * subcarrier + 0.5 * line);\n"
    "  vec2 carrier = vec2(cos(ph) * osdPhase.x - sin(ph) * osdPhase.y, sin(ph) * osdPhase.x + cos(ph) * osdPhase.y);\n"
    "  if (res > 0.5) {\n"
    "    // the camera and the link: luma limited to lumaCycles (about -6 dB there), colour\n"
    "    // to chromaCycles, colour a little late\n"
    "    float sl = 0.25 / lumaCycles, sc = 0.35 / chromaCycles;\n"
    "    float Y = 0.0, Yring = 0.0, wsum = 0.0; vec3 wide = vec3(0.0); float wcs = 0.0;\n"
    "    for (int i = -3; i <= 3; i++) {\n"
    "      float fi = float(i); float w = exp(-0.5 * (fi * 0.75) * (fi * 0.75));\n"
    "      vec2 q = p + vec2(fi * 0.75 * sl, 0.0);\n"
    "      float y = dot(tap(q), vec3(0.299, 0.587, 0.114));\n"
    "      Y += w * y; wsum += w; if (abs(i) >= 2) Yring += y * 0.25;\n"
    "      wide += w * tap(p + vec2(fi * 0.75 * sc + 0.3 * sc, 0.0)); wcs += w;\n"
    "    }\n"
    "    Y /= wsum; wide /= wcs;\n"
    "    // the camera's edge enhancement, mild (faint halos), and the lens's and sensor's\n"
    "    // soft bleed a few samples wide around bright edges (measured on a Cobra X DVR)\n"
    "    Y += 0.6 * sharpen * (Y - Yring);\n"
    "    Y = mix(Y, dot(wide, vec3(0.299, 0.587, 0.114)), 0.2);\n"
    "    yiq = vec3(Y, (toYiq * wide).yz);\n"
    "    // composite: the decoder's comb takes what differs between neighbouring lines for\n"
    "    // colour, so fine detail near the subcarrier gets rainbows, but not on upright edges\n"
    "    float hp = 0.5 / subcarrier, yhf = 0.0;\n"
    "    for (int j = -1; j <= 1; j++) {\n"
    "      vec2 q = p + vec2(0.0, float(j) / activeLines);\n"
    "      vec3 d = tap(q) - 0.5 * (tap(q + vec2(hp, 0.0)) + tap(q - vec2(hp, 0.0)));\n"
    "      yhf += (j == 0 ? 1.0 : -0.5) * dot(d, vec3(0.299, 0.587, 0.114));\n"
    "    }\n"
    "    yiq.yz += 0.45 * yhf * carrier;\n"
    "  } else {\n"
    "    yiq = toYiq * tap(p);\n"
    "  }\n"
    "  // The OSD chip switches the video to its black or white level after the camera; the\n"
    "  // decoder rings a little after its edges and takes what changes from line to line for\n"
    "  // colour (fpv_video_osd.h).\n"
    "  float osdA = 0.0;\n"
    "  if (osdIn > 0.5 && !blank) {\n"
    "    vec2 wc = (osdAt(x, row, 0.0).rg * 255.0 - 64.0) / 128.0;\n"
    "    vec4 cc = (osdAt(x, row, 1.0) * 255.0 - 128.0) / 256.0;\n"
    "    float y0 = yiq.x;\n"
    "    osdA = clamp(wc.y, 0.0, 1.0);\n"
    "    yiq.x = y0 * (1.0 - wc.y) + wc.x;\n"
    "    vec2 c = cc.rg - y0 * cc.ba;\n"
    "    yiq.yz = yiq.yz * (1.0 - osdA) + vec2(c.x * osdPhase.x - c.y * osdPhase.y, c.x * osdPhase.y + c.y * osdPhase.x);\n"
    "  }\n"
    "  // the black porch where a torn line starts, the blanking bar of a rolling picture:\n"
    "  // black while there is a signal, the receiver's snow when there is none\n"
    "  if (porch) yiq = vec3(0.0);\n"
    "  if (noise > 0.5) {\n"
    "    float grain = t0.r * 0.5, density = t0.g * t0.g * t0.g, chroma = t0.b, pic = t0.a;\n"
    "    float hue = (t1.a - 0.5) * 2.0 * PI + 2.0 * PI * upset.w * xn;\n"
    "    // the link's noise at this sample of the line, drawn at the signal's own resolution\n"
    "    // before the field (FPV_VIDEO_MODE 4): grain, colour speckle, snow, and the FM click\n"
    "    // over the sample. The picture may have more pixels; the noise stays at the samples.\n"
    "    float si = res > 0.5 ? floor(px.x / up) : min(floor(uv.x * samples), samples - 1.0);\n"
    "    // The goggles' comb averages neighbouring lines' fine detail and the frame's rows are\n"
    "    // interpolated between them: the grain smears down a few rows, less on a good signal.\n"
    "    vec2 nt = vec2(clamp(res > 0.5 ? (px.x + 0.5) / up : uv.x * samples, 0.5, samples - 0.5), row * 0.5);\n"
    "    vec2 nd = 1.0 / vec2(2.0 * samples, totalLines);\n"
    "    float weak = smoothstep(0.012, 0.05, grain), side = mix(0.1, 0.2, weak);\n"
    "    vec4 nA = (1.0 - 2.0 * side) * texture(noiseTex, nt * nd) + side * (texture(noiseTex, (nt - vec2(0.0, 1.0)) * nd) +\n"
    "                                                                        texture(noiseTex, (nt + vec2(0.0, 1.0)) * nd));\n"
    "    vec4 nB = texelFetch(noiseTex, ivec2(int(si + samples), int(line)), 0);\n"
    "    float g = (nA.r - 0.5) * 4.9, snow = nA.a * 3.0 - 1.0;\n"
    "    vec2 gcol = (nA.gb - 0.5) * 4.9;\n"
    "    if (blank) { yiq = vec3(0.01, 0.0, 0.0); chroma = 0.0; }\n"
    "    yiq.x = mix(snow, yiq.x, pic);\n"
    "    yiq.yz *= pic;\n"
    "    // colour: the burst's phase (hue), the colour killer, and the decoder thrown off\n"
    "    // by a hit (oversaturated, the hue sweeping across, the highlights tinted)\n"
    "    float cs = cos(hue), sn = sin(hue);\n"
    "    yiq.yz = mat2(cs, sn, -sn, cs) * yiq.yz * chroma * (1.0 + upset.x);\n"
    "    yiq.yz += upset.yz * clamp(yiq.x, 0.0, 1.0) * chroma;\n"
    "    // The grain isn't even: it comes in patches of a dozen samples by a few lines (the noise\n"
    "    // texture's colour, stretched), and the DVR drops what is too faint, so it breaks into\n"
    "    // short dashes with calm between them; near the signal's loss it is everywhere.\n"
    "    float patchy = (texture(noiseTex, vec2(0.35 * nt.x + 9.0, 0.23 * nt.y + 5.0) * nd).b - 0.5) * 4.9;\n"
    "    float dense = smoothstep(0.05, 0.12, grain), cut = mix(0.2, 0.7, weak) * (1.0 - dense);\n"
    "    float ga = g / sqrt((1.0 - 2.0 * side) * (1.0 - 2.0 * side) + 2.0 * side * side);\n"
    "    ga *= ga * ga / (ga * ga + cut * cut) * (1.0 + 0.55 * cut) * exp(mix(0.65, 0.25, dense) * patchy - mix(0.2, 0.04, dense));\n"
    "    yiq.x += mix(0.65, 1.0, smoothstep(0.02, 0.1, grain)) * grain * ga;\n"
    "    // the comb leaves little of the grain in the colour, about twice as much on a weak\n"
    "    // signal (the colour killer leaves grey snow)\n"
    "    float speckle = 0.11 + 0.07 * smoothstep(0.02, 0.12, grain);\n"
    "    // in soft blotches a dozen samples by a few lines\n"
    "    vec2 blot = (texture(noiseTex, vec2(0.5 * nt.x + 3.0, 0.42 * nt.y + 11.0) * nd).gb - 0.5) * 4.9;\n"
    "    yiq.yz += grain * speckle * blot * chroma;\n"
    "    // over the OSD's strokes the noise turns the colour harder: tinted in patches\n"
    "    yiq.yz += osdA * clamp(yiq.x, 0.0, 1.0) * min(grain, 0.02) * 2.0 * gcol * chroma;\n"
    "    // FM clicks: specks a sample or two long, as often coloured as dark: black or a\n"
    "    // colour on bright, white on dark. The whites click first (the carrier swings\n"
    "    // furthest there), the darks hardly. Goggles show them in dense bands; the odd\n"
    "    // lone click of a fair line doesn't show, so a sparse line keeps few of them.\n"
    "    if (density > 0.0 && nB.r < 0.999) {\n"
    "      float lum = clamp(yiq.x, 0.0, 1.0);\n"
    "      float dens = density * (0.15 + 1.7 * lum * lum) * smoothstep(0.004, 0.04, density);\n"
    "      if (nB.r < dens) {\n"
    "        float pol = nB.a < 0.25 ? (lum < 0.4 ? 1.0 : -1.0) : (nB.a > 0.75 ? 1.0 : -1.0);\n"
    "        float hueK = 2.0 * PI * nB.g, sat = nB.b;\n"
    "        yiq.x += pol * (1.0 - 0.6 * sat) * 0.9;\n"
    "        yiq.yz += vec2(cos(hueK), sin(hueK)) * sat * 0.6 * max(chroma, 0.2);\n"
    "      }\n"
    "    }\n"
    "    // motor and ESC noise on the power wiring, and the line's own offset\n"
    "    yiq.x += interf.x * sin(2.0 * PI * (xn * interf.y + line * interf.z + interf.w));\n"
    "    yiq.x += t1.b - 0.5;\n"
    "  }\n"
    "  vec3 rgb = toRgb * yiq;\n"
    "  return clamp(rgb, 0.0, 1.0);\n"
    "}\n"
    "#elif FPV_VIDEO_MODE == 2\n"
    "vec3 boxTap(vec2 p, vec2 size) {\n"
    "  vec2 o = 0.25 * size;\n"
    "  return 0.25 * (tap(p + vec2(-o.x, -o.y)) + tap(p + vec2(o.x, -o.y)) + tap(p + vec2(-o.x, o.y)) + tap(p + vec2(o.x, o.y)));\n"
    "}\n"
    "vec3 digitalPix() {\n"
    "  vec2 p = uv;\n"
    "  vec3 c = res > 0.5 ? boxTap(p, 1.0 / raster) : tap(p);\n"
    "  vec2 bsize = 16.0 / digital;\n"
    "  vec2 b = floor(p / bsize);\n"
    "  if (softness > 0.0) {  // the bitrate drops: detail goes first, in blocks\n"
    "    vec2 bc = (b + 0.5) * bsize;\n"
    "    vec3 dc = boxTap(bc, bsize);\n"
    "    vec3 mid = boxTap(p, bsize * 0.5);\n"
    "    c = mix(c, mix(mid, dc, 0.35 * softness), softness);\n"
    "  }\n"
    "  if (noise > 0.5 && blocks > 0.0) {\n"
    "    vec3 q = vec3(b, seed);\n"
    "    // errors come in runs along the stream: a lost block often takes its neighbours\n"
    "    // a lost packet takes a run of blocks along the row, then the decoder resyncs\n"
    "    float runStart = floor(b.x / 6.0);\n"
    "    float run = h13(vec3(runStart, b.y, seed + 3.1));\n"
    "    float runLen = 1.0 + floor(h13(vec3(runStart, b.y, seed + 9.7)) * 6.0);\n"
    "    bool inRun = run < blocks * 0.7 && b.x - runStart * 6.0 < runLen;\n"
    "    if (inRun || h13(q) < blocks * 0.3) {\n"
    "      float kind = h13(q + 5.5);\n"
    "      if (kind < 0.6) {  // stale: last frame's block, moved by a broken motion vector\n"
    "        vec2 mv = (vec2(h13(q + 1.1), h13(q + 2.2)) - 0.5) * bsize * 3.0;\n"
    "        c = texture(history, p + mv).rgb;\n"
    "      } else if (kind < 0.9) {  // only the DC: a flat block, colour off\n"
    "        vec3 dc = boxTap((b + 0.5) * bsize, bsize);\n"
    "        vec3 y = toYiq * dc; y.yz += (vec2(h13(vec3(runStart, b.y, seed + 3.3)), h13(vec3(runStart, b.y, seed + 4.4))) - 0.5) * 0.18;\n"
    "        vec2 f = fract(p / bsize) * 2.0 - 1.0;\n"
    "        y.x += 0.08 * (h13(q + 6.6) - 0.5) * (f.x + f.y);\n"
    "        c = toRgb * y;\n"
    "      } else {  // garbage coefficients: stripes\n"
    "        vec2 f = fract(p / bsize);\n"
    "        float s = cos(PI * floor(h13(q + 7.7) * 8.0) * f.x) * cos(PI * floor(h13(q + 8.8) * 8.0) * f.y);\n"
    "        c = clamp(boxTap((b + 0.5) * bsize, bsize) + 0.25 * s * vec3(0.8, 1.0, 0.7), 0.0, 1.0);\n"
    "      }\n"
    "    }\n"
    "  }\n"
    "  return clamp(c, 0.0, 1.0);\n"
    "}\n"
    "#elif FPV_VIDEO_MODE == 3\n"
    "// The camera's sensor, at its own pixels (raster): each pixel gathers the light over its\n"
    "// whole area, so an edge that crosses it gives a value between its sides. The scene is\n"
    "// at the screen's resolution, several of its pixels to one of the sensor's; sampled at\n"
    "// one point a pixel, edges would snap to whole lines (hard stair steps, crawling). Down,\n"
    "// over the two frame lines that a line of an interlaced camera's field sums.\n"
    "vec3 sensor() {\n"
    "  vec3 c = vec3(0.0);\n"
    "  for (int j = 0; j < 4; j++)\n"
    "    for (int i = 0; i < 4; i++) c += tap(clamp(uv + (vec2(float(i), float(j)) - 1.5) * vec2(0.25, 1.0) / raster, 0.0, 1.0));\n"
    "  return c / 16.0;\n"
    "}\n"
    "#elif FPV_VIDEO_MODE == 4\n"
    "// The link's noise at the signal's own resolution, drawn before an analog field with the\n"
    "// noise on, so its hashes run once a sample rather than once a pixel of the larger picture.\n"
    "// raster: two samples' worth of texels across by the field's total lines (a row a\n"
    "// transmitted line, from the top). Left half: grain, colour speckle (x / 4.9 + 0.5) and snow\n"
    "// ((s + 1) / 3); right half: the FM click over the sample: its draw (1: none), hue,\n"
    "// saturation and polarity (0 by brightness, 0.5 dark, 1 bright). The field decides a click\n"
    "// from its draw and the picture's brightness there.\n"
    "vec4 noisePix() {\n"
    "  vec2 px = floor(uv * raster);\n"
    "  float i = px.x < samples ? px.x : px.x - samples, line = px.y;\n"
    "  vec4 t1 = texelFetch(lines, ivec2(1, int(line)), 0);\n"
    "  float shift = (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25;\n"
    "  float xn = (i + 0.5) / samples + shift;\n"
    "  xn += xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);\n"
    "  vec3 sd = vec3(0.0, line, seed);\n"
    "  if (px.x < samples) {\n"
    "    // grain: FM noise grows with frequency up to the link's bandwidth, so near the\n"
    "    // signal's loss it is a texture about three samples to the period; a good signal's\n"
    "    // grain is broader and has no such period (measured on a DVR)\n"
    "    float weak = smoothstep(0.012, 0.05, texelFetch(lines, ivec2(0, int(line)), 0).r * 0.5);\n"
    "    float xs = xn * samples, x0 = floor(xs);\n"
    "    float g = 0.0, gw = 0.0;\n"
    "    for (int j = -3; j <= 3; j++) {\n"
    "      float d = float(j);\n"
    "      float kj = exp(-d * d / 6.5) * cos(2.0 * PI * 0.35 * d) + mix(0.8, 0.12, weak) * exp(-d * d / 3.0);\n"
    "      g += kj * gn(sd + vec3(x0 + d, 0.0, 0.0)); gw += kj * kj;\n"
    "    }\n"
    "    g /= sqrt(gw);\n"
    "    float cc = xn * 150.0; float ci = floor(cc), cf = cc - ci;\n"
    "    vec2 gcol = mix(vec2(gn(sd + vec3(ci, 51.0, 0.0)), gn(sd + vec3(ci, 77.0, 0.0))),\n"
    "                    vec2(gn(sd + vec3(ci + 1.0, 51.0, 0.0)), gn(sd + vec3(ci + 1.0, 77.0, 0.0))), cf);\n"
    "    // no picture: the receiver shows its own noise, coarse grey streaks\n"
    "    float sc2 = xn * 260.0; float si = floor(sc2), sf = sc2 - si;\n"
    "    float snow = 0.42 + 0.30 * mix(gn(sd + vec3(si, 9.0, 1.0)), gn(sd + vec3(si + 1.0, 9.0, 1.0)), sf)\n"
    "                      + 0.12 * g;\n"
    "    return vec4(g / 4.9 + 0.5, gcol / 4.9 + 0.5, (snow + 1.0) / 3.0);\n"
    "  }\n"
    "  float kc = xn * 360.0, k0 = floor(kc); vec4 c = vec4(1.0, 0.0, 0.0, 0.0);\n"
    "  for (int j = 0; j < 2; j++) {\n"
    "    float cell = k0 - float(j);\n"
    "    vec3 cq = sd + vec3(cell, 0.0, 33.0);\n"
    "    float dist = kc - cell - h13(cq + 1.3) * 0.5, len = 0.35 + 0.6 * h13(cq + 2.9), r = h13(cq);\n"
    "    if (dist >= 0.0 && dist <= len && r < c.r)\n"
    "      c = vec4(r, h13(cq + 7.7), h13(cq + 8.3), h13(cq + 4.7) < 0.85 ? 0.0 : (h13(cq + 6.1) < 0.5 ? 1.0 : 0.5));\n"
    "  }\n"
    "  return c;\n"
    "}\n"
    "#endif\n"
    "void main() {\n"
    "#if FPV_VIDEO_MODE == 4\n"
    "  o = noisePix();\n"
    "#else\n"
    "#if FPV_VIDEO_MODE == 1\n"
    "  vec3 c = analog();\n"
    "#elif FPV_VIDEO_MODE == 2\n"
    "  vec3 c = digitalPix();\n"
    "#elif FPV_VIDEO_MODE == 3\n"
    "  vec3 c = sensor();\n"
    "#else\n"
    "  vec3 c = tap(uv);\n"
    "#endif\n"
    "  o = vec4(c, 1.0);\n"
    "#endif\n"
    "}\n";

/* The goggles: the signal scaled into the picture, black around it. */
static const char *fpv_video_gl3__present_fs =
    "in vec2 uv; out vec4 o;\n"
    "uniform sampler2D signal; uniform vec4 rect; uniform vec2 rows;  // rows.x: 1 for an analog signal at its own resolution\n"
    "uniform vec2 texSize;\n"
    "void main() {\n"
    "  vec2 p = (gl_FragCoord.xy - rect.xy) / rect.zw;\n"
    "  if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) { o = vec4(0.0, 0.0, 0.0, 1.0); return; }\n"
    "  // the goggles' scaler. An analog field: smooth, both fields drawn over the same rows (no\n"
    "  // bob: a DVR's OSD holds still; only the camera's picture alternates, by the frame line\n"
    "  // between its two fields)\n"
    "  if (rows.x > 0.0) { o = vec4(texture(signal, p).rgb, 1.0); return; }\n"
    "  // digital: bilinear, but each step between two pixels kept to about a screen pixel\n"
    "  vec2 t = p * texSize - 0.5; vec2 i = floor(t);\n"
    "  vec2 f = clamp((t - i - 0.5) * max(rect.zw / texSize, vec2(1.0)) + 0.5, 0.0, 1.0);\n"
    "  o = vec4(texture(signal, (i + f + 0.5) / texSize).rgb, 1.0);\n"
    "}\n";

#ifndef FPV_VIDEO_GL3_LOG
#include <stdio.h>
#define FPV_VIDEO_GL3_LOG(...) fprintf(stderr, __VA_ARGS__)
#endif

static int fpv_video_gl3__log(unsigned int obj, int is_program, const char *what, const char *name) {
    char log[2048];
    log[0] = 0;
    if (is_program) glGetProgramInfoLog(obj, (int)sizeof log, NULL, log);
    else glGetShaderInfoLog(obj, (int)sizeof log, NULL, log);
    FPV_VIDEO_GL3_LOG("fpv_video_gl3: the %s shader failed to %s: %s\n", name, what,
                      log[0] ? log : "(no log: the GPU driver or the browser's GPU process may have crashed)");
    return 0;
}

/* Builds a program; define is "" or "#define ...\n". 0 on failure, logged. */
static unsigned int fpv_video_gl3__program(const char *define, const char *fs, const char *name) {
    const char *vsrc[2] = {FPV_VIDEO_GL3_VERSION, fpv_video_gl3__vs};
    const char *fsrc[3] = {FPV_VIDEO_GL3_VERSION, define, fs};
    unsigned int v = glCreateShader(GL_VERTEX_SHADER), f = glCreateShader(GL_FRAGMENT_SHADER);
    glShaderSource(v, 2, vsrc, NULL);
    glCompileShader(v);
    glShaderSource(f, 3, fsrc, NULL);
    glCompileShader(f);
    unsigned int p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    int ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        int vok = 0, fok = 0;
        glGetShaderiv(v, GL_COMPILE_STATUS, &vok);
        glGetShaderiv(f, GL_COMPILE_STATUS, &fok);
        if (!vok) fpv_video_gl3__log(v, 0, "compile", "vertex");
        if (!fok) fpv_video_gl3__log(f, 0, "compile", name);
        if (vok && fok) fpv_video_gl3__log(p, 1, "link", name);
        glDeleteProgram(p);
        p = 0;
    }
    glDeleteShader(v);
    glDeleteShader(f);
    return p;
}

static const char *fpv_video_gl3__signal_uniforms[] = {
    "scene", "osd", "lines", "history", "raster", "noise", "res", "osdIn", "picAspect", "sceneAspect",
    "k", "zoom", "sceneTexel", "lumaCycles", "chromaCycles", "subcarrier", "sharpen", "parity", "roll", "seed",
    "activeLines", "totalLines", "ntsc", "interf", "digital", "blocks", "softness", "direct", "osdMap", "upset",
    "osdAspect", "noiseTex", "samples", "osdPhase", NULL};
enum {
    FPV_VU_SCENE, FPV_VU_OSD, FPV_VU_LINES, FPV_VU_HISTORY, FPV_VU_RASTER, FPV_VU_NOISE, FPV_VU_RES,
    FPV_VU_OSDIN, FPV_VU_PICASPECT, FPV_VU_SCENEASPECT, FPV_VU_K, FPV_VU_ZOOM, FPV_VU_SCENETEXEL, FPV_VU_LUMA,
    FPV_VU_CHROMA, FPV_VU_SUBC, FPV_VU_SHARPEN, FPV_VU_PARITY, FPV_VU_ROLL, FPV_VU_SEED, FPV_VU_ACTIVE,
    FPV_VU_TOTAL, FPV_VU_NTSC, FPV_VU_INTERF, FPV_VU_DIGITAL, FPV_VU_BLOCKS, FPV_VU_SOFTNESS, FPV_VU_DIRECT, FPV_VU_OSDMAP,
    FPV_VU_UPSET, FPV_VU_OSDASPECT, FPV_VU_NOISETEX, FPV_VU_SAMPLES, FPV_VU_OSDPHASE
};

static void fpv_video_gl3__texparams(int filter) {
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

/* Returns 0 (and holds nothing) when a shader fails; the reason is logged. */
int fpv_video_gl3_init(fpv_video_gl3 *v) {
    static const char *defines[5] = {"#define FPV_VIDEO_MODE 0\n", "#define FPV_VIDEO_MODE 1\n",
                                     "#define FPV_VIDEO_MODE 2\n", "#define FPV_VIDEO_MODE 3\n",
                                     "#define FPV_VIDEO_MODE 4\n"};
    static const char *names[5] = {"lens", "analog video", "digital video", "camera sensor", "link noise"};
    memset(v, 0, sizeof(*v));
    for (int m = 0; m < 5; m++) {
        v->signal_prog[m] = fpv_video_gl3__program(defines[m], fpv_video_gl3__signal_fs, names[m]);
        if (!v->signal_prog[m]) break;
    }
    if (v->signal_prog[0] && v->signal_prog[1] && v->signal_prog[2] && v->signal_prog[3] && v->signal_prog[4])
        v->present_prog = fpv_video_gl3__program("", fpv_video_gl3__present_fs, "present");
    if (!v->present_prog) {
        fpv_video_gl3_shutdown(v);
        return 0;
    }
    for (int m = 0; m < 5; m++)
        for (int i = 0; fpv_video_gl3__signal_uniforms[i]; i++)
            v->sl[m][i] = glGetUniformLocation(v->signal_prog[m], fpv_video_gl3__signal_uniforms[i]);
    v->pl[0] = glGetUniformLocation(v->present_prog, "signal");
    v->pl[1] = glGetUniformLocation(v->present_prog, "rect");
    v->pl[2] = glGetUniformLocation(v->present_prog, "rows");
    v->pl[3] = glGetUniformLocation(v->present_prog, "texSize");
    glGenVertexArrays(1, &v->vao);
    glGenTextures(1, &v->lines_tex);
    glBindTexture(GL_TEXTURE_2D, v->lines_tex);
    fpv_video_gl3__texparams(GL_NEAREST);
    return 1;
}

/* (Re)creates a render target texture. */
static void fpv_video_gl3__target(unsigned int *fbo, unsigned int *tex, int w, int h, int filter) {
    if (!*tex) glGenTextures(1, tex);
    if (!*fbo) glGenFramebuffers(1, fbo);
    glBindTexture(GL_TEXTURE_2D, *tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    fpv_video_gl3__texparams(filter);
    glBindFramebuffer(GL_FRAMEBUFFER, *fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, *tex, 0);
}

void fpv_video_gl3_draw(fpv_video_gl3 *v, fpv_gl3 *ui, const fpv_frame *f, unsigned int scene_tex, int scene_w,
                        int scene_h, int fb_w, int fb_h, int draw_osd) {
    if (!v->present_prog || fb_w <= 0 || fb_h <= 0 || scene_w <= 0 || scene_h <= 0) return;
    const fpv_video_feed *vf = &f->video_feed;
    /* an older libfpv fills no video_feed: struct_size tells */
    int has_feed = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, chroma_boost);
    int has_upset = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, hue_sweep) + sizeof(float);
    int has_shown = f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, display_aspect) + sizeof(float);
    uint32_t flags = has_feed ? vf->flags : 0u;
    int noise = (flags & FPV_VIDEO_FEED_NOISE) != 0, res = (flags & FPV_VIDEO_FEED_RESOLUTION) != 0;
    int analog = has_feed && vf->system != FPV_VIDEO_DIGITAL;
    int mode = !flags ? 0 : analog ? 1 : 2;
    int osd_in = draw_osd && mode == 1 && (flags & FPV_VIDEO_FEED_OSD_IN_SIGNAL);
    float active = vf->system == FPV_VIDEO_PAL ? 288.0f : 240.0f;
    float total = vf->system == FPV_VIDEO_PAL ? 313.0f : 263.0f;
    int samples = vf->raster_width >= 1 && vf->raster_width <= 4096 ? (int)vf->raster_width : 720;

    /* the picture on the screen: the camera's aspect with black bars, or all of it */
    float rx = 0, ry = 0, rw = (float)fb_w, rh = (float)fb_h;
    float pic_aspect = (float)fb_w / (float)fb_h;
    /* the aspect the goggles (or a DVR) show the signal at, and the OSD chip's grid in it
       at the same proportions whether the picture is or not (resolution off: the screen's) */
    float shown = has_shown && vf->display_aspect > 0.1f ? vf->display_aspect
                  : vf->picture_aspect > 0.1f ? vf->picture_aspect : 4.0f / 3.0f;
    if (res && vf->picture_aspect > 0.1f) {
        /* shown at the goggles' (or DVR's) aspect: the camera's picture stretched, not cropped */
        pic_aspect = vf->picture_aspect;
        if (rw / rh > shown) rw = rh * shown, rx = (fb_w - rw) * 0.5f;
        else rh = rw / shown, ry = (fb_h - rh) * 0.5f;
    }
    /* the signal's raster: an analog field, a digital frame, or the screen's pixels */
    int w = (int)rw, h = (int)rh;
    if (res && mode == 1) w = (int)vf->raster_width * FPV_VIDEO_GL3_UP, h = (int)active * FPV_VIDEO_GL3_UP;
    else if (res && mode == 2) w = (int)vf->raster_width, h = (int)vf->raster_height;
    if (w < 1) w = 1;
    if (h < 1) h = 1;

    /* save state */
    int last_program, last_vao, last_fbo, last_active, last_viewport[4], last_tex[5];
    glGetIntegerv(GL_CURRENT_PROGRAM, &last_program);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &last_vao);
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &last_fbo);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &last_active);
    glGetIntegerv(GL_VIEWPORT, last_viewport);
    for (int i = 0; i < 5; i++) {
        glActiveTexture(GL_TEXTURE0 + i);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &last_tex[i]);
    }
    unsigned char was_blend = glIsEnabled(GL_BLEND), was_cull = glIsEnabled(GL_CULL_FACE);
    unsigned char was_depth = glIsEnabled(GL_DEPTH_TEST), was_scissor = glIsEnabled(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_SCISSOR_TEST);

    int resized = w != v->raster_w || h != v->raster_h;
    if (resized) {
        for (int i = 0; i < 2; i++) fpv_video_gl3__target(&v->fbo[i], &v->tex[i], w, h, GL_LINEAR);
        v->raster_w = w, v->raster_h = h;
        v->have = 0;
    }
    /* a new field (frame), a change of settings, or no effects at all: draw the signal */
    int fresh = !v->have || !flags || vf->field != v->field || flags != v->flags;
    int hold = mode == 2 && noise && vf->frozen && v->have;  /* the goggles hold the last frame */
    if (fresh && !hold) {
        if (osd_in) {
            /* the OSD, worked out again when its grid changes */
            fpv_texture font;
            if (fpv_texture_get(FPV_TEXTURE_OSD_FONT, &font) == FPV_OK && fpv_video_osd_update(&v->osd, f, &font) > 0) {
                if (!v->osd_tex) glGenTextures(1, &v->osd_tex);
                glActiveTexture(GL_TEXTURE0 + 1);
                glBindTexture(GL_TEXTURE_2D, v->osd_tex);
                fpv_video_gl3__texparams(GL_LINEAR);
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, FPV_VIDEO_OSD_W, v->osd.height, 0, GL_RGBA, GL_UNSIGNED_BYTE,
                             v->osd.pixels);
            }
            if (!v->osd_tex) osd_in = 0;
        }
        if (noise && mode == 1) {
            glActiveTexture(GL_TEXTURE0 + 2);
            glBindTexture(GL_TEXTURE_2D, v->lines_tex);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 2, vf->line_count ? (int)vf->line_count : 1, 0, GL_RGBA,
                         GL_UNSIGNED_BYTE, vf->lines);
            /* the link's noise at the signal's own samples and lines, once a field: the field
               reads it a sample at a time, however many pixels its picture has */
            int nw = 2 * samples, nh = (int)total;
            if (nw != v->noise_w || nh != v->noise_h) {
                fpv_video_gl3__target(&v->noise_fbo, &v->noise_tex, nw, nh, GL_LINEAR);
                v->noise_w = nw, v->noise_h = nh;
                glBindTexture(GL_TEXTURE_2D, v->lines_tex);  /* making the target took unit 2 */
            }
            glBindFramebuffer(GL_FRAMEBUFFER, v->noise_fbo);
            glViewport(0, 0, nw, nh);
            glUseProgram(v->signal_prog[4]);
            const int *N = v->sl[4];
            glUniform1i(N[FPV_VU_LINES], 2);
            glUniform2f(N[FPV_VU_RASTER], (float)nw, (float)nh);
            glUniform1f(N[FPV_VU_SAMPLES], (float)samples);
            glUniform1f(N[FPV_VU_SEED], vf->seed);
            glUniform1f(N[FPV_VU_LUMA], vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f);
            glBindVertexArray(v->vao);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        /* the camera's sensor: the scene through the lens into the camera's own pixels (its
           frame lines, 480 or 576 of them, times FPV_VIDEO_GL3_UP each way), each the light over
           its area, as a camera downscales its sensor; the field is read from it with the lens
           already applied */
        int sensor = res && mode == 1;
        float scene_aspect = (float)scene_w / (float)scene_h;
        if (sensor) {
            int sw = w * 4 / 3, sh = 2 * (int)active * FPV_VIDEO_GL3_UP;
            if (sw != v->sensor_w || sh != v->sensor_h) {
                fpv_video_gl3__target(&v->sensor_fbo, &v->sensor_tex, sw, sh, GL_LINEAR);
                v->sensor_w = sw, v->sensor_h = sh;
            }
            glBindFramebuffer(GL_FRAMEBUFFER, v->sensor_fbo);
            glViewport(0, 0, sw, sh);
            glUseProgram(v->signal_prog[3]);
            const int *S = v->sl[3];
            glActiveTexture(GL_TEXTURE0);
            glBindTexture(GL_TEXTURE_2D, scene_tex);
            glUniform1i(S[FPV_VU_SCENE], 0);
            glUniform1f(S[FPV_VU_DIRECT], 0.0f);
            glUniform2f(S[FPV_VU_RASTER], (float)sw, (float)sh);
            glUniform1f(S[FPV_VU_PICASPECT], pic_aspect);
            glUniform1f(S[FPV_VU_SCENEASPECT], scene_aspect);
            glUniform2f(S[FPV_VU_K], f->camera.distortion_k1, f->camera.distortion_k2);
            glUniform1f(S[FPV_VU_ZOOM], f->camera.distortion_zoom > 0 ? f->camera.distortion_zoom : 1.0f);
            glBindVertexArray(v->vao);
            glDrawArrays(GL_TRIANGLES, 0, 3);
        }
        int next = v->have ? 1 - v->cur : v->cur;
        glBindFramebuffer(GL_FRAMEBUFFER, v->fbo[next]);
        glViewport(0, 0, w, h);
        glUseProgram(v->signal_prog[mode]);
        const int *L = v->sl[mode];
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, sensor ? v->sensor_tex : scene_tex);
        glActiveTexture(GL_TEXTURE0 + 1);
        glBindTexture(GL_TEXTURE_2D, osd_in ? v->osd_tex : 0);
        /* the last frame, never the target: with no signal yet, the other
           (blank) one, as sampling the target is a feedback loop */
        glActiveTexture(GL_TEXTURE0 + 3);
        glBindTexture(GL_TEXTURE_2D, v->tex[1 - next]);
        /* the lines again: making a target (the sensor's) binds it to the active unit */
        glActiveTexture(GL_TEXTURE0 + 2);
        glBindTexture(GL_TEXTURE_2D, noise && mode == 1 ? v->lines_tex : 0);
        glActiveTexture(GL_TEXTURE0 + 4);
        glBindTexture(GL_TEXTURE_2D, noise && mode == 1 ? v->noise_tex : 0);
        glUniform1i(L[FPV_VU_SCENE], 0);
        glUniform1i(L[FPV_VU_OSD], 1);
        glUniform1i(L[FPV_VU_LINES], 2);
        glUniform1i(L[FPV_VU_HISTORY], 3);
        glUniform1i(L[FPV_VU_NOISETEX], 4);
        glUniform1f(L[FPV_VU_SAMPLES], (float)samples);
        glUniform2f(L[FPV_VU_RASTER], (float)w, (float)h);
        glUniform1f(L[FPV_VU_NOISE], (float)noise);
        glUniform1f(L[FPV_VU_RES], (float)res);
        glUniform1f(L[FPV_VU_OSDIN], (float)osd_in);
        glUniform1f(L[FPV_VU_DIRECT], (float)sensor);  /* the sensor: the lens is done */
        glUniform1f(L[FPV_VU_PICASPECT], pic_aspect);
        glUniform1f(L[FPV_VU_OSDASPECT], shown);
        glUniform1f(L[FPV_VU_SCENEASPECT], scene_aspect);
        glUniform2f(L[FPV_VU_K], f->camera.distortion_k1, f->camera.distortion_k2);
        glUniform1f(L[FPV_VU_ZOOM], f->camera.distortion_zoom > 0 ? f->camera.distortion_zoom : 1.0f);
        glUniform2f(L[FPV_VU_SCENETEXEL], 1.0f / scene_w, 1.0f / scene_h);
        glUniform1f(L[FPV_VU_LUMA], vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f);
        glUniform1f(L[FPV_VU_CHROMA], vf->chroma_cycles > 1 ? vf->chroma_cycles : 53.0f);
        glUniform1f(L[FPV_VU_SUBC], vf->subcarrier_cycles > 1 ? vf->subcarrier_cycles : 188.5f);
        glUniform1f(L[FPV_VU_SHARPEN], vf->sharpening);
        glUniform1f(L[FPV_VU_PARITY], (float)(vf->field_parity & 1));
        glUniform1f(L[FPV_VU_ROLL], vf->roll);
        glUniform1f(L[FPV_VU_SEED], vf->seed);
        glUniform1f(L[FPV_VU_ACTIVE], active);
        glUniform1f(L[FPV_VU_TOTAL], total);
        glUniform1f(L[FPV_VU_NTSC], vf->system == FPV_VIDEO_NTSC ? 1.0f : 0.0f);
        glUniform4f(L[FPV_VU_INTERF], vf->interference[0], vf->interference[1], vf->interference[2], vf->interference[3]);
        glUniform2f(L[FPV_VU_DIGITAL], vf->raster_width ? (float)vf->raster_width : (float)w,
                    vf->raster_height ? (float)vf->raster_height : (float)h);
        glUniform1f(L[FPV_VU_BLOCKS], vf->block_errors);
        glUniform1f(L[FPV_VU_SOFTNESS], noise ? vf->softness : 0.0f);
        float map[2], phase = 6.2831853f * fpv_video_osd_phase(vf);
        fpv_video_osd_map(f, map);
        glUniform3f(L[FPV_VU_OSDMAP], map[0], map[1], (float)(18 * fpv_video_osd_rows(f)));
        glUniform2f(L[FPV_VU_OSDPHASE], (float)cos(phase), (float)sin(phase));
        if (has_upset && noise)
            glUniform4f(L[FPV_VU_UPSET], vf->chroma_boost, vf->chroma_tint[0], vf->chroma_tint[1], vf->hue_sweep);
        else
            glUniform4f(L[FPV_VU_UPSET], 0.0f, 0.0f, 0.0f, 0.0f);
        glBindVertexArray(v->vao);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        v->cur = next;
        v->have = 1;
        v->field = vf->field;
        v->flags = flags;
    }

    /* the goggles */
    glBindFramebuffer(GL_FRAMEBUFFER, (unsigned)last_fbo);
    glViewport(0, 0, fb_w, fb_h);
    glUseProgram(v->present_prog);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, v->tex[v->cur]);
    glUniform1i(v->pl[0], 0);
    glUniform4f(v->pl[1], rx, ry, rw, rh);
    glUniform2f(v->pl[2], res && mode == 1 ? 1.0f : 0.0f, 0.0f);
    glUniform2f(v->pl[3], (float)w, (float)h);
    glBindVertexArray(v->vao);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    /* the OSD over the picture (digital: the goggles draw it; or effects off) */
    if (draw_osd && ui && !osd_in) {
        fpv_gl3_render(ui, fpv_osd_draw_data(f, (float)fb_w, (float)fb_h, FPV_OSD_STYLE_ANALOG), fb_w, fb_h);
    }

    /* restore state */
    glUseProgram((unsigned)last_program);
    glBindVertexArray((unsigned)last_vao);
    for (int i = 4; i >= 0; i--) {
        glActiveTexture(GL_TEXTURE0 + i);
        glBindTexture(GL_TEXTURE_2D, (unsigned)last_tex[i]);
    }
    glActiveTexture((unsigned)last_active);
    glViewport(last_viewport[0], last_viewport[1], last_viewport[2], last_viewport[3]);
    if (was_blend) glEnable(GL_BLEND); else glDisable(GL_BLEND);
    if (was_cull) glEnable(GL_CULL_FACE); else glDisable(GL_CULL_FACE);
    if (was_depth) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
    if (was_scissor) glEnable(GL_SCISSOR_TEST); else glDisable(GL_SCISSOR_TEST);
}

void fpv_video_gl3_shutdown(fpv_video_gl3 *v) {
    for (int i = 0; i < 2; i++) {
        if (v->tex[i]) glDeleteTextures(1, &v->tex[i]);
        if (v->fbo[i]) glDeleteFramebuffers(1, &v->fbo[i]);
    }
    if (v->sensor_tex) glDeleteTextures(1, &v->sensor_tex);
    if (v->sensor_fbo) glDeleteFramebuffers(1, &v->sensor_fbo);
    if (v->noise_tex) glDeleteTextures(1, &v->noise_tex);
    if (v->noise_fbo) glDeleteFramebuffers(1, &v->noise_fbo);
    if (v->osd_tex) glDeleteTextures(1, &v->osd_tex);
    fpv_video_osd_free(&v->osd);
    if (v->lines_tex) glDeleteTextures(1, &v->lines_tex);
    if (v->vao) glDeleteVertexArrays(1, &v->vao);
    for (int m = 0; m < 5; m++)
        if (v->signal_prog[m]) glDeleteProgram(v->signal_prog[m]);
    if (v->present_prog) glDeleteProgram(v->present_prog);
    memset(v, 0, sizeof(*v));
}
#endif
