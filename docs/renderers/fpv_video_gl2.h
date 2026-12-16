/*
 * fpv_video_gl2.h - fpv_video_gl3.h for older renderers: the same goggles
 * (the fisheye lens, and when the player turns them on in F8 > Camera the
 * video feed's analog noise, digital breakup and the camera's resolution and
 * aspect from frame.video_feed) with OpenGL 2.1, OpenGL ES 2.0 or WebGL 1/2
 * (define FPV_VIDEO_GL2_GLES for the two ES flavours). For games whose own
 * renderer runs on a GL 2 context (a legacy macOS context can't be 3.x):
 * no VAOs, no texelFetch, no gl_VertexID, GLSL 1.20 / GLSL ES 1.00. The
 * shaders are fpv_video_gl3.h's, only translated: keep the two in step.
 * Needs framebuffer objects (core in GLES 2, ARB_framebuffer_object on GL 2.1:
 * every GL 2.1 driver of the last fifteen years). Single header:
 *
 *   #include <your GL headers or loader>
 *   #define FPV_VIDEO_GL2_IMPLEMENTATION
 *   #include "fpv_video_gl2.h"
 *
 *   fpv_video_gl2 v; fpv_video_gl2_init(&v);           // once, GL context current
 *   every frame: render the scene from frame.camera (vertical FOV
 *   frame.camera.fov_y_degrees) into a texture (or copy the back buffer
 *   into one), then
 *   fpv_video_gl2_draw(&v, &frame, scene_tex, scene_w, scene_h, fb_w, fb_h, draw_osd, user);
 *   fpv_video_gl2_shutdown(&v);
 *
 * There is no OSD renderer here: draw_osd(user, data, w, h) draws libfpv
 * draw data (fpv_osd_draw_data) over a w x h target that is bound and has
 * its viewport set, alpha-blended, as the host already does for the OSD and
 * the overlay. It draws the OSD over the picture (digital, or the effects
 * off); an analog OSD that goes into the signal (FPV_VIDEO_FEED_OSD_IN_SIGNAL)
 * is built here from frame.osd and libfpv's font (fpv_texture_get), pixel
 * for pixel like the OSD chip. NULL draws no OSD. Draws into the framebuffer bound when
 * called, over all of it. Saves and restores the GL state it changes,
 * vertex attribute 0 included. How it works: docs/INTEGRATION.md#the-video-feed.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_VIDEO_GL2_H
#define FPV_VIDEO_GL2_H

#include "libfpv.h"

typedef void (*fpv_video_gl2_osd_fn)(void *user, const fpv_draw_data *data, int width, int height);

typedef struct fpv_video_gl2 {
    unsigned int signal_prog[5];  /* per mode: lens only, analog, digital; the camera's sensor, the link's noise */
    unsigned int present_prog, vbo;
    unsigned int fbo[2], tex[2];  /* the signal, ping-pong: [cur] is the latest */
    int cur, raster_w, raster_h;
    unsigned int sensor_fbo, sensor_tex;  /* the camera's sensor, analog with the resolution effect */
    int sensor_w, sensor_h;
    unsigned int noise_fbo, noise_tex;  /* the link's noise at the signal's samples, analog with noise */
    int noise_w, noise_h;
    unsigned int osd_tex;         /* the OSD chip's picture, analog */
    int osd_lines;
    unsigned char osd_grid[FPV_OSD_ROWS * FPV_OSD_COLS];
    unsigned char *osd_pixels;
    unsigned int lines_tex;
    uint32_t field, flags;
    int have;                     /* a signal was drawn */
    int sl[5][40], pl[8];         /* uniform locations */
} fpv_video_gl2;

int fpv_video_gl2_init(fpv_video_gl2 *v);
void fpv_video_gl2_draw(fpv_video_gl2 *v, const fpv_frame *frame, unsigned int scene_tex, int scene_w, int scene_h,
                        int fb_w, int fb_h, fpv_video_gl2_osd_fn draw_osd, void *user);
void fpv_video_gl2_shutdown(fpv_video_gl2 *v);

#endif

#ifdef FPV_VIDEO_GL2_IMPLEMENTATION
/* Analog with the resolution effect: the signal is drawn at this many pixels a sample
   and a field line each way (1440 x 480 for NTSC's 720 x 240 field), and the camera's
   sensor at as many times its pixels, so the picture isn't blocky. The OSD chip and the
   noise stay at the signal's own samples and lines, each a block of that many pixels
   each way: the signal's own pixels, scaled up. */
#ifndef FPV_VIDEO_GL2_UP
#define FPV_VIDEO_GL2_UP 2
#endif
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef GL_FRAMEBUFFER_BINDING
#define GL_FRAMEBUFFER_BINDING 0x8CA6
#endif

#ifdef FPV_VIDEO_GL2_GLES
/* the hash needs highp; GLES 2 drivers without it in fragment shaders get mediump */
#define FPV_VIDEO_GL2_VERSION                                                                                   \
    "#version 100\n#ifdef GL_FRAGMENT_PRECISION_HIGH\nprecision highp float;\n#else\nprecision mediump float;\n" \
    "#endif\n"
#else
#define FPV_VIDEO_GL2_VERSION "#version 120\n"
#endif

static const char *fpv_video_gl2__vs =
    "attribute vec2 pos; varying vec2 uv;\n"
    "void main() { uv = pos * 0.5 + 0.5; gl_Position = vec4(pos, 0.0, 1.0); }\n";

/* The signal: one pixel of the feed's raster per fragment. Built once per
 * mode (FPV_VIDEO_MODE 0 lens only, 1 analog, 2 digital; 3 is the camera's
 * sensor, drawn before an analog field with the resolution effect; 4 the link's noise,
 * drawn before an analog field with the noise, at the signal's own samples) rather than as one
 * program that branches on it: as one, it is too big for Direct3D's shader
 * compiler, which ANGLE (Chrome and Edge on Windows) runs it through, and
 * the browser's GPU process dies of a stack overflow compiling it. */
static const char *fpv_video_gl2__signal_fs =
    "varying vec2 uv;\n"
    "uniform sampler2D scene, osd, lines, history;\n"
    "uniform float lineCount;    // rows of the lines texture\n"
    "uniform vec2 raster;        // pixels of this target\n"
    "uniform float noise, res, osdIn;\n"
    "uniform float picAspect, sceneAspect;\n"
    "uniform vec2 k; uniform float zoom; uniform vec2 sceneTexel;\n"
    "uniform float direct;       // scene is the camera sensor's picture: no lens, edges clamped\n"
    "uniform float lumaCycles, chromaCycles, subcarrier, sharpen;\n"
    "uniform float parity, roll, seed, activeLines, totalLines, ntsc;\n"
    "uniform vec4 interf;\n"
    "uniform vec2 digital; uniform float blocks, softness;\n"
    "uniform float osdLines, osdAspect; uniform vec4 upset;  // upset: chroma boost, tint I, Q, hue sweep (turns)\n"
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
    "vec3 tap(vec2 p) { if (direct > 0.5) return texture2D(scene, p).rgb;\n"
    "  vec2 s = sceneUv(p);\n"
    "  return (s.x < 0.0 || s.x > 1.0 || s.y < 0.0 || s.y > 1.0) ? vec3(0.0) : texture2D(scene, s).rgb; }\n"
    "// The OSD chip's picture (360 font pixels by osdLines, premultiplied, nearest): the\n"
    "// chip's own grid, a font pixel two samples wide and one field line tall (S, measured\n"
    "// on a Cobra X DVR: 24 x 36 pixel cells in its 720 x 480 frame), column 0 nine samples\n"
    "// into the line (column 29 is cut at the right edge) and NTSC's 13 rows starting two field\n"
    "// lines above the picture; PAL's 16 rows fill its 288 lines. NTSC with all 16 rows (288\n"
    "// lines in 240) is scaled to fit 0.95 of the picture around its centre. Looked up at the field's\n"
    "// own frame line (interlaced, as the chip writes it) between the four nearest font\n"
    "// pixels, each step kept to about a sample or a line, so every glyph row stays and the\n"
    "// edges crisp. x 0..1 across the line, line from the top. Over a picture of another\n"
    "// aspect (resolution off) the grid keeps the aspect the goggles show the signal at\n"
    "// (osdAspect: 4:3, or 3:2 for a 4:3 camera on a 720 x 480 DVR), as with it on.\n"
    "vec4 osdTexel(float i, float ln) {\n"
    "  return (i < 0.0 || i >= 360.0 || ln < 0.0 || ln >= osdLines) ? vec4(0.0) : texture2D(osd, vec2((i + 0.5) / 360.0, (ln + 0.5) / osdLines));\n"
    "}\n"
    "vec4 osdChip(float x, float line) {\n"
    "  if (res < 0.5) x = (x - 0.5) * picAspect / osdAspect + 0.5;\n"
    "  if (osdIn < 0.5) return vec4(0.0);\n"
    "  // the grid's scale across and down, column 0 (samples) and row 0 (frame lines)\n"
    "  vec2 S = vec2(1.0, 1.0); float left = 9.0, top = activeLines < 288.0 ? -4.0 : activeLines - osdLines;\n"
    "  if (osdLines > activeLines) {\n"
    "    S = vec2(0.95, 0.95 * activeLines / osdLines); left = 360.0 * (1.0 - S.x); top = activeLines - osdLines * S.y;\n"
    "  }\n"
    "  float gx = (x * 720.0 - left) / (2.0 * S.x) - 0.5;\n"
    "  float gy = (2.0 * line + parity + 0.5 - top) / (2.0 * S.y) - 0.5;\n"
    "  float ix = floor(gx), iy = floor(gy);\n"
    "  vec2 f = clamp((vec2(gx - ix, gy - iy) - 0.5) * (2.0 * S) + 0.5, 0.0, 1.0);\n"
    "  return mix(mix(osdTexel(ix, iy), osdTexel(ix + 1.0, iy), f.x),\n"
    "             mix(osdTexel(ix, iy + 1.0), osdTexel(ix + 1.0, iy + 1.0), f.x), f.y);\n"
    "}\n"
    "vec4 osdTap(vec2 p) { return osdChip(p.x, floor((1.0 - p.y) * activeLines)); }\n"
    "const mat3 toYiq = mat3(0.299, 0.596, 0.211, 0.587, -0.274, -0.523, 0.114, -0.322, 0.312);\n"
    "const mat3 toRgb = mat3(1.0, 1.0, 1.0, 0.956, -0.272, -1.106, 0.621, -0.647, 1.703);\n"
    "#if FPV_VIDEO_MODE == 1\n"
    "vec3 analog() {\n"
    "  vec2 px = floor(uv * raster);\n"
    "  // With the resolution effect the raster has up x up pixels a signal sample and field\n"
    "  // line: the camera's picture is drawn at its pixels, the signal's own parts (the OSD\n"
    "  // chip, the noise, the tears) at the signal's samples and lines, a block of pixels each.\n"
    "  float up = res > 0.5 ? floor(raster.y / activeLines + 0.5) : 1.0;\n"
    "  float fromTop = raster.y - 1.0 - px.y;\n"
    "  // the field line this pixel shows (from the top), its row in that line, and, when the\n"
    "  // picture rolls, the transmitted line it carries\n"
    "  float lineF = res > 0.5 ? floor(fromTop / up) : (1.0 - uv.y) * activeLines;\n"
    "  float sub = res > 0.5 ? fromTop - lineF * up : 0.0;\n"
    "  float rolled = mod(lineF + roll * totalLines, totalLines);\n"
    "  float line = floor(rolled);\n"
    "  vec4 t0 = vec4(0.0, 0.0, 1.0, 1.0), t1 = vec4(0.5, 0.5, 0.5, 0.5);\n"
    "  if (noise > 0.5) { float lv = (line + 0.5) / lineCount; t0 = texture2D(lines, vec2(0.25, lv)); t1 = texture2D(lines, vec2(0.75, lv)); }\n"
    "  float shift = noise > 0.5 ? (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25 : 0.0;\n"
    "  bool blank = rolled >= activeLines;  // the vertical blanking: a black bar\n"
    "  // where the line sits in the camera's picture: interlaced, a field carries every other line\n"
    "  // (with the resolution effect, the camera's field integration: a field line is the sum of\n"
    "  // two of the sensor's frame lines, 2 line + parity and the next; the line's rows read\n"
    "  // across them, so the picture keeps the frame's detail and the field's timing)\n"
    "  float yTop = res > 0.5 ? (2.0 * line + parity + 2.0 * (sub + 0.5) / up) / (2.0 * activeLines) : rolled / activeLines;\n"
    "  // x: the picture's own pixel; xn: the signal's sample, for the OSD chip and the noise\n"
    "  float x = (res > 0.5 ? (px.x + 0.5) / raster.x : uv.x) + shift;\n"
    "  float xn = (res > 0.5 ? (floor(px.x / up) + 0.5) * up / raster.x : uv.x) + shift;\n"
    "  // a line torn past its end shows the black porch, then the next line's start\n"
    "  float wrap = xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);\n"
    "  x += wrap; xn += wrap;\n"
    "  bool porch = wrap != 0.0 && (xn < 0.0 || xn > 1.0);\n"
    "  vec2 p = vec2(x, 1.0 - yTop);\n"
    "  vec3 yiq;\n"
    "  float ph = 2.0 * PI * (x * subcarrier + 0.5 * line + 0.5 * parity);\n"
    "  vec2 carrier = vec2(cos(ph), sin(ph));\n"
    "  if (res > 0.5) {\n"
    "    // the camera and the link: luma limited to lumaCycles (about -6 dB there), colour\n"
    "    // to chromaCycles, colour a little late\n"
    "    float sl = 0.25 / lumaCycles, sc = 0.35 / chromaCycles;\n"
    "    float Y = 0.0, Yring = 0.0, wsum = 0.0; vec3 wide = vec3(0.0); float wcs = 0.0;\n"
    "    for (int i = -3; i <= 3; i++) {\n"
    "      float fi = float(i); float w = exp(-0.5 * (fi * 0.75) * (fi * 0.75));\n"
    "      vec2 q = p + vec2(fi * 0.75 * sl, 0.0);\n"
    "      float y = dot(tap(q), vec3(0.299, 0.587, 0.114));\n"
    "      Y += w * y; wsum += w; if (abs(fi) >= 2.0) Yring += y * 0.25;\n"
    "      wide += w * tap(p + vec2(fi * 0.75 * sc + 0.3 * sc, 0.0)); wcs += w;\n"
    "    }\n"
    "    Y /= wsum; wide /= wcs;\n"
    "    // the camera's edge enhancement, mild (faint halos), and the lens's and sensor's\n"
    "    // soft bleed a few samples wide around bright edges (measured on a Cobra X DVR)\n"
    "    Y += 0.6 * sharpen * (Y - Yring);\n"
    "    Y = mix(Y, dot(wide, vec3(0.299, 0.587, 0.114)), 0.2);\n"
    "    yiq = vec3(Y, (toYiq * wide).yz);\n"
    "    // composite: fine detail near the subcarrier decodes as colour (rainbows)\n"
    "    float hp = 0.5 / subcarrier;\n"
    "    float yc = dot(tap(p), vec3(0.299, 0.587, 0.114));\n"
    "    float yhf = yc - 0.5 * (dot(tap(p + vec2(hp, 0.0)), vec3(0.299, 0.587, 0.114)) +\n"
    "                            dot(tap(p - vec2(hp, 0.0)), vec3(0.299, 0.587, 0.114)));\n"
    "    yiq.yz += 0.45 * yhf * carrier;\n"
    "  } else {\n"
    "    yiq = toYiq * tap(p);\n"
    "  }\n"
    "  // The OSD chip switches the video to its black or white level after the camera: sharp\n"
    "  // pixels, a little softened by the link, its colour gone, and faint colour dots where\n"
    "  // its steps ring in the decoder's colour filter.\n"
    "  float osdA = 0.0;\n"
    "  if (osdIn > 0.5 && !blank) {\n"
    "    float s1 = 1.0 / 720.0;\n"
    "    vec4 oc = osdChip(xn, line), ol = osdChip(xn - s1, line), orr = osdChip(xn + s1, line);\n"
    "    vec4 ol2 = osdChip(xn - 2.0 * s1, line), or2 = osdChip(xn + 2.0 * s1, line);\n"
    "    float a = 0.7 * oc.a + 0.15 * (ol.a + orr.a);\n"
    "    float oy = 1.1 * (0.7 * oc.r + 0.15 * (ol.r + orr.r));  // the chip's white sits over the picture's peak\n"
    "    float y0 = yiq.x;\n"
    "    yiq.x = yiq.x * (1.0 - a) + oy;\n"
    "    yiq.yz *= 1.0 - a;\n"
    "    osdA = a;\n"
    "    // NTSC cross-colour: the decoder's notch can't tell the OSD's one-pixel strokes (near\n"
    "    // the subcarrier's period) from colour, and demodulates them into a solid hue over a\n"
    "    // glyph, set by where its strokes sit against the subcarrier; the subcarrier turns half\n"
    "    // a cycle a field, so the next field shows the complementary hue (a green 4, a magenta\n"
    "    // mA). Wide strokes stay white.\n"
    "    vec2 cx = vec2(0.0); float cw = 1.0;\n"
    "    if (oc.a + ol.a + orr.a + ol2.a + or2.a > 0.0) { cw = 0.0; for (int k = -4; k <= 4; k++) {\n"
    "      float fk = float(k), xs = xn + fk * s1;\n"
    "      vec4 o = osdChip(xs, line);\n"
    "      float w = exp(-0.08 * fk * fk), phk = 2.0 * PI * (xs * subcarrier + 0.5 * parity);\n"
    "      cx += w * (o.r + (1.0 - o.a) * y0) * vec2(cos(phk), sin(phk)); cw += w;\n"
    "    } }\n"
    "    yiq.yz += 0.35 * cx / cw;\n"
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
    "    vec4 nA = texture2D(noiseTex, vec2((si + 0.5) / (2.0 * samples), (line + 0.5) / totalLines));\n"
    "    vec4 nB = texture2D(noiseTex, vec2((si + samples + 0.5) / (2.0 * samples), (line + 0.5) / totalLines));\n"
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
    "    yiq.x += grain * g;\n"
    "    // FM noise is strongest high up the spectrum, where the colour lives: saturated\n"
    "    // colour speckle while the burst holds; the colour killer leaves grey snow\n"
    "    yiq.yz += grain * 1.0 * gcol * chroma;\n"
    "    // over the OSD's white strokes the noise turns the colour much harder (thin bright\n"
    "    // strokes put their energy where the colour lives): glyphs come out tinted in patches\n"
    "    if (osdA > 0.0) {\n"
    "      float wc = xn * 90.0; float wi = floor(wc), wf = wc - wi; vec3 wd = vec3(0.0, floor(line * 0.25), seed);\n"
    "      vec2 wash = mix(vec2(gn(wd + vec3(wi, 23.0, 0.0)), gn(wd + vec3(wi, 41.0, 0.0))),\n"
    "                      vec2(gn(wd + vec3(wi + 1.0, 23.0, 0.0)), gn(wd + vec3(wi + 1.0, 41.0, 0.0))), wf);\n"
    "      yiq.yz += osdA * clamp(yiq.x, 0.0, 1.0) * (grain * 3.0 * wash + grain * 2.0 * gcol) * chroma;\n"
    "    }\n"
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
    "        c = texture2D(history, p + mv).rgb;\n"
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
    "// one point a pixel, edges would snap to whole lines (hard stair steps, crawling).\n"
    "vec3 sensor() {\n"
    "  vec3 c = vec3(0.0);\n"
    "  for (int j = 0; j < 4; j++)\n"
    "    for (int i = 0; i < 4; i++) c += tap(clamp(uv + (vec2(float(i), float(j)) - 1.5) * 0.25 / raster, 0.0, 1.0));\n"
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
    "  vec4 t1 = texture2D(lines, vec2(0.75, (line + 0.5) / lineCount));\n"
    "  float shift = (floor(t1.r * 255.0 + 0.5) * 256.0 + floor(t1.g * 255.0 + 0.5)) / 65535.0 * 0.5 - 0.25;\n"
    "  float xn = (i + 0.5) / samples + shift;\n"
    "  xn += xn > 1.0 ? -1.035 : (xn < 0.0 ? 1.035 : 0.0);\n"
    "  vec3 sd = vec3(0.0, line, seed);\n"
    "  if (px.x < samples) {\n"
    "    // grain: the link's bandwidth stretches it along the line\n"
    "    float gc = xn * lumaCycles * 2.0; float gi = floor(gc), gf = gc - gi;\n"
    "    float g = mix(gn(sd + vec3(gi, 0.0, 0.0)), gn(sd + vec3(gi + 1.0, 0.0, 0.0)), gf);\n"
    "    float cc = xn * 360.0; float ci = floor(cc), cf = cc - ci;\n"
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
    "  gl_FragColor = noisePix();\n"
    "#else\n"
    "#if FPV_VIDEO_MODE == 1\n"
    "  vec3 c = analog();\n"
    "#elif FPV_VIDEO_MODE == 2\n"
    "  vec3 c = digitalPix();\n"
    "#elif FPV_VIDEO_MODE == 3\n"
    "  vec3 c = sensor();\n"
    "#else\n"
    "  vec3 c = tap(uv);\n"
    "  if (osdIn > 0.5) { vec4 od = osdTap(uv); c = c * (1.0 - od.a) + od.rgb; }\n"
    "#endif\n"
    "  gl_FragColor = vec4(c, 1.0);\n"
    "#endif\n"
    "}\n";

/* The goggles: the signal scaled into the picture, black around it. */
static const char *fpv_video_gl2__present_fs =
    "varying vec2 uv;\n"
    "uniform sampler2D signal; uniform vec4 rect; uniform vec2 rows;  // rows: field lines, parity (0 = progressive)\n"
    "uniform vec2 texSize;\n"
    "void main() {\n"
    "  vec2 p = (gl_FragCoord.xy - rect.xy) / rect.zw;\n"
    "  if (p.x < 0.0 || p.x > 1.0 || p.y < 0.0 || p.y > 1.0) { gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0); return; }\n"
    "  if (rows.x > 0.0) {\n"
    "    // bob: a field's lines sit half a line lower when it carries the odd lines\n"
    "    float fromTop = (1.0 - p.y) * rows.x - 0.5 * rows.y;\n"
    "    p.y = 1.0 - fromTop / rows.x;\n"
    "  }\n"
    "  // the goggles' scaler: bilinear, but each step between two samples kept to about a\n"
    "  // screen pixel, so the OSD's pixels stay crisp; the camera's picture is soft already\n"
    "  vec2 t = p * texSize - 0.5; vec2 i = floor(t);\n"
    "  vec2 f = clamp((t - i - 0.5) * max(rect.zw / texSize, vec2(1.0)) + 0.5, 0.0, 1.0);\n"
    "  gl_FragColor = vec4(texture2D(signal, (i + f + 0.5) / texSize).rgb, 1.0);\n"
    "}\n";

/* define is "" or "#define ...\n"; name says which shader in the log */
static unsigned int fpv_video_gl2__shader(unsigned int type, const char *define, const char *src, const char *name) {
    const char *parts[3] = {FPV_VIDEO_GL2_VERSION, define, src};
    unsigned int s = glCreateShader(type);
    glShaderSource(s, 3, parts, NULL);
    glCompileShader(s);
    int ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        log[0] = 0;
        glGetShaderInfoLog(s, sizeof(log), NULL, log);
        fprintf(stderr, "fpv_video_gl2: the %s shader failed to compile: %s\n", name,
                log[0] ? log : "(no log: the GPU driver or the browser's GPU process may have crashed)");
    }
    return s;
}

/* 0 on failure, logged */
static unsigned int fpv_video_gl2__program(const char *define, const char *fs, const char *name) {
    unsigned int v = fpv_video_gl2__shader(GL_VERTEX_SHADER, "", fpv_video_gl2__vs, "vertex");
    unsigned int f = fpv_video_gl2__shader(GL_FRAGMENT_SHADER, define, fs, name);
    unsigned int p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glBindAttribLocation(p, 0, "pos");
    glLinkProgram(p);
    glDeleteShader(v);
    glDeleteShader(f);
    int ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) {
        char log[1024];
        log[0] = 0;
        glGetProgramInfoLog(p, sizeof(log), NULL, log);
        fprintf(stderr, "fpv_video_gl2: the %s shader failed to link: %s\n", name,
                log[0] ? log : "(no log: the GPU driver or the browser's GPU process may have crashed)");
        glDeleteProgram(p);
        return 0;
    }
    return p;
}

static const char *fpv_video_gl2__signal_uniforms[] = {
    "scene", "osd", "lines", "history", "raster", "noise", "res", "osdIn", "picAspect", "sceneAspect",
    "k", "zoom", "sceneTexel", "lumaCycles", "chromaCycles", "subcarrier", "sharpen", "parity", "roll", "seed",
    "activeLines", "totalLines", "ntsc", "interf", "digital", "blocks", "softness", "direct", "lineCount", "osdLines", "upset",
    "osdAspect", "noiseTex", "samples", NULL};
enum {
    FPV_V2_SCENE, FPV_V2_OSD, FPV_V2_LINES, FPV_V2_HISTORY, FPV_V2_RASTER, FPV_V2_NOISE, FPV_V2_RES,
    FPV_V2_OSDIN, FPV_V2_PICASPECT, FPV_V2_SCENEASPECT, FPV_V2_K, FPV_V2_ZOOM, FPV_V2_SCENETEXEL, FPV_V2_LUMA,
    FPV_V2_CHROMA, FPV_V2_SUBC, FPV_V2_SHARPEN, FPV_V2_PARITY, FPV_V2_ROLL, FPV_V2_SEED, FPV_V2_ACTIVE,
    FPV_V2_TOTAL, FPV_V2_NTSC, FPV_V2_INTERF, FPV_V2_DIGITAL, FPV_V2_BLOCKS, FPV_V2_SOFTNESS, FPV_V2_DIRECT, FPV_V2_LINECOUNT,
    FPV_V2_OSDLINES, FPV_V2_UPSET, FPV_V2_OSDASPECT, FPV_V2_NOISETEX, FPV_V2_SAMPLES
};

static void fpv_video_gl2__texparams(int filter) {
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, filter);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}

/* Returns 0 (and holds nothing) when a shader fails; the reason is logged. */
int fpv_video_gl2_init(fpv_video_gl2 *v) {
    static const char *defines[5] = {"#define FPV_VIDEO_MODE 0\n", "#define FPV_VIDEO_MODE 1\n",
                                     "#define FPV_VIDEO_MODE 2\n", "#define FPV_VIDEO_MODE 3\n",
                                     "#define FPV_VIDEO_MODE 4\n"};
    static const char *names[5] = {"lens", "analog video", "digital video", "camera sensor", "link noise"};
    memset(v, 0, sizeof(*v));
    for (int m = 0; m < 5; m++) {
        v->signal_prog[m] = fpv_video_gl2__program(defines[m], fpv_video_gl2__signal_fs, names[m]);
        if (!v->signal_prog[m]) break;
    }
    if (v->signal_prog[0] && v->signal_prog[1] && v->signal_prog[2] && v->signal_prog[3] && v->signal_prog[4])
        v->present_prog = fpv_video_gl2__program("", fpv_video_gl2__present_fs, "present");
    if (!v->present_prog) {
        fpv_video_gl2_shutdown(v);
        return 0;
    }
    for (int m = 0; m < 5; m++)
        for (int i = 0; fpv_video_gl2__signal_uniforms[i]; i++)
            v->sl[m][i] = glGetUniformLocation(v->signal_prog[m], fpv_video_gl2__signal_uniforms[i]);
    v->pl[0] = glGetUniformLocation(v->present_prog, "signal");
    v->pl[1] = glGetUniformLocation(v->present_prog, "rect");
    v->pl[2] = glGetUniformLocation(v->present_prog, "rows");
    v->pl[3] = glGetUniformLocation(v->present_prog, "texSize");
    /* one triangle over the whole target */
    static const float tri[6] = {-1.0f, -1.0f, 3.0f, -1.0f, -1.0f, 3.0f};
    int last_buf;
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &last_buf);
    glGenBuffers(1, &v->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, v->vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(tri), tri, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, (unsigned)last_buf);
    int last_tex;
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &last_tex);
    glGenTextures(1, &v->lines_tex);
    glBindTexture(GL_TEXTURE_2D, v->lines_tex);
    fpv_video_gl2__texparams(GL_NEAREST);
    glBindTexture(GL_TEXTURE_2D, (unsigned)last_tex);
    return 1;
}

/* The OSD chip's picture (MAX7456 / AT7456E): it writes Betaflight's grid
 * of 12 x 18 font pixels straight into the video, a font pixel two of the
 * decoder's 720 samples wide and one field line tall, so 360 x (rows x 18)
 * here (black, white or clear). NTSC's 240 field lines show 13 rows when
 * Betaflight's video system is NTSC (234 lines, Betaflight keeps its
 * elements within them), else all 16 (scaled to fit); PAL's 288 all 16. */
static int fpv_video_gl2__osd_rows(const fpv_frame *f, int active_lines) {
    /* a libfpv older than osd_rows: 13 on NTSC */
    if (f->struct_size >= offsetof(fpv_frame, video_feed) + offsetof(fpv_video_feed, osd_rows) + sizeof(uint32_t) &&
        f->video_feed.osd_rows)
        return f->video_feed.osd_rows < FPV_OSD_ROWS ? 13 : FPV_OSD_ROWS;
    return active_lines >= 288 ? FPV_OSD_ROWS : 13;
}
static void fpv_video_gl2__osd_chip(const unsigned char *grid, const fpv_texture *font, int rows,
                                    unsigned char *out) {
    const int per = 18, skip = 0;
    memset(out, 0, (size_t)360 * rows * per * 4);
    for (int r = 0; r < rows; r++)
        for (int c = 0; c < FPV_OSD_COLS; c++) {
            unsigned g = grid[r * FPV_OSD_COLS + c];
            if (g == 0 || g == ' ') continue;
            for (int y = 0; y < per; y++) {
                const unsigned char *src = font->rgba + (((size_t)(g / 16) * 18 + y + skip) * font->width + (g % 16) * 12) * 4;
                memcpy(out + ((size_t)(r * per + y) * 360 + c * 12) * 4, src, 12 * 4);
            }
        }
}

/* (Re)creates a render target texture (GL_RGBA: GLES 2 has no sized formats). */
static void fpv_video_gl2__target(unsigned int *fbo, unsigned int *tex, int w, int h, int filter) {
    if (!*tex) glGenTextures(1, tex);
    if (!*fbo) glGenFramebuffers(1, fbo);
    glBindTexture(GL_TEXTURE_2D, *tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, NULL);
    fpv_video_gl2__texparams(filter);
    glBindFramebuffer(GL_FRAMEBUFFER, *fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, *tex, 0);
}

/* the full-screen triangle on attribute 0, alone */
#define FPV_VIDEO_GL2_ATTRIBS 8
static void fpv_video_gl2__triangle(fpv_video_gl2 *v) {
    glBindBuffer(GL_ARRAY_BUFFER, v->vbo);
    for (int i = 1; i < FPV_VIDEO_GL2_ATTRIBS; i++) glDisableVertexAttribArray(i);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, (void *)0);
    glDrawArrays(GL_TRIANGLES, 0, 3);
}

void fpv_video_gl2_draw(fpv_video_gl2 *v, const fpv_frame *f, unsigned int scene_tex, int scene_w, int scene_h,
                        int fb_w, int fb_h, fpv_video_gl2_osd_fn draw_osd, void *user) {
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
    if (res && mode == 1) w = (int)vf->raster_width * FPV_VIDEO_GL2_UP, h = (int)active * FPV_VIDEO_GL2_UP;
    else if (res && mode == 2) w = (int)vf->raster_width, h = (int)vf->raster_height;
    if (w < 1) w = 1;
    if (h < 1) h = 1;

    /* save state */
    int last_program, last_fbo, last_active, last_viewport[4], last_tex[5], last_buf, last_unpack;
    int attr_on[FPV_VIDEO_GL2_ATTRIBS], a0_size, a0_type, a0_norm, a0_stride, a0_buf;
    void *a0_ptr = NULL;
    glGetIntegerv(GL_CURRENT_PROGRAM, &last_program);
    glGetIntegerv(GL_FRAMEBUFFER_BINDING, &last_fbo);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &last_active);
    glGetIntegerv(GL_VIEWPORT, last_viewport);
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &last_buf);
    glGetIntegerv(GL_UNPACK_ALIGNMENT, &last_unpack);
    for (int i = 0; i < 5; i++) {
        glActiveTexture(GL_TEXTURE0 + i);
        glGetIntegerv(GL_TEXTURE_BINDING_2D, &last_tex[i]);
    }
    for (int i = 0; i < FPV_VIDEO_GL2_ATTRIBS; i++) glGetVertexAttribiv(i, GL_VERTEX_ATTRIB_ARRAY_ENABLED, &attr_on[i]);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_SIZE, &a0_size);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_TYPE, &a0_type);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_NORMALIZED, &a0_norm);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_STRIDE, &a0_stride);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_BUFFER_BINDING, &a0_buf);
    glGetVertexAttribPointerv(0, GL_VERTEX_ATTRIB_ARRAY_POINTER, &a0_ptr);
    unsigned char was_blend = glIsEnabled(GL_BLEND), was_cull = glIsEnabled(GL_CULL_FACE);
    unsigned char was_depth = glIsEnabled(GL_DEPTH_TEST), was_scissor = glIsEnabled(GL_SCISSOR_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_SCISSOR_TEST);

    int resized = w != v->raster_w || h != v->raster_h;
    if (resized) {
        for (int i = 0; i < 2; i++) fpv_video_gl2__target(&v->fbo[i], &v->tex[i], w, h, GL_LINEAR);
        v->raster_w = w, v->raster_h = h;
        v->have = 0;
    }
    /* a new field (frame), a change of settings, or no effects at all: draw the signal */
    int fresh = !v->have || !flags || vf->field != v->field || flags != v->flags;
    int hold = mode == 2 && noise && vf->frozen && v->have;  /* the goggles hold the last frame */
    if (fresh && !hold) {
        if (osd_in) {
            /* the OSD chip's picture, rebuilt when the grid changes; the host's
               OSD renderer draws only the OSD over the picture */
            int rows = fpv_video_gl2__osd_rows(f, (int)active), lines = rows * 18;
            fpv_texture font;
            if (!v->osd_pixels) v->osd_pixels = (unsigned char *)malloc((size_t)360 * 288 * 4);
            if (v->osd_pixels && (!v->osd_tex || v->osd_lines != lines || memcmp(v->osd_grid, f->osd, sizeof v->osd_grid)) &&
                fpv_texture_get(FPV_TEXTURE_OSD_FONT, &font) == FPV_OK && font.rgba) {
                fpv_video_gl2__osd_chip(f->osd, &font, rows, v->osd_pixels);
                if (!v->osd_tex) glGenTextures(1, &v->osd_tex);
                glActiveTexture(GL_TEXTURE0 + 1);
                glBindTexture(GL_TEXTURE_2D, v->osd_tex);
                fpv_video_gl2__texparams(GL_NEAREST);
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 360, lines, 0, GL_RGBA, GL_UNSIGNED_BYTE, v->osd_pixels);
                memcpy(v->osd_grid, f->osd, sizeof v->osd_grid);
                v->osd_lines = lines;
            }
        }
        if (noise && mode == 1) {
            glActiveTexture(GL_TEXTURE0 + 2);
            glBindTexture(GL_TEXTURE_2D, v->lines_tex);
            glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, vf->line_count ? (int)vf->line_count : 1, 0, GL_RGBA,
                         GL_UNSIGNED_BYTE, vf->lines);
            /* the link's noise at the signal's own samples and lines, once a field: the field
               reads it a sample at a time, however many pixels its picture has */
            int nw = 2 * samples, nh = (int)total;
            if (nw != v->noise_w || nh != v->noise_h) {
                fpv_video_gl2__target(&v->noise_fbo, &v->noise_tex, nw, nh, GL_NEAREST);
                v->noise_w = nw, v->noise_h = nh;
                glBindTexture(GL_TEXTURE_2D, v->lines_tex);  /* making the target took unit 2 */
            }
            glBindFramebuffer(GL_FRAMEBUFFER, v->noise_fbo);
            glViewport(0, 0, nw, nh);
            glUseProgram(v->signal_prog[4]);
            const int *N = v->sl[4];
            glUniform1i(N[FPV_V2_LINES], 2);
            glUniform1f(N[FPV_V2_LINECOUNT], vf->line_count ? (float)vf->line_count : 1.0f);
            glUniform2f(N[FPV_V2_RASTER], (float)nw, (float)nh);
            glUniform1f(N[FPV_V2_SAMPLES], (float)samples);
            glUniform1f(N[FPV_V2_SEED], vf->seed);
            glUniform1f(N[FPV_V2_LUMA], vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f);
            fpv_video_gl2__triangle(v);
        }
        /* the camera's sensor: the scene through the lens into the camera's own pixels (its
           frame lines, 480 or 576 of them, times FPV_VIDEO_GL2_UP each way), each the light over
           its area, as a camera downscales its sensor; the field is read from it with the lens
           already applied */
        int sensor = res && mode == 1;
        float scene_aspect = (float)scene_w / (float)scene_h;
        if (sensor) {
            int sw = w * 4 / 3, sh = 2 * (int)active * FPV_VIDEO_GL2_UP;
            glActiveTexture(GL_TEXTURE0);
            if (sw != v->sensor_w || sh != v->sensor_h) {
                fpv_video_gl2__target(&v->sensor_fbo, &v->sensor_tex, sw, sh, GL_LINEAR);
                v->sensor_w = sw, v->sensor_h = sh;
            }
            glBindFramebuffer(GL_FRAMEBUFFER, v->sensor_fbo);
            glViewport(0, 0, sw, sh);
            glUseProgram(v->signal_prog[3]);
            const int *S = v->sl[3];
            glBindTexture(GL_TEXTURE_2D, scene_tex);
            glUniform1i(S[FPV_V2_SCENE], 0);
            glUniform1f(S[FPV_V2_DIRECT], 0.0f);
            glUniform2f(S[FPV_V2_RASTER], (float)sw, (float)sh);
            glUniform1f(S[FPV_V2_PICASPECT], pic_aspect);
            glUniform1f(S[FPV_V2_SCENEASPECT], scene_aspect);
            glUniform2f(S[FPV_V2_K], f->camera.distortion_k1, f->camera.distortion_k2);
            glUniform1f(S[FPV_V2_ZOOM], f->camera.distortion_zoom > 0 ? f->camera.distortion_zoom : 1.0f);
            fpv_video_gl2__triangle(v);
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
        glActiveTexture(GL_TEXTURE0 + 2);
        glBindTexture(GL_TEXTURE_2D, v->lines_tex);
        /* the last frame, never the target: with no signal yet, the other
           (blank) one, as sampling the target is a feedback loop */
        glActiveTexture(GL_TEXTURE0 + 3);
        glBindTexture(GL_TEXTURE_2D, v->tex[1 - next]);
        glActiveTexture(GL_TEXTURE0 + 4);
        glBindTexture(GL_TEXTURE_2D, noise && mode == 1 ? v->noise_tex : 0);
        glUniform1i(L[FPV_V2_SCENE], 0);
        glUniform1i(L[FPV_V2_OSD], 1);
        glUniform1i(L[FPV_V2_LINES], 2);
        glUniform1i(L[FPV_V2_HISTORY], 3);
        glUniform1i(L[FPV_V2_NOISETEX], 4);
        glUniform1f(L[FPV_V2_SAMPLES], (float)samples);
        glUniform2f(L[FPV_V2_RASTER], (float)w, (float)h);
        glUniform1f(L[FPV_V2_NOISE], (float)noise);
        glUniform1f(L[FPV_V2_RES], (float)res);
        glUniform1f(L[FPV_V2_OSDIN], (float)osd_in);
        glUniform1f(L[FPV_V2_DIRECT], (float)sensor);  /* the sensor: the lens is done */
        glUniform1f(L[FPV_V2_PICASPECT], pic_aspect);
        glUniform1f(L[FPV_V2_OSDASPECT], shown);
        glUniform1f(L[FPV_V2_SCENEASPECT], scene_aspect);
        glUniform2f(L[FPV_V2_K], f->camera.distortion_k1, f->camera.distortion_k2);
        glUniform1f(L[FPV_V2_ZOOM], f->camera.distortion_zoom > 0 ? f->camera.distortion_zoom : 1.0f);
        glUniform2f(L[FPV_V2_SCENETEXEL], 1.0f / scene_w, 1.0f / scene_h);
        glUniform1f(L[FPV_V2_LUMA], vf->luma_cycles > 1 ? vf->luma_cycles : 250.0f);
        glUniform1f(L[FPV_V2_CHROMA], vf->chroma_cycles > 1 ? vf->chroma_cycles : 53.0f);
        glUniform1f(L[FPV_V2_SUBC], vf->subcarrier_cycles > 1 ? vf->subcarrier_cycles : 188.5f);
        glUniform1f(L[FPV_V2_SHARPEN], vf->sharpening);
        glUniform1f(L[FPV_V2_PARITY], (float)(vf->field_parity & 1));
        glUniform1f(L[FPV_V2_ROLL], vf->roll);
        glUniform1f(L[FPV_V2_SEED], vf->seed);
        glUniform1f(L[FPV_V2_ACTIVE], active);
        glUniform1f(L[FPV_V2_TOTAL], total);
        glUniform1f(L[FPV_V2_NTSC], vf->system == FPV_VIDEO_NTSC ? 1.0f : 0.0f);
        glUniform4f(L[FPV_V2_INTERF], vf->interference[0], vf->interference[1], vf->interference[2],
                    vf->interference[3]);
        glUniform2f(L[FPV_V2_DIGITAL], vf->raster_width ? (float)vf->raster_width : (float)w,
                    vf->raster_height ? (float)vf->raster_height : (float)h);
        glUniform1f(L[FPV_V2_BLOCKS], vf->block_errors);
        glUniform1f(L[FPV_V2_SOFTNESS], noise ? vf->softness : 0.0f);
        glUniform1f(L[FPV_V2_LINECOUNT], vf->line_count ? (float)vf->line_count : 1.0f);
        glUniform1f(L[FPV_V2_OSDLINES], (float)(18 * fpv_video_gl2__osd_rows(f, (int)active)));
        if (has_upset && noise)
            glUniform4f(L[FPV_V2_UPSET], vf->chroma_boost, vf->chroma_tint[0], vf->chroma_tint[1], vf->hue_sweep);
        else
            glUniform4f(L[FPV_V2_UPSET], 0.0f, 0.0f, 0.0f, 0.0f);
        fpv_video_gl2__triangle(v);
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
    glUniform2f(v->pl[2], res && mode == 1 ? active : 0.0f, (float)(vf->field_parity & 1));
    glUniform2f(v->pl[3], (float)w, (float)h);
    fpv_video_gl2__triangle(v);

    /* restore state (before the OSD: the host draws it with its own state) */
    glUseProgram((unsigned)last_program);
    glBindBuffer(GL_ARRAY_BUFFER, (unsigned)a0_buf);
    glVertexAttribPointer(0, a0_size, (unsigned)a0_type, (unsigned char)a0_norm, a0_stride, a0_ptr);
    for (int i = 0; i < FPV_VIDEO_GL2_ATTRIBS; i++) {
        if (attr_on[i]) glEnableVertexAttribArray(i);
        else glDisableVertexAttribArray(i);
    }
    glBindBuffer(GL_ARRAY_BUFFER, (unsigned)last_buf);
    glPixelStorei(GL_UNPACK_ALIGNMENT, last_unpack);
    for (int i = 4; i >= 0; i--) {
        glActiveTexture(GL_TEXTURE0 + i);
        glBindTexture(GL_TEXTURE_2D, (unsigned)last_tex[i]);
    }
    glActiveTexture((unsigned)last_active);
    if (was_blend) glEnable(GL_BLEND); else glDisable(GL_BLEND);
    if (was_cull) glEnable(GL_CULL_FACE); else glDisable(GL_CULL_FACE);
    if (was_depth) glEnable(GL_DEPTH_TEST); else glDisable(GL_DEPTH_TEST);
    if (was_scissor) glEnable(GL_SCISSOR_TEST); else glDisable(GL_SCISSOR_TEST);

    /* the OSD over the picture (digital: the goggles draw it; or effects off) */
    if (draw_osd && !osd_in) {
        glViewport(0, 0, fb_w, fb_h);
        int style = has_feed && flags ? (int)vf->osd_style : FPV_OSD_STYLE_ANALOG;
        draw_osd(user, fpv_osd_draw_data(f, (float)fb_w, (float)fb_h, (fpv_osd_style)style), fb_w, fb_h);
    }
    glViewport(last_viewport[0], last_viewport[1], last_viewport[2], last_viewport[3]);
}

void fpv_video_gl2_shutdown(fpv_video_gl2 *v) {
    for (int i = 0; i < 2; i++) {
        if (v->tex[i]) glDeleteTextures(1, &v->tex[i]);
        if (v->fbo[i]) glDeleteFramebuffers(1, &v->fbo[i]);
    }
    if (v->sensor_tex) glDeleteTextures(1, &v->sensor_tex);
    if (v->sensor_fbo) glDeleteFramebuffers(1, &v->sensor_fbo);
    if (v->noise_tex) glDeleteTextures(1, &v->noise_tex);
    if (v->noise_fbo) glDeleteFramebuffers(1, &v->noise_fbo);
    if (v->osd_tex) glDeleteTextures(1, &v->osd_tex);
    free(v->osd_pixels);
    if (v->lines_tex) glDeleteTextures(1, &v->lines_tex);
    if (v->vbo) glDeleteBuffers(1, &v->vbo);
    for (int m = 0; m < 5; m++)
        if (v->signal_prog[m]) glDeleteProgram(v->signal_prog[m]);
    if (v->present_prog) glDeleteProgram(v->present_prog);
    memset(v, 0, sizeof(*v));
}
#endif
