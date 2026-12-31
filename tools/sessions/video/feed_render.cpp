// libfpv - renders the analog feed offscreen (EGL, no window) for side-by-sides
// with a goggles DVR: the real renderer (docs/renderers/fpv_video_gl3.h) and the
// real link model (src/shared/video), a still picture as the scene and a given
// OSD grid. See docs/SESSIONS.md "Analog video and OSD".
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
//
//   feed_render SCENE.rgb W H OSD.bin FONT.mcm OUT.rgb [key=value...]
// keys: w h (output, 720 x 480), fields (60), rssi (dBm, -60), k (Rician, 10),
//       doppler (Hz, 60), pal (0), rows (13), aspect, shown (0: aspect), tvl, sharp,
//       noise (1), res (1), skip (fields before the first one written, 8)
// SCENE.rgb: W x H x 3 bytes, top row first. OSD.bin: 16 x 30 Betaflight codes.
// OUT.rgb: `fields` pictures of w x h x 3 bytes, top row first.
#define GL_GLEXT_PROTOTYPES
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <GL/glext.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "config/preset.h"
#include "video/video_link.h"

#define FPV_RENDER_GL3_IMPLEMENTATION
#define FPV_VIDEO_GL3_IMPLEMENTATION
#include "fpv_video_gl3.h"

// The font, straight from the .mcm: the renderer needs nothing else of libfpv.
static std::vector<uint8_t> g_font(192 * 288 * 4, 0);
extern "C" fpv_result fpv_texture_get(uint64_t id, fpv_texture *out) {
    std::memset(out, 0, sizeof *out);
    if (id != FPV_TEXTURE_OSD_FONT) return FPV_ERROR_INVALID_ARGUMENT;
    out->width = 192, out->height = 288, out->rgba = g_font.data(), out->revision = 1;
    return FPV_OK;
}
extern "C" const fpv_draw_data *fpv_osd_draw_data(const fpv_frame *, float, float, fpv_osd_style) { return nullptr; }

static std::vector<uint8_t> slurp(const char *path) {
    std::vector<uint8_t> v;
    FILE *f = std::fopen(path, "rb");
    if (!f) std::fprintf(stderr, "can't read %s\n", path), std::exit(1);
    uint8_t buf[65536];
    for (size_t n; (n = std::fread(buf, 1, sizeof buf, f)) > 0;) v.insert(v.end(), buf, buf + n);
    std::fclose(f);
    return v;
}

static void loadFont(const char *path) {
    std::vector<uint8_t> t = slurp(path);
    std::vector<uint8_t> bytes;
    int bits = 0, n = 0;
    size_t i = 0;
    while (i < t.size() && t[i] != '\n') i++;  // the MAX7456 line
    for (; i < t.size(); i++) {
        if (t[i] != '0' && t[i] != '1') continue;
        bits = bits * 2 + (t[i] - '0');
        if (++n == 8) bytes.push_back((uint8_t)bits), bits = n = 0;
    }
    for (int g = 0; g < 256 && (size_t)(g + 1) * 64 <= bytes.size(); g++)
        for (int p = 0; p < 216; p++) {
            int two = bytes[g * 64 + p / 4] >> (6 - 2 * (p % 4)) & 3;
            uint8_t *o = &g_font[(((g / 16) * 18 + p / 12) * 192 + (g % 16) * 12 + p % 12) * 4];
            if (two == 0) o[3] = 255;
            if (two == 2) o[0] = o[1] = o[2] = o[3] = 255;
        }
}

int main(int argc, char **argv) {
    if (argc < 7) return std::fprintf(stderr, "see the top of feed_render.cpp\n"), 1;
    std::map<std::string, double> a;
    for (int i = 7; i < argc; i++) {
        const char *eq = std::strchr(argv[i], '=');
        if (eq) a[std::string(argv[i], (size_t)(eq - argv[i]))] = std::atof(eq + 1);
    }
    auto get = [&](const char *k, double d) { return a.count(k) ? a[k] : d; };
    const int sw = std::atoi(argv[2]), sh = std::atoi(argv[3]);
    std::vector<uint8_t> scene = slurp(argv[1]), osd = slurp(argv[4]);
    if ((int)scene.size() < sw * sh * 3 || osd.size() < 480) return std::fprintf(stderr, "short input\n"), 1;
    loadFont(argv[5]);

    auto platform = (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
    EGLDisplay dpy = platform ? platform(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr) : EGL_NO_DISPLAY;
    if (dpy == EGL_NO_DISPLAY) dpy = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (!eglInitialize(dpy, nullptr, nullptr)) return std::fprintf(stderr, "no EGL\n"), 1;
    eglBindAPI(EGL_OPENGL_API);
    const EGLint want[] = {EGL_SURFACE_TYPE, 0, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
    EGLConfig cfg = nullptr;
    EGLint count = 0;
    eglChooseConfig(dpy, want, &cfg, 1, &count);
    const EGLint ctxAttr[] = {EGL_CONTEXT_MAJOR_VERSION, 3, EGL_CONTEXT_MINOR_VERSION, 3, EGL_CONTEXT_OPENGL_PROFILE_MASK,
                              EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT, EGL_NONE};
    EGLContext ctx = eglCreateContext(dpy, cfg, EGL_NO_CONTEXT, ctxAttr);
    if (!ctx || !eglMakeCurrent(dpy, EGL_NO_SURFACE, EGL_NO_SURFACE, ctx)) return std::fprintf(stderr, "no GL 3.3\n"), 1;

    const int w = (int)get("w", 720), h = (int)get("h", 480);
    GLuint tex, out, fbo;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    std::vector<uint8_t> flip(scene.size());
    for (int y = 0; y < sh; y++) std::memcpy(&flip[(size_t)y * sw * 3], &scene[(size_t)(sh - 1 - y) * sw * 3], sw * 3);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, sw, sh, 0, GL_RGB, GL_UNSIGNED_BYTE, flip.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glGenTextures(1, &out);
    glBindTexture(GL_TEXTURE_2D, out);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB8, w, h, 0, GL_RGB, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &fbo);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, out, 0);

    static fpv_video_gl3 v;
    if (!fpv_video_gl3_init(&v)) return 1;

    fpv::DronePreset p;
    p.vtx.digital = false;
    p.vtx.powerNoise = 0.3f;
    p.camera.system = get("pal", 0) > 0 ? FPV_VIDEO_PAL : FPV_VIDEO_NTSC;
    p.camera.aspect = (float)get("aspect", 1.4035);
    p.camera.displayAspect = (float)get("shown", 1.5);
    p.camera.osdRows = (int)get("rows", 13);
    p.camera.tvl = (float)get("tvl", 1200);
    p.camera.sharpening = (float)get("sharp", 0.6);
    const fpv::VideoSpec spec = fpv::videoSpec(p);
    fpv::VideoInputs in;
    in.link.rxDbm = (float)get("rssi", -60);
    in.link.kFactor = (float)get("k", 10);
    in.link.dopplerHz = (float)get("doppler", 60);
    in.noise = get("noise", 1) > 0;
    in.resolution = get("res", 1) > 0;

    static fpv_frame frame;
    frame.struct_size = sizeof frame;
    frame.camera.distortion_zoom = 1;
    std::memcpy(frame.osd, osd.data(), sizeof frame.osd < 480 ? sizeof frame.osd : 480);
    fpv::VideoFeed feed;
    FILE *f = std::fopen(argv[6], "wb");
    if (!f) return 1;
    std::vector<uint8_t> px((size_t)w * h * 3);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    const int skip = (int)get("skip", 8), fields = (int)get("fields", 60);
    for (int i = 0; i < skip + fields; i++) {
        feed.update(1.0f / spec.fieldRate, spec, in, frame.video_feed);
        fpv_video_gl3_draw(&v, nullptr, &frame, tex, sw, sh, w, h, 1);
        if (i < skip) continue;
        glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
        for (int y = h - 1; y >= 0; y--) std::fwrite(&px[(size_t)y * w * 3], 1, (size_t)w * 3, f);
    }
    std::fclose(f);
    if (GLenum e = glGetError()) std::fprintf(stderr, "GL error 0x%x\n", e);
    std::fprintf(stderr, "%s\n", glGetString(GL_RENDERER));
    fpv_video_gl3_shutdown(&v);
    return 0;
}
