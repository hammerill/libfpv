/*
 * fpv_action_gl3.h - draws an action camera's picture with OpenGL 3.3 core
 * (or OpenGL ES 3.0 and WebGL 2 with FPV_GL3_GLES): its lens
 * (distortion_k1/k2/zoom) and its motion blur (frame.action_blur), in one
 * full-screen pass. For frame.action_camera, and for frame.camera in a
 * replay seen through the action camera (camera_kind FPV_CAMERA_ACTION).
 * Single header:
 *
 *   #include <your GL loader>
 *   #define FPV_ACTION_GL3_IMPLEMENTATION
 *   #include "fpv_action_gl3.h"
 *
 *   fpv_action_gl3 a; fpv_action_gl3_init(&a);   // once, GL context current
 *   every frame: render the scene from the camera (vertical FOV
 *   camera.fov_y_degrees, the output's aspect) into a texture, then
 *   fpv_action_gl3_draw(&a, &frame.action_camera, frame.action_blur,
 *                       scene_tex, fb_w, fb_h);
 *   fpv_action_gl3_shutdown(&a);
 *
 * It draws into the framebuffer bound when called, over all of it, and
 * restores the GL state it changes. No OSD: an action camera has none.
 *
 * How it works, to port it: each output pixel goes through the lens to a
 * point of the rendered scene (as the FPV lens does,
 * docs/INTEGRATION.md#lens-distortion). That point's view ray d, in the
 * camera's axes (x right, y up, z forward), was R(blur)·d when the shutter
 * opened; the pixel averages the scene along the path between the two
 * points. The blur is the real camera's rotation, so a stabilized picture
 * keeps the shake's blur, as on a real action camera.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_ACTION_GL3_H
#define FPV_ACTION_GL3_H

#include "libfpv.h"

typedef struct fpv_action_gl3 {
    unsigned int prog, vao;
    int loc[6];
} fpv_action_gl3;

int fpv_action_gl3_init(fpv_action_gl3 *a);
/* blur: frame.action_blur, or NULL for none. */
void fpv_action_gl3_draw(fpv_action_gl3 *a, const fpv_camera *camera, const float blur[4], unsigned int scene_tex,
                         int fb_w, int fb_h);
void fpv_action_gl3_shutdown(fpv_action_gl3 *a);

#endif /* FPV_ACTION_GL3_H */

#ifdef FPV_ACTION_GL3_IMPLEMENTATION
#ifndef FPV_ACTION_GL3_IMPLEMENTED
#define FPV_ACTION_GL3_IMPLEMENTED

#include <math.h>
#include <stdio.h>

#ifdef FPV_GL3_GLES
#define FPV_ACTION_GL3_VERSION "#version 300 es\nprecision highp float;\n"
#else
#define FPV_ACTION_GL3_VERSION "#version 330 core\n"
#endif

static const char *fpv_action_gl3__vs =
    "out vec2 uv;\n"
    "void main() { vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));\n"
    "  uv = p; gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0); }\n";

static const char *fpv_action_gl3__fs =
    "in vec2 uv;\n"
    "out vec4 o;\n"
    "uniform sampler2D scene;\n"
    "uniform vec3 lens;    // k1, k2, zoom\n"
    "uniform float aspect; // the output's\n"
    "uniform vec2 tanHalf; // the rendered scene's, across and up\n"
    "uniform vec4 blur;    // the shutter's rotation, the camera's axes\n"
    "vec3 qrot(vec4 q, vec3 v) { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }\n"
    "void main() {\n"
    "  vec2 scale = vec2(aspect, 1.0) / (0.5 * sqrt(aspect * aspect + 1.0));\n"
    "  vec2 c = (uv - 0.5) * scale;\n"
    "  float r2 = dot(c, c);\n"
    "  vec2 suv = c * (1.0 + lens.x * r2 + lens.y * r2 * r2) / lens.z / scale + 0.5;\n"
    "  if (any(lessThan(suv, vec2(0.0))) || any(greaterThan(suv, vec2(1.0)))) { o = vec4(0.0, 0.0, 0.0, 1.0); return; }\n"
    "  vec3 d = vec3((suv * 2.0 - 1.0) * tanHalf, 1.0);\n"
    "  vec3 p = qrot(blur, d);\n"
    "  vec2 open = p.z > 0.01 ? (p.xy / p.z / tanHalf) * 0.5 + 0.5 : suv;\n"
    "  vec3 sum = vec3(0.0);\n"
    "  for (int i = 0; i < 16; i++) sum += texture(scene, clamp(mix(suv, open, (float(i) + 0.5) / 16.0), 0.0, 1.0)).rgb;\n"
    "  o = vec4(sum / 16.0, 1.0);\n"
    "}\n";

static unsigned int fpv_action_gl3__shader(unsigned int kind, const char *src) {
    const char *s[2] = {FPV_ACTION_GL3_VERSION, src};
    unsigned int sh = glCreateShader(kind);
    glShaderSource(sh, 2, s, NULL);
    glCompileShader(sh);
    int ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(sh, sizeof log, NULL, log);
        fprintf(stderr, "fpv_action_gl3: shader: %s\n", log);
    }
    return sh;
}

int fpv_action_gl3_init(fpv_action_gl3 *a) {
    unsigned int v = fpv_action_gl3__shader(GL_VERTEX_SHADER, fpv_action_gl3__vs);
    unsigned int f = fpv_action_gl3__shader(GL_FRAGMENT_SHADER, fpv_action_gl3__fs);
    a->prog = glCreateProgram();
    glAttachShader(a->prog, v);
    glAttachShader(a->prog, f);
    glLinkProgram(a->prog);
    glDeleteShader(v);
    glDeleteShader(f);
    int ok = 0;
    glGetProgramiv(a->prog, GL_LINK_STATUS, &ok);
    if (!ok) {
        glDeleteProgram(a->prog);
        a->prog = 0;
        return 0;
    }
    glGenVertexArrays(1, &a->vao);
    a->loc[0] = glGetUniformLocation(a->prog, "scene");
    a->loc[1] = glGetUniformLocation(a->prog, "lens");
    a->loc[2] = glGetUniformLocation(a->prog, "aspect");
    a->loc[3] = glGetUniformLocation(a->prog, "tanHalf");
    a->loc[4] = glGetUniformLocation(a->prog, "blur");
    return 1;
}

void fpv_action_gl3_draw(fpv_action_gl3 *a, const fpv_camera *cam, const float blur[4], unsigned int scene_tex,
                         int fb_w, int fb_h) {
    if (!a->prog || fb_w <= 0 || fb_h <= 0) return;
    int prog = 0, vao = 0, tex = 0, active = 0, vp[4];
    glGetIntegerv(GL_CURRENT_PROGRAM, &prog);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &active);
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &tex);
    glGetIntegerv(GL_VIEWPORT, vp);
    int depth = glIsEnabled(GL_DEPTH_TEST), blend = glIsEnabled(GL_BLEND);

    float aspect = (float)fb_w / (float)fb_h;
    float tanY = tanf(cam->fov_y_degrees * 3.14159265f / 360.0f);
    float zoom = cam->distortion_zoom > 0 ? cam->distortion_zoom : 1.0f;
    glViewport(0, 0, fb_w, fb_h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glUseProgram(a->prog);
    glBindVertexArray(a->vao);
    glBindTexture(GL_TEXTURE_2D, scene_tex);
    glUniform1i(a->loc[0], 0);
    glUniform3f(a->loc[1], cam->distortion_k1, cam->distortion_k2, zoom);
    glUniform1f(a->loc[2], aspect);
    glUniform2f(a->loc[3], tanY * aspect, tanY);
    if (blur) glUniform4f(a->loc[4], blur[0], blur[1], blur[2], blur[3]);
    else glUniform4f(a->loc[4], 0, 0, 0, 1);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindTexture(GL_TEXTURE_2D, (unsigned int)tex);
    glActiveTexture((unsigned int)active);
    glBindVertexArray((unsigned int)vao);
    glUseProgram((unsigned int)prog);
    glViewport(vp[0], vp[1], vp[2], vp[3]);
    if (depth) glEnable(GL_DEPTH_TEST);
    if (blend) glEnable(GL_BLEND);
}

void fpv_action_gl3_shutdown(fpv_action_gl3 *a) {
    if (a->prog) glDeleteProgram(a->prog);
    if (a->vao) glDeleteVertexArrays(1, &a->vao);
    a->prog = a->vao = 0;
}

#endif /* FPV_ACTION_GL3_IMPLEMENTED */
#endif /* FPV_ACTION_GL3_IMPLEMENTATION */
