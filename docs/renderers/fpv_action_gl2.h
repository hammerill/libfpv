/*
 * fpv_action_gl2.h - fpv_action_gl3.h for older renderers: an action
 * camera's lens and motion blur (frame.action_blur) with OpenGL 2.1,
 * OpenGL ES 2.0 or WebGL 1/2 (define FPV_ACTION_GL2_GLES for the two ES
 * flavours). No VAOs, no gl_VertexID, GLSL 1.20 / GLSL ES 1.00. The
 * shader is fpv_action_gl3.h's, only translated: keep the two in step.
 * Single header:
 *
 *   #include <your GL headers or loader>
 *   #define FPV_ACTION_GL2_IMPLEMENTATION
 *   #include "fpv_action_gl2.h"
 *
 *   fpv_action_gl2 a; fpv_action_gl2_init(&a);   // once, GL context current
 *   every frame: render the scene from the camera (vertical FOV
 *   camera.fov_y_degrees, the output's aspect) into a texture, then
 *   fpv_action_gl2_draw(&a, &frame.action_camera, frame.action_blur,
 *                       scene_tex, fb_w, fb_h);
 *   fpv_action_gl2_shutdown(&a);
 *
 * Draws into the framebuffer bound when called, over all of it. Saves and
 * restores the GL state it changes, vertex attribute 0 included. How it
 * works: fpv_action_gl3.h.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_ACTION_GL2_H
#define FPV_ACTION_GL2_H

#include "libfpv.h"

typedef struct fpv_action_gl2 {
    unsigned int prog, vbo;
    int loc[5];
} fpv_action_gl2;

int fpv_action_gl2_init(fpv_action_gl2 *a);
/* blur: frame.action_blur, or NULL for none. */
void fpv_action_gl2_draw(fpv_action_gl2 *a, const fpv_camera *camera, const float blur[4], unsigned int scene_tex,
                         int fb_w, int fb_h);
void fpv_action_gl2_shutdown(fpv_action_gl2 *a);

#endif /* FPV_ACTION_GL2_H */

#ifdef FPV_ACTION_GL2_IMPLEMENTATION
#ifndef FPV_ACTION_GL2_IMPLEMENTED
#define FPV_ACTION_GL2_IMPLEMENTED

#include <math.h>
#include <stdio.h>

#ifdef FPV_ACTION_GL2_GLES
#define FPV_ACTION_GL2_VERSION                                                                                  \
    "#version 100\n#ifdef GL_FRAGMENT_PRECISION_HIGH\nprecision highp float;\n#else\nprecision mediump float;\n" \
    "#endif\n"
#else
#define FPV_ACTION_GL2_VERSION "#version 120\n"
#endif

static const char *fpv_action_gl2__vs =
    "attribute vec2 pos; varying vec2 uv;\n"
    "void main() { uv = pos * 0.5 + 0.5; gl_Position = vec4(pos, 0.0, 1.0); }\n";

static const char *fpv_action_gl2__fs =
    "varying vec2 uv;\n"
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
    "  if (suv.x < 0.0 || suv.x > 1.0 || suv.y < 0.0 || suv.y > 1.0) { gl_FragColor = vec4(0.0, 0.0, 0.0, 1.0); return; }\n"
    "  vec3 d = vec3((suv * 2.0 - 1.0) * tanHalf, 1.0);\n"
    "  vec3 p = qrot(blur, d);\n"
    "  vec2 open = p.z > 0.01 ? (p.xy / p.z / tanHalf) * 0.5 + 0.5 : suv;\n"
    "  vec3 sum = vec3(0.0);\n"
    "  for (int i = 0; i < 16; i++) sum += texture2D(scene, clamp(mix(suv, open, (float(i) + 0.5) / 16.0), 0.0, 1.0)).rgb;\n"
    "  gl_FragColor = vec4(sum / 16.0, 1.0);\n"
    "}\n";

static unsigned int fpv_action_gl2__shader(unsigned int kind, const char *src) {
    const char *s[2] = {FPV_ACTION_GL2_VERSION, src};
    unsigned int sh = glCreateShader(kind);
    glShaderSource(sh, 2, s, NULL);
    glCompileShader(sh);
    int ok = 0;
    glGetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[1024];
        glGetShaderInfoLog(sh, sizeof log, NULL, log);
        fprintf(stderr, "fpv_action_gl2: shader: %s\n", log);
    }
    return sh;
}

int fpv_action_gl2_init(fpv_action_gl2 *a) {
    unsigned int v = fpv_action_gl2__shader(GL_VERTEX_SHADER, fpv_action_gl2__vs);
    unsigned int f = fpv_action_gl2__shader(GL_FRAGMENT_SHADER, fpv_action_gl2__fs);
    a->prog = glCreateProgram();
    glAttachShader(a->prog, v);
    glAttachShader(a->prog, f);
    glBindAttribLocation(a->prog, 0, "pos");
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
    a->loc[0] = glGetUniformLocation(a->prog, "scene");
    a->loc[1] = glGetUniformLocation(a->prog, "lens");
    a->loc[2] = glGetUniformLocation(a->prog, "aspect");
    a->loc[3] = glGetUniformLocation(a->prog, "tanHalf");
    a->loc[4] = glGetUniformLocation(a->prog, "blur");
    static const float tri[6] = {-1, -1, 3, -1, -1, 3};
    int last_buf = 0;
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &last_buf);
    glGenBuffers(1, &a->vbo);
    glBindBuffer(GL_ARRAY_BUFFER, a->vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(tri), tri, GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, (unsigned)last_buf);
    return 1;
}

void fpv_action_gl2_draw(fpv_action_gl2 *a, const fpv_camera *cam, const float blur[4], unsigned int scene_tex,
                         int fb_w, int fb_h) {
    if (!a->prog || fb_w <= 0 || fb_h <= 0) return;
    int prog = 0, tex = 0, active = 0, buf = 0, vp[4];
    int a0_on = 0, a0_size = 4, a0_type = GL_FLOAT, a0_norm = 0, a0_stride = 0, a0_buf = 0;
    void *a0_ptr = NULL;
    glGetIntegerv(GL_CURRENT_PROGRAM, &prog);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &active);
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &tex);
    glGetIntegerv(GL_ARRAY_BUFFER_BINDING, &buf);
    glGetIntegerv(GL_VIEWPORT, vp);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_ENABLED, &a0_on);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_SIZE, &a0_size);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_TYPE, &a0_type);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_NORMALIZED, &a0_norm);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_STRIDE, &a0_stride);
    glGetVertexAttribiv(0, GL_VERTEX_ATTRIB_ARRAY_BUFFER_BINDING, &a0_buf);
    glGetVertexAttribPointerv(0, GL_VERTEX_ATTRIB_ARRAY_POINTER, &a0_ptr);
    int depth = glIsEnabled(GL_DEPTH_TEST), blend = glIsEnabled(GL_BLEND);

    float aspect = (float)fb_w / (float)fb_h;
    float tanY = tanf(cam->fov_y_degrees * 3.14159265f / 360.0f);
    float zoom = cam->distortion_zoom > 0 ? cam->distortion_zoom : 1.0f;
    glViewport(0, 0, fb_w, fb_h);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glUseProgram(a->prog);
    glBindTexture(GL_TEXTURE_2D, scene_tex);
    glUniform1i(a->loc[0], 0);
    glUniform3f(a->loc[1], cam->distortion_k1, cam->distortion_k2, zoom);
    glUniform1f(a->loc[2], aspect);
    glUniform2f(a->loc[3], tanY * aspect, tanY);
    if (blur) glUniform4f(a->loc[4], blur[0], blur[1], blur[2], blur[3]);
    else glUniform4f(a->loc[4], 0, 0, 0, 1);
    glBindBuffer(GL_ARRAY_BUFFER, a->vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, (void *)0);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    glBindBuffer(GL_ARRAY_BUFFER, (unsigned)a0_buf);
    glVertexAttribPointer(0, a0_size, (unsigned)a0_type, (unsigned char)a0_norm, a0_stride, a0_ptr);
    if (!a0_on) glDisableVertexAttribArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, (unsigned)buf);
    glBindTexture(GL_TEXTURE_2D, (unsigned)tex);
    glActiveTexture((unsigned)active);
    glUseProgram((unsigned)prog);
    glViewport(vp[0], vp[1], vp[2], vp[3]);
    if (depth) glEnable(GL_DEPTH_TEST);
    if (blend) glEnable(GL_BLEND);
}

void fpv_action_gl2_shutdown(fpv_action_gl2 *a) {
    if (a->prog) glDeleteProgram(a->prog);
    if (a->vbo) glDeleteBuffers(1, &a->vbo);
    a->prog = a->vbo = 0;
}

#endif /* FPV_ACTION_GL2_IMPLEMENTED */
#endif /* FPV_ACTION_GL2_IMPLEMENTATION */
