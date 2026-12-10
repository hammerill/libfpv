/*
 * fpv_action_d3d9.h - fpv_action_gl3.h for Direct3D 9 games: an action
 * camera's lens and motion blur (frame.action_blur) with ps_3_0 / vs_3_0
 * shaders. The HLSL is fpv_action_gl3.h's GLSL, only translated: keep the
 * three headers in step. C++ (Direct3D 9's interfaces). Single header:
 *
 *   #include <d3d9.h>
 *   #define FPV_ACTION_D3D9_IMPLEMENTATION
 *   #include "fpv_action_d3d9.h"
 *
 *   fpv_action_d3d9 a = {};
 *   fpv_action_d3d9_compile(&a);  // once, on any thread: loads d3dcompiler_47.dll
 *   every frame, the scene rendered from the camera (vertical FOV
 *   camera.fov_y_degrees, the output's aspect) into a texture:
 *   fpv_action_d3d9_draw(&a, dev, &frame.action_camera, frame.action_blur, scene_tex, fb_w, fb_h);
 *   on a device reset: fpv_action_d3d9_release(&a); at the end: fpv_action_d3d9_shutdown(&a);
 *
 * It draws into the render target bound when called, over all of it, and
 * restores the device's state (a state block). It returns 0 when it can't
 * draw (no ps_3_0, the compiler missing): then draw the view without it.
 * How it works: fpv_action_gl3.h.
 * SPDX-License-Identifier: GPL-3.0-or-later OR MIT
 */
#ifndef FPV_ACTION_D3D9_H
#define FPV_ACTION_D3D9_H

#include <d3d9.h>

#include "libfpv.h"

struct fpv_action_d3d9 {
    void *code[2];  /* compiled: the pixel and the vertex shader */
    int compiled;   /* 1 ok, -1 failed, 0 not yet */
    IDirect3DPixelShader9 *ps;
    IDirect3DVertexShader9 *vs;
    IDirect3DVertexDeclaration9 *decl;
    IDirect3DStateBlock9 *state;
    int created;    /* 1 ok, -1 failed (no ps_3_0), 0 not yet */
};

int fpv_action_d3d9_compile(fpv_action_d3d9 *a);
/* blur: frame.action_blur, or NULL for none. */
int fpv_action_d3d9_draw(fpv_action_d3d9 *a, IDirect3DDevice9 *dev, const fpv_camera *camera, const float blur[4],
                         IDirect3DTexture9 *scene_tex, int fb_w, int fb_h);
void fpv_action_d3d9_release(fpv_action_d3d9 *a);  /* the device's objects (a reset) */
void fpv_action_d3d9_shutdown(fpv_action_d3d9 *a); /* and the compiled code */

#endif /* FPV_ACTION_D3D9_H */

#ifdef FPV_ACTION_D3D9_IMPLEMENTATION
#ifndef FPV_ACTION_D3D9_IMPLEMENTED
#define FPV_ACTION_D3D9_IMPLEMENTED

#include <d3dcompiler.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef FPV_ACTION_D3D9_LOG
#define FPV_ACTION_D3D9_LOG(...) (fprintf(stderr, __VA_ARGS__), fputc('\n', stderr))
#endif

/* c0: k1, k2, zoom, the output's aspect; c1: the scene's tan of half its
   FOV across and up, the target's size; c2: the shutter's rotation. */
static const char *fpv_action_d3d9__ps = R"hlsl(
sampler2D scene : register(s0);
float4 c0 : register(c0);
float4 c1 : register(c1);
float4 blur : register(c2);
float3 qrot(float4 q, float3 v) { return v + 2.0 * cross(q.xyz, cross(q.xyz, v) + q.w * v); }
float3 tap(float2 p) { p = saturate(p); return tex2Dlod(scene, float4(p.x, 1.0 - p.y, 0.0, 0.0)).rgb; }
float4 main(float2 vpos : VPOS) : COLOR {
  float2 uv = (vpos + 0.5) / c1.zw;
  uv.y = 1.0 - uv.y;  // up, as GL's
  float aspect = c0.w;
  float2 scale = float2(aspect, 1.0) / (0.5 * sqrt(aspect * aspect + 1.0));
  float2 c = (uv - 0.5) * scale;
  float r2 = dot(c, c);
  float2 suv = c * (1.0 + c0.x * r2 + c0.y * r2 * r2) / c0.z / scale + 0.5;
  if (any(suv < 0.0) || any(suv > 1.0)) return float4(0.0, 0.0, 0.0, 1.0);
  float3 d = float3((suv * 2.0 - 1.0) * c1.xy, 1.0);
  float3 p = qrot(blur, d);
  float2 open = p.z > 0.01 ? (p.xy / p.z / c1.xy) * 0.5 + 0.5 : suv;
  float3 sum = 0.0;
  for (int i = 0; i < 16; i++) sum += tap(lerp(suv, open, (i + 0.5) / 16.0));
  return float4(sum / 16.0, 1.0);
}
)hlsl";

static const char *fpv_action_d3d9__vs = R"hlsl(
float4 main(float4 p : POSITION) : POSITION { return p; }
)hlsl";

typedef HRESULT(WINAPI *fpv_action_d3d9__compile_fn)(LPCVOID, SIZE_T, LPCSTR, const D3D_SHADER_MACRO *, ID3DInclude *,
                                                    LPCSTR, LPCSTR, UINT, UINT, ID3DBlob **, ID3DBlob **);

static int fpv_action_d3d9__compile1(fpv_action_d3d9__compile_fn fn, const char *src, const char *target,
                                     void **code) {
    ID3DBlob *blob = NULL, *errors = NULL;
    HRESULT hr = fn(src, strlen(src), "fpv_action", NULL, NULL, "main", target, D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                    &blob, &errors);
    if (errors) {
        FPV_ACTION_D3D9_LOG("fpv_action_d3d9: shader %s: %s", target, (const char *)errors->GetBufferPointer());
        errors->Release();
    }
    if (FAILED(hr) || !blob) return 0;
    *code = malloc(blob->GetBufferSize());
    if (*code) memcpy(*code, blob->GetBufferPointer(), blob->GetBufferSize());
    blob->Release();
    return *code != NULL;
}

int fpv_action_d3d9_compile(fpv_action_d3d9 *a) {
    if (a->compiled) return a->compiled > 0;
    HMODULE dll = LoadLibraryA("d3dcompiler_47.dll");
    fpv_action_d3d9__compile_fn fn =
        dll ? (fpv_action_d3d9__compile_fn)(void *)GetProcAddress(dll, "D3DCompile") : NULL;
    if (!fn) {
        FPV_ACTION_D3D9_LOG("fpv_action_d3d9: no d3dcompiler_47.dll");
        a->compiled = -1;
        return 0;
    }
    int ok = fpv_action_d3d9__compile1(fn, fpv_action_d3d9__ps, "ps_3_0", &a->code[0]) &&
             fpv_action_d3d9__compile1(fn, fpv_action_d3d9__vs, "vs_3_0", &a->code[1]);
    a->compiled = ok ? 1 : -1;
    return ok;
}

template <class T> static void fpv_action_d3d9__drop(T *&p) {
    if (p) p->Release();
    p = NULL;
}

static int fpv_action_d3d9__create(fpv_action_d3d9 *a, IDirect3DDevice9 *dev) {
    D3DCAPS9 caps;
    memset(&caps, 0, sizeof caps);
    dev->GetDeviceCaps(&caps);
    if (caps.PixelShaderVersion < D3DPS_VERSION(3, 0)) return 0;
    if (FAILED(dev->CreatePixelShader((const DWORD *)a->code[0], &a->ps))) return 0;
    if (FAILED(dev->CreateVertexShader((const DWORD *)a->code[1], &a->vs))) return 0;
    const D3DVERTEXELEMENT9 elements[] = {{0, 0, D3DDECLTYPE_FLOAT4, D3DDECLMETHOD_DEFAULT, D3DDECLUSAGE_POSITION, 0},
                                          D3DDECL_END()};
    if (FAILED(dev->CreateVertexDeclaration(elements, &a->decl))) return 0;
    if (FAILED(dev->CreateStateBlock(D3DSBT_ALL, &a->state))) return 0;
    return 1;
}

int fpv_action_d3d9_draw(fpv_action_d3d9 *a, IDirect3DDevice9 *dev, const fpv_camera *cam, const float blur[4],
                         IDirect3DTexture9 *scene_tex, int fb_w, int fb_h) {
    if (a->compiled <= 0 || fb_w <= 0 || fb_h <= 0 || !scene_tex) return 0;
    if (!a->created) {
        a->created = fpv_action_d3d9__create(a, dev) ? 1 : -1;
        if (a->created < 0) FPV_ACTION_D3D9_LOG("fpv_action_d3d9: no ps_3_0, or a shader failed");
    }
    if (a->created < 0) return 0;
    a->state->Capture();

    float aspect = (float)fb_w / (float)fb_h;
    float tanY = tanf(cam->fov_y_degrees * 3.14159265f / 360.0f);
    float zoom = cam->distortion_zoom > 0 ? cam->distortion_zoom : 1.0f;
    const float c[12] = {cam->distortion_k1, cam->distortion_k2, zoom, aspect,
                         tanY * aspect, tanY, (float)fb_w, (float)fb_h,
                         blur ? blur[0] : 0.0f, blur ? blur[1] : 0.0f, blur ? blur[2] : 0.0f, blur ? blur[3] : 1.0f};
    D3DVIEWPORT9 vp = {0, 0, (DWORD)fb_w, (DWORD)fb_h, 0.0f, 1.0f};
    dev->SetViewport(&vp);
    dev->SetRenderState(D3DRS_ZENABLE, FALSE);
    dev->SetRenderState(D3DRS_ALPHABLENDENABLE, FALSE);
    dev->SetRenderState(D3DRS_CULLMODE, D3DCULL_NONE);
    dev->SetRenderState(D3DRS_SCISSORTESTENABLE, FALSE);
    dev->SetRenderState(D3DRS_COLORWRITEENABLE, 0xF);
    dev->SetTexture(0, scene_tex);
    dev->SetSamplerState(0, D3DSAMP_MINFILTER, D3DTEXF_LINEAR);
    dev->SetSamplerState(0, D3DSAMP_MAGFILTER, D3DTEXF_LINEAR);
    dev->SetSamplerState(0, D3DSAMP_MIPFILTER, D3DTEXF_NONE);
    dev->SetSamplerState(0, D3DSAMP_ADDRESSU, D3DTADDRESS_CLAMP);
    dev->SetSamplerState(0, D3DSAMP_ADDRESSV, D3DTADDRESS_CLAMP);
    dev->SetSamplerState(0, D3DSAMP_SRGBTEXTURE, FALSE);
    dev->SetPixelShaderConstantF(0, c, 3);
    /* pixel centres on whole coordinates: the quad moved half a pixel up and
       left, its edges between pixels (as fpv_video_d3d9.h) */
    float dx = 1.0f / (float)fb_w, dy = 1.0f / (float)fb_h;
    const float q[4][4] = {{-1 - dx, 1 + dy, 0, 1}, {1 - dx, 1 + dy, 0, 1}, {-1 - dx, -1 + dy, 0, 1}, {1 - dx, -1 + dy, 0, 1}};
    dev->SetVertexDeclaration(a->decl);
    dev->SetVertexShader(a->vs);
    dev->SetPixelShader(a->ps);
    dev->DrawPrimitiveUP(D3DPT_TRIANGLESTRIP, 2, q, sizeof q[0]);

    a->state->Apply();
    return 1;
}

void fpv_action_d3d9_release(fpv_action_d3d9 *a) {
    fpv_action_d3d9__drop(a->ps);
    fpv_action_d3d9__drop(a->vs);
    fpv_action_d3d9__drop(a->decl);
    fpv_action_d3d9__drop(a->state);
    a->created = 0;
}

void fpv_action_d3d9_shutdown(fpv_action_d3d9 *a) {
    fpv_action_d3d9_release(a);
    for (int i = 0; i < 2; i++) {
        free(a->code[i]);
        a->code[i] = NULL;
    }
    a->compiled = 0;
}

#endif /* FPV_ACTION_D3D9_IMPLEMENTED */
#endif /* FPV_ACTION_D3D9_IMPLEMENTATION */
