"""The pilot's car drawn through the FPV lens straight from its triangles (no cube map), with the
model's 3D point under every pixel; and the car's edges matched to a DVR frame.

    V = CarView()
    lum, cls, xyz = V.draw(rv, t, cam, scan_s=0, w=(0, 0, 0))   # the car's frame -> the camera's
    X, uv, nrm, wt = V.edges(frame_bgr, usable, rv, t, cam, ...)

The car's frame is the glTF model's (+X its left, +Y up, +Z its nose); the camera's is x right,
y down, z forward. cam: fpv_view.Camera; pixels are the DVR's 720x480 storage.
"""
import os

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as Rot

W, H = 720, 480
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
MODEL = os.path.join(REPO, 'docs/models/clio3/clio3.glb')
HUBS = np.array([[s * 0.82, 0.285, z] for s in (1, -1) for z in (1.185, -1.39)])
BODY, GLASS, WHEEL = 1, 2, 3


def lens(cam):
    """(fx, fy, cx, cy, k1, k2) in storage pixels"""
    return cam.f * W, cam.f * W * (H / W) * cam.aspect, cam.cx * W, cam.cy * H, cam.k1, cam.k2


def project_c(L, X):
    """camera-frame points (n, 3) -> storage pixels"""
    fx, fy, cx, cy, k1, k2 = L
    lat = np.hypot(X[:, 0], X[:, 1])
    th = np.arctan2(lat, X[:, 2])
    r = th.copy()
    for _ in range(10):
        q = r * r
        r -= (r * (1 + k1 * q + k2 * q * q) - th) / np.maximum(1 + 3 * k1 * q + 5 * k2 * q * q, 0.1)
    s = r / np.maximum(lat, 1e-9)
    return np.stack([cx + fx * s * X[:, 0], cy + fy * s * X[:, 1]], 1)


def rays_c(L, uv):
    fx, fy, cx, cy, k1, k2 = L
    n = np.stack([(uv[:, 0] - cx) / fx, (uv[:, 1] - cy) / fy], 1)
    r = np.linalg.norm(n, axis=1)
    th = r * (1 + k1 * r * r + k2 * r ** 4)
    s = np.sin(th) / np.maximum(r, 1e-9)
    return np.stack([s * n[:, 0], s * n[:, 1], np.cos(th)], 1)


VS = '''#version 330
uniform mat3 R; uniform vec3 T; uniform vec4 K; uniform vec2 kk; uniform vec3 w; uniform float scan;
in vec3 p; in vec2 uv; in vec3 n; out vec2 t; out vec3 x; out float shade; out float bad;
vec2 px(vec3 c){ float lat = length(c.xy), th = atan(lat, c.z), r = th;
  for (int i = 0; i < 8; i++){ float q = r * r; r -= (r * (1 + kk.x * q + kk.y * q * q) - th) / max(1 + 3 * kk.x * q + 5 * kk.y * q * q, 0.1); }
  return K.zw + K.xy * c.xy * (r / max(lat, 1e-6)); }
void main(){ vec3 c = R * p + T; vec2 q = px(c); float d = (clamp(q.y, 0, 480) / 480 - 0.5) * scan; c -= cross(w, c) * d; q = px(c);
  t = uv; x = p; bad = atan(length(c.xy), c.z) > 1.75 ? 1.0 : 0.0; shade = 0.6 + 0.4 * abs(normalize(n).y);
  gl_Position = atan(length(c.xy), c.z) > 1.75 ? vec4(5, 5, 5, 1) : vec4(q.x / 360 - 1, 1 - q.y / 240, length(c) / 60 * 2 - 1, 1); }'''
FS = '''#version 330
uniform sampler2D tex; uniform int has; uniform vec3 col; uniform float cls; in vec2 t; in vec3 x; in float shade; in float bad;
layout(location=0) out vec4 o; layout(location=1) out vec4 pos;
void main(){ if (bad > 0.0) discard; o = vec4(has == 1 ? min(texture(tex, t).rgb * 1.9, 1.0) : col * shade, 1); if (cls == 2.0) o.rgb = vec3(0.06); pos = vec4(x, cls); }'''


class CarView:
    def __init__(self, model=MODEL, scale=2):
        if os.path.exists('/usr/lib/wsl/lib/libd3d12.so') and os.environ.get('LIBFPV_SCENE_GL') != 'llvmpipe':
            os.environ.setdefault('GALLIUM_DRIVER', 'd3d12')
        import moderngl
        import trimesh
        self.gl = moderngl
        ctx = self.ctx = moderngl.create_standalone_context(backend='egl')
        self.prog = ctx.program(vertex_shader=VS, fragment_shader=FS)
        self.parts = []
        s = trimesh.load(model, force='scene')
        for node in s.graph.nodes_geometry:
            M, g = s.graph[node]
            G = s.geometry[g].copy()
            G.apply_transform(M)
            mat, uv = getattr(G.visual, 'material', None), getattr(G.visual, 'uv', None)
            bt, tx = getattr(mat, 'baseColorTexture', None), None
            f = getattr(mat, 'baseColorFactor', None)
            f = np.full(4, 0.5) if f is None else np.asarray(f, float) / (255 if np.max(f) > 1 else 1)
            glass = 'window' in g or (len(f) > 3 and f[3] < 0.8)
            if bt is not None and uv is not None and not glass:
                im = np.asarray(bt.convert('RGB').transpose(1))
                tx = ctx.texture((im.shape[1], im.shape[0]), 3, im.tobytes())
                tx.build_mipmaps()
                tx.anisotropy = 8.0
            v = np.hstack([G.vertices, uv if uv is not None else np.zeros((len(G.vertices), 2)), G.vertex_normals]).astype('f4')
            vao = ctx.vertex_array(self.prog, [(ctx.buffer(v.tobytes()), '3f 2f 3f', 'p', 'uv', 'n')],
                                   ctx.buffer(np.asarray(G.faces, 'i4').tobytes()))
            self.parts.append((vao, tx, f[:3], float(GLASS if glass else WHEEL if 'wheel' in g else BODY)))
        self.w, self.h = W * scale, H * scale
        self.fbs = {}
        self.fb = self.target((self.w, self.h))

    def target(self, size):
        if size not in self.fbs:
            c = self.ctx
            self.fbs[size] = c.framebuffer([c.texture(size, 4), c.texture(size, 4, dtype='f4')], c.depth_renderbuffer(size))
        return self.fbs[size]

    def draw(self, rv, t, cam, scan_s=0.0, w=(0, 0, 0), rgb=False, size=None):
        p = self.prog
        L = lens(cam)
        p['R'].write(Rot.from_rotvec(rv).as_matrix().T.astype('f4').tobytes())
        p['T'].value = tuple(map(float, t))
        p['K'].value = (L[0], L[1], L[2], L[3])
        p['kk'].value = (L[4], L[5])
        p['w'].value = tuple(map(float, w))
        p['scan'].value = float(scan_s)
        fb = self.target(size) if size else self.fb
        W_, H_ = size or (self.w, self.h)
        fb.use()
        fb.clear(0, 0, 0, 0, depth=1)
        self.ctx.enable(self.gl.DEPTH_TEST)
        for vao, tx, f, c in self.parts:
            p['has'].value = int(tx is not None)
            p['col'].value = tuple(map(float, f))
            p['cls'].value = c
            if tx:
                tx.use(0)
            vao.render()
        im = np.frombuffer(fb.read(components=3), np.uint8).reshape(H_, W_, 3)[::-1]
        pos = np.frombuffer(fb.read(components=4, attachment=1, dtype='f4'), 'f4').reshape(H_, W_, 4)[::-1]
        if rgb:
            return im.copy(), np.rint(pos[..., 3]).astype(np.uint8), pos[..., :3].copy()
        return cv2.cvtColor(im, cv2.COLOR_RGB2GRAY).astype(np.float32), np.rint(pos[..., 3]).astype(np.uint8), pos[..., :3].copy()

    def edges(self, grey, usable, rv, t, cam, scan_s=0.0, w=(0, 0, 0), reach=7, cell=9, half=6):
        """the car's edges found in the frame (grey float, 720x480) around where the pose puts
        them: (3D point on the car, the pixel found, the edge's normal, weight). Inside the car
        the brightness profile across the edge is matched to the render's (its sign counts, its
        contrast doesn't); on the silhouette, where the render knows only one side, the picture's
        strongest edge that has the paint's brightness on the car's side"""
        k = self.w // W
        lum, cls, xyz = self.draw(rv, t, cam, scan_s, w)
        lum = cv2.GaussianBlur(lum, (0, 0), 0.9 * k)
        car = cls > 0
        gx, gy = cv2.Sobel(lum, cv2.CV_32F, 1, 0, ksize=3) / 8 * k, cv2.Sobel(lum, cv2.CV_32F, 0, 1, ksize=3) / 8 * k
        mag = np.hypot(gx, gy)
        by_rim = cv2.dilate((~car).astype(np.uint8), np.ones((2 * half * k // 2 + 1,) * 2, np.uint8)) > 0
        inner = car & ~by_rim & (mag > 9)
        # glass shows reflections and the inside; the wheels' spokes stand at any angle
        glass_in = cv2.erode((cls == GLASS).astype(np.uint8), np.ones((5 * k,) * 2, np.uint8)) > 0
        inner &= ~glass_in
        wh = cls == WHEEL
        d = np.min([np.hypot(xyz[..., 1] - h[1], xyz[..., 2] - h[2]) for h in HUBS], 0)
        inner &= ~(wh & (d < 0.19))
        sm = cv2.GaussianBlur(car.astype(np.float32), (0, 0), 2.0 * k)
        ox, oy = cv2.Sobel(sm, cv2.CV_32F, 1, 0), cv2.Sobel(sm, cv2.CV_32F, 0, 1)
        rim = car & (cv2.erode(car.astype(np.uint8), np.ones((3, 3), np.uint8)) == 0)
        out, drawn = [], 0    # drawn: edge points the picture could show
        for kind, mask, vx, vy in ((0, inner, gx, gy), (1, rim, ox, oy)):
            ys, xs = np.nonzero(mask)
            if not len(ys):
                continue
            # one edge point per cell: the strongest
            key = (ys // (cell * k)) * 10000 + xs // (cell * k)
            m = mag[ys, xs] if kind == 0 else np.random.default_rng(0).random(len(ys))
            o = np.lexsort((-m, key))
            first = np.r_[True, np.diff(key[o]) > 0]
            sel = o[first]
            ys, xs = ys[sel], xs[sel]
            n = np.stack([vx[ys, xs], vy[ys, xs]], 1)
            ln = np.linalg.norm(n, axis=1)
            ok = ln > 1e-6
            ys, xs, n = ys[ok], xs[ok], n[ok] / ln[ok, None]
            if not len(ys):
                continue
            uv = np.stack([(xs + 0.5) / k - 0.5, (ys + 0.5) / k - 0.5], 1)
            s = np.arange(-half, half + 1)
            ss = np.arange(-half - reach, half + reach + 1)
            P = uv[:, None] + n[:, None] * ss[None, :, None]
            I = cv2.remap(grey, P[..., 0].astype(np.float32), P[..., 1].astype(np.float32), cv2.INTER_LINEAR, borderValue=-1)
            U = cv2.remap(usable.astype(np.float32), P[..., 0].astype(np.float32), P[..., 1].astype(np.float32), cv2.INTER_NEAREST, borderValue=0)
            inside = (P[..., 0] > 8).all(1) & (P[..., 1] > 1).all(1) & (P[..., 0] < W - 2).all(1) & (P[..., 1] < H - 2).all(1) & (U > 0.5).all(1)
            nsh = 2 * reach + 1
            drawn += int(inside.sum())
            if kind == 0:
                Q = uv[:, None] + n[:, None] * s[None, :, None]
                T = cv2.remap(lum, (Q[..., 0] * k + 0.5 * (k - 1)).astype(np.float32), (Q[..., 1] * k + 0.5 * (k - 1)).astype(np.float32), cv2.INTER_LINEAR)
                T = T - T.mean(1, keepdims=True)
                sc = np.stack([(lambda a: (a * T).sum(1) / np.sqrt((a * a).sum(1) * (T * T).sum(1) + 1e-3))
                               (I[:, j:j + 2 * half + 1] - I[:, j:j + 2 * half + 1].mean(1, keepdims=True)) for j in range(nsh)], 1)
                con = np.stack([I[:, j:j + 2 * half + 1].std(1) for j in range(nsh)], 1)
                sc = np.where(con > 5, sc, 0)
                need, margin = 0.8, 0.0
            else:
                # n points into the car; a step between the two sides 3 px wide
                step = np.stack([I[:, j + half + 1:j + half + 4].mean(1) - I[:, j + half - 3:j + half].mean(1) for j in range(nsh)], 1)
                step *= np.where(lum[np.clip(ys + (n[:, 1] * 3 * k).astype(int), 0, self.h - 1), np.clip(xs + (n[:, 0] * 3 * k).astype(int), 0, self.w - 1)] > 90, 1, -1)[:, None]
                sc = np.clip(step / 50, -1, 1)
                need, margin = 0.35, 0.0
            j = np.argmax(sc, 1)
            idx = np.arange(len(j))
            best = sc[idx, j]
            good = inside & (best > need) & (j > 0) & (j < nsh - 1)
            # not when another place fits as well (parallel edges)
            away = np.abs(np.arange(nsh)[None] - j[:, None]) > 3
            second = np.where(away, sc, -1).max(1)
            good &= second < best * (0.93 if kind == 0 else 0.8)
            jm, jp = np.clip(j - 1, 0, nsh - 1), np.clip(j + 1, 0, nsh - 1)
            den = sc[idx, jm] - 2 * best + sc[idx, jp]
            sub = np.where(np.abs(den) > 1e-6, 0.5 * (sc[idx, jm] - sc[idx, jp]) / np.where(np.abs(den) > 1e-6, den, 1), 0)
            off = j - reach + np.clip(sub, -0.5, 0.5)
            X = xyz[ys, xs]
            out.append((X[good], (uv + n * off[:, None])[good], n[good], np.full(good.sum(), 1.0 if kind == 0 else 0.7), off[good]))
        if not out:
            return np.zeros((0, 3)), np.zeros((0, 2)), np.zeros((0, 2)), np.zeros(0), np.zeros(0), 0
        return tuple(np.concatenate([o[i] for o in out]) for i in range(5)) + (drawn,)
