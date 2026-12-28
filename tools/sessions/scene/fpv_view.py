"""The FPV camera's view of a scene (scene.py), rendered offscreen (EGL, no window).

    r = Renderer('data/scenes/<name>', width=180, height=120)
    img = r.render(pos, q, cam)        # float32 grey 0..1, rows top first; also r.rgb()

pos: east/north/up metres; q: the quad's attitude (x, y, z, w), body FLU (X forward, Y left,
Z up) to the scene's east/north/up. cam: Camera, an analog FPV camera on the quad: a fisheye
lens (angle from the axis = r (1 + k1 r^2), r the normalised image radius), tilted up by
tilt_deg, recorded as 720x480 storage pixels for a 4:3 picture (non-square pixels).

The scene is drawn into a cube around the camera (six 90-degree views), then each output pixel
looks its ray up in the cube: any lens, however wide, without bending the scene's triangles.
"""
import math
import os
from dataclasses import dataclass, field

import cv2
import numpy as np

# WSL: Mesa's D3D12 driver reaches the real GPU (25x faster than the software one); elsewhere
# the platform's own driver is used. LIBFPV_SCENE_GL=llvmpipe forces software.
if os.environ.get('LIBFPV_SCENE_GL') != 'llvmpipe' and os.path.exists('/usr/lib/wsl/lib/libd3d12.so'):
    os.environ.setdefault('GALLIUM_DRIVER', 'd3d12')


@dataclass
class Camera:
    f: float = 0.62          # px per radian at the centre, in units of the image width
    k1: float = 0.0          # radial term of the angle
    tilt_deg: float = 20.0   # camera uptilt
    cx: float = 0.5          # centre, in units of width / height
    cy: float = 0.5
    aspect: float = 4 / 3    # the picture's shape (storage pixels may be non-square)
    roll_deg: float = 0.0    # camera mounted turned about its axis
    k2: float = 0.0          # angle = r (1 + k1 r^2 + k2 r^4)

    def vec(self):
        return np.array([self.f, self.k1, self.tilt_deg, self.cx, self.cy, self.roll_deg])

    @staticmethod
    def from_vec(v, aspect=4 / 3):
        return Camera(f=v[0], k1=v[1], tilt_deg=v[2], cx=v[3], cy=v[4], roll_deg=v[5], aspect=aspect)


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def cam_basis(q, cam):
    """columns: the camera's forward, right, down in world (east/north/up)"""
    t = math.radians(cam.tilt_deg)
    fwd = np.array([math.cos(t), 0, math.sin(t)])
    right = np.array([0.0, -1.0, 0.0])
    down = np.cross(fwd, right)
    rr = math.radians(cam.roll_deg)
    right, down = right * math.cos(rr) + down * math.sin(rr), down * math.cos(rr) - right * math.sin(rr)
    return quat_to_mat(q) @ np.stack([fwd, right, down], 1)


def body2cam_q(cam):
    """body (forward, left, up) -> camera axes (right, down, forward), as a matrix"""
    return cam_basis([0, 0, 0, 1], cam)[:, [1, 2, 0]].T


def project(pos, q, cam, pts, size=(720, 480), storage=(720, 480)):
    """world points (n, 3) -> pixels (n, 2) of an image of `size`, and whether each is in front"""
    B = cam_basis(q, cam)
    c = (np.asarray(pts, float) - np.asarray(pos, float)) @ B          # forward, right, down
    lat = np.hypot(c[:, 1], c[:, 2])
    th = np.arctan2(lat, c[:, 0])
    rho = th.copy()
    for _ in range(10):                                                  # th = rho (1 + k1 rho^2 + k2 rho^4)
        r2 = rho * rho
        rho -= (rho * (1 + cam.k1 * r2 + cam.k2 * r2 * r2) - th) / np.maximum(1 + 3 * cam.k1 * r2 + 5 * cam.k2 * r2 * r2, 0.1)
    w, h = size
    sw, sh = storage
    fx = cam.f * w
    fy = cam.f * w * (sh / sw) * cam.aspect * (h / sh) / (w / sw)
    s = np.where(lat > 1e-9, rho / np.maximum(lat, 1e-9), 0)
    uv = np.stack([cam.cx * w + fx * s * c[:, 1], cam.cy * h + fy * s * c[:, 2]], 1)
    return uv, th < 3.0


def unproject(pos, q, cam, uv, size=(720, 480), storage=(720, 480)):
    """pixels (n, 2) -> world rays (n, 3), unit"""
    w, h = size
    sw, sh = storage
    fx = cam.f * w
    fy = cam.f * w * (sh / sw) * cam.aspect * (h / sh) / (w / sw)
    uv = np.asarray(uv, float).reshape(-1, 2)
    n = np.stack([(uv[:, 0] - cam.cx * w) / fx, (uv[:, 1] - cam.cy * h) / fy], 1)
    rho = np.linalg.norm(n, axis=1)
    th = rho * (1 + cam.k1 * rho * rho + cam.k2 * rho ** 4)
    s = np.where(rho > 1e-9, np.sin(th) / np.maximum(rho, 1e-9), 0)
    rc = np.stack([np.cos(th), s * n[:, 0], s * n[:, 1]], 1)
    return rc @ cam_basis(q, cam).T


VS_SCENE = """
#version 330
uniform mat3 W; uniform vec3 eye; uniform vec2 nf;
uniform mat3 MR; uniform vec3 MT;     // a movable model's placement (identity for the scene)
in vec3 p; in vec2 uv; in vec3 col;
out vec2 v_uv; out vec3 v_col; out float v_d;
void main(){
  vec3 pw = MR * p + MT;
  vec3 c = W * (pw - eye);             // right, down, forward
  float A = (nf.y + nf.x) / (nf.y - nf.x), B = -2.0 * nf.y * nf.x / (nf.y - nf.x);
  gl_Position = vec4(c.x, -c.y, c.z * A + B, c.z);
  v_uv = uv; v_col = col; v_d = length(pw - eye);
}"""
FS_SCENE = """
#version 330
uniform sampler2D tex; uniform int textured; uniform vec3 haze;
in vec2 v_uv; in vec3 v_col; in float v_d; out vec4 o;
void main(){
  vec3 c = textured == 1 ? texture(tex, v_uv).rgb : v_col;
  float h = 1.0 - exp(-v_d / 900.0);
  o = vec4(mix(c, haze, h), 1.0);
}"""
VS_QUAD = """
#version 330
in vec2 p; out vec2 v;
void main(){ v = p * 0.5 + 0.5; gl_Position = vec4(p, 0.0, 1.0); }"""
FS_FISH = """
#version 330
uniform sampler2D atlas; uniform vec2 fxy; uniform vec2 cxy; uniform float k1; uniform float k2; uniform vec2 size;
uniform mat3 faces[6];   // rows: dir, right, down (camera frame)
in vec2 v; out vec4 o;
void main(){
  vec2 px = vec2(v.x, 1.0 - v.y) * size;            // storage pixels, top-left origin
  vec2 n = (px - cxy) / fxy;
  float r = length(n);
  float th = r * (1.0 + k1 * r * r + k2 * r * r * r * r);
  vec3 ray = r > 1e-6 ? vec3(cos(th), sin(th) * n.x / r, sin(th) * n.y / r) : vec3(1, 0, 0);
  if (th > 3.1) { o = vec4(0); return; }
  int best = 0; float bd = -1.0;
  for (int k = 0; k < 6; k++) { float d = dot(ray, faces[k][0]); if (d > bd) { bd = d; best = k; } }
  float s = dot(ray, faces[best][1]) / bd, t = dot(ray, faces[best][2]) / bd;
  vec2 uv = vec2((float(best) + (s + 1.0) * 0.5) / 6.0, (1.0 - t) * 0.5);
  o = texture(atlas, uv);
}"""

# cube faces in the camera frame (forward, right, down): dir, right, down
FACES = [((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((-1, 0, 0), (0, -1, 0), (0, 0, 1)),
         ((0, 1, 0), (-1, 0, 0), (0, 0, 1)), ((0, -1, 0), (1, 0, 0), (0, 0, 1)),
         ((0, 0, 1), (0, 1, 0), (-1, 0, 0)), ((0, 0, -1), (0, 1, 0), (1, 0, 0))]


def bake_colours(geo):
    """a mesh's colour per vertex: its material's factor times its texture at the vertex's UV
    (glass, half transparent, darkened: from outside it is mostly dark). Returns (colours,
    shading, textured)"""
    v = np.asarray(geo.vertices)
    c = np.full((len(v), 3), 0.5, np.float32)
    alpha = 1.0
    textured = False
    mat = getattr(geo.visual, 'material', None)
    if mat is not None:
        bc = getattr(mat, 'baseColorFactor', None)
        if bc is not None:
            bc = np.asarray(bc, np.float32) / (255.0 if np.max(bc) > 1 else 1.0)
            c[:] = bc[:3]
            alpha = float(bc[3]) if len(bc) > 3 else 1.0
        tex = getattr(mat, 'baseColorTexture', None)
        uv = getattr(geo.visual, 'uv', None)
        if tex is not None and uv is not None:
            t = np.asarray(tex.convert('RGB'), np.float32) / 255.0
            th, tw = t.shape[:2]
            x = np.clip((np.asarray(uv)[:, 0] % 1.0) * (tw - 1), 0, tw - 1).astype(int)
            y = np.clip((1 - np.asarray(uv)[:, 1] % 1.0) * (th - 1), 0, th - 1).astype(int)
            c *= t[y, x]
            textured = alpha >= 0.9
    if alpha < 0.9:
        c *= 0.3
    nz = np.abs(np.asarray(geo.vertex_normals, np.float32))[:, 1]
    return c, (0.6 + 0.4 * nz[:, None]).astype(np.float32), textured


def white_balance(parts):
    """the textures are photos (a dusk light): one gain so the bright paint is white.
    parts: [(colours, shading, textured)] -> [colours * shading]"""
    tc = [c for c, _, t in parts if t]
    if not tc:
        return [c * sh for c, sh, _ in parts]
    gain = 0.92 / np.maximum(np.percentile(np.concatenate(tc), 95, axis=0), 1e-3)
    return [(np.clip(c * gain, 0, 1) if t else c) * sh for c, sh, t in parts]


class Renderer:
    def __init__(self, scene_dir, width=180, height=120, face=256, storage=(720, 480), session=None, leave_out=()):
        """leave_out: prefixes of the scene's geometry names not to draw (such as 'car_', the
        session's car model, when add_model() places it instead)"""
        import moderngl
        import trimesh
        self.w, self.h, self.face, self.storage = width, height, face, storage
        ctx = self.ctx = moderngl.create_standalone_context(backend='egl')
        self.prog = ctx.program(vertex_shader=VS_SCENE, fragment_shader=FS_SCENE)
        self.fish = ctx.program(vertex_shader=VS_QUAD, fragment_shader=FS_FISH)
        g = np.load(os.path.join(scene_dir, 'ground.npz'))
        h = float(g['x'][-1])
        tex = cv2.cvtColor(cv2.imread(os.path.join(scene_dir, 'texture.jpg')), cv2.COLOR_BGR2RGB)
        self.tex = ctx.texture((tex.shape[1], tex.shape[0]), 3, np.ascontiguousarray(tex).tobytes())
        self.tex.build_mipmaps()
        self.tex.filter = (moderngl.LINEAR_MIPMAP_LINEAR, moderngl.LINEAR)
        self.tex.anisotropy = 8.0
        glb = os.path.join(scene_dir, f'scene_{session}.glb')
        if not session or not os.path.exists(glb):
            glb = os.path.join(scene_dir, 'scene.glb')
        sc = trimesh.load(glb, force='scene')
        self.batches = []
        flat_v = []
        for node in sc.graph.nodes_geometry:
            M, gname = sc.graph[node]
            if any(gname.startswith(x) for x in leave_out):
                continue
            geo = sc.geometry[gname].copy()
            geo.apply_transform(M)
            v = np.asarray(geo.vertices, np.float32)
            v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)                     # Y-up -> east/north/up
            f = np.asarray(geo.faces, np.int32)
            if gname == 'ground':
                uv = np.stack([(v[:, 0] + h) / (2 * h), (h - v[:, 1]) / (2 * h)], 1).astype(np.float32)
                self.batches.append((self._vao(v, f, uv, np.zeros_like(v)), True))
                self.ground_extent = h
            else:
                # a little shading so solid objects read as solid; textures baked per vertex
                flat_v.append((v, f, bake_colours(geo)))
        cols = white_balance([b_ for _, _, b_ in flat_v])
        for (v, f, _), col in zip(flat_v, cols):
            self.batches.append((self._vao(v, f, np.zeros((len(v), 2), np.float32), col.astype(np.float32)), False))
        # the world beyond the scene: flat land at sea level, then the haze
        z0 = float(g['z0_m_above_sea'])
        R = 6000.0
        pv = np.array([[-R, -R, -z0], [R, -R, -z0], [R, R, -z0], [-R, R, -z0]], np.float32)
        self.far_land = (self._vao(pv, np.array([[0, 1, 2], [0, 2, 3]], np.int32), np.zeros((4, 2), np.float32),
                                   np.tile(np.array([[0.36, 0.38, 0.30]], np.float32), (4, 1))), False)
        self.atlas = ctx.texture((face * 6, face), 3)
        self.atlas.filter = (moderngl.LINEAR, moderngl.LINEAR)
        self.depth = ctx.depth_renderbuffer((face * 6, face))
        self.fbo_cube = ctx.framebuffer([self.atlas], self.depth)
        self.out = ctx.texture((width, height), 3)
        self.fbo_out = ctx.framebuffer([self.out])
        quad = np.array([-1, -1, 1, -1, -1, 1, 1, 1], np.float32)
        self.quad = ctx.vertex_array(self.fish, [(ctx.buffer(quad.tobytes()), '2f', 'p')])
        self.sky = (0.78, 0.80, 0.82)
        self.prog['haze'].value = self.sky
        self.prog['nf'].value = (0.05, 8000.0)

    def add_model(self, key, glb_path, keep=1.0):
        """a model (glTF, Y-up, its own frame) drawn where set_model() puts it; its textures
        are baked into vertex colours (glass darkened: seen from outside it is mostly dark).
        keep < 1: decimated to that share of its faces (for fast silhouettes), each new vertex
        coloured as the nearest of the original's"""
        import trimesh
        sc = trimesh.load(glb_path, force='scene')
        parts = []
        for node in sc.graph.nodes_geometry:
            M, gname = sc.graph[node]
            geo = sc.geometry[gname].copy()
            geo.apply_transform(M)
            parts.append((np.asarray(geo.vertices, np.float32), np.asarray(geo.faces, np.int32), bake_colours(geo)))
        cols = white_balance([b_ for _, _, b_ in parts])
        parts = [(v, f, c.astype(np.float32)) for (v, f, _), c in zip(parts, cols)]
        if keep < 1.0:
            import fast_simplification
            from scipy.spatial import cKDTree
            small_parts = []
            for v, f, c in parts:
                if len(f) < 200:
                    small_parts.append((v, f, c))
                    continue
                v2, f2 = fast_simplification.simplify(v, f, target_reduction=1.0 - keep)
                _, idx = cKDTree(v).query(v2)
                small_parts.append((v2.astype(np.float32), f2.astype(np.int32), c[idx]))
            parts = small_parts
        vs = np.concatenate([p_[0] for p_ in parts])
        off = np.cumsum([0] + [len(p_[0]) for p_ in parts[:-1]])
        fs = np.concatenate([p_[1] + o for p_, o in zip(parts, off)])
        cs = np.concatenate([p_[2] for p_ in parts])
        self.models = getattr(self, 'models', {})
        self.models[key] = dict(vao=self._vao(vs, fs, np.zeros((len(vs), 2), np.float32), cs),
                                R=np.eye(3, dtype=np.float32), t=np.zeros(3, np.float32), shown=False,
                                local=vs, probe=vs[np.random.default_rng(0).choice(len(vs), min(3000, len(vs)), replace=False)])

    def set_model(self, key, east, north, z, heading_deg):
        """put a model (glTF frame: +Z nose, +Y up) on the ground: its nose toward heading_deg,
        clockwise from north (scene.py's cars the same way)"""
        a = math.pi - math.radians(heading_deg)          # about glTF's +Y
        ca, sa = math.cos(a), math.sin(a)
        Ry = np.array([[ca, 0, sa], [0, 1, 0], [-sa, 0, ca]])
        C = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])  # glTF (x, y up, z south) -> east, north, up
        m = self.models[key]
        m['R'] = (C @ Ry).astype(np.float32)
        m['t'] = np.array([east, north, z], np.float32)
        m['shown'] = True

    def hide_model(self, key):
        self.models[key]['shown'] = False

    def _vao(self, v, f, uv, col):
        ctx = self.ctx
        data = np.hstack([v, uv, col]).astype(np.float32)
        vbo = ctx.buffer(data.tobytes())
        ibo = ctx.buffer(np.asarray(f, np.int32).tobytes())
        return ctx.vertex_array(self.prog, [(vbo, '3f 2f 3f', 'p', 'uv', 'col')], ibo)

    def render(self, pos, q, cam):
        self.render_rgb(pos, q, cam)
        return self.last.mean(2)

    def _cube(self, pos, q, cam, only_models):
        import moderngl
        ctx = self.ctx
        B = cam_basis(q, cam)            # world <- camera (forward, right, down)
        self.fbo_cube.use()
        ctx.viewport = (0, 0, self.face * 6, self.face)
        ctx.clear(*((0.0, 0.0, 0.0) if only_models else self.sky), depth=1.0)
        ctx.enable(moderngl.DEPTH_TEST)
        ctx.disable(moderngl.CULL_FACE)
        self.prog['eye'].value = tuple(float(x) for x in pos)
        self.tex.use(0)
        self.prog['tex'].value = 0
        need = range(6)
        if only_models:
            # only the cube's faces the models fall in (a car spans one to three of them)
            need = set()
            D = np.array([f_[0] for f_ in FACES], float)
            for m in getattr(self, 'models', {}).values():
                if m['shown']:
                    w = m['probe'] @ m['R'].T + m['t']
                    c = (w - np.asarray(pos, float)) @ B
                    need |= set(np.unique(np.argmax(c @ D.T, 1)).tolist())
        for k, (d, r, dn) in enumerate(FACES):
            if k not in need:
                continue
            ctx.viewport = (k * self.face, 0, self.face, self.face)
            Wc = np.stack([B @ np.array(r, float), B @ np.array(dn, float), B @ np.array(d, float)])  # rows
            self.prog['W'].write(Wc.T.astype('f4').tobytes())   # GLSL mat3 is column-major
            self.prog['MR'].write(np.eye(3, dtype=np.float32).tobytes())
            self.prog['MT'].value = (0.0, 0.0, 0.0)
            for vao, textured in ([] if only_models else self.batches + [self.far_land]):
                self.prog['textured'].value = 1 if textured else 0
                vao.render()
            for m in getattr(self, 'models', {}).values():
                if m['shown']:
                    self.prog['MR'].write(m['R'].T.copy().tobytes())   # GLSL mat3 is column-major
                    self.prog['MT'].value = tuple(float(x) for x in m['t'])
                    self.prog['textured'].value = 0
                    m['vao'].render()

    def _fish(self, cam, fbo, viewport, size=None):
        import moderngl
        ctx = self.ctx
        fbo.use()
        ctx.viewport = viewport
        ctx.disable(moderngl.DEPTH_TEST)
        w, h = size or (self.w, self.h)
        sw, sh = self.storage
        sx, sy = w / sw, h / sh
        # f is per picture width; storage pixels are (4:3 picture) / (720x480): non-square
        fx = cam.f * sw * sx
        fy = cam.f * sw * sx * (sh / sw) * cam.aspect
        self.fish['fxy'].value = (fx, fy)
        self.fish['cxy'].value = (cam.cx * w, cam.cy * h)
        self.fish['k1'].value = cam.k1
        self.fish['k2'].value = cam.k2
        self.fish['size'].value = (float(w), float(h))
        # GLSL mat3 is column-major: columns dir, right, down
        self.fish['faces'].write(np.array(FACES, 'f4').ravel().tobytes())
        self.atlas.use(0)
        self.fish['atlas'].value = 0
        self.quad.render(moderngl.TRIANGLE_STRIP)

    def render_rgb(self, pos, q, cam, only_models=False):
        """the view; only_models: the placed models alone, on black"""
        self._cube(pos, q, cam, only_models)
        self._fish(cam, self.fbo_out, (0, 0, self.w, self.h))
        img = np.frombuffer(self.fbo_out.read(components=3), np.uint8).reshape(self.h, self.w, 3)[::-1]
        self.last = img.astype(np.float32) / 255.0
        self.sky_share = float(np.mean(np.abs(self.last - np.array(self.sky, np.float32)).max(2) < 0.03))
        return self.last

    def render_batch(self, poses, cam, only_models=True, size=None):
        """many views at once, read back together (a render's cost is mostly its round trip):
        poses [(pos, q)] -> uint8 array (n, h, w, 3); size: (w, h) other than the renderer's"""
        w, h = size or (self.w, self.h)
        cols = 8
        n = len(poses)
        if n > cols * 16:
            return np.concatenate([self.render_batch(poses[i:i + cols * 16], cam, only_models, size)
                                   for i in range(0, n, cols * 16)])
        need = (n + cols - 1) // cols
        rows = next(r_ for r_ in (1, 2, 4, 8, 16) if r_ >= need)
        # one framebuffer per shape, kept: making one per call leaks GPU memory until the
        # driver drops the device (seen after half an hour of tracking)
        self._batch = getattr(self, '_batch', {})
        key = (rows, w, h)
        if key not in self._batch:
            tex = self.ctx.texture((w * cols, h * rows), 3)
            self._batch[key] = (tex, self.ctx.framebuffer([tex]))
        fbo = self._batch[key][1]
        for i, (pos, q) in enumerate(poses):
            self._cube(pos, q, cam, only_models)
            r, c = divmod(i, cols)
            self._fish(cam, fbo, (c * w, r * h, w, h), (w, h))
        nr = (n + cols - 1) // cols
        buf = np.frombuffer(fbo.read(components=3, viewport=(0, 0, w * cols, h * nr)), np.uint8).reshape(h * nr, w * cols, 3)
        out = np.empty((n, h, w, 3), np.uint8)
        for i in range(n):
            r, c = divmod(i, cols)
            out[i] = buf[r * h:(r + 1) * h, c * w:(c + 1) * w][::-1]
        return out
