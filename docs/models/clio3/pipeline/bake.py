# Bake a texture for a mesh in the car frame from the undistorted frames.
# Unwraps with xatlas (unless the input .npz already has uv), rasterises
# every texel to its 3D point, then for each view: depth test by ray casting
# the mesh, project, accumulate colour weighted by how frontal and close the
# view is (best views dominate: w = cos^4 / d^2).
# usage: bake.py mesh.(ply|npz) dense_dir out_prefix [tex_size] [images_dir]
# writes out_prefix.npz (pos, nrm, uv, idx) and out_prefix.jpg
import sys, os, json, numpy as np, cv2, pycolmap, open3d as o3d
src, dense, out = sys.argv[1:4]
TS = int(sys.argv[4]) if len(sys.argv) > 4 else 4096
imgdir = sys.argv[5] if len(sys.argv) > 5 else os.path.join(dense, "images")
a = json.load(open("align.json")); R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
K, LIFT = 2.575 / 2.599, 0.022
to_world = lambda p: ((p - [0, LIFT, 0]) / (K * s)) @ R + o
if src.endswith(".npz"):
    d = np.load(src); V, F, UV = d["pos"], d["idx"], d["uv"]
else:
    import xatlas
    m = o3d.io.read_triangle_mesh(src)
    V0, F0 = np.asarray(m.vertices, np.float32), np.asarray(m.triangles, np.uint32)
    atlas = xatlas.Atlas()
    atlas.add_mesh(V0, F0)
    po = xatlas.PackOptions(); po.resolution = TS; po.padding = 4; po.bilinear = True
    atlas.generate(pack_options=po)
    vmap, F, UV = atlas[0]
    V = V0[vmap]
    print("unwrapped", len(V), "verts", atlas.utilization)
F = F.astype(np.int64)
# vertex normals
fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
N = np.zeros_like(V); np.add.at(N, F.ravel(), np.repeat(fn, 3, 0)); N /= np.linalg.norm(N, axis=1, keepdims=True) + 1e-12
# rasterise texels
tex_pos = np.zeros((TS * TS, 3), np.float32); tex_nrm = np.zeros((TS * TS, 3), np.float32); has = np.zeros(TS * TS, bool)
P2 = UV * TS - 0.5
for f0 in range(0, len(F), 20000):
    ff = F[f0:f0 + 20000]
    a2, b2, c2 = P2[ff[:, 0]], P2[ff[:, 1]], P2[ff[:, 2]]
    lo = np.floor(np.minimum(np.minimum(a2, b2), c2)).astype(int) - 1
    hi = np.ceil(np.maximum(np.maximum(a2, b2), c2)).astype(int) + 1
    for k in range(len(ff)):
        x0, y0 = np.clip(lo[k], 0, TS - 1); x1, y1 = np.clip(hi[k], 0, TS - 1)
        xs, ys = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
        px, py = xs.ravel(), ys.ravel()
        A, B, C = a2[k], b2[k], c2[k]
        den = (B[1] - C[1]) * (A[0] - C[0]) + (C[0] - B[0]) * (A[1] - C[1])
        if abs(den) < 1e-12: continue
        l1 = ((B[1] - C[1]) * (px - C[0]) + (C[0] - B[0]) * (py - C[1])) / den
        l2 = ((C[1] - A[1]) * (px - C[0]) + (A[0] - C[0]) * (py - C[1])) / den
        l3 = 1 - l1 - l2
        e = -0.6 / max(1.0, np.sqrt(abs(den)))  # include edge texels (dilation for filtering)
        ok = (l1 >= e) & (l2 >= e) & (l3 >= e)
        if not ok.any(): continue
        i = (py[ok] * TS + px[ok])
        f = ff[k]
        tex_pos[i] = l1[ok, None] * V[f[0]] + l2[ok, None] * V[f[1]] + l3[ok, None] * V[f[2]]
        tex_nrm[i] = l1[ok, None] * N[f[0]] + l2[ok, None] * N[f[1]] + l3[ok, None] * N[f[2]]
        has[i] = True
idx = np.nonzero(has)[0]
print("texels", len(idx))
Pw = to_world(tex_pos[idx].astype(np.float64))
Nw = tex_nrm[idx].astype(np.float64) @ R  # car -> world rotation (R rows are car axes)
Nw /= np.linalg.norm(Nw, axis=1, keepdims=True) + 1e-12
acc = np.zeros((len(idx), 3)); wsum = np.zeros(len(idx))
best = np.zeros(len(idx))
scene = o3d.t.geometry.RaycastingScene()
scene.add_triangles(o3d.core.Tensor(to_world(V.astype(np.float64)).astype(np.float32)), o3d.core.Tensor(F.astype(np.uint32)))
rec = pycolmap.Reconstruction(os.path.join(dense, "sparse"))
DS = 2
for n_, im in enumerate(rec.images.values()):
    img = cv2.imread(os.path.join(imgdir, im.name))
    if img is None: continue
    cam = rec.cameras[im.camera_id]
    fx, fy, cx, cy = [p / DS for p in cam.params[:4]]
    W, H = cam.width // DS, cam.height // DS
    img = cv2.resize(img, (W, H), interpolation=cv2.INTER_AREA).astype(np.float32)
    T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
    Rc, t = T.rotation.matrix(), T.translation
    C = Pw @ Rc.T + t
    z = C[:, 2]
    u = fx * C[:, 0] / z + cx; v = fy * C[:, 1] / z + cy
    ok = (z > 0.1) & (u >= 0) & (u < W - 1) & (v >= 0) & (v < H - 1)
    camc = -Rc.T @ t
    view = camc - Pw[ok]; dist = np.linalg.norm(view, axis=1); view /= dist[:, None]
    cosv = np.einsum("ij,ij->i", view, Nw[ok])
    ok2 = cosv > 0.15
    sel = np.nonzero(ok)[0][ok2]
    if not len(sel): continue
    # occlusion: cast from the camera to the texel, hit distance must match
    rays = np.concatenate([np.repeat(camc[None], len(sel), 0), -view[ok2]], 1).astype(np.float32)
    hit = scene.cast_rays(o3d.core.Tensor(rays))["t_hit"].numpy()
    vis = np.abs(hit - dist[ok2]) < 0.015
    sel = sel[vis]; cv_ = cosv[ok2][vis]; dd = dist[ok2][vis]
    # bilinear sample
    uu, vv = u[sel], v[sel]
    x0 = np.floor(uu).astype(int); y0 = np.floor(vv).astype(int); fx_ = (uu - x0)[:, None]; fy_ = (vv - y0)[:, None]
    col = ((img[y0, x0] * (1 - fx_) + img[y0, x0 + 1] * fx_) * (1 - fy_) + (img[y0 + 1, x0] * (1 - fx_) + img[y0 + 1, x0 + 1] * fx_) * fy_)
    w = cv_ ** 4 / dd ** 2
    acc[sel] += w[:, None] * col; wsum[sel] += w
    if n_ % 50 == 0: print(n_, len(sel))
tex = np.full((TS * TS, 3), 128, np.float32)
okt = wsum > 0
tex[idx[okt]] = acc[okt] / wsum[okt, None]
tex = tex.reshape(TS, TS, 3)
# fill empty texels by dilation (no seams when filtered)
filled = np.zeros(TS * TS, bool); filled[idx[okt]] = True; filled = filled.reshape(TS, TS)
t8 = np.clip(tex, 0, 255).astype(np.uint8)
t8 = cv2.inpaint(t8, (~filled).astype(np.uint8) * 255, 3, cv2.INPAINT_TELEA) if (~filled).any() and TS <= 2048 else t8
for _ in range(8):
    dil = cv2.dilate(t8, np.ones((3, 3), np.uint8)); t8 = np.where(filled[..., None], t8, dil)
    filled = cv2.dilate(filled.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
cv2.imwrite(out + ".jpg", t8, [cv2.IMWRITE_JPEG_QUALITY, 92])
np.savez(out + ".npz", pos=V, nrm=N, uv=UV, idx=F, seen=np.bincount(F.ravel(), minlength=len(V)))
np.save(out + ".coverage.npy", okt.reshape(-1) if False else np.isin(np.arange(TS * TS), idx[okt]).reshape(TS, TS))
print("done", okt.mean())
