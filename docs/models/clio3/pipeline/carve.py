# Visual hull (splat masks) AND Poisson inside -> occupancy grid -> surface.
# usage: carve.py poisson.ply out.ply [voxel_m]
import sys, os, json, numpy as np, cv2, pycolmap, open3d as o3d
from skimage import measure
src, dst = sys.argv[1], sys.argv[2]
vox = float(sys.argv[3]) if len(sys.argv) > 3 else 0.008
a = json.load(open("align.json"))
R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
rec = pycolmap.Reconstruction("dense_closed/sparse")
ds = 4
# grid in the car frame
lo = np.array([-1.05, 0.0, -2.15]); hi = np.array([1.05, 1.75, 2.15])
dims = np.ceil((hi - lo) / vox).astype(int) + 1
gx, gy, gz = [lo[i] + vox * np.arange(dims[i]) for i in range(3)]
print("grid", dims, dims.prod() / 1e6, "M voxels")
G = np.stack(np.meshgrid(gx, gy, gz, indexing="ij"), -1).reshape(-1, 3)
alive = np.arange(len(G))
# car frame -> world (reconstruction)
Gw = lambda idx: G[idx] / s @ R + o
for k, im in enumerate(rec.images.values()):
    m = cv2.imread(f"masks_closed/{im.name.replace('.jpg', '.png')}", 0)
    if m is None: continue
    b = (m > 127).astype(np.uint8)
    # fill see-through holes (windows): everything not reachable from the border
    ff = b.copy(); h, w = b.shape
    pad = np.zeros((h + 2, w + 2), np.uint8)
    cv2.floodFill(ff, pad, (0, 0), 2)
    b = np.where(ff == 2, 0, 1).astype(np.uint8)
    b = cv2.dilate(b, np.ones((3, 3), np.uint8))
    cam = rec.cameras[im.camera_id]
    fx, fy, cx, cy = [p / ds for p in cam.params[:4]]
    T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
    Rc, t = T.rotation.matrix(), T.translation
    for c0 in range(0, len(alive), 4_000_000):
        idx = alive[c0:c0 + 4_000_000]
        C = Gw(idx) @ Rc.T + t
        u = np.round(fx * C[:, 0] / C[:, 2] + cx).astype(np.int64)
        v = np.round(fy * C[:, 1] / C[:, 2] + cy).astype(np.int64)
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h) & (C[:, 2] > 0)
        out = np.zeros(len(idx), bool)
        out[inside] = b[v[inside], u[inside]] == 0
        alive[c0:c0 + 4_000_000][out] = -1
    alive = alive[alive >= 0]
    if k % 50 == 0: print(k, len(alive))
occ = np.zeros(len(G), bool); occ[alive] = True
np.savez_compressed(dst + ".hull.npz", occ=occ.reshape(dims), lo=lo, vox=vox)
# Poisson inside test
mesh = o3d.io.read_triangle_mesh(src)
scene = o3d.t.geometry.RaycastingScene()
scene.add_triangles(o3d.t.geometry.TriangleMesh.from_legacy(mesh))
q = o3d.core.Tensor(G[alive].astype(np.float32))
ins = scene.compute_occupancy(q, nsamples=3).numpy() > 0.5
print("hull", len(alive), "hull & poisson", ins.sum())
occ[:] = False; occ[alive[ins]] = True
vol = occ.reshape(dims).astype(np.float32)
np.savez_compressed(dst + ".occ.npz", occ=occ.reshape(dims), lo=lo, vox=vox)
from scipy.ndimage import gaussian_filter; vol = gaussian_filter(vol, 0.7)  # light anti-alias
verts, faces, nrm, _ = measure.marching_cubes(np.pad(vol, 1), 0.5, spacing=(vox, vox, vox))
verts += lo - vox
mo = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces[:, ::-1]))
mo = mo.filter_smooth_taubin(10)
mo.compute_vertex_normals()
# keep the largest piece
cl, n, _ = mo.cluster_connected_triangles()
cl = np.asarray(cl); mo.remove_triangles_by_mask(cl != np.argmax(np.asarray(n))); mo.remove_unreferenced_vertices()
o3d.io.write_triangle_mesh(dst, mo)
print(mo)
