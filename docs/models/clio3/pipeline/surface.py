# occupancy grid (carve.py's .occ.npz) -> smooth surface
# usage: surface.py occ.npz out.ply sigma_voxels taubin_iters
import sys, numpy as np, open3d as o3d
from scipy.ndimage import gaussian_filter
from skimage import measure
d = np.load(sys.argv[1]); out = sys.argv[2]; sig = float(sys.argv[3]); it = int(sys.argv[4])
vox, lo = float(d["vox"]), d["lo"]
occ = d["occ"].astype(np.float32)
sym = len(sys.argv) > 5 and sys.argv[5] == "sym"
if sym:
    # average with the left-right mirror (x = 0 is the car's centre plane):
    # x grid is lo_x + vox*i, symmetric when lo_x = -hi_x
    occ = 0.5 * (occ + occ[::-1])
vol = gaussian_filter(occ, sig)
verts, faces, _, _ = measure.marching_cubes(np.pad(vol, 2), 0.5, spacing=(vox, vox, vox))
verts += lo - 2 * vox
m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces[:, ::-1]))
if it: m = m.filter_smooth_taubin(it)
cl, n, _ = m.cluster_connected_triangles()
cl = np.asarray(cl); m.remove_triangles_by_mask(cl != np.argmax(np.asarray(n))); m.remove_unreferenced_vertices()
m.compute_vertex_normals()
o3d.io.write_triangle_mesh(out, m); print(m)
