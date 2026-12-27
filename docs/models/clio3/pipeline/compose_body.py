# Body occupancy: the visual hull where the body is convex (exact there,
# flush glass, no paint noise), hull AND Poisson in the wheel wells, a flat
# floor at the ride height, the tyres cut out (separate meshes).
# Output: the body surface in the final car frame (wheelbase-scaled, tyres
# on y = 0), and wheels.json.
# usage: compose_body.py out.ply sigma
import sys, json, numpy as np, open3d as o3d
from scipy.ndimage import gaussian_filter
from skimage import measure
out, sig = sys.argv[1], float(sys.argv[2])
H = np.load("carved.ply.hull.npz"); P = np.load("carved.ply.occ.npz")
hull, both = H["occ"], P["occ"]  # both = hull & poisson
lo, vox = H["lo"], float(H["vox"])
nx, ny, nz = hull.shape
x = lo[0] + vox * np.arange(nx); y = lo[1] + vox * np.arange(ny); z = lo[2] + vox * np.arange(nz)
X, Y, Z = np.meshgrid(x, y, z, indexing="ij")
K = 2.575 / 2.599          # wheelbase scale (measured hub centres -> spec)
LIFT = 0.022               # tyres sat ~2 cm into the soft ground
WZ = {"rear": -1.4035, "front": 1.1955}   # hub centres (scan frame)
WY = 0.2675                # hub height (scan frame) = 0.287 m real
TYRE_R = 0.297 / K         # 165/65 R15
wheelzone = np.zeros(hull.shape, bool)
tyre = np.zeros(hull.shape, bool)
for zc in WZ.values():
    rr = np.hypot(Y - WY, Z - zc)
    wheelzone |= (rr < 0.43) & (np.abs(X) > 0.38)
    tyre |= (rr < TYRE_R + 0.012) & (np.abs(X) > 0.56) & (np.abs(X) < 0.92)
floor = Y > 0.098           # ~12 cm real ground clearance
occ = np.where(wheelzone | (Y < 0.30), both, hull) & floor & ~tyre
occ = 0.5 * (occ.astype(np.float32) + occ[::-1].astype(np.float32))  # left/right average
vol = gaussian_filter(occ, sig)
verts, faces, _, _ = measure.marching_cubes(np.pad(vol, 2), 0.5, spacing=(vox, vox, vox))
verts += lo - 2 * vox
verts = verts * K + np.array([0, LIFT, 0])
m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(verts), o3d.utility.Vector3iVector(faces[:, ::-1]))
m = m.filter_smooth_taubin(15)
cl, n, _ = m.cluster_connected_triangles()
cl = np.asarray(cl); m.remove_triangles_by_mask(cl != np.argmax(np.asarray(n))); m.remove_unreferenced_vertices()
m.compute_vertex_normals()
o3d.io.write_triangle_mesh(out, m)
V = np.asarray(m.vertices)
print(m, "length", np.ptp(V[:, 2]), "height", V[:, 1].max(), "width@0.5-0.7",
      np.ptp(V[(V[:, 1] > 0.5) & (V[:, 1] < 0.7)][:, 0]))
json.dump({"radius": 0.297, "width": 0.165, "track": 1.47, "hub_y": WY * K + LIFT,
           "front_z": WZ["front"] * K, "rear_z": WZ["rear"] * K}, open("wheels.json", "w"), indent=1)
