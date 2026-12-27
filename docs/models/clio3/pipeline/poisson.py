# Screened Poisson surface from the dense car points (car frame), trimmed
# where the point density is low (far from any point).
import sys, json, numpy as np, open3d as o3d
d = np.load("car_dense.npz"); a = json.load(open("align.json"))
R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
P = (d["xyz"].astype(np.float64) - o) @ R.T * s
N = d["nrm"].astype(np.float64) @ R.T
keep = (np.abs(P[:, 0]) < 1.1) & (np.abs(P[:, 2]) < 2.2) & (P[:, 1] > 0.02) & (P[:, 1] < 1.62)
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[keep]))
pc.normals = o3d.utility.Vector3dVector(N[keep])
pc.colors = o3d.utility.Vector3dVector(d["rgb"][keep] / 255.0)
pc, _ = pc.remove_statistical_outlier(20, 2.0)
print(pc)
depth = int(sys.argv[1]) if len(sys.argv) > 1 else 10
m, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=depth, scale=1.1, linear_fit=True, n_threads=4)
dens = np.asarray(dens)
np.save(f"poisson{depth}_density.npy", dens)
o3d.io.write_triangle_mesh(f"poisson{depth}.ply", m)
print(m, np.percentile(dens, [1, 5, 25, 50]))
