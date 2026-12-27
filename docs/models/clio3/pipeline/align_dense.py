# Refine align.json with the dense car points: heading, then scale from the
# bumper-to-bumper length (4.032 m). Prints width (body, below the mirrors),
# height (roof, without the antenna) and the wheelbase as checks.
# usage: align_dense.py car_dense.npz align_in.json align_out.json
import sys, json, numpy as np, open3d as o3d
d = np.load(sys.argv[1]); a = json.load(open(sys.argv[2]))
R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
P = (d["xyz"].astype(np.float64) - o) @ R.T * s
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
pc, _ = pc.remove_statistical_outlier(20, 2.0)
P = np.asarray(pc.points)
for it in range(3):
    body = P[(P[:, 1] > 0.35) & (P[:, 1] < 0.9)]  # below the windows, above the wheels' bottom
    # heading: symmetric sides -> the yaw that makes x extents straight along z
    xz = body[:, [0, 2]] - np.median(body[:, [0, 2]], 0)
    w, v = np.linalg.eigh(np.cov(xz.T))
    ax = v[:, 1] if abs(v[1, 1]) > abs(v[0, 1]) else v[:, 0]  # the long axis (mostly z)
    yaw = np.arctan2(ax[0], ax[1])
    if abs(yaw) > np.pi / 2: yaw -= np.sign(yaw) * np.pi
    c, sn = np.cos(-yaw), np.sin(-yaw)
    Ry = np.array([[c, 0, sn], [0, 1, 0], [-sn, 0, c]])
    P = P @ Ry.T
    R = Ry @ R
    print(f"iter {it}: yaw correction {np.degrees(yaw):.2f} deg")
# extents
bump = P[(P[:, 1] > 0.25) & (P[:, 1] < 0.75)]
z0, z1 = np.percentile(bump[:, 2], [0.02, 99.98])
side = P[(P[:, 1] > 0.3) & (P[:, 1] < 0.85)]
x0, x1 = np.percentile(side[:, 0], [0.05, 99.95])
L = z1 - z0
k = 4.032 / L
# centre the box
shift = np.array([(x0 + x1) / 2, 0, (z0 + z1) / 2])
P = (P - shift) * k
roof = P[(np.abs(P[:, 0]) < 0.45) & (P[:, 2] > -0.8) & (P[:, 2] < 0.6)]
H = np.percentile(roof[:, 1], 99.7)
W = (x1 - x0) * k
# wheelbase: the wheel arches' tops at the sides
low = P[(P[:, 1] > 0.05) & (P[:, 1] < 0.45) & (np.abs(P[:, 0]) > 0.6)]
hist, edges = np.histogram(low[:, 2], bins=200, range=(-2.1, 2.1))
print(f"length {L * s:.3f} -> scale x{k:.4f}; width {W:.3f} (spec 1.720); roof height {H:.3f} (spec 1.497)")
s2 = s * k
o2 = o + (R.T @ shift) / s
json.dump({"scale": s2, "R": R.tolist(), "origin": o2.tolist()}, open(sys.argv[3], "w"), indent=1)
np.save(sys.argv[3].replace(".json", "_pts.npy"), P.astype(np.float32))
