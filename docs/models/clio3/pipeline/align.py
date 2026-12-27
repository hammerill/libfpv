# Similarity transform from the reconstruction to the car's frame:
# metres, glTF axes (+Y up, +Z forward = the nose, +X left), origin on the
# ground under the middle of the car's bounding box.
# Scale: the berline's length, 4.032 m (Wikipedia: 4032 x 1720 x 1497 mm,
# wheelbase 2575 mm); width and height are checks.
# usage: align.py points.ply|sparse_dir out.json
import sys, json, numpy as np
LENGTH, WIDTH, HEIGHT = 4.032, 1.720, 1.497

def load(path):
    if path.endswith(".ply"):
        import open3d as o3d
        return np.asarray(o3d.io.read_point_cloud(path).points)
    import pycolmap
    r = pycolmap.Reconstruction(path)
    return np.array([p.xyz for p in r.points3D.values()])

def cams(sparse):
    import pycolmap
    r = pycolmap.Reconstruction(sparse)
    return np.array([im.projection_center() for im in r.images.values()])

P = load(sys.argv[1])
C = cams("sparse/0") if len(sys.argv) < 4 else cams(sys.argv[3])
# rough up: the cameras orbit at roughly one height, so their plane's normal
c0 = C.mean(0)
_, _, vt = np.linalg.svd(C - c0)
up = vt[2]
# the car sits where the orbit's centre is; the ground is below the cameras
rng = np.random.default_rng(0)
orbit_r = np.median(np.linalg.norm((C - c0) - np.outer((C - c0) @ up, up), axis=1))
near = P[np.linalg.norm((P - c0) - np.outer((P - c0) @ up, up), axis=1) < orbit_r * 1.6]
if np.median((near - c0) @ up) > 0: up = -up  # the points (car, ground) are below the cameras
# ground: RANSAC plane among points in a ring around the car
d = np.linalg.norm((near - c0) - np.outer((near - c0) @ up, up), axis=1)
ring = near[(d > orbit_r * 0.6) & (d < orbit_r * 1.5)]
best = (0, None)
for _ in range(3000):
    s = ring[rng.choice(len(ring), 3, replace=False)]
    n = np.cross(s[1] - s[0], s[2] - s[0])
    if np.linalg.norm(n) < 1e-9: continue
    n /= np.linalg.norm(n)
    if abs(n @ up) < 0.9: continue
    inl = np.abs((ring - s[0]) @ n) < orbit_r * 0.005
    if inl.sum() > best[0]: best = (inl.sum(), (n, s[0]))
n, p0 = best[1]
pts = ring[np.abs((ring - p0) @ n) < orbit_r * 0.008]
cen = pts.mean(0)
n = np.linalg.svd(pts - cen)[2][2]
if n @ up < 0: n = -n
up, ground = n, cen
h = (near - ground) @ up
car = near[(h > orbit_r * 0.03) & (h < orbit_r * 0.8)]
car = car[np.linalg.norm((car - c0) - np.outer((car - c0) @ up, up), axis=1) < orbit_r * 0.75]
# drop floating noise: keep points with enough neighbours
import open3d as o3d
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(car))
pc, _ = pc.remove_radius_outlier(nb_points=int(sys.argv[4]) if len(sys.argv) > 4 else 12, radius=orbit_r * 0.02)
car = np.asarray(pc.points)
print(len(car), "car points")
# heading: the footprint's long axis
flat = car - np.outer((car - ground) @ up, up)
m = np.median(flat, 0)
cov = np.cov((flat - m).T)
w, v = np.linalg.eigh(cov)
fwd = v[:, 2] - up * (v[:, 2] @ up)
fwd /= np.linalg.norm(fwd)
def extent(axis, pts, lo=0.3, hi=99.7):
    t = (pts - m) @ axis
    return np.percentile(t, lo), np.percentile(t, hi)
z0, z1 = extent(fwd, car)
hgt = (car - ground) @ up
zz = (car - m) @ fwd
L = z1 - z0
front = np.percentile(hgt[zz > z1 - 0.25 * L], 95)
back = np.percentile(hgt[zz < z0 + 0.25 * L], 95)
if front > back:  # the high end is the rear (roof over the hatch)
    fwd = -fwd
    z0, z1 = -z1, -z0
left = np.cross(up, fwd)
x0, x1 = extent(left, car)
H = np.percentile(hgt, 99.7)
scale = LENGTH / (z1 - z0)
origin = ground + up * ((m - ground) @ up) * 0 + fwd * 0
origin = m - up * ((m - ground) @ up) + fwd * (z0 + z1) / 2 + left * (x0 + x1) / 2
R = np.stack([left, up, fwd])  # rows: car X, Y, Z
print(f"length {L:.4f} units -> scale {scale:.5f} m/unit")
print(f"width {(x1 - x0) * scale:.3f} m (spec {WIDTH}, mirrors excluded in spec)")
print(f"height {H * scale:.3f} m (spec {HEIGHT})")
json.dump({"scale": scale, "R": R.tolist(), "origin": origin.tolist()}, open(sys.argv[2], "w"), indent=1)
