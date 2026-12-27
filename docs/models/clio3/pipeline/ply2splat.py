# Brush/3DGS .ply -> antimatter15 .splat (32 bytes a splat: xyz f32, scale
# f32 x3, rgba u8, rotation u8 x4 as w,x,y,z), moved into the car frame
# (align json), cropped around the car, the strongest splats kept.
# usage: ply2splat.py in.ply align.json out.splat [max_splats]
import sys, json, numpy as np
from scipy.spatial.transform import Rotation

src, al, dst = sys.argv[1:4]
cap = int(sys.argv[4]) if len(sys.argv) > 4 else 700000
with open(src, "rb") as f:
    props, n = [], 0
    while True:
        line = f.readline().decode().strip()
        if line.startswith("element vertex"): n = int(line.split()[2])
        elif line.startswith("property"): props.append((line.split()[2], line.split()[1]))
        elif line == "end_header": break
    types = {"float": "<f4", "double": "<f8", "uchar": "u1", "int": "<i4", "uint": "<u4"}
    dt = np.dtype([(nm, types[t]) for nm, t in props])
    v = np.frombuffer(f.read(n * dt.itemsize), dt, n)
a = json.load(open(al))
R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
xyz = np.stack([v["x"], v["y"], v["z"]], 1).astype(np.float64)
p = (xyz - o) @ R.T * s
keep = (np.abs(p[:, 0]) < 4.5) & (np.abs(p[:, 2]) < 5.5) & (p[:, 1] > -0.3) & (p[:, 1] < 3.0)
sc = np.exp(np.stack([v[f"scale_{i}"] for i in range(3)], 1)) * s
alpha = 1 / (1 + np.exp(-v["opacity"].astype(np.float64)))
keep &= alpha > 0.04
keep &= sc.max(1) < 1.0
C0 = 0.28209479177387814
rgb = np.clip(0.5 + C0 * np.stack([v[f"f_dc_{i}"] for i in range(3)], 1), 0, 1)
q = np.stack([v["rot_1"], v["rot_2"], v["rot_3"], v["rot_0"]], 1).astype(np.float64)  # x,y,z,w
q /= np.linalg.norm(q, axis=1, keepdims=True)
rot = (Rotation.from_matrix(R) * Rotation.from_quat(q)).as_quat()  # x,y,z,w in the car frame
idx = np.nonzero(keep)[0]
imp = alpha[idx] * np.prod(sc[idx], 1) ** (1 / 3)
idx = idx[np.argsort(-imp)][:cap]
out = np.zeros(len(idx), np.dtype([("p", "<f4", 3), ("s", "<f4", 3), ("c", "u1", 4), ("r", "u1", 4)]))
out["p"] = p[idx]
out["s"] = sc[idx]
out["c"][:, :3] = (rgb[idx] * 255).round()
out["c"][:, 3] = (alpha[idx] * 255).round()
r = rot[idx][:, [3, 0, 1, 2]]
r *= np.sign(r[:, :1] + 1e-12)
out["r"] = np.clip(r * 128 + 128, 0, 255).round()
out.tofile(dst)
print(f"{n} splats in, {keep.sum()} in the crop, {len(idx)} written, {out.nbytes / 1e6:.1f} MB")
