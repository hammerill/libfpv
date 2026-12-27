# Crop an OpenMVS dense cloud (.ply with view_indices/view_weights lists) to
# a box in the car frame, keeping the per-point views ReconstructMesh needs.
# usage: crop_dense.py in.ply align.json out.ply  [xhalf zhalf ymin ymax]
import sys, json, numpy as np
src, al, dst = sys.argv[1:4]
xh, zh, y0, y1 = map(float, sys.argv[4:8]) if len(sys.argv) > 4 else (1.35, 2.45, 0.025, 1.8)
data = np.fromfile(src, np.uint8)
end = data[:4096].tobytes().find(b"end_header\n") + len(b"end_header\n")
header = data[:end].tobytes()
n = int(header.split(b"element vertex ")[1].split(b"\n")[0])
body = data[end:]
# offsets: each record is 27 bytes (xyz rgb nxyz), count, count*u32, count, count*f32
off = np.empty(n, np.int64)
o = 0
for i in range(n):
    off[i] = o
    o += 29 + 8 * int(body[o + 27])
idx = off[:, None] + np.arange(12)[None, :]
xyz = body[idx].view(np.float32).reshape(n, 3).astype(np.float64)
a = json.load(open(al))
R, org, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
p = (xyz - org) @ R.T * s
keep = (np.abs(p[:, 0]) < xh) & (np.abs(p[:, 2]) < zh) & (p[:, 1] > y0) & (p[:, 1] < y1)
k = np.nonzero(keep)[0]
lens = 29 + 8 * body[off[k] + 27].astype(np.int64)
out = bytearray(header.replace(f"element vertex {n}".encode(), f"element vertex {len(k)}".encode()))
parts = [body[off[j]:off[j] + l] for j, l in zip(k, lens)]
with open(dst, "wb") as f:
    f.write(out)
    f.write(np.concatenate(parts).tobytes())
print(n, "points,", len(k), "kept")
