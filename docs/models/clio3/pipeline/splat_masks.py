# Car masks for every undistorted camera, rendered from the splat cropped to
# the car (alpha only: order-independent, 1 - prod(1 - a*G)).
# usage: splat_masks.py splat.ply align.json dense_dir out_dir [downscale]
import sys, os, json, numpy as np, pycolmap, cv2
src, al, dense, out = sys.argv[1:5]
ds = int(sys.argv[5]) if len(sys.argv) > 5 else 4
os.makedirs(out, exist_ok=True)
with open(src, "rb") as f:
    props, n = [], 0
    while True:
        line = f.readline().decode().strip()
        if line.startswith("element vertex"): n = int(line.split()[2])
        elif line.startswith("property"): props.append(line.split()[2])
        elif line == "end_header": break
    v = np.frombuffer(f.read(n * 4 * len(props)), np.dtype([(p, "<f4") for p in props]), n)
a = json.load(open(al))
R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
X = np.stack([v["x"], v["y"], v["z"]], 1).astype(np.float64)
Pc = (X - o) @ R.T * s
alpha = 1 / (1 + np.exp(-v["opacity"].astype(np.float64)))
car = (np.abs(Pc[:, 0]) < 0.98) & (np.abs(Pc[:, 2]) < 2.12) & (Pc[:, 1] > 0.035) & (Pc[:, 1] < 1.75) & (alpha > 0.02)
X, alpha = X[car], alpha[car]
sc = np.exp(np.stack([v[f"scale_{i}"] for i in range(3)], 1)[car].astype(np.float64))
q = np.stack([v["rot_0"], v["rot_1"], v["rot_2"], v["rot_3"]], 1)[car].astype(np.float64)
q /= np.linalg.norm(q, axis=1, keepdims=True)
w, x, y, z = q.T
Rq = np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
               2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
               2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)
M = Rq * sc[:, None, :]
Sig = M @ M.transpose(0, 2, 1)
print(len(X), "car splats")
rec = pycolmap.Reconstruction(os.path.join(dense, "sparse"))
for im in rec.images.values():
    cam = rec.cameras[im.camera_id]
    fx, fy, cx, cy = cam.params[:4] if len(cam.params) >= 4 else (cam.params[0], cam.params[0], cam.params[1], cam.params[2])
    W, H = cam.width // ds, cam.height // ds
    fx, fy, cx, cy = fx / ds, fy / ds, cx / ds, cy / ds
    T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
    Rc = T.rotation.matrix(); t = T.translation
    C = X @ Rc.T + t
    zc = C[:, 2]
    ok = zc > 0.05
    Cc, Sg, al_ = C[ok], Sig[ok], alpha[ok]
    zc = Cc[:, 2]
    J = np.zeros((len(Cc), 2, 3))
    J[:, 0, 0] = fx / zc; J[:, 0, 2] = -fx * Cc[:, 0] / zc ** 2
    J[:, 1, 1] = fy / zc; J[:, 1, 2] = -fy * Cc[:, 1] / zc ** 2
    T2 = J @ Rc[None]
    S2 = T2 @ Sg @ T2.transpose(0, 2, 1)
    S2[:, 0, 0] += 0.3; S2[:, 1, 1] += 0.3
    u = fx * Cc[:, 0] / zc + cx; vv = fy * Cc[:, 1] / zc + cy
    det = S2[:, 0, 0] * S2[:, 1, 1] - S2[:, 0, 1] ** 2
    ia, ib, ic = S2[:, 1, 1] / det, -S2[:, 0, 1] / det, S2[:, 0, 0] / det
    rad = np.ceil(3 * np.sqrt(np.maximum(S2[:, 0, 0], S2[:, 1, 1]))).astype(int)
    keep = (u + rad >= 0) & (u - rad < W) & (vv + rad >= 0) & (vv - rad < H) & (rad < 60)
    logT = np.zeros(H * W)
    # bucket by radius so each bucket is one vectorized stamp
    for r in np.unique(rad[keep]):
        sel = np.nonzero(keep & (rad == r))[0]
        dx, dy = np.meshgrid(np.arange(-r, r + 1), np.arange(-r, r + 1))
        dx, dy = dx.ravel(), dy.ravel()
        for c0 in range(0, len(sel), max(1, 400000 // len(dx))):
            ss = sel[c0:c0 + max(1, 400000 // len(dx))]
            px = np.round(u[ss])[:, None] + dx[None]; py = np.round(vv[ss])[:, None] + dy[None]
            ddx = px - u[ss][:, None]; ddy = py - vv[ss][:, None]
            pw = -0.5 * (ia[ss][:, None] * ddx * ddx + 2 * ib[ss][:, None] * ddx * ddy + ic[ss][:, None] * ddy * ddy)
            a2 = np.minimum(0.99, al_[ss][:, None] * np.exp(pw))
            inb = (px >= 0) & (px < W) & (py >= 0) & (py < H) & (a2 > 1 / 255)
            np.add.at(logT, (py[inb] * W + px[inb]).astype(np.int64), np.log1p(-a2[inb]))
    mask = (1 - np.exp(logT)).reshape(H, W)
    cv2.imwrite(os.path.join(out, im.name.replace(".jpg", ".png")), (mask * 255).astype(np.uint8))
print("done")
