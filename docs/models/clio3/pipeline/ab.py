# A/B against the video frames, through the lens (iPhone 13 Pro, 27 mm-eq
# main camera: COLMAP's OPENCV model, f ~ 3165 px at 4K, k1/k2/p1/p2).
# usage: ab.py model.glb frames_dir out_dir name1 name2 ... [--open]
# For each frame: render the model from that frame's solved camera with no
# distortion, then distort the render with the lens model so it lines up
# with the original (distorted) frame; writes frame | model | blend | edges.
import sys, os, json, subprocess, numpy as np, cv2, pycolmap
args = [a for a in sys.argv[1:] if a != "--open"]
OPEN = "--open" in sys.argv
model, frames, out = args[:3]; names = args[3:]
os.makedirs(out, exist_ok=True)
a = json.load(open("align.json")); R, o, s = np.array(a["R"]), np.array(a["origin"]), a["scale"]
K = 2.575 / 2.599
rec = pycolmap.Reconstruction("sparse/0")
byname = {im.name: im for im in rec.images.values()}
DS = 4  # render at 960x540
cams, lens = [], {}
for n in names:
    im = byname[n]; cam = rec.cameras[im.camera_id]
    p = cam.params  # OPENCV: fx fy cx cy k1 k2 p1 p2
    T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
    Rc, t = T.rotation.matrix(), T.translation
    Cw = -Rc.T @ t
    Cc = (R @ (Cw - o)) * s * K + [0, 0.022, 0]
    Rcar = Rc @ R.T  # car -> camera (rotation only; scale doesn't change directions)
    w, h = cam.width // DS, cam.height // DS
    cams.append(dict(name=n[:-4], w=w, h=h, fx=p[0] / DS, fy=p[1] / DS, cx=p[2] / DS, cy=p[3] / DS, C=Cc.tolist(),
                     R=Rcar.tolist()))
    lens[n[:-4]] = (p, cam.model.name if hasattr(cam.model, "name") else str(cam.model))
json.dump(cams, open(f"{out}/cams.json", "w"))
subprocess.run(["blender", "-b", "-P", "scripts/ab_render.py", "--", model, f"{out}/cams.json", out, "1" if OPEN else "0"],
               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
rows = []
for c in cams:
    p, mname = lens[c["name"]]
    w, h = c["w"], c["h"]
    Kd = np.array([[p[0] / DS, 0, p[2] / DS], [0, p[1] / DS, p[3] / DS], [0, 0, 1]])
    dist = np.array(p[4:8]) if len(p) >= 8 else np.zeros(4)
    # for every pixel of the distorted frame, where it is in the pinhole render
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    pts = np.stack([uu.ravel(), vv.ravel()], 1).reshape(-1, 1, 2)
    und = cv2.undistortPoints(pts, Kd, dist, P=Kd).reshape(h, w, 2)
    ren = cv2.imread(f"{out}/{c['name']}.png", cv2.IMREAD_UNCHANGED)
    ren = cv2.remap(ren, und[..., 0], und[..., 1], cv2.INTER_LINEAR, borderValue=(0, 0, 0, 0))
    fr = cv2.resize(cv2.imread(os.path.join(frames, c["name"] + ".jpg")), (w, h), interpolation=cv2.INTER_AREA)
    al = ren[..., 3:4].astype(np.float32) / 255
    comp = (fr * (1 - al) + ren[..., :3] * al).astype(np.uint8)
    blend = (fr * (1 - 0.5 * al) + ren[..., :3] * 0.5 * al).astype(np.uint8)
    # silhouette of the model (green) over the frame's own edges
    edges = cv2.Canny(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY), 40, 110)
    sil = cv2.morphologyEx((al[..., 0] > 0.5).astype(np.uint8), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    ov = (fr * 0.6).astype(np.uint8); ov[edges > 0] = (255, 255, 255); ov[sil > 0] = (0, 255, 0)
    lab = lambda im_, t_: cv2.putText(im_.copy(), t_, (10, 28), 0, 0.8, (0, 255, 255), 2)
    rows.append(np.vstack([np.hstack([lab(fr, c["name"] + " video"), lab(comp, "model")]),
                           np.hstack([lab(blend, "50/50"), lab(ov, "edges + model outline")])]))
    cv2.imwrite(f"{out}/ab_{c['name']}.jpg", rows[-1], [cv2.IMWRITE_JPEG_QUALITY, 88])
print("ok", [c["name"] for c in cams], "lens", mname, np.round(p, 4).tolist())
