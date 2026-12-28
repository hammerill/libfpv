# Build docs/models/clio3/clio3.glb from the baked body (bake_body.npz/.jpg).
# Car frame (glTF): metres, +X left, +Y up, +Z nose, origin on the ground.
# usage: build_model.py out.glb
import sys, os, json, numpy as np, cv2, pycolmap, open3d as o3d
sys.path.insert(0, os.path.dirname(__file__))
from glb import Glb

OUT = sys.argv[1]
d = np.load("bake_body.npz")
V, N0, UV, F = d["pos"].astype(np.float64), d["nrm"], d["uv"], d["idx"].astype(np.int64)
TEX = cv2.imread("bake_body.jpg")
TS = TEX.shape[0]


def push_pull(img, w):
    """fill texels where w == 0 from their neighbours at every scale (no grey seams in the mipmaps)"""
    c = img.astype(np.float32) * w[..., None]
    if w.min() > 0 or min(w.shape) < 2: return c / np.maximum(w, 1e-6)[..., None]
    h2, w2 = w.shape[0] // 2, w.shape[1] // 2
    cs = c[:h2 * 2, :w2 * 2].reshape(h2, 2, w2, 2, 3).sum((1, 3))
    ws = w[:h2 * 2, :w2 * 2].reshape(h2, 2, w2, 2).sum((1, 3))
    low = push_pull(cs / np.maximum(ws, 1e-6)[..., None], (ws > 0).astype(np.float32))
    up = cv2.resize(low, (w.shape[1], w.shape[0]), interpolation=cv2.INTER_LINEAR)
    return np.where(w[..., None] > 0, c / np.maximum(w, 1e-6)[..., None], up)


COV = np.load("bake_body.coverage.npy")
TEX = np.clip(push_pull(TEX, COV.astype(np.float32)), 0, 255).astype(np.uint8)

# ---- welded topology (xatlas split vertices along UV seams) ----
key = np.round(V / 1e-5).astype(np.int64)
_, wid, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
inv = inv.ravel()
WV = V[wid]
WF = inv[F]
fn = np.cross(WV[WF[:, 1]] - WV[WF[:, 0]], WV[WF[:, 2]] - WV[WF[:, 0]])
area = np.linalg.norm(fn, axis=1) / 2
fnu = fn / (np.linalg.norm(fn, axis=1, keepdims=True) + 1e-12)
WN = np.zeros_like(WV)
np.add.at(WN, WF.ravel(), np.repeat(fn, 3, 0))
WN /= np.linalg.norm(WN, axis=1, keepdims=True) + 1e-12
C = WV[WF].mean(1)
# smooth the normals used for offsets (inner skins), so they don't spike
ue = np.unique(np.sort(np.concatenate([WF[:, [0, 1]], WF[:, [1, 2]], WF[:, [2, 0]]]), 1), axis=0)
for _ in range(25):
    acc_ = WN.copy(); np.add.at(acc_, ue[:, 0], WN[ue[:, 1]]); np.add.at(acc_, ue[:, 1], WN[ue[:, 0]])
    WN = acc_ / (np.linalg.norm(acc_, axis=1, keepdims=True) + 1e-12)
print("faces", len(F), "welded verts", len(WV))


def inpoly(px, py, poly):
    poly = np.asarray(poly)
    ins = np.zeros(len(px), bool)
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]; xj, yj = poly[j]
        c = ((yi > py) != (yj > py)) & (px < (xj - xi) * (py - yi) / (yj - yi + 1e-12) + xi)
        ins ^= c
        j = i
    return ins


# ---- texture darkness per face (glass) ----
uvc = UV[F].mean(1)
tx = np.clip((uvc[:, 0] * TS).astype(int), 0, TS - 1)
ty = np.clip((uvc[:, 1] * TS).astype(int), 0, TS - 1)
lum = cv2.cvtColor(TEX, cv2.COLOR_BGR2GRAY)[ty, tx].astype(float)

ax = np.abs(C[:, 0])
sgn = np.where(C[:, 0] >= 0, 1, -1)
# door outlines (z, y), measured on the left side's orthographic view
FD = [(0.78, 0.29), (0.78, 0.99), (0.22, 1.43), (-0.285, 1.43), (-0.285, 0.29)]
RD = [(-0.30, 0.29), (-0.30, 1.43), (-1.29, 1.43), (-1.27, 1.0), (-1.20, 0.70), (-1.08, 0.54), (-0.94, 0.44),
      (-0.88, 0.29)]
side = (ax > 0.45) & (fnu[:, 1] < 0.8)
mirror = (C[:, 2] > 0.33) & (C[:, 2] < 0.92) & (C[:, 1] > 0.84) & (C[:, 1] < 1.05) & (ax > 0.76)
mirror_cut = mirror & (ax > 0.85)  # the lump replaced by the modelled mirror
front = (side & inpoly(C[:, 2], C[:, 1], FD)) | mirror
rear = side & inpoly(C[:, 2], C[:, 1], RD) & ~front
# tailgate: the rear face between the lights, up to the roof's rear edge
zprof = np.interp(C[:, 1], [0.64, 0.70, 1.04, 1.42], [-1.96, -1.94, -1.82, -1.48])
hw = np.where(C[:, 1] >= 1.04, np.interp(C[:, 1], [1.04, 1.43], [0.68, 0.60]), 0.505)
TG = [(-0.505, 0.645), (0.505, 0.645), (0.505, 1.04), (0.68, 1.04), (0.60, 1.435), (-0.60, 1.435), (-0.68, 1.04),
      (-0.505, 1.04)]
# near the roof the surface is almost flat, so normals can't tell tailgate from roof:
# above y 1.30 the cut is the hinge line z = -1.47 instead
TGZ = -1.47
TGc = [(x_, 1.50 if y_ > 1.4 else y_) for x_, y_ in TG]
tail = inpoly(C[:, 0], C[:, 1], TGc) & (C[:, 2] < -1.35) & \
       np.where(C[:, 1] < 1.30, fnu[:, 2] < -0.15, C[:, 2] < TGZ)
# glass: dark texels in the window zones
dark = np.where(C[:, 2] > 0.15, lum < 88, lum < 75)
win_front = front & ~mirror & inpoly(C[:, 2], C[:, 1], [(0.72, 0.90), (0.20, 1.40), (-0.27, 1.40), (-0.27, 0.975)])
win_rear = rear & inpoly(C[:, 2], C[:, 1], [(-0.32, 0.985), (-0.32, 1.40), (-1.035, 1.40), (-1.035, 0.99)])
quarter = rear & inpoly(C[:, 2], C[:, 1], [(-1.035, 0.99), (-1.035, 1.40), (-1.26, 1.38), (-1.22, 0.985)])
wscreen = (C[:, 1] > 0.98) & (C[:, 2] > 0.15) & (C[:, 2] < 1.02) & (ax < 0.66) & (fnu[:, 1] > 0.2) & ~front
rglass = tail & (C[:, 1] > 1.03) & (ax < 0.66)
glass = dark & (win_front | win_rear | quarter | wscreen | rglass)

# clean the glass mask: majority over face neighbours (3 rounds)
edges = np.concatenate([WF[:, [0, 1]], WF[:, [1, 2]], WF[:, [2, 0]]])
fidx = np.tile(np.arange(len(WF)), 3)
ek = np.sort(edges, 1)
order = np.lexsort((ek[:, 1], ek[:, 0]))
eks = ek[order]; fs = fidx[order]
same = np.all(eks[1:] == eks[:-1], 1)
adj = np.stack([fs[:-1][same], fs[1:][same]], 1)  # face pairs sharing an edge
zone = win_front | win_rear | quarter | wscreen | rglass
for _ in range(4):
    g = glass.astype(float)
    s = np.zeros(len(WF)); c = np.zeros(len(WF))
    np.add.at(s, adj[:, 0], g[adj[:, 1]]); np.add.at(c, adj[:, 0], 1)
    np.add.at(s, adj[:, 1], g[adj[:, 0]]); np.add.at(c, adj[:, 1], 1)
    glass = zone & ((s + g) / (c + 1) > 0.5)

label = np.zeros(len(F), int)  # 0 body
for i, (m, sg) in enumerate([(front, 1), (front, -1), (rear, 1), (rear, -1)]):
    label[m & (sgn == sg)] = 1 + i  # 1 door_fl(+X), 2 door_fr, 3 door_rl, 4 door_rr
label[tail] = 5
for _ in range(6):  # each face takes the most common label among itself and its neighbours
    cnt = np.zeros((len(F), 6))
    np.add.at(cnt, (np.arange(len(F)), label), 1.5)
    np.add.at(cnt, (adj[:, 0], label[adj[:, 1]]), 1); np.add.at(cnt, (adj[:, 1], label[adj[:, 0]]), 1)
    label = cnt.argmax(1)
under = ((fnu[:, 1] < -0.6) & (C[:, 1] < 0.25)) | (C[:, 1] < 0.19)
if os.environ.get("DIAG"):
    for nm, z in (("win_front", win_front), ("win_rear", win_rear), ("quarter", quarter), ("wscreen", wscreen), ("rglass", rglass)):
        print(nm, z.sum(), np.percentile(lum[z], [10, 30, 50, 70, 90]).round() if z.any() else "-", glass[z].mean() if z.any() else 0)
    print("paint", np.percentile(lum[front & ~win_front & (C[:, 1] < 0.9)], [10, 50, 90]))
    img = np.zeros((900, 2300, 3), np.uint8)
    cols = np.array([[90, 90, 90], [0, 200, 0], [0, 120, 255], [255, 120, 0], [200, 0, 200], [0, 220, 220]])
    for sel, xs in ((C[:, 0] > 0, 0), (C[:, 0] <= 0, 1)):
        pass
    selL = C[:, 0] > 0
    u = (1150 - C[selL, 2] * 500).astype(int); v = (450 - (C[selL, 1] - 0.8) * 500).astype(int)
    cc = cols[label[selL]].copy(); cc[glass[selL]] = [255, 255, 255]
    img[np.clip(v, 0, 899), np.clip(u, 0, 2299)] = cc
    cv2.imwrite(os.environ["DIAG"] + "_left.png", img)
    img = np.zeros((900, 1100, 3), np.uint8); selB = C[:, 2] < -1.3
    u = (550 - C[selB, 0] * 500).astype(int); v = (450 - (C[selB, 1] - 0.8) * 500).astype(int)
    cc = cols[label[selB]].copy(); cc[glass[selB]] = [255, 255, 255]
    img[np.clip(v, 0, 899), np.clip(u, 0, 1099)] = cc
    cv2.imwrite(os.environ["DIAG"] + "_back.png", img)
    sys.exit()
# snap the vertices along each cut onto the measured outline: one clean cut
cntl = np.zeros((len(WV), 6))
for k in range(3): np.add.at(cntl, (WF[:, k], label), 1)
labs = cntl > 0


def snap(sel, poly, ia, ib):
    poly = np.asarray(poly, float); A = poly; B = np.roll(poly, -1, 0)
    pts = WV[sel][:, [ia, ib]]
    best = np.full(len(pts), 1e9); bp = pts.copy()
    for a_, b_ in zip(A, B):
        ab = b_ - a_; t = np.clip(((pts - a_) @ ab) / (ab @ ab), 0, 1)
        q = a_ + t[:, None] * ab; dd = np.linalg.norm(pts - q, axis=1)
        m = dd < best; best[m] = dd[m]; bp[m] = q[m]
    ok = best < 0.035
    idx_ = np.nonzero(sel)[0][ok]
    WV[idx_, ia] = bp[ok, 0]; WV[idx_, ib] = bp[ok, 1]
    return ok.sum()


nlab = labs.sum(1)
for lab_, poly in ((1, FD), (2, FD), (3, RD), (4, RD)):
    sel = labs[:, lab_] & labs[:, 0] & (nlab == 2)
    print("snapped", lab_, snap(sel, poly, 2, 1))
st = labs[:, 5] & labs[:, 0] & (nlab == 2)
top = st & (WV[:, 1] > 1.30) & (np.abs(WV[:, 2] - TGZ) < 0.05)
WV[top, 2] = TGZ
print("snapped tail", snap(st & ~top, TG, 0, 1), "top", top.sum())
# ---- roof geometry: seen only at grazing angles, so it came out rippled with spikes
# on its rear edge. Fit a smooth surface y = f(x, z) (robust, degree 4) and pull the
# roof's vertices onto it, fading to nothing over 8 edge hops from its border.
groof = (label == 0) & ~glass & (C[:, 1] > 1.30) & (fnu[:, 1] > 0.3) & (np.abs(C[:, 0]) < 0.66) \
        & (C[:, 2] > -1.62) & (C[:, 2] < 0.20)
rv = np.zeros(len(WV), bool); rv[WF[groof].ravel()] = True
out_ = np.zeros(len(WV), bool); out_[WF[~groof].ravel()] = True
hop = np.where(rv & ~out_, -1, 0)
for h in range(1, 9):  # graph distance from the roof's border
    nb = np.zeros(len(WV), bool)
    fr_ = hop >= 0
    nb[ue[:, 0][fr_[ue[:, 1]]]] = True; nb[ue[:, 1][fr_[ue[:, 0]]]] = True
    hop[(hop < 0) & nb] = h
hop[hop < 0] = 9
pts = WV[rv]


def feats(p_):
    x_, z_ = p_[:, 0] / 0.7, (p_[:, 2] + 0.7) / 0.9
    return np.stack([x_ ** i * z_ ** j for i in range(5) for j in range(5) if i + j <= 4], 1)


A_ = feats(pts); keep_ = np.ones(len(pts), bool)
for _ in range(6):
    coef = np.linalg.lstsq(A_[keep_], pts[keep_, 1], rcond=None)[0]
    res = pts[:, 1] - A_ @ coef
    keep_ = np.abs(res) < max(2.5 * np.std(res[keep_]), 0.004)
wgt = np.clip(hop[rv] / 8.0, 0, 1)
WV[rv, 1] += wgt * (A_ @ coef - pts[:, 1])
print("roof verts", rv.sum(), "fit rms", np.std(res[keep_]).round(4), "max move", np.abs(wgt * res).max().round(3))
fn2 = np.cross(WV[WF[:, 1]] - WV[WF[:, 0]], WV[WF[:, 2]] - WV[WF[:, 0]])
WN2 = np.zeros_like(WV); np.add.at(WN2, WF.ravel(), np.repeat(fn2, 3, 0))
WN2 /= np.linalg.norm(WN2, axis=1, keepdims=True) + 1e-12
sv = rv[inv]
N0 = N0.copy(); N0[sv] = WN2[inv][sv] * np.sign(np.einsum("ij,ij->i", WN2[inv][sv], N0[sv]))[:, None]
V = WV[inv]
print("faces: body", (label == 0).sum(), "doors", [(label == i).sum() for i in range(1, 5)], "tail", (label == 5).sum(),
      "glass", glass.sum())

# ---- licence plates: blank the characters (keep the EU band and the "17") ----
plates = [  # (face test, x range, y range)
    ((C[:, 2] < -1.85), (-0.255, 0.215), (0.415, 0.535)),
    ((C[:, 2] > 1.85), (-0.195, 0.238), (0.447, 0.543)),
]
tex = TEX.copy()
for zt, (x0, x1), (y0, y1) in plates:
    sel = np.nonzero(zt & (C[:, 0] > x0) & (C[:, 0] < x1) & (C[:, 1] > y0) & (C[:, 1] < y1))[0]
    mask = np.zeros((TS, TS), np.uint8)
    for f in sel:
        pts = (UV[F[f]] * TS).astype(np.int32)
        cv2.fillConvexPoly(mask, pts, 255)
    mask = cv2.dilate(mask, np.ones((3, 3), np.uint8))
    bg = cv2.dilate(tex, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25)))
    bg = cv2.GaussianBlur(bg, (0, 0), 6)
    tex[mask > 0] = bg[mask > 0]
    print("plate faces", len(sel))
# ---- mirror stems (|x| 0.81..0.85): black plastic, as on the car
stem = mirror & ~mirror_cut & (ax > 0.812) & (C[:, 1] > 0.86)
smask = np.zeros((TS, TS), np.uint8)
for f in np.nonzero(stem)[0]:
    cv2.fillConvexPoly(smask, (UV[F[f]] * TS).astype(np.int32), 255)
smask = cv2.dilate(smask, np.ones((3, 3), np.uint8))
tex[smask > 0] = (14, 13, 12)
print("stem faces", stem.sum())

# ---- roof: filmed only at grazing angles from hand height, so its texels swirl.
# Repaint it with its own low-frequency colour; keep the dark antenna base.
roof = (label == 0) & ~glass & (C[:, 1] > 1.36) & (fnu[:, 1] > 0.55) & (np.abs(C[:, 0]) < 0.62) \
       & (C[:, 2] > -1.56) & (C[:, 2] < 0.18)
rmask = np.zeros((TS, TS), np.uint8)
for f in np.nonzero(roof)[0]:
    cv2.fillConvexPoly(rmask, (UV[F[f]] * TS).astype(np.int32), 255)
rm = (rmask > 0).astype(np.float32)
smooth = cv2.GaussianBlur(tex.astype(np.float32) * rm[..., None], (0, 0), 90) / \
         np.maximum(cv2.GaussianBlur(rm, (0, 0), 90), 1e-4)[..., None]
lum_t = cv2.cvtColor(tex, cv2.COLOR_BGR2GRAY).astype(np.float32)
lum_s = cv2.cvtColor(np.clip(smooth, 0, 255).astype(np.uint8), cv2.COLOR_BGR2GRAY).astype(np.float32)
# antenna base: a compact very dark blob near the roof's rear centre
ant = np.zeros((TS, TS), np.uint8)
af = roof & (np.abs(C[:, 0]) < 0.08) & (C[:, 2] < -0.75) & (C[:, 2] > -1.25)
for f in np.nonzero(af)[0]:
    cv2.fillConvexPoly(ant, (UV[F[f]] * TS).astype(np.int32), 255)
keep = (ant > 0) & (lum_t < lum_s - 70)
keep = cv2.dilate(keep.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
feather = cv2.GaussianBlur(cv2.erode(rmask, np.ones((9, 9), np.uint8)).astype(np.float32) / 255, (0, 0), 6)
a_ = (feather * ~keep)[..., None]
tex = np.clip(tex * (1 - a_) + smooth * a_, 0, 255).astype(np.uint8)
print("roof faces", roof.sum(), "antenna texels", keep.sum())
cv2.imwrite("tex_final.jpg", tex, [cv2.IMWRITE_JPEG_QUALITY, 90])

# ---- geometry helpers ----
def sub(mask):
    """outer surface of the selected faces: split-vertex mesh with uv"""
    ff = F[mask]
    used, loc = np.unique(ff, return_inverse=True)
    return V[used], UV[used], loc.reshape(-1, 3), N0[used]


def skin(mask, t):
    """inner skin (offset -t along welded normals, reversed) and the rim strip
    joining its boundary to the outer surface. returns (pos, idx), rim (pos, idx, glassrim flags)"""
    wf = WF[mask]
    used, loc = np.unique(wf, return_inverse=True)
    loc = loc.reshape(-1, 3)
    P = WV[used] - t * WN[used]
    inner = (P, loc[:, ::-1])
    # boundary edges (directed, as in the faces): appear once
    e = np.concatenate([wf[:, [0, 1]], wf[:, [1, 2]], wf[:, [2, 0]]])
    fi = np.tile(np.nonzero(mask)[0], 3)
    k = np.sort(e, 1)
    _, first, cnt = np.unique(k, axis=0, return_index=True, return_counts=True)
    b = first[cnt == 1]
    be = e[b]
    # what lies across each boundary edge (to colour the rim): glass or not
    other = {}
    allk = np.sort(edges, 1)
    kk = {tuple(x): i for i, x in enumerate(map(tuple, k[b]))}
    hit = np.zeros(len(be), bool)
    for j, (ee, f) in enumerate(zip(map(tuple, allk), fidx)):
        if not mask[f] and ee in kk and glass[f]: hit[kk[ee]] = True
    a, c_ = be[:, 0], be[:, 1]
    o_a, o_b = WV[a], WV[c_]
    i_a, i_b = WV[a] - t * WN[a], WV[c_] - t * WN[c_]
    n = len(be)
    pos = np.concatenate([o_a, o_b, i_b, i_a])
    q = np.arange(n)
    idx = np.concatenate([np.stack([q, q + 2 * n, q + n], 1), np.stack([q, q + 3 * n, q + 2 * n], 1)])
    return inner, (pos, idx, np.concatenate([hit, hit]))


g = Glb()
m_paint = g.material("body", image=open("tex_final.jpg", "rb").read(), roughness=0.4)
m_glass = g.material("glass", color=(0.85, 0.9, 0.95, 0.42), image=None, blend=True, roughness=0.05)
m_glass_tex = g.material("glass_tex", color=(1, 1, 1, 0.5), image=None, blend=True, roughness=0.05)
# textured glass reuses image 0
g.g["materials"][m_glass_tex]["pbrMetallicRoughness"]["baseColorTexture"] = {"index": 0}
m_white = g.material("door_shut", color=(0.80, 0.82, 0.86, 1))
m_rubber = g.material("rubber", color=(0.04, 0.04, 0.045, 1))
m_trim = g.material("trim", color=(0.12, 0.12, 0.13, 1))
m_head = g.material("headliner", color=(0.55, 0.55, 0.53, 1))
m_card = g.material("door_card", color=(0.13, 0.13, 0.14, 1))
m_under = g.material("underbody", color=(0.10, 0.10, 0.10, 1))
m_carpet = g.material("carpet", color=(0.08, 0.08, 0.085, 1))
m_dash = g.material("dashboard", color=(0.11, 0.11, 0.115, 1))
m_beige = g.material("centre_stack", color=(0.52, 0.50, 0.46, 1))
m_silver = g.material("silver", color=(0.62, 0.63, 0.65, 1), metallic=0.8, roughness=0.3)
m_red = g.material("red_lit", color=(0.95, 0.12, 0.08, 1))
m_orange = g.material("orange_lit", color=(1.0, 0.42, 0.10, 1))
m_cluster = g.material("cluster", image=open("cluster_tex.jpg", "rb").read())
m_seat = g.material("front_seat_cover", color=(0.55, 0.45, 0.30, 1))
m_rseat = g.material("rear_seat", color=(0.15, 0.15, 0.16, 1))
m_bag = g.material("bag", color=(0.06, 0.06, 0.07, 1))
m_bottle = g.material("bottle", color=(0.75, 0.82, 0.88, 0.5), blend=True)
m_green = g.material("green_bottle", color=(0.12, 0.40, 0.16, 0.85), blend=True)
m_tread = g.material("tyre", color=(0.05, 0.05, 0.055, 1))

prims_col = {}  # node name -> list of (pos, idx) for collision


def add_col(name, pos, idx):
    prims_col.setdefault(name, []).append((np.asarray(pos, np.float64), np.asarray(idx, np.int64)))


def part_prims(mask, t, inner_mat, origin, rim_mat=m_white):
    """outer (textured, not glass, not underside), inner skin, rim; relative to origin"""
    pr = []
    outer = mask & ~glass
    for mm, mat in ((outer & ~under, m_paint), (outer & under, m_under)):
        if not mm.any(): continue
        p, uv, idx, n = sub(mm)
        pr.append(dict(pos=p - origin, uv=uv, idx=idx, nrm=n, material=mat))
    (ip, iidx), (rp, ridx, rg) = skin(outer, t)
    if callable(inner_mat):
        cy = ip[iidx].mean(1)[:, 1]
        for mat, sel in inner_mat(cy):
            pr.append(dict(pos=ip - origin, idx=iidx[sel], material=mat))
    else:
        pr.append(dict(pos=ip - origin, idx=iidx, material=inner_mat))
    pr.append(dict(pos=rp - origin, idx=ridx[~rg], material=rim_mat))
    pr.append(dict(pos=rp - origin, idx=ridx[rg], material=m_rubber))
    return pr


def glass_prims(mask, inset, origin, textured=True):
    p, uv, idx, n = sub(mask)
    wid_ = inv[np.unique(F[mask])]
    p = p - inset * WN[wid_]
    return [dict(pos=p - origin, uv=uv, idx=idx, nrm=n, material=m_glass_tex if textured else m_glass)]


def mesh_pos_idx(prims):
    allp, alli, off = [], [], 0
    for p in prims:
        allp.append(p["pos"]); alli.append(np.asarray(p["idx"]).reshape(-1, 3) + off); off += len(p["pos"])
    return np.concatenate(allp), np.concatenate(alli)


def decimate(pos, idx, target):
    m = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(pos), o3d.utility.Vector3iVector(idx))
    m = m.merge_close_vertices(1e-5).remove_duplicated_vertices()
    if len(idx) > target: m = m.simplify_quadric_decimation(target)
    return np.asarray(m.vertices), np.asarray(m.triangles)


# ---- body ----
inner_body = lambda cy: [(m_head, cy > 1.22), (m_trim, cy <= 1.22)]
body_prims = part_prims((label == 0) & ~mirror_cut, 0.035, inner_body, np.zeros(3))
body_prims += glass_prims((label == 0) & glass, 0.004, np.zeros(3))

# ---- interior (static, part of the body) ----
def box(c, s, mat, rx=0.0):
    c = np.asarray(c, float); s = np.asarray(s, float) / 2
    P = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * s
    if rx:
        ca, sa = np.cos(rx), np.sin(rx)
        P = P @ np.array([[1, 0, 0], [0, ca, sa], [0, -sa, ca]])
    I = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6],
                  [0, 6, 4], [1, 5, 7], [1, 7, 3]])
    return dict(pos=P + c, idx=I, material=mat)


def cyl(c, axis, r, h, mat, seg=24, r2=None):
    c = np.asarray(c, float); a = np.asarray(axis, float); a /= np.linalg.norm(a)
    u = np.cross(a, [0, 1, 0] if abs(a[1]) < 0.9 else [1, 0, 0]); u /= np.linalg.norm(u); w = np.cross(a, u)
    r2 = r if r2 is None else r2
    t = np.linspace(0, 2 * np.pi, seg, endpoint=False)
    ring = np.cos(t)[:, None] * u + np.sin(t)[:, None] * w
    P = np.concatenate([c - a * h / 2 + ring * r, c + a * h / 2 + ring * r2, [c - a * h / 2, c + a * h / 2]])
    I = []
    for i in range(seg):
        j = (i + 1) % seg
        I += [[i, j, seg + j], [i, seg + j, seg + i], [2 * seg, j, i], [2 * seg + 1, seg + i, seg + j]]
    return dict(pos=P, idx=np.array(I), material=mat)


def torus(c, axis, R, r, mat, seg=40, rs=10):
    c = np.asarray(c, float); a = np.asarray(axis, float); a /= np.linalg.norm(a)
    u = np.cross(a, [0, 1, 0] if abs(a[1]) < 0.9 else [1, 0, 0]); u /= np.linalg.norm(u); w = np.cross(a, u)
    P = []
    for i in range(seg):
        t = 2 * np.pi * i / seg; d_ = np.cos(t) * u + np.sin(t) * w
        for j in range(rs):
            s = 2 * np.pi * j / rs
            P.append(c + d_ * (R + r * np.cos(s)) + a * r * np.sin(s))
    I = []
    for i in range(seg):
        for j in range(rs):
            a0 = i * rs + j; a1 = ((i + 1) % seg) * rs + j; a2 = ((i + 1) % seg) * rs + (j + 1) % rs; a3 = i * rs + (j + 1) % rs
            I += [[a0, a1, a2], [a0, a2, a3]]
    return dict(pos=np.array(P), idx=np.array(I), material=mat)


def prism(profile, x0, x1, mat):
    """extrude a (z, y) polygon along x; caps by fan (convex-ish profiles)"""
    pr = np.asarray(profile, float); n = len(pr)
    P = np.concatenate([np.c_[np.full(n, x0), pr[:, 1], pr[:, 0]], np.c_[np.full(n, x1), pr[:, 1], pr[:, 0]]])
    I = []
    for i in range(n):
        j = (i + 1) % n
        I += [[i, j, n + j], [i, n + j, n + i]]
    for i in range(1, n - 1):
        I += [[0, i, i + 1], [n, n + i + 1, n + i]]
    return dict(pos=P, idx=np.array(I), material=mat)


DRV = 0.37  # the driver sits on the left (+X)
inter = [
    # floor pan, footwells rising to the bulkhead
    prism([(0.56, 0.20), (0.86, 0.46), (0.86, 0.40), (0.56, 0.16), (-1.18, 0.16), (-1.18, 0.20)], -0.70, 0.70, m_carpet),
    # dashboard: top from the windscreen base, face, lower part
    prism([(0.96, 0.975), (0.62, 1.035), (0.53, 1.0), (0.49, 0.86), (0.52, 0.66), (0.66, 0.50), (0.90, 0.44),
           (0.97, 0.80)], -0.71, 0.71, m_dash),
    # instrument binnacle, the cluster's dials (red lit) and the hood over them
    box((DRV, 1.055, 0.555), (0.34, 0.05, 0.13), m_dash),
    # steering column, wheel (three spokes) and hub
    cyl((DRV, 0.80, 0.46), (0, 0.42, -1), 0.035, 0.22, m_dash),
    torus((DRV, 0.835, 0.355), (0, 0.42, -0.91), 0.185, 0.017, m_dash),
    cyl((DRV, 0.835, 0.355), (0, 0.42, -0.91), 0.068, 0.05, m_dash),
    box((DRV, 0.835 - 0.0, 0.355), (0.36, 0.035, 0.02), m_dash, rx=np.arctan2(0.42, 0.91)),
    box((DRV, 0.75, 0.395), (0.04, 0.17, 0.02), m_dash, rx=np.arctan2(0.42, 0.91)),
    # centre stack (beige, silver heater panel, three knobs, radio's red display, vents)
    prism([(0.49, 0.99), (0.47, 0.62), (0.60, 0.50), (0.62, 0.99)], -0.115, 0.115, m_beige),
    box((0.0, 0.81, 0.476), (0.20, 0.10, 0.01), m_silver),
    cyl((0.0, 0.81, 0.470), (0, 0, 1), 0.028, 0.03, m_red),
    cyl((0.075, 0.81, 0.470), (0, 0, 1), 0.020, 0.03, m_dash),
    cyl((-0.075, 0.81, 0.470), (0, 0, 1), 0.020, 0.03, m_dash),
    box((0.0, 0.715, 0.478), (0.17, 0.03, 0.01), m_orange),
    box((0.055, 0.935, 0.487), (0.09, 0.045, 0.01), m_trim),
    box((-0.055, 0.935, 0.487), (0.09, 0.045, 0.01), m_trim),
    cyl((0.035, 0.935, 0.478), (0, 0, 1), 0.026, 0.02, m_beige),  # phone holder on the vent
    box((0.62, 0.935, 0.49), (0.07, 0.05, 0.02), m_trim), box((-0.62, 0.935, 0.49), (0.07, 0.05, 0.02), m_trim),
    # tunnel, gear lever, handbrake
    box((0.0, 0.29, 0.10), (0.20, 0.18, 0.80), m_trim),
    cyl((0.0, 0.47, 0.33), (0, 1, -0.25), 0.012, 0.20, m_dash), cyl((0.0, 0.575, 0.305), (0, 1, 0), 0.026, 0.05, m_dash),
    box((0.0, 0.42, -0.05), (0.05, 0.04, 0.22), m_dash, rx=0.35),
    # pedals
    box((DRV - 0.10, 0.30, 0.69), (0.05, 0.08, 0.015), m_silver), box((DRV + 0.02, 0.30, 0.69), (0.07, 0.08, 0.015), m_silver),
    box((DRV + 0.14, 0.30, 0.69), (0.05, 0.08, 0.015), m_silver),
    # rear-view mirror, sun visors
    box((0.0, 1.27, 0.36), (0.22, 0.06, 0.03), m_dash), cyl((0.0, 1.32, 0.33), (0, 1, -0.5), 0.008, 0.08, m_dash),
    box((0.36, 1.33, 0.22), (0.34, 0.014, 0.14), m_head), box((-0.36, 1.33, 0.22), (0.34, 0.014, 0.14), m_head),
    # rear bench, backrest, headrests
    box((0, 0.40, -0.74), (1.24, 0.20, 0.46), m_rseat),
    box((0, 0.76, -1.09), (1.24, 0.58, 0.10), m_rseat, rx=-0.38),
    box((0.40, 1.12, -1.20), (0.24, 0.15, 0.08), m_rseat, rx=-0.38), box((-0.40, 1.12, -1.20), (0.24, 0.15, 0.08), m_rseat, rx=-0.38),
    # parcel shelf, boot floor
    box((0, 0.965, -1.46), (1.18, 0.012, 0.50), m_trim),
    box((0, 0.56, -1.53), (1.10, 0.02, 0.62), m_carpet),
    box((0, 0.36, -1.53), (1.10, 0.38, 0.62), m_trim),
    # what's in the boot: a bag and three water bottles
    box((0.12, 0.66, -1.48), (0.42, 0.18, 0.26), m_bag),
    cyl((-0.08, 0.62, -1.66), (0, 1, 0), 0.042, 0.11, m_bottle, r2=0.040), cyl((-0.20, 0.615, -1.55), (0, 1, 0), 0.042, 0.10, m_bottle),
    cyl((-0.26, 0.615, -1.68), (1, 0, 0.3), 0.042, 0.30, m_bottle),
    # a green bottle by the console
    cyl((-0.16, 0.245, 0.36), (0.2, 0, 1), 0.035, 0.24, m_green),
]
for sx in (1, -1):  # front seats: cushion, backrest, headrest (tan covers)
    x = sx * DRV
    inter += [box((x, 0.405, 0.12), (0.50, 0.17, 0.50), m_seat),
              cyl((x, 0.26, 0.12), (0, 1, 0), 0.05, 0.12, m_trim),
              box((x, 0.78, -0.21), (0.48, 0.62, 0.12), m_seat, rx=-0.32),
              box((x, 1.17, -0.33), (0.26, 0.18, 0.10), m_seat, rx=-0.32),
              cyl((x, 1.07, -0.30), (0, 1, 0.3), 0.008, 0.10, m_silver)]
body_prims += inter
# roof antenna: base (the dark spot on the roof texture) and tip triangulated from
# frames c00881, c00888 and c02881 (tip residual 2 mm; the closed splat agrees):
# 39 cm long, leaning 32 deg back and 3 cm to the right. Rubber boot + thin mast.
ant_b = np.array([-0.008, 1.447, -1.249]); ant_t = np.array([-0.039, 1.785, -1.460])
ant_d = (ant_t - ant_b) / np.linalg.norm(ant_t - ant_b)
body_prims += [cyl(ant_b + ant_d * 0.0225, ant_d, 0.017, 0.055, m_rubber, seg=16, r2=0.006),
               cyl((ant_b + 0.045 * ant_d + ant_t) / 2, ant_d, 0.0032, np.linalg.norm(ant_t - ant_b) - 0.045, m_rubber,
                   seg=8)]
# the cluster's face (texture after the owner's photo), facing the driver
cn = np.array([0, 0.30, -1.0]); cn /= np.linalg.norm(cn); cu_ = np.array([-1.0, 0, 0]); cv2_ = np.cross(cn, cu_)
cc_ = np.array([DRV, 0.955, 0.535]); hw_, hh_ = 0.15, 0.056
corn = [cc_ - cu_ * hw_ - cv2_ * hh_, cc_ + cu_ * hw_ - cv2_ * hh_, cc_ + cu_ * hw_ + cv2_ * hh_, cc_ - cu_ * hw_ + cv2_ * hh_]
body_prims.append(dict(pos=np.array(corn), uv=np.array([[0, 1], [1, 1], [1, 0], [0, 0.0]]), idx=np.array([[0, 1, 2], [0, 2, 3]]),
                       nrm=np.repeat(-cn[None], 4, 0), material=m_cluster))

# ---- wheels: tread, sidewall and hubcap rectified from the frames ----
W = json.load(open("wheels.json"))
a = json.load(open("align.json")); Ra, oa, sa = np.array(a["R"]), np.array(a["origin"]), a["scale"]
Kc = 2.575 / 2.599
to_world = lambda p: ((p - [0, 0.022, 0]) / (Kc * sa)) @ Ra + oa
rec = pycolmap.Reconstruction("dense_closed/sparse")
cams = []
for im in rec.images.values():
    T = im.cam_from_world() if callable(im.cam_from_world) else im.cam_from_world
    cams.append((im, T.rotation.matrix(), T.translation))
RW, WIDTH = W["radius"], W["width"]
XO = W["track"] / 2 + WIDTH / 2 - 0.005  # outer face
wheel_tex = []
for wz in (W["front_z"], W["rear_z"]):
    for sx in (1, -1):
        hub = np.array([sx * XO, W["hub_y"], wz])
        out_n = np.array([sx, 0, 0.0])
        best = None
        for im, Rc, t in cams:
            cc = -Rc.T @ t
            cpos = (Ra @ (cc - oa)) * sa * Kc + [0, 0.022, 0]
            v = cpos - hub; dist = np.linalg.norm(v); cos = v @ out_n / dist
            if cos > 0.75 and (best is None or cos / dist ** 0.5 > best[0]): best = (cos / dist ** 0.5, im, Rc, t)
        _, im, Rc, t = best
        cam = rec.cameras[im.camera_id]; fx, fy, cx, cy = cam.params[:4]
        img = cv2.imread(os.path.join("dense_closed/images", im.name))
        S_ = 512
        gu, gv = np.meshgrid((np.arange(S_) + 0.5) / S_ * 2 - 1, (np.arange(S_) + 0.5) / S_ * 2 - 1)
        # texture u -> car -Z*sx (towards the rear on the left), v -> down
        P = np.stack([np.full(gu.shape, hub[0]), hub[1] - gv * RW, hub[2] - sx * gu * RW], -1).reshape(-1, 3)
        Pc = to_world(P) @ Rc.T + t
        mx = (fx * Pc[:, 0] / Pc[:, 2] + cx).reshape(S_, S_).astype(np.float32)
        my = (fy * Pc[:, 1] / Pc[:, 2] + cy).reshape(S_, S_).astype(np.float32)
        wt = cv2.remap(img, mx, my, cv2.INTER_LINEAR)
        wheel_tex.append(wt)
        print("wheel", hub.round(3), "from", im.name)
# one atlas, 2x2
atlas = np.zeros((1024, 1024, 3), np.uint8)
for i, wt in enumerate(wheel_tex): atlas[(i // 2) * 512:(i // 2 + 1) * 512, (i % 2) * 512:(i % 2 + 1) * 512] = wt
cv2.imwrite("wheels_tex.jpg", atlas, [cv2.IMWRITE_JPEG_QUALITY, 90])
m_wheel = g.material("wheel", image=open("wheels_tex.jpg", "rb").read(), roughness=0.7)
wheel_prims = []
seg = 64
th = np.linspace(0, 2 * np.pi, seg, endpoint=False)
for i, (wz, sx) in enumerate([(W["front_z"], 1), (W["front_z"], -1), (W["rear_z"], 1), (W["rear_z"], -1)]):
    hub = np.array([0, W["hub_y"], wz])
    xo, xi = sx * XO, sx * (XO - WIDTH)
    cu, cv_ = (i % 2) * 0.5 + 0.25, (i // 2) * 0.5 + 0.25
    ring = np.stack([np.zeros(seg), np.sin(th), np.cos(th)], 1)  # (0, y, z) unit circle
    # outer face: bulged sidewall (two rings) plus hub centre, textured
    r_in = 0.62
    P = np.concatenate([hub + [xo, 0, 0] + ring * RW * np.r_[1, 1, 1], hub + [xo + sx * 0.012, 0, 0] + ring * RW * r_in,
                        [hub + [xo + sx * 0.004, 0, 0]]])
    # uv: u = -sx*dz, v = -dy (matching the rectified image)
    rel = P - hub
    uv = np.stack([cu + (-sx * rel[:, 2]) / RW * 0.25, cv_ + (-rel[:, 1]) / RW * 0.25], 1)
    I = []
    for k in range(seg):
        j = (k + 1) % seg
        I += [[k, j, seg + j], [k, seg + j, seg + k], [2 * seg, seg + k, seg + j]]
    wheel_prims.append(dict(pos=P, uv=uv, idx=np.array(I), material=m_wheel))
    # tread and inner face
    Pt = np.concatenate([hub + [xo, 0, 0] + ring * RW, hub + [xi, 0, 0] + ring * RW, [hub + [xi, 0, 0]]])
    It = []
    for k in range(seg):
        j = (k + 1) % seg
        It += [[k, j, seg + j], [k, seg + j, seg + k], [2 * seg, seg + j, seg + k]]
    wheel_prims.append(dict(pos=Pt, idx=np.array(It), material=m_tread))

# ---- doors, windows, tailgate ----
nodes = []  # (name, prims, origin, extras, parent_name, collision)
HX = {"f": (0.80, 0.765), "r": (0.82, -0.305)}  # hinge |x|, z
doors = [("door_front_left", 1, "f", 1, 6), ("door_front_right", 2, "f", -1, 7),
         ("door_rear_left", 3, "r", 1, 8), ("door_rear_right", 4, "r", -1, 9)]
bodyname = "body"
out_nodes = []
# mirrors: the glass faces backwards and the video never saw it squarely, so the
# reconstruction made a lump there. Keep the reconstructed stem up to |x| 0.85
# and model the housing (black, as on the car) with its glass, sized from the
# reconstructed mirror's extent: |x| 0.80..1.005, y 0.904..1.040, glass at z ~0.44,
# nose from z 0.765 (inboard) to 0.57 (tip).
m_mirror = g.material("mirror_glass", color=(0.36, 0.40, 0.45, 1), metallic=0.6, roughness=0.08)


def mirror_prims(sx, origin):
    xc, a, yc, b, n = 0.9025, 0.1025, 0.972, 0.068, 4.0
    K, M, side, gin = 10, 64, 0.03, 0.90
    th = np.linspace(0, 2 * np.pi, M, endpoint=False)
    ex = np.sign(np.cos(th)) * np.abs(np.cos(th)) ** (2 / n)
    ey = np.sign(np.sin(th)) * np.abs(np.sin(th)) ** (2 / n)
    zb = lambda x_: 0.45 - 0.03 * (x_ - 0.835) / 0.17
    zf = lambda x_: np.minimum(0.765, 0.765 - 1.3 * (x_ - 0.85))

    def pt(r, z_off):  # ring of points at radius r; z_off(x, r) -> z
        x_ = xc + a * ex * r; y_ = yc + b * ey * r
        return np.stack([sx * x_, y_, z_off(x_, r)], 1)

    def dome(x_, r):
        zb_ = zb(x_); return zb_ + side + np.maximum(zf(x_) - zb_ - side, 0.02) * np.sqrt(np.clip(1 - r ** 2, 0, 1))

    def grid(rings):  # rings: list of (M,3) arrays; quads between consecutive rings
        P = np.concatenate(rings); I = []
        for k in range(len(rings) - 1):
            for i in range(M):
                j = (i + 1) % M; a0, a1, b0, b1 = k * M + i, k * M + j, (k + 1) * M + i, (k + 1) * M + j
                I += [[a0, b0, b1], [a0, b1, a1]]
        return P, np.array(I)

    def cap(ring, centre):  # fan
        P = np.concatenate([ring, [centre]]); c_ = len(ring)
        return P, np.array([[c_, i, (i + 1) % M] for i in range(M)])

    shell = [pt(r, dome) for r in np.linspace(1, 0.02, K)]
    shell = [pt(1.0, lambda x_, r: zb(x_))] + shell
    sp, si = grid(shell)
    tip_c = np.array([sx * xc, yc, dome(np.array([xc]), np.array([0.0]))[0]])
    cp, ci = cap(shell[-1], tip_c)
    rim = [pt(1.0, lambda x_, r: zb(x_)), pt(gin, lambda x_, r: zb(x_)), pt(gin, lambda x_, r: zb(x_) + 0.008)]
    rp, ri = grid(rim)
    gp, gi = cap(rim[-1], np.array([sx * xc, yc, zb(xc) + 0.008]))
    out = []
    centre = np.array([sx * xc, yc, 0.55])
    for P, I, mat in ((sp, si, m_rubber), (cp, ci, m_rubber), (rp, ri, m_rubber), (gp, gi, m_mirror)):
        fn_ = np.cross(P[I[:, 1]] - P[I[:, 0]], P[I[:, 2]] - P[I[:, 0]])
        flip = np.einsum("ij,ij->i", fn_, P[I].mean(1) - centre) < 0
        if mat == m_mirror: flip = fn_[:, 2] > 0  # glass faces backwards (-Z)
        I = np.where(flip[:, None], I[:, ::-1], I)
        out.append(dict(pos=P - origin, idx=I, material=mat))
    return out


for name, lab, fr, sx, wkey in doors:
    m = (label == lab) & ~mirror_cut
    hx, hz = HX[fr]
    origin = np.array([sx * hx, 0.70, hz])
    pr = part_prims(m, 0.07, m_card, origin)
    glass_slide = m & glass & (win_front if fr == "f" else win_rear)
    glass_fixed = m & glass & ~glass_slide
    if glass_fixed.any(): pr += glass_prims(glass_fixed, 0.03, origin)
    if fr == "f":
        # the rim and inner skin around the cut lump sit inside/behind the housing: black
        for q in list(pr):
            if q["material"] not in (m_white, m_card): continue
            I_ = np.asarray(q["idx"]).reshape(-1, 3); c_ = q["pos"][I_].mean(1) + origin
            inb = (np.abs(c_[:, 0]) > 0.80) & (c_[:, 1] > 0.85) & (c_[:, 1] < 1.07) & (c_[:, 2] > 0.30) & (c_[:, 2] < 0.82)
            if inb.any():
                q["idx"] = I_[~inb]; pr.append(dict(pos=q["pos"], idx=I_[inb], material=m_rubber))
        pr += mirror_prims(sx, origin)
    ext = {"part": "door", "axis": [0, -sx, 0], "open_deg": 60 if fr == "f" else 66, "seconds": 0.9, "key": lab}
    win = glass_prims(glass_slide, 0.03, origin)
    travel = [-sx * 0.012, -0.47 if fr == "f" else -0.40, 0.0]
    out_nodes.append((name, pr, origin, ext, None))
    out_nodes.append((name.replace("door", "window"), win, origin, {"part": "window", "travel": travel, "seconds": 3.2,
                                                                   "key": wkey}, name))
tl = label == 5
origin_t = np.array([0.0, 1.425, -1.47])
pr = part_prims(tl, 0.05, m_card, origin_t)
pr += glass_prims(tl & glass, 0.004, origin_t)
out_nodes.append(("tailgate", pr, origin_t, {"part": "door", "axis": [1, 0, 0], "open_deg": 95, "seconds": 1.4, "key": 5},
                  None))

# ---- write ----
def colmesh(name, prims, target):
    p, i = mesh_pos_idx([q for q in prims if q["material"] not in (m_bottle,)])
    p, i = decimate(p, i, target)
    return g.mesh(name + "_collision", [dict(pos=p, idx=i)])


def strip(prims):  # drop unused vertices per primitive
    out = []
    for p in prims:
        idx = np.asarray(p["idx"]).reshape(-1, 3)
        if not len(idx): continue
        used, loc = np.unique(idx, return_inverse=True)
        q = dict(p); q["pos"] = np.asarray(p["pos"])[used]; q["idx"] = loc.reshape(-1, 3)
        for k in ("uv", "nrm"):
            if p.get(k) is not None: q[k] = np.asarray(p[k])[used]
        if q.get("nrm") is None:  # flat-ish normals for untextured parts
            P_ = q["pos"]; I_ = q["idx"]
            fn_ = np.cross(P_[I_[:, 1]] - P_[I_[:, 0]], P_[I_[:, 2]] - P_[I_[:, 0]])
            nn = np.zeros_like(P_); np.add.at(nn, I_.ravel(), np.repeat(fn_, 3, 0))
            q["nrm"] = nn / (np.linalg.norm(nn, axis=1, keepdims=True) + 1e-12)
        out.append(q)
    return out


bm = g.mesh("body", strip(body_prims))
bc = colmesh("body", body_prims, 40000)
g.node("body", bm, extras={"collision_mesh": bc})
wm = g.mesh("wheels", strip(wheel_prims))
g.node("wheels", wm)
ids = {}
for name, prims, origin, ext, parent in out_nodes:
    mesh = g.mesh(name, strip(prims))
    ext = dict(ext); ext["collision_mesh"] = colmesh(name, prims, 6000 if "door" in name or "tail" in name else 800)
    tr = origin if parent is None else np.zeros(3)
    ids[name] = g.node(name, mesh, translation=tr, extras=ext, parent=ids.get(parent))
g.write(OUT, extras={"id": "clio3", "title": "Renault Clio 3 phase 1 5-door (2008, TCe 1.2)",
                     "description": "The Hammerill's car. A white 2008 Renault Clio 3 phase 1, 5 doors, TCe 1.2.",
                     "units": "metres", "frame": "+X left, +Y up, +Z forward (nose), origin on the ground",
                     "keys": {"1": "front left door", "2": "front right door", "3": "rear left door",
                              "4": "rear right door", "5": "tailgate", "6": "front left window",
                              "7": "front right window", "8": "rear left window", "9": "rear right window",
                              "0": "everything"}})
print("wrote", OUT, os.path.getsize(OUT) / 1e6, "MB")
