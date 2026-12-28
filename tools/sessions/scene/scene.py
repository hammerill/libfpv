#!/usr/bin/env python3
"""A flying spot rebuilt from open data, for replays and for flying it.

A scene is a folder (data/scenes/<name>/) holding scene.json, which says
where the spot is and what the open data doesn't know (newer images, the
berms, a gate, the car). Everything else is fetched and built from it:

  scene.py fetch <scene_dir>       aerial photo tiles and LiDAR heights, cached in <scene_dir>/cache/
  scene.py build <scene_dir>       ground texture, meshes, height grids
  scene.py add-image <scene_dir> <image> [--valid y0,y1] [--mask x0,y0,x1,y1 ...] [--note text]
                                   registers a newer aerial image (a map app's
                                   satellite view, a screenshot) against the
                                   built texture and adds it to scene.json;
                                   run build again afterwards

The scene's frame is east/north/up in metres from scene.json's "origin" (the
take-off spot), z = 0 the ground there. Sources (France): IGN's BD ORTHO
(20 cm aerial photos, WMTS) and LiDAR HD (terrain MNT and surface MNS, 50 cm,
WMS), both open (Licence Ouverte). Elsewhere, add another source here.

Outputs in <scene_dir>/:
  texture.jpg     the ground's colours, east/north aligned, scene.json's texture_m_per_px
  ground.npz      grids on the mesh's spacing: terrain, surface (terrain + trees and
                  buildings, what the quad hits), x and y (east, north)
  scene.glb       the whole scene, textured, glTF Y-up (x east, y up, z south), for
                  renderers and libfpv's standalone example (--scene)
  collision.bin   the same triangles for libfpv's collision, z up: u32 vertex count,
                  u32 triangle count, f32 xyz[], u32 index[] (little endian)
  scene_<session>.glb, collision_<session>.bin
                  the same with that session's own cars (scene.json "cars" with "session")
  preview.jpg     the texture with the scene's features drawn on it
"""
import argparse
import json
import math
import os
import struct
import subprocess

import cv2
import numpy as np

R_EARTH = 6378137.0
UA = 'libfpv-session-tools'
TILE_URL = ('https://data.geopf.fr/wmts?SERVICE=WMTS&REQUEST=GetTile&VERSION=1.0.0'
            '&LAYER=ORTHOIMAGERY.ORTHOPHOTOS&STYLE=normal&TILEMATRIXSET=PM'
            '&TILEMATRIX={z}&TILEROW={y}&TILECOL={x}&FORMAT=image/jpeg')
LIDAR_URL = ('https://data.geopf.fr/wms-r?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap'
             '&LAYERS=IGNF_LIDAR-HD_{layer}_ELEVATION.ELEVATIONGRIDCOVERAGE.WGS84G&STYLES='
             '&CRS=EPSG:4326&BBOX={s},{w},{n},{e}&WIDTH={W}&HEIGHT={H}&FORMAT=image/x-bil;bits=32')
ZOOM = 19
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))


# --- frames -------------------------------------------------------------

class Frame:
    """east/north metres around the origin <-> lat/lon <-> web-mercator pixels at ZOOM"""

    def __init__(self, cfg):
        self.lat0, self.lon0 = cfg['origin']
        self.k = math.cos(math.radians(self.lat0))

    def to_latlon(self, e, n):
        # float64: a float32 latitude steps by 0.4 m
        return (self.lat0 + np.degrees(np.asarray(n, np.float64) / R_EARTH),
                self.lon0 + np.degrees(np.asarray(e, np.float64) / (R_EARTH * self.k)))

    def to_en(self, lat, lon):
        return (np.radians(np.asarray(lon) - self.lon0) * R_EARTH * self.k,
                np.radians(np.asarray(lat) - self.lat0) * R_EARTH)

    @staticmethod
    def merc_px(lat, lon, z=ZOOM):
        n = 256 * 2 ** z
        x = (np.asarray(lon) + 180) / 360 * n
        y = (1 - np.arcsinh(np.tan(np.radians(lat))) / math.pi) / 2 * n
        return x, y


def load(scene_dir):
    with open(os.path.join(scene_dir, 'scene.json')) as f:
        return json.load(f)


def save(scene_dir, cfg):
    with open(os.path.join(scene_dir, 'scene.json'), 'w') as f:
        json.dump(cfg, f, indent=1, ensure_ascii=False)
        f.write('\n')


def half(cfg):
    return float(cfg.get('half_size_m', 200.0))


# --- fetch --------------------------------------------------------------

def tile_range(cfg, fr):
    h = half(cfg) + 10
    lat, lon = fr.to_latlon(np.array([-h, h]), np.array([-h, h]))
    x, y = fr.merc_px(lat, lon)
    return (int(x.min() // 256), int(y.min() // 256), int(x.max() // 256), int(y.max() // 256))


def lidar_box(cfg, fr):
    h = half(cfg) + 5
    (s, n), (w, e) = fr.to_latlon(np.array([-h, h]), np.array([-h, h]))
    res = 0.5
    return s, w, n, e, int(round(2 * h / res))


def curl(url, path):
    tmp = path + '.part'
    r = subprocess.run(['curl', '-sf', '--retry', '3', '-A', UA, '-o', tmp, url])
    if r.returncode != 0 or not os.path.exists(tmp) or os.path.getsize(tmp) == 0:
        raise SystemExit(f'fetch failed: {url}')
    os.replace(tmp, path)


def fetch(scene_dir):
    cfg = load(scene_dir)
    fr = Frame(cfg)
    cache = os.path.join(scene_dir, 'cache')
    os.makedirs(os.path.join(cache, 'tiles'), exist_ok=True)
    x0, y0, x1, y1 = tile_range(cfg, fr)
    n = 0
    for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
            p = os.path.join(cache, 'tiles', f'{ZOOM}_{x}_{y}.jpg')
            if not os.path.exists(p):
                curl(TILE_URL.format(z=ZOOM, x=x, y=y), p)
                n += 1
    print(f'aerial tiles: {(x1 - x0 + 1) * (y1 - y0 + 1)} ({n} new)')
    s, w, nn, e, px = lidar_box(cfg, fr)
    for layer in ('MNT', 'MNS'):
        p = os.path.join(cache, f'lidar_{layer}.bil')
        meta = os.path.join(cache, 'lidar.json')
        if not os.path.exists(p):
            curl(LIDAR_URL.format(layer=layer, s=s, w=w, n=nn, e=e, W=px, H=px), p)
            if os.path.getsize(p) != px * px * 4:
                raise SystemExit(f'LiDAR {layer}: unexpected size (is this spot covered by LiDAR HD?)')
        with open(meta, 'w') as f:
            json.dump({'south': s, 'west': w, 'north': nn, 'east': e, 'px': px}, f)
    print('LiDAR terrain and surface: ok')


# --- build --------------------------------------------------------------

def ortho_sampler(scene_dir, cfg, fr):
    x0, y0, x1, y1 = tile_range(cfg, fr)
    mos = np.zeros(((y1 - y0 + 1) * 256, (x1 - x0 + 1) * 256, 3), np.uint8)
    for x in range(x0, x1 + 1):
        for y in range(y0, y1 + 1):
            t = cv2.imread(os.path.join(scene_dir, 'cache', 'tiles', f'{ZOOM}_{x}_{y}.jpg'))
            if t is None:
                raise SystemExit('missing tiles: run fetch first')
            mos[(y - y0) * 256:(y - y0 + 1) * 256, (x - x0) * 256:(x - x0 + 1) * 256] = t

    def sample(e, n):
        lat, lon = fr.to_latlon(e, n)
        px, py = fr.merc_px(lat, lon)
        return cv2.remap(mos, (px - x0 * 256 - 0.5).astype(np.float32), (py - y0 * 256 - 0.5).astype(np.float32),
                         cv2.INTER_CUBIC, borderMode=cv2.BORDER_REFLECT)
    return sample


def tex_grid(cfg):
    """east/north of every texture pixel's centre; row 0 is north"""
    h, m = half(cfg), float(cfg.get('texture_m_per_px', 0.2))
    n = int(round(2 * h / m))
    c = -h + (np.arange(n) + 0.5) * m
    E, N = np.meshgrid(c, c[::-1])
    return E.astype(np.float32), N.astype(np.float32), m


def image_px_to_en(img, pts):
    A = np.asarray(img['to_en'], float)
    pts = np.asarray(pts, float).reshape(-1, 2)
    return pts @ A[:, :2].T + A[:, 2]


def image_mask(img, shape):
    h, w = shape[:2]
    m = np.zeros((h, w), np.uint8)
    y0, y1 = img.get('valid', [0, h])
    m[int(y0):int(y1), :] = 255
    for x0, ya, x1, yb in img.get('mask', []):
        m[int(ya):int(yb), int(x0):int(x1)] = 0
    return m


def composite_images(scene_dir, cfg, E, N, tex):
    """newer images over the aerial photo, feathered at their edges"""
    for img in cfg.get('images', []):
        src = cv2.imread(os.path.join(scene_dir, img['file']), cv2.IMREAD_UNCHANGED)
        if src is not None and src.ndim == 2:
            src = cv2.cvtColor(src, cv2.COLOR_GRAY2BGR)
        alpha = None
        if src is not None and src.shape[2] == 4:
            # an image with its own coverage (such as locate.py's DVR orthophoto)
            src, alpha = np.ascontiguousarray(src[..., :3]), src[..., 3]
        if src is None:
            print(f"image {img['file']}: cannot read, skipped")
            continue
        A = np.vstack([np.asarray(img['to_en'], float), [0, 0, 1]])
        Ai = np.linalg.inv(A)
        u = (Ai[0, 0] * E + Ai[0, 1] * N + Ai[0, 2]).astype(np.float32)
        v = (Ai[1, 0] * E + Ai[1, 1] * N + Ai[1, 2]).astype(np.float32)
        col = cv2.remap(src, u, v, cv2.INTER_AREA if abs(np.linalg.det(Ai[:2, :2])) > 1 else cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT)
        im = image_mask(img, src.shape)
        if alpha is not None:
            im = np.where(alpha > 127, im, 0).astype(np.uint8)
        m = cv2.remap(im, u, v, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT)
        feather = max(3, int(2.0 / float(cfg.get('texture_m_per_px', 0.2))))
        w = cv2.distanceTransform((m > 0).astype(np.uint8), cv2.DIST_L2, 5)
        w = np.clip(w / feather, 0, 1)[..., None]
        tex[:] = (tex * (1 - w) + col * w).astype(np.uint8)
    return tex


def lidar_grids(scene_dir, cfg, fr, E, N):
    with open(os.path.join(scene_dir, 'cache', 'lidar.json')) as f:
        meta = json.load(f)
    px = meta['px']
    out = []
    for layer in ('MNT', 'MNS'):
        a = np.fromfile(os.path.join(scene_dir, 'cache', f'lidar_{layer}.bil'), '<f4').reshape(px, px)
        a = np.where(a < -100, np.nan, a)
        lat, lon = fr.to_latlon(E, N)
        col = (lon - meta['west']) / (meta['east'] - meta['west']) * px - 0.5
        row = (meta['north'] - lat) / (meta['north'] - meta['south']) * px - 0.5
        fill = np.nanmedian(a)
        a = np.where(np.isnan(a), fill, a)
        out.append(cv2.remap(a.astype(np.float32), col.astype(np.float32), row.astype(np.float32), cv2.INTER_LINEAR,
                             borderMode=cv2.BORDER_REPLICATE))
    return out


def polygon_mask(poly_en, E, N, m_per_cell):
    """cells of the grid (E, N) inside poly_en"""
    h, w = E.shape
    e0, n0 = E[0, 0], N[0, 0]
    pts = np.stack([(poly_en[:, 0] - e0) / m_per_cell, (n0 - poly_en[:, 1]) / m_per_cell], 1)
    m = np.zeros((h, w), np.uint8)
    cv2.fillPoly(m, [np.round(pts * 16).astype(np.int32)], 1, shift=4)
    return m > 0


def dist_to_polyline(line_en, E, N):
    d = np.full(E.shape, np.inf, np.float32)
    for (ax, ay), (bx, by) in zip(line_en[:-1], line_en[1:]):
        dx, dy = bx - ax, by - ay
        L2 = max(dx * dx + dy * dy, 1e-9)
        t = np.clip(((E - ax) * dx + (N - ay) * dy) / L2, 0, 1)
        d = np.minimum(d, np.hypot(E - ax - t * dx, N - ay - t * dy))
    return d


def feature_points(cfg, feat):
    """a feature's points in east/north metres, from "en" or from "px" on one of the images"""
    if 'en' in feat:
        return np.asarray(feat['en'], float).reshape(-1, 2)
    return image_px_to_en(cfg['images'][feat.get('image', 0)], feat['px'])


def box_mesh(center, size, yaw):
    """an axis box (east, north, up sizes) turned by yaw (deg, from east toward north), z up"""
    sx, sy, sz = np.asarray(size) / 2
    v = np.array([[x, y, z] for z in (-sz, sz) for y in (-sy, sy) for x in (-sx, sx)], float)
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    v = v @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + center
    f = np.array([[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
                  [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]])
    return v, f


def build(scene_dir, faces_target=None):
    import trimesh
    cfg = load(scene_dir)
    fr = Frame(cfg)

    # 1. ground texture: aerial photo, then the newer images
    E, N, tm = tex_grid(cfg)
    tex = ortho_sampler(scene_dir, cfg, fr)(E, N)
    tex = composite_images(scene_dir, cfg, E, N, tex)

    # 2. heights on the mesh grid
    g = float(cfg.get('grid_m', 0.5))
    h = half(cfg)
    ng = int(round(2 * h / g)) + 1
    c = -h + np.arange(ng) * g
    GE, GN = np.meshgrid(c, c[::-1])
    GE, GN = GE.astype(np.float32), GN.astype(np.float32)
    terrain, surface = lidar_grids(scene_dir, cfg, fr, GE, GN)
    i0 = np.unravel_index(np.argmin(GE ** 2 + GN ** 2), GE.shape)
    z0 = float(cv2.GaussianBlur(terrain, (0, 0), 2)[i0])
    terrain -= z0
    surface -= z0
    above = surface - terrain
    keep = above > float(cfg.get('object_min_height_m', 1.2))       # trees, hedges, buildings
    keep = cv2.morphologyEx(keep.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    top = np.where(keep, surface, terrain)
    # areas cleared since the LiDAR flight (a new parking...): bare ground there
    for cl in cfg.get('cleared', []):
        poly = feature_points(cfg, cl)
        m = polygon_mask(poly, GE, GN, g)
        top[m] = terrain[m]
    # berms: a raised band along a line (smooth cross-section)
    for b in cfg.get('berms', []):
        line = feature_points(cfg, b)
        d = dist_to_polyline(line, GE, GN)
        hb, topw, base = float(b['height_m']), float(b.get('top_m', 1.5)), float(b.get('base_m', 4.0))
        t = np.clip((base / 2 - d) / max(base / 2 - topw / 2, 1e-3), 0, 1)
        top = np.maximum(top, terrain + hb * (t * t * (3 - 2 * t)))
    np.savez_compressed(os.path.join(scene_dir, 'ground.npz'), terrain=terrain, surface=top, x=c, y=c[::-1],
                        z0_m_above_sea=z0, grid_m=g)

    # 3. the ground mesh, simplified where it is flat; uv from east/north
    ii, jj = np.mgrid[0:ng - 1, 0:ng - 1]
    a = ii * ng + jj
    faces = np.concatenate([np.stack([a, a + ng, a + 1], -1).reshape(-1, 3),
                            np.stack([a + 1, a + ng, a + ng + 1], -1).reshape(-1, 3)])
    verts = np.stack([GE.ravel(), GN.ravel(), top.ravel()], 1).astype(np.float64)
    target = faces_target or int(cfg.get('mesh_faces', 250000))
    try:
        import fast_simplification
        verts, faces = fast_simplification.simplify(verts.astype(np.float32), faces.astype(np.int32),
                                                    target_reduction=max(0.0, 1 - target / len(faces)))
    except ImportError:
        print('fast_simplification not installed: the ground mesh is not simplified')
    uv = np.stack([(verts[:, 0] + h) / (2 * h), (verts[:, 1] + h) / (2 * h)], 1)

    parts = []   # (name, verts z-up, faces, uv or None, rgba or None)
    parts.append(('ground', np.asarray(verts, float), np.asarray(faces), uv, None))
    for gt in cfg.get('gates', []):
        p = feature_points(cfg, gt)
        mid = p.mean(0)
        dirv = p[-1] - p[0] if len(p) > 1 else np.array([1.0, 0.0])
        yaw = math.degrees(math.atan2(dirv[1], dirv[0])) + float(gt.get('yaw_offset_deg', 0))
        span, clear = float(gt.get('span_m', 3.5)), float(gt['clearance_m'])
        beam, post = float(gt.get('beam_m', 0.2)), float(gt.get('post_m', 0.15))
        gz = float(terrain[np.unravel_index(np.argmin((GE - mid[0]) ** 2 + (GN - mid[1]) ** 2), GE.shape)])
        ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        for k, (dx, cz, sz, w) in enumerate([(-span / 2, (clear + beam) / 2, clear + beam, post),
                                            (span / 2, (clear + beam) / 2, clear + beam, post),
                                            (0, clear + beam / 2, beam, span + post)]):
            v, f = box_mesh([mid[0] + dx * ca, mid[1] + dx * sa, gz + cz], [w if k == 2 else post, post, sz], yaw)
            parts.append((f'gate{k}', v, f, None, gt.get('rgba', [0.45, 0.27, 0.15, 1])))
    def car_parts(session):
        """the cars of one session (entries without "session" are in every variant)"""
        out = []
        for car in cfg.get('cars', []):
            if car.get('session') not in (None, session):
                continue
            p = feature_points(cfg, car)[0]
            gz = float(terrain[np.unravel_index(np.argmin((GE - p[0]) ** 2 + (GN - p[1]) ** 2), GE.shape)])
            hd = math.radians(float(car.get('heading_deg', 0)))
            if 'model' in car:
                # the model is glTF Y-up, nose toward +z, +x its left (docs/models); heading_deg: where
                # the nose points, clockwise from north
                sc = trimesh.load(os.path.join(REPO, car['model']), force='scene')
                T = trimesh.transformations.rotation_matrix(-hd + math.pi, [0, 1, 0])
                T[:3, 3] = [p[0], gz, -p[1]]
                for node in sc.graph.nodes_geometry:
                    M, gname = sc.graph[node]
                    geom = sc.geometry[gname].copy()
                    geom.apply_transform(T @ M)
                    out.append(('car_' + node, geom))
            else:
                L_, W_, H_ = car.get('box', [4.2, 1.8, 1.5])
                v, f = box_mesh([p[0], p[1], gz + H_ / 2], [W_, L_, H_], -math.degrees(hd))
                mat = trimesh.visual.material.PBRMaterial(baseColorFactor=[int(255 * x) for x in car.get('rgba', [0.5, 0.5, 0.5, 1])],
                                                          metallicFactor=0.0, roughnessFactor=0.6)
                m = trimesh.Trimesh(vertices=v, faces=f, visual=trimesh.visual.TextureVisuals(material=mat), process=False)
                m.apply_transform(to_yup)
                out.append((car.get('name', 'parked_car'), m))
        return out

    # 4. scene.glb (Y-up) and collision.bin (Z-up): the base scene, and one per session that
    # has its own cars (scene_<session>.glb)
    to_yup = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)
    from PIL import Image
    img = Image.fromarray(cv2.cvtColor(tex, cv2.COLOR_BGR2RGB))
    base, col_v, col_f = [], [], []
    nv = 0
    for name, v, f, uvs, rgba in parts:
        if uvs is not None:
            mat = trimesh.visual.material.PBRMaterial(baseColorTexture=img, metallicFactor=0.0, roughnessFactor=1.0)
            vis = trimesh.visual.TextureVisuals(uv=uvs, material=mat)
        else:
            mat = trimesh.visual.material.PBRMaterial(baseColorFactor=[int(255 * x) for x in rgba], metallicFactor=0.0,
                                                      roughnessFactor=0.9)
            vis = trimesh.visual.TextureVisuals(material=mat)
        m = trimesh.Trimesh(vertices=v, faces=f, visual=vis, process=False)
        m.apply_transform(to_yup)
        base.append((name, m))
        col_v.append(np.asarray(v, np.float32))
        col_f.append(np.asarray(f, np.uint32) + nv)
        nv += len(v)
    sessions = sorted({c['session'] for c in cfg.get('cars', []) if c.get('session')})
    for session in [None] + sessions:
        scene = trimesh.Scene()
        for name, m in base:
            scene.add_geometry(m, node_name=name, geom_name=name)
        cv_, cf_, n_ = list(col_v), list(col_f), nv
        for name, m in car_parts(session):
            scene.add_geometry(m, node_name=name, geom_name=name)
            cm = m
            if len(m.faces) > 4000:
                try:
                    import fast_simplification
                    vv, ff = fast_simplification.simplify(np.asarray(m.vertices, np.float32), np.asarray(m.faces, np.int32),
                                                          target_reduction=1 - 4000 / len(m.faces))
                    cm = trimesh.Trimesh(vv, ff, process=False)
                except ImportError:
                    pass
            vz = np.asarray(cm.vertices)
            cv_.append(np.stack([vz[:, 0], -vz[:, 2], vz[:, 1]], 1).astype(np.float32))
            cf_.append(np.asarray(cm.faces, np.uint32) + n_)
            n_ += len(vz)
        scene.metadata['extras'] = {'origin_latlon': cfg['origin'], 'frame': 'x east, y up, z south (m)',
                                    'z0_m_above_sea': z0, 'session': session}
        sfx = '' if session is None else '_' + session
        scene.export(os.path.join(scene_dir, f'scene{sfx}.glb'), include_normals=True)   # car.h shades with them
        V = np.concatenate(cv_)
        F = np.concatenate(cf_)
        with open(os.path.join(scene_dir, f'collision{sfx}.bin'), 'wb') as fo:
            fo.write(struct.pack('<II', len(V), len(F)))
            fo.write(V.astype('<f4').tobytes())
            fo.write(F.astype('<u4').tobytes())
    cv2.imwrite(os.path.join(scene_dir, 'texture.jpg'), tex, [cv2.IMWRITE_JPEG_QUALITY, 90])
    preview(scene_dir, cfg, tex, tm)
    print(f'ground {ng}x{ng} at {g} m, {sum(len(f) for f in col_f)} triangles, origin {z0:.2f} m above sea; '
          f'texture {tex.shape[1]} px at {tm} m; sessions with their own cars: {", ".join(sessions) or "none"}')


def en_to_tex(cfg, p, tm):
    h = half(cfg)
    return np.stack([(p[:, 0] + h) / tm, (h - p[:, 1]) / tm], 1)


def preview(scene_dir, cfg, tex, tm):
    v = tex.copy()
    for b in cfg.get('berms', []):
        cv2.polylines(v, [np.round(en_to_tex(cfg, feature_points(cfg, b), tm)).astype(np.int32)], False, (0, 220, 255), 3)
    for cl in cfg.get('cleared', []):
        cv2.polylines(v, [np.round(en_to_tex(cfg, feature_points(cfg, cl), tm)).astype(np.int32)], True, (255, 255, 255), 1)
    for gt in cfg.get('gates', []):
        cv2.polylines(v, [np.round(en_to_tex(cfg, feature_points(cfg, gt), tm)).astype(np.int32)], False, (40, 40, 255), 4)
    for car in cfg.get('cars', []):
        q = en_to_tex(cfg, feature_points(cfg, car), tm)[0]
        cv2.circle(v, tuple(int(x) for x in q), 12, (255, 80, 0) if 'model' in car else (0, 160, 255), 3)
    o = en_to_tex(cfg, np.zeros((1, 2)), tm)[0]
    cv2.drawMarker(v, tuple(int(x) for x in o), (0, 0, 255), cv2.MARKER_CROSS, 30, 3)
    for r in (25, 50, 100):
        cv2.circle(v, tuple(int(x) for x in o), int(r / tm), (255, 255, 255), 1)
    cv2.imwrite(os.path.join(scene_dir, 'preview.jpg'), v, [cv2.IMWRITE_JPEG_QUALITY, 85])


# --- add-image ----------------------------------------------------------

def add_image(scene_dir, path, valid=None, masks=(), note=''):
    """similarity (scale, turn, shift: never stretched) from the image to east/north,
    by SIFT against the built texture, which already holds the earlier images"""
    cfg = load(scene_dir)
    tex = cv2.imread(os.path.join(scene_dir, 'texture.jpg'))
    if tex is None:
        raise SystemExit('build the scene first')
    src = cv2.imread(path if os.path.isabs(path) else os.path.join(scene_dir, path))
    img = {'file': os.path.relpath(os.path.abspath(path), os.path.abspath(scene_dir)), 'note': note,
           'valid': valid or [0, src.shape[0]], 'mask': [list(m) for m in masks]}
    m = image_mask(img, src.shape)
    sift = cv2.SIFT_create(20000)
    k1, d1 = sift.detectAndCompute(cv2.cvtColor(src, cv2.COLOR_BGR2GRAY), m)
    k2, d2 = sift.detectAndCompute(cv2.cvtColor(tex, cv2.COLOR_BGR2GRAY), None)
    good = [a for a, b in cv2.BFMatcher().knnMatch(d1, d2, k=2) if a.distance < 0.8 * b.distance]
    p1 = np.float32([k1[a.queryIdx].pt for a in good])
    p2 = np.float32([k2[a.trainIdx].pt for a in good])
    M, inl = cv2.estimateAffinePartial2D(p1, p2, ransacReprojThreshold=8, maxIters=50000, confidence=0.999)
    if M is None or inl.sum() < 12:
        raise SystemExit(f'could not register ({0 if inl is None else int(inl.sum())} matches): '
                         'give it an image with more of the unchanged surroundings')
    tm = float(cfg.get('texture_m_per_px', 0.2))
    h = half(cfg)
    T = np.array([[tm, 0, -h], [0, -tm, h]], float)    # texture px -> east/north
    A = T[:, :2] @ M[:, :2]
    img['to_en'] = np.hstack([A, (T[:, :2] @ M[:, 2] + T[:, 2])[:, None]]).round(6).tolist()
    print(f'{int(inl.sum())} matches, {abs(np.linalg.det(A)) ** 0.5:.4f} m/px, '
          f'turned {math.degrees(math.atan2(-A[1, 0], A[0, 0])):.1f} deg')
    cfg.setdefault('images', []).append(img)
    save(scene_dir, cfg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    for c in ('fetch', 'build'):
        sub.add_parser(c).add_argument('scene_dir')
    a = sub.add_parser('add-image')
    a.add_argument('scene_dir')
    a.add_argument('image')
    a.add_argument('--valid', help='y0,y1: the rows that are map (no app bars)')
    a.add_argument('--mask', action='append', default=[], help='x0,y0,x1,y1: a button or label to leave out')
    a.add_argument('--note', default='')
    args = ap.parse_args()
    if args.cmd == 'fetch':
        fetch(args.scene_dir)
    elif args.cmd == 'build':
        build(args.scene_dir)
    else:
        add_image(args.scene_dir, args.image, [int(v) for v in args.valid.split(',')] if args.valid else None,
                  [[int(v) for v in m.split(',')] for m in args.mask], args.note)


if __name__ == '__main__':
    main()
