#!/usr/bin/env python3
"""The camera's path from named points on the pilot's car, read in the DVR by eye
(docs/SESSIONS.md, "Low flying from points on the car").

    car_points.py views OUT                          flat textured views of the car's model
    car_points.py lift                               the picks on those views -> 3D (clio3_points.json)
    car_points.py sheets SESSION VIDEO T [T ...] --out DIR   frames enlarged, with a pixel grid

The points: clio3_points.json, in the model's own frame (glTF: +X the car's left, +Y up, +Z its
nose; metres). Readings: <session>/car_points.json, {video: {time: {point: [u, v]}}} in the
DVR's 720x480 storage pixels.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
POINTS = os.path.join(HERE, 'clio3_points.json')
PPM = 400                       # the flat views' pixels per metre
# name: (right, up, look, width m, height m); all centred on (0, 0.75, 0)
VIEWS = {'left': ((0, 0, -1), (0, 1, 0), (-1, 0, 0), 4.4, 1.7),
         'right': ((0, 0, 1), (0, 1, 0), (1, 0, 0), 4.4, 1.7),
         'back': ((-1, 0, 0), (0, 1, 0), (0, 0, 1), 2.2, 1.7),
         'front': ((1, 0, 0), (0, 1, 0), (0, 0, -1), 2.2, 1.7),
         'top': ((-1, 0, 0), (0, 0, 1), (0, -1, 0), 2.2, 4.4)}
CENTRE = np.array([0, 0.75, 0])


def flat_views(model):
    """{view: (BGR picture, the 3D point under each pixel (alpha 0: nothing))}"""
    if os.path.exists('/usr/lib/wsl/lib/libd3d12.so'):
        os.environ.setdefault('GALLIUM_DRIVER', 'd3d12')
    import moderngl
    import trimesh
    s = trimesh.load(model, force='scene')
    ctx = moderngl.create_standalone_context(backend='egl')
    prog = ctx.program(vertex_shader='''#version 330
uniform mat4 P; in vec3 p; in vec2 uv; in vec3 n; out vec2 t; out vec3 w; out vec3 nn;
void main(){ gl_Position = P * vec4(p, 1); t = uv; w = p; nn = n; }''', fragment_shader='''#version 330
uniform sampler2D tex; uniform int has; uniform vec3 col; in vec2 t; in vec3 w; in vec3 nn;
layout(location=0) out vec4 o; layout(location=1) out vec4 pos;
void main(){ o = vec4(has == 1 ? texture(tex, t).rgb : col * (0.5 + 0.5 * abs(normalize(nn).y)), 1); pos = vec4(w, 1); }''')
    parts = []
    for node in s.graph.nodes_geometry:
        M, g = s.graph[node]
        G = s.geometry[g].copy()
        G.apply_transform(M)
        mat, uv = getattr(G.visual, 'material', None), getattr(G.visual, 'uv', None)
        bt, tx = getattr(mat, 'baseColorTexture', None), None
        if bt is not None and uv is not None:
            im = np.asarray(bt.convert('RGB').transpose(1))
            tx = ctx.texture((im.shape[1], im.shape[0]), 3, im.tobytes())
            tx.build_mipmaps()
        f = getattr(mat, 'baseColorFactor', None)
        f = np.full(3, 0.5) if f is None else np.asarray(f, float)[:3] / (255 if np.max(f) > 1 else 1)
        v = np.hstack([G.vertices, uv if uv is not None else np.zeros((len(G.vertices), 2)), G.vertex_normals]).astype('f4')
        parts.append((ctx.vertex_array(prog, [(ctx.buffer(v.tobytes()), '3f 2f 3f', 'p', 'uv', 'n')],
                                       ctx.buffer(np.asarray(G.faces, 'i4').tobytes())), tx, f))
    out = {}
    for name, (r, u, l, w, h) in VIEWS.items():
        W, H = int(w * PPM), int(h * PPM)
        a, b = ctx.texture((W, H), 4), ctx.texture((W, H), 4, dtype='f4')
        fb = ctx.framebuffer([a, b], ctx.depth_renderbuffer((W, H)))
        fb.use()
        fb.clear(0, 0, 0, 0, depth=1)
        ctx.enable(moderngl.DEPTH_TEST)
        P = np.eye(4)
        P[0, :3], P[1, :3], P[2, :3] = np.array(r) * 2 / w, np.array(u) * 2 / h, np.array(l) / 10
        P[:3, 3] = -P[:3, :3] @ CENTRE
        prog['P'].write(P.T.astype('f4').tobytes())
        for vao, tx, f in parts:
            prog['has'].value = int(tx is not None)
            prog['col'].value = tuple(f)
            if tx:
                tx.use(0)
            vao.render()
        img = np.frombuffer(fb.read(components=3), np.uint8).reshape(H, W, 3)[::-1, :, ::-1]
        pos = np.frombuffer(fb.read(components=4, attachment=1, dtype='f4'), 'f4').reshape(H, W, 4)[::-1]
        out[name] = (np.clip(img * 1.6, 0, 255).astype(np.uint8), pos.copy())
    return out


def grid(img, step, scale=1.0, label=2):
    """a pixel grid, labelled in the picture's own pixels (scale: how much it is enlarged)"""
    H, W = img.shape[:2]
    over = img.copy()
    for k, x in enumerate(np.arange(0, W, step * scale)):
        cv2.line(over, (int(x), 0), (int(x), H), (160, 160, 0), 1)
    for k, y in enumerate(np.arange(0, H, step * scale)):
        cv2.line(over, (0, int(y)), (W, int(y)), (160, 160, 0), 1)
    img = cv2.addWeighted(over, 0.45, img, 0.55, 0)
    for k, x in enumerate(np.arange(0, W, step * scale)):
        if k % label == 0:
            cv2.putText(img, str(int(round(x / scale))), (int(x) + 1, 10), 0, 0.36, (0, 255, 255), 1, cv2.LINE_AA)
    for k, y in enumerate(np.arange(0, H, step * scale)):
        if k % label == 0 and k:
            cv2.putText(img, str(int(round(y / scale))), (1, int(y) - 2), 0, 0.36, (0, 255, 255), 1, cv2.LINE_AA)
    return img


def flat_px(view, p):
    r, u, _, w, h = VIEWS[view]
    d = np.asarray(p, float) - CENTRE
    return np.array([w * PPM / 2 + d @ np.array(r) * PPM, h * PPM / 2 - d @ np.array(u) * PPM])


def cmd_views(out):
    os.makedirs(out, exist_ok=True)
    P = json.load(open(POINTS)) if os.path.exists(POINTS) else None
    for name, (img, _) in flat_views(os.path.join(REPO, 'docs/models/clio3/clio3.glb')).items():
        img = grid(img, 40)
        for n, p in (P['points'].items() if P else ()):
            if p.get('view') == name:
                x, y = flat_px(name, p['xyz'])
                cv2.drawMarker(img, (int(round(x)), int(round(y))), (0, 0, 255), cv2.MARKER_CROSS, 11, 1)
                cv2.putText(img, n, (int(x) + 4, int(y) - 4), 0, 0.36, (0, 0, 255), 1, cv2.LINE_AA)
        cv2.imwrite(os.path.join(out, f'{name}.png'), img)


def cmd_lift():
    P = json.load(open(POINTS))
    V = flat_views(os.path.join(REPO, 'docs/models/clio3/clio3.glb'))
    for n, p in P['points'].items():
        if 'px' not in p:
            continue
        u, v = p['px']
        r, up, look, w, h = VIEWS[p['view']]
        pos = V[p['view']][1]
        # the surface under the pick, the outermost within 6 px (holes and gaps skipped)
        win = pos[max(v - 6, 0):v + 7, max(u - 6, 0):u + 7].reshape(-1, 4)
        win = win[win[:, 3] > 0][:, :3]
        q = np.sort(win @ np.array(look, float))
        depth = np.median(q[:max(len(q) // 2, 1)])
        xyz = CENTRE + np.array(r) * (u - w * PPM / 2) / PPM - np.array(up) * (v - h * PPM / 2) / PPM
        look = np.array(look, float)
        p['xyz'] = np.round(xyz - look * (xyz @ look) + look * depth, 4).tolist()
    s = json.dumps(P, indent=1)
    import re
    s = re.sub(r'\[\s+([^\[\]]*?)\s+\]', lambda m: '[' + re.sub(r'\s+', ' ', m.group(1)) + ']', s)
    open(POINTS, 'w').write(s + '\n')
    for n, p in P['points'].items():
        print(f'{n:14s}', p['xyz'])


def read_frames(path, times):
    """{time: frame} by decoding straight through (seeking this codec isn't exact)"""
    c = cv2.VideoCapture(path)
    fps = c.get(cv2.CAP_PROP_FPS)
    want = {int(round(t * fps)): t for t in times}
    out, k, last = {}, 0, max(want)
    while k <= last and c.grab():
        if k in want:
            out[want[k]] = c.retrieve()[1]
        k += 1
    return out


def brighten(f):
    """the dark land lifted, for reading"""
    g = np.clip((f.astype(np.float32) / 255) ** 0.65 * 255 * 1.05, 0, 255).astype(np.uint8)
    return g


def cmd_sheets(session, video, times, out, per=2, scale=2):
    os.makedirs(out, exist_ok=True)
    F = read_frames(os.path.join(session, video), times)
    T = [t for t in times if t in F]
    for i in range(0, len(T), per):
        rows = []
        for t in T[i:i + per]:
            g = cv2.resize(brighten(F[t]), None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
            g = grid(g, 20, scale)
            cv2.putText(g, f'{video[-6:-4]} {t:.3f}', (600, 30), 0, 0.8, (0, 0, 255), 2)
            rows.append(g)
        fn = os.path.join(out, f'{video[-6:-4]}_' + '_'.join(f'{t:g}' for t in T[i:i + per]) + '.jpg')
        cv2.imwrite(fn, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 88])
        print(fn)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('views')
    p.add_argument('out')
    sub.add_parser('lift')
    p = sub.add_parser('sheets')
    p.add_argument('session')
    p.add_argument('video')
    p.add_argument('times', type=float, nargs='+')
    p.add_argument('--out', required=True)
    p.add_argument('--per', type=int, default=2)
    a = ap.parse_args()
    if a.cmd == 'views':
        cmd_views(a.out)
    elif a.cmd == 'lift':
        cmd_lift()
    else:
        cmd_sheets(a.session, a.video, a.times, a.out, a.per)


if __name__ == '__main__':
    main()
