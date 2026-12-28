#!/usr/bin/env python3
"""Per-frame camera motion of one video: image shift x/y (px at 360x240), rotation (deg)
and the RANSAC inlier ratio, plus mean brightness. Called by sync.py, one process per video.

Usage: flow_worker.py VIDEO OUT.npz
"""
import sys, subprocess
import numpy as np, cv2

src, out = sys.argv[1], sys.argv[2]
W, H = 360, 240
p = subprocess.Popen(['ffmpeg', '-v', 'error', '-i', src, '-an', '-vf', f'scale={W}:{H}', '-pix_fmt', 'gray',
                      '-f', 'rawvideo', '-'], stdout=subprocess.PIPE)
# Track only the middle of the picture: the OSD sits along the edges and doesn't move.
mask = np.zeros((H, W), np.uint8)
mask[int(H * 0.125):int(H * 0.83), int(W * 0.17):int(W * 0.75)] = 255
prev, res, bright = None, [], []
while True:
    b = p.stdout.read(W * H)
    if len(b) < W * H:
        break
    f = np.frombuffer(b, np.uint8).reshape(H, W)
    bright.append(f.mean())
    r = [np.nan] * 4
    if prev is not None:
        pts = cv2.goodFeaturesToTrack(prev, 200, 0.01, 6, mask=mask)
        if pts is not None and len(pts) >= 12:
            nxt, st, _ = cv2.calcOpticalFlowPyrLK(prev, f, pts, None, winSize=(21, 21), maxLevel=3)
            ok = st.ravel() == 1
            if ok.sum() >= 10:
                M, inl = cv2.estimateAffinePartial2D(pts[ok], nxt[ok], method=cv2.RANSAC, ransacReprojThreshold=2.0)
                if M is not None:
                    c = np.array([W / 2, H / 2])
                    tc = M[:, :2] @ c + M[:, 2] - c   # shift of the image centre
                    r = [tc[0], tc[1], np.degrees(np.arctan2(M[1, 0], M[0, 0])), inl.sum() / len(inl)]
    res.append(r)
    prev = f
np.savez(out, flow=np.array(res, float), bright=np.array(bright))
