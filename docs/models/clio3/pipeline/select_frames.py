# Pick the sharpest frame in each window of a video, then export those at
# full resolution, tone mapped from HLG to SDR.
# usage: select_frames.py video.MOV outdir prefix every_s
import subprocess, sys, os, numpy as np, cv2

video, out, prefix, every = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
os.makedirs(out, exist_ok=True)
W, H = 640, 360
TM = "zscale=t=linear:npl=180,format=gbrpf32le,zscale=p=bt709,tonemap=hable:desat=0,zscale=t=bt709:m=bt709:r=tv,format=yuv420p"
fps = 60000 / 1001
p = subprocess.Popen(["ffmpeg", "-v", "error", "-i", video, "-vf", f"scale={W}:{H},format=gray", "-f", "rawvideo", "-"],
                     stdout=subprocess.PIPE)
scores = []
while True:
    b = p.stdout.read(W * H)
    if len(b) < W * H: break
    g = np.frombuffer(b, np.uint8).reshape(H, W).astype(np.float32)
    scores.append(cv2.Laplacian(g, cv2.CV_32F).var())
scores = np.array(scores)
n = len(scores)
win = max(1, int(round(every * fps)))
picks = [s + int(np.argmax(scores[s:s + win])) for s in range(0, n - win // 2, win)]
print(n, "frames,", len(picks), "picks, median sharpness", np.median(scores[picks]))
sel = "+".join(f"eq(n\\,{i})" for i in picks)
# select by frame number, export full res
cmd = ["ffmpeg", "-v", "error", "-i", video, "-vf", f"select='{sel}',{TM}", "-fps_mode", "passthrough", "-q:v", "2",
       os.path.join(out, prefix + "_%04d.jpg")]
subprocess.check_call(cmd)
# rename to frame numbers so the time is known
files = sorted(f for f in os.listdir(out) if f.startswith(prefix + "_"))
for f, i in zip(files, picks):
    os.rename(os.path.join(out, f), os.path.join(out, f"{prefix}{i:05d}.jpg"))
