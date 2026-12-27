# montage.py prefix out.png  -> joins the tiles preview.py rendered into a grid (4 per row)
import sys, json, cv2, numpy as np
out, dst = sys.argv[1], sys.argv[2]
tiles = [cv2.imread(p) for p in json.load(open(out + ".tiles.json"))]
while len(tiles) % 4: tiles.append(np.zeros_like(tiles[0]))
rows = [np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]
img = np.vstack(rows)
scale = 2400 / img.shape[1]
cv2.imwrite(dst, cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA))
