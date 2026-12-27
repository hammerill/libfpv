# COLMAP structure-from-motion over both videos' frames, in one model, so
# the doors-open frames share the closed car's coordinates.
# usage: sfm.py workdir      (workdir has images/ and images_open/)
import os, sys, itertools, subprocess
work = os.path.abspath(sys.argv[1])
img = os.path.join(work, "all")
os.makedirs(img, exist_ok=True)
for d in ("images", "images_open"):
    for f in sorted(os.listdir(os.path.join(work, d))):
        dst = os.path.join(img, f)
        if not os.path.exists(dst): os.symlink(os.path.join(work, d, f), dst)
names = sorted(os.listdir(img))
closed = [n for n in names if n.startswith("c")]
opened = [n for n in names if n.startswith("o")]
db = os.path.join(work, "db.db")
T = "4"  # threads: WSL has ~7 GB
def colmap(*a): subprocess.check_call(["colmap", *a])

if not os.path.exists(db):
    # one camera per video: same lens, its own stabilisation crop
    colmap("feature_extractor", "--database_path", db, "--image_path", img,
           "--ImageReader.camera_model", "OPENCV",            "--SiftExtraction.max_image_size", "2400", "--SiftExtraction.max_num_features", "10000",
           "--SiftExtraction.num_threads", T, "--SiftExtraction.use_gpu", "0")
    # cameras: one per video (feature_extractor made one per image above)
    import sqlite3
    con = sqlite3.connect(db)
    cams = {r[0]: r[1] for r in con.execute("select name, camera_id from images")}
    cc, co = cams[closed[0]], cams[opened[0]]
    con.execute("update images set camera_id=? where name like 'c%'", (cc,))
    con.execute("update images set camera_id=? where name like 'o%'", (co,))
    con.execute("delete from cameras where camera_id not in (?,?)", (cc, co))
    # prior: 27 mm equivalent over the 16:9 crop, plus stabilisation margin
    import struct
    f = 3050.0
    params = struct.pack("8d", f, f, 1920, 1080, 0, 0, 0, 0)
    con.execute("update cameras set params=?, prior_focal_length=1 where camera_id in (?,?)", (params, cc, co))
    con.commit()
    con.close()

pairs = set()
def add(a, b):
    if a != b: pairs.add(tuple(sorted((a, b))))
for seq in (closed, opened):
    for i, a in enumerate(seq):
        for b in seq[i + 1:i + 16]: add(a, b)
for seq, s in ((closed, 3), (opened, 3)):
    sub = seq[::s]
    for a, b in itertools.combinations(sub, 2): add(a, b)
for a in closed[::3]:
    for b in opened[::2]: add(a, b)
pf = os.path.join(work, "pairs.txt")
open(pf, "w").write("".join(f"{a} {b}\n" for a, b in sorted(pairs)))
print(len(pairs), "pairs")
colmap("matches_importer", "--database_path", db, "--match_list_path", pf, "--match_type", "pairs",
       "--SiftMatching.num_threads", T, "--SiftMatching.use_gpu", "0", "--SiftMatching.guided_matching", "1")
os.makedirs(os.path.join(work, "sparse"), exist_ok=True)
colmap("mapper", "--database_path", db, "--image_path", img, "--output_path", os.path.join(work, "sparse"),
       "--Mapper.num_threads", T, "--Mapper.ba_refine_principal_point", "0", "--Mapper.multiple_models", "0")
