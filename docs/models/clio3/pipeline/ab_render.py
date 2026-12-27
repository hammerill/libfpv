# blender -b -P ab_render.py -- model.glb cams.json outdir
# Renders the model (car frame) from each camera in cams.json (pinhole, no
# distortion: ab.py applies the lens's distortion afterwards).
# cams.json: [{"name", "w", "h", "fx", "fy", "cx", "cy", "C": [3] car frame, "R": 3x3 car->camera (OpenCV)}]
import bpy, sys, json, mathutils, math
argv = sys.argv[sys.argv.index("--") + 1:]
src, cj, outdir = argv[:3]
OPEN = float(argv[3]) if len(argv) > 3 else 0.0
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
g2b = lambda v: mathutils.Vector((v[0], -v[2], v[1]))
for ob in bpy.context.scene.objects:
    if "part" not in ob.keys() or not OPEN: continue
    if ob["part"] == "door":
        ob.rotation_mode = "QUATERNION"
        ob.rotation_quaternion = mathutils.Quaternion(g2b(list(ob["axis"])), math.radians(ob["open_deg"] * OPEN)) @ ob.rotation_quaternion
    elif ob["part"] == "window":
        ob.location = ob.location + g2b(list(ob["travel"])) * OPEN
sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"
sc.display.shading.light = "FLAT"
sc.display.shading.color_type = "TEXTURE"
sc.render.film_transparent = True
sc.render.image_settings.color_mode = "RGBA"
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); sc.collection.objects.link(cam); sc.camera = cam
G = mathutils.Matrix(((1, 0, 0), (0, 0, -1), (0, 1, 0)))  # car -> blender
F = mathutils.Matrix(((1, 0, 0), (0, -1, 0), (0, 0, -1)))  # OpenCV camera -> blender camera axes
for c in json.load(open(cj)):
    sc.render.resolution_x, sc.render.resolution_y = c["w"], c["h"]
    cam.data.sensor_fit = "HORIZONTAL"
    cam.data.sensor_width = 36.0
    cam.data.lens = c["fx"] / c["w"] * 36.0
    cam.data.shift_x = -(c["cx"] - c["w"] / 2) / c["w"]
    cam.data.shift_y = (c["cy"] - c["h"] / 2) / c["w"]
    cam.data.clip_start = 0.05
    Rcc = mathutils.Matrix(c["R"])  # car -> opencv cam
    Rb = G @ Rcc.transposed() @ F  # blender cam -> blender world
    M = Rb.to_4x4(); M.translation = G @ mathutils.Vector(c["C"])
    cam.matrix_world = M
    sc.render.filepath = f"{outdir}/{c['name']}.png"
    bpy.ops.render.render(write_still=True)
