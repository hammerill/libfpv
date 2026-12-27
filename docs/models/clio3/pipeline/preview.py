# blender -b -P preview.py -- mesh.(ply|glb|obj) align.json|none out.png [shaded|color|both]
# Renders the mesh in the car frame from four sides (Workbench), with the
# spec box (4032 x 1720 x 1497 mm) drawn as wire.
# Car frame in Blender: +X left, -Y nose, +Z up (glTF importer convention).
import bpy, sys, json, math, mathutils, os
argv = sys.argv[sys.argv.index("--") + 1:]
src, al, out = argv[:3]
mode = argv[3] if len(argv) > 3 else "both"
bpy.ops.wm.read_factory_settings(use_empty=True)
if src.endswith(".ply"): bpy.ops.wm.ply_import(filepath=src)
elif src.endswith(".obj"): bpy.ops.wm.obj_import(filepath=src, forward_axis="NEGATIVE_Z", up_axis="Y")
elif src.endswith(".obj"): bpy.ops.wm.obj_import(filepath=src)
else: bpy.ops.import_scene.gltf(filepath=src)
objs = [o for o in bpy.context.scene.objects if o.type == "MESH"]
OPEN = float(argv[4]) if len(argv) > 4 else 0.0
for ob in bpy.context.scene.objects:
    if "part" not in ob.keys() or not OPEN: continue
    g2b = lambda v: mathutils.Vector((v[0], -v[2], v[1]))
    if ob["part"] == "door":
        ob.rotation_mode = "QUATERNION"
        ob.rotation_quaternion = mathutils.Quaternion(g2b(list(ob["axis"])), math.radians(ob["open_deg"] * OPEN)) @ ob.rotation_quaternion
    elif ob["part"] == "window":
        ob.location = ob.location + g2b(list(ob["travel"])) * OPEN
if al != "none":
    a = json.load(open(al))
    R = mathutils.Matrix(a["R"]); s = a["scale"]; o = mathutils.Vector(a["origin"])
    # car (glTF) -> blender: (x, y, z) -> (x, -z, y)
    G = mathutils.Matrix(((1, 0, 0), (0, 0, -1), (0, 1, 0)))
    M3 = G @ R * s
    M = M3.to_4x4()
    M.translation = -(M3 @ o)
    for ob in objs: ob.matrix_world = M @ ob.matrix_world
# spec box
bpy.ops.mesh.primitive_cube_add(size=1, location=(0, 0, 1.497 / 2))
box = bpy.context.object
box.scale = (1.72, 4.032, 1.497)
box.display_type = "WIRE"
mod = box.modifiers.new("w", "WIREFRAME"); mod.thickness = 0.008
sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"
sc.display.shading.light = "STUDIO"
sc.display.shading.show_cavity = True
sc.render.resolution_x, sc.render.resolution_y = 960, 600
sc.world = bpy.data.worlds.new("w"); sc.world.color = (0.05, 0.06, 0.08)
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam"))
sc.collection.objects.link(cam); sc.camera = cam
cam.data.lens = 50
views = {"q": (5.5, -6.5, 2.6), "side": (8.5, 0, 0.9), "back": (-2.5, 8.0, 2.2), "top": (0.01, -0.5, 11)}
if os.environ.get("VIEWS") == "cabin":
    views = {"cabin": ((0.0, 0.9, 1.25), (0.2, -0.6, 0.85)), "door": ((2.6, 0.1, 1.3), (0, -0.3, 0.8)),
             "boot": ((-0.3, 3.6, 1.6), (0, 1.2, 0.7)), "q": ((5.5, -6.5, 2.6), (0, 0, 0.7))}
if os.environ.get("VIEWS") == "detail":
    views = {"mirror": ((2.2, -1.9, 1.35), (0.85, -0.6, 0.95)), "mirrorb": ((1.6, 0.9, 1.25), (0.85, -0.6, 0.95)),
             "roof": ((0.01, -0.3, 5.5), (0, -0.3, 1.2)), "roofq": ((3.0, 3.2, 3.2), (0, -0.2, 1.3))}
import os, subprocess
tiles = []
for colour in ({"both": ["shaded", "color"], "texboth": ["shaded", "tex"]}.get(mode, [mode])):
    sc.display.shading.color_type = {"color": "VERTEX", "tex": "TEXTURE"}.get(colour, "MATERIAL")
    if colour == "tex": sc.display.shading.light = "FLAT"
    if colour == "color": sc.display.shading.light = "FLAT"
    for name, pos in views.items():
        at = (0, 0, 0.7)
        if isinstance(pos[0], tuple): pos, at = pos
        cam.location = pos
        cam.data.lens = 18 if name in ("cabin",) else 50 if name in ("q", "side", "back", "top") else 35 if name.startswith("roof") else 28
        d = mathutils.Vector(at) - mathutils.Vector(pos)
        cam.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        p = f"{out}.{colour}.{name}.png"
        sc.render.filepath = p
        bpy.ops.render.render(write_still=True)
        tiles.append(p)
json.dump(tiles, open(out + ".tiles.json", "w"))
