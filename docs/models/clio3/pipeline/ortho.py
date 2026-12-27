# blender -b -P ortho.py -- model.glb out_prefix
# Orthographic textured views in the car frame (glTF: +X left, +Y up, +Z nose)
# at PPM pixels per metre, image centre = car-frame point CENTRE[view].
# left: looks along -X (right of image = rear, -Z); back: looks along +Z
# (right of image = -X? see MAP); top: looks down -Y (up of image = nose).
import bpy, sys, mathutils, json
argv = sys.argv[sys.argv.index("--") + 1:]
src, out = argv[:2]
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=src)
sc = bpy.context.scene
sc.render.engine = "BLENDER_WORKBENCH"
sc.display.shading.light = "FLAT"
sc.display.shading.color_type = "TEXTURE"
sc.world = bpy.data.worlds.new("w"); sc.world.color = (0, 0, 0)
PPM = 500
cam = bpy.data.objects.new("cam", bpy.data.cameras.new("cam")); sc.collection.objects.link(cam); sc.camera = cam
cam.data.type = "ORTHO"
# blender coords: car X -> X, car Y -> Z, car Z -> -Y
views = {  # name: (location, look-at, width m, height m)
    "left": ((6, 0, 0.8), (0, 0, 0.8), 4.6, 1.8),
    "right": ((-6, 0, 0.8), (0, 0, 0.8), 4.6, 1.8),
    "back": ((0, 6, 0.8), (0, 0, 0.8), 2.2, 1.8),
    "front": ((0, -6, 0.8), (0, 0, 0.8), 2.2, 1.8),
    "top": ((0, 0, 6), (0, 0, 0), 2.2, 4.6),
}
for name, (loc, at, w, h) in views.items():
    cam.location = loc
    d = mathutils.Vector(at) - mathutils.Vector(loc)
    cam.rotation_euler = d.to_track_quat("-Z", "Y" if name != "top" else "Y").to_euler()
    if name == "top": cam.rotation_euler = (0, 0, 0)
    cam.data.ortho_scale = max(w, h)
    sc.render.resolution_x, sc.render.resolution_y = int(w * PPM), int(h * PPM)
    sc.render.filepath = f"{out}_{name}.png"
    bpy.ops.render.render(write_still=True)
