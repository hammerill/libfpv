# Minimal glTF 2.0 binary writer: nodes (with extras and children), meshes
# with several primitives, materials (colour or an embedded JPEG/PNG).
import json, struct
import numpy as np


class Glb:
    def __init__(self):
        self.bin = bytearray()
        self.g = {"asset": {"version": "2.0", "generator": "libfpv docs/models"}, "scene": 0, "scenes": [{"nodes": []}],
                  "nodes": [], "meshes": [], "materials": [], "accessors": [], "bufferViews": [], "buffers": []}

    def _view(self, data, target=None):
        while len(self.bin) % 4: self.bin.append(0)
        v = {"buffer": 0, "byteOffset": len(self.bin), "byteLength": len(data)}
        if target: v["target"] = target
        self.bin += data
        self.g["bufferViews"].append(v)
        return len(self.g["bufferViews"]) - 1

    def _acc(self, arr, kind, target):
        arr = np.ascontiguousarray(arr)
        comp = 5126 if arr.dtype == np.float32 else 5125
        a = {"bufferView": self._view(arr.tobytes(), target), "componentType": comp, "count": int(arr.shape[0]),
             "type": kind}
        if kind == "VEC3" and comp == 5126:
            a["min"] = arr.min(0).tolist()
            a["max"] = arr.max(0).tolist()
        self.g["accessors"].append(a)
        return len(self.g["accessors"]) - 1

    def material(self, name, color=(1, 1, 1, 1), image=None, mime="image/jpeg", blend=False, metallic=0.0,
                 roughness=0.8, double=True):
        m = {"name": name, "doubleSided": double,
             "pbrMetallicRoughness": {"baseColorFactor": list(map(float, color)), "metallicFactor": metallic,
                                      "roughnessFactor": roughness}}
        if image is not None:
            self.g.setdefault("images", []).append({"bufferView": self._view(image), "mimeType": mime})
            self.g.setdefault("samplers", [{"magFilter": 9729, "minFilter": 9987}])
            self.g.setdefault("textures", []).append({"sampler": 0, "source": len(self.g["images"]) - 1})
            m["pbrMetallicRoughness"]["baseColorTexture"] = {"index": len(self.g["textures"]) - 1}
        if blend: m["alphaMode"] = "BLEND"
        self.g["materials"].append(m)
        return len(self.g["materials"]) - 1

    def mesh(self, name, prims):
        """prims: list of dicts with pos (n,3), idx (m,3), optional nrm, uv, material"""
        out = []
        for p in prims:
            if len(p["idx"]) == 0: continue
            pos = np.asarray(p["pos"], np.float32)
            at = {"POSITION": self._acc(pos, "VEC3", 34962)}
            if p.get("nrm") is not None: at["NORMAL"] = self._acc(np.asarray(p["nrm"], np.float32), "VEC3", 34962)
            if p.get("uv") is not None: at["TEXCOORD_0"] = self._acc(np.asarray(p["uv"], np.float32), "VEC2", 34962)
            pr = {"attributes": at, "indices": self._acc(np.asarray(p["idx"], np.uint32).reshape(-1), "SCALAR", 34963)}
            if p.get("material") is not None: pr["material"] = p["material"]
            out.append(pr)
        self.g["meshes"].append({"name": name, "primitives": out})
        return len(self.g["meshes"]) - 1

    def node(self, name, mesh=None, translation=None, rotation=None, extras=None, parent=None):
        n = {"name": name}
        if mesh is not None: n["mesh"] = mesh
        if translation is not None: n["translation"] = list(map(float, translation))
        if rotation is not None: n["rotation"] = list(map(float, rotation))
        if extras: n["extras"] = extras
        self.g["nodes"].append(n)
        i = len(self.g["nodes"]) - 1
        if parent is None: self.g["scenes"][0]["nodes"].append(i)
        else: self.g["nodes"][parent].setdefault("children", []).append(i)
        return i

    def write(self, path, extras=None):
        if extras: self.g["asset"]["extras"] = extras
        for k in ("materials", "meshes"):
            if not self.g[k]: del self.g[k]
        while len(self.bin) % 4: self.bin.append(0)
        self.g["buffers"] = [{"byteLength": len(self.bin)}]
        js = json.dumps(self.g, separators=(",", ":")).encode()
        js += b" " * ((4 - len(js) % 4) % 4)
        total = 12 + 8 + len(js) + 8 + len(self.bin)
        with open(path, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total))
            f.write(struct.pack("<II", len(js), 0x4E4F534A)); f.write(js)
            f.write(struct.pack("<II", len(self.bin), 0x004E4942)); f.write(self.bin)
