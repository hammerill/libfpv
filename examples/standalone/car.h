// examples/standalone/car.h - a car parked in the test level, from a glTF
// binary (.glb, docs/models/clio3): drawn textured, with libfpv collision
// that follows its doors, tailgate and windows as they open.
//
// The model's nodes say what moves, in their glTF "extras":
//   {"part": "door", "axis": [x,y,z], "open_deg": 65, "seconds": 0.9, "key": 1}
//      turns about the node's origin (the hinge) around `axis` (node space)
//   {"part": "window", "travel": [x,y,z], "seconds": 3, "key": 6}
//      slides by `travel` (node space), inside its door
//   {"collision_mesh": n}  collide with mesh n instead of the drawn one
// Every node without "part" (and not below one) is the body: static
// surfaces. A moving part is a surface object (fpv_surface_object_create)
// moved with the pose it is drawn at.
//
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#pragma once

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#include "stb/stb_image.h"

struct Car {
    struct Prim {
        std::vector<float> pos;  // xyz, node space
        std::vector<float> vtx;  // pos3 nrm3 uv2, for drawing
        std::vector<uint32_t> idx;
        int material = -1;
        GLuint vao = 0, vbo = 0, ebo = 0;
    };
    struct Mesh_ {
        std::vector<Prim> prims;
    };
    struct Material {
        float color[4] = {1, 1, 1, 1};
        GLuint tex = 0;
        bool blend = false;
    };
    struct Node {
        std::string name;
        M4 local = identity();  // rest pose, relative to the parent
        int parent = -1, mesh = -1, collisionMesh = -1;
        int part = 0;           // 0 body, 1 door (turns), 2 window (slides)
        V3 axis{0, 1, 0}, travel{0, 0, 0};
        float openDeg = 0, seconds = 1;
        int key = -1;           // '0'..'9', -1 none
        float value = 0, target = 0;  // 0 closed .. 1 open
        uint32_t objectId = 0;
        M4 world = identity();  // drawn pose, updated by update()
    };
    std::vector<Mesh_> meshes;
    std::vector<Material> materials;
    std::vector<Node> nodes;
    std::vector<float> staticPos;  // the body in world space, for fpv_static_surfaces_load
    std::vector<uint32_t> staticIdx;
    M4 placement = identity();
    GLuint prog = 0;
    bool loaded = false;

    static M4 fromTRS(const nlohmann::json &n) {
        M4 m = identity();
        if (n.contains("matrix")) {
            for (int i = 0; i < 16; i++) m.m[i] = n["matrix"][i].get<float>();
            return m;
        }
        float q[4] = {0, 0, 0, 1};
        if (n.contains("rotation"))
            for (int i = 0; i < 4; i++) q[i] = n["rotation"][i].get<float>();
        m = fromQuat(q);
        if (n.contains("scale"))
            for (int c = 0; c < 3; c++)
                for (int r = 0; r < 3; r++) m.m[c * 4 + r] *= n["scale"][c].get<float>();
        if (n.contains("translation"))
            for (int i = 0; i < 3; i++) m.m[12 + i] = n["translation"][i].get<float>();
        return m;
    }
    static V3 xform(const M4 &m, V3 p) {
        return {m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z + m.m[12], m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z + m.m[13],
                m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z + m.m[14]};
    }
    // a rotation about a unit axis
    static M4 axisAngle(V3 a, float ang) {
        float s = std::sin(ang / 2);
        float q[4] = {a.x * s, a.y * s, a.z * s, std::cos(ang / 2)};
        return fromQuat(q);
    }
    // position + rotation of a rigid matrix, for libfpv
    static fpv_transform toTransform(const M4 &m) {
        fpv_transform t{};
        t.position[0] = m.m[12], t.position[1] = m.m[13], t.position[2] = m.m[14];
        float m00 = m.m[0], m11 = m.m[5], m22 = m.m[10], tr = m00 + m11 + m22;
        float *q = t.rotation;
        if (tr > 0) {
            float s = std::sqrt(tr + 1) * 2;
            q[3] = s / 4, q[0] = (m.m[6] - m.m[9]) / s, q[1] = (m.m[8] - m.m[2]) / s, q[2] = (m.m[1] - m.m[4]) / s;
        } else if (m00 > m11 && m00 > m22) {
            float s = std::sqrt(1 + m00 - m11 - m22) * 2;
            q[3] = (m.m[6] - m.m[9]) / s, q[0] = s / 4, q[1] = (m.m[4] + m.m[1]) / s, q[2] = (m.m[8] + m.m[2]) / s;
        } else if (m11 > m22) {
            float s = std::sqrt(1 + m11 - m00 - m22) * 2;
            q[3] = (m.m[8] - m.m[2]) / s, q[0] = (m.m[4] + m.m[1]) / s, q[1] = s / 4, q[2] = (m.m[9] + m.m[6]) / s;
        } else {
            float s = std::sqrt(1 + m22 - m00 - m11) * 2;
            q[3] = (m.m[1] - m.m[4]) / s, q[0] = (m.m[8] + m.m[2]) / s, q[1] = (m.m[9] + m.m[6]) / s, q[2] = s / 4;
        }
        return t;
    }

    // Reads a .glb (the subset docs/models writes: triangles, float
    // POSITION/NORMAL/TEXCOORD_0, uint16/uint32 indices, embedded images).
    bool load(const std::string &path) {
        SDL_IOStream *io = SDL_IOFromFile(path.c_str(), "rb");
        if (!io) {
            std::fprintf(stderr, "car: cannot open %s\n", path.c_str());
            return false;
        }
        size_t size = 0;
        unsigned char *file = (unsigned char *)SDL_LoadFile_IO(io, &size, true);
        if (!file) return false;
        std::vector<unsigned char> data(file, file + size);
        SDL_free(file);
        auto u32 = [&](size_t o) { return o + 4 <= data.size() ? *(const uint32_t *)&data[o] : 0u; };
        if (u32(0) != 0x46546C67u) {  // "glTF"
            std::fprintf(stderr, "car: %s is not a .glb\n", path.c_str());
            return false;
        }
        uint32_t jsonLen = u32(12);
        nlohmann::json g = nlohmann::json::parse(data.begin() + 20, data.begin() + 20 + jsonLen, nullptr, false);
        if (g.is_discarded()) return false;
        size_t binOff = 20 + jsonLen + 8;
        auto view = [&](int i, size_t &len) -> const unsigned char * {
            const auto &bv = g["bufferViews"][i];
            len = bv["byteLength"].get<size_t>();
            return &data[binOff + bv.value("byteOffset", (size_t)0)];
        };
        // accessor -> floats (n components) or indices
        auto floats = [&](int a, int n) {
            const auto &ac = g["accessors"][a];
            size_t len, count = ac["count"].get<size_t>();
            const unsigned char *p = view(ac["bufferView"].get<int>(), len) + ac.value("byteOffset", (size_t)0);
            size_t stride = g["bufferViews"][ac["bufferView"].get<int>()].value("byteStride", (size_t)(n * 4));
            std::vector<float> out(count * n);
            for (size_t i = 0; i < count; i++) std::memcpy(&out[i * n], p + i * stride, (size_t)n * 4);
            return out;
        };
        auto indices = [&](int a) {
            const auto &ac = g["accessors"][a];
            size_t len, count = ac["count"].get<size_t>();
            const unsigned char *p = view(ac["bufferView"].get<int>(), len) + ac.value("byteOffset", (size_t)0);
            std::vector<uint32_t> out(count);
            int ct = ac["componentType"].get<int>();
            for (size_t i = 0; i < count; i++)
                out[i] = ct == 5125 ? ((const uint32_t *)p)[i] : ct == 5123 ? ((const uint16_t *)p)[i] : p[i];
            return out;
        };
        std::vector<GLuint> images;
        for (const auto &im : g.value("images", nlohmann::json::array())) {
            size_t len;
            const unsigned char *p = view(im["bufferView"].get<int>(), len);
            int w, h, c;
            unsigned char *px = stbi_load_from_memory(p, (int)len, &w, &h, &c, 4);
            GLuint t = 0;
            if (px) {
                glGenTextures(1, &t);
                glBindTexture(GL_TEXTURE_2D, t);
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
                glGenerateMipmap(GL_TEXTURE_2D);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                stbi_image_free(px);
            }
            images.push_back(t);
        }
        for (const auto &m : g.value("materials", nlohmann::json::array())) {
            Material mt;
            const auto pbr = m.value("pbrMetallicRoughness", nlohmann::json::object());
            if (pbr.contains("baseColorFactor"))
                for (int i = 0; i < 4; i++) mt.color[i] = pbr["baseColorFactor"][i].get<float>();
            if (pbr.contains("baseColorTexture")) {
                int ti = pbr["baseColorTexture"]["index"].get<int>();
                int src = g["textures"][ti]["source"].get<int>();
                if (src >= 0 && src < (int)images.size()) mt.tex = images[(size_t)src];
            }
            mt.blend = m.value("alphaMode", std::string("OPAQUE")) == "BLEND";
            materials.push_back(mt);
        }
        for (const auto &m : g["meshes"]) {
            Mesh_ mesh;
            for (const auto &pr : m["primitives"]) {
                Prim p;
                const auto &at = pr["attributes"];
                p.pos = floats(at["POSITION"].get<int>(), 3);
                size_t n = p.pos.size() / 3;
                std::vector<float> nrm = at.contains("NORMAL") ? floats(at["NORMAL"].get<int>(), 3) : std::vector<float>(n * 3, 0);
                std::vector<float> uv = at.contains("TEXCOORD_0") ? floats(at["TEXCOORD_0"].get<int>(), 2) : std::vector<float>(n * 2, 0);
                if (pr.contains("indices")) {
                    p.idx = indices(pr["indices"].get<int>());
                } else {
                    for (uint32_t i = 0; i < n; i++) p.idx.push_back(i);
                }
                p.material = pr.value("material", -1);
                p.vtx.resize(n * 8);
                for (size_t i = 0; i < n; i++) {
                    std::memcpy(&p.vtx[i * 8], &p.pos[i * 3], 12);
                    std::memcpy(&p.vtx[i * 8 + 3], &nrm[i * 3], 12);
                    std::memcpy(&p.vtx[i * 8 + 6], &uv[i * 2], 8);
                }
                mesh.prims.push_back(std::move(p));
            }
            meshes.push_back(std::move(mesh));
        }
        const auto &gn = g["nodes"];
        nodes.resize(gn.size());
        for (size_t i = 0; i < gn.size(); i++) {
            const auto &n = gn[i];
            Node &nd = nodes[i];
            nd.name = n.value("name", std::string());
            nd.local = fromTRS(n);
            nd.mesh = n.value("mesh", -1);
            for (const auto &c : n.value("children", nlohmann::json::array())) nodes[c.get<size_t>()].parent = (int)i;
            if (!n.contains("extras")) continue;
            const auto &x = n["extras"];
            std::string part = x.value("part", std::string());
            nd.part = part == "door" ? 1 : part == "window" ? 2 : 0;
            if (x.contains("axis")) nd.axis = norm({x["axis"][0].get<float>(), x["axis"][1].get<float>(), x["axis"][2].get<float>()});
            if (x.contains("travel")) nd.travel = {x["travel"][0].get<float>(), x["travel"][1].get<float>(), x["travel"][2].get<float>()};
            nd.openDeg = x.value("open_deg", 0.0f);
            nd.seconds = std::max(0.05f, x.value("seconds", 1.0f));
            if (x.contains("key")) nd.key = '0' + x["key"].get<int>();
            nd.collisionMesh = x.value("collision_mesh", -1);
        }
        // only nodes the scene shows
        std::vector<bool> shown(nodes.size(), false);
        std::function<void(int)> mark = [&](int i) {
            shown[(size_t)i] = true;
            for (const auto &c : gn[(size_t)i].value("children", nlohmann::json::array())) mark(c.get<int>());
        };
        for (const auto &r : g["scenes"][g.value("scene", 0)]["nodes"]) mark(r.get<int>());
        for (size_t i = 0; i < nodes.size(); i++)
            if (!shown[i]) nodes[i].mesh = -1, nodes[i].part = 0, nodes[i].collisionMesh = -1;
        for (auto &m : meshes)
            for (auto &p : m.prims) {
                glGenVertexArrays(1, &p.vao);
                glGenBuffers(1, &p.vbo);
                glGenBuffers(1, &p.ebo);
                glBindVertexArray(p.vao);
                glBindBuffer(GL_ARRAY_BUFFER, p.vbo);
                glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(p.vtx.size() * 4), p.vtx.data(), GL_STATIC_DRAW);
                glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, p.ebo);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(p.idx.size() * 4), p.idx.data(), GL_STATIC_DRAW);
                for (int a = 0; a < 3; a++) {
                    glEnableVertexAttribArray((GLuint)a);
                    glVertexAttribPointer((GLuint)a, a == 2 ? 2 : 3, GL_FLOAT, GL_FALSE, 32, (void *)(size_t)(a * 12));
                }
                glBindVertexArray(0);
                p.vtx.clear();
                p.vtx.shrink_to_fit();
            }
        loaded = true;
        return true;
    }

    // the moving part a node belongs to (itself or an ancestor), -1 = body
    int movingOwner(int i) const {
        for (; i >= 0; i = nodes[(size_t)i].parent)
            if (nodes[(size_t)i].part) return i;
        return -1;
    }
    // node's pose: placement, rest pose and each moving ancestor's opening
    M4 pose(int i) const {
        const Node &n = nodes[(size_t)i];
        M4 m = n.parent >= 0 ? pose(n.parent) : placement;
        m = mul(m, n.local);
        if (n.part == 1) m = mul(m, axisAngle(n.axis, n.openDeg * 3.14159265f / 180 * smooth(n.value)));
        if (n.part == 2) m = mul(m, translate(n.travel * n.value));
        return m;
    }
    static float smooth(float v) { return v * v * (3 - 2 * v); }

    // collision: the body as static surfaces (into `extra`, loaded with the
    // level), each moving part as a surface object
    void createCollision(std::vector<fpv_mesh> &statics) {
        for (size_t i = 0; i < nodes.size(); i++) nodes[i].world = pose((int)i);
        staticPos.clear(), staticIdx.clear();
        // objects: one per moving node, its own meshes and those of its
        // non-moving descendants, in its own space
        for (size_t i = 0; i < nodes.size(); i++) {
            int src = nodes[i].collisionMesh >= 0 ? nodes[i].collisionMesh : nodes[i].mesh;
            if (src < 0) continue;
            int owner = movingOwner((int)i);
            M4 toOwner = owner < 0 ? nodes[i].world : relative(owner, (int)i);
            auto &posOut = owner < 0 ? staticPos : partPos[owner];
            auto &idxOut = owner < 0 ? staticIdx : partIdx[owner];
            for (const Prim &p : meshes[(size_t)src].prims) {
                uint32_t base = (uint32_t)(posOut.size() / 3);
                for (size_t v = 0; v + 2 < p.pos.size(); v += 3) {
                    V3 w = xform(toOwner, {p.pos[v], p.pos[v + 1], p.pos[v + 2]});
                    posOut.insert(posOut.end(), {w.x, w.y, w.z});
                }
                for (uint32_t ix : p.idx) idxOut.push_back(base + ix);
            }
        }
        for (auto &kv : partPos) {
            fpv_mesh m{};
            m.positions = kv.second.data();
            m.vertex_count = (uint32_t)(kv.second.size() / 3);
            m.indices = partIdx[kv.first].data();
            m.triangle_count = (uint32_t)(partIdx[kv.first].size() / 3);
            fpv_transform t = toTransform(nodes[(size_t)kv.first].world);
            fpv_surface_object_create(&m, &t, &nodes[(size_t)kv.first].objectId);
        }
        if (!staticIdx.empty()) {
            fpv_mesh m{};
            m.positions = staticPos.data();
            m.vertex_count = (uint32_t)(staticPos.size() / 3);
            m.indices = staticIdx.data();
            m.triangle_count = (uint32_t)(staticIdx.size() / 3);
            statics.push_back(m);
        }
    }
    // node j's pose in moving node i's space (j is i or below it)
    M4 relative(int i, int j) const {
        M4 m = identity();
        for (int k = j; k != i; k = nodes[(size_t)k].parent) {
            const Node &n = nodes[(size_t)k];
            M4 l = n.local;
            if (n.part == 1) l = mul(l, axisAngle(n.axis, n.openDeg * 3.14159265f / 180 * smooth(n.value)));
            if (n.part == 2) l = mul(l, translate(n.travel * n.value));
            m = mul(l, m);
        }
        return m;
    }
    std::map<int, std::vector<float>> partPos;
    std::map<int, std::vector<uint32_t>> partIdx;

    // a digit key: open or close every part bound to it ('0': all of them,
    // all closing if any is open)
    void key(int k) {
        bool any = false;
        for (Node &n : nodes) any |= n.part && n.target > 0;
        for (Node &n : nodes) {
            if (!n.part) continue;
            if (k == '0') n.target = any ? 0.0f : 1.0f;
            else if (n.key == k) n.target = n.target > 0 ? 0.0f : 1.0f;
        }
    }
    // animate, and move the collision to the new poses (before fpv_drone_tick)
    void update(float dt) {
        for (Node &n : nodes) {
            if (!n.part || n.value == n.target) continue;
            float step = dt / n.seconds;
            n.value = n.target > n.value ? std::min(n.target, n.value + step) : std::max(n.target, n.value - step);
        }
        for (size_t i = 0; i < nodes.size(); i++) nodes[i].world = pose((int)i);
        for (const Node &n : nodes) {
            if (!n.objectId) continue;
            fpv_transform t = toTransform(n.world);
            fpv_surface_object_move(n.objectId, &t);
        }
    }

    void initRenderer(const char *glslVersion);
    void draw(const M4 &viewProj, V3 eye);
};

static const char *kCarVs = R"(layout(location=0) in vec3 pos; layout(location=1) in vec3 nrm; layout(location=2) in vec2 uv;
uniform mat4 viewProj; uniform mat4 model;
out vec3 v_nrm; out vec2 v_uv; out vec3 v_world;
void main() {
  vec4 w = model * vec4(pos, 1.0);
  v_world = w.xyz; v_nrm = mat3(model) * nrm; v_uv = uv;
  gl_Position = viewProj * w;
})";
// Lit like the level (kSceneFs), from a texture baked with the video's own
// light, so mostly its colour: the light only shades it a little.
static const char *kCarFs = R"(in vec3 v_nrm; in vec2 v_uv; in vec3 v_world;
uniform sampler2D tex; uniform vec4 base; uniform float hasTex; uniform vec3 eye; out vec4 o;
void main() {
  vec3 n = normalize(v_nrm);
  vec4 c = base;
  if (hasTex > 0.5) c *= texture(tex, v_uv);
  float l = hasTex > 0.5 ? 0.8 + 0.2 * abs(dot(n, normalize(vec3(0.4, 1.0, 0.3))))
                         : 0.35 + 0.65 * abs(dot(n, normalize(vec3(0.4, 1.0, 0.3))));
  vec3 col = c.rgb * l;
  float fog = clamp(length(v_world - eye) / 400.0, 0.0, 1.0);
  o = vec4(mix(col, vec3(0.62, 0.74, 0.86), fog * fog), c.a);
})";

inline void Car::initRenderer(const char *) { prog = program(kCarVs, kCarFs); }

inline void Car::draw(const M4 &viewProj, V3 eye) {
    if (!loaded) return;
    glUseProgram(prog);
    glUniformMatrix4fv(glGetUniformLocation(prog, "viewProj"), 1, GL_FALSE, viewProj.m);
    glUniform3f(glGetUniformLocation(prog, "eye"), eye.x, eye.y, eye.z);
    glUniform1i(glGetUniformLocation(prog, "tex"), 0);
    GLint locModel = glGetUniformLocation(prog, "model"), locBase = glGetUniformLocation(prog, "base"),
          locHasTex = glGetUniformLocation(prog, "hasTex");
    glActiveTexture(GL_TEXTURE0);
    // opaque first, then the glass over it without writing depth
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 1) {
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
        }
        for (const Node &n : nodes) {
            if (n.mesh < 0) continue;
            glUniformMatrix4fv(locModel, 1, GL_FALSE, n.world.m);
            for (const Prim &p : meshes[(size_t)n.mesh].prims) {
                const Material *mt = p.material >= 0 ? &materials[(size_t)p.material] : nullptr;
                if ((mt && mt->blend) != (pass == 1)) continue;
                glUniform4f(locBase, mt ? mt->color[0] : 0.8f, mt ? mt->color[1] : 0.8f, mt ? mt->color[2] : 0.8f,
                            mt ? mt->color[3] : 1.0f);
                glUniform1f(locHasTex, mt && mt->tex ? 1.0f : 0.0f);
                glBindTexture(GL_TEXTURE_2D, mt ? mt->tex : 0);
                glBindVertexArray(p.vao);
                glDrawElements(GL_TRIANGLES, (GLsizei)p.idx.size(), GL_UNSIGNED_INT, nullptr);
            }
        }
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glBindVertexArray(0);
}
