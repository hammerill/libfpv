// libfpv - action camera presets (action_camera.h).
// SPDX-License-Identifier: GPL-3.0-or-later OR MIT
#include "replay/action_camera.h"

#include <algorithm>
#include <filesystem>

#include "nlohmann/json.hpp"
#include "util/fs.h"

namespace fpv {

namespace fs = std::filesystem;
using json = nlohmann::json;

ActionCameraPreset builtinActionCamera() {
    ActionCameraPreset p;
    p.name = "Action camera";
    p.fileName = "builtin";
    p.fov = 110;
    p.k1 = 0.35f;
    p.k2 = 0.1f;
    return p;
}

static float num(const json &j, const char *key, float fallback) {
    auto it = j.find(key);
    return it != j.end() && it->is_number() ? it->get<float>() : fallback;
}

std::vector<ActionCameraPreset> loadActionCameras(const std::string &presetDir, std::vector<std::string> &errors) {
    std::vector<ActionCameraPreset> out;
    std::error_code ec;
    fs::path dir = pathFromUtf8(presetDir) / "action_camera";
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
        if (!it->is_regular_file(ec) || it->path().extension() != ".json") continue;
        std::string text;
        if (!readTextFile(it->path(), text)) continue;
        json j = json::parse(text, nullptr, false);
        if (!j.is_object()) {
            errors.push_back(pathToUtf8(it->path()) + ": not a JSON object");
            continue;
        }
        ActionCameraPreset p;
        p.fileName = pathToUtf8(it->path().stem());
        p.name = j.value("name", p.fileName);
        p.description = j.value("description", std::string());
        p.onboard = j.value("onboard", false);
        p.aspect = std::clamp(num(j, "aspect", p.aspect), 1.0f, 2.5f);
        p.fov = std::clamp(num(j, "fov", p.fov), 40.0f, 160.0f);
        p.k1 = std::clamp(num(j, "k1", 0), 0.0f, 1.5f);
        p.k2 = std::clamp(num(j, "k2", 0), 0.0f, 1.5f);
        p.crop = std::clamp(num(j, "crop", p.crop), 0.4f, 1.0f);
        p.balanceCrop = std::clamp(num(j, "balanceCrop", p.balanceCrop), 0.4f, 1.0f);
        p.mass = std::max(0.0f, num(j, "mass", 0));
        p.fps = std::clamp(num(j, "fps", p.fps), 10.0f, 240.0f);
        auto mount = j.find("mount");
        if (mount != j.end() && mount->is_object()) {
            auto off = mount->find("offset");
            if (off != mount->end() && off->is_array() && off->size() == 3 && (*off)[0].is_number())
                p.mountOffset = {(*off)[0].get<float>(), (*off)[1].get<float>(), (*off)[2].get<float>()};
            p.mountUptiltDeg = std::clamp(num(*mount, "uptilt", p.mountUptiltDeg), -30.0f, 80.0f);
        }
        out.push_back(std::move(p));
    }
    std::sort(out.begin(), out.end(), [](const ActionCameraPreset &a, const ActionCameraPreset &b) {
        return a.name < b.name;
    });
    if (out.empty()) out.push_back(builtinActionCamera());
    return out;
}

const MountPosition &mountPosition(int index) {
    static const MountPosition kMounts[kMountPositionCount] = {
        {"The camera's own", {0, 0, 0}},
        {"On top", {0.0f, 0.045f, -0.005f}},
        {"On the nose", {0.0f, 0.015f, 0.07f}},
        {"Behind, looking over", {0.0f, 0.09f, -0.12f}},
    };
    return kMounts[std::clamp(index, 0, kMountPositionCount - 1)];
}

}  // namespace fpv
