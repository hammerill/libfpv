// The tests' temporary folder: one that no other test process has, even one
// started at the same moment.
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <string>

// Creates <temp>/<prefix>-<time>[-<n>]<suffix>. create_directory says whether
// this call made the folder, so two processes never take the same one: the
// name alone (a clock, a random number) doesn't promise that.
inline std::filesystem::path makeTempDir(const std::string &prefix, const std::string &suffix = "") {
    namespace fs = std::filesystem;
    const std::string base = prefix + "-" + std::to_string((long long)std::time(nullptr));
    std::error_code ec;
    const fs::path temp = fs::temp_directory_path(ec);
    for (int n = 0; !ec && n < 1000; n++) {
        const fs::path dir = temp / (base + (n ? "-" + std::to_string(n) : std::string()) + suffix);
        std::error_code taken;  // an error for one name (being deleted on Windows): the next one
        if (fs::create_directory(dir, taken)) return dir;
    }
    std::printf("no temporary folder for %s in %s\n", prefix.c_str(), temp.string().c_str());
    std::exit(1);
}
