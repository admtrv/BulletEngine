/*
 * Builder.h
 */

#pragma once

#include "project/Project.h"

#include <string>

namespace BulletEngine {
namespace build {

struct Target {
    const char* name;
    const char* id;     // template and output folder
    const char* extension;
    bool bundle;

    bool operator==(const Target& other) const = default;
};

inline const char* toString(const Target& target) { return target.name; }

inline constexpr Target TARGETS[] = {
    {"Linux x86_64", "Linux-x86_64", "", false},
    {"macOS arm64", "macOS-arm64", "", true},
    {"Windows x86_64", "Windows-x86_64", ".exe", false}
};

const Target& findTarget(const std::string& name);     // host if unknown

// template + package -> game
bool exportGame(const project::Project& project, const Target& target);

} // namespace build
} // namespace BulletEngine
