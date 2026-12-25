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
};

inline constexpr Target TARGETS[] = {
    {"Linux x86_64", "Linux-x86_64"}
};

const Target& findTarget(const std::string& name);     // first if unknown

// template + package -> game
bool exportGame(const project::Project& project, const Target& target);

} // namespace build
} // namespace BulletEngine
