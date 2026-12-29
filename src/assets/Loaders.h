/*
 * Loaders.h
 */

#pragma once

#include <glm/glm.hpp>

#include <string>

namespace BulletEngine {
namespace assets {

// primitive keys, no file behind
constexpr const char* BOX_PREFIX = "box:";
constexpr const char* SPHERE_PREFIX = "sphere:";
constexpr const char* QUAD_PREFIX = "quad:";
constexpr const char* CIRCLE_PREFIX = "circle:";

constexpr const char* BOX_KEY = "box:1,1,1";
constexpr const char* SPHERE_KEY = "sphere:0.5,32,16";
constexpr const char* QUAD_KEY = "quad:1,1";
constexpr const char* CIRCLE_KEY = "circle:0.5,32";

// quad with picture proportions
std::string quadKey(const glm::vec2& size);

inline constexpr const char* MODEL_EXTENSION = ".obj";

std::string materialKey(const std::string& modelKey);      // model.obj -> model.mtl

void registerLoaders();

// "box:1,1,1" -> "Box", path -> file name
std::string toLabel(const std::string& key);

} // namespace assets
} // namespace BulletEngine
