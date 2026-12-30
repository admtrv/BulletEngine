/*
 * View.h
 */

#pragma once

#include <glm/glm.hpp>

namespace BulletEngine {
namespace app {

// place of game in window
struct View {
    glm::vec2 origin{0.0f, 0.0f};
    glm::ivec2 size{0, 0};
};

} // namespace app
} // namespace BulletEngine
