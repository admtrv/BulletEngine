/*
 * PhysicsEvents.h
 */

#pragma once

#include "ecs/Ecs.h"

#include <glm/glm.hpp>

#include <cstdint>

namespace BulletEngine {
namespace ecs {
namespace systems {

enum class ContactPhase : uint8_t {
    Begin,
    End
};

struct ContactEvent {
    ContactPhase phase = ContactPhase::Begin;

    Entity self = INVALID_ENTITY;
    Entity other = INVALID_ENTITY;

    // zero after contact end
    glm::vec3 point{};
    glm::vec3 normal{};      // away from self
    float depth = 0.0f;      // overlap

    bool trigger = false;     // reports, no push
};

struct RayResult {
    bool hit = false;

    Entity entity = INVALID_ENTITY;

    glm::vec3 point{};
    glm::vec3 normal{};     // against ray
    float distance = 0.0f;
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
