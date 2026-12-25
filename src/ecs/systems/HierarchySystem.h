/*
 * HierarchySystem.h
 */

#pragma once

#include "ecs/Ecs.h"

namespace BulletEngine {
namespace ecs {

// fwd
class TransformComponent;

namespace systems {

class HierarchySystem {
public:
    void update(World& world);

    // refuses cycles
    static bool canAttach(World& world, Entity child, Entity parent);
    static void attach(World& world, Entity child, Entity parent);

private:
    static TransformComponent* find(World& world, Entity entity);
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
