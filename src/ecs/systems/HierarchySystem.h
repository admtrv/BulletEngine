/*
 * HierarchySystem.h
 */

#pragma once

#include "ecs/Ecs.h"

#include <vector>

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

    static std::vector<Entity> getChildren(World& world, Entity entity);
    static std::vector<Entity> getSubtree(World& world, Entity entity);     // entity first

private:
    static TransformComponent* find(World& world, Entity entity);
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
