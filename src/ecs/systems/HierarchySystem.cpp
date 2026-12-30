/*
 * HierarchySystem.cpp
 */

#include "HierarchySystem.h"

#include "ecs/Components.h"

#include <algorithm>

namespace BulletEngine {
namespace ecs {
namespace systems {

void HierarchySystem::update(World& world)
{
    for (Entity entity : world.getEntities())
    {
        auto* component = world.get<TransformComponent>(entity);

        if (!component)
        {
            continue;
        }

        auto* parent = find(world, component->parent);

        if (!parent)
        {
            component->parent = INVALID_ENTITY;

            if (component->transform.getParent())
            {
                component->transform.setParent(nullptr);
            }

            continue;
        }

        if (component->transform.getParent() != &parent->transform)
        {
            component->transform.setParent(&parent->transform);
        }
    }
}

bool HierarchySystem::canAttach(World& world, Entity child, Entity parent)
{
    if (child == INVALID_ENTITY || child == parent)
    {
        return false;
    }

    if (parent == INVALID_ENTITY)
    {
        return true;
    }

    for (Entity current = parent; current != INVALID_ENTITY; )
    {
        if (current == child)
        {
            return false;
        }

        auto* component = find(world, current);
        current = component ? component->parent : INVALID_ENTITY;
    }

    return true;
}

void HierarchySystem::attach(World& world, Entity child, Entity parent)
{
    if (!canAttach(world, child, parent))
    {
        return;
    }

    if (auto* component = find(world, child))
    {
        auto* owner = find(world, parent);

        component->parent = owner ? parent : INVALID_ENTITY;
        component->transform.setParent(owner ? &owner->transform : nullptr);
    }
}

std::vector<Entity> HierarchySystem::getChildren(World& world, Entity entity)
{
    std::vector<Entity> children;

    // zero is parent of every root
    if (entity == INVALID_ENTITY)
    {
        return children;
    }

    for (Entity other : world.getEntities())
    {
        const auto* transform = world.get<TransformComponent>(other);

        if (transform && transform->parent == entity)
        {
            children.push_back(other);
        }
    }

    return children;
}

std::vector<Entity> HierarchySystem::getSubtree(World& world, Entity entity)
{
    if (!world.isAlive(entity))
    {
        return {};
    }

    std::vector<Entity> subtree = {entity};

    for (size_t i = 0; i < subtree.size(); i++)
    {
        for (Entity child : getChildren(world, subtree[i]))
        {
            // loop guard, hand edited file
            if (std::find(subtree.begin(), subtree.end(), child) == subtree.end())
            {
                subtree.push_back(child);
            }
        }
    }

    return subtree;
}

TransformComponent* HierarchySystem::find(World& world, Entity entity)
{
    return entity != INVALID_ENTITY && world.isAlive(entity) ? world.get<TransformComponent>(entity) : nullptr;
}

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
