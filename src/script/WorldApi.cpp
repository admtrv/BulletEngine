/*
 * WorldApi.cpp
 */

#include "Api.h"
#include "Binding.h"

#include "ecs/Components.h"
#include "ecs/systems/HierarchySystem.h"
#include "reflect/Registry.h"
#include "scene/Serializer.h"

#include <iostream>
#include <string>

namespace BulletEngine {
namespace script {

static sol::optional<ecs::Entity> orNil(ecs::Entity entity)
{
    return entity != ecs::INVALID_ENTITY ? sol::optional<ecs::Entity>(entity) : sol::nullopt;
}

static Handle addComponent(ecs::World& world, ecs::Entity entity, const std::string& name)
{
    const reflect::Type* type = findType(name);

    if (!type)
    {
        return {};
    }

    // existing component reused
    if (world.has(entity, type->getIndex()))
    {
        return {&world, entity, type};
    }

    auto* component = static_cast<ecs::Component*>(type->create());

    if (!component)
    {
        std::cerr << "component cannot be built from script: " << name << '\n';
        return {};
    }

    world.attach(entity, std::unique_ptr<ecs::Component>(component));
    return {&world, entity, type};
}

void installWorld(sol::environment& environment, ecs::World& world)
{
    sol::table table = environment.create_named("world");

    table["spawn"] = [&world](sol::optional<std::string> name) {
        const ecs::Entity entity = world.create();

        auto& component = world.add<ecs::IdentityComponent>(entity);
        component.name = name.value_or("Entity");

        world.add<ecs::TransformComponent>(entity);
        return entity;
    };

    table["clone"] = [&world](ecs::Entity entity) {
        return orNil(scene::clone(world, entity));
    };

    table["instantiate"] = [&world](const std::string& key) {
        return orNil(scene::loadPrefab(world, key));
    };

    // deferred until flush
    table["destroy"] = [&world](ecs::Entity entity) {
        for (ecs::Entity dead : ecs::systems::HierarchySystem::getSubtree(world, entity))
        {
            world.destroy(dead);
        }
    };

    table["setParent"] = [&world](ecs::Entity entity, sol::optional<ecs::Entity> parent) {
        ecs::systems::HierarchySystem::attach(world, entity, parent.value_or(ecs::INVALID_ENTITY));
    };

    table["isAlive"] = [&world](ecs::Entity entity) {
        return world.isAlive(entity);
    };

    table["add"] = [&world](ecs::Entity entity, const std::string& name) {
        return addComponent(world, entity, name);
    };

    table["get"] = [&world](ecs::Entity entity, const std::string& name) -> Handle {
        const reflect::Type* type = findType(name);
        return type ? Handle{&world, entity, type} : Handle{};
    };

    table["find"] = [&world](const std::string& name) -> sol::optional<ecs::Entity> {
        for (ecs::Entity entity : world.getEntities())
        {
            const auto* identity = world.get<ecs::IdentityComponent>(entity);

            if (identity && identity->name == name)
            {
                return entity;
            }
        }

        return sol::nullopt;
    };

    table["findByTag"] = [&world](const std::string& tag, sol::this_state state) {
        sol::table found = sol::state_view(state).create_table();

        if (tag.empty())
        {
            return found;
        }

        for (ecs::Entity entity : world.getEntities())
        {
            const auto* identity = world.get<ecs::IdentityComponent>(entity);

            if (identity && identity->tag == tag)
            {
                found.add(entity);
            }
        }

        return found;
    };

    table["findWith"] = [&world](const std::string& name, sol::this_state state) {
        sol::table found = sol::state_view(state).create_table();
        const reflect::Type* type = findType(name);

        if (!type)
        {
            return found;
        }

        for (ecs::Entity entity : world.getEntities())
        {
            if (world.has(entity, type->getIndex()))
            {
                found.add(entity);
            }
        }

        return found;
    };
}

} // namespace script
} // namespace BulletEngine
