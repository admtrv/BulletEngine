/*
 * Api.cpp
 */

#include "Api.h"
#include "Binding.h"

#include "reflect/Registry.h"

#include <iostream>
#include <unordered_set>

namespace BulletEngine {
namespace script {

static std::unordered_set<std::string> s_warnings;

void warnOnce(const std::string& message)
{
    if (s_warnings.insert(message).second)
    {
        std::cerr << message << '\n';
    }
}

void resetWarnings()
{
    s_warnings.clear();
}

const reflect::Type* findType(const std::string& name)
{
    const reflect::Registry& registry = reflect::Registry::instance();
    const reflect::Type* type = registry.find(name);

    // shapes and lights are types too
    if (!type || !type->derivesFrom(*registry.find<ecs::Component>()))
    {
        warnOnce("script asked for unknown component: " + name);
        return nullptr;
    }

    return type;
}

sol::optional<Handle> findComponent(ecs::World& world, ecs::Entity entity, const std::string& name)
{
    const Handle handle{&world, entity, findType(name)};
    return handle.exists() ? sol::optional<Handle>(handle) : sol::nullopt;
}

} // namespace script
} // namespace BulletEngine
