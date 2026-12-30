/*
 * ComponentApi.cpp
 */

#include "Api.h"
#include "Binding.h"

#include <string>

namespace BulletEngine {
namespace script {

void installComponents(sol::environment& environment, ecs::World& world, ecs::Entity entity)
{
    environment["get"] = [&world, entity](const std::string& name) {
        return findComponent(world, entity, name);
    };
}

} // namespace script
} // namespace BulletEngine
