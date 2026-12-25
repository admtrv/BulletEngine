/*
 * Api.h
 */

#pragma once

#include "ecs/Ecs.h"

#include <sol/sol.hpp>

#include <string>

namespace BulletEngine {

// fwd
namespace reflect { class Type; }
namespace script { class EventBus; struct CanvasAssets; }
namespace ecs { namespace systems { class PhysicsSystem; } }
namespace scene { class SceneController; }

namespace script {

// warns once per name
const reflect::Type* findType(const std::string& name);

// usertype bound once
void bindCanvas(sol::state& lua, CanvasAssets& assets);
void bindAssets(sol::state& lua);

void installComponents(sol::environment& environment, ecs::World& world, ecs::Entity entity);
void installInput(sol::environment& environment);
void installEvents(sol::environment& environment, EventBus& events, ecs::Entity entity);

void installPhysics(sol::environment& environment, ecs::World& world, ecs::Entity entity, ecs::systems::PhysicsSystem& simulation);
void installWorld(sol::environment& environment, ecs::World& world);
void installScene(sol::environment& environment, scene::SceneController& scenes);

} // namespace script
} // namespace BulletEngine
