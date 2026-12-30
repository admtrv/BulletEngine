/*
 * Api.h
 */

#pragma once

#include "Sol.h"

#include "ecs/Ecs.h"

#include <string>

namespace BulletEngine {

// fwd
namespace reflect { class Type; }
namespace script { class EventBus; class Routines; struct CanvasAssets; struct Handle; }
namespace ecs { namespace systems { class AudioSystem; class PhysicsSystem; } }
namespace scene { class SceneController; }
namespace app { class Application; class Clock; struct View; }

namespace script {

// same message once per play
void warnOnce(const std::string& message);
void resetWarnings();

const reflect::Type* findType(const std::string& name);

sol::optional<Handle> findComponent(ecs::World& world, ecs::Entity entity, const std::string& name);

// global, visible to required modules
void bindBase(sol::state& lua);
void bindCanvas(sol::state& lua, CanvasAssets& assets, const app::View& view);
void bindAssets(sol::state& lua);
void bindInput(sol::state& lua, app::Application& application, const app::View& view);
void bindPhysics(sol::state& lua, ecs::systems::PhysicsSystem& simulation);
void bindWorld(sol::state& lua, ecs::World& world);
void bindCamera(sol::state& lua, ecs::World& world, const app::View& view);
void bindAudio(sol::state& lua, ecs::systems::AudioSystem& audio);
void bindScene(sol::state& lua, scene::SceneController& scenes);
void bindTime(sol::state& lua, app::Clock& clock);
void bindGame(sol::state& lua, app::Application& application);
void bindRoutines(sol::state& lua);

// own per entity
void installComponents(sol::environment& environment, ecs::World& world, ecs::Entity entity);
void installBody(sol::environment& environment, ecs::World& world, ecs::Entity entity);
void installEvents(sol::environment& environment, EventBus& events, ecs::Entity entity);
void installRoutines(sol::environment& environment, Routines& routines, ecs::Entity entity);

} // namespace script
} // namespace BulletEngine
