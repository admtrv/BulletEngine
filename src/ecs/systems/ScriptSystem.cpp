/*
 * ScriptSystem.cpp
 */

#include "ScriptSystem.h"

#include "app/Application.h"
#include "ecs/Components.h"
#include "script/Api.h"
#include "script/Binding.h"

#include <iostream>

namespace BulletEngine {
namespace ecs {
namespace systems {

// machine

ScriptSystem::ScriptSystem(PhysicsSystem& physics, AudioSystem& audio, scene::SceneController& scenes, app::Application& application, const app::View& view)
    : m_physics(physics), m_audio(audio), m_scenes(scenes), m_application(application), m_view(view), m_routines(application.getClock())
{}

void ScriptSystem::bind(World& world)
{
    // modules and globals live one play
    m_lua = sol::state();
    script::resetWarnings();

    script::bindBase(m_lua);
    script::bindTypes(m_lua);
    script::bindCanvas(m_lua, m_canvasAssets, m_view);
    script::bindAssets(m_lua);
    script::bindInput(m_lua, m_application, m_view);
    script::bindPhysics(m_lua, m_physics);
    script::bindWorld(m_lua, world);
    script::bindCamera(m_lua, world, m_view);
    script::bindAudio(m_lua, m_audio);
    script::bindScene(m_lua, m_scenes);
    script::bindTime(m_lua, m_application.getClock());
    script::bindGame(m_lua, m_application);
    script::bindRoutines(m_lua);
}

void ScriptSystem::attach(World& world, Entity entity)
{
    if (m_instances.count(entity) || m_broken.count(entity))
    {
        return;
    }

    const auto* component = world.get<ScriptComponent>(entity);

    if (!component || !component->script)
    {
        return;
    }

    // own environment, state per entity
    sol::environment environment(m_lua, sol::create, m_lua.globals());
    environment["entity"] = entity;

    script::installComponents(environment, world, entity);
    script::installBody(environment, world, entity);
    script::installEvents(environment, m_events, entity);
    script::installRoutines(environment, m_routines, entity);

    const sol::protected_function_result result =
        m_lua.safe_script(component->script->source, environment, sol::script_pass_on_error, "@" + component->getScriptKey());

    if (!result.valid())
    {
        std::cerr << "script failed: " << component->getScriptKey()
                  << " (" << result.get<sol::error>().what() << ")\n";

        // skip, else error every frame
        m_broken.insert(entity);
        release(entity);
        return;
    }

    Instance instance{environment, {}};

    for (size_t i = 0; i < CALLBACK_COUNT; i++)
    {
        instance.callbacks[i] = environment[CALLBACK_NAMES[i]];
    }

    call(instance, Callback::Start);
    m_instances.emplace(entity, std::move(instance));
}

void ScriptSystem::release(Entity entity)
{
    m_events.forget(entity);
    m_routines.forget(entity);
}

// world

void ScriptSystem::observe(World& world)
{
    world.addListener([this](Entity entity) {
        const auto it = m_instances.find(entity);

        if (it == m_instances.end())
        {
            return;
        }

        // before components removed
        call(it->second, Callback::Destroy);

        release(entity);
        m_instances.erase(it);
    });
}

// play

void ScriptSystem::start(World& world)
{
    if (m_running)
    {
        return;
    }

    m_running = true;
    bind(world);

    // copy, onStart may spawn
    const std::vector<Entity> entities = world.getEntities();

    for (Entity entity : entities)
    {
        attach(world, entity);
    }
}

void ScriptSystem::stop()
{
    for (auto& [entity, instance] : m_instances)
    {
        call(instance, Callback::Destroy);
    }

    m_running = false;
    m_instances.clear();
    m_broken.clear();

    m_events.clear();
    m_routines.clear();
    m_canvasAssets = {};
}

// frame

void ScriptSystem::prepare(World& world)
{
    if (!m_running)
    {
        return;
    }

    // copy, script may spawn
    const std::vector<Entity> entities = world.getEntities();

    for (Entity entity : entities)
    {
        attach(world, entity);
    }
}

void ScriptSystem::update(World& world, float dt)
{
    dispatch(world, Callback::Update, dt);
    m_routines.update(world);
}

void ScriptSystem::fixedUpdate(World& world, float dt)
{
    dispatch(world, Callback::FixedUpdate, dt);
}

void ScriptSystem::lateUpdate(World& world, float dt)
{
    dispatch(world, Callback::LateUpdate, dt);
}

void ScriptSystem::deliver(World& world, const std::vector<ContactEvent>& events)
{
    if (!m_running)
    {
        return;
    }

    for (const ContactEvent& event : events)
    {
        const auto it = m_instances.find(event.self);

        if (it == m_instances.end() || !world.isAlive(event.self))
        {
            continue;
        }

        const bool entering = event.phase == ContactPhase::Begin;

        const Callback callback = event.trigger
            ? (entering ? Callback::TriggerEnter : Callback::TriggerExit)
            : (entering ? Callback::CollisionEnter : Callback::CollisionExit);

        callContact(it->second, callback, event);
    }
}

void ScriptSystem::drawCanvas(Entity entity, BulletRender::render::Canvas& canvas)
{
    if (!m_running)
    {
        return;
    }

    const auto it = m_instances.find(entity);

    if (it == m_instances.end())
    {
        return;
    }

    Instance& instance = it->second;
    sol::protected_function& callback = instance.callbacks[static_cast<size_t>(Callback::CanvasDraw)];

    if (!callback.valid())
    {
        return;
    }

    report(instance, Callback::CanvasDraw, callback(std::ref(canvas)));
}

// calls

void ScriptSystem::dispatch(World& world, Callback callback, float dt)
{
    if (!m_running)
    {
        return;
    }

    for (auto& [entity, instance] : m_instances)
    {
        // script may destroy entity, instance waits for flush
        if (world.isAlive(entity))
        {
            call(instance, callback, dt);
        }
    }
}

// drop, else error every frame
void ScriptSystem::report(Instance& instance, Callback callback, const sol::protected_function_result& result)
{
    if (result.valid())
    {
        return;
    }

    std::cerr << "script error in " << CALLBACK_NAMES[static_cast<size_t>(callback)]
              << ": " << result.get<sol::error>().what() << '\n';

    instance.callbacks[static_cast<size_t>(callback)] = sol::protected_function();
}

void ScriptSystem::callContact(Instance& instance, Callback callback, const ContactEvent& event)
{
    sol::protected_function& function = instance.callbacks[static_cast<size_t>(callback)];

    if (!function.valid())
    {
        return;
    }

    report(instance, callback, function(event.other, event.point, event.normal, event.depth));
}

void ScriptSystem::call(Instance& instance, Callback callback, float dt)
{
    sol::protected_function& function = instance.callbacks[static_cast<size_t>(callback)];

    if (!function.valid())
    {
        return;
    }

    const bool timed = callback != Callback::Start && callback != Callback::Destroy;

    report(instance, callback, timed ? function(dt) : function());
}

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
