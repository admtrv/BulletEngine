/*
 * ScriptSystem.cpp
 */

#include "ScriptSystem.h"

#include "ecs/Components.h"
#include "files/FileSystem.h"
#include "script/Api.h"
#include "script/Binding.h"

#include <algorithm>
#include <iostream>
#include <optional>

namespace BulletEngine {
namespace ecs {
namespace systems {

// machine

ScriptSystem::ScriptSystem(PhysicsSystem& physics, scene::SceneController& scenes, app::Clock& clock, const app::View& view)
    : m_physics(physics), m_scenes(scenes), m_clock(clock), m_view(view)
{}

void ScriptSystem::bind(World& world)
{
    // modules and globals live one play
    m_lua = sol::state();
    m_lua.open_libraries(sol::lib::base, sol::lib::math, sol::lib::string, sol::lib::table, sol::lib::package);

    // modules by project key, package has no disk paths
    m_lua["package"]["searchers"] = m_lua.create_table_with(1, [this](const std::string& name) -> sol::object {
        std::string key = name;
        std::replace(key.begin(), key.end(), '.', '/');

        for (const char* suffix : {".lua", "/init.lua"})
        {
            if (const std::optional<std::string> source = files::FileSystem::instance().readText(key + suffix))
            {
                return m_lua.load(*source, "@" + key + suffix);     // @ marks file name
            }
        }

        return sol::make_object(m_lua, "\n\tno module " + key);
    });

    script::bindTypes(m_lua);
    script::bindCanvas(m_lua, m_canvasAssets, m_view);
    script::bindAssets(m_lua);
    script::bindInput(m_lua, m_view);
    script::bindPhysics(m_lua, m_physics);
    script::bindWorld(m_lua, world);
    script::bindScene(m_lua, m_scenes);
    script::bindTime(m_lua, m_clock);

    m_lua.set_function("print", [](sol::variadic_args args) {
        std::string line;

        for (int i = args.stack_index(); i <= args.top(); i++)
        {
            line += i == args.stack_index() ? "" : "\t";
            line += luaL_tolstring(args.lua_state(), i, nullptr);

            lua_pop(args.lua_state(), 1);
        }

        std::cout << line << '\n';
    });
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

    const sol::protected_function_result result =
        m_lua.safe_script(component->script->source, environment, sol::script_pass_on_error, "@" + component->getScriptKey());

    if (!result.valid())
    {
        std::cerr << "script failed: " << component->getScriptKey()
                  << " (" << result.get<sol::error>().what() << ")\n";

        // skip, else error every frame
        m_broken.insert(entity);
        m_events.forget(entity);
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

        m_events.forget(entity);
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
