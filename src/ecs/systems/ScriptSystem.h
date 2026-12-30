/*
 * ScriptSystem.h
 */

#pragma once

#include "ecs/Ecs.h"
#include "ecs/systems/PhysicsEvents.h"

#include "render/passes/Canvas.h"
#include "script/Binding.h"
#include "script/Events.h"
#include "script/Routines.h"
#include "script/Sol.h"

#include <array>
#include <meta>
#include <string>

#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace BulletEngine {

// fwd
namespace scene { class SceneController; }
namespace app { class Application; struct View; }

namespace ecs {
namespace systems {

class AudioSystem;
class PhysicsSystem;

class ScriptSystem {
public:
    ScriptSystem(PhysicsSystem& physics, AudioSystem& audio, scene::SceneController& scenes, app::Application& application, const app::View& view);

    // world
    void observe(World& world);     // onDestroy before components removed

    // play
    void start(World& world);
    void stop();

    void prepare(World& world);
    void update(World& world, float dt);
    void fixedUpdate(World& world, float dt);
    void lateUpdate(World& world, float dt);

    void deliver(World& world, const std::vector<ContactEvent>& events);

    void drawCanvas(ecs::Entity entity, BulletRender::render::Canvas& canvas);

private:
    // types

    // lua name = "on" + enum name, rename breaks scripts
    enum class Callback : uint8_t {
        Start,
        Update,
        FixedUpdate,
        LateUpdate,
        CanvasDraw,
        Destroy,
        CollisionEnter,
        CollisionExit,
        TriggerEnter,
        TriggerExit
    };

    static constexpr size_t CALLBACK_COUNT = std::meta::enumerators_of(^^Callback).size();

    static constexpr std::array<const char*, CALLBACK_COUNT> CALLBACK_NAMES = []consteval {
        std::array<const char*, CALLBACK_COUNT> names{};
        size_t at = 0;

        for (std::meta::info entry : std::meta::enumerators_of(^^Callback))
        {
            names[at++] = std::define_static_string("on" + std::string(std::meta::identifier_of(entry)));
        }

        return names;
    }();

    struct Instance {
        sol::environment environment;
        sol::protected_function callbacks[CALLBACK_COUNT];
    };

    // machine
    void bind(World& world);
    void attach(World& world, Entity entity);
    void release(Entity entity);

    // calls
    void dispatch(World& world, Callback callback, float dt);
    void call(Instance& instance, Callback callback, float dt = 0.0f);

    void callContact(Instance& instance, Callback callback, const ContactEvent& event);

    void report(Instance& instance, Callback callback, const sol::protected_function_result& result);

    PhysicsSystem& m_physics;
    AudioSystem& m_audio;
    scene::SceneController& m_scenes;
    app::Application& m_application;
    const app::View& m_view;
    script::CanvasAssets m_canvasAssets;
    sol::state m_lua;
    std::unordered_map<Entity, Instance> m_instances;
    std::unordered_set<Entity> m_broken;    // failed to compile, skipped until restart
    script::EventBus m_events;
    script::Routines m_routines;
    bool m_running = false;
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
