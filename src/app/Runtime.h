/*
 * Runtime.h
 */

#pragma once

#include "app/Application.h"
#include "app/View.h"
#include "ecs/Ecs.h"
#include "ecs/systems/AudioSystem.h"
#include "ecs/systems/CanvasSystem.h"
#include "ecs/systems/HierarchySystem.h"
#include "ecs/systems/PhysicsSystem.h"
#include "ecs/systems/ReloadSystem.h"
#include "ecs/systems/RenderSystem.h"
#include "ecs/systems/ScriptSystem.h"
#include "scene/SceneController.h"

#include "render/passes/Canvas.h"
#include "render/passes/SkyBox.h"
#include "scene/Scene.h"

#include <memory>

namespace BulletEngine {
namespace app {

// world and systems, shared by editor and game
class Runtime {
public:
    Runtime();      // needs gl context
    ~Runtime();

    void endFrame();

    void setPlaying(bool playing);
    void setView(const View& view) { m_view = view; }

    // getters
    ecs::World& getWorld() { return m_world; }
    scene::SceneController& getScenes() { return m_scenes; }
    BulletRender::scene::Scene& getScene() { return m_scene; }
    Application& getApplication() { return m_application; }

    ecs::systems::PhysicsSystem& getPhysics() { return m_physics; }
    const std::shared_ptr<BulletRender::render::Canvas>& getCanvas() const { return m_canvas; }

private:
    void schedule();

    BulletRender::scene::Scene m_scene;
    std::shared_ptr<BulletRender::render::SkyBox> m_skybox;
    std::shared_ptr<BulletRender::render::Canvas> m_canvas;

    Application m_application;
    View m_view;

    ecs::World m_world;
    scene::SceneController m_scenes;

    ecs::systems::PhysicsSystem m_physics;
    ecs::systems::HierarchySystem m_hierarchy;
    ecs::systems::RenderSystem m_render;
    ecs::systems::ReloadSystem m_reload;
    ecs::systems::AudioSystem m_audio;
    ecs::systems::ScriptSystem m_scripts;
    ecs::systems::CanvasSystem m_canvasSystem;

    bool m_playing = false;
};

} // namespace app
} // namespace BulletEngine
