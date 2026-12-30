/*
 * main.cpp
 */

// BulletRender
#include "Colors.h"
#include "app/Loop.h"
#include "app/Window.h"
#include "interface/Layer.h"
#include "render/passes/Grid.h"
#include "render/passes/Lines.h"
#include "render/passes/Outline.h"
#include "render/passes/WorldAxis.h"
#include "render/Renderer.h"
#include "scene/Camera.h"
#include "scene/Scene.h"
#include "utils/Input.h"

// BulletEngine
#include "app/Application.h"
#include "app/Runtime.h"
#include "ecs/Ecs.h"
#include "ecs/systems/DebugDrawSystem.h"
#include "interface/Editor.h"
#include "interface/Launcher.h"
#include "io/Log.h"
#include "project/Icon.h"
#include "project/Project.h"

#include <memory>

using namespace BulletEngine;

namespace br = BulletRender;

// order, between skybox and canvas
constexpr int PASS_GRID = -50;
constexpr int PASS_AXES = -40;
constexpr int PASS_OUTLINE = 40;
constexpr int PASS_GIZMOS = 50;

int main()
{
    // std streams -> console panel
    io::Log::instance().capture();

    // window
    br::app::Loop::setDrawScene(false);     // scene drawn by editor panels

    br::app::WindowConfig windowCfg{1600, 900, "BulletEngine", true, true};
    if (!br::app::Window::init(windowCfg))
    {
        return -1;
    }

    br::app::Window::setIcon(project::loadIcon());

    // scope, gl objects die before context
    {
        // renderer
        br::render::Renderer::init();

        auto lines = std::make_shared<br::render::Lines>(1.5f);
        lines->setDepthTest(false);     // visible through geometry

        auto outline = std::make_shared<br::render::Outline>(br::colors::Yellow);
        auto grid = std::make_shared<br::render::Grid>();
        auto worldAxis = std::make_shared<br::render::WorldAxis>();
        grid->setFade(interface::GROUND_FADE_START, interface::GROUND_FADE_END);
        worldAxis->setFade(interface::GROUND_FADE_START, interface::GROUND_FADE_END);

        br::render::Renderer::registerPrePass(grid, PASS_GRID);
        br::render::Renderer::registerPrePass(worldAxis, PASS_AXES);
        br::render::Renderer::registerOverlayPass(outline, PASS_OUTLINE);
        br::render::Renderer::registerOverlayPass(lines, PASS_GIZMOS);

        app::Runtime runtime;

        ecs::World& world = runtime.getWorld();
        br::scene::Scene& scene = runtime.getScene();

        ecs::systems::DebugDrawSystem debugDrawSystem(lines);

        interface::Editor editor(world, scene, runtime.getScenes(), debugDrawSystem);

        // hidden in game view
        editor.addEditorPass(grid, "Grid");
        editor.addEditorPass(worldAxis, "Axes");
        editor.addEditorPass(outline, nullptr);
        editor.addEditorPass(lines, nullptr);

        editor.addGamePass(runtime.getCanvas());

        editor.addModeListener([&runtime](interface::Mode mode) { runtime.setPlaying(mode == interface::Mode::Play); });

        app::Application& app = runtime.getApplication();
        app::Scheduler& scheduler = app.getScheduler();

        scheduler.add(app::Phase::PreUpdate, [&app, &editor](const app::FrameContext& frame) {
            // cmd+s is not step back
            if (editor.isSceneFocused() && !app.isCursorLocked() && !ImGui::GetIO().KeyCtrl)
            {
                editor.getCamera().update(frame.realDeltaTime);
            }
        }, 10, "editor camera");

        scheduler.add(app::Phase::Render, [&debugDrawSystem, &editor, &runtime, &outline](const app::FrameContext& frame) {
            outline->setTags(editor.getSelectedEntities());
            debugDrawSystem.draw(*frame.world, runtime.getPhysics().getContacts());
            editor.drawGizmo();
        }, 10, "debug draw");

        // loop
        br::interface::ImGuiLayer interfaceLayer(true);

        br::app::Loop loop(scene);
        loop.setBeforeFrame([&editor]() { editor.beforeFrame(); });

        loop.setAfterFrame([&runtime]() { runtime.endFrame(); });
        loop.setFrameHooks([&interfaceLayer]() { interfaceLayer.beginFrame(); }, [&interfaceLayer]() { interfaceLayer.endFrame(); });

        interface::Launcher launcher;
        bool opened = false;

        loop.run([&](float dt) {
            if (!project::Project::instance().isOpen())
            {
                launcher.draw();
                return;
            }

            if (!opened)
            {
                opened = true;
                editor.openMainScene();
            }

            runtime.setView(editor.getGameView());

            const bool locked = app.isCursorLocked();
            app.tick(dt);

            // stop button stays reachable
            if (br::utils::Input::isKeyPressed(br::utils::InputKey::ESCAPE))
            {
                app.setCursorFreed(locked);
            }

            editor.renderViews();
            editor.draw();

            if (editor.isGameClicked())
            {
                app.setCursorFreed(false);
            }

            if (app.isQuitting())
            {
                editor.stopPlay();
            }
        });
    }

    br::render::Renderer::shutdown();
    br::app::Window::shutdown();

    io::Log::instance().release();
    return 0;
}
