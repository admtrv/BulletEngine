/*
 * Runtime.cpp
 */

#include "Runtime.h"

#include "app/TaskExecutor.h"
#include "assets/Loaders.h"
#include "ecs/Reflection.h"

#include "render/Renderer.h"
#include "render/ShaderLoader.h"
#include "utils/Input.h"

namespace BulletEngine {
namespace app {

// order, editor passes go between
constexpr int PASS_SKYBOX = -100;
constexpr int PASS_CANVAS = 100;

constexpr const char* DEFAULT_SHADER = "normal";

Runtime::Runtime()
    : m_skybox(std::make_shared<BulletRender::render::SkyBox>(nullptr)),
      m_canvas(std::make_shared<BulletRender::render::Canvas>()),
      m_scenes(m_world),
      m_render(m_scene, m_skybox),
      m_scripts(m_physics, m_audio, m_scenes, m_application, m_view),
      m_canvasSystem(m_scripts)
{
    BulletRender::render::Renderer::setDefaultShader(BulletRender::render::ShaderLoader::load(DEFAULT_SHADER));

    m_skybox->setEnabled(false);
    BulletRender::render::Renderer::registerPrePass(m_skybox, PASS_SKYBOX);
    BulletRender::render::Renderer::registerOverlayPass(m_canvas, PASS_CANVAS);

    TaskExecutor::instance().start();

    assets::registerLoaders();
    ecs::registerTypes();

    m_physics.watch(m_world);
    m_audio.watch(m_world);
    m_scripts.observe(m_world);

    m_application.setWorld(&m_world);
    schedule();
}

Runtime::~Runtime()
{
    setPlaying(false);
    TaskExecutor::instance().stop();
}

void Runtime::endFrame()
{
    m_world.flush();
    m_canvas->endFrame();
    BulletRender::utils::Input::instance().endFrame();
}

void Runtime::setPlaying(bool playing)
{
    if (m_playing == playing)
    {
        return;
    }

    m_playing = playing;

    if (m_playing)
    {
        m_application.reset();
        m_audio.start();
        m_scripts.start(m_world);
        return;
    }

    m_scripts.stop();
    m_audio.stop();
    m_application.reset();   // onDestroy may set scale
}

void Runtime::schedule()
{
    Scheduler& scheduler = m_application.getScheduler();

    scheduler.add(Phase::PreUpdate, [](const FrameContext&) {
        TaskExecutor::instance().drain();
    }, -10, "assets");

    scheduler.add(Phase::PreUpdate, [](const FrameContext&) {
        BulletRender::utils::Input::instance().update();
    }, 0, "input");

    scheduler.add(Phase::PreUpdate, [this](const FrameContext& frame) {
        m_reload.update(*frame.world, frame.realDeltaTime);
    }, 10, "reload");

    // before physics, contact fires once
    scheduler.add(Phase::PreUpdate, [this](const FrameContext& frame) {
        m_scripts.prepare(*frame.world);
    }, 20, "scripts prepare");

    scheduler.add(Phase::Update, [this](const FrameContext& frame) {
        m_scripts.update(*frame.world, frame.deltaTime);
    }, 0, "scripts");

    scheduler.add(Phase::FixedUpdate, [this](const FrameContext& frame) {
        m_scripts.fixedUpdate(*frame.world, frame.fixedDeltaTime);
    }, -10, "scripts fixed");

    scheduler.add(Phase::PostUpdate, [this](const FrameContext& frame) {
        m_scripts.lateUpdate(*frame.world, frame.deltaTime);
    }, 0, "scripts late");

    scheduler.add(Phase::FixedUpdate, [this](const FrameContext& frame) {
        // picking needs physics poses while paused
        if (m_playing)
        {
            m_physics.step(*frame.world, frame.fixedDeltaTime);
            return;
        }

        m_physics.sync(*frame.world);
    }, 0, "physics");

    // after step, scripts may spawn and destroy
    scheduler.add(Phase::FixedUpdate, [this](const FrameContext& frame) {
        m_scripts.deliver(*frame.world, m_physics.takeEvents());
    }, 10, "contacts");

    scheduler.add(Phase::PostUpdate, [this](const FrameContext& frame) {
        m_hierarchy.update(*frame.world);
    }, 10, "hierarchy");

    // after scripts, sound starts same frame
    scheduler.add(Phase::PostUpdate, [this](const FrameContext& frame) {
        m_audio.update(*frame.world, m_application.getClock().isPaused());
    }, 20, "audio");

    scheduler.add(Phase::Render, [this](const FrameContext& frame) {
        m_render.render(*frame.world);
    }, 0, "scene");

    scheduler.add(Phase::RenderUi, [this](const FrameContext& frame) {
        m_canvasSystem.draw(*frame.world, *m_canvas);
    }, 0, "canvas");
}

} // namespace app
} // namespace BulletEngine
