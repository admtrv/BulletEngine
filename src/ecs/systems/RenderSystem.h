/*
 * RenderSystem.h
 */

#pragma once

#include "ecs/Ecs.h"
#include "ecs/Components.h"

#include "render/passes/SkyBox.h"
#include "scene/Camera.h"
#include "scene/Scene.h"

#include <memory>

namespace BulletEngine {
namespace ecs {
namespace systems {

class RenderSystem {
public:
    RenderSystem(BulletRender::scene::Scene& scene, std::shared_ptr<BulletRender::render::SkyBox> skybox);

    void render(World& world);

private:
    static Entity findCamera(World& world);     // main or first
    void applyEnvironment(World& world);
    void applyCamera(World& world);

    BulletRender::scene::Scene& m_scene;
    std::shared_ptr<BulletRender::render::SkyBox> m_skybox;
    std::shared_ptr<BulletRender::scene::StaticCamera> m_camera;
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
