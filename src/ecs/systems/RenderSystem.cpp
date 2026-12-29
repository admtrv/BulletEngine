/*
 * RenderSystem.cpp
 */

#include "RenderSystem.h"

#include "render/Renderer.h"

#include <glm/gtc/matrix_transform.hpp>

namespace BulletEngine {
namespace ecs {
namespace systems {

RenderSystem::RenderSystem(BulletRender::scene::Scene& scene, std::shared_ptr<BulletRender::render::SkyBox> skybox)
    : m_scene(scene), m_skybox(std::move(skybox)) {}

Entity RenderSystem::findCamera(World& world)
{
    Entity found = INVALID_ENTITY;

    for (Entity entity : world.getEntities())
    {
        const auto* camera = world.get<CameraComponent>(entity);

        if (!camera || !world.get<TransformComponent>(entity))
        {
            continue;
        }

        if (camera->main)
        {
            return entity;
        }

        if (found == INVALID_ENTITY)
        {
            found = entity;
        }
    }

    return found;
}

void RenderSystem::applyCamera(World& world)
{
    const Entity entity = findCamera(world);

    if (entity == INVALID_ENTITY)
    {
        m_scene.setActiveCamera(nullptr);
        return;
    }

    if (!m_camera)
    {
        m_camera = std::make_shared<BulletRender::scene::StaticCamera>(glm::vec3(0.0f), glm::vec3(0.0f, 0.0f, -1.0f));
    }

    const CameraComponent& component = *world.get<CameraComponent>(entity);
    const BulletRender::scene::Transform& transform = world.get<TransformComponent>(entity)->transform;

    const glm::vec3 position = transform.getPosition();

    m_camera->setPosition(position);
    m_camera->setTarget(position + transform.getForward());
    m_camera->setProjection(component.projection);
    m_camera->setFov(component.fov);
    m_camera->setHeight(component.height);
    m_camera->setClipPlanes(component.nearPlane, component.farPlane);

    m_scene.setActiveCamera(m_camera.get());
}

void RenderSystem::render(World& world)
{
    m_scene.clearObjects();
    m_scene.clearLights();

    for (Entity entity : world.getEntities())
    {
        auto* transformComponent = world.get<TransformComponent>(entity);

        if (!transformComponent)
        {
            continue;
        }

        const glm::mat4& matrix = transformComponent->transform.getMatrix();

        // asset may still load
        if (auto* component = world.get<RenderableComponent>(entity); component && component->renderable && component->renderable->getModel())
        {
            Renderable& renderable = *component->renderable;
            auto* object = m_scene.addObject(renderable.getModel().getShared());
            object->setTag(entity);

            renderable.material.fill(object->getMaterial());

            // picture size known only after load
            if (auto* sprite = dynamic_cast<Sprite*>(&renderable))
            {
                sprite->fitFrame();
                object->setFrame(sprite->getFrameScale(), sprite->getFrameOffset());
            }

            // offset by model origin
            object->getTransform().setMatrix(glm::translate(matrix, -renderable.origin));
        }

        if (auto* lightComponent = world.get<LightComponent>(entity); lightComponent && lightComponent->light)
        {
            lightComponent->light->getTransform().setMatrix(matrix);
            m_scene.addLight(lightComponent->light);
        }
    }

    applyEnvironment(world);
    applyCamera(world);
}

// scene without environment keeps old background
void RenderSystem::applyEnvironment(World& world)
{
    for (Entity entity : world.getEntities())
    {
        const auto* component = world.get<EnvironmentComponent>(entity);

        if (!component)
        {
            continue;
        }

        const std::shared_ptr<BulletRender::render::CubeMap> sky = component->getSkybox();

        BulletRender::render::Renderer::setBackgroundColor(glm::vec4(component->getClearColor(), 1.0f));

        if (m_skybox)
        {
            m_skybox->setCubeMap(sky);
            m_skybox->setEnabled(sky != nullptr);
        }

        return;
    }

    if (m_skybox)
    {
        m_skybox->setEnabled(false);
    }
}

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
