/*
 * Hierarchy.cpp
 */

#include "interface/Editor.h"

#include "assets/Loaders.h"
#include "assets/Registry.h"
#include "ecs/Components.h"
#include "ecs/systems/HierarchySystem.h"
#include "project/Project.h"
#include "reflect/Type.h"
#include "scene/Serializer.h"

#include "interface/elements/Widgets.h"
#include "scene/Light.h"
#include "scene/models/Model.h"

#include "collision/collider/BoxCollider.h"
#include "collision/collider/CylinderCollider.h"
#include "collision/collider/GroundCollider.h"
#include "collision/collider/SphereCollider.h"

#include "imgui.h"

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace BulletEngine {
namespace interface {

constexpr const char* ENTITY_DRAG_TYPE = "BE_ENTITY";
constexpr int MAX_TREE_DEPTH = 64;
constexpr float AMBIENT_INTENSITY = 0.3f;
constexpr float LIGHT_HEIGHT = 5.0f;
constexpr float FLAT_INTENSITY = 1.0f;     // no sun in flat world

constexpr float BODY_HEIGHT = 0.5f;     // half size, rests on ground

constexpr glm::vec3 CAMERA_SOLID{0.0f, 2.0f, 6.0f};
constexpr glm::vec3 CAMERA_FLAT{0.0f, 0.0f, 10.0f};

// flat world, depth only for order
constexpr BulletPhysics::dynamics::Constraints FLAT_CONSTRAINTS =
    BulletPhysics::dynamics::FREEZE_POSITION_Z | BulletPhysics::dynamics::FREEZE_ROTATION_X | BulletPhysics::dynamics::FREEZE_ROTATION_Y;

static std::unique_ptr<BulletPhysics::collision::collider::Collider> makeCollider(Preset preset)
{
    using namespace BulletPhysics::collision::collider;
    using BulletPhysics::math::Quat;
    using BulletPhysics::math::Vec3;

    switch (preset)
    {
        case Preset::Sphere:
            return std::make_unique<SphereCollider>(0.5);

        case Preset::Circle:
        {
            auto cylinder = std::make_unique<CylinderCollider>(0.5, THICKNESS_2D);

            // on its side, caps face view
            cylinder->setLocalRotation(Quat::fromAxisAngle({1.0, 0.0, 0.0}, M_PI * 0.5));
            return cylinder;
        }

        case Preset::Square:
        case Preset::Sprite:
            return std::make_unique<BoxCollider>(Vec3{1.0, 1.0, THICKNESS_2D});

        default:
            return std::make_unique<BoxCollider>(Vec3{1.0, 1.0, 1.0});
    }
}

static bool isFlat(Preset preset)
{
    return preset == Preset::Square || preset == Preset::Circle || preset == Preset::Sprite;
}

void Editor::drawPresetMenu(const char* label, std::initializer_list<Preset> presets)
{
    if (!ImGui::BeginMenu(label))
    {
        return;
    }

    for (const Preset* preset = presets.begin(); preset != presets.end(); preset++)
    {
        if (preset == presets.end() - 1)
        {
            ImGui::Separator();
        }

        if (ImGui::MenuItem(toString(*preset).c_str()))
        {
            createEntity(*preset);
        }
    }

    ImGui::EndMenu();
}

void Editor::drawHierarchy()
{
    if (!m_showHierarchy)
    {
        return;
    }

    ImGui::Begin(HIERARCHY_PANEL, &m_showHierarchy);
    listenActions(ENTITY_ACTIONS);
    listenActions(VIEW_ACTIONS);

    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(ENTITY_DRAG_TYPE))
        {
            ecs::systems::HierarchySystem::attach(m_world, *static_cast<const ecs::Entity*>(payload->Data), ecs::INVALID_ENTITY);
            m_edited = true;
        }

        acceptPrefabDrop(ecs::INVALID_ENTITY);

        ImGui::EndDragDropTarget();
    }

    if (ImGui::Button("Add Entity", {ImGui::GetContentRegionAvail().x, 0.0f}))
    {
        ImGui::OpenPopup("entities");
    }

    if (ImGui::BeginPopup("entities"))
    {
        drawPresetMenu("3D", {Preset::Cube, Preset::Sphere, Preset::Model});
        drawPresetMenu("2D", {Preset::Square, Preset::Circle, Preset::Sprite});

        ImGui::Separator();

        if (ImGui::MenuItem(toString(Preset::Empty).c_str()))
        {
            createEntity(Preset::Empty);
        }

        ImGui::EndPopup();
    }

    m_tree.reset();
    m_tree.setRootless(true);

    std::vector<ecs::Entity> roots;

    for (ecs::Entity entity : m_world.getEntities())
    {
        const auto* transform = m_world.get<ecs::TransformComponent>(entity);

        if (!transform || transform->parent == ecs::INVALID_ENTITY)
        {
            roots.push_back(entity);
        }
    }

    for (size_t i = 0; i < roots.size(); i++)
    {
        drawEntityNode(roots[i], i + 1 == roots.size(), 0);
    }

    ImGui::End();
}

void Editor::drawEntityNode(ecs::Entity entity, bool last, int depth)
{
    // loop guard, hand edited file
    if (depth > MAX_TREE_DEPTH)
    {
        return;
    }

    const std::vector<ecs::Entity> children = ecs::systems::HierarchySystem::getChildren(m_world, entity);

    const auto* identity = m_world.get<ecs::IdentityComponent>(entity);
    const char* label = identity ? identity->name.c_str() : "Entity";

    const void* id = reinterpret_cast<const void*>(static_cast<uintptr_t>(entity));

    if (m_tree.row(id, label, last, m_selection == entity))
    {
        m_selection = entity;
    }

    // unique id for menu and payload
    ImGui::PushID(id);

    BulletRender::interface::contextMenu("entity", [&]() {
        m_selection = entity;
        drawActions(VIEW_ACTIONS);
        ImGui::Separator();
        drawActions(ENTITY_ACTIONS);
        ImGui::Separator();
        drawActions(PREFAB_ACTIONS);
    });

    if (ImGui::BeginDragDropSource())
    {
        ImGui::SetDragDropPayload(ENTITY_DRAG_TYPE, &entity, sizeof(entity));
        ImGui::TextUnformatted(label);
        ImGui::EndDragDropSource();
    }

    if (ImGui::BeginDragDropTarget())
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(ENTITY_DRAG_TYPE))
        {
            // attach refuses cycles
            ecs::systems::HierarchySystem::attach(m_world, *static_cast<const ecs::Entity*>(payload->Data), entity);
            m_edited = true;
        }

        acceptPrefabDrop(entity);

        ImGui::EndDragDropTarget();
    }

    ImGui::PopID();

    if (children.empty())
    {
        return;
    }

    m_tree.push(last);

    for (size_t i = 0; i < children.size(); i++)
    {
        drawEntityNode(children[i], i + 1 == children.size(), depth + 1);
    }

    m_tree.pop();
}

void Editor::acceptPrefabDrop(ecs::Entity parent)
{
    const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(ASSET_DRAG_TYPE);

    if (!payload)
    {
        return;
    }

    std::string key(static_cast<const char*>(payload->Data));

    // prefabs only
    if (!key.ends_with(scene::PREFAB_EXTENSION))
    {
        return;
    }

    m_pendingInstance.emplace_back(std::move(key), parent);
}

void Editor::createEntity(Preset preset)
{
    m_pendingCreate.push_back(preset);
}

ecs::Entity Editor::spawnEntity(Preset preset)
{
    const ecs::Entity entity = m_world.create();

    m_world.add<ecs::IdentityComponent>(entity).name = toString(preset);
    m_world.add<ecs::TransformComponent>(entity);

    if (preset == Preset::Empty)
    {
        return entity;
    }

    const bool flat = isFlat(preset);

    std::unique_ptr<ecs::Renderable> renderable;

    if (flat)
    {
        auto sprite = std::make_unique<ecs::Sprite>();
        sprite->setShape(int(preset == Preset::Circle ? ecs::Sprite::Shape::Circle : ecs::Sprite::Shape::Quad));

        renderable = std::move(sprite);
    }
    else
    {
        auto mesh = std::make_unique<ecs::Mesh>();

        // empty until asset picked
        if (preset != Preset::Model)
        {
            mesh->setModelKey(preset == Preset::Cube ? assets::BOX_KEY : assets::SPHERE_KEY);
        }

        renderable = std::move(mesh);
    }

    m_world.add<ecs::RenderableComponent>(entity).renderable = std::move(renderable);
    m_world.add<ecs::ColliderComponent>(entity).collider = makeCollider(preset);

    auto& rigidBody = m_world.add<ecs::RigidBodyComponent>(entity);

    if (flat)
    {
        rigidBody.body.setConstraints(FLAT_CONSTRAINTS);
    }

    return entity;
}

ecs::Entity Editor::spawnPrefab(const std::string& key, ecs::Entity parent)
{
    const ecs::Entity entity = scene::loadPrefab(m_world, key);

    if (entity == ecs::INVALID_ENTITY)
    {
        return ecs::INVALID_ENTITY;
    }

    if (parent != ecs::INVALID_ENTITY)
    {
        ecs::systems::HierarchySystem::attach(m_world, entity, parent);
    }

    return entity;
}

void Editor::fillNewScene()
{
    const bool flat = project::Project::instance().getSettings().mode == project::Mode::Mode2D;

    {
        const ecs::Entity entity = m_world.create();

        m_world.add<ecs::IdentityComponent>(entity).name = "Camera";
        m_world.add<ecs::TransformComponent>(entity).transform.setPosition(flat ? CAMERA_FLAT : CAMERA_SOLID);

        auto& camera = m_world.add<ecs::CameraComponent>(entity);
        camera.projection = flat ? BulletRender::scene::Projection::Orthographic : BulletRender::scene::Projection::Perspective;
        camera.main = true;
    }

    {
        const ecs::Entity entity = m_world.create();

        m_world.add<ecs::IdentityComponent>(entity).name = "Ambient Light";
        m_world.add<ecs::TransformComponent>(entity);

        auto light = std::make_shared<BulletRender::scene::AmbientLight>();
        light->setIntensity(flat ? FLAT_INTENSITY : AMBIENT_INTENSITY);

        m_world.add<ecs::LightComponent>(entity).light = std::move(light);
    }

    if (!flat)
    {
        const ecs::Entity entity = m_world.create();

        m_world.add<ecs::IdentityComponent>(entity).name = "Directional Light";

        // rotation from default direction
        auto& transform = m_world.add<ecs::TransformComponent>(entity);

        auto light = std::make_shared<BulletRender::scene::DirectionalLight>();
        transform.transform.setRotation(light->getTransform().getRotation());
        transform.transform.setPosition(LIGHT_HEIGHT * light->getDirection());

        m_world.add<ecs::LightComponent>(entity).light = std::move(light);
    }

    {
        const ecs::Entity entity = m_world.create();

        m_world.add<ecs::IdentityComponent>(entity).name = "Ground";
        m_world.add<ecs::TransformComponent>(entity);

        m_world.add<ecs::RigidBodyComponent>(entity).body.setMotionType(BulletPhysics::dynamics::MotionType::Static);
        m_world.add<ecs::ColliderComponent>(entity).collider =
            std::make_unique<BulletPhysics::collision::collider::GroundCollider>(0.0);
    }

    {
        const ecs::Entity entity = spawnEntity(flat ? Preset::Square : Preset::Cube);
        const glm::vec3 position{0.0f, BODY_HEIGHT, 0.0f};

        m_world.get<ecs::IdentityComponent>(entity)->name = flat ? "Square" : "Cube";
        m_world.get<ecs::TransformComponent>(entity)->transform.setPosition(position);
        m_world.get<ecs::RigidBodyComponent>(entity)->body.setPosition({position.x, position.y, position.z});
    }
}

void Editor::openMainScene()
{
    const project::Project& project = project::Project::instance();
    const std::string& key = project.getSettings().mainScene;

    // new project has no scene yet
    const bool missing = !key.empty() && !std::filesystem::exists(project.getPath(key));

    if (!missing)
    {
        m_scenes.request(key);
    }

    if (!m_scenes.apply())
    {
        fillNewScene();
    }

    m_history.reset(scene::toNode(m_world));

    if (missing)
    {
        saveScene(key);
    }
}

void Editor::destroyEntity(ecs::Entity entity)
{
    m_pendingDestroy.push_back(entity);
}

std::vector<ecs::Entity> Editor::getSelectedEntities() const
{
    return hasSelection() ? ecs::systems::HierarchySystem::getSubtree(m_world, m_selection) : std::vector<ecs::Entity>{};
}

scene::Node Editor::getSelectionTree() const
{
    return scene::toNode(m_world, getSelectedEntities());
}

void Editor::pasteEntities(scene::Node entities)
{
    const auto* transform = m_world.get<ecs::TransformComponent>(m_selection);

    m_pendingPaste.emplace_back(std::move(entities), transform ? transform->parent : ecs::INVALID_ENTITY);
}

void Editor::cutSelection()
{
    copySelection();
    destroySelection();
}

void Editor::destroySubtree(ecs::Entity entity)
{
    for (ecs::Entity dead : ecs::systems::HierarchySystem::getSubtree(m_world, entity))
    {
        m_world.destroy(dead);

        if (m_selection == dead)
        {
            m_selection = ecs::INVALID_ENTITY;
        }
    }
}

void Editor::applyCommands()
{
    const bool replaced = m_pendingClear || m_scenes.isPending();

    if (replaced)
    {
        m_selection = ecs::INVALID_ENTITY;
    }

    if (!m_scenes.apply() && m_pendingClear)
    {
        m_scenes.clear();
        fillNewScene();
    }

    m_pendingClear = false;

    if (replaced && isEditing())
    {
        m_history.reset(scene::toNode(m_world));
        m_edited = false;
    }

    m_edited |= !m_pendingCreate.empty() || !m_pendingInstance.empty() || !m_pendingPaste.empty() ||
                !m_pendingDestroy.empty() || !m_pendingAdd.empty() || !m_pendingRemove.empty();

    if (m_pendingPrefab != ecs::INVALID_ENTITY)
    {
        savePrefab(m_pendingPrefab);
        m_pendingPrefab = ecs::INVALID_ENTITY;
    }

    for (Preset preset : m_pendingCreate)
    {
        m_selection = spawnEntity(preset);
    }

    for (const auto& [key, parent] : m_pendingInstance)
    {
        if (const ecs::Entity entity = spawnPrefab(key, parent); entity != ecs::INVALID_ENTITY)
        {
            m_selection = entity;
        }
    }

    for (const auto& [entities, parent] : m_pendingPaste)
    {
        m_selection = scene::fromNode(m_world, entities, parent);
    }

    for (ecs::Entity entity : m_pendingDestroy)
    {
        destroySubtree(entity);
    }

    for (const auto& [entity, type] : m_pendingAdd)
    {
        if (auto* component = static_cast<ecs::Component*>(type->create()))
        {
            m_world.attach(entity, std::unique_ptr<ecs::Component>(component));
        }
    }

    for (const auto& [entity, type] : m_pendingRemove)
    {
        // physics holds raw pointers, detach first
        m_physics.detach(m_world, entity);
        m_world.detach(entity, type);
    }

    m_pendingCreate.clear();
    m_pendingInstance.clear();
    m_pendingPaste.clear();
    m_pendingDestroy.clear();
    m_pendingAdd.clear();
    m_pendingRemove.clear();
}

} // namespace interface
} // namespace BulletEngine
