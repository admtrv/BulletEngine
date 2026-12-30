/*
 * Scene.cpp
 */

#include "interface/Editor.h"

#include "ecs/Components.h"

#include "render/Renderer.h"

#include "imgui.h"

#include <algorithm>
#include <limits>

namespace BulletEngine {
namespace interface {

constexpr float BUTTON_MARGIN = 8.0f;
constexpr float BUTTON_GAP = 4.0f;
constexpr float VIEW_WIDTH = 34.0f;

constexpr float FOCUS_RADIUS = 1.0f;     // for object without model

static void resizeView(std::unique_ptr<BulletRender::render::FrameBuffer>& view, const glm::vec2& size)
{
    const int width = static_cast<int>(size.x);
    const int height = static_cast<int>(size.y);

    if (width <= 0 || height <= 0)
    {
        view.reset();
        return;
    }

    if (!view)
    {
        view = std::make_unique<BulletRender::render::FrameBuffer>(width, height);
    }
    else if (view->getWidth() != width || view->getHeight() != height)
    {
        view->resize(width, height);
    }
}

void Editor::renderViews()
{
    // game in plain pixels, as exported
    const ImVec2 density = ImGui::GetIO().DisplayFramebufferScale;

    resizeView(m_sceneView, m_sceneSize * glm::vec2(density.x, density.y));
    resizeView(m_gameView, m_gameSize);

    // set by render system, restored below
    BulletRender::scene::Camera* const gameCamera = m_drawn.getActiveCamera();

    if (m_sceneView)
    {
        for (auto& pass : m_gamePasses)
        {
            pass->setEnabled(false);
        }

        m_drawn.setActiveCamera(&getCamera());

        BulletRender::render::Renderer::renderTo(m_drawn, *m_sceneView);

        for (auto& pass : m_gamePasses)
        {
            pass->setEnabled(true);
        }

        m_drawn.setActiveCamera(gameCamera);
    }

    if (!m_gameView)
    {
        return;
    }

    // no camera, clear instead of stale frame
    if (!gameCamera)
    {
        m_gameView->bind();
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        m_gameView->unbind();

        return;
    }

    for (auto& entry : m_editorPasses)
    {
        entry.pass->setEnabled(false);
    }

    BulletRender::render::Renderer::renderTo(m_drawn, *m_gameView);

    // restore user setting
    for (auto& entry : m_editorPasses)
    {
        entry.pass->setEnabled(entry.shown);
    }
}

static bool drawView(const char* title, bool& shown, const BulletRender::render::FrameBuffer* view,
                     glm::vec2& size, ImGuiWindowFlags flags = ImGuiWindowFlags_None)
{
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin(title, &shown, flags | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);

    const ImVec2 available = ImGui::GetContentRegionAvail();
    size = {std::max(available.x, 0.0f), std::max(available.y, 0.0f)};

    if (!view || size.x <= 0.0f || size.y <= 0.0f)
    {
        return false;
    }

    // flip v, gl origin at bottom
    ImGui::Image(static_cast<ImTextureID>(view->getColorTexture()), available, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));

    return true;
}

// cursor in view, -1..1
static glm::vec2 viewAnchor(const ImVec2& origin, const glm::vec2& size)
{
    if (size.x <= 0.0f || size.y <= 0.0f)
    {
        return {0.0f, 0.0f};
    }

    const ImVec2 cursor = ImGui::GetMousePos();

    return {(cursor.x - origin.x) / size.x * 2.0f - 1.0f,
            1.0f - (cursor.y - origin.y) / size.y * 2.0f};
}

void Editor::drawViewButtons()
{
    // after view image, uses its rect
    const ImVec2 min = ImGui::GetItemRectMin();
    const ImVec2 max = ImGui::GetItemRectMax();

    // same width in every mode
    float width = 0.0f;

    for (const Action& action : GIZMO_ACTIONS)
    {
        width = std::max(width, ImGui::CalcTextSize(action.name).x);
    }

    width += ImGui::GetStyle().FramePadding.x * 2.0f;

    const float right = max.x - BUTTON_MARGIN - VIEW_WIDTH;
    const float top = min.y + BUTTON_MARGIN;

    ImGui::SetCursorScreenPos({right - BUTTON_GAP - width, top});

    const size_t mode = static_cast<size_t>(m_gizmo.getMode());

    if (ImGui::Button(GIZMO_ACTIONS[mode].name, {width, 0.0f}))
    {
        const Action& next = GIZMO_ACTIONS[(mode + 1) % GIZMO_ACTIONS.size()];
        (this->*next.run)();
    }

    ImGui::SetCursorScreenPos({right, top});

    if (ImGui::Button(m_flatView ? "2D" : "3D", {VIEW_WIDTH, 0.0f}))
    {
        m_flatView = !m_flatView;
    }
}

BulletRender::scene::Transform* Editor::getSelectedTransform() const
{
    auto* component = hasSelection() ? m_world.get<ecs::TransformComponent>(m_selection) : nullptr;
    return component ? &component->transform : nullptr;
}

void Editor::drawGizmo()
{
    if (const auto* transform = getSelectedTransform())
    {
        m_gizmo.draw(m_debugDraw.getDebugDraw(), *transform);
    }
}

// handle wins over object
void Editor::grabSelection(const BulletRender::interface::Gizmo::View& view)
{
    if (const auto* transform = getSelectedTransform(); transform && m_gizmo.isHovered())
    {
        m_gizmo.grab(view, *transform);
        return;
    }

    const auto* object = m_picker.pick(m_drawn, view.camera, view.cursor, view.size);
    m_selection = object ? object->getTag() : ecs::INVALID_ENTITY;
}

void Editor::focusSelection()
{
    const auto* transform = getSelectedTransform();

    if (!transform || m_sceneSize.x <= 0.0f || m_sceneSize.y <= 0.0f)
    {
        return;
    }

    glm::vec3 min{std::numeric_limits<float>::max()};
    glm::vec3 max{std::numeric_limits<float>::lowest()};
    const std::vector<ecs::Entity> selected = getSelectedEntities();

    for (const auto& object : m_drawn.getObjects())
    {
        if (std::ranges::find(selected, object->getTag()) == selected.end())
        {
            continue;
        }

        const glm::mat4& matrix = object->getTransform().getMatrix();
        const glm::vec3 half = (object->getModel()->getBoundsMax() - object->getModel()->getBoundsMin()) * 0.5f;

        const glm::vec3 middle = glm::vec3(matrix * glm::vec4(object->getModel()->getBoundsMin() + half, 1.0f));
        const glm::vec3 reach = glm::abs(glm::vec3(matrix[0])) * half.x + glm::abs(glm::vec3(matrix[1])) * half.y + glm::abs(glm::vec3(matrix[2])) * half.z;

        min = glm::min(min, middle - reach);
        max = glm::max(max, middle + reach);
    }

    const float radius = min.x <= max.x ? glm::distance(min, max) * 0.5f : 0.0f;
    const glm::vec3 center = radius > 0.0f ? (min + max) * 0.5f : transform->getPosition();

    m_flight.start(getCamera(), center, radius > 0.0f ? radius : FOCUS_RADIUS, m_sceneSize.x / m_sceneSize.y);
}

void Editor::editSelection()
{
    const ImVec2 min = ImGui::GetItemRectMin();
    const ImVec2 mouse = ImGui::GetMousePos();

    ImGui::SetCursorScreenPos(min);
    ImGui::SetNextItemAllowOverlap();
    ImGui::InvisibleButton("view", ImGui::GetItemRectSize());
    ImGui::SetItemKeyOwner(ImGuiKey_Escape);     // else imgui lets item go

    const BulletRender::interface::Gizmo::View view{getCamera(), m_sceneSize, {mouse.x - min.x, mouse.y - min.y}};

    if (!ImGui::IsItemActive())
    {
        m_gizmo.release();

        if (const auto* transform = getSelectedTransform(); transform && ImGui::IsItemHovered())
        {
            m_gizmo.hover(view, *transform);
        }
        else
        {
            m_gizmo.leave();
        }
    }
    else if (ImGui::IsItemActivated())
    {
        grabSelection(view);
    }

    auto* transform = getSelectedTransform();

    if (!transform || !m_gizmo.isHeld())
    {
        return;
    }

    const bool edited = ImGui::IsKeyPressed(ImGuiKey_Escape) ? m_gizmo.cancel(*transform)
                                                             : m_gizmo.drag(view, *transform, ImGui::GetIO().KeyCtrl);

    if (edited)
    {
        m_edited = true;
        syncBody(m_selection);

        // held body gathers no speed
        if (auto* component = m_world.get<ecs::RigidBodyComponent>(m_selection); component && isPlaying())
        {
            component->body.setVelocity({});
            component->body.setAngularVelocity({});
        }
    }
}

void Editor::drawScene()
{
    if (!m_showScene)
    {
        m_sceneSize = {0.0f, 0.0f};
        m_sceneFocused = false;
        return;
    }

    // dot on tab
    const ImGuiWindowFlags mark = m_history.isSaved() ? ImGuiWindowFlags_None : ImGuiWindowFlags_UnsavedDocument;

    if (drawView(SCENE_PANEL, m_showScene, m_sceneView.get(), m_sceneSize, mark))
    {
        if (ImGui::IsItemHovered())
        {
            m_flatCamera->setZoomAnchor(viewAnchor(ImGui::GetItemRectMin(), m_sceneSize));
        }

        m_flight.update(getCamera(), ImGui::GetIO().DeltaTime);

        editSelection();
        drawViewButtons();
    }

    listenActions(ENTITY_ACTIONS);
    listenActions(VIEW_ACTIONS);
    listenActions(GIZMO_ACTIONS);

    // focus kept while look lasts
    const bool looking = ImGui::IsMouseDown(ImGuiMouseButton_Right);

    m_sceneFocused = looking ? m_sceneFocused : (ImGui::IsWindowFocused() || ImGui::IsWindowHovered());

    ImGui::End();
    ImGui::PopStyleVar();
}

void Editor::drawGame()
{
    m_gameClicked = false;

    if (!m_showGame)
    {
        m_gameSize = {0.0f, 0.0f};
        return;
    }

    if (drawView(GAME_PANEL, m_showGame, m_gameView.get(), m_gameSize))
    {
        const ImVec2 min = ImGui::GetItemRectMin();
        m_gameOrigin = {min.x, min.y};
        m_gameClicked = ImGui::IsItemClicked();
    }

    ImGui::End();
    ImGui::PopStyleVar();
}

} // namespace interface
} // namespace BulletEngine
