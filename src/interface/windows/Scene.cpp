/*
 * Scene.cpp
 */

#include "interface/Editor.h"

#include "ecs/Components.h"

#include "render/Renderer.h"

#include "imgui.h"

#include <algorithm>

namespace BulletEngine {
namespace interface {

constexpr float TOGGLE_MARGIN = 8.0f;
constexpr float TOGGLE_WIDTH = 34.0f;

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

void Editor::renderViews(BulletRender::scene::Scene& scene)
{
    // game in plain pixels, as exported
    const ImVec2 density = ImGui::GetIO().DisplayFramebufferScale;

    resizeView(m_sceneView, m_sceneSize * glm::vec2(density.x, density.y));
    resizeView(m_gameView, m_gameSize);

    // set by render system, restored below
    BulletRender::scene::Camera* const gameCamera = scene.getActiveCamera();

    if (m_sceneView)
    {
        for (auto& pass : m_gamePasses)
        {
            pass->setEnabled(false);
        }

        scene.setActiveCamera(&getCamera());

        BulletRender::render::Renderer::renderTo(scene, *m_sceneView);

        for (auto& pass : m_gamePasses)
        {
            pass->setEnabled(true);
        }

        scene.setActiveCamera(gameCamera);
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

    BulletRender::render::Renderer::renderTo(scene, *m_gameView);

    // restore user setting
    for (auto& entry : m_editorPasses)
    {
        entry.pass->setEnabled(entry.shown);
    }
}

static bool drawView(const char* title, bool& shown, const BulletRender::render::FrameBuffer* view,
                     glm::vec2& size, glm::vec2& clicked, ImGuiWindowFlags flags = ImGuiWindowFlags_None)
{
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    ImGui::Begin(title, &shown, flags | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);

    const ImVec2 available = ImGui::GetContentRegionAvail();
    size = {std::max(available.x, 0.0f), std::max(available.y, 0.0f)};

    if (!view)
    {
        return false;
    }

    const ImVec2 origin = ImGui::GetCursorScreenPos();

    // flip v, gl origin at bottom
    ImGui::Image(static_cast<ImTextureID>(view->getColorTexture()), available, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));

    if (ImGui::IsItemClicked())
    {
        const ImVec2 cursor = ImGui::GetMousePos();
        clicked = {cursor.x - origin.x, cursor.y - origin.y};
    }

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

void Editor::drawProjectionToggle()
{
    // after view image, uses its rect
    const ImVec2 min = ImGui::GetItemRectMin();
    const ImVec2 max = ImGui::GetItemRectMax();

    ImGui::SetCursorScreenPos({max.x - TOGGLE_MARGIN - TOGGLE_WIDTH, min.y + TOGGLE_MARGIN});

    if (ImGui::Button(m_flatView ? "2D" : "3D", {TOGGLE_WIDTH, 0.0f}))
    {
        m_flatView = !m_flatView;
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

    if (drawView(SCENE_PANEL, m_showScene, m_sceneView.get(), m_sceneSize, m_scenePick, mark))
    {
        if (ImGui::IsItemHovered())
        {
            m_flatCamera->setZoomAnchor(viewAnchor(ImGui::GetItemRectMin(), m_sceneSize));
        }

        drawProjectionToggle();
    }

    listenActions(ENTITY_ACTIONS);

    // focus kept while look lasts
    const bool looking = ImGui::IsMouseDown(ImGuiMouseButton_Right);

    m_sceneFocused = looking ? m_sceneFocused : (ImGui::IsWindowFocused() || ImGui::IsWindowHovered());

    ImGui::End();
    ImGui::PopStyleVar();
}

void Editor::drawGame()
{
    if (!m_showGame)
    {
        m_gameSize = {0.0f, 0.0f};
        return;
    }

    glm::vec2 ignored;
    drawView(GAME_PANEL, m_showGame, m_gameView.get(), m_gameSize, ignored);

    ImGui::End();
    ImGui::PopStyleVar();
}

} // namespace interface
} // namespace BulletEngine
