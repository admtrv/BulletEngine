/*
 * Editor.cpp
 */

#include "Editor.h"

#include "app/Window.h"
#include "interface/elements/Fonts.h"
#include "interface/elements/Theme.h"
#include "ecs/Components.h"
#include "files/FileSystem.h"
#include "project/Project.h"
#include "scene/Serializer.h"

#include "imgui.h"
#include "imgui_internal.h"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <string_view>
#include <utility>

namespace BulletEngine {
namespace interface {

namespace fs = std::filesystem;

constexpr const char* DOCK_ID = "EngineDockSpace";
constexpr const char* LAYOUT_FILE = "layout.ini";
constexpr const char* PANELS_ENTRY = "Panels";
constexpr float SIDE_PANEL_FRACTION = 0.20f;
constexpr float CONSOLE_PANEL_FRACTION = 0.25f;
constexpr float VIEW_SPLIT_FRACTION = 0.5f;

// default scene view
constexpr glm::vec3 EDITOR_CAMERA_POSITION{0.0f, 5.0f, 6.0f};
constexpr float EDITOR_CAMERA_YAW = -90.0f;
constexpr float EDITOR_CAMERA_PITCH = -35.0f;
constexpr float EDITOR_CAMERA_FOV = 60.0f;
constexpr float EDITOR_CAMERA_SPEED = 3.0f;
constexpr float EDITOR_CAMERA_NEAR = 0.1f;

const Editor::Panel Editor::PANELS[] = {
    {SCENE_PANEL, &Editor::m_showScene},
    {GAME_PANEL, &Editor::m_showGame},
    {HIERARCHY_PANEL, &Editor::m_showHierarchy},
    {INSPECTOR_PANEL, &Editor::m_showInspector},
    {CONSOLE_PANEL, &Editor::m_showConsole},
    {EXPLORER_PANEL, &Editor::m_showExplorer}
};

Editor::Editor(ecs::World& world, BulletRender::scene::Scene& drawn, scene::SceneController& scenes, ecs::systems::PhysicsSystem& physics, ecs::systems::DebugDrawSystem& debugDraw)
    : m_world(world), m_drawn(drawn), m_scenes(scenes), m_physics(physics), m_debugDraw(debugDraw),
      m_camera(std::make_unique<BulletRender::scene::FlyCamera>(EDITOR_CAMERA_POSITION, EDITOR_CAMERA_YAW, EDITOR_CAMERA_PITCH,
                                                               EDITOR_CAMERA_FOV, EDITOR_CAMERA_SPEED, EDITOR_CAMERA_NEAR, EDITOR_CAMERA_FAR)),
      m_flatCamera(std::make_unique<BulletRender::scene::PanCamera>()) {}

BulletRender::scene::Camera& Editor::getCamera()
{
    return m_flatView ? static_cast<BulletRender::scene::Camera&>(*m_flatCamera) : *m_camera;
}

void Editor::beforeFrame()
{
    if (!m_prepared)
    {
        m_prepared = true;

        BulletRender::interface::Theme::apply();
        restoreLayout();
    }

    BulletRender::interface::Theme::update();
    BulletRender::interface::Fonts::apply();
}

void Editor::draw()
{
    // whole drag is one step
    if (!ImGui::IsAnyItemActive())
    {
        recordEdits();
    }

    // window cross
    if (BulletRender::app::Window::shouldClose())
    {
        BulletRender::app::Window::setShouldClose(false);
        quit();
    }

    drawDockSpace();

    drawScene();
    drawGame();
    drawHierarchy();
    drawInspector();
    drawConsole();
    drawExplorer();
    drawSettings();
    drawBuild();
    drawEntryForms();
    drawSceneBrowser();
    drawUnsaved();

    if (m_focusPanel)
    {
        ImGui::SetWindowFocus(m_focusPanel);
        m_focusPanel = nullptr;
    }

    applyCommands();
}

void Editor::restoreLayout()
{
    m_layoutPath = (fs::path(files::getConfigFolder()) / LAYOUT_FILE).string();
    ImGui::GetIO().IniFilename = m_layoutPath.c_str();

    // imgui keeps no closed panels
    ImGuiSettingsHandler handler;
    handler.TypeName = PANELS_ENTRY;
    handler.TypeHash = ImHashStr(PANELS_ENTRY);
    handler.UserData = this;

    handler.ReadOpenFn = [](ImGuiContext*, ImGuiSettingsHandler* self, const char*) { return self->UserData; };

    handler.ReadLineFn = [](ImGuiContext*, ImGuiSettingsHandler*, void* entry, const char* line) {
        const std::string_view text = line;
        const size_t split = text.find('=');

        for (const Panel& panel : PANELS)
        {
            if (split != std::string_view::npos && text.substr(0, split) == panel.name)
            {
                static_cast<Editor*>(entry)->*panel.shown = text.substr(split + 1) == "1";
            }
        }
    };

    handler.WriteAllFn = [](ImGuiContext*, ImGuiSettingsHandler* self, ImGuiTextBuffer* out) {
        out->appendf("[%s][Shown]\n", PANELS_ENTRY);

        for (const Panel& panel : PANELS)
        {
            out->appendf("%s=%d\n", panel.name, static_cast<Editor*>(self->UserData)->*panel.shown ? 1 : 0);
        }

        out->append("\n");
    };

    ImGui::AddSettingsHandler(&handler);
}

void Editor::drawDockSpace()
{
    const ImGuiViewport* viewport = ImGui::GetMainViewport();

    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    ImGui::SetNextWindowViewport(viewport->ID);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));

    const ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus |
        ImGuiWindowFlags_NoNavFocus | ImGuiWindowFlags_MenuBar;

    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
    ImGui::Begin("DockHost", nullptr, flags);
    ImGui::PopStyleColor();
    ImGui::PopStyleVar(3);

    const ImGuiID dockId = ImGui::GetID(DOCK_ID);
    const ImGuiDockNodeFlags dockFlags =
        ImGuiDockNodeFlags_PassthruCentralNode | static_cast<ImGuiDockNodeFlags>(ImGuiDockNodeFlags_NoCloseButton);

    // no node on first run
    const bool fresh = m_layoutReset || !ImGui::DockBuilderGetNode(dockId);

    ImGui::DockSpace(dockId, ImVec2(0.0f, 0.0f), dockFlags);

    if (fresh)
    {
        m_layoutReset = false;
        buildLayout(dockId);
    }

    drawMenuBar();

    for (const Actions* actions : {&PROJECT_ACTIONS, &SCENE_ACTIONS, &EDIT_ACTIONS, &PLAY_ACTIONS})
    {
        listenActions(*actions, ImGuiInputFlags_RouteGlobal);
    }

    ImGui::End();
}

void Editor::buildLayout(unsigned dockId)
{
    ImGui::DockBuilderRemoveNode(dockId);
    ImGui::DockBuilderAddNode(dockId, static_cast<ImGuiDockNodeFlags>(ImGuiDockNodeFlags_DockSpace) | ImGuiDockNodeFlags_PassthruCentralNode);
    ImGui::DockBuilderSetNodeSize(dockId, ImGui::GetMainViewport()->WorkSize);

    ImGuiID center = dockId;
    const ImGuiID left = ImGui::DockBuilderSplitNode(center, ImGuiDir_Left, SIDE_PANEL_FRACTION, nullptr, &center);
    const ImGuiID right = ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, SIDE_PANEL_FRACTION / (1.0f - SIDE_PANEL_FRACTION), nullptr, &center);
    const ImGuiID bottom = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, CONSOLE_PANEL_FRACTION, nullptr, &center);

    ImGui::DockBuilderDockWindow(HIERARCHY_PANEL, left);
    ImGui::DockBuilderDockWindow(INSPECTOR_PANEL, right);
    ImGui::DockBuilderDockWindow(CONSOLE_PANEL, bottom);
    ImGui::DockBuilderDockWindow(EXPLORER_PANEL, bottom);
    const ImGuiID game = ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, VIEW_SPLIT_FRACTION, nullptr, &center);

    ImGui::DockBuilderDockWindow(SCENE_PANEL, center);
    ImGui::DockBuilderDockWindow(GAME_PANEL, game);

    ImGui::DockBuilderFinish(dockId);
}

void Editor::openPanel(bool& shown, const char* name)
{
    shown = true;

    // window created next frame, focus deferred
    m_focusPanel = name;
}

void Editor::newScene()
{
    leaveScene([this]() { m_pendingClear = true; });
}

void Editor::openScene()
{
    openSceneBrowser(BulletRender::interface::BrowserMode::Open);
}

void Editor::requestScene(const std::string& key)
{
    if (key != m_scenes.getKey())
    {
        leaveScene([this, key]() { m_scenes.request(key); });
    }
}

void Editor::saveCurrentScene()
{
    // no key until first save
    if (m_scenes.getKey().empty())
    {
        saveSceneAs();
        return;
    }

    saveScene(m_scenes.getKey());
}

void Editor::saveSceneAs()
{
    openSceneBrowser(BulletRender::interface::BrowserMode::Save);
}

void Editor::quit()
{
    leaveScene([]() { BulletRender::app::Window::setShouldClose(true); });
}

void Editor::leaveScene(std::function<void()> next)
{
    closeForms();
    setMode(Mode::Edit);
    recordEdits();

    m_leave = std::move(next);
}

void Editor::drawUnsaved()
{
    // save may ask for name first
    if (!m_leave || m_sceneBrowser.open)
    {
        return;
    }

    enum Answer : size_t { Cancel, Discard, Save };

    std::optional<size_t> answer = Discard;

    if (!m_history.isSaved())
    {
        const std::string& key = m_scenes.getKey();

        answer = BulletRender::interface::questionForm("Unsaved Scene", (key.empty() ? SCENE_DEFAULT_NAME : key) + " has unsaved changes",
                                                       {"Cancel", "Don't Save", "Save"});
    }

    if (answer == Save)
    {
        saveCurrentScene();
    }
    else if (answer)
    {
        const std::function<void()> next = std::exchange(m_leave, nullptr);

        if (answer == Discard)
        {
            next();
        }
    }
}

void Editor::recordEdits()
{
    if (m_edited && isEditing())
    {
        m_history.record(scene::toNode(m_world));
    }

    m_edited = false;
}

void Editor::restoreScene(const std::string& key)
{
    m_scenes.restore(m_history.getState(), key);

    if (!hasSelection())
    {
        m_selection = ecs::INVALID_ENTITY;
    }
}

void Editor::undo()
{
    recordEdits();

    if (m_history.undo())
    {
        restoreScene(m_scenes.getKey());
    }
}

void Editor::redo()
{
    recordEdits();

    if (m_history.redo())
    {
        restoreScene(m_scenes.getKey());
    }
}

void Editor::saveScene(const std::string& key)
{
    recordEdits();

    if (!scene::save(m_world, project::Project::instance().getPath(key)))
    {
        std::cerr << "scene save failed: " << key << '\n';
        return;
    }

    m_scenes.setKey(key);
    m_history.setSaved(true);
    project::Project::instance().rescan();
}

void Editor::savePrefab(ecs::Entity entity)
{
    const auto* identity = m_world.get<ecs::IdentityComponent>(entity);
    const std::string key = (identity ? identity->name : std::string("Entity")) + scene::PREFAB_EXTENSION;

    if (!scene::savePrefab(m_world, entity, project::Project::instance().getPath(key)))
    {
        std::cerr << "prefab save failed: " << key << '\n';
        return;
    }

    project::Project::instance().rescan();
}

void Editor::openForm(bool& open)
{
    open = true;

    m_settings = project::Project::instance().getSettings();
    m_iconSlot.error.clear();
    m_mainSceneSlot.error.clear();
}

void Editor::closeForms()
{
    if (m_settingsEdited)
    {
        applySettings();
    }

    m_settingsOpen = false;
    m_buildOpen = false;
    m_sceneBrowser.open = false;
    m_renameOpen = false;
    m_folderOpen = false;
    m_entryDelete.clear();
}

void Editor::openSceneBrowser(BulletRender::interface::BrowserMode mode)
{
    const project::Project& project = project::Project::instance();
    const fs::path current = m_scenes.getKey();

    m_sceneBrowser.mode = mode;
    m_sceneBrowser.title = mode == BulletRender::interface::BrowserMode::Save ? "Save Scene" : "Open Scene";
    m_sceneBrowser.name = current.empty() ? SCENE_DEFAULT_NAME : current.stem().string();
    m_sceneBrowser.chosen = current.empty() ? std::string{} : project.getPath(m_scenes.getKey());
    m_sceneBrowser.root = project.getRoot();
    m_sceneBrowser.open = true;

    // current scene visible at once
    for (fs::path folder = current.parent_path(); !folder.empty(); folder = folder.parent_path())
    {
        m_sceneBrowser.opened.insert(project.getPath(folder.generic_string()));
    }
}

void Editor::drawSceneBrowser()
{
    std::string picked;

    if (!BulletRender::interface::fileBrowser(m_sceneBrowser, picked))
    {
        return;
    }

    const std::string key = project::Project::instance().getKey(picked);

    if (key.empty())
    {
        std::cerr << "scene outside of project: " << picked << '\n';
        return;
    }

    if (m_sceneBrowser.mode == BulletRender::interface::BrowserMode::Save)
    {
        saveScene(key);
    }
    else
    {
        requestScene(key);
    }
}

void Editor::drawEditorMenu()
{
    for (EditorPass& entry : m_editorPasses)
    {
        if (entry.name && ImGui::MenuItem(entry.name, nullptr, &entry.shown))
        {
            entry.pass->setEnabled(entry.shown);
        }
    }
}

void Editor::drawDebugMenu()
{
    bool colliders = m_debugDraw.isShowColliders();

    if (ImGui::MenuItem("Visible Colliders", nullptr, &colliders))
    {
        m_debugDraw.setShowColliders(colliders);
    }

    bool physics = m_debugDraw.isShowPhysics();

    if (ImGui::MenuItem("Visible Physics", nullptr, &physics))
    {
        m_debugDraw.setShowPhysics(physics);
    }

    bool lights = m_debugDraw.isShowLights();

    if (ImGui::MenuItem("Visible Lights", nullptr, &lights))
    {
        m_debugDraw.setShowLights(lights);
    }

    bool cameras = m_debugDraw.isShowCameras();

    if (ImGui::MenuItem("Visible Cameras", nullptr, &cameras))
    {
        m_debugDraw.setShowCameras(cameras);
    }
}

void Editor::setMode(Mode mode)
{
    if (mode == m_mode)
    {
        return;
    }

    if (mode == Mode::Play)
    {
        recordEdits();
        m_editedScene = m_scenes.getKey();
    }
    else
    {
        restoreScene(m_editedScene);
    }

    m_mode = mode;

    // after world restore
    for (const ModeListener& listener : m_modeListeners)
    {
        listener(m_mode);
    }
}

void Editor::togglePlay()
{
    setMode(isPlaying() ? Mode::Edit : Mode::Play);
}

void Editor::drawPlayBar()
{
    const char* label = isPlaying() ? "Stop" : "Play";
    const float cursor = ImGui::GetCursorPosX();

    ImGui::SetCursorPosX((ImGui::GetWindowWidth() - ImGui::CalcTextSize(label).x) * 0.5f);

    if (BulletRender::interface::barItem(label, isPlaying()))
    {
        togglePlay();
    }

    // menu bar draws no keys
    ImGui::SetItemTooltip("%s", getKeysText(PLAY_ACTIONS.front().keys).c_str());

    ImGui::SetCursorPosX(cursor);
}

void Editor::drawMenuBar()
{
    if (ImGui::BeginMenuBar())
    {
        if (ImGui::BeginMenu("Project"))
        {
            drawActions(PROJECT_ACTIONS);
            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Scene"))
        {
            drawActions(SCENE_ACTIONS);
            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Edit"))
        {
            drawActions(EDIT_ACTIONS);
            ImGui::Separator();
            drawActions(ENTITY_ACTIONS);
            ImGui::EndMenu();
        }

        if (ImGui::BeginMenu("Windows"))
        {
            for (const Panel& panel : PANELS)
            {
                if (ImGui::MenuItem(panel.name))
                {
                    openPanel(this->*panel.shown, panel.name);
                }
            }

            ImGui::Separator();

            if (ImGui::MenuItem("Reset"))
            {
                for (const Panel& panel : PANELS)
                {
                    this->*panel.shown = true;
                }

                m_layoutReset = true;
            }

            ImGui::EndMenu();
        }

        drawPlayBar();

        if (ImGui::BeginMenu("Settings"))
        {
            if (ImGui::BeginMenu("Editor"))
            {
                drawEditorMenu();
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Debug"))
            {
                drawDebugMenu();
                ImGui::EndMenu();
            }

            ImGui::EndMenu();
        }

        ImGui::EndMenuBar();
    }
}

} // namespace interface
} // namespace BulletEngine
