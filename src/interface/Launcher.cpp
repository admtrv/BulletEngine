/*
 * Launcher.cpp
 */

#include "Launcher.h"

#include "project/Project.h"
#include "project/Recent.h"

#include "interface/elements/Widgets.h"
#include "utils/File.h"

#include "imgui.h"

#include <filesystem>
#include <optional>

namespace BulletEngine {
namespace interface {

namespace fs = std::filesystem;

constexpr const char* LAUNCHER_TITLE = "Projects";
constexpr const char* CREATE_TITLE = "New Project";
constexpr const char* FIRST_SCENE = "Scene.scene";

constexpr project::Mode MODES[] = {project::Mode::Mode2D, project::Mode::Mode3D};

constexpr float CARD_HEIGHT = 28.0f;

bool Launcher::open(const std::string& path)
{
    if (!project::Project::instance().open(path))
    {
        m_error = "cannot open " + path;
        return false;
    }

    project::Recent::instance().add(project::Project::instance().getRoot());
    return true;
}

void Launcher::drawBar()
{
    if (ImGui::BeginMenuBar())
    {
        if (ImGui::MenuItem("New"))
        {
            m_creating = true;
            m_error.clear();
        }

        if (ImGui::MenuItem("Open"))
        {
            m_browser.open = true;
            m_error.clear();
        }

        ImGui::EndMenuBar();
    }

    std::string picked;

    if (BulletRender::interface::fileBrowser(m_browser, picked))
    {
        open(picked);
    }
}

void Launcher::drawCard(const std::string& path)
{
    const float deleteWidth = BulletRender::interface::buttonWidth({"Delete"});
    const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
    const float padding = ImGui::GetStyle().FramePadding.x;

    const float cardWidth = ImGui::GetContentRegionAvail().x;
    const ImVec2 corner = ImGui::GetCursorScreenPos();

    const bool there = fs::is_directory(path);

    ImGui::BeginDisabled(!there);

    ImGui::SetNextItemAllowOverlap();     // delete lies on card

    if (ImGui::Selectable("##card", false, ImGuiSelectableFlags_None, {cardWidth, CARD_HEIGHT}))
    {
        open(path);
    }

    // text over selectable
    ImGui::SetCursorScreenPos({corner.x + padding, corner.y + padding});
    ImGui::TextUnformatted(fs::path(path).filename().string().c_str());

    ImGui::SameLine();
    ImGui::TextDisabled("%s", path.c_str());

    ImGui::EndDisabled();

    ImGui::SetCursorScreenPos({corner.x + cardWidth - deleteWidth - spacing, corner.y});

    if (ImGui::Button("Delete", {deleteWidth, CARD_HEIGHT}))
    {
        m_pendingDelete = path;
    }
}

void Launcher::drawRecent()
{
    // copy, card may reorder list
    const std::vector<std::string> paths = project::Recent::instance().getPaths();

    for (const std::string& path : paths)
    {
        ImGui::PushID(path.c_str());
        drawCard(path);
        ImGui::PopID();
    }
}

void Launcher::drawCreate()
{
    if (!BulletRender::interface::beginForm(CREATE_TITLE, &m_creating))
    {
        if (!m_creating)
        {
            m_error.clear();
        }

        return;
    }

    if (m_folderSlot.path.empty())
    {
        m_folderSlot.path = BulletRender::utils::getHomeFolder();
    }

    BulletRender::interface::inputTextField("Name", m_name, sizeof(m_name));

    if (BulletRender::interface::assetField("Folder", m_folderSlot.path.c_str(), !m_folderSlot.path.empty(), m_folderSlot) == BulletRender::interface::AssetAction::Clear)
    {
        m_folderSlot.path.clear();
    }

    BulletRender::interface::comboField("Mode", m_mode, MODES);

    BulletRender::interface::errorText(m_error);

    enum Answer : size_t { Cancel, Create };

    const std::optional<size_t> answer =
        BulletRender::interface::buttonRow({"Cancel", "Create"}, BulletRender::interface::buttonWidth({"Cancel", "Create"}), m_name[0] != '\0');

    if (answer == Cancel)
    {
        m_creating = false;
        m_error.clear();

        ImGui::CloseCurrentPopup();
    }

    if (answer == Create)
    {
        project::Settings settings;
        settings.name = m_name;
        settings.mainScene = FIRST_SCENE;
        settings.mode = m_mode;
        settings.identifier = project::makeIdentifier(settings.name);

        const std::string folder = (fs::path(m_folderSlot.path) / settings.name).generic_string();

        if (project::Project::create(folder, settings) && open(folder))
        {
            m_creating = false;
            ImGui::CloseCurrentPopup();
        }
        else if (m_error.empty())
        {
            m_error = "cannot create " + folder;
        }
    }

    ImGui::EndPopup();
}

void Launcher::draw()
{
    const ImGuiViewport* viewport = ImGui::GetMainViewport();

    ImGui::SetNextWindowPos(viewport->WorkPos);
    ImGui::SetNextWindowSize(viewport->WorkSize);
    ImGui::SetNextWindowViewport(viewport->ID);

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 0.0f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);

    const ImGuiWindowFlags flags =
        ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoCollapse |
        ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus |
        ImGuiWindowFlags_NoNavFocus | ImGuiWindowFlags_MenuBar;

    ImGui::Begin(LAUNCHER_TITLE, nullptr, flags);
    ImGui::PopStyleVar(2);

    drawBar();
    drawRecent();
    BulletRender::interface::errorText(m_error);

    ImGui::End();

    if (m_creating)
    {
        drawCreate();
    }

    // deferred, list walked above
    if (!m_pendingDelete.empty())
    {
        project::Recent::instance().remove(m_pendingDelete);
        m_pendingDelete.clear();
    }
}

} // namespace interface
} // namespace BulletEngine
