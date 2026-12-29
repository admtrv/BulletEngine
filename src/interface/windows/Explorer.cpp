/*
 * Explorer.cpp
 */

#include "interface/Editor.h"

#include "files/Shell.h"
#include "project/Project.h"
#include "project/References.h"
#include "scene/Serializer.h"

#include "interface/elements/Widgets.h"
#include "imgui.h"

#include <filesystem>
#include <utility>

namespace BulletEngine {
namespace interface {

namespace fs = std::filesystem;

constexpr const char* FOLDER_DEFAULT_NAME = "NewFolder";

void Editor::drawExplorer()
{
    if (!m_showExplorer)
    {
        return;
    }

    ImGui::Begin(EXPLORER_PANEL, &m_showExplorer);
    listenActions(ENTRY_ACTIONS);

    const project::Entry& root = project::Project::instance().getTree();

    m_explorerTree.reset();
    m_explorerTree.setRootless(true);

    acceptEntryDrop({});

    for (size_t i = 0; i < root.children.size(); i++)
    {
        drawEntry(root.children[i], i + 1 == root.children.size());
    }

    // empty place is project folder
    BulletRender::interface::windowContextMenu("root", [&]() {
        m_explorerSelection.clear();
        drawEntryMenu();
    });

    applyEntryCommands();

    ImGui::End();
}

// after tree walk, both rebuild it
void Editor::applyEntryCommands()
{
    project::Project& project = project::Project::instance();

    if (!m_pendingMove.key.empty())
    {
        const Move move = std::exchange(m_pendingMove, {});

        if (const std::string key = project.move(move.key, move.folder, move.name); !key.empty())
        {
            followEntry(move.key, key);
        }
    }

    if (!m_pendingDelete.empty())
    {
        const std::string key = std::exchange(m_pendingDelete, {});

        if (project.remove(key))
        {
            forgetEntry(key);
        }
    }
}

void Editor::forgetEntry(const std::string& key)
{
    // only copy is in editor now
    if (project::isInside(isPlaying() ? m_editedScene : m_scenes.getKey(), key))
    {
        m_editedScene.clear();
        m_scenes.setKey({});
        m_history.setSaved(false);
    }

    m_explorerSelection.clear();
}

void Editor::followEntry(const std::string& from, const std::string& to)
{
    std::string scene = m_scenes.getKey();

    project::relocate(scene, from, to);
    project::relocate(m_editedScene, from, to);
    project::relocate(m_clipboard, from, to);

    m_scenes.setKey(scene);

    // played world is dropped on stop
    recordEdits();

    if (m_history.relocate(from, to) && isEditing())
    {
        restoreScene(scene);
    }

    std::unordered_set<std::string> opened;

    for (std::string folder : m_opened)
    {
        project::relocate(folder, from, to);
        opened.insert(std::move(folder));
    }

    m_opened = std::move(opened);
    m_explorerSelection = to;
}

bool Editor::canChangeEntry() const
{
    return hasEntry() && !project::Project::instance().holdsProject(m_explorerSelection);
}

bool Editor::isEntryFolder() const
{
    std::error_code error;
    return fs::is_directory(project::Project::instance().getPath(m_explorerSelection), error);
}

std::string Editor::getEntryFolder() const
{
    return isEntryFolder() ? m_explorerSelection : fs::path(m_explorerSelection).parent_path().generic_string();
}

void Editor::toggleEntry(const std::string& folder)
{
    if (!m_opened.erase(folder))
    {
        m_opened.insert(folder);
    }
}

void Editor::drawEntryMenu()
{
    if (isEntryFolder())
    {
        drawActions(FOLDER_ACTIONS);
        ImGui::Separator();
    }

    if (hasEntry())
    {
        drawActions(ENTRY_ACTIONS);
        ImGui::Separator();
    }

    drawActions(REVEAL_ACTIONS);
}

void Editor::openEntry()
{
    if (m_explorerSelection.ends_with(scene::SCENE_EXTENSION))
    {
        requestScene(m_explorerSelection);
    }
    else if (isEntryFolder())
    {
        toggleEntry(m_explorerSelection);
    }
    else
    {
        files::openFile(project::Project::instance().getPath(m_explorerSelection));
    }
}

void Editor::revealEntry()
{
    files::revealFile(project::Project::instance().getPath(m_explorerSelection));
}

void Editor::askNewFolder()
{
    m_entryName = FOLDER_DEFAULT_NAME;
    m_folderOpen = true;
}

void Editor::askEntryRename()
{
    const fs::path entry = m_explorerSelection;

    // folder may have dot in name
    m_entryExtension = isEntryFolder() ? std::string{} : entry.extension().string();
    m_entryName = entry.filename().string();
    m_entryName.resize(m_entryName.size() - m_entryExtension.size());
    m_renameOpen = true;
}

void Editor::drawEntryForms()
{
    project::Project& project = project::Project::instance();

    if (m_folderOpen)
    {
        const std::string folder = getEntryFolder();

        if (BulletRender::interface::nameForm("New Folder", "Create", m_entryName, project.canPlace(folder, m_entryName), m_folderOpen))
        {
            m_explorerSelection = project.createFolder(folder, m_entryName);
            m_opened.insert(folder);
        }
    }

    if (m_renameOpen)
    {
        const std::string folder = fs::path(m_explorerSelection).parent_path().generic_string();
        const bool valid = !m_entryName.empty() && project.canPlace(folder, m_entryName + m_entryExtension, m_explorerSelection);

        if (BulletRender::interface::nameForm("Rename", "Rename", m_entryName, valid, m_renameOpen))
        {
            m_pendingMove = {m_explorerSelection, folder, m_entryName + m_entryExtension};
        }
    }

    if (!m_entryDelete.empty())
    {
        enum Answer : size_t { Cancel, Delete };

        const std::optional<size_t> answer =
            BulletRender::interface::questionForm("Delete File", m_entryDelete + " will be permanently deleted from disk", {"Cancel", "Delete"}, BulletRender::interface::Action::Danger);

        if (answer == Delete)
        {
            m_pendingDelete = m_entryDelete;
        }

        if (answer)
        {
            m_entryDelete.clear();
        }
    }
}

// empty folder is root
void Editor::acceptEntryDrop(const std::string& folder)
{
    if (!ImGui::BeginDragDropTarget())
    {
        return;
    }

    for (const char* type : {ASSET_DRAG_TYPE, FOLDER_DRAG_TYPE})
    {
        if (const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(type))
        {
            const std::string key = static_cast<const char*>(payload->Data);
            m_pendingMove = {key, folder, fs::path(key).filename().string()};
        }
    }

    ImGui::EndDragDropTarget();
}

void Editor::drawEntry(const project::Entry& entry, bool last)
{
    const bool opened = m_opened.count(entry.key) != 0;

    if (m_explorerTree.row(&entry, entry.name.c_str(), last, m_explorerSelection == entry.key, entry.directory, !opened))
    {
        m_explorerSelection = entry.key;
    }

    if (m_explorerTree.toggled())
    {
        toggleEntry(entry.key);
    }
    else if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
    {
        openEntry();
    }

    // unique id for menu and payload
    ImGui::PushID(entry.key.c_str());

    BulletRender::interface::contextMenu("entry", [&]() {
        m_explorerSelection = entry.key;
        drawEntryMenu();
    });

    if (ImGui::BeginDragDropSource())
    {
        ImGui::SetDragDropPayload(entry.directory ? FOLDER_DRAG_TYPE : ASSET_DRAG_TYPE,
                                  entry.key.c_str(), entry.key.size() + 1);

        ImGui::TextUnformatted(entry.name.c_str());
        ImGui::EndDragDropSource();
    }

    if (entry.directory)
    {
        acceptEntryDrop(entry.key);
    }

    ImGui::PopID();

    if (!entry.directory || !opened || entry.children.empty())
    {
        return;
    }

    m_explorerTree.push(last);

    for (size_t i = 0; i < entry.children.size(); i++)
    {
        drawEntry(entry.children[i], i + 1 == entry.children.size());
    }

    m_explorerTree.pop();
}

} // namespace interface
} // namespace BulletEngine
