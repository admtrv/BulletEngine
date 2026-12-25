/*
 * Explorer.cpp
 */

#include "interface/Editor.h"

#include "project/Project.h"

#include "interface/elements/Widgets.h"
#include "imgui.h"

namespace BulletEngine {
namespace interface {

void Editor::drawExplorer()
{
    if (!m_showExplorer)
    {
        return;
    }

    ImGui::Begin(EXPLORER_PANEL, &m_showExplorer);

    const project::Entry& root = project::Project::instance().getTree();

    m_explorerTree.reset();
    m_explorerTree.setRootless(true);

    acceptEntryDrop({});

    for (size_t i = 0; i < root.children.size(); i++)
    {
        drawEntry(root.children[i], i + 1 == root.children.size());
    }

    applyEntryCommands();

    ImGui::End();
}

// after tree walk, both rebuild it
void Editor::applyEntryCommands()
{
    project::Project& project = project::Project::instance();

    if (!m_pendingMove.first.empty())
    {
        project.move(m_pendingMove.first, m_pendingMove.second);
        m_pendingMove = {};
    }

    if (!m_pendingDelete.empty())
    {
        if (m_pendingDelete == m_scenes.getKey())
        {
            m_scenes.setKey({});
        }

        project.remove(m_pendingDelete);
        m_pendingDelete.clear();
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
            m_pendingMove = {static_cast<const char*>(payload->Data), folder};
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
        if (opened)
        {
            m_opened.erase(entry.key);
        }
        else
        {
            m_opened.insert(entry.key);
        }
    }

    // unique id for menu and payload
    ImGui::PushID(entry.key.c_str());

    BulletRender::interface::contextMenu("entry", [&]() {
        if (ImGui::MenuItem("Delete"))
        {
            m_pendingDelete = entry.key;
        }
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
