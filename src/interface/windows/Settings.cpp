/*
 * Settings.cpp
 */

#include "interface/Editor.h"

#include "interface/elements/Widgets.h"
#include "project/Icon.h"
#include "project/Project.h"

#include "imgui.h"

#include <string>
#include <utility>

namespace BulletEngine {
namespace interface {

void Editor::applySettings()
{
    project::Project& project = project::Project::instance();

    project.setSettings(m_settings);

    m_settings = project.getSettings();
    m_settingsEdited = false;
}

void Editor::drawSettings()
{
    if (!m_settingsOpen)
    {
        return;
    }

    if (BulletRender::interface::beginForm("Project Settings", &m_settingsOpen))
    {
        if (ImGui::CollapsingHeader("App", ImGuiTreeNodeFlags_DefaultOpen))
        {
            m_settingsEdited |= BulletRender::interface::textField("Name", m_settings.name);

            const std::string icon = m_settings.icon;

            if (drawAsset("Icon", m_settings.icon, m_iconSlot))
            {
                if (!m_settings.icon.empty() && project::readIcon(m_settings.icon).empty())
                {
                    m_iconSlot.error = "failed to load " + std::exchange(m_settings.icon, icon);
                }

                m_settingsEdited = true;
            }

            m_settingsEdited |= BulletRender::interface::textField("Version", m_settings.version);
            m_settingsEdited |= BulletRender::interface::textField("Identifier", m_settings.identifier);
            m_settingsEdited |= BulletRender::interface::textField("Author", m_settings.author);
        }

        if (ImGui::CollapsingHeader("Run", ImGuiTreeNodeFlags_DefaultOpen))
        {
            m_settingsEdited |= drawAsset("Main Scene", m_settings.mainScene, m_mainSceneSlot);
        }

        if (ImGui::CollapsingHeader("Window", ImGuiTreeNodeFlags_DefaultOpen))
        {
            m_settingsEdited |= BulletRender::interface::comboField("Resolution", m_settings.resolution, project::RESOLUTIONS);
            m_settingsEdited |= BulletRender::interface::checkboxField("Fullscreen", m_settings.fullscreen);
        }

        ImGui::EndPopup();
    }

    // once field is left
    if (m_settingsEdited && (!m_settingsOpen || !ImGui::IsAnyItemActive()))
    {
        applySettings();
    }
}

} // namespace interface
} // namespace BulletEngine
