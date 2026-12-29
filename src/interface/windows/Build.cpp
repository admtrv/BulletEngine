/*
 * Build.cpp
 */

#include "interface/Editor.h"

#include "build/Builder.h"
#include "interface/elements/Widgets.h"
#include "project/Project.h"

#include "imgui.h"

namespace BulletEngine {
namespace interface {

constexpr project::Configuration CONFIGURATIONS[] = {project::Configuration::Release, project::Configuration::Debug};

void Editor::drawBuild()
{
    if (!m_buildOpen || !BulletRender::interface::beginForm("Build Project", &m_buildOpen))
    {
        return;
    }

    build::Target target = build::findTarget(m_settings.platform);

    if (BulletRender::interface::comboField("Platform", target, build::TARGETS))
    {
        m_settings.platform = target.name;
        applySettings();
    }

    if (BulletRender::interface::comboField("Configuration", m_settings.configuration, CONFIGURATIONS))
    {
        applySettings();
    }

    if (BulletRender::interface::actionButton("Build"))
    {
        m_buildOpen = false;
        ImGui::CloseCurrentPopup();

        openPanel(m_showConsole, CONSOLE_PANEL);
        build::exportGame(project::Project::instance(), target);
    }

    ImGui::EndPopup();
}

} // namespace interface
} // namespace BulletEngine
