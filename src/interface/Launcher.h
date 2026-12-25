/*
 * Launcher.h
 */

#pragma once

#include "project/Settings.h"

#include "interface/elements/Widgets.h"

#include <string>

namespace BulletEngine {
namespace interface {

class Launcher {
public:
    void draw();

private:
    void drawBar();
    void drawRecent();
    void drawCard(const std::string& path);
    void drawCreate();

    bool open(const std::string& path);

    BulletRender::interface::BrowserState m_browser{.title = "Open Project"};
    bool m_creating = false;

    char m_name[128] = "NewGame";
    project::Mode m_mode = project::Mode::Mode3D;
    BulletRender::interface::AssetFieldState m_folderSlot{.browser = {.title = "Choose Folder"}};

    std::string m_pendingDelete;     // applied after list walk
    std::string m_error;
};

} // namespace interface
} // namespace BulletEngine
