/*
 * main_runtime.cpp
 */

// BulletRender
#include "app/Loop.h"
#include "app/Window.h"
#include "render/Renderer.h"

// BulletEngine
#include "app/Runtime.h"
#include "files/FileSystem.h"
#include "project/Icon.h"
#include "project/Project.h"

#include <iostream>
#include <string>

using namespace BulletEngine;

namespace br = BulletRender;

int main(int argc, char** argv)
{
    const std::string root = argc > 1 ? argv[1] : files::getResourceFolder();

    project::Project& project = project::Project::instance();

    // unpacked project, for testing
    if (!project.openPackage(root + "/" + project::PACKAGE_FILE) && !project.open(root))
    {
        std::cerr << "no game at " << root << '\n';
        return -1;
    }

    const project::Settings& settings = project.getSettings();

    br::app::WindowConfig windowCfg{settings.resolution.width, settings.resolution.height, settings.name, true, true, true, settings.fullscreen};
    windowCfg.highDpi = false;     // pixels as in settings

    if (!br::app::Window::init(windowCfg))
    {
        return -1;
    }

    br::app::Window::setIcon(project::loadIcon(settings.icon));

    // scope, gl objects die before context
    {
        br::render::Renderer::init();

        app::Runtime runtime;

        runtime.getScenes().request(settings.mainScene);
        runtime.setPlaying(true);

        br::app::Loop loop(runtime.getScene());
        loop.setAfterFrame([&runtime]() { runtime.endFrame(); });

        loop.run([&runtime](float dt) {
            app::View view;
            br::app::Window::getSize(view.size.x, view.size.y);

            runtime.setView(view);
            runtime.getScenes().apply();
            runtime.getApplication().tick(dt);

            if (runtime.getApplication().isQuitting())
            {
                br::app::Window::setShouldClose(true);
            }
        });
    }

    br::render::Renderer::shutdown();
    br::app::Window::shutdown();

    return 0;
}
