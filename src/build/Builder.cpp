/*
 * Builder.cpp
 */

#include "Builder.h"

#include "build/Bundle.h"
#include "files/FileSystem.h"
#include "files/Package.h"

#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <format>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace BulletEngine {
namespace build {

namespace fs = std::filesystem;

constexpr const char* TEMPLATE_FOLDER = "templates";
constexpr const char* TEMPLATE_RUNTIME = "BulletEngineRuntime";

static const Target& hostTarget()
{
    const auto found = std::ranges::find(TARGETS, std::string_view(HOST_PLATFORM), &Target::id);

    return found != std::end(TARGETS) ? *found : TARGETS[0];
}

const Target& findTarget(const std::string& name)
{
    for (const Target& target : TARGETS)
    {
        if (name == target.name)
        {
            return target;
        }
    }

    return hostTarget();
}

static void copyTemplate(const fs::path& source, const fs::path& output, const std::string& name)
{
    if (!fs::exists(source / TEMPLATE_RUNTIME))
    {
        throw std::runtime_error("no template at " + source.string() + ", build BulletEngineTemplates");
    }

    fs::create_directories(output);

    // no overwrite, macos kills signed binary changed in place
    fs::remove(output / name);
    fs::copy_file(source / TEMPLATE_RUNTIME, output / name);
}

static void pack(const project::Project& project, const fs::path& output)
{
    fs::create_directories(output);

    files::Package::Content content;

    for (const std::string& key : project.getKeys(""))
    {
        // project file may carry any name, game looks for one
        content.emplace_back(key == project.getProjectKey() ? project::PROJECT_FILE : key, project.getPath(key));
    }

    files::Package::write((output / project::PACKAGE_FILE).string(), content);
}

bool exportGame(const project::Project& project, const Target& target)
{
    const auto started = std::chrono::steady_clock::now();

    const project::Settings& settings = project.getSettings();
    const std::string configuration = project::toString(settings.configuration);

    const fs::path source = fs::path(files::getExecutableFolder()) / TEMPLATE_FOLDER / target.id / configuration;
    const fs::path output = fs::path(project.getRoot()) / project::BUILD_FOLDER / target.id / configuration;

    std::string name = settings.name;
    std::ranges::replace(name, '/', '-');

    const Bundle bundle(output, name);
    const int steps = target.bundle ? 3 : 2;

    std::cout << std::format("{} · {} · {}\n\n", settings.name, target.name, configuration);

    try
    {
        std::cout << std::format("[1/{}] Runtime     ", steps);

        copyTemplate(source, target.bundle ? bundle.getBinaries() : output, name);

        std::cout << std::format("OK\n[2/{}] Package     ", steps);
        pack(project, target.bundle ? bundle.getResources() : output);

        if (target.bundle)
        {
            std::cout << std::format("OK\n[3/{}] Bundle      ", steps);
            bundle.writeInfo();

            // codesign is macos only
            if (hostTarget().bundle)
            {
                bundle.sign();
            }
            else
            {
                std::cout << "not signed, ";
            }
        }

        std::cout << "OK\n";
    }
    catch (const std::exception& error)
    {
        std::cout << "FAILED\n" << std::flush;
        std::cerr << error.what() << '\n';

        return false;
    }

    const std::chrono::duration<float> spent = std::chrono::steady_clock::now() - started;

    std::cout << std::format("\nSuccess · {:.1f}s\nOutput: {}\n", spent.count(), output.string());
    return true;
}

} // namespace build
} // namespace BulletEngine
