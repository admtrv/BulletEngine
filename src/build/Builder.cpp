/*
 * Builder.cpp
 */

#include "Builder.h"

#include "files/FileSystem.h"
#include "files/Package.h"

#include <chrono>
#include <exception>
#include <filesystem>
#include <format>
#include <iostream>
#include <stdexcept>

namespace BulletEngine {
namespace build {

namespace fs = std::filesystem;

constexpr const char* TEMPLATE_FOLDER = "templates";
constexpr const char* TEMPLATE_RUNTIME = "BulletEngineRuntime";

const Target& findTarget(const std::string& name)
{
    for (const Target& target : TARGETS)
    {
        if (name == target.name)
        {
            return target;
        }
    }

    return TARGETS[0];
}

static void copyTemplate(const fs::path& source, const fs::path& output, const std::string& name)
{
    if (!fs::exists(source / TEMPLATE_RUNTIME))
    {
        throw std::runtime_error("no template at " + source.string() + ", build BulletEngineTemplates");
    }

    fs::create_directories(output);
    fs::copy_file(source / TEMPLATE_RUNTIME, output / name, fs::copy_options::overwrite_existing);
}

static void pack(const project::Project& project, const fs::path& output)
{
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

    std::cout << std::format("{} · {} · {}\n\n", settings.name, target.name, configuration);

    try
    {
        std::cout << "[1/2] Runtime     ";
        copyTemplate(source, output, settings.name);

        std::cout << "OK\n[2/2] Package     ";
        pack(project, output);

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
