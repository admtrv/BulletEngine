/*
 * GameApi.cpp
 */

#include "Api.h"

#include "app/Application.h"
#include "files/FileSystem.h"
#include "project/Project.h"
#include "scene/Archive.h"
#include "script/Values.h"
#include "Version.h"

#include "utils/File.h"

#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace BulletEngine {
namespace script {

constexpr const char* KEPT_VALUES = "BulletEngine.values";     // in lua registry

constexpr const char* VERSION_NODE = "version";
constexpr const char* VALUES_NODE = "values";

static std::string pathOf(const std::string& slot, sol::this_state state)
{
    if (!files::isFileName(slot))
    {
        raise(state, "slot expects plain name, got '" + slot + "'");
    }

    return project::Project::instance().getSavePath(slot);
}

static bool save(const std::string& slot, sol::this_state state)
{
    const std::string path = pathOf(slot, state);
    const std::string fresh = path + ".new";

    scene::Node root;
    root.add(VERSION_NODE).setValue(VERSION);
    writeValue(root.add(VALUES_NODE), sol::state_view(state).registry()[KEPT_VALUES], state);

    // old save survives crash
    const bool written = scene::write(root, fresh);
    std::error_code error;

    if (written)
    {
        std::filesystem::rename(fresh, path, error);
    }

    if (!written || error)
    {
        std::cerr << "save failed: " << path << '\n';
        return false;
    }

    return true;
}

static sol::table readSave(const std::string& text, sol::state_view lua)
{
    scene::Node root;
    const bool parsed = scene::fromString(root, text);
    const scene::Node* values = root.find(VALUES_NODE);

    if (!parsed || !values)
    {
        throw std::runtime_error("no values");
    }

    return readTable(*values, lua);
}

static bool load(const std::string& slot, sol::this_state state)
{
    const std::string path = pathOf(slot, state);
    const std::optional<std::vector<unsigned char>> bytes = BulletRender::utils::readFile(path);

    if (!bytes)
    {
        return false;
    }

    try
    {
        sol::state_view lua(state);
        lua.registry()[KEPT_VALUES] = readSave({bytes->begin(), bytes->end()}, lua);
    }
    catch (const std::exception& error)
    {
        std::cerr << "save is broken: " << path << " (" << error.what() << ")\n";
        return false;
    }

    return true;
}

void bindGame(sol::state& lua, app::Application& application)
{
    lua.registry()[KEPT_VALUES] = lua.create_table();

    sol::table table = lua.create_named_table("game");

    table["pause"] = [&application]() {
        application.getClock().setPaused(true);
    };

    table["resume"] = [&application]() {
        application.getClock().setPaused(false);
    };

    table["isPaused"] = [&application]() {
        return application.getClock().isPaused();
    };

    table["quit"] = [&application]() {
        application.quit();
    };

    table["set"] = [](const std::string& name, const sol::object& value, sol::this_state state) {
        // refuse now, not on save
        if (value.valid())
        {
            scene::Node checked;
            writeValue(checked, value, state);
        }

        sol::state_view(state).registry()[KEPT_VALUES][name] = value;
    };

    table["get"] = [](const std::string& name, sol::this_state state) -> sol::object {
        return sol::state_view(state).registry()[KEPT_VALUES][name];
    };

    table["save"] = &save;
    table["load"] = &load;
}

} // namespace script
} // namespace BulletEngine
