/*
 * BaseApi.cpp
 */

#include "Api.h"

#include "files/FileSystem.h"

#include <algorithm>
#include <iostream>
#include <optional>
#include <string>

namespace BulletEngine {
namespace script {

// modules by project key, package has no disk paths
static void bindModules(sol::state& lua)
{
    lua["package"]["searchers"] = lua.create_table_with(1, [&lua](const std::string& name) -> sol::object {
        std::string key = name;
        std::replace(key.begin(), key.end(), '.', '/');

        for (const char* suffix : {".lua", "/init.lua"})
        {
            if (const std::optional<std::string> source = files::FileSystem::instance().readText(key + suffix))
            {
                return lua.load(*source, "@" + key + suffix);     // @ marks file name
            }
        }

        return sol::make_object(lua, "\n\tno module " + key);
    });
}

static void print(sol::variadic_args args)
{
    std::string line;

    for (int i = args.stack_index(); i <= args.top(); i++)
    {
        line += i == args.stack_index() ? "" : "\t";
        line += luaL_tolstring(args.lua_state(), i, nullptr);

        lua_pop(args.lua_state(), 1);
    }

    std::cout << line << '\n';
}

void bindBase(sol::state& lua)
{
    lua.open_libraries(sol::lib::base, sol::lib::math, sol::lib::string, sol::lib::table, sol::lib::package);
    lua["print"] = &print;

    bindModules(lua);
}

} // namespace script
} // namespace BulletEngine
