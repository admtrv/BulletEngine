/*
 * Sol.h
 */

#pragma once

#include <sol/sol.hpp>

#include <string>
#include <utility>

namespace sol {

// constraint wins over library version
template<typename R, typename... Args>
    requires true
struct argument_handler<types<R, Args...>> {
    int operator()(lua_State* state, int index, type expected, type actual, string_view) const
    {
        const std::string* const keys[] = {&usertype_traits<meta::unqualified_t<Args>>::metatable()..., nullptr};

        // number refused as number is fraction
        const bool fraction = expected == type::number && actual == type::number;
        const char* name = fraction ? "integer" : lua_typename(state, static_cast<int>(expected));

        const int top = lua_gettop(state);
        const bool known = index >= 1 && index <= static_cast<int>(sizeof...(Args));

        if (expected == type::userdata && known && luaL_getmetatable(state, keys[index - 1]->c_str()) == LUA_TTABLE)
        {
            lua_getfield(state, -1, "__name");
            name = lua_tostring(state, -1);     // metatable keeps it alive
        }

        lua_settop(state, top);
        return luaL_typeerror(state, index, name);
    }
};

// sol lets nil through
template<typename Handler>
bool sol_lua_check(types<main_protected_function>, lua_State* state, int index, Handler&& handler, stack::record& tracking)
{
    if (lua_isnoneornil(state, index))
    {
        handler(state, index, type::function, type_of(state, index), "");
        return false;
    }

    return stack::unqualified_checker<main_protected_function, type::function>::check(state, index, std::forward<Handler>(handler), tracking);
}

} // namespace sol

namespace BulletEngine {
namespace script {

[[noreturn]] inline void raise(lua_State* state, const std::string& message)
{
    luaL_where(state, 1);   // file and line

    throw sol::error(sol::detail::direct_error, sol::stack::pop<std::string>(state) + message);
}

// errors show lua name
template<class T, class... Args>
sol::usertype<T> bindType(sol::state& lua, const char* name, Args&&... args)
{
    sol::usertype<T> type = lua.new_usertype<T>(name, std::forward<Args>(args)...);
    lua.registry()[sol::usertype_traits<T>::metatable()]["__name"] = name;

    return type;
}

} // namespace script
} // namespace BulletEngine
