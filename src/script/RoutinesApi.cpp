/*
 * RoutinesApi.cpp
 */

#include "Api.h"

#include "script/Routines.h"

namespace BulletEngine {
namespace script {

static int wait(lua_State* state)
{
    if (!lua_isyieldable(state))
    {
        return luaL_error(state, "wait works only inside routine");
    }

    // zero lasts till next frame
    lua_pushnumber(state, luaL_optnumber(state, 1, 0.0));
    return lua_yield(state, 1);
}

void bindRoutines(sol::state& lua)
{
    lua["wait"] = &wait;
}

void installRoutines(sol::environment& environment, Routines& routines, ecs::Entity entity)
{
    environment["start"] = [&routines, entity](const sol::main_protected_function& body) {
        routines.start(entity, body);
    };
}

} // namespace script
} // namespace BulletEngine
