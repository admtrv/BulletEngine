/*
 * Routines.cpp
 */

#include "Routines.h"

#include "app/Clock.h"

#include <iostream>
#include <utility>

namespace BulletEngine {
namespace script {

void Routines::start(ecs::Entity owner, const sol::main_protected_function& body)
{
    const sol::thread thread = sol::thread::create(body.lua_state());

    // resume takes function from stack
    body.push(thread.thread_state());
    m_routines.push_back({owner, thread, m_clock.getNow()});
}

void Routines::update(const ecs::World& world)
{
    // routine may start another
    for (Routine& routine : std::exchange(m_routines, {}))
    {
        if (!world.isAlive(routine.owner))
        {
            continue;
        }

        if (m_clock.getNow() < routine.wakeTime || resume(routine))
        {
            m_routines.push_back(std::move(routine));
        }
    }
}

bool Routines::resume(Routine& routine) const
{
    lua_State* state = routine.thread.thread_state();

    int count = 0;
    const int status = lua_resume(state, nullptr, 0, &count);

    if (status == LUA_YIELD)
    {
        routine.wakeTime = m_clock.getNow() + lua_tonumber(state, -1);
        lua_pop(state, count);

        return true;
    }

    if (status != LUA_OK)
    {
        luaL_traceback(state, state, luaL_tolstring(state, -1, nullptr), 0);
        std::cerr << "script error in routine: " << lua_tostring(state, -1) << '\n';
    }

    return false;
}

void Routines::forget(ecs::Entity owner)
{
    std::erase_if(m_routines, [owner](const Routine& routine) { return routine.owner == owner; });
}

void Routines::clear()
{
    m_routines.clear();
}

} // namespace script
} // namespace BulletEngine
