/*
 * TimeApi.cpp
 */

#include "Api.h"

#include "app/Clock.h"

namespace BulletEngine {
namespace script {

void bindTime(sol::state& lua, app::Clock& clock)
{
    sol::table table = lua.create_named_table("time");

    table["now"] = [&clock]() {
        return clock.getNow();
    };

    table["real"] = [&clock]() {
        return clock.getReal();
    };

    table["getScale"] = [&clock]() {
        return clock.getScale();
    };

    table["setScale"] = [&clock](float scale) {
        clock.setScale(scale);
    };
}

} // namespace script
} // namespace BulletEngine
