/*
 * InputApi.cpp
 */

#include "Api.h"

#include "app/View.h"

#include "utils/Input.h"

#include <iostream>
#include <string>
#include <unordered_set>

namespace BulletEngine {
namespace script {

// warns once per name
static std::optional<BulletRender::utils::InputKey> findKey(const std::string& name)
{
    const std::optional<BulletRender::utils::InputKey> key = BulletRender::utils::toKey(name);

    if (!key)
    {
        static std::unordered_set<std::string> reported;

        if (reported.insert(name).second)
        {
            std::cerr << "script asked for unknown key: " << name << '\n';
        }
    }

    return key;
}

void bindInput(sol::state& lua, const app::View& view)
{
    sol::table input = lua.create_named_table("input");

    input["isKeyDown"] = [](const std::string& name) {
        const std::optional<BulletRender::utils::InputKey> key = findKey(name);
        return key && BulletRender::utils::Input::isKeyDown(*key);
    };

    input["isKeyPressed"] = [](const std::string& name) {
        const std::optional<BulletRender::utils::InputKey> key = findKey(name);
        return key && BulletRender::utils::Input::isKeyPressed(*key);
    };

    // same pixels as canvas
    input["mousePosition"] = [&view]() {
        double x, y;
        BulletRender::utils::Input::getCursorPos(x, y);

        return std::make_tuple(x - view.origin.x, y - view.origin.y);
    };

    input["mouseDelta"] = []() {
        double x, y;
        BulletRender::utils::Input::getCursorDelta(x, y);

        return std::make_tuple(x, y);
    };

    input["mouseScroll"] = []() {
        return BulletRender::utils::Input::getScrollDelta();
    };
}

} // namespace script
} // namespace BulletEngine
