/*
 * InputApi.cpp
 */

#include "Api.h"

#include "app/Application.h"
#include "app/View.h"

#include "utils/Input.h"

#include <optional>
#include <string>
#include <tuple>

namespace BulletEngine {
namespace script {

static std::optional<BulletRender::utils::InputKey> findKey(const std::string& name)
{
    const std::optional<BulletRender::utils::InputKey> key = BulletRender::utils::toKey(name);

    if (!key)
    {
        warnOnce("script asked for unknown key: " + name);
    }

    return key;
}

void bindInput(sol::state& lua, app::Application& application, const app::View& view)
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

    input["isCursorLocked"] = [&application]() {
        return application.isCursorLocked();
    };

    input["setCursorLocked"] = [&application](bool locked) {
        application.setCursorLocked(locked);
    };
}

} // namespace script
} // namespace BulletEngine
