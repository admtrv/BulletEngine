/*
 * SceneApi.cpp
 */

#include "Api.h"

#include "scene/SceneController.h"

#include <string>

namespace BulletEngine {
namespace script {

void bindScene(sol::state& lua, scene::SceneController& scenes)
{
    sol::table table = lua.create_named_table("scene");

    table["load"] = [&scenes](const std::string& key) {
        scenes.request(key);
    };

    table["current"] = [&scenes]() {
        return scenes.getKey();
    };
}

} // namespace script
} // namespace BulletEngine
