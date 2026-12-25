/*
 * SceneApi.cpp
 */

#include "Api.h"

#include "scene/SceneController.h"

#include <string>

namespace BulletEngine {
namespace script {

void installScene(sol::environment& environment, scene::SceneController& scenes)
{
    sol::table table = environment.create_named("scene");

    table["load"] = [&scenes](const std::string& key) {
        scenes.request(key);
    };

    table["current"] = [&scenes]() {
        return scenes.getKey();
    };
}

} // namespace script
} // namespace BulletEngine
