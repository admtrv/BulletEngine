/*
 * AudioApi.cpp
 */

#include "Api.h"

#include "ecs/systems/AudioSystem.h"

#include <string>

namespace BulletEngine {
namespace script {

void bindAudio(sol::state& lua, ecs::systems::AudioSystem& audio)
{
    sol::table table = lua.create_named_table("audio");

    table["play"] = [&audio](const std::string& key, sol::optional<float> volume, sol::optional<float> pitch) {
        audio.play(key, volume.value_or(1.0f), pitch.value_or(1.0f));
    };
}

} // namespace script
} // namespace BulletEngine
