/*
 * AudioSystem.h
 */

#pragma once

#include "assets/Handle.h"
#include "audio/Device.h"
#include "audio/Sound.h"
#include "audio/Voice.h"
#include "ecs/Ecs.h"

#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace BulletEngine {
namespace ecs {
namespace systems {

class AudioSystem {
public:
    // world
    void watch(World& world);     // voice stops with entity or component

    // play
    void start();
    void stop();

    void update(World& world, bool paused);

    void play(const std::string& key, float volume, float pitch);     // heard on pause too

private:
    struct Shot {
        assets::Handle<audio::Sound> sound;
        float volume = 1.0f;
        float pitch = 1.0f;
        std::optional<audio::Voice> voice;     // empty until loaded
    };

    struct Source {
        audio::Voice voice;
        float published = 0.0f;     // time last put into component
    };

    bool updateShot(Shot& shot);     // false once done
    void updateSource(World& world, Entity entity, bool paused);

    audio::Device m_device;     // outlives voices

    std::unordered_map<Entity, Source> m_sources;
    std::vector<Shot> m_shots;
    std::unordered_map<std::string, assets::Handle<audio::Sound>> m_sounds;     // keeps shots in cache
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
