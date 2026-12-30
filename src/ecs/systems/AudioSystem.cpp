/*
 * AudioSystem.cpp
 */

#include "AudioSystem.h"

#include "assets/Registry.h"
#include "ecs/Components.h"

#include <utility>

namespace BulletEngine {
namespace ecs {
namespace systems {

constexpr size_t MAX_SHOTS = 64;     // script may play every frame

void AudioSystem::watch(World& world)
{
    world.addListener([this](Entity entity) { m_sources.erase(entity); });

    world.addDetachListener([this](Entity entity, const Component& component) {
        if (dynamic_cast<const AudioComponent*>(&component))
        {
            m_sources.erase(entity);
        }
    });
}

void AudioSystem::start()
{
    m_device.open();
}

void AudioSystem::stop()
{
    m_sources.clear();
    m_shots.clear();
    m_sounds.clear();

    m_device.close();
}

void AudioSystem::update(World& world, bool paused)
{
    if (!m_device.isOpen())
    {
        return;
    }

    std::erase_if(m_shots, [this](Shot& shot) { return !updateShot(shot); });

    for (Entity entity : world.getEntities())
    {
        updateSource(world, entity, paused);
    }
}

void AudioSystem::play(const std::string& key, float volume, float pitch)
{
    if (!m_device.isOpen() || m_shots.size() >= MAX_SHOTS)
    {
        return;
    }

    auto& sound = m_sounds[key];
    sound = assets::Registry::instance().load<audio::Sound>(key);

    m_shots.push_back({sound, volume, pitch, std::nullopt});
}

bool AudioSystem::updateShot(Shot& shot)
{
    if (shot.voice)
    {
        return !shot.voice->isFinished();
    }

    if (shot.sound)
    {
        shot.voice.emplace(m_device, shot.sound.getShared());
        shot.voice->setVolume(shot.volume);
        shot.voice->setPitch(shot.pitch);
        shot.voice->setPaused(false);
    }

    return shot.sound.getState() == assets::State::Loading || shot.voice;
}

void AudioSystem::updateSource(World& world, Entity entity, bool paused)
{
    auto* component = world.get<AudioComponent>(entity);

    if (!component)
    {
        return;
    }

    const std::shared_ptr<audio::Sound> sound = component->getSound().getShared();

    if (!component->isPlaying() || !sound)
    {
        m_sources.erase(entity);
        return;
    }

    auto it = m_sources.find(entity);

    if (it == m_sources.end() || it->second.voice.getSound() != sound)
    {
        it = m_sources.insert_or_assign(entity, Source{audio::Voice(m_device, sound)}).first;
    }

    auto& [voice, published] = it->second;

    if (voice.isFinished())
    {
        component->setPlaying(false);
        component->setTime(0.0f);
        m_sources.erase(it);
        return;
    }

    // moved by script
    if (component->getTime() != published)
    {
        voice.setTime(component->getTime());
    }

    voice.setVolume(component->getVolume());
    voice.setPitch(component->getPitch());
    voice.setLooped(component->isLooped());
    voice.setPaused(paused);

    published = voice.getTime();
    component->setTime(published);
}

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
