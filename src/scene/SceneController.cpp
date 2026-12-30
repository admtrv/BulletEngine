/*
 * SceneController.cpp
 */

#include "SceneController.h"

#include "assets/Registry.h"
#include "scene/Serializer.h"

#include <iostream>
#include <utility>

namespace BulletEngine {
namespace scene {

bool SceneController::apply()
{
    if (m_pending.empty())
    {
        return false;
    }

    const std::string key = std::exchange(m_pending, {});

    // hold shared assets until next scene loaded
    const assets::Registry::Retained held = assets::Registry::instance().retainAll();

    clear();

    // no key, save would overwrite broken file
    if (!load(m_world, key))
    {
        std::cerr << "scene load failed: " << key << '\n';
        return false;
    }

    m_key = key;
    return true;
}

void SceneController::restore(const Node& state, std::string key)
{
    // hold assets, cache survives world swap
    const assets::Registry::Retained held = assets::Registry::instance().retainAll();

    clear();
    scene::restore(m_world, state);

    m_key = std::move(key);
}

void SceneController::clear()
{
    // onDestroy may spawn
    do
    {
        m_world.clear();
        m_world.flush();
    }
    while (!m_world.getEntities().empty());

    m_key.clear();
    m_pending.clear();
}

} // namespace scene
} // namespace BulletEngine
