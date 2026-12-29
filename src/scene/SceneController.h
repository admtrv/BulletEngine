/*
 * SceneController.h
 */

#pragma once

#include "ecs/Ecs.h"
#include "scene/Archive.h"

#include <string>

namespace BulletEngine {
namespace scene {

class SceneController {
public:
    explicit SceneController(ecs::World& world) : m_world(world) {}

    const std::string& getKey() const { return m_key; }
    void setKey(std::string key) { m_key = std::move(key); }
    bool isPending() const { return !m_pending.empty(); }

    void request(std::string key) { m_pending = std::move(key); }
    bool apply();     // call between frames

    void restore(const Node& state, std::string key);     // same entities back

    void clear();

private:
    ecs::World& m_world;
    std::string m_key;
    std::string m_pending;
};

} // namespace scene
} // namespace BulletEngine
