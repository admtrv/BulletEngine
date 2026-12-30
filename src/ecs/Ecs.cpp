/*
 * Ecs.cpp
 */

#include "Ecs.h"

#include <algorithm>

namespace BulletEngine {
namespace ecs {

static auto findComponent(const std::vector<std::unique_ptr<Component>>& components, std::type_index type)
{
    return std::find_if(components.begin(), components.end(),
        [type](const std::unique_ptr<Component>& component) { return std::type_index(typeid(*component)) == type; });
}

Entity World::create()
{
    Entity entity = m_nextId++;
    m_entities.push_back(entity);
    return entity;
}

void World::create(Entity entity)
{
    m_entities.push_back(entity);
    m_nextId = std::max(m_nextId, entity + 1);
}

void World::destroy(Entity entity)
{
    const auto it = std::find(m_entities.begin(), m_entities.end(), entity);

    if (it == m_entities.end())
    {
        return;
    }

    m_entities.erase(it);

    // components live until flush
    m_destroyed.push_back(entity);
}

void World::clear()
{
    m_destroyed.insert(m_destroyed.end(), m_entities.begin(), m_entities.end());
    m_entities.clear();
}

void World::flush()
{
    // listener may destroy more
    for (size_t i = 0; i < m_destroyed.size(); i++)
    {
        const Entity entity = m_destroyed[i];

        for (const Listener& listener : m_listeners)
        {
            listener(entity);
        }

        m_components.erase(entity);
    }

    m_destroyed.clear();
}

const std::vector<std::unique_ptr<Component>>& World::getComponents(Entity entity) const
{
    static const std::vector<std::unique_ptr<Component>> empty;

    const auto it = m_components.find(entity);
    return it != m_components.end() ? it->second : empty;
}

Component& World::attach(Entity entity, std::unique_ptr<Component> component)
{
    auto& vec = m_components[entity];
    vec.push_back(std::move(component));
    return *vec.back();
}

void World::detach(Entity entity, std::type_index type)
{
    const auto it = m_components.find(entity);

    if (it == m_components.end())
    {
        return;
    }

    auto& components = it->second;
    const auto found = findComponent(components, type);

    if (found == components.end())
    {
        return;
    }

    for (const DetachListener& listener : m_detachListeners)
    {
        listener(entity, **found);
    }

    components.erase(found);
}

bool World::has(Entity entity, std::type_index type) const
{
    const auto it = m_components.find(entity);

    if (it == m_components.end())
    {
        return false;
    }

    return findComponent(it->second, type) != it->second.end();
}

bool World::isAlive(Entity entity) const
{
    return std::find(m_entities.begin(), m_entities.end(), entity) != m_entities.end();
}

} // namespace ecs
} // namespace BulletEngine
