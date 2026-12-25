/*
 * Events.cpp
 */

#include "Events.h"

#include <algorithm>
#include <iostream>

namespace BulletEngine {
namespace script {

constexpr int MAX_DEPTH = 16;     // recursion limit

void EventBus::listen(const std::string& name, ecs::Entity owner, sol::protected_function handler)
{
    if (!handler.valid())
    {
        return;
    }

    m_listeners[name].push_back({owner, std::move(handler)});
}

void EventBus::drop(const std::string& name, size_t index)
{
    const auto listeners = m_listeners.find(name);

    if (listeners != m_listeners.end() && index < listeners->second.size())
    {
        listeners->second[index].handler = sol::protected_function();
    }
}

void EventBus::emit(const std::string& name, sol::variadic_args args)
{
    if (!m_listeners.count(name))
    {
        return;
    }

    if (m_depth >= MAX_DEPTH)
    {
        std::cerr << "event recursion limit reached on " << name << ", dropped\n";
        return;
    }

    m_depth++;

    // handler may subscribe, map may move
    for (size_t i = 0; ; i++)
    {
        const auto listeners = m_listeners.find(name);

        if (listeners == m_listeners.end() || i >= listeners->second.size())
        {
            break;
        }

        // copy, handler may change list
        const sol::protected_function handler = listeners->second[i].handler;

        if (!handler.valid())
        {
            continue;
        }

        const sol::protected_function_result result = handler(args);

        if (!result.valid())
        {
            std::cerr << "event handler failed on " << name
                      << ": " << result.get<sol::error>().what() << '\n';

            // drop, else error on every emit
            drop(name, i);
        }
    }

    m_depth--;

    // compact at outermost emit only
    if (m_depth == 0)
    {
        if (const auto listeners = m_listeners.find(name); listeners != m_listeners.end())
        {
            std::erase_if(listeners->second, [](const Listener& listener) { return !listener.handler.valid(); });
        }
    }
}

void EventBus::forget(ecs::Entity owner)
{
    for (auto& [name, listeners] : m_listeners)
    {
        // mark only, emit may walk list
        if (m_depth > 0)
        {
            for (Listener& listener : listeners)
            {
                if (listener.owner == owner)
                {
                    listener.handler = sol::protected_function();
                }
            }

            continue;
        }

        std::erase_if(listeners, [owner](const Listener& listener) { return listener.owner == owner; });
    }
}

void EventBus::clear()
{
    m_listeners.clear();
    m_depth = 0;
}

} // namespace script
} // namespace BulletEngine
