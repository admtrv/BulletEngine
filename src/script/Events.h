/*
 * Events.h
 */

#pragma once

#include "ecs/Ecs.h"

#include <sol/sol.hpp>

#include <string>
#include <unordered_map>
#include <vector>

namespace BulletEngine {
namespace script {

// named events between scripts
class EventBus {
public:
    void listen(const std::string& name, ecs::Entity owner, sol::protected_function handler);  // until owner dies

    void emit(const std::string& name, sol::variadic_args args);     // synchronous, subscription order

    void forget(ecs::Entity owner);
    void clear();

private:
    struct Listener {
        ecs::Entity owner;
        sol::protected_function handler;
    };

    void drop(const std::string& name, size_t index);

    int m_depth = 0;     // recursion guard

    std::unordered_map<std::string, std::vector<Listener>> m_listeners;
};

} // namespace script
} // namespace BulletEngine
