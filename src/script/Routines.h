/*
 * Routines.h
 */

#pragma once

#include "Sol.h"

#include "ecs/Ecs.h"

#include <vector>

namespace BulletEngine {

// fwd
namespace app { class Clock; }

namespace script {

// functions paused by wait
class Routines {
public:
    explicit Routines(const app::Clock& clock) : m_clock(clock) {}

    void start(ecs::Entity owner, const sol::main_protected_function& body);     // first run in update

    void update(const ecs::World& world);

    void forget(ecs::Entity owner);
    void clear();

private:
    struct Routine {
        ecs::Entity owner;
        sol::thread thread;
        double wakeTime;
    };

    bool resume(Routine& routine) const;     // false once finished

    const app::Clock& m_clock;
    std::vector<Routine> m_routines;
};

} // namespace script
} // namespace BulletEngine
