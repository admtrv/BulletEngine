/*
 * Application.h
 */

#pragma once

#include "app/Clock.h"
#include "app/Phases.h"
#include "app/Scheduler.h"

#include <cstdint>

namespace BulletEngine {

// fwd
namespace ecs { class World; }

namespace app {

class Application {
public:
    Application() = default;

    void tick(float deltaTime);
    void reset();     // before and after play

    // host stops after frame
    void quit() { m_quitting = true; }
    bool isQuitting() const { return m_quitting; }

    // fixed step
    float getFixedTimeStep() const { return m_fixedTimeStep; }
    void setFixedTimeStep(float timeStep);

    int getMaxFixedSteps() const { return m_maxFixedSteps; }
    void setMaxFixedSteps(int steps);

    float getAlpha() const;     // 0..1 towards next fixed step

    Clock& getClock() { return m_clock; }

    // cursor hidden and held by game
    bool isCursorLocked() const { return m_cursorLocked && !m_cursorFreed; }
    void setCursorLocked(bool locked) { updateCursor(locked, m_cursorFreed); }
    void setCursorFreed(bool freed) { updateCursor(m_cursorLocked, freed); }     // host over game

    // contents
    Scheduler& getScheduler() { return m_scheduler; }
    const Scheduler& getScheduler() const { return m_scheduler; }

    ecs::World* getWorld() const { return m_world; }
    void setWorld(ecs::World* world) { m_world = world; }   // not owned

    uint64_t getFrame() const { return m_frame; }

private:
    int consumeFixedSteps(float deltaTime);
    void updateCursor(bool locked, bool freed);
    FrameContext makeContext(float deltaTime, float realDeltaTime) const;

    Scheduler m_scheduler;
    ecs::World* m_world = nullptr;

    Clock m_clock;

    float m_fixedTimeStep = 1.0f / 60.0f;
    int m_maxFixedSteps = 8;
    float m_accumulator = 0.0f;

    uint64_t m_frame = 0;
    bool m_quitting = false;
    bool m_cursorLocked = false;
    bool m_cursorFreed = false;
};

} // namespace app
} // namespace BulletEngine
