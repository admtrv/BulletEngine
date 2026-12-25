/*
 * CanvasSystem.h
 */

#pragma once

#include "ecs/Ecs.h"

// fwd
namespace BulletRender::render { class Canvas; }

namespace BulletEngine {
namespace ecs {
namespace systems {

class ScriptSystem;

class CanvasSystem {
public:
    explicit CanvasSystem(ScriptSystem& scripts);

    void draw(World& world, BulletRender::render::Canvas& canvas);

private:
    ScriptSystem& m_scripts;
};

} // namespace systems
} // namespace ecs
} // namespace BulletEngine
