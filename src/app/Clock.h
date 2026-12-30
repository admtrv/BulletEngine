/*
 * Clock.h
 */

#pragma once

#include <algorithm>

namespace BulletEngine {
namespace app {

class Clock {
public:
    float advance(float deltaTime)
    {
        const float scaled = deltaTime * m_scale;
        m_now += scaled;
        m_real += deltaTime;

        return scaled;
    }

    void reset() { *this = {}; }

    // seconds
    double getNow() const { return m_now; }
    double getReal() const { return m_real; }   // ignores scale

    float getScale() const { return m_scale; }
    void setScale(float scale) { m_scale = std::max(0.0f, scale); }

private:
    double m_now = 0.0;
    double m_real = 0.0;
    float m_scale = 1.0f;
};

} // namespace app
} // namespace BulletEngine
