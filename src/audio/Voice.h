/*
 * Voice.h
 */

#pragma once

#include "audio/Sound.h"

#include <memory>

namespace BulletEngine {
namespace audio {

class Device;

// playing sound, stops when freed
class Voice {
public:
    Voice(Device& device, std::shared_ptr<Sound> sound);
    ~Voice();

    Voice(Voice&& other) noexcept;
    Voice& operator=(Voice other) noexcept;

    const std::shared_ptr<Sound>& getSound() const { return m_sound; }

    void setVolume(float volume);
    void setPitch(float pitch);
    void setLooped(bool looped);
    void setPaused(bool paused);

    // seconds from start
    float getTime() const;
    void setTime(float time);

    bool isFinished() const;     // never while looped

private:
    struct State;

    std::shared_ptr<Sound> m_sound;     // read by audio thread
    std::unique_ptr<State> m_state;     // null if failed
};

} // namespace audio
} // namespace BulletEngine
