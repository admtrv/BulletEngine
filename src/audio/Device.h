/*
 * Device.h
 */

#pragma once

#include <memory>

// fwd
struct ma_engine;

namespace BulletEngine {
namespace audio {

// default system output
class Device {
public:
    Device();
    ~Device();

    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;

    bool open();
    void close();     // voices freed before
    bool isOpen() const { return m_engine != nullptr; }

private:
    friend class Voice;     // raw engine for sound

    std::unique_ptr<ma_engine> m_engine;
};

} // namespace audio
} // namespace BulletEngine
