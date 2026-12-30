/*
 * Device.cpp
 */

#include "Device.h"

#include <miniaudio.h>

#include <iostream>

namespace BulletEngine {
namespace audio {

Device::Device() = default;

Device::~Device()
{
    close();
}

bool Device::open()
{
    if (m_engine)
    {
        return true;
    }

    auto engine = std::make_unique<ma_engine>();

    if (ma_engine_init(nullptr, engine.get()) != MA_SUCCESS)
    {
        std::cerr << "audio device failed\n";
        return false;
    }

    m_engine = std::move(engine);
    return true;
}

void Device::close()
{
    if (m_engine)
    {
        ma_engine_uninit(m_engine.get());
        m_engine.reset();
    }
}

} // namespace audio
} // namespace BulletEngine
