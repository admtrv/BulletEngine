/*
 * Voice.cpp
 */

#include "Voice.h"

#include "audio/Device.h"

#include <miniaudio.h>

#include <algorithm>
#include <utility>

namespace BulletEngine {
namespace audio {

// script may write anything
constexpr float MIN_PITCH = 0.01f;
constexpr float MAX_PITCH = 100.0f;

// address kept by audio thread
struct Voice::State {
    ma_decoder decoder;
    ma_sound sound;
    bool paused = true;
};

Voice::Voice(Device& device, std::shared_ptr<Sound> sound) : m_sound(std::move(sound))
{
    auto state = std::make_unique<State>();

    if (!device.isOpen() || ma_decoder_init_memory(m_sound->bytes.data(), m_sound->bytes.size(), nullptr, &state->decoder) != MA_SUCCESS)
    {
        return;
    }

    if (ma_sound_init_from_data_source(device.m_engine.get(), &state->decoder, MA_SOUND_FLAG_NO_SPATIALIZATION, nullptr, &state->sound) != MA_SUCCESS)
    {
        ma_decoder_uninit(&state->decoder);
        return;
    }

    m_state = std::move(state);
}

Voice::~Voice()
{
    if (m_state)
    {
        ma_sound_uninit(&m_state->sound);
        ma_decoder_uninit(&m_state->decoder);
    }
}

Voice::Voice(Voice&& other) noexcept = default;

Voice& Voice::operator=(Voice other) noexcept
{
    std::swap(m_sound, other.m_sound);
    std::swap(m_state, other.m_state);

    return *this;
}

void Voice::setVolume(float volume)
{
    if (m_state)
    {
        ma_sound_set_volume(&m_state->sound, std::max(0.0f, volume));
    }
}

void Voice::setPitch(float pitch)
{
    if (m_state)
    {
        ma_sound_set_pitch(&m_state->sound, std::min(MAX_PITCH, std::max(MIN_PITCH, pitch)));
    }
}

void Voice::setLooped(bool looped)
{
    if (m_state)
    {
        ma_sound_set_looping(&m_state->sound, looped);
    }
}

void Voice::setPaused(bool paused)
{
    if (!m_state || m_state->paused == paused)
    {
        return;
    }

    m_state->paused = paused;

    if (paused)
    {
        ma_sound_stop(&m_state->sound);
    }
    else
    {
        ma_sound_start(&m_state->sound);
    }
}

float Voice::getTime() const
{
    float time = 0.0f;

    if (m_state)
    {
        ma_sound_get_cursor_in_seconds(&m_state->sound, &time);
    }

    return time;
}

void Voice::setTime(float time)
{
    if (m_state)
    {
        ma_sound_seek_to_second(&m_state->sound, std::min(m_sound->length, std::max(0.0f, time)));
    }
}

bool Voice::isFinished() const
{
    return !m_state || ma_sound_at_end(&m_state->sound);
}

} // namespace audio
} // namespace BulletEngine
