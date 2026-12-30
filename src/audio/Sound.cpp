/*
 * Sound.cpp
 */

#include "Sound.h"

#include <miniaudio.h>

#include <iostream>

namespace BulletEngine {
namespace audio {

std::shared_ptr<Sound> loadSound(const std::vector<unsigned char>& bytes, const std::string& key)
{
    ma_decoder decoder;

    if (ma_decoder_init_memory(bytes.data(), bytes.size(), nullptr, &decoder) != MA_SUCCESS)
    {
        std::cerr << "sound load failed: " << key << '\n';
        return nullptr;
    }

    ma_uint64 frames = 0;
    ma_decoder_get_length_in_pcm_frames(&decoder, &frames);

    const float length = float(frames) / float(decoder.outputSampleRate);
    ma_decoder_uninit(&decoder);

    return std::make_shared<Sound>(Sound{bytes, length});
}

} // namespace audio
} // namespace BulletEngine
