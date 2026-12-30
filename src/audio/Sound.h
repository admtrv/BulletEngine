/*
 * Sound.h
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

namespace BulletEngine {
namespace audio {

// decoded while played
struct Sound {
    std::vector<unsigned char> bytes;
    float length = 0.0f;     // seconds
};

std::shared_ptr<Sound> loadSound(const std::vector<unsigned char>& bytes, const std::string& key);     // null on unknown format

} // namespace audio
} // namespace BulletEngine
