/*
 * Source.h
 */

#pragma once

#include <optional>
#include <string>
#include <vector>

namespace BulletEngine {
namespace files {

class Source {
public:
    virtual ~Source() = default;

    virtual std::optional<std::vector<unsigned char>> read(const std::string& key) = 0;     // nullopt if absent
};

} // namespace files
} // namespace BulletEngine
