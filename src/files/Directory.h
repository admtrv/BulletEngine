/*
 * Directory.h
 */

#pragma once

#include "files/Source.h"

namespace BulletEngine {
namespace files {

class Directory final : public Source {
public:
    explicit Directory(std::string root) : m_root(std::move(root)) {}

    std::optional<std::vector<unsigned char>> read(const std::string& key) override;

private:
    std::string m_root;
};

} // namespace files
} // namespace BulletEngine
