/*
 * Directory.cpp
 */

#include "Directory.h"

#include "utils/File.h"

#include <filesystem>

namespace BulletEngine {
namespace files {

std::optional<std::vector<unsigned char>> Directory::read(const std::string& key)
{
    return BulletRender::utils::readFile((std::filesystem::path(m_root) / key).string());
}

} // namespace files
} // namespace BulletEngine
