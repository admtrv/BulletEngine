/*
 * FileSystem.cpp
 */

#include "FileSystem.h"

#include <filesystem>

namespace BulletEngine {
namespace files {

std::string getExecutableFolder()
{
    std::error_code error;
    return std::filesystem::read_symlink("/proc/self/exe", error).parent_path().string();
}

FileSystem& FileSystem::instance()
{
    static FileSystem files;
    return files;
}

std::optional<std::string> FileSystem::readText(const std::string& key)
{
    const std::optional<std::vector<unsigned char>> bytes = read(key);

    return bytes ? std::optional<std::string>(std::in_place, bytes->begin(), bytes->end()) : std::nullopt;
}

} // namespace files
} // namespace BulletEngine
