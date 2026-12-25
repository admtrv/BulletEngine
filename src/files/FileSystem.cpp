/*
 * FileSystem.cpp
 */

#include "FileSystem.h"

#include <filesystem>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

namespace BulletEngine {
namespace files {

std::string getExecutableFolder()
{
    std::error_code error;

#ifdef __APPLE__
    uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);

    std::string path(size, '\0');
    _NSGetExecutablePath(path.data(), &size);

    return std::filesystem::canonical(path.c_str(), error).parent_path().string();
#else
    return std::filesystem::read_symlink("/proc/self/exe", error).parent_path().string();
#endif
}

std::string getGameFolder()
{
    const std::filesystem::path folder = getExecutableFolder();

#ifdef __APPLE__
    if (folder.filename() == "MacOS" && folder.parent_path().filename() == "Contents")
    {
        return (folder.parent_path() / "Resources").string();
    }
#endif

    return folder.string();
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
