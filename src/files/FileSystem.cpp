/*
 * FileSystem.cpp
 */

#include "FileSystem.h"

#include "utils/File.h"

#include <filesystem>

#ifdef __APPLE__
#include <mach-o/dyld.h>
#elif defined(_WIN32)
#include <windows.h>
#endif

namespace BulletEngine {
namespace files {

static std::filesystem::path getExecutableFolder()
{
#ifdef __APPLE__
    uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);

    std::error_code error;
    std::string path(size, '\0');
    _NSGetExecutablePath(path.data(), &size);

    return std::filesystem::canonical(path.c_str(), error).parent_path();
#elif defined(_WIN32)
    std::wstring path(32768, L'\0');     // longest possible
    path.resize(GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size())));

    return std::filesystem::path(path).parent_path();
#else
    std::error_code error;
    return std::filesystem::read_symlink("/proc/self/exe", error).parent_path();
#endif
}

static bool isBundled([[maybe_unused]] const std::filesystem::path& folder)
{
#ifdef __APPLE__
    return folder.filename() == "MacOS" && folder.parent_path().filename() == "Contents";
#else
    return false;
#endif
}

std::string getResourceFolder()
{
    const std::filesystem::path folder = getExecutableFolder();

    return (isBundled(folder) ? folder.parent_path() / "Resources" : folder).string();
}

std::string getApplicationFolder()
{
    const std::filesystem::path folder = getExecutableFolder();

    // Name.app/Contents/MacOS
    return (isBundled(folder) ? folder.parent_path().parent_path().parent_path() : folder).string();
}

std::string getConfigFolder()
{
    const std::filesystem::path folder = std::filesystem::path(BulletRender::utils::getHomeFolder()) / ".config" / "BulletEngine";

    std::error_code error;
    std::filesystem::create_directories(folder, error);

    return folder.string();
}

bool isFileName(const std::string& name)
{
    return !name.empty() && !name.starts_with('.') && name.find_first_of("/\\:") == std::string::npos;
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
