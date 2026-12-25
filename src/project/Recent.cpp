/*
 * Recent.cpp
 */

#include "Recent.h"

#include "utils/File.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <vector>

namespace BulletEngine {
namespace project {

namespace fs = std::filesystem;

constexpr size_t MAX_PATHS = 10;

static fs::path listPath()
{
    return fs::path(BulletRender::utils::getHomeFolder()) / ".config" / "BulletEngine" / "recent";
}

Recent& Recent::instance()
{
    static Recent inst;
    return inst;
}

Recent::Recent()
{
    std::ifstream file(listPath());
    std::string line;

    while (m_paths.size() < MAX_PATHS && std::getline(file, line))
    {
        // skip broken lines
        if (fs::path(line).is_absolute())
        {
            m_paths.push_back(line);
        }
    }
}

void Recent::add(const std::string& path)
{
    std::erase(m_paths, path);
    m_paths.insert(m_paths.begin(), path);

    if (m_paths.size() > MAX_PATHS)
    {
        m_paths.resize(MAX_PATHS);
    }

    write();
}

void Recent::remove(const std::string& path)
{
    std::erase(m_paths, path);
    write();
}

void Recent::write() const
{
    const fs::path path = listPath();

    std::error_code error;
    fs::create_directories(path.parent_path(), error);

    std::ofstream file(path, std::ios::trunc);

    for (const std::string& line : m_paths)
    {
        file << line << '\n';
    }

    file.flush();
}

} // namespace project
} // namespace BulletEngine
