/*
 * Package.cpp
 */

#include "Package.h"

#include "utils/File.h"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <optional>
#include <stdexcept>

namespace BulletEngine {
namespace files {

constexpr char PACKAGE_MAGIC[] = {'B', 'P', 'K', 'G'};
constexpr uint32_t PACKAGE_VERSION = 1;

template<class T>
static void writeValue(std::ofstream& file, const T& value)
{
    file.write(reinterpret_cast<const char*>(&value), sizeof(T));
}

template<class T>
static T readValue(std::ifstream& file)
{
    T value{};
    file.read(reinterpret_cast<char*>(&value), sizeof(T));

    return value;
}

bool Package::open(const std::string& path)
{
    m_file.open(path, std::ios::binary);

    if (!m_file)
    {
        return false;
    }

    char magic[sizeof(PACKAGE_MAGIC)]{};
    m_file.read(magic, sizeof(magic));

    if (!std::ranges::equal(magic, PACKAGE_MAGIC))
    {
        std::cerr << "not a package: " << path << '\n';
        return false;
    }

    if (readValue<uint32_t>(m_file) != PACKAGE_VERSION)
    {
        std::cerr << "package was made by another engine version: " << path << '\n';
        return false;
    }

    const uint32_t count = readValue<uint32_t>(m_file);

    for (uint32_t i = 0; i < count && m_file; i++)
    {
        std::string key(readValue<uint32_t>(m_file), '\0');
        m_file.read(key.data(), static_cast<std::streamsize>(key.size()));

        const uint64_t offset = readValue<uint64_t>(m_file);
        const uint64_t size = readValue<uint64_t>(m_file);

        m_entries.emplace(std::move(key), Entry{offset, size});
    }

    if (!m_file)
    {
        std::cerr << "package is cut short: " << path << '\n';
        return false;
    }

    return true;
}

std::optional<std::vector<unsigned char>> Package::read(const std::string& key)
{
    const auto found = m_entries.find(key);

    if (found == m_entries.end())
    {
        return std::nullopt;
    }

    const auto [offset, size] = found->second;
    std::vector<unsigned char> data(size);

    const std::lock_guard lock(m_mutex);

    m_file.seekg(static_cast<std::streamoff>(offset));
    m_file.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(size));

    return data;
}

static void writeContent(const std::string& path, const Package::Content& content)
{
    std::ofstream file(path, std::ios::binary);

    file.write(PACKAGE_MAGIC, sizeof(PACKAGE_MAGIC));
    writeValue(file, PACKAGE_VERSION);
    writeValue(file, static_cast<uint32_t>(content.size()));

    uint64_t offset = static_cast<uint64_t>(file.tellp());

    for (const auto& [key, source] : content)
    {
        offset += sizeof(uint32_t) + key.size() + 2 * sizeof(uint64_t);
    }

    for (const auto& [key, source] : content)
    {
        const uint64_t size = std::filesystem::file_size(source);

        writeValue(file, static_cast<uint32_t>(key.size()));
        file.write(key.data(), static_cast<std::streamsize>(key.size()));
        writeValue(file, offset);
        writeValue(file, size);

        offset += size;
    }

    for (const auto& [key, source] : content)
    {
        const std::optional<std::vector<unsigned char>> bytes = BulletRender::utils::readFile(source);

        if (!bytes)
        {
            throw std::runtime_error("read failed: " + source);
        }

        file.write(reinterpret_cast<const char*>(bytes->data()), static_cast<std::streamsize>(bytes->size()));
    }

    file.close();

    if (!file || std::filesystem::file_size(path) != offset)
    {
        throw std::runtime_error("write failed: " + path);
    }
}

void Package::write(const std::string& path, const Content& content)
{
    try
    {
        writeContent(path, content);
    }
    catch (...)
    {
        std::error_code error;
        std::filesystem::remove(path, error);

        throw;
    }
}

} // namespace files
} // namespace BulletEngine
