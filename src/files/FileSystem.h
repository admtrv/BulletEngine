/*
 * FileSystem.h
 */

#pragma once

#include "files/Source.h"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace BulletEngine {
namespace files {

std::string getResourceFolder();        // inside bundle on macos
std::string getApplicationFolder();     // where bundle or executable lies
std::string getConfigFolder();          // per user

bool isFileName(const std::string& name);     // one name, not hidden

// project files by key
class FileSystem {
public:
    static FileSystem& instance();

    void mount(std::unique_ptr<Source> source) { m_source = std::move(source); }

    std::optional<std::vector<unsigned char>> read(const std::string& key) { return m_source ? m_source->read(key) : std::nullopt; }
    std::optional<std::string> readText(const std::string& key);

private:
    FileSystem() = default;

    FileSystem(const FileSystem&) = delete;
    FileSystem& operator=(const FileSystem&) = delete;

    std::unique_ptr<Source> m_source;
};

} // namespace files
} // namespace BulletEngine
