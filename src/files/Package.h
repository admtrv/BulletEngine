/*
 * Package.h
 */

#pragma once

#include "files/Source.h"

#include <cstdint>
#include <fstream>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace BulletEngine {
namespace files {

// header | key, offset, size per file | bytes
class Package final : public Source {
public:
    using Content = std::vector<std::pair<std::string, std::string>>;       // key, path on disk

    bool open(const std::string& path);
    static void write(const std::string& path, const Content& content);     // throws, removes broken package

    std::optional<std::vector<unsigned char>> read(const std::string& key) override;

private:
    struct Entry {
        uint64_t offset = 0;
        uint64_t size = 0;
    };

    std::mutex m_mutex;     // stream shared by workers
    std::ifstream m_file;
    std::unordered_map<std::string, Entry> m_entries;
};

} // namespace files
} // namespace BulletEngine
