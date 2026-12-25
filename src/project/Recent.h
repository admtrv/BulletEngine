/*
 * Recent.h
 */

#pragma once

#include <string>
#include <vector>

namespace BulletEngine {
namespace project {

// recent projects, newest first
class Recent {
public:
    static Recent& instance();

    const std::vector<std::string>& getPaths() const { return m_paths; }

    void add(const std::string& path);
    void remove(const std::string& path);

private:
    Recent();

    Recent(const Recent&) = delete;
    Recent& operator=(const Recent&) = delete;

    void write() const;

    std::vector<std::string> m_paths;
};

} // namespace project
} // namespace BulletEngine
