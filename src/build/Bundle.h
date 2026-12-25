/*
 * Bundle.h
 */

#pragma once

#include <filesystem>
#include <string>

namespace BulletEngine {
namespace build {

// macos app, throws on failure
class Bundle {
public:
    Bundle(const std::filesystem::path& folder, const std::string& name);

    std::filesystem::path getBinaries() const { return m_root / "Contents" / "MacOS"; }
    std::filesystem::path getResources() const { return m_root / "Contents" / "Resources"; }

    void writeInfo() const;
    void sign() const;     // last, seals content

private:
    std::string m_name;
    std::filesystem::path m_root;
};

} // namespace build
} // namespace BulletEngine
