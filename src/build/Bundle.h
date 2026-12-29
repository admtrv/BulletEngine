/*
 * Bundle.h
 */

#pragma once

#include "project/Settings.h"

#include "utils/Image.h"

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

    void writeInfo(const project::Settings& settings) const;
    void writeIcon(const BulletRender::utils::Image& icon) const;
    bool sign() const;     // last, false if not on macos

private:
    std::string m_name;
    std::filesystem::path m_root;
};

} // namespace build
} // namespace BulletEngine
