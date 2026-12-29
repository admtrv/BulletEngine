/*
 * Icon.cpp
 */

#include "Icon.h"

#include "files/FileSystem.h"

#include <iostream>
#include <optional>
#include <vector>

namespace BulletEngine {
namespace project {

constexpr const char* DEFAULT_ICON = "Icon.png";

BulletRender::utils::Image readIcon(const std::string& key)
{
    const std::optional<std::vector<unsigned char>> bytes = files::FileSystem::instance().read(key);

    return bytes ? BulletRender::utils::decodeImage(*bytes, key) : BulletRender::utils::Image{};
}

BulletRender::utils::Image loadIcon(const std::string& key)
{
    if (!key.empty())
    {
        BulletRender::utils::Image icon = readIcon(key);

        if (!icon.empty())
        {
            return icon;
        }

        std::cerr << "icon load failed: " << key << ", engine logo used\n";
    }

    const std::string_view logo = builtinIcon(DEFAULT_ICON);
    return BulletRender::utils::decodeImage({logo.begin(), logo.end()}, DEFAULT_ICON);
}

} // namespace project
} // namespace BulletEngine
