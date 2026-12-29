/*
 * References.cpp
 */

#include "References.h"

#include "scene/Archive.h"

#include <utility>

namespace BulletEngine {
namespace project {

bool isInside(const std::string& key, const std::string& entry)
{
    return key == entry || key.starts_with(entry + "/");
}

bool relocate(std::string& key, const std::string& from, const std::string& to)
{
    if (!isInside(key, from))
    {
        return false;
    }

    key.replace(0, from.size(), to);
    return true;
}

bool relocate(scene::Node& node, const std::string& from, const std::string& to)
{
    std::string value = node.getValue();
    bool changed = relocate(value, from, to);

    if (changed)
    {
        node.setValue(std::move(value));
    }

    for (scene::Node& child : node.getChildren())
    {
        changed |= relocate(child, from, to);
    }

    return changed;
}

} // namespace project
} // namespace BulletEngine
