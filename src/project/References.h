/*
 * References.h
 */

#pragma once

#include <string>

namespace BulletEngine {

// fwd
namespace scene { class Node; }

namespace project {

bool isInside(const std::string& key, const std::string& entry);     // or same

// true if changed
bool relocate(std::string& key, const std::string& from, const std::string& to);
bool relocate(scene::Node& node, const std::string& from, const std::string& to);     // whole tree

} // namespace project
} // namespace BulletEngine
