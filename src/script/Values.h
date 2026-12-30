/*
 * Values.h
 */

#pragma once

#include "Sol.h"

#include "scene/Archive.h"

namespace BulletEngine {
namespace script {

// plain lua data <-> tree
void writeValue(scene::Node& node, const sol::object& value, sol::this_state state);     // raises on function or component
sol::table readTable(const scene::Node& node, sol::state_view lua);                      // throws on broken text

} // namespace script
} // namespace BulletEngine
