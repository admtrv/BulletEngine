/*
 * Icon.h
 */

#pragma once

#include "utils/Image.h"

#include <string>
#include <string_view>

namespace BulletEngine {
namespace project {

std::string_view builtinIcon(std::string_view name);     // empty if unknown

BulletRender::utils::Image readIcon(const std::string& key);          // empty on failure
BulletRender::utils::Image loadIcon(const std::string& key = {});     // engine logo if none

} // namespace project
} // namespace BulletEngine
