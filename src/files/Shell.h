/*
 * Shell.h
 */

#pragma once

#include <string>

namespace BulletEngine {
namespace files {

void openFile(const std::string& path);       // in default application
void revealFile(const std::string& path);     // in file manager

} // namespace files
} // namespace BulletEngine
