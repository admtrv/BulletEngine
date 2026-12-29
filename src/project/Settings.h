/*
 * Settings.h
 */

#pragma once

#include <cstdint>
#include <string>

namespace BulletEngine {
namespace project {

enum class Mode : uint8_t {
    Mode2D,
    Mode3D
};

inline const char* toString(Mode mode)
{
    return mode == Mode::Mode2D ? "2D" : "3D";
}

enum class Configuration : uint8_t {
    Release,
    Debug
};

inline const char* toString(Configuration configuration)
{
    return configuration == Configuration::Debug ? "Debug" : "Release";
}

struct Resolution {
    int width = 0;
    int height = 0;

    bool operator==(const Resolution& other) const = default;
};

inline std::string toString(const Resolution& resolution)
{
    return std::to_string(resolution.width) + " x " + std::to_string(resolution.height);
}

inline constexpr Resolution RESOLUTIONS[] = {
    {1280, 720},
    {1600, 900},
    {1920, 1080},
    {2560, 1440},
    {3840, 2160}
};

struct Settings {
    std::string name;
    std::string mainScene;
    Mode mode = Mode::Mode3D;

    // application
    std::string icon;     // engine logo if empty
    std::string version = "1.0.0";
    std::string identifier;
    std::string author;

    // game window
    Resolution resolution{1280, 720};
    bool fullscreen = false;

    // build
    std::string platform;
    Configuration configuration = Configuration::Release;
};

std::string makeIdentifier(const std::string& name);     // reverse domain

bool writeSettings(const Settings& settings, const std::string& path);
bool readSettings(Settings& settings, const std::string& key);

} // namespace project
} // namespace BulletEngine
