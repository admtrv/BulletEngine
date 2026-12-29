/*
 * Settings.cpp
 */

#include "Settings.h"

#include "files/FileSystem.h"
#include "scene/Archive.h"
#include "Version.h"

#include <format>
#include <optional>

namespace BulletEngine {
namespace project {

constexpr const char* VERSION_NODE = "version";
constexpr const char* NAME_NODE = "name";
constexpr const char* SCENE_NODE = "mainScene";
constexpr const char* MODE_NODE = "mode";
constexpr const char* ICON_NODE = "icon";
constexpr const char* GAME_VERSION_NODE = "gameVersion";
constexpr const char* IDENTIFIER_NODE = "identifier";
constexpr const char* AUTHOR_NODE = "author";
constexpr const char* RESOLUTION_NODE = "resolution";
constexpr const char* FULLSCREEN_NODE = "fullscreen";
constexpr const char* PLATFORM_NODE = "platform";
constexpr const char* CONFIGURATION_NODE = "configuration";

static void readText(const scene::Node& root, const char* name, std::string& value)
{
    if (const scene::Node* node = root.find(name))
    {
        value = node->getValue();
    }
}

// not ascii as hex
std::string makeIdentifier(const std::string& name)
{
    std::string identifier = "com.bulletengine.";

    for (const unsigned char c : name)
    {
        const bool plain = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
        identifier += plain ? std::string(1, static_cast<char>(c)) : std::format("-{:02x}", c);
    }

    return identifier;
}

bool writeSettings(const Settings& settings, const std::string& path)
{
    scene::Node root;

    root.add(VERSION_NODE).setValue(VERSION);
    root.add(NAME_NODE).setValue(settings.name);
    root.add(SCENE_NODE).setValue(settings.mainScene);
    root.add(MODE_NODE).setValue(toString(settings.mode));
    root.add(ICON_NODE).setValue(settings.icon);
    root.add(GAME_VERSION_NODE).setValue(settings.version);
    root.add(IDENTIFIER_NODE).setValue(settings.identifier);
    root.add(AUTHOR_NODE).setValue(settings.author);
    root.add(RESOLUTION_NODE).setValue(scene::toText(glm::vec2(settings.resolution.width, settings.resolution.height)));
    root.add(FULLSCREEN_NODE).setValue(scene::toText(settings.fullscreen));
    root.add(PLATFORM_NODE).setValue(settings.platform);
    root.add(CONFIGURATION_NODE).setValue(toString(settings.configuration));

    return scene::write(root, path);
}

bool readSettings(Settings& settings, const std::string& key)
{
    const std::optional<std::string> text = files::FileSystem::instance().readText(key);
    scene::Node root;

    if (!text || !scene::fromString(root, *text))
    {
        return false;
    }

    readText(root, NAME_NODE, settings.name);
    readText(root, SCENE_NODE, settings.mainScene);
    readText(root, ICON_NODE, settings.icon);
    readText(root, GAME_VERSION_NODE, settings.version);
    readText(root, IDENTIFIER_NODE, settings.identifier);
    readText(root, AUTHOR_NODE, settings.author);
    readText(root, PLATFORM_NODE, settings.platform);

    if (const scene::Node* node = root.find(MODE_NODE))
    {
        settings.mode = node->getValue() == toString(Mode::Mode2D) ? Mode::Mode2D : Mode::Mode3D;
    }

    if (const scene::Node* node = root.find(RESOLUTION_NODE))
    {
        glm::vec2 size;

        if (scene::fromText(node->getValue(), size) && size.x > 0.0f && size.y > 0.0f)
        {
            settings.resolution = {static_cast<int>(size.x), static_cast<int>(size.y)};
        }
    }

    if (const scene::Node* node = root.find(FULLSCREEN_NODE))
    {
        scene::fromText(node->getValue(), settings.fullscreen);
    }

    if (const scene::Node* node = root.find(CONFIGURATION_NODE))
    {
        settings.configuration = node->getValue() == toString(Configuration::Debug) ? Configuration::Debug : Configuration::Release;
    }

    return true;
}

} // namespace project
} // namespace BulletEngine
