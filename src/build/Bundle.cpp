/*
 * Bundle.cpp
 */

#include "Bundle.h"

#include <cstdint>
#include <format>
#include <fstream>
#include <stdexcept>
#include <vector>

#ifdef __APPLE__
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;
#endif

namespace BulletEngine {
namespace build {

namespace fs = std::filesystem;

constexpr const char* INFO = R"(<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleExecutable</key>
    <string>{0}</string>
    <key>CFBundleIconFile</key>
    <string>{1}</string>
    <key>CFBundleIdentifier</key>
    <string>{2}</string>
    <key>CFBundleName</key>
    <string>{0}</string>
    <key>CFBundlePackageType</key>
    <string>APPL</string>
    <key>CFBundleShortVersionString</key>
    <string>{3}</string>
    <key>CFBundleVersion</key>
    <string>{3}</string>
    <key>NSHighResolutionCapable</key>
    <true/>
    <key>NSHumanReadableCopyright</key>
    <string>{4}</string>
</dict>
</plist>
)";

constexpr const char* ICON_FILE = "Icon.icns";
constexpr uint32_t ICON_HEADER_SIZE = 8;

struct IconSlot {
    const char* type;
    int size;
};

// png ones only
constexpr IconSlot ICON_SLOTS[] = {
    {"ic11", 32},
    {"ic12", 64},
    {"ic07", 128},
    {"ic13", 256},
    {"ic14", 512},
    {"ic10", 1024}
};

static std::string escapeXml(const std::string& text)
{
    std::string escaped;

    for (const char c : text)
    {
        switch (c)
        {
            case '&': escaped += "&amp;"; break;
            case '<': escaped += "&lt;"; break;
            case '>': escaped += "&gt;"; break;
            default: escaped += c; break;
        }
    }

    return escaped;
}

// big endian
static std::string toBytes(uint32_t value)
{
    return {static_cast<char>(value >> 24), static_cast<char>(value >> 16), static_cast<char>(value >> 8), static_cast<char>(value)};
}

static void writeFile(const fs::path& path, const std::string& content)
{
    std::ofstream file(path, std::ios::binary);
    file << content;
    file.close();

    if (!file)
    {
        throw std::runtime_error("write failed: " + path.string());
    }
}

Bundle::Bundle(const fs::path& folder, const std::string& name) : m_name(name), m_root(folder / (name + ".app")) {}

void Bundle::writeInfo(const project::Settings& settings) const
{
    const std::string name = escapeXml(m_name);
    const std::string identifier = escapeXml(settings.identifier);
    const std::string version = escapeXml(settings.version);
    const std::string copyright = settings.author.empty() ? "" : "© " + escapeXml(settings.author);

    writeFile(m_root / "Contents" / "Info.plist", std::format(INFO, name, ICON_FILE, identifier, version, copyright));
}

// header | type, size, png per slot
void Bundle::writeIcon(const BulletRender::utils::Image& icon) const
{
    std::string slots;

    for (const IconSlot& slot : ICON_SLOTS)
    {
        const std::vector<unsigned char> picture = BulletRender::utils::encodePng(BulletRender::utils::fitImage(icon, slot.size));

        slots += slot.type + toBytes(ICON_HEADER_SIZE + picture.size());
        slots.append(picture.begin(), picture.end());
    }

    writeFile(getResources() / ICON_FILE, "icns" + toBytes(ICON_HEADER_SIZE + slots.size()) + slots);
}

#ifdef __APPLE__
bool Bundle::sign() const
{
    constexpr const char* CODESIGN = "/usr/bin/codesign";

    int channel[2];

    if (pipe(channel) != 0)
    {
        throw std::runtime_error("codesign failed: no pipe");
    }

    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    posix_spawn_file_actions_adddup2(&actions, channel[1], STDERR_FILENO);
    posix_spawn_file_actions_addclose(&actions, channel[0]);
    posix_spawn_file_actions_addclose(&actions, channel[1]);

    // "-" is ad-hoc identity
    const std::string root = m_root.string();
    const char* arguments[] = {CODESIGN, "--force", "--sign", "-", root.c_str(), nullptr};

    pid_t process = 0;
    const bool started = posix_spawn(&process, CODESIGN, &actions, nullptr, const_cast<char* const*>(arguments), environ) == 0;

    posix_spawn_file_actions_destroy(&actions);
    close(channel[1]);

    std::string output;
    char buffer[256];

    for (ssize_t count = 0; (count = read(channel[0], buffer, sizeof(buffer))) > 0;)
    {
        output.append(buffer, static_cast<size_t>(count));
    }

    close(channel[0]);

    int status = -1;

    if (!started || waitpid(process, &status, 0) != process || status != 0)
    {
        throw std::runtime_error("codesign failed: " + output);
    }

    return true;
}
#else
bool Bundle::sign() const { return false; }
#endif

} // namespace build
} // namespace BulletEngine
