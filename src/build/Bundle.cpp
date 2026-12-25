/*
 * Bundle.cpp
 */

#include "Bundle.h"

#include <format>
#include <fstream>
#include <stdexcept>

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
    <key>CFBundleIdentifier</key>
    <string>{1}</string>
    <key>CFBundleName</key>
    <string>{0}</string>
    <key>CFBundlePackageType</key>
    <string>APPL</string>
    <key>CFBundleShortVersionString</key>
    <string>1.0</string>
    <key>CFBundleVersion</key>
    <string>1</string>
    <key>NSHighResolutionCapable</key>
    <true/>
</dict>
</plist>
)";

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

// ascii only allowed, rest as hex, keeps names distinct
static std::string toIdentifier(const std::string& name)
{
    std::string identifier = "com.bulletengine.";

    for (const unsigned char c : name)
    {
        const bool plain = (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
        identifier += plain ? std::string(1, static_cast<char>(c)) : std::format("-{:02x}", c);
    }

    return identifier;
}

Bundle::Bundle(const fs::path& folder, const std::string& name) : m_name(name), m_root(folder / (name + ".app")) {}

void Bundle::writeInfo() const
{
    const fs::path path = m_root / "Contents" / "Info.plist";
    const std::string name = escapeXml(m_name);
    const std::string identifier = toIdentifier(m_name);

    std::ofstream file(path, std::ios::trunc);
    file << std::vformat(INFO, std::make_format_args(name, identifier));
    file.close();

    if (!file)
    {
        throw std::runtime_error("write failed: " + path.string());
    }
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
