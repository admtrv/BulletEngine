/*
 * Project.cpp
 */

#include "Project.h"

#include "files/Directory.h"
#include "files/FileSystem.h"
#include "files/Package.h"
#include "scene/Serializer.h"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <memory>
#include <utility>

namespace BulletEngine {
namespace project {

namespace fs = std::filesystem;

constexpr float POLL_INTERVAL = 1.0f;     // seconds

constexpr const char* PROJECT_EXTENSION = ".project";

// folders first, then names
static bool byKind(const Entry& a, const Entry& b)
{
    return a.directory != b.directory ? a.directory : a.name < b.name;
}

template<class Visit>
static void forEachFile(const Entry& entry, Visit visit)
{
    for (const Entry& child : entry.children)
    {
        if (child.directory)
        {
            forEachFile(child, visit);
        }
        else
        {
            visit(child);
        }
    }
}

static void scan(const fs::path& path, const fs::path& root, Entry& entry)
{
    std::error_code error;

    for (const fs::directory_entry& item : fs::directory_iterator(path, error))
    {
        const std::string name = item.path().filename().string();

        // version control, editor state, exported games
        if (name.starts_with('.') || item.path() == root / BUILD_FOLDER)
        {
            continue;
        }

        Entry child;
        child.name = name;
        child.key = fs::relative(item.path(), root, error).generic_string();
        child.directory = item.is_directory(error);
        child.written = item.last_write_time(error).time_since_epoch().count();

        if (child.directory)
        {
            scan(item.path(), root, child);
        }

        entry.children.push_back(std::move(child));
    }

    std::sort(entry.children.begin(), entry.children.end(), byKind);
}

static void keepFilled(std::string& value, const std::string& saved)
{
    if (value.empty())
    {
        value = saved;
    }
}

Project& Project::instance()
{
    static Project project;
    return project;
}

bool Project::open(const std::string& path)
{
    std::error_code error;
    const fs::path root = fs::absolute(path, error);

    if (error || !fs::is_directory(root, error))
    {
        std::cerr << "project open failed: " << path << '\n';
        return false;
    }

    m_root = root.generic_string();

    files::FileSystem::instance().mount(std::make_unique<files::Directory>(m_root));

    rescan();

    // first one wins
    const std::vector<std::string> files = getKeys(PROJECT_EXTENSION);

    if (files.empty() || !readSettings(m_settings, files.front()))
    {
        std::cerr << "project open failed: " << path << " (no project file)\n";

        m_root.clear();
        return false;
    }

    m_projectKey = files.front();
    return true;
}

bool Project::create(const std::string& folder, const Settings& settings)
{
    std::error_code error;
    fs::create_directories(folder, error);

    if (error)
    {
        std::cerr << "project create failed: " << folder << '\n';
        return false;
    }

    const fs::path root(folder);

    if (!writeSettings(settings, (root / PROJECT_FILE).generic_string()))
    {
        return false;
    }

    const fs::path scene = root / settings.mainScene;
    fs::create_directories(scene.parent_path(), error);

    ecs::World world;
    return scene::save(world, scene.generic_string());
}

bool Project::setSettings(const Settings& settings)
{
    if (m_projectKey.empty())
    {
        return false;
    }

    const Settings saved = std::exchange(m_settings, settings);

    // game cannot go without these
    keepFilled(m_settings.name, saved.name);
    keepFilled(m_settings.version, saved.version);
    keepFilled(m_settings.identifier, saved.identifier);

    return writeSettings(m_settings, getPath(m_projectKey));
}

bool Project::openPackage(const std::string& path)
{
    auto package = std::make_unique<files::Package>();

    if (!package->open(path))
    {
        return false;
    }

    files::FileSystem::instance().mount(std::move(package));

    m_projectKey = PROJECT_FILE;

    return readSettings(m_settings, PROJECT_FILE);
}

std::string Project::getPath(const std::string& key) const
{
    if (m_root.empty())
    {
        return key;
    }

    // empty key is root
    return key.empty() ? m_root : (fs::path(m_root) / key).generic_string();
}

std::string Project::getKey(const std::string& path) const
{
    if (fs::path(path).is_relative())
    {
        return path;
    }

    const std::string key = fs::path(path).lexically_normal().lexically_relative(m_root).generic_string();

    return key == "." || key.starts_with("..") ? std::string{} : key;
}

void Project::rescan()
{
    m_tree = Entry{};

    if (m_root.empty())
    {
        return;
    }

    m_tree.name = fs::path(m_root).filename().string();
    m_tree.directory = true;

    scan(m_root, m_root, m_tree);

    m_written.clear();
    forEachFile(m_tree, [this](const Entry& file) { m_written.emplace(file.key, file.written); });
}

std::vector<std::string> Project::getKeys(std::string_view extension) const
{
    std::vector<std::string> keys;

    forEachFile(m_tree, [&](const Entry& file) {
        if (file.key.ends_with(extension))
        {
            keys.push_back(file.key);
        }
    });

    return keys;
}

bool Project::move(const std::string& key, const std::string& folder)
{
    const fs::path from = getPath(key);
    const fs::path to = fs::path(getPath(folder)) / from.filename();

    if (from == to)
    {
        return false;
    }

    // folder cannot move into itself
    std::error_code error;

    if (fs::is_directory(from, error) && to.generic_string().starts_with(from.generic_string() + "/"))
    {
        std::cerr << "move failed: " << key << " into itself\n";
        return false;
    }

    fs::rename(from, to, error);

    if (error)
    {
        std::cerr << "move failed: " << key << " (" << error.message() << ")\n";
        return false;
    }

    rescan();
    return true;
}

bool Project::remove(const std::string& key)
{
    std::error_code error;
    fs::remove_all(getPath(key), error);

    if (error)
    {
        std::cerr << "remove failed: " << key << " (" << error.message() << ")\n";
        return false;
    }

    rescan();
    return true;
}

std::vector<std::string> Project::poll(float dt)
{
    m_untilPoll -= dt;

    if (m_root.empty() || m_untilPoll > 0.0f)
    {
        return {};
    }

    m_untilPoll = POLL_INTERVAL;

    std::unordered_map<std::string, int64_t> before = std::move(m_written);
    rescan();

    std::vector<std::string> stale;

    for (const auto& [key, written] : m_written)
    {
        const auto found = before.find(key);

        if (found != before.end() && found->second != written)
        {
            stale.push_back(key);
        }
    }

    return stale;
}

} // namespace project
} // namespace BulletEngine
