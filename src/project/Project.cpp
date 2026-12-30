/*
 * Project.cpp
 */

#include "Project.h"

#include "assets/Loaders.h"
#include "files/Directory.h"
#include "files/FileSystem.h"
#include "files/Package.h"
#include "project/References.h"
#include "scene/Archive.h"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <utility>

namespace BulletEngine {
namespace project {

namespace fs = std::filesystem;

constexpr float POLL_INTERVAL = 1.0f;     // seconds

constexpr const char* PROJECT_EXTENSION = ".project";
constexpr const char* SCRIPT_EXTENSION = ".lua";
constexpr const char* SAVE_EXTENSION = ".save";

constexpr const char* SAVES_FOLDER = "Saves";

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

    return writeSettings(settings, (fs::path(folder) / PROJECT_FILE).generic_string());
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

std::string Project::getSavePath(const std::string& slot) const
{
    const std::string game = m_settings.identifier.empty() ? makeIdentifier(m_settings.name) : m_settings.identifier;

    return (fs::path(files::getConfigFolder()) / SAVES_FOLDER / game / (slot + SAVE_EXTENSION)).generic_string();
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

bool Project::holdsProject(const std::string& key) const
{
    return isInside(m_projectKey, key);
}

bool Project::canPlace(const std::string& folder, const std::string& name, const std::string& key) const
{
    // hidden ones not in tree
    if (!files::isFileName(name))
    {
        return false;
    }

    const fs::path target = fs::path(getPath(folder)) / name;
    std::error_code error;

    if (!fs::exists(target, error))
    {
        return true;
    }

    // only letter case differs
    return !key.empty() && target != fs::path(getPath(key)) && fs::equivalent(target, getPath(key), error);
}

std::string Project::createFolder(const std::string& folder, const std::string& name)
{
    const std::string key = (fs::path(folder) / name).generic_string();
    std::error_code error;

    if (!canPlace(folder, name) || !fs::create_directory(getPath(key), error))
    {
        std::cerr << "folder create failed: " << key << '\n';
        return {};
    }

    rescan();
    return key;
}

std::string Project::move(const std::string& key, const std::string& folder, const std::string& name)
{
    const std::string target = (fs::path(folder) / name).generic_string();

    if (key == target)
    {
        return {};
    }

    // no overwrite, no folder into itself
    if (holdsProject(key) || isInside(target, key) || !canPlace(folder, name, key))
    {
        std::cerr << "move failed: " << key << " to " << target << '\n';
        return {};
    }

    std::error_code error;
    fs::rename(getPath(key), getPath(target), error);

    if (error)
    {
        std::cerr << "move failed: " << key << " (" << error.message() << ")\n";
        return {};
    }

    rescan();

    // materials go by model name
    if (const std::string materials = assets::materialKey(key); key.ends_with(assets::MODEL_EXTENSION) && fs::exists(getPath(materials), error))
    {
        move(materials, folder, fs::path(assets::materialKey(target)).filename().string());
    }

    relocateReferences(key, target);
    reportScripts(key, fs::is_directory(getPath(target), error));

    return target;
}

void Project::relocateReferences(const std::string& from, const std::string& to)
{
    for (const char* extension : {scene::SCENE_EXTENSION, scene::PREFAB_EXTENSION})
    {
        for (const std::string& key : getKeys(extension))
        {
            std::optional<scene::Node> root = scene::read(key);

            if (root && relocate(*root, from, to) && !scene::write(*root, getPath(key)))
            {
                std::cerr << "update failed: " << key << " still uses " << from << '\n';
            }
        }
    }

    Settings settings = m_settings;
    const bool icon = relocate(settings.icon, from, to);
    const bool scene = relocate(settings.mainScene, from, to);

    if (icon || scene)
    {
        setSettings(settings);
    }

    // own writes are not stale
    rescan();
}

// warning only
void Project::reportScripts(const std::string& from, bool folder) const
{
    std::vector<std::string> spellings = {folder ? from + "/" : from};

    // require form
    if (folder || from.ends_with(SCRIPT_EXTENSION))
    {
        std::string module = folder ? spellings.front() : fs::path(from).replace_extension().generic_string();
        std::replace(module.begin(), module.end(), '/', '.');

        spellings.push_back(std::move(module));
    }

    for (const std::string& key : getKeys(SCRIPT_EXTENSION))
    {
        const std::string text = files::FileSystem::instance().readText(key).value_or("");

        if (std::any_of(spellings.begin(), spellings.end(), [&text](const std::string& spelling) { return text.find(spelling) != std::string::npos; }))
        {
            std::cerr << key << " still uses " << from << '\n';
        }
    }
}

bool Project::remove(const std::string& key)
{
    if (holdsProject(key))
    {
        std::cerr << "remove failed: " << key << " holds project file\n";
        return false;
    }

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
