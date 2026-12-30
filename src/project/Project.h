/*
 * Project.h
 */

#pragma once

#include "project/Settings.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace BulletEngine {
namespace project {

constexpr const char* PROJECT_FILE = "Project.project";
constexpr const char* PACKAGE_FILE = "Game.package";
constexpr const char* BUILD_FOLDER = "Build";

struct Entry {
    std::string name;
    std::string key;     // path from root
    bool directory = false;
    int64_t written = 0;     // write time
    std::vector<Entry> children;
};

class Project {
public:
    static Project& instance();

    bool open(const std::string& path);
    bool openPackage(const std::string& path);
    bool isOpen() const { return !m_root.empty(); }
    static bool create(const std::string& folder, const Settings& settings);

    const Settings& getSettings() const { return m_settings; }
    bool setSettings(const Settings& settings);     // empty required ones ignored

    const std::string& getRoot() const { return m_root; }
    const std::string& getProjectKey() const { return m_projectKey; }
    const std::string& getName() const { return m_settings.name; }
    std::string getPath(const std::string& key) const;     // key -> absolute path
    std::string getKey(const std::string& path) const;     // absolute path -> key

    std::string getSavePath(const std::string& slot) const;     // per user, outside of project

    // tree
    const Entry& getTree() const { return m_tree; }
    void rescan();
    std::vector<std::string> getKeys(std::string_view extension) const;     // tree order, empty extension for all
    std::vector<std::string> poll(float dt);                                // rescan on change, returns stale keys

    // new key, empty on failure
    std::string createFolder(const std::string& folder, const std::string& name);
    std::string move(const std::string& key, const std::string& folder, const std::string& name);     // references follow
    bool remove(const std::string& key);

    // key if it moves
    bool canPlace(const std::string& folder, const std::string& name, const std::string& key = {}) const;
    bool holdsProject(const std::string& key) const;     // project file inside

private:
    Project() = default;

    void relocateReferences(const std::string& from, const std::string& to);
    void reportScripts(const std::string& from, bool folder) const;

    Project(const Project&) = delete;
    Project& operator=(const Project&) = delete;

    std::string m_root;
    std::string m_projectKey;
    Settings m_settings;
    Entry m_tree;

    // write times of last scan
    std::unordered_map<std::string, int64_t> m_written;
    float m_untilPoll = 0.0f;
};

} // namespace project
} // namespace BulletEngine
