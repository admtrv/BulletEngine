/*
 * Shell.cpp
 */

#include "Shell.h"

#include <filesystem>
#include <iostream>

#ifdef _WIN32
#include <windows.h>
#include <shellapi.h>
#else
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <thread>
#include <vector>

extern char** environ;
#endif

namespace BulletEngine {
namespace files {

#ifdef _WIN32
static void execute(const std::wstring& file, const std::wstring& arguments = {})
{
    // success is above 32
    if (reinterpret_cast<INT_PTR>(ShellExecuteW(nullptr, L"open", file.c_str(), arguments.c_str(), nullptr, SW_SHOWNORMAL)) <= 32)
    {
        std::cerr << "open failed: " << std::filesystem::path(file).string() << '\n';
    }
}

void openFile(const std::string& path)
{
    execute(std::filesystem::path(path).make_preferred().wstring());
}

void revealFile(const std::string& path)
{
    execute(L"explorer.exe", L"/select,\"" + std::filesystem::path(path).make_preferred().wstring() + L"\"");
}
#else
static void execute(std::vector<const char*> arguments)
{
    arguments.push_back(nullptr);

    pid_t process = 0;

    if (posix_spawnp(&process, arguments.front(), nullptr, nullptr, const_cast<char* const*>(arguments.data()), environ) != 0)
    {
        std::cerr << "open failed: no " << arguments.front() << '\n';
        return;
    }

    // no zombie, no wait
    std::thread([process]() { waitpid(process, nullptr, 0); }).detach();
}

#ifdef __APPLE__
void openFile(const std::string& path) { execute({"open", path.c_str()}); }
void revealFile(const std::string& path) { execute({"open", "-R", path.c_str()}); }
#else
void openFile(const std::string& path) { execute({"xdg-open", path.c_str()}); }

// folder only, no common way to select file
void revealFile(const std::string& path) { execute({"xdg-open", std::filesystem::path(path).parent_path().c_str()}); }
#endif
#endif

} // namespace files
} // namespace BulletEngine
