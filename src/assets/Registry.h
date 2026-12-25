/*
 * Registry.h
 */

#pragma once

#include "app/TaskExecutor.h"
#include "assets/Handle.h"

#include <any>
#include <functional>
#include <memory>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <vector>

namespace BulletEngine {
namespace assets {

class Registry {
public:
    static Registry& instance();

    enum class Mode {
        Sync,
        Async     // handle filled later
    };

    // prepare on worker, finish on main thread with gl context
    template<class T>
    using Prepare = std::function<std::any(const std::string&)>;

    template<class T>
    using Finish = std::function<std::shared_ptr<T>(std::any&)>;

    template<class T>
    void setLoader(std::function<std::shared_ptr<T>(const std::string&)> loader, Mode mode)
    {
        setLoader<T>([](const std::string& key) { return std::any(key); },
                     [loader = std::move(loader)](std::any& key) { return loader(std::any_cast<const std::string&>(key)); },
                     mode);
    }

    template<class T>
    void setLoader(Prepare<T> prepare, Finish<T> finish, Mode mode = Mode::Async)
    {
        Steps steps;

        steps.mode = mode;
        steps.prepare = std::move(prepare);
        steps.finish = [finish = std::move(finish)](std::any& ready) -> std::shared_ptr<void> { return finish(ready); };

        m_loaders[std::type_index(typeid(T))] = std::move(steps);
    }

    // handle empty until loaded
    template<class T>
    Handle<T> load(const std::string& key)
    {
        if (key.empty())
        {
            return {};
        }

        const std::type_index type(typeid(T));

        if (auto found = find(type, key))
        {
            return Handle<T>(key, std::static_pointer_cast<Slot<T>>(found));
        }

        auto slot = std::make_shared<Slot<T>>();
        remember(type, key, slot);

        const Steps* steps = loaderOf(type);

        if (!steps)
        {
            slot->state = State::Failed;
            return Handle<T>(key, slot);
        }

        if (steps->mode == Mode::Sync)
        {
            std::any ready = steps->prepare(key);

            slot->asset = std::static_pointer_cast<T>(steps->finish(ready));
            slot->state = slot->asset ? State::Ready : State::Failed;

            return Handle<T>(key, slot);
        }

        // weak slot, work dropped with last handle
        app::TaskExecutor::instance().run(
            [prepare = steps->prepare, key]() { return prepare(key); },
            [finish = steps->finish, watched = std::weak_ptr<Slot<T>>(slot)](std::any ready) {
                const std::shared_ptr<Slot<T>> slot = watched.lock();

                if (!slot)
                {
                    return;
                }

                slot->asset = std::static_pointer_cast<T>(finish(ready));
                slot->state = slot->asset ? State::Ready : State::Failed;
            });

        return Handle<T>(key, slot);
    }

    void forget(const std::string& key);    // next load reads file again
    void clear();

    // keeps cache alive during world rebuild
    using Retained = std::vector<std::shared_ptr<void>>;
    Retained retainAll() const;

    size_t getCount() const { return m_loaders.size(); }

private:
    Registry() = default;
    ~Registry() = default;

    Registry(const Registry&) = delete;
    Registry& operator=(const Registry&) = delete;

    struct Steps {
        std::function<std::any(const std::string&)> prepare;
        std::function<std::shared_ptr<void>(std::any&)> finish;
        Mode mode = Mode::Async;
    };

    const Steps* loaderOf(std::type_index type) const;

    std::shared_ptr<void> find(std::type_index type, const std::string& key) const;
    void remember(std::type_index type, const std::string& key, std::shared_ptr<void> slot);

    std::unordered_map<std::type_index, Steps> m_loaders;
    std::unordered_map<std::type_index, std::unordered_map<std::string, std::weak_ptr<void>>> m_slots;
};

} // namespace assets
} // namespace BulletEngine
