/*
 * History.h
 */

#pragma once

#include "scene/Archive.h"

#include <cstddef>
#include <deque>
#include <optional>
#include <string>

namespace BulletEngine {
namespace interface {

// scene states for undo
class History {
public:
    void reset(scene::Node state);      // counts as saved
    void record(scene::Node state);     // same state skipped

    // true if current state changed
    bool relocate(const std::string& from, const std::string& to);

    bool undo();
    bool redo();

    bool canUndo() const { return m_current > 0; }
    bool canRedo() const { return m_current + 1 < m_states.size(); }

    const scene::Node& getState() const { return m_states[m_current]; }

    void setSaved(bool saved) { m_saved = saved ? std::optional(m_current) : std::nullopt; }
    bool isSaved() const { return m_saved == m_current; }

private:
    std::deque<scene::Node> m_states;
    size_t m_current = 0;
    std::optional<size_t> m_saved;     // empty if state is gone
};

} // namespace interface
} // namespace BulletEngine
