/*
 * History.cpp
 */

#include "History.h"

#include "project/References.h"

#include <utility>

namespace BulletEngine {
namespace interface {

constexpr size_t HISTORY_LIMIT = 100;

void History::reset(scene::Node state)
{
    m_states.clear();
    m_states.push_back(std::move(state));

    m_current = 0;
    setSaved(true);
}

void History::record(scene::Node state)
{
    if (state == getState())
    {
        return;
    }

    // new edit drops redo
    m_states.resize(m_current + 1);

    if (m_saved > m_current)
    {
        m_saved.reset();
    }

    m_states.push_back(std::move(state));
    m_current++;

    if (m_states.size() <= HISTORY_LIMIT)
    {
        return;
    }

    m_states.pop_front();
    m_current--;

    if (m_saved)
    {
        m_saved = *m_saved > 0 ? std::optional(*m_saved - 1) : std::nullopt;
    }
}

bool History::relocate(const std::string& from, const std::string& to)
{
    bool changed = false;

    for (size_t i = 0; i < m_states.size(); i++)
    {
        changed |= project::relocate(m_states[i], from, to) && i == m_current;
    }

    return changed;
}

bool History::undo()
{
    if (!canUndo())
    {
        return false;
    }

    m_current--;
    return true;
}

bool History::redo()
{
    if (!canRedo())
    {
        return false;
    }

    m_current++;
    return true;
}

} // namespace interface
} // namespace BulletEngine
