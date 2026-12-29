/*
 * Actions.cpp
 */

#include "Editor.h"

#include "imgui.h"
#include "imgui_internal.h"

#include <string>

namespace BulletEngine {
namespace interface {

constexpr ImGuiKeyChord NO_KEYS = ImGuiKey_None;
constexpr ImGuiKeyChord CTRL = ImGuiMod_Ctrl;     // cmd on mac
constexpr ImGuiKeyChord SHIFT = ImGuiMod_Shift;

#ifdef __APPLE__
constexpr ImGuiKeyChord REDO_KEYS = CTRL | SHIFT | ImGuiKey_Z;
constexpr ImGuiKeyChord DELETE_KEYS = CTRL | ImGuiKey_Backspace;     // no delete key on laptops

constexpr const char* REVEAL_NAME = "Show in Finder";
#else
constexpr ImGuiKeyChord REDO_KEYS = CTRL | ImGuiKey_Y;
constexpr ImGuiKeyChord DELETE_KEYS = ImGuiKey_Delete;

constexpr const char* REVEAL_NAME = "Show in File Manager";
#endif

// nameless is separator
const Editor::Actions Editor::PROJECT_ACTIONS = {
    {"Settings", NO_KEYS, &Editor::openSettings},
    {"Build", NO_KEYS, &Editor::openBuild},
    {},
    {"Quit", CTRL | ImGuiKey_Q, &Editor::quit}
};

const Editor::Actions Editor::SCENE_ACTIONS = {
    {"New", CTRL | ImGuiKey_N, &Editor::newScene, &Editor::isEditing},
    {"Open", CTRL | ImGuiKey_O, &Editor::openScene, &Editor::isEditing},
    {},
    {"Save", CTRL | ImGuiKey_S, &Editor::saveCurrentScene, &Editor::isEditing},
    {"Save As", CTRL | SHIFT | ImGuiKey_S, &Editor::saveSceneAs, &Editor::isEditing}
};

const Editor::Actions Editor::EDIT_ACTIONS = {
    {"Undo", CTRL | ImGuiKey_Z, &Editor::undo, &Editor::canUndo},
    {"Redo", REDO_KEYS, &Editor::redo, &Editor::canRedo}
};

const Editor::Actions Editor::PLAY_ACTIONS = {
    {"Play", CTRL | ImGuiKey_P, &Editor::togglePlay}
};

const Editor::Actions Editor::ENTITY_ACTIONS = {
    {"Cut", CTRL | ImGuiKey_X, &Editor::cutSelection, &Editor::hasSelection},
    {"Copy", CTRL | ImGuiKey_C, &Editor::copySelection, &Editor::hasSelection},
    {"Paste", CTRL | ImGuiKey_V, &Editor::pasteClipboard, &Editor::hasClipboard},
    {"Duplicate", CTRL | ImGuiKey_D, &Editor::duplicateSelection, &Editor::hasSelection},
    {"Delete", DELETE_KEYS, &Editor::destroySelection, &Editor::hasSelection}
};

const Editor::Actions Editor::VIEW_ACTIONS = {
    {"Focus", ImGuiKey_F, &Editor::focusSelection, &Editor::hasSelection}
};

const Editor::Actions Editor::GIZMO_ACTIONS = {
    {"Move", ImGuiKey_1, &Editor::setGizmoMode<BulletRender::interface::Gizmo::Mode::Move>},
    {"Rotate", ImGuiKey_2, &Editor::setGizmoMode<BulletRender::interface::Gizmo::Mode::Rotate>},
    {"Scale", ImGuiKey_3, &Editor::setGizmoMode<BulletRender::interface::Gizmo::Mode::Scale>}
};

const Editor::Actions Editor::PREFAB_ACTIONS = {
    {"Save As Prefab", NO_KEYS, &Editor::saveSelectionAsPrefab, &Editor::hasSelection}
};

const Editor::Actions Editor::FOLDER_ACTIONS = {
    {"New Folder", NO_KEYS, &Editor::askNewFolder}
};

const Editor::Actions Editor::ENTRY_ACTIONS = {
    {"Open", NO_KEYS, &Editor::openEntry, &Editor::hasEntry},
    {"Rename", NO_KEYS, &Editor::askEntryRename, &Editor::canChangeEntry},
    {"Delete", DELETE_KEYS, &Editor::askEntryDelete, &Editor::canChangeEntry}
};

const Editor::Actions Editor::REVEAL_ACTIONS = {
    {REVEAL_NAME, NO_KEYS, &Editor::revealEntry}
};

std::string Editor::getKeysText(ImGuiKeyChord keys)
{
    if (keys == NO_KEYS)
    {
        return {};
    }

#ifdef __APPLE__
    const ImGuiKey key = static_cast<ImGuiKey>(keys & ~ImGuiMod_Mask_);
    std::string text;

    // order from apple guidelines
    if (keys & ImGuiMod_Alt)   text += "⌥";
    if (keys & ImGuiMod_Shift) text += "⇧";
    if (keys & ImGuiMod_Ctrl)  text += "⌘";

    return text + (key == ImGuiKey_Backspace ? "⌫" : ImGui::GetKeyName(key));
#else
    return ImGui::GetKeyChordName(keys);
#endif
}

bool Editor::isAvailable(const Action& action) const
{
    return !action.available || (this->*action.available)();
}

void Editor::drawActions(const Actions& actions)
{
    for (const Action& action : actions)
    {
        if (!action.name)
        {
            ImGui::Separator();
        }
        else if (BulletRender::interface::menuItem(action.name, getKeysText(action.keys), isAvailable(action)))
        {
            (this->*action.run)();
        }
    }
}

void Editor::listenActions(const Actions& actions, ImGuiInputFlags route)
{
    // keys belong to form, drag or camera
    if (ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopup) || ImGui::IsAnyMouseDown())
    {
        return;
    }

    for (const Action& action : actions)
    {
        if (action.keys != NO_KEYS && ImGui::Shortcut(action.keys, route) && isAvailable(action))
        {
            (this->*action.run)();
        }
    }
}

} // namespace interface
} // namespace BulletEngine
