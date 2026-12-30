/*
 * Editor.h
 */

#pragma once

#include "app/View.h"
#include "ecs/Ecs.h"
#include "ecs/systems/DebugDrawSystem.h"
#include "ecs/systems/PhysicsSystem.h"
#include "scene/SceneController.h"

#include "interface/History.h"
#include "interface/elements/Gizmo.h"
#include "interface/elements/TreeView.h"
#include "interface/elements/Widgets.h"
#include "project/Settings.h"
#include "reflect/Value.h"
#include "scene/Archive.h"
#include "render/Picker.h"
#include "render/buffers/FrameBuffer.h"
#include "render/passes/RenderPass.h"
#include "render/Shader.h"
#include "scene/Camera.h"
#include "scene/Flight.h"
#include "scene/Scene.h"

#include "imgui.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <functional>
#include <initializer_list>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace BulletEngine {

// fwd
namespace reflect { class Type; class Field; }
namespace project { struct Entry; }

namespace interface {

// panel titles, also dock layout keys
constexpr const char* HIERARCHY_PANEL = "Hierarchy";
constexpr const char* INSPECTOR_PANEL = "Inspector";
constexpr const char* SCENE_PANEL = "Scene";
constexpr const char* GAME_PANEL = "Game";
constexpr const char* CONSOLE_PANEL = "Console";
constexpr const char* EXPLORER_PANEL = "Explorer";

// drag payload types
constexpr const char* ASSET_DRAG_TYPE = "BE_ASSET";
constexpr const char* FOLDER_DRAG_TYPE = "BE_FOLDER";

constexpr const char* SCENE_DEFAULT_NAME = "NewScene";

enum class Mode {
    Edit,
    Play     // changes dropped on stop
};

using ModeListener = std::function<void(Mode)>;     // after mode change

enum class Preset {
    Cube,
    Sphere,
    Model,

    Square,
    Circle,
    Sprite,

    Empty
};

inline std::string toString(Preset preset)
{
    switch (preset)
    {
        case Preset::Cube:   return "Cube";
        case Preset::Sphere: return "Sphere";
        case Preset::Model:  return "Model";
        case Preset::Square: return "Square";
        case Preset::Circle: return "Circle";
        case Preset::Sprite: return "Sprite";
        default:             return "Empty";
    }
}

// editor camera
inline constexpr float EDITOR_CAMERA_FAR = 40.0f;

// ground fade, share of camera far plane
inline constexpr float GROUND_FADE_START = 0.7f;
inline constexpr float GROUND_FADE_END = 1.0f;

class Editor {
public:
    Editor(ecs::World& world, BulletRender::scene::Scene& drawn, scene::SceneController& scenes, ecs::systems::PhysicsSystem& physics, ecs::systems::DebugDrawSystem& debugDraw);

    void draw();
    void beforeFrame();     // between frames, needs imgui context
    void renderViews();

    // passes hidden in other view
    void addEditorPass(std::shared_ptr<BulletRender::render::IRenderPass> pass, const char* name) { m_editorPasses.push_back({std::move(pass), name, true}); }
    void addGamePass(std::shared_ptr<BulletRender::render::IRenderPass> pass) { m_gamePasses.push_back(std::move(pass)); }

    // scenes
    void openMainScene();

    // play mode
    bool isPlaying() const { return m_mode == Mode::Play; }
    void stopPlay() { setMode(Mode::Edit); }
    void addModeListener(ModeListener listener) { m_modeListeners.push_back(std::move(listener)); }

    BulletRender::scene::Camera& getCamera();
    bool isFlatView() const { return m_flatView; }
    bool isSceneFocused() const { return m_sceneFocused; }
    app::View getGameView() const { return {m_gameOrigin, glm::ivec2(m_gameSize)}; }

    std::vector<ecs::Entity> getSelectedEntities() const;     // with children
    void drawGizmo();

private:
    // layout
    void restoreLayout();     // before first frame
    void drawDockSpace();
    void buildLayout(unsigned dockId);

    // panels
    void openPanel(bool& shown, const char* name);
    void savePrefab(ecs::Entity entity);
    void drawDebugMenu();
    void drawEditorMenu();
    void setMode(Mode mode);
    void togglePlay();
    void drawPlayBar();
    void drawMenuBar();
    void drawViewButtons();

    template <BulletRender::interface::Gizmo::Mode mode>
    void setGizmoMode() { m_gizmo.setMode(mode); }

    void editSelection();
    void grabSelection(const BulletRender::interface::Gizmo::View& view);
    BulletRender::scene::Transform* getSelectedTransform() const;
    void focusSelection();
    void drawScene();
    void drawGame();
    void drawHierarchy();
    void drawPresetMenu(const char* label, std::initializer_list<Preset> presets);
    void drawEntityNode(ecs::Entity entity, bool last, int depth);
    void acceptPrefabDrop(ecs::Entity parent);
    void drawInspector();
    void drawAddMenu();
    void drawConsole();
    void drawExplorer();
    bool drawField(const reflect::Field& field, void* instance, const char* name = nullptr);
    bool drawAxes(const reflect::Field* const axes[3], void* instance);

    template<class F>
    bool drawRange(F fields, size_t count, void* instance, const char* first = nullptr);     // fields by value or pointer

    bool drawFields(const reflect::Type& type, void* instance, bool splitOwn = false, const char* first = nullptr);
    bool drawAsset(const char* label, std::string& key, BulletRender::interface::AssetFieldState& slot);     // project files only
    bool drawValue(const reflect::Field& field, void* instance, const char* name);
    bool drawObjectType(const reflect::Field& field, void* instance, const reflect::Type* current);

    using ValueMap = std::unordered_map<std::string, reflect::Value>;
    void collectValues(const reflect::Type& type, const void* instance, ValueMap& out) const;
    void applyValues(const reflect::Type& type, void* instance, const ValueMap& values) const;

    // actions, for menus and keys
    struct Action {
        const char* name = nullptr;
        ImGuiKeyChord keys = ImGuiKey_None;
        void (Editor::* run)() = nullptr;
        bool (Editor::* available)() const = nullptr;     // null is always
    };

    using Actions = std::vector<Action>;

    static const Actions PROJECT_ACTIONS;
    static const Actions SCENE_ACTIONS;
    static const Actions EDIT_ACTIONS;
    static const Actions PLAY_ACTIONS;
    static const Actions ENTITY_ACTIONS;     // on selected entity
    static const Actions VIEW_ACTIONS;
    static const Actions GIZMO_ACTIONS;      // in order of modes
    static const Actions PREFAB_ACTIONS;
    static const Actions FOLDER_ACTIONS;
    static const Actions ENTRY_ACTIONS;      // on selected file
    static const Actions REVEAL_ACTIONS;

    static std::string getKeysText(ImGuiKeyChord keys);
    bool isAvailable(const Action& action) const;
    void drawActions(const Actions& actions);
    void listenActions(const Actions& actions, ImGuiInputFlags route = ImGuiInputFlags_RouteFocused);     // focused panel only

    // scene file
    void newScene();
    void openScene();
    void saveCurrentScene();
    void saveSceneAs();
    void saveScene(const std::string& key);
    void requestScene(const std::string& key);
    void openSceneBrowser(BulletRender::interface::BrowserMode mode);
    void drawSceneBrowser();

    // asks about unsaved scene first
    void leaveScene(std::function<void()> next);
    void drawUnsaved();
    void quit();

    // history
    void recordEdits();
    void restoreScene(const std::string& key);
    void undo();
    void redo();
    bool isEditing() const { return !isPlaying(); }
    bool canUndo() const { return isEditing() && m_history.canUndo(); }
    bool canRedo() const { return isEditing() && m_history.canRedo(); }

    // project forms
    void openForm(bool& open);
    void openSettings() { openForm(m_settingsOpen); }
    void openBuild() { openForm(m_buildOpen); }
    void closeForms();
    void drawSettings();
    void drawBuild();
    void applySettings();

    // entities
    ecs::Entity spawnEntity(Preset preset);
    ecs::Entity spawnPrefab(const std::string& key, ecs::Entity parent);
    void createEntity(Preset preset);
    void fillNewScene();
    void destroyEntity(ecs::Entity entity);
    void destroySubtree(ecs::Entity entity);
    void addComponent(ecs::Entity entity, const reflect::Type& type);
    void removeComponent(ecs::Entity entity, std::type_index type);
    void applyCommands();
    void syncBody(ecs::Entity entity);
    void syncCollider(ecs::Entity entity);

    // selection, with children
    bool hasSelection() const { return m_world.isAlive(m_selection); }
    scene::Node getSelectionTree() const;
    void pasteEntities(scene::Node entities);     // beside selection
    void cutSelection();
    void copySelection() { m_clipboard = getSelectionTree(); }
    void pasteClipboard() { pasteEntities(m_clipboard); }
    bool hasClipboard() const { return !m_clipboard.isEmpty(); }
    void duplicateSelection() { pasteEntities(getSelectionTree()); }
    void destroySelection() { destroyEntity(m_selection); }
    void saveSelectionAsPrefab() { m_pendingPrefab = m_selection; }

    // explorer
    void drawEntry(const project::Entry& entry, bool last);
    void acceptEntryDrop(const std::string& folder);
    void drawEntryForms();
    void applyEntryCommands();
    void followEntry(const std::string& from, const std::string& to);     // after move on disk
    void forgetEntry(const std::string& key);                             // after delete from disk

    bool hasEntry() const { return !m_explorerSelection.empty(); }
    bool canChangeEntry() const;
    bool isEntryFolder() const;
    std::string getEntryFolder() const;     // selected or parent
    void drawEntryMenu();
    void openEntry();
    void toggleEntry(const std::string& folder);
    void revealEntry();
    void askNewFolder();
    void askEntryRename();
    void askEntryDelete() { m_entryDelete = m_explorerSelection; }

    ecs::World& m_world;
    BulletRender::scene::Scene& m_drawn;     // rebuilt from world every frame
    scene::SceneController& m_scenes;
    ecs::systems::PhysicsSystem& m_physics;
    ecs::systems::DebugDrawSystem& m_debugDraw;
    ecs::Entity m_selection = ecs::INVALID_ENTITY;

    BulletRender::interface::TreeView m_tree;
    BulletRender::interface::TreeView m_explorerTree;

    Mode m_mode = Mode::Edit;
    std::vector<ModeListener> m_modeListeners;
    scene::Node m_clipboard;       // outlives scene
    std::string m_editedScene;     // key before play

    History m_history;
    bool m_edited = false;             // recorded next frame
    std::function<void()> m_leave;     // waits for answer

    BulletRender::interface::BrowserState m_sceneBrowser{.extensions = {scene::SCENE_EXTENSION}};

    // project forms, one at time
    project::Settings m_settings;     // edited copy
    bool m_settingsEdited = false;
    bool m_settingsOpen = false;
    bool m_buildOpen = false;
    BulletRender::interface::AssetFieldState m_iconSlot{.browser = {.title = "Choose Icon", .extensions = {".png", ".jpg", ".jpeg"}}};
    BulletRender::interface::AssetFieldState m_mainSceneSlot{.browser = {.title = "Choose Scene", .extensions = {scene::SCENE_EXTENSION}}};

    std::unordered_map<std::string, BulletRender::interface::AssetFieldState> m_assetPaths;

    // queued, applied after world walk
    std::vector<Preset> m_pendingCreate;
    std::vector<std::pair<std::string, ecs::Entity>> m_pendingInstance;     // prefab, parent
    std::vector<std::pair<scene::Node, ecs::Entity>> m_pendingPaste;        // entities, parent
    std::vector<ecs::Entity> m_pendingDestroy;
    ecs::Entity m_pendingPrefab = ecs::INVALID_ENTITY;
    std::vector<std::pair<ecs::Entity, const reflect::Type*>> m_pendingAdd;
    std::vector<std::pair<ecs::Entity, std::type_index>> m_pendingRemove;
    bool m_pendingClear = false;

    bool m_showScene = true;
    bool m_showGame = true;
    bool m_showHierarchy = true;
    bool m_showInspector = true;
    bool m_showConsole = true;
    bool m_showExplorer = true;

    // explorer
    std::unordered_set<std::string> m_opened;
    std::string m_explorerSelection;

    struct Move {
        std::string key;
        std::string folder;
        std::string name;
    };

    Move m_pendingMove;
    std::string m_entryName;          // typed in form
    std::string m_entryExtension;     // kept by rename
    bool m_renameOpen = false;
    bool m_folderOpen = false;
    std::string m_entryDelete;        // waits for answer
    std::string m_pendingDelete;

    std::string m_consoleText;
    uint32_t m_consoleRevision = 0;
    bool m_consoleTail = true;     // scroll to end on new lines

    const char* m_focusPanel = nullptr;
    const reflect::Type* m_focusComponent = nullptr;

    bool m_prepared = false;

    // layout, kept between runs
    struct Panel {
        const char* name;
        bool Editor::* shown;
    };

    static const Panel PANELS[];

    std::string m_layoutPath;     // imgui holds pointer
    bool m_layoutReset = false;

    struct EditorPass {
        std::shared_ptr<BulletRender::render::IRenderPass> pass;
        const char* name = nullptr;     // null hides from menu
        bool shown = true;
    };

    std::vector<EditorPass> m_editorPasses;
    std::vector<std::shared_ptr<BulletRender::render::IRenderPass>> m_gamePasses;

    std::unique_ptr<BulletRender::render::FrameBuffer> m_sceneView;
    std::unique_ptr<BulletRender::render::FrameBuffer> m_gameView;
    glm::vec2 m_sceneSize{0.0f, 0.0f};
    glm::vec2 m_gameSize{0.0f, 0.0f};
    glm::vec2 m_gameOrigin{0.0f, 0.0f};

    bool m_sceneFocused = false;

    BulletRender::render::Picker m_picker;
    BulletRender::interface::Gizmo m_gizmo;
    BulletRender::scene::Flight m_flight;

    std::unique_ptr<BulletRender::scene::FlyCamera> m_camera;
    std::unique_ptr<BulletRender::scene::PanCamera> m_flatCamera;
    bool m_flatView = false;
};

} // namespace interface
} // namespace BulletEngine
