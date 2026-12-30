/*
 * Binding.h
 */

#pragma once

#include "Sol.h"

#include "assets/Handle.h"
#include "ecs/Ecs.h"
#include "reflect/Type.h"
#include "reflect/Value.h"

#include "render/text/Font.h"
#include "render/textures/Texture2D.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace BulletEngine {
namespace script {

// component handle, fields through reflection
struct Handle {
    ecs::World* world = nullptr;
    ecs::Entity entity = ecs::INVALID_ENTITY;
    const reflect::Type* type = nullptr;
    std::vector<std::string> path;     // field path from component

    bool exists() const;

    sol::object get(const std::string& name, sol::this_state state) const;
    void set(const std::string& name, const sol::object& value);

private:
    void* resolve(const reflect::Type*& outType) const;
};

// keeps texture in cache
struct ScriptTexture {
    assets::Handle<BulletRender::render::Texture2D> texture;

    const std::string& getKey() const { return texture.getKey(); }
    bool isReady() const { return texture.isValid(); }
};

// held between frames
struct CanvasAssets {
    std::unordered_map<std::string, assets::Handle<BulletRender::render::Font>> fonts;
    std::unordered_map<std::string, assets::Handle<BulletRender::render::Texture2D>> images;
};

void bindTypes(sol::state& lua);

} // namespace script
} // namespace BulletEngine
