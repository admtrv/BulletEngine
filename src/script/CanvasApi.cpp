/*
 * CanvasApi.cpp
 */

#include "Api.h"
#include "Binding.h"

#include "assets/Registry.h"

#include "render/passes/Canvas.h"
#include "render/Renderer.h"

#include <string>
#include <unordered_map>

namespace BulletEngine {
namespace script {

using BulletRender::render::Canvas;
using BulletRender::render::Font;

template<class T>
static T* find(std::unordered_map<std::string, assets::Handle<T>>& held, const std::string& key)
{
    auto it = held.find(key);

    if (it == held.end())
    {
        it = held.emplace(key, assets::Registry::instance().load<T>(key)).first;
    }

    return it->second.get();
}

void bindCanvas(sol::state& lua, CanvasAssets& assets)
{
    sol::usertype<Canvas> type = lua.new_usertype<Canvas>("Canvas", sol::no_constructor);

    type["rect"] = [](Canvas& canvas, float x, float y, float width, float height, float r, float g, float b, sol::optional<float> a) {
        canvas.addRect({x, y}, {width, height}, {r, g, b, a.value_or(1.0f)});
    };

    type["image"] = [&assets](Canvas& canvas, const std::string& key, float x, float y, float width, float height, sol::optional<float> a) {
        canvas.addImage(find(assets.images, key), {x, y}, {width, height}, {1.0f, 1.0f, 1.0f, a.value_or(1.0f)});
    };

    type["text"] = [&assets](Canvas& canvas, const std::string& key, const std::string& text, float x, float y, float size, float r, float g, float b, sol::optional<float> a) {
        if (Font* font = find(assets.fonts, key))
        {
            canvas.addText(*font, text, {x, y}, size, {r, g, b, a.value_or(1.0f)});
        }
    };

    type["measure"] = [&assets](Canvas&, const std::string& key, const std::string& text, float size) {
        Font* font = find(assets.fonts, key);
        const glm::vec2 measured = font ? Canvas::measureText(*font, text, size) : glm::vec2(0.0f);

        return std::make_tuple(measured.x, measured.y);
    };

    type["size"] = [](Canvas&) {
        const glm::ivec2 viewport = BulletRender::render::Renderer::getViewport();
        return std::make_tuple(float(viewport.x), float(viewport.y));
    };
}

} // namespace script
} // namespace BulletEngine
