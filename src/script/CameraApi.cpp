/*
 * CameraApi.cpp
 */

#include "Api.h"

#include "app/View.h"
#include "ecs/systems/RenderSystem.h"

#include "scene/Camera.h"

#include <optional>
#include <tuple>

namespace BulletEngine {
namespace script {

// empty without camera or picture
static std::optional<BulletRender::scene::StaticCamera> findCamera(ecs::World& world, const app::View& view)
{
    return view.size.x > 0 && view.size.y > 0 ? ecs::systems::RenderSystem::makeCamera(world) : std::nullopt;
}

void bindCamera(sol::state& lua, ecs::World& world, const app::View& view)
{
    using Point = sol::optional<glm::vec3>;
    using Pixel = sol::optional<float>;

    sol::table table = lua.create_named_table("camera");

    table["ray"] = [&world, &view](float x, float y) -> std::tuple<Point, Point> {
        const auto camera = findCamera(world, view);

        if (!camera)
        {
            return {};
        }

        const BulletRender::scene::Ray ray = camera->getRay({x, y}, view.size);
        return {ray.origin, ray.direction};
    };

    table["project"] = [&world, &view](const glm::vec3& point) -> std::tuple<Pixel, Pixel> {
        const auto camera = findCamera(world, view);
        const auto pixel = camera ? camera->project(point, view.size) : std::nullopt;

        if (!pixel)
        {
            return {};
        }

        return {pixel->x, pixel->y};
    };
}

} // namespace script
} // namespace BulletEngine
