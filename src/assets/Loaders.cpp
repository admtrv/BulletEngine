/*
 * Loaders.cpp
 */

#include "Loaders.h"

#include "assets/Registry.h"
#include "audio/Sound.h"
#include "files/FileSystem.h"
#include "script/Script.h"

#include "render/text/FontLoader.h"
#include "render/textures/CubeMapLoader.h"
#include "render/textures/TextureLoader.h"
#include "scene/models/Model.h"
#include "scene/models/ModelLoader.h"

#include <any>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

namespace BulletEngine {
namespace assets {

static std::vector<float> parseNumbers(std::string_view text)
{
    std::vector<float> numbers;

    while (!text.empty())
    {
        const size_t comma = text.find(',');
        const std::string_view piece = text.substr(0, comma);

        numbers.push_back(std::strtof(std::string(piece).c_str(), nullptr));

        if (comma == std::string_view::npos)
        {
            break;
        }

        text.remove_prefix(comma + 1);
    }

    return numbers;
}

static bool startsWith(const std::string& key, const char* prefix)
{
    return key.rfind(prefix, 0) == 0;
}

struct Primitive {
    const char* prefix;
    const char* label;
    size_t arity;     // numbers in key, default size if fewer

    using Model = std::shared_ptr<BulletRender::scene::Model>;

    Model (*build)(const std::vector<float>& args);
    Model (*fallback)();
};

template<class Shape>
static Primitive::Model makeDefault()
{
    return std::make_shared<Shape>();
}

static const Primitive PRIMITIVES[] = {
    {BOX_PREFIX, "Box", 3, [](const std::vector<float>& a) -> Primitive::Model {
        return std::make_shared<BulletRender::scene::Box>(a[0], a[1], a[2]);
    }, makeDefault<BulletRender::scene::Box>},

    {SPHERE_PREFIX, "Sphere", 3, [](const std::vector<float>& a) -> Primitive::Model {
        return std::make_shared<BulletRender::scene::Sphere>(a[0], static_cast<int>(a[1]), static_cast<int>(a[2]));
    }, makeDefault<BulletRender::scene::Sphere>},

    {QUAD_PREFIX, "Quad", 2, [](const std::vector<float>& a) -> Primitive::Model {
        return std::make_shared<BulletRender::scene::Quad>(a[0], a[1]);
    }, makeDefault<BulletRender::scene::Quad>},

    {CIRCLE_PREFIX, "Circle", 2, [](const std::vector<float>& a) -> Primitive::Model {
        return std::make_shared<BulletRender::scene::Circle>(a[0], static_cast<int>(a[1]));
    }, makeDefault<BulletRender::scene::Circle>}
};

static const Primitive* findPrimitive(const std::string& key)
{
    for (const Primitive& primitive : PRIMITIVES)
    {
        if (startsWith(key, primitive.prefix))
        {
            return &primitive;
        }
    }

    return nullptr;
}

std::string materialKey(const std::string& modelKey)
{
    return std::filesystem::path(modelKey).replace_extension(".mtl").generic_string();
}

template<class Decode>
static auto readAsset(const std::string& key, Decode decode) -> std::invoke_result_t<Decode, const std::vector<unsigned char>&>
{
    const std::optional<std::vector<unsigned char>> bytes = files::FileSystem::instance().read(key);

    if (!bytes)
    {
        std::cerr << "file missing: " << key << '\n';
        return {};
    }

    return decode(*bytes);
}

static BulletRender::render::TexturePixels readTexture(const std::string& key)
{
    return readAsset(key, [&key](const auto& bytes) { return BulletRender::render::TextureLoader::decode(bytes, key); });
}

static std::vector<BulletRender::scene::MeshData> readModel(const std::string& key)
{
    // no file behind primitive
    if (findPrimitive(key))
    {
        return {};
    }

    return readAsset(key, [&key](const std::vector<unsigned char>& bytes) {
        const std::string materials = files::FileSystem::instance().readText(materialKey(key)).value_or("");
        return BulletRender::scene::ModelLoader::decode({bytes.begin(), bytes.end()}, materials, key);
    });
}

static std::shared_ptr<BulletRender::scene::Model> buildModel(const std::string& path, const std::vector<BulletRender::scene::MeshData>& meshes)
{
    const Primitive* primitive = findPrimitive(path);

    if (!primitive)
    {
        return BulletRender::scene::ModelLoader::upload(meshes, path);
    }

    const std::vector<float> args = parseNumbers(std::string_view(path).substr(std::string_view(primitive->prefix).size()));

    // too few numbers, default size
    const Primitive::Model model = args.size() >= primitive->arity ? primitive->build(args) : primitive->fallback();
    model->setName(path);

    return model;
}

static std::shared_ptr<BulletRender::render::TexturePixels> keepPixels(BulletRender::render::TexturePixels& pixels)
{
    if (pixels.empty())
    {
        return nullptr;
    }

    return std::make_shared<BulletRender::render::TexturePixels>(std::move(pixels));
}

static std::shared_ptr<script::Script> loadScript(const std::string& key)
{
    std::optional<std::string> text = files::FileSystem::instance().readText(key);

    if (!text)
    {
        std::cerr << "script load failed: " << key << '\n';
        return nullptr;
    }

    return std::make_shared<script::Script>(script::Script{std::move(*text)});
}

// trimmed, equal proportions share model
std::string quadKey(const glm::vec2& size)
{
    char key[64];
    std::snprintf(key, sizeof(key), "%s%.4f,%.4f", QUAD_PREFIX, size.x, size.y);

    return key;
}

std::string toLabel(const std::string& key)
{
    if (key.empty())
    {
        return "None";
    }

    if (const Primitive* primitive = findPrimitive(key))
    {
        return primitive->label;
    }

    const size_t slash = key.find_last_of("/\\");
    return slash == std::string::npos ? key : key.substr(slash + 1);
}

void registerLoaders()
{
    Registry& registry = Registry::instance();

    registry.setLoader<BulletRender::scene::Model>(
        [](const std::string& key) { return std::any(std::make_pair(key, readModel(key))); },
        [](std::any& ready) {
            auto& [path, meshes] = std::any_cast<std::pair<std::string, std::vector<BulletRender::scene::MeshData>>&>(ready);
            return buildModel(path, meshes);
        });

    registry.setLoader<BulletRender::render::Texture2D>(
        [](const std::string& key) { return std::any(readTexture(key)); },
        [](std::any& ready) { return BulletRender::render::TextureLoader::upload(std::any_cast<BulletRender::render::TexturePixels&>(ready)); });

    // uploaded as part of cubemap
    registry.setLoader<BulletRender::render::TexturePixels>(
        [](const std::string& key) { return std::any(readTexture(key)); },
        [](std::any& ready) { return keepPixels(std::any_cast<BulletRender::render::TexturePixels&>(ready)); });

    registry.setLoader<BulletRender::render::Font>(
        [](const std::string& key) { return std::any(readAsset(key, [](const auto& bytes) { return bytes; })); },
        [](std::any& ready) { return BulletRender::render::FontLoader::upload(std::move(std::any_cast<std::vector<unsigned char>&>(ready))); });

    // cross layout only
    registry.setLoader<BulletRender::render::CubeMap>(
        [](const std::string& key) { return std::any(readAsset(key, [&key](const auto& bytes) { return BulletRender::render::CubeMapLoader::decodeCross(bytes, key); })); },
        [](std::any& ready) { return BulletRender::render::CubeMapLoader::upload(std::any_cast<BulletRender::render::CubeMapPixels&>(ready)); });

    registry.setLoader<audio::Sound>(
        [](const std::string& key) { return std::any(readAsset(key, [&key](const auto& bytes) { return audio::loadSound(bytes, key); })); },
        [](std::any& ready) { return std::any_cast<std::shared_ptr<audio::Sound>&>(ready); });

    // sync, script needed same frame
    registry.setLoader<script::Script>(loadScript, Registry::Mode::Sync);
}

} // namespace assets
} // namespace BulletEngine
