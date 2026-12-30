/*
 * Binding.cpp
 */

#include "Binding.h"

#include "reflect/Annotations.h"
#include "reflect/Registry.h"
#include "scene/Archive.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>

namespace BulletEngine {
namespace script {

static sol::object toLua(const reflect::Value& value, const reflect::Field& field, sol::state_view lua)
{
    if (field.isEnum())
    {
        return sol::make_object(lua, field.getOptions().at(value.get<int>()));
    }

    switch (value.getType())
    {
        case reflect::ValueType::Bool:   return sol::make_object(lua, value.get<bool>());
        case reflect::ValueType::Int:    return sol::make_object(lua, value.get<int>());
        case reflect::ValueType::Float:  return sol::make_object(lua, value.get<float>());
        case reflect::ValueType::String: return sol::make_object(lua, value.get<std::string>());
        case reflect::ValueType::Vec2:   return sol::make_object(lua, value.get<glm::vec2>());
        case reflect::ValueType::Vec3:   return sol::make_object(lua, value.get<glm::vec3>());
        case reflect::ValueType::Vec4:   return sol::make_object(lua, value.get<glm::vec4>());
        case reflect::ValueType::Quat:   return sol::make_object(lua, value.get<glm::quat>());
        default:                         return sol::lua_nil;
    }
}

[[noreturn]] static void raise(lua_State* state, const std::string& message)
{
    luaL_where(state, 1);   // file and line

    throw sol::error(sol::detail::direct_error, sol::stack::pop<std::string>(state) + message);
}

[[noreturn]] static void fail(const sol::object& object, const std::string& field, const std::string& wanted)
{
    raise(object.lua_state(), "field " + field + " expects " + wanted);
}

static const reflect::Field& findField(const reflect::Type& type, const std::string& name, lua_State* state)
{
    const reflect::Field* field = type.findField(name);

    if (!field)
    {
        raise(state, type.getName() + " has no field " + name);
    }

    return *field;
}

static std::string join(const std::vector<std::string>& names)
{
    std::string line;

    for (const std::string& name : names)
    {
        line += line.empty() ? name : ", " + name;
    }

    return line;
}

template<class T>
static T expect(const sol::object& object, const std::string& field, const char* wanted)
{
    if (!object.is<T>())
    {
        fail(object, field, wanted);
    }

    return object.as<T>();
}

static size_t choose(const sol::object& object, const std::string& field, const std::vector<std::string>& names)
{
    const auto name = object.is<std::string>() ? std::find(names.begin(), names.end(), object.as<std::string>()) : names.end();

    if (name == names.end())
    {
        fail(object, field, join(names));
    }

    return name - names.begin();
}

static reflect::Value fromLua(const sol::object& object, const reflect::Field& field)
{
    const std::string& name = field.getName();

    if (field.isEnum())
    {
        return static_cast<int>(choose(object, name, field.getOptions()));
    }

    switch (field.getType())
    {
        case reflect::ValueType::Bool:   return expect<bool>(object, name, "boolean");
        case reflect::ValueType::Int:    return expect<int>(object, name, "integer");
        case reflect::ValueType::Float:  return expect<float>(object, name, "number");
        case reflect::ValueType::String: return expect<std::string>(object, name, "string");
        case reflect::ValueType::Vec2:   return expect<glm::vec2>(object, name, "Vector2");
        case reflect::ValueType::Vec3:   return expect<glm::vec3>(object, name, "Vector3");
        case reflect::ValueType::Vec4:   return expect<glm::vec4>(object, name, "Vector4");
        case reflect::ValueType::Quat:   return expect<glm::quat>(object, name, "Quaternion");
        default:                         return {};
    }
}

static const reflect::Type& kindFromLua(const sol::object& object, const reflect::Field& field)
{
    const std::vector<const reflect::Type*> kinds = reflect::Registry::instance().getDerived(*field.getBaseType());
    std::vector<std::string> names;

    for (const reflect::Type* kind : kinds)
    {
        names.push_back(kind->getName());
    }

    return *kinds[choose(object, field.getName(), names)];
}

// lookup on every access, entity may die under handle
void* Handle::resolve(const reflect::Type*& outType) const
{
    outType = nullptr;

    if (!world || !type)
    {
        return nullptr;
    }

    void* instance = nullptr;

    for (const std::unique_ptr<ecs::Component>& component : world->getComponents(entity))
    {
        if (std::type_index(typeid(*component)) == type->getIndex())
        {
            instance = component.get();
            break;
        }
    }

    if (!instance)
    {
        return nullptr;
    }

    const reflect::Type* found = type;

    for (const std::string& step : path)
    {
        const reflect::Field* field = found->findField(step);

        if (!field || field->getKind() != reflect::FieldKind::Object)
        {
            return nullptr;
        }

        instance = field->resolve(instance, &found);

        // object field may be empty
        if (!instance)
        {
            return nullptr;
        }
    }

    outType = found;
    return instance;
}

bool Handle::exists() const
{
    const reflect::Type* found = nullptr;
    return resolve(found) != nullptr;
}

sol::object Handle::get(const std::string& name, sol::this_state state) const
{
    const reflect::Type* found = nullptr;
    void* instance = resolve(found);

    if (!instance)
    {
        return sol::lua_nil;
    }

    const reflect::Field& field = findField(*found, name, state);

    if (field.getKind() == reflect::FieldKind::Object)
    {
        Handle nested{world, entity, type, path};
        nested.path.push_back(name);

        return nested.exists() ? sol::make_object(state, nested) : sol::lua_nil;
    }

    return toLua(field.get(instance), field, state);
}

void Handle::set(const std::string& name, const sol::object& value)
{
    const reflect::Type* found = nullptr;
    void* instance = resolve(found);

    if (!instance)
    {
        return;
    }

    const reflect::Field& field = findField(*found, name, value.lua_state());

    const bool object = field.getKind() == reflect::FieldKind::Object;
    const bool writable = object ? field.isBuildable() : !field.isReadOnly() && !field.has<reflect::ReadOnly>();

    if (!writable)
    {
        raise(value.lua_state(), "field " + name + " is read only");
    }

    if (object)
    {
        field.build(instance, kindFromLua(value, field));
        return;
    }

    field.set(instance, fromLua(value, field));
}

// zero stays zero
template<class V>
static V toUnit(const V& vector)
{
    const float length = glm::length(vector);
    return length > 0.0f ? vector / length : vector;
}

template<class V>
static void bindArithmetic(sol::usertype<V>& type)
{
    type[sol::meta_function::addition] = [](const V& a, const V& b) { return a + b; };
    type[sol::meta_function::subtraction] = [](const V& a, const V& b) { return a - b; };
    type[sol::meta_function::unary_minus] = [](const V& a) { return -a; };
    type[sol::meta_function::division] = [](const V& a, float b) { return a / b; };

    type[sol::meta_function::multiplication] = sol::overload(
        [](const V& a, float b) { return a * b; },
        [](float a, const V& b) { return a * b; },
        [](const V& a, const V& b) { return a * b; });

    type[sol::meta_function::to_string] = [](const V& a) { return scene::toText(a); };

    type["length"] = [](const V& a) { return glm::length(a); };
    type["dot"] = [](const V& a, const V& b) { return glm::dot(a, b); };

    type["normalize"] = &toUnit<V>;
}

static void bindVectors(sol::state& lua)
{
    auto vector2 = bindType<glm::vec2>(lua, "Vector2",
        sol::constructors<glm::vec2(), glm::vec2(float, float)>(),
        "x", &glm::vec2::x,
        "y", &glm::vec2::y);

    auto vector3 = bindType<glm::vec3>(lua, "Vector3",
        sol::constructors<glm::vec3(), glm::vec3(float, float, float)>(),
        "x", &glm::vec3::x,
        "y", &glm::vec3::y,
        "z", &glm::vec3::z,
        "cross", [](const glm::vec3& a, const glm::vec3& b) { return glm::cross(a, b); });

    auto vector4 = bindType<glm::vec4>(lua, "Vector4",
        sol::constructors<glm::vec4(), glm::vec4(float, float, float, float)>(),
        "x", &glm::vec4::x,
        "y", &glm::vec4::y,
        "z", &glm::vec4::z,
        "w", &glm::vec4::w);

    bindArithmetic(vector2);
    bindArithmetic(vector3);
    bindArithmetic(vector4);
}

static void bindQuaternion(sol::state& lua)
{
    bindType<glm::quat>(lua, "Quaternion",
        sol::constructors<glm::quat(), glm::quat(float, float, float, float)>(),
        "w", &glm::quat::w,
        "x", &glm::quat::x,
        "y", &glm::quat::y,
        "z", &glm::quat::z,
        "fromAxisAngle", [](const glm::vec3& axis, float angle) { return glm::angleAxis(angle, toUnit(axis)); },
        sol::meta_function::multiplication, sol::overload(
            [](const glm::quat& a, const glm::quat& b) { return a * b; },
            [](const glm::quat& a, const glm::vec3& b) { return a * b; }),
        sol::meta_function::to_string, [](const glm::quat& a) { return scene::toText(a); });
}

void bindTypes(sol::state& lua)
{
    bindVectors(lua);
    bindQuaternion(lua);

    bindType<Handle>(lua, "Component",
        sol::meta_function::index, &Handle::get,
        sol::meta_function::new_index, &Handle::set);

    bindType<ScriptTexture>(lua, "Texture", sol::no_constructor,
        "key", sol::property(&ScriptTexture::getKey),
        "ready", sol::property(&ScriptTexture::isReady));
}

} // namespace script
} // namespace BulletEngine
