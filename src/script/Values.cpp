/*
 * Values.cpp
 */

#include "Values.h"

#include <charconv>
#include <format>
#include <stdexcept>
#include <string>
#include <string_view>

namespace BulletEngine {
namespace script {

constexpr int MAX_DEPTH = 32;     // table may hold itself

constexpr const char* VECTOR2 = "Vector2 ";
constexpr const char* VECTOR3 = "Vector3 ";
constexpr const char* VECTOR4 = "Vector4 ";
constexpr const char* QUATERNION = "Quaternion ";

// text

// line and colon split tree
static std::string quote(std::string_view text)
{
    std::string quoted = "\"";

    for (const char c : text)
    {
        switch (c)
        {
            case '\\': quoted += "\\\\"; break;
            case '\n': quoted += "\\n"; break;
            case ':':  quoted += "\\c"; break;
            default:   quoted += c; break;
        }
    }

    return quoted + '"';
}

static std::string unquote(std::string_view quoted)
{
    if (quoted.size() < 2 || !quoted.ends_with('"'))
    {
        throw std::runtime_error("broken string " + std::string(quoted));
    }

    const std::string_view inner = quoted.substr(1, quoted.size() - 2);
    std::string text;

    for (size_t i = 0; i < inner.size(); i++)
    {
        if (inner[i] != '\\' || i + 1 == inner.size())
        {
            text += inner[i];
            continue;
        }

        const char mark = inner[++i];
        text += mark == 'n' ? '\n' : mark == 'c' ? ':' : mark;
    }

    return text;
}

// 1 is integer, 1.0 is not
static std::string numberToText(const sol::object& value)
{
    if (value.is<lua_Integer>())
    {
        return std::to_string(value.as<lua_Integer>());
    }

    const std::string text = std::format("{}", value.as<double>());
    return text.find_first_not_of("-0123456789") == std::string::npos ? text + ".0" : text;
}

template<class T>
static bool parse(std::string_view text, T& out)
{
    const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), out);
    return error == std::errc{} && end == text.data() + text.size();
}

static sol::object numberFromText(std::string_view text, sol::state_view lua)
{
    if (lua_Integer whole = 0; parse(text, whole))
    {
        return sol::make_object(lua, whole);
    }

    if (double fraction = 0.0; parse(text, fraction))
    {
        return sol::make_object(lua, fraction);
    }

    throw std::runtime_error("broken value " + std::string(text));
}

template<class V>
static bool writeVector(scene::Node& node, const sol::object& value, const std::string& name)
{
    if (!value.is<V>())
    {
        return false;
    }

    node.setValue(name + scene::toText(value.as<V>()));
    return true;
}

template<class V>
static bool readVector(std::string_view text, std::string_view name, sol::object& out, sol::state_view lua)
{
    V vector;

    if (!text.starts_with(name) || !scene::fromText(std::string(text.substr(name.size())), vector))
    {
        return false;
    }

    out = sol::make_object(lua, vector);
    return true;
}

// tree

static std::string keyToText(const sol::object& key, sol::this_state state)
{
    switch (key.get_type())
    {
        case sol::type::string: return quote(key.as<std::string_view>());
        case sol::type::number: return numberToText(key);
        default:                raise(state, "table key expects string or number");
    }
}

static sol::object keyFromText(std::string_view text, sol::state_view lua)
{
    // lua refuses such key
    if (text.ends_with("nan"))
    {
        throw std::runtime_error("broken key " + std::string(text));
    }

    return text.starts_with('"') ? sol::make_object(lua, unquote(text)) : numberFromText(text, lua);
}

static void write(scene::Node& node, const sol::object& value, sol::this_state state, int depth)
{
    if (depth > MAX_DEPTH)
    {
        raise(state, "table is nested too deep");
    }

    switch (value.get_type())
    {
        case sol::type::boolean: node.setValue(scene::toText(value.as<bool>())); return;
        case sol::type::number:  node.setValue(numberToText(value)); return;
        case sol::type::string:  node.setValue(quote(value.as<std::string_view>())); return;

        case sol::type::table:
            for (const auto& [key, item] : value.as<sol::table>())
            {
                write(node.add(keyToText(key, state)), item, state, depth + 1);
            }
            return;

        default: break;
    }

    const bool vector = writeVector<glm::vec2>(node, value, VECTOR2) || writeVector<glm::vec3>(node, value, VECTOR3) ||
                        writeVector<glm::vec4>(node, value, VECTOR4) || writeVector<glm::quat>(node, value, QUATERNION);

    if (!vector)
    {
        raise(state, "cannot keep " + sol::type_name(state, value.get_type()) + ", only plain values and tables");
    }
}

void writeValue(scene::Node& node, const sol::object& value, sol::this_state state)
{
    write(node, value, state, 0);
}

static sol::object readValue(const scene::Node& node, sol::state_view lua)
{
    const std::string& text = node.getValue();

    if (text.empty())
    {
        return readTable(node, lua);
    }

    if (text.starts_with('"'))
    {
        return sol::make_object(lua, unquote(text));
    }

    if (text == "true" || text == "false")
    {
        return sol::make_object(lua, text == "true");
    }

    sol::object vector;

    if (readVector<glm::vec2>(text, VECTOR2, vector, lua) || readVector<glm::vec3>(text, VECTOR3, vector, lua) ||
        readVector<glm::vec4>(text, VECTOR4, vector, lua) || readVector<glm::quat>(text, QUATERNION, vector, lua))
    {
        return vector;
    }

    return numberFromText(text, lua);
}

sol::table readTable(const scene::Node& node, sol::state_view lua)
{
    if (node.hasValue())
    {
        throw std::runtime_error("no table in " + node.getName());
    }

    sol::table table = lua.create_table();

    for (const scene::Node& child : node.getChildren())
    {
        table[keyFromText(child.getName(), lua)] = readValue(child, lua);
    }

    return table;
}

} // namespace script
} // namespace BulletEngine
