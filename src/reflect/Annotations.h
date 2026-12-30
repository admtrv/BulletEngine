/*
 * Annotations.h
 */

#pragma once

#include <meta>
#include <string_view>

namespace BulletEngine {
namespace reflect {

// const char*, annotation must be structural

struct Name {
    consteval Name(std::string_view text) : text(std::define_static_string(text)) {}

    const char* text;     // key in file
};

struct Label {
    consteval Label(std::string_view text) : text(std::define_static_string(text)) {}

    const char* text;     // label in inspector
};

struct Axes {
    consteval Axes(std::string_view text) : text(std::define_static_string(text)) {}

    const char* text;     // caption over xyz row
};

struct Range {
    float min;
    float max;
};

struct Speed {
    float value;
};

struct Asset {};
struct Color {};
struct Bits {};

struct Inline {};       // first field on object row
struct Hidden {};       // out of inspector, still saved
struct Computed {};     // not saved
struct ReadOnly {};     // scripts only read

// consumed before field exists
struct Skip {};

} // namespace reflect
} // namespace BulletEngine
