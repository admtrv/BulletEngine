/*
 * Serializer.h
 */

#pragma once

#include "ecs/Ecs.h"
#include "scene/Archive.h"

#include <string>
#include <vector>

namespace BulletEngine {

// fwd
namespace reflect { class Type; }

namespace scene {

// world <-> tree
Node toNode(const ecs::World& world);
Node toNode(const ecs::World& world, const std::vector<ecs::Entity>& entities);

// first entity
ecs::Entity fromNode(ecs::World& world, const Node& root, ecs::Entity parent = ecs::INVALID_ENTITY);
void restore(ecs::World& world, const Node& root);     // same ids, into empty world

bool save(const ecs::World& world, const std::string& path);
bool load(ecs::World& world, const std::string& key);

// with children
bool savePrefab(ecs::World& world, ecs::Entity entity, const std::string& path);
ecs::Entity loadPrefab(ecs::World& world, const std::string& key);
ecs::Entity clone(ecs::World& world, ecs::Entity entity);

// objects
void saveObject(Node& node, const reflect::Type& type, const void* instance);
void loadObject(const Node& node, const reflect::Type& type, void* instance);

} // namespace scene
} // namespace BulletEngine
